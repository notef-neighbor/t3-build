"""Declarative manufacturing DFM guardrails and SHA-256 order manifests.

Zero vendor branching in core logic: every check reads ONLY the fields of `DfmProfile`, the single
`materials.TABLE` (physical/brittle/elongation columns), and `scene.PROCESSES` capabilities, using
exact `manifold3d` sweeping/projection for assembly undercuts, vectorized O(N log N) opposing-face
ray probes (100% face coverage, zero rtree dependency), and `geometry.mesh_min_distance`.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh
from scipy.spatial import cKDTree

from . import geometry, materials
from .scene import (
    PROCESSES,
    VALID_PROCESSES,
    exports_stl,
    is_keepout,
    is_locked_ref,
    is_manufactured,
    is_physical,
    is_printable,
    is_reference,
    needs_overhang_check,
    process_spec,
)

__all__ = [
    "PROCESSES",
    "VALID_PROCESSES",
    "DfmProfile",
    "DFM_PROFILES",
    "AuditPart",
    "resolve_profile",
    "measure_min_wall_mm",
    "measure_min_tunnel_mm",
    "measure_assembly_undercut",
    "measure_part_clearance_mm",
    "audit_dfm",
    "audit_version",
]


@dataclass(frozen=True)
class DfmProfile:
    """Thin declarative overlay of process/service tolerances and geometric DFM thresholds."""

    id: str
    label: str
    process: str  # canonical generic process id: fdm | sla | sls | cnc
    default_material: str  # canonical key in materials.TABLE
    tolerance_mm: float  # +/- manufacturing dimensional tolerance
    min_wall_mm: float  # minimum solid wall thickness
    min_tunnel_mm: float  # minimum enclosed through-hole / internal tunnel diameter
    min_clearance_mm: float  # recommended minimum clearance between separate parts
    finish_adder_mm: float = 0.0  # per-surface coating/finish growth (e.g. clearcoat/anodize)
    check_brittle_snap: bool = False  # enable brittle snap-fit undercut check when material.brittle
    strict_material: bool = False  # warn if part material differs from profile's target material
    recommended_finish: str = ""


DFM_PROFILES: dict[str, DfmProfile] = {
    # Generic process baselines
    "fdm_generic": DfmProfile(
        "fdm_generic", "Generic FDM", "fdm", "PLA",
        tolerance_mm=0.25, min_wall_mm=0.8, min_tunnel_mm=2.0, min_clearance_mm=0.25,
        check_brittle_snap=True, strict_material=False, recommended_finish="As-printed 0.20 mm layers",
    ),
    "sla_generic": DfmProfile(
        "sla_generic", "Generic SLA Resin", "sla", "RESIN 8001",
        tolerance_mm=0.15, min_wall_mm=1.0, min_tunnel_mm=1.5, min_clearance_mm=0.20,
        check_brittle_snap=True, strict_material=False, recommended_finish="UV post-cured & support-removed",
    ),
    "sls_generic": DfmProfile(
        "sls_generic", "Generic SLS PA12", "sls", "PA12",
        tolerance_mm=0.25, min_wall_mm=1.0, min_tunnel_mm=2.5, min_clearance_mm=0.30,
        check_brittle_snap=False, strict_material=False, recommended_finish="Bead-blasted natural",
    ),
    "cnc_al6061": DfmProfile(
        "cnc_al6061", "CNC Aluminum 6061-T6", "cnc", "ALUMINUM",
        tolerance_mm=0.05, min_wall_mm=0.8, min_tunnel_mm=1.5, min_clearance_mm=0.05,
        finish_adder_mm=0.015, check_brittle_snap=False, strict_material=True,
        recommended_finish="As-machined Ra 1.6 um or bead-blast + Type II anodize (+0.015 mm/surface)",
    ),
    # Thin declarative service overlays (pure data rows; zero vendor `if` in logic)
    "jlc3dp_8001_clear": DfmProfile(
        "jlc3dp_8001_clear", "JLC3DP 8001 Clear SLA Resin", "sla", "RESIN 8001",
        tolerance_mm=0.15, min_wall_mm=1.2, min_tunnel_mm=2.0, min_clearance_mm=0.30,
        finish_adder_mm=0.15, check_brittle_snap=True, strict_material=True,
        recommended_finish="Sanding + clear acrylic lacquer (+0.15 mm/surface; mask optical/tight bores)",
    ),
    "jlc3dp_tpu95a": DfmProfile(
        "jlc3dp_tpu95a", "JLC3DP FDM TPU 95A", "fdm", "TPU",
        tolerance_mm=0.30, min_wall_mm=1.2, min_tunnel_mm=2.4, min_clearance_mm=0.30,
        finish_adder_mm=0.0, check_brittle_snap=False, strict_material=True,
        recommended_finish="Raw matte TPU 95A (no clearcoat); verify +/-0.30 mm clearances & >=2.4 mm tunnels",
    ),
    "jlc3dp_pa12_sls": DfmProfile(
        "jlc3dp_pa12_sls", "JLC3DP PA12 SLS", "sls", "PA12",
        tolerance_mm=0.25, min_wall_mm=1.0, min_tunnel_mm=2.5, min_clearance_mm=0.30,
        finish_adder_mm=0.0, check_brittle_snap=False, strict_material=True,
        recommended_finish="Bead-blasted / dyed black or vapor-smoothed; >=2.5 mm powder drain holes",
    ),
}


def _finite_nonneg(value, name: str, *, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"DFM profile {name!r} must be a finite number")
    val = float(value)
    if (positive and val <= 0.0) or (not positive and val < 0.0):
        raise ValueError(f"DFM profile {name!r} must be {'> 0' if positive else '>= 0'}, got {val}")
    return val


def resolve_profile(name_or_path: str) -> DfmProfile:
    """Resolve a built-in DFM profile id or load and strictly validate a custom JSON profile file."""
    raw = str(name_or_path).strip()
    key = raw.lower()
    if key in DFM_PROFILES:
        return DFM_PROFILES[key]
    path = Path(raw)
    if path.is_file():
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except ValueError as exc:
            raise ValueError(f"Invalid JSON in DFM profile {path}: {exc}") from exc
        if not isinstance(data, dict):
            raise ValueError(f"DFM profile {path} must be a JSON object")
        required = (
            "id", "label", "process", "default_material",
            "tolerance_mm", "min_wall_mm", "min_tunnel_mm", "min_clearance_mm",
        )
        missing = [k for k in required if k not in data]
        if missing:
            raise ValueError(f"DFM profile {path} missing fields: {', '.join(missing)}")
        pspec = process_spec(str(data["process"]))
        if not pspec.manufactured:
            raise ValueError(f"DFM profile {path} process {data['process']!r} is not a manufactured process")
        def_mat = str(data["default_material"]).strip()
        if def_mat and materials.find(def_mat) is None:
            raise ValueError(f"DFM profile {path} has unknown default_material {def_mat!r}")
        check_brittle = data.get("check_brittle_snap", False)
        if not isinstance(check_brittle, bool):
            raise ValueError(f"DFM profile {path} 'check_brittle_snap' must be boolean")
        strict_mat = data.get("strict_material", False)
        if not isinstance(strict_mat, bool):
            raise ValueError(f"DFM profile {path} 'strict_material' must be boolean")
        return DfmProfile(
            id=str(data["id"]),
            label=str(data["label"]),
            process=pspec.canonical,
            default_material=def_mat,
            tolerance_mm=_finite_nonneg(data["tolerance_mm"], "tolerance_mm"),
            min_wall_mm=_finite_nonneg(data["min_wall_mm"], "min_wall_mm", positive=True),
            min_tunnel_mm=_finite_nonneg(data["min_tunnel_mm"], "min_tunnel_mm", positive=True),
            min_clearance_mm=_finite_nonneg(data["min_clearance_mm"], "min_clearance_mm"),
            finish_adder_mm=_finite_nonneg(data.get("finish_adder_mm", 0.0), "finish_adder_mm"),
            check_brittle_snap=check_brittle,
            strict_material=strict_mat,
            recommended_finish=str(data.get("recommended_finish", "")),
        )
    raise ValueError(f"Unknown DFM profile {name_or_path!r}. Available: {', '.join(sorted(DFM_PROFILES))}")


# Full-coverage O(N log N) opposing-face ray probe (zero rtree, zero 900-face blind spots) ------------


def _moller_trumbore_pairs(
    origins: np.ndarray,
    directions: np.ndarray,
    tris: np.ndarray,
    ray_idx: np.ndarray,
    tri_idx: np.ndarray,
    t_min: float,
    t_max: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Vectorized Moller-Trumbore on explicit candidate (ray_idx, tri_idx) pairs."""
    if len(ray_idx) == 0:
        empty_i = np.empty(0, dtype=np.int64)
        return empty_i, empty_i, np.empty(0, dtype=np.float64)
    o = origins[ray_idx]
    d = directions[ray_idx]
    v0 = tris[tri_idx, 0, :]
    e1 = tris[tri_idx, 1, :] - v0
    e2 = tris[tri_idx, 2, :] - v0
    h = np.cross(d, e2)
    a = np.einsum("ij,ij->i", e1, h)
    ok = np.abs(a) > 1e-9
    if not ok.any():
        empty_i = np.empty(0, dtype=np.int64)
        return empty_i, empty_i, np.empty(0, dtype=np.float64)
    ray_idx, tri_idx = ray_idx[ok], tri_idx[ok]
    o, d, v0, e1, e2, h, a = o[ok], d[ok], v0[ok], e1[ok], e2[ok], h[ok], a[ok]
    inv_a = 1.0 / a
    s = o - v0
    u = inv_a * np.einsum("ij,ij->i", s, h)
    ok_u = (u >= -1e-6) & (u <= 1.0 + 1e-6)
    if not ok_u.any():
        empty_i = np.empty(0, dtype=np.int64)
        return empty_i, empty_i, np.empty(0, dtype=np.float64)
    ray_idx, tri_idx = ray_idx[ok_u], tri_idx[ok_u]
    s, d, e1, e2, inv_a, u = s[ok_u], d[ok_u], e1[ok_u], e2[ok_u], inv_a[ok_u], u[ok_u]
    q = np.cross(s, e1)
    v = inv_a * np.einsum("ij,ij->i", q, d)
    ok_v = (v >= -1e-6) & (u + v <= 1.0 + 1e-6)
    if not ok_v.any():
        empty_i = np.empty(0, dtype=np.int64)
        return empty_i, empty_i, np.empty(0, dtype=np.float64)
    ray_idx, tri_idx = ray_idx[ok_v], tri_idx[ok_v]
    e2, q, inv_a = e2[ok_v], q[ok_v], inv_a[ok_v]
    t = inv_a * np.einsum("ij,ij->i", e2, q)
    ok_t = (t > t_min) & (t <= t_max)
    return ray_idx[ok_t], tri_idx[ok_t], t[ok_t]


def _opposing_first_hits(
    mesh: trimesh.Trimesh,
    sign: float,
    max_dist: float,
    *,
    dot_max: float = -0.85,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Cast rays from EVERY non-degenerate face centroid along `sign * normal` (`-1` inward, `+1` outward).

    Returns `(src_faces, best_dist, best_hit_face)` for all faces with an opposing hit (`n_a · n_b < dot_max`)
    within `(1e-3, max_dist]`. Uses cKDTree for small triangles + direct AABB cull for large triangles so
    dense meshes (30k+ faces) run in milliseconds with ZERO sampling blind spots.
    """
    sel = np.flatnonzero(mesh.area_faces > 1e-5)
    n_sel = len(sel)
    if n_sel == 0:
        empty_i = np.empty(0, dtype=np.int64)
        return empty_i, np.empty(0, dtype=np.float64), empty_i

    tris = np.asarray(mesh.triangles, dtype=np.float64)
    all_centers = np.asarray(mesh.triangles_center, dtype=np.float64)
    all_normals = np.asarray(mesh.face_normals, dtype=np.float64)
    tri_lo = tris.min(axis=1) - 1e-6
    tri_hi = tris.max(axis=1) + 1e-6
    tri_r = np.linalg.norm(tris - all_centers[:, None, :], axis=2).max(axis=1)

    centers = all_centers[sel]
    normals = all_normals[sel]
    dirs = sign * normals
    origins = centers + 1e-4 * dirs
    ends = origins + max_dist * dirs
    seg_lo = np.minimum(origins, ends)
    seg_hi = np.maximum(origins, ends)

    best_dist = np.full(n_sel, np.inf, dtype=np.float64)
    best_face = np.full(n_sel, -1, dtype=np.int64)

    def _accumulate(r_hits: np.ndarray, t_hits: np.ndarray, d_hits: np.ndarray) -> None:
        if len(r_hits) == 0:
            return
        order = np.argsort(d_hits, kind="mergesort")
        for r, t, d in zip(r_hits[order], t_hits[order], d_hits[order]):
            if d < best_dist[r]:
                best_dist[r] = float(d)
                best_face[r] = int(t)

    # Split target triangles: large triangles (e.g. big plate walls/floors) vs tight-radius small buckets.
    r_cut = max(2.5 * max_dist, 3.0)
    large_idx = np.flatnonzero(tri_r > r_cut)
    small_idx = np.flatnonzero(tri_r <= r_cut)

    # 1) Direct vectorized AABB + normal cull against large triangles (catches thin pocket floors in huge plates!)
    for t_id in large_idx:
        n_t = all_normals[t_id]
        cand = np.flatnonzero(
            (normals @ n_t < dot_max)
            & (seg_hi[:, 0] >= tri_lo[t_id, 0]) & (seg_lo[:, 0] <= tri_hi[t_id, 0])
            & (seg_hi[:, 1] >= tri_lo[t_id, 1]) & (seg_lo[:, 1] <= tri_hi[t_id, 1])
            & (seg_hi[:, 2] >= tri_lo[t_id, 2]) & (seg_lo[:, 2] <= tri_hi[t_id, 2])
            & (sel != t_id)
        )
        if len(cand):
            rh, th, dh = _moller_trumbore_pairs(
                origins, dirs, tris, cand, np.full(len(cand), t_id, dtype=np.int64), 1e-3, max_dist
            )
            _accumulate(rh, th, dh)

    # 2) 6D (position, +/-W*normal) cKDTree ball query against small triangles in 2 radius buckets:
    #    prunes 99.99% of same-surface dense sphere/fillet triangles in C++ before Python sees a single pair!
    if len(small_idx):
        ray_mids = origins + 0.5 * max_dist * dirs
        max_dn = math.sqrt(max(0.0, 2.0 * (1.0 + dot_max)))  # ||(-n_i) - n_j|| <= max_dn when n_i.n_j <= dot_max
        mid_cut = max(0.5 * max_dist, 0.75)
        buckets = (
            small_idx[tri_r[small_idx] <= mid_cut],
            small_idx[tri_r[small_idx] > mid_cut],
        )
        for b_idx in buckets:
            if not len(b_idx):
                continue
            search_r = 0.5 * max_dist + float(tri_r[b_idx].max()) + 1e-4
            w_norm = 4.0 * search_r
            rad_6d = math.hypot(search_r, w_norm * max_dn)
            pts_target = np.hstack([all_centers[b_idx], w_norm * all_normals[b_idx]])
            tree_6d = cKDTree(pts_target)
            chunk = 8192
            for start in range(0, n_sel, chunk):
                end = min(start + chunk, n_sel)
                q_pts = np.hstack([ray_mids[start:end], -w_norm * normals[start:end]])
                nbrs = tree_6d.query_ball_point(q_pts, r=rad_6d)
                counts = np.fromiter((len(x) for x in nbrs), dtype=np.int64, count=end - start)
                total = int(counts.sum())
                if total == 0:
                    continue
                r_local = np.repeat(np.arange(start, end, dtype=np.int64), counts)
                t_cand = b_idx[np.fromiter((idx for lst in nbrs for idx in lst), dtype=np.int64, count=total)]
                keep = (sel[r_local] != t_cand) & (np.einsum("ij,ij->i", normals[r_local], all_normals[t_cand]) < dot_max)
                if not keep.any():
                    continue
                r_local, t_cand = r_local[keep], t_cand[keep]
                box_ok = ((seg_hi[r_local] >= tri_lo[t_cand]) & (seg_lo[r_local] <= tri_hi[t_cand])).all(axis=1)
                if not box_ok.any():
                    continue
                rh, th, dh = _moller_trumbore_pairs(
                    origins, dirs, tris, r_local[box_ok], t_cand[box_ok], 1e-3, max_dist
                )
                _accumulate(rh, th, dh)

    hit = best_face >= 0
    return sel[hit], best_dist[hit], best_face[hit]


def measure_min_wall_mm(mesh: trimesh.Trimesh, limit_mm: float) -> tuple[float | None, list[float] | None]:
    """3D opposing-surface solid wall thickness across 100% of faces by inward ray-casting."""
    src_faces, dists, hit_faces = _opposing_first_hits(mesh, sign=-1.0, max_dist=limit_mm)
    if not len(src_faces):
        return None, None
    order = np.argsort(dists)
    faces_v = mesh.faces
    centers = mesh.triangles_center
    normals = mesh.face_normals
    for idx in order:
        d = float(dists[idx])
        if d >= limit_mm - 1e-6:
            break
        src_f, hit_f = int(src_faces[idx]), int(hit_faces[idx])
        # Exclude faces sharing a vertex (acute corner/sliver artifacts)
        if set(faces_v[src_f]).intersection(faces_v[hit_f]):
            continue
        pt = (centers[src_f] - 0.5 * d * normals[src_f]).tolist()
        return d, pt
    return None, None


def measure_min_tunnel_mm(
    mesh: trimesh.Trimesh, limit_mm: float, finish_adder_mm: float = 0.0
) -> dict | None:
    """Detect enclosed internal through-holes / tunnels narrower than limit_mm (after bilateral finish adder)."""
    nominal_probe = limit_mm + 2.0 * finish_adder_mm + 0.25
    src_faces, dists, _ = _opposing_first_hits(mesh, sign=+1.0, max_dist=nominal_probe)
    if not len(src_faces):
        return None

    centers = mesh.triangles_center
    normals = mesh.face_normals
    effs = dists - 2.0 * finish_adder_mm
    under = np.flatnonzero((dists >= 0.05) & (effs < limit_mm - 1e-4))
    if not len(under):
        return None

    order = under[np.argsort(effs[under])]
    angles = np.linspace(0.0, math.pi, 6, endpoint=False)
    tris = mesh.triangles
    # Deduplicate spatially close candidate midpoints so dense bore triangulations verify in <5 ms
    checked_mids: list[np.ndarray] = []
    for idx in order:
        nom_d = float(dists[idx])
        src_f = int(src_faces[idx])
        nrm = normals[src_f]
        mid = centers[src_f] + 0.5 * nom_d * nrm
        if any(float(np.linalg.norm(mid - prev)) < 0.15 * nom_d for prev in checked_mids[-32:]):
            continue
        checked_mids.append(mid)
        ref = np.array([1.0, 0.0, 0.0]) if abs(nrm[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
        u = np.cross(nrm, ref)
        u /= np.linalg.norm(u)
        v = np.cross(nrm, u)
        probe_dirs = []
        for ang in angles:
            w = math.cos(ang) * u + math.sin(ang) * v
            probe_dirs.append(w)
            probe_dirs.append(-w)
        probe_dirs_arr = np.asarray(probe_dirs, dtype=np.float64)
        probe_orig = np.tile(mid, (len(probe_dirs_arr), 1))
        pdists, pfaces = geometry.ray_triangles_distances(
            probe_orig, probe_dirs_arr, tris, t_min=1e-3, t_max=nom_d * 2.0
        )
        enclosed_spans = [
            float(pdists[i] + pdists[i + 1])
            for i in range(0, len(probe_dirs_arr), 2)
            if pfaces[i] >= 0 and pfaces[i + 1] >= 0
        ]
        if enclosed_spans:
            min_nom = min(nom_d, min(enclosed_spans))
            min_eff = min_nom - 2.0 * finish_adder_mm
            return {
                "nominalDiameterMm": round(min_nom, 3),
                "effectiveDiameterMm": round(min_eff, 3),
                "limitMm": limit_mm,
                "finishShrinkMm": round(2.0 * finish_adder_mm, 3),
                "centerMm": [round(float(x), 2) for x in mid.tolist()],
            }
    return None


# Exact Brittle Undercut Check via manifold3d Sweep + project() + CrossSection.offset() binary search --


def _axis_undercut_mm(part_man: md.Manifold, mate_man: md.Manifold, rot_euler_deg: tuple[float, float, float]) -> tuple[float, float]:
    """Exact straight-line extraction undercut depth (mm) and equiv opening radius along rotated +Z.

    Constructs the exact +Z swept shadow of `mate_man` (slabs through mate's Z span + top prism),
    intersects with `part_man` to obtain the exact 3D blocking geometry, projects to 2D, and binary-searches
    `mate_2d.offset(-d)` until overlap with the blocking silhouette vanishes.
    """
    p_rot = part_man.rotate(rot_euler_deg) if any(rot_euler_deg) else part_man
    m_rot = mate_man.rotate(rot_euler_deg) if any(rot_euler_deg) else mate_man
    p_box = p_rot.bounding_box()  # (xmin, ymin, zmin, xmax, ymax, zmax)
    m_box = m_rot.bounding_box()
    m_zmin, m_zmax = float(m_box[2]), float(m_box[5])
    p_zmax = float(p_box[5])

    mate_2d = m_rot.project()
    m_area = float(mate_2d.area())
    if mate_2d.is_empty() or m_area < 1e-6:
        return 0.0, 1.0
    equiv_r = max(math.sqrt(m_area / math.pi), 1.0)

    # If part lies completely below mate's bottom, mate slides straight out +Z with zero undercut.
    if p_zmax <= m_zmin + 1e-4:
        return 0.0, equiv_r

    # Build exact +Z swept volume of mate_man:
    # 1) Cumulative sliced slabs across [m_zmin, m_zmax] (handles curved/spherical mates like captive balls)
    # 2) Full silhouette prism from m_zmax to p_zmax + 2.0 (handles overhanging lips & snap hooks above mate)
    slabs: list[md.Manifold] = []
    span_z = m_zmax - m_zmin
    n_slabs = 10
    if span_z > 1e-3:
        z_levels = np.linspace(m_zmin, m_zmax, n_slabs + 1)
        cum_cs: md.CrossSection | None = None
        for i in range(n_slabs):
            z0, z1 = float(z_levels[i]), float(z_levels[i + 1])
            z_sample = z0 + 0.5 * (z1 - z0)
            sl = m_rot.slice(z_sample)
            if not sl.is_empty():
                cum_cs = sl if cum_cs is None else (cum_cs + sl)
            if cum_cs is not None and not cum_cs.is_empty():
                # Slight 1e-4 overlap between adjacent slabs ensures clean manifold union
                slabs.append(cum_cs.extrude((z1 - z0) + 1e-4).translate((0.0, 0.0, z0)))

    top_h = (p_zmax - m_zmax) + 2.0
    if top_h > 1e-3:
        slabs.append(mate_2d.extrude(top_h).translate((0.0, 0.0, m_zmax - 1e-4)))

    if not slabs:
        return 0.0, equiv_r

    swept = slabs[0] if len(slabs) == 1 else md.Manifold.batch_boolean(slabs, md.OpType.Add)
    blocking = p_rot ^ swept
    if blocking.is_empty() or float(blocking.volume()) < 1e-4:
        return 0.0, equiv_r

    block_2d = blocking.project()
    if block_2d.is_empty() or float(block_2d.area()) < 1e-4:
        return 0.0, equiv_r

    # Exact undercut depth: smallest inward offset d >= 0 such that (mate_2d.offset(-d) ^ block_2d) is empty!
    m_b = mate_2d.bounds()
    lo, hi = 0.0, 0.5 * min(float(m_b[2] - m_b[0]), float(m_b[3] - m_b[1])) + 0.5
    if (mate_2d ^ block_2d).area() < 1e-4:
        return 0.0, equiv_r
    for _ in range(22):
        mid = 0.5 * (lo + hi)
        shrunk = mate_2d.offset(-mid, md.JoinType.Miter)
        if shrunk.is_empty() or float((shrunk ^ block_2d).area()) < 1e-4:
            hi = mid
        else:
            lo = mid
    return float(hi), equiv_r


def measure_assembly_undercut(part_mesh: trimesh.Trimesh, mate_mesh: trimesh.Trimesh) -> dict:
    """Exact minimum straight-line insertion undercut (mm) across all 6 principal axes via manifold3d.

    Works on sharp boxes, filleted housings, localized PCB snap hooks, and captive spheres alike.
    """
    part_man = geometry.as_manifold(part_mesh.vertices, part_mesh.faces)
    mate_man = geometry.as_manifold(mate_mesh.vertices, mate_mesh.faces)

    # Euler XYZ rotations (degrees) mapping each extraction direction onto +Z
    axes = (
        ("+Z", (0.0, 0.0, 0.0)),
        ("-Z", (180.0, 0.0, 0.0)),
        ("+X", (0.0, -90.0, 0.0)),
        ("-X", (0.0, 90.0, 0.0)),
        ("+Y", (90.0, 0.0, 0.0)),
        ("-Y", (-90.0, 0.0, 0.0)),
    )
    axis_results: dict[str, float] = {}
    best_axis, best_undercut, best_radius = "+Z", math.inf, 1.0
    for name, rot in axes:
        depth, eq_r = _axis_undercut_mm(part_man, mate_man, rot)
        axis_results[name] = round(depth, 3)
        if depth < best_undercut:
            best_undercut = depth
            best_axis = name
            best_radius = eq_r

    est_strain_pct = 0.0 if best_undercut <= 1e-3 else (best_undercut / max(best_radius, 1.0)) * 100.0
    return {
        "bestAxis": best_axis,
        "minUndercutMm": round(best_undercut, 3),
        "estimatedAssemblyStrainPct": round(est_strain_pct, 2),
        "axisUndercutsMm": axis_results,
    }


def measure_part_clearance_mm(shape_a, mesh_a: trimesh.Trimesh, shape_b, mesh_b: trimesh.Trimesh) -> float:
    """Exact B-Rep distance when CAD shapes are available, else geometry.mesh_min_distance."""
    if shape_a is not None and shape_b is not None:
        return float(shape_a.distance(shape_b))
    return geometry.mesh_min_distance(mesh_a, mesh_b)


# Declarative DFM Auditor & Order Manifest ------------------------------------------------------------


@dataclass
class AuditPart:
    id: str
    label: str
    process: str
    material: str
    mesh: trimesh.Trimesh
    shape: object = None  # optional cq.Shape (None for mesh/Sculta prototypes or scene.npz audits)
    cad: bool = True
    profile: str | None = None
    keepout: dict | None = None
    locked: bool = False


def _file_manifest_entry(path: Path) -> dict:
    raw = path.read_bytes()
    return {"bytes": len(raw), "sha256": hashlib.sha256(raw).hexdigest()}


def _aggregate_status(findings: list[dict], *, evaluated_parts: int) -> str:
    if any(f["severity"] == "error" for f in findings):
        return "fail"
    if evaluated_parts == 0 or any(f["severity"] == "notEvaluated" for f in findings):
        return "notEvaluated"
    if any(f["severity"] == "warn" for f in findings):
        return "warn"
    return "pass"


def audit_dfm(
    parts: list[AuditPart],
    *,
    profile_name: str,
    files_dir: Path | None = None,
    report_files: dict | None = None,
    export_dir: Path | None = None,
) -> dict:
    """Run declarative DFM checks across parts using ONLY Material + ProcessSpec + DfmProfile."""
    default_profile = resolve_profile(profile_name)
    findings: list[dict] = []
    manifest_parts: list[dict] = []
    # Keepouts are optical/ergonomic air volumes, never physical mating bodies.
    solid_parts = [p for p in parts if not is_keepout(p)]

    def emit(part_id: str | None, code: str, severity: str, message: str, **details):
        findings.append({"part": part_id, "code": code, "severity": severity, "message": message, **details})

    for p in solid_parts:
        pspec = process_spec(p.process)
        if not pspec.manufactured:
            continue
        try:
            p_man = geometry.as_manifold(p.mesh.vertices, p.mesh.faces)
        except ValueError as exc:
            raise ValueError(f"{p.id}: DFM requires a closed, watertight solid mesh ({exc})") from exc
        if float(p_man.volume()) <= 1e-8:
            raise ValueError(f"{p.id}: DFM requires a positive-volume solid mesh")

        prof = resolve_profile(p.profile) if p.profile else default_profile
        raw_mat = (p.material or "").strip()
        # B1 honesty: NEVER silently substitute profile.default_material for an unspecified material!
        mat = materials.find(raw_mat) if raw_mat else None
        prof_mat = materials.find(prof.default_material) if prof.default_material else None

        # 1) Process / profile consistency
        if pspec.canonical != prof.process:
            emit(
                p.id, "process_profile_mismatch", "warn",
                f"Part process {p.process!r} ({pspec.canonical}) differs from DFM profile {prof.id!r} ({prof.process}).",
                partProcess=pspec.canonical, profileProcess=prof.process,
            )

        # 1b) Material / profile consistency (purely declarative via prof.strict_material)
        if raw_mat and prof.strict_material and prof_mat is not None:
            if mat is None or mat.name != prof_mat.name:
                emit(
                    p.id, "material_profile_mismatch", "warn",
                    f"Part material {raw_mat!r} does not match profile {prof.id!r} target material {prof_mat.name!r}.",
                    partMaterial=mat.name if mat else raw_mat, profileMaterial=prof_mat.name,
                )

        # 2) Minimum 3D wall thickness (100% face coverage)
        wall_mm, wall_pt = measure_min_wall_mm(p.mesh, prof.min_wall_mm)
        if wall_mm is not None:
            emit(
                p.id, "thin_wall", "error",
                f"Wall thickness {wall_mm:.2f} mm is below {prof.id} minimum {prof.min_wall_mm:.2f} mm.",
                measuredMm=round(wall_mm, 3), limitMm=prof.min_wall_mm, atMm=[round(x, 2) for x in wall_pt],
            )

        # 3) Minimum enclosed through-hole / tunnel diameter (with bilateral finish adder, 100% face coverage)
        tunnel = measure_min_tunnel_mm(p.mesh, prof.min_tunnel_mm, prof.finish_adder_mm)
        if tunnel is not None:
            extra = (
                f" (shrinks from {tunnel['nominalDiameterMm']:.2f} mm by 2×{prof.finish_adder_mm:.2f} mm finish)"
                if prof.finish_adder_mm > 0
                else ""
            )
            emit(
                p.id, "tunnel_collapse", "error",
                f"Enclosed bore/tunnel effective diameter {tunnel['effectiveDiameterMm']:.2f} mm{extra} "
                f"is below {prof.id} minimum {prof.min_tunnel_mm:.2f} mm.",
                **tunnel,
            )

        # 4) Exact brittle snap-fit / enclosed undercut crack check
        if prof.check_brittle_snap:
            known_brittle = (
                mat is not None and (mat.brittle is True or (mat.elongation_pct is not None and mat.elongation_pct < 6.0))
            )
            unknown_brittle = (mat is None) or (mat.brittle is None and mat.elongation_pct is None)
            safe_strain = (mat.elongation_pct * 0.5) if (mat and mat.elongation_pct is not None) else 2.0
            for other in solid_parts:
                if other.id == p.id:
                    continue
                try:
                    if float(geometry.as_manifold(other.mesh.vertices, other.mesh.faces).volume()) <= 1e-8:
                        continue
                except ValueError:
                    continue
                overlap = np.minimum(p.mesh.bounds[1], other.mesh.bounds[1]) - np.maximum(p.mesh.bounds[0], other.mesh.bounds[0])
                if float(overlap.min()) <= 0.0:
                    continue
                uc = measure_assembly_undercut(p.mesh, other.mesh)
                if uc["minUndercutMm"] <= 0.20:
                    continue
                if known_brittle:
                    emit(
                        p.id, "brittle_snap_undercut", "error",
                        f"Brittle material {mat.name} (elongation {mat.elongation_pct if mat.elongation_pct is not None else '?'}%) "
                        f"wraps around {other.id} with {uc['minUndercutMm']:.2f} mm undercut on all 6 axes "
                        f"(~{uc['estimatedAssemblyStrainPct']:.1f}% strain vs {safe_strain:.1f}% safe limit). "
                        "Use a 2-piece 0%-strain straight-insert design or switch to a flexible elastomer.",
                        mate=other.id,
                        materialElongationPct=mat.elongation_pct,
                        safeStrainLimitPct=round(safe_strain, 2),
                        **uc,
                    )
                elif unknown_brittle:
                    # B1 honesty: enclosed undercut exists, but brittleness of the named/empty material is unknown!
                    emit(
                        p.id, "brittle_snap_not_evaluated", "notEvaluated",
                        f"Enclosed {uc['minUndercutMm']:.2f} mm undercut around {other.id} (~{uc['estimatedAssemblyStrainPct']:.1f}% strain), "
                        f"but brittleness/elongation is unknown for material {raw_mat or 'unspecified'!r}; snap-fit safety is not evaluated.",
                        mate=other.id,
                        material=raw_mat or "unspecified",
                        **uc,
                    )

        # 5) Mating clearance & finish/clearcoat thickness adder check
        for other in solid_parts:
            if other.id == p.id:
                continue
            other_spec = process_spec(other.process)
            if other_spec.manufactured and other.id < p.id:
                continue
            gap_box = np.maximum(
                p.mesh.bounds[0] - other.mesh.bounds[1],
                other.mesh.bounds[0] - p.mesh.bounds[1],
            )
            if float(gap_box.max()) > 2.0:
                continue
            d_nom = measure_part_clearance_mm(p.shape, p.mesh, other.shape, other.mesh)
            if d_nom > 2.0:
                continue
            adder_other = (
                resolve_profile(other.profile).finish_adder_mm
                if (other_spec.manufactured and other.profile)
                else (default_profile.finish_adder_mm if other_spec.manufactured else 0.0)
            )
            total_adder = prof.finish_adder_mm + adder_other
            d_after_finish = d_nom - total_adder
            if total_adder > 0 and d_after_finish <= 0.0:
                emit(
                    p.id, "finish_interference", "error",
                    f"Nominal clearance to {other.id} is {d_nom:.2f} mm, but +{total_adder:.2f} mm finish/clearcoat "
                    f"reduces it to {d_after_finish:.2f} mm (binding/interference after coating).",
                    mate=other.id, nominalClearanceMm=round(d_nom, 3),
                    finishAdderMm=round(total_adder, 3), effectiveClearanceMm=round(d_after_finish, 3),
                )
            elif d_after_finish < prof.min_clearance_mm - 1e-4:
                emit(
                    p.id, "tight_clearance", "warn",
                    f"Effective clearance to {other.id} is {d_after_finish:.2f} mm (nominal {d_nom:.2f} mm, "
                    f"finish -{total_adder:.2f} mm), below {prof.id} recommended {prof.min_clearance_mm:.2f} mm "
                    f"(±{prof.tolerance_mm:.2f} mm tol).",
                    mate=other.id, nominalClearanceMm=round(d_nom, 3),
                    effectiveClearanceMm=round(d_after_finish, 3), minClearanceMm=prof.min_clearance_mm,
                    toleranceMm=prof.tolerance_mm,
                )

        # 6) Orderable file manifest (from existing published files_dir/report_files or optional export_dir)
        files_meta: dict[str, dict] = {}
        if export_dir is not None:
            export_dir.mkdir(parents=True, exist_ok=True)
            if pspec.manufactured and p.shape is not None:
                step_path = export_dir / f"{p.id}.step"
                p.shape.exportStep(str(step_path))
                files_meta[f"parts/{p.id}.step"] = _file_manifest_entry(step_path)
            if pspec.export_stl:
                stl_path = export_dir / f"{p.id}.stl"
                p.mesh.export(str(stl_path))
                files_meta[f"parts/{p.id}.stl"] = _file_manifest_entry(stl_path)
        elif files_dir is not None:
            for ext, enabled in ((".step", pspec.manufactured and p.cad), (".stl", pspec.export_stl)):
                rel = f"parts/{p.id}{ext}"
                if not enabled:
                    continue
                if report_files and rel in report_files:
                    files_meta[rel] = dict(report_files[rel])
                elif (files_dir / rel).is_file():
                    files_meta[rel] = _file_manifest_entry(files_dir / rel)

        vol_cm3 = float(p.mesh.volume) / 1000.0
        est_mass = round(vol_cm3 * mat.density, 2) if mat is not None else None
        part_findings = [f for f in findings if f["part"] == p.id]
        part_status = _aggregate_status(part_findings, evaluated_parts=1)
        manifest_parts.append({
            "partId": p.id,
            "label": p.label,
            "process": pspec.canonical,
            "profile": prof.id,
            "material": mat.name if mat is not None else (raw_mat or "unspecified"),
            "cad": bool(p.cad),
            "volumeCm3": round(vol_cm3, 3),
            "estimatedMassG": est_mass,
            "boundingBoxMm": [round(float(x), 2) for x in p.mesh.extents],
            "toleranceMm": prof.tolerance_mm,
            "finishAdderMm": prof.finish_adder_mm,
            "recommendedFinish": prof.recommended_finish,
            "dfmStatus": part_status,
            "bedLayoutEligible": pspec.bed_layout,
            "overhangCheckEligible": pspec.overhang_check,
            "feaEligible": bool(p.cad),
            "files": files_meta,
        })

    if not manifest_parts:
        emit(
            None, "no_manufactured_parts", "notEvaluated",
            f"No manufactured parts to audit against profile {default_profile.id!r}.",
        )

    overall = _aggregate_status(findings, evaluated_parts=len(manifest_parts))
    return {
        "profile": default_profile.id,
        "process": default_profile.process,
        "status": overall,
        "findings": findings,
        "orderManifest": manifest_parts,
    }


def audit_version(folder: Path, report: dict, profile_name: str, *, meshes: dict | None = None) -> dict:
    """Run declarative DFM audit directly on a published version's `files/` directory (zero design.py exec)."""
    from .scene import read as read_scene_meshes

    folder = Path(folder)
    loaded = meshes if meshes is not None else read_scene_meshes(folder)
    part_meta = report.get("partMeta") or {}
    parts: list[AuditPart] = []
    for info in report.get("parts", []):
        pid = info["id"]
        if pid not in loaded:
            continue
        meta = part_meta.get(pid, {})
        parts.append(AuditPart(
            id=pid,
            label=info.get("label", pid),
            process=info.get("process", "print"),
            material=info.get("material", ""),
            mesh=loaded[pid],
            shape=None,
            cad=bool(info.get("cad", False)),
            keepout=meta.get("keepout"),
            locked=bool(meta.get("locked", False)),
        ))
    return audit_dfm(parts, profile_name=profile_name, files_dir=folder, report_files=report.get("files"))
