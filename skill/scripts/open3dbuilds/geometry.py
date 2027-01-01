"""Shared validation for manufacturing, display, and sampled rigid motions."""

import itertools
import math
from dataclasses import replace

import manifold3d as md
import numpy as np
import trimesh

from . import mesher
from .scene import Body, is_manufactured, is_physical, is_printable, is_reference

BRIDGE = 10  # mm between two supports that a printer spans without trouble
LEDGE = 1.2  # mm that may stick out over nothing, three lines of a common nozzle
VOLUME_ERROR = .02  # how far the mesh volume may be from the volume integral of the CAD kernel
# Two finenesses that agree this well have converged. An error of VOLUME_ERROR from coarse triangles would at least
# double in a mesh twice as coarse, so .001 to .005 tells the two cases apart.
CONVERGED = .002
OVERLAP_THRESHOLD = 1e-4  # mm³
GOLDEN_ANGLE = math.pi * (3.0 - math.sqrt(5.0))


class Interference(ValueError):
    """Two parts share volume at some point of a motion."""

    def __init__(self, a, b, t, volume, common):
        super().__init__(f"Interference: {a} × {b} at {t:.1%} stroke, volume {volume:.6g} mm³")
        self.a, self.b, self.t, self.volume, self.common = a, b, t, volume, common


def matrix(rot=(0, 0, 0), shift=(0, 0, 0)):
    mat = trimesh.transformations.euler_matrix(*np.radians(rot))
    mat[:3, 3] = shift
    return mat


def at(m, t):
    if not m:
        return np.eye(4)
    if "frames" in m:
        f = np.array(m["frames"])
        angle, *shift = [np.interp(t, f[:, 0], v) for v in f.T[1:]]
    else:
        angle = m["degrees"] * t
        shift = np.array(m["slide"]) * t
    mat = trimesh.transformations.rotation_matrix(math.radians(angle), m["axis"], m["pivot"])
    mat[:3, 3] += shift
    return mat


def as_manifold(points, faces):
    """A solid for boolean work. Surfaces with gaps are refused."""
    mesh = md.Mesh(np.ascontiguousarray(points, np.float32), np.ascontiguousarray(faces, np.uint32))
    try:
        result = md.Manifold(mesh)
    except md.ManifoldError as exc:
        raise ValueError(f"The surface is not closed ({exc})") from exc
    if result.status() != md.Error.NoError or result.is_empty():
        raise ValueError(f"The surface is not closed ({result.status()})")
    return result


def tessellated(shape, tolerance, angle):
    points, faces, _ = mesher.weld(mesher.triangles(shape, tolerance, angle)[0])
    return trimesh.Trimesh(points, faces, process=False)


def measure(p, tolerance, angle, mesh=None):
    """The mesh of a part with its volume, centre of mass and relative volume error, or why it cannot be built.

    A step and a build both ask here, so that a step already finds what would stop a build. `mesh` is the
    tessellation at this tolerance and angle, if the caller has it.
    """
    cad = not isinstance(p.shape, trimesh.Trimesh)
    if cad:
        volume = p.shape.Volume()
        if not p.shape.isValid() or volume <= 1e-8:
            raise ValueError(f"{p.id}: invalid CAD solid")
        mesh = tessellated(p.shape, tolerance, angle) if mesh is None else mesh
        center = p.shape.Center().toTuple()
    else:
        mesh = p.shape.copy()
        volume = float(mesh.volume)
        center = mesh.center_mass.tolist()
    if not np.isfinite(mesh.vertices).all() or not mesh.is_volume or volume <= 1e-8:
        raise ValueError(
            f"{p.id}: mesh must be finite, watertight, consistently wound and have positive volume"
        )
    if mesh.body_count != 1 and is_physical(p):
        raise ValueError(f"{p.id}: separate disconnected shells into individual parts")
    if mesh.body_count < 1:
        raise ValueError(f"{p.id}: mesh has no solid body")
    if not mesh.nondegenerate_faces(height=1e-9).all():
        raise ValueError(f"{p.id}: degenerate triangles, refine geometry or tessellation")
    as_manifold(mesh.vertices, mesh.faces)
    delta = abs(mesh.volume / volume - 1)
    if delta > VOLUME_ERROR:
        # The kernel integrates with few points per face, too few for a long face that closes on itself.
        coarse = tessellated(p.shape, 2 * tolerance, 2 * angle)
        change = abs(coarse.volume / mesh.volume - 1)
        if not coarse.is_volume or len(coarse.faces) >= len(mesh.faces) or change > CONVERGED:
            raise ValueError(
                f"{p.id}: mesh volume differs from B-rep by {delta:.2%}, refine tessellation"
            )
        volume, center, delta = float(mesh.volume), mesh.center_mass.tolist(), change
    return mesh, volume, center, delta


def prepare(d):
    measured = {}  # a shape that several parts share is checked and meshed once
    for p in d.parts.values():
        cad = not isinstance(p.shape, trimesh.Trimesh)
        if p.place is None:
            mesh, volume, center, delta = measure(p, d.tolerance, d.angle)
        else:
            if p.rest not in measured:
                measured[p.rest] = measure(replace(p, shape=p.rest), d.tolerance, d.angle)
            mesh, volume, center, delta = measured[p.rest]
            center = (p.place[:3, :3] @ center + p.place[:3, 3]).tolist()
        p.weigh(volume)
        p.body = Body(
            p.id, mesh, p.place, p.material, volume * p.density / 1000,
            process=p.process, locked=p.locked, source_path=p.source_path,
            source_sha256=p.source_sha256, keepout=p.keepout,
        )
        p.mesh = mesh = p.body.shape
        p.info = {
            "id": p.id,
            "label": p.label,
            "color": p.color,
            "material": p.material,
            "process": p.process,
            "metallic": p.metallic,
            "roughness": p.roughness,
            "explode": p.explode,
            "printRot": p.print_rot,
            "note": p.note,
            "volume": volume,
            "solidGrams": volume * p.density / 1000 if p.weighed else None,
            "density": p.density,
            "center": center,
            "bounds": mesh.bounds.tolist(),
            "size": mesh.extents.tolist(),
            "cad": cad,
            "triangles": len(mesh.faces),
            "watertight": bool(mesh.is_watertight),
            "meshVolumeError": float(delta),
        }
    if all(is_reference(p) for p in d.parts.values()):
        raise ValueError("Provide at least one physical part")


def spin_model(d):
    """Equivalent inertia referred to the input shaft via kinetic energy."""
    if not d.spin_settings:
        return None
    if d.driver["unit"] != "°" or not d.driver["loop"]:
        raise ValueError("spin() requires a looping drive in degrees")
    terms = {}
    for p in d.parts.values():
        m = p.motion
        if not m:
            continue
        if "frames" in m or any(m["slide"]):
            raise ValueError("spin() supports constant ratio rotation about fixed axes")
        if p.process == "reference":
            continue
        axis = np.array(m["axis"])
        offset = p.mesh.center_mass - np.asarray(m["pivot"])
        radial = np.cross(axis, offset)
        # mm^5 times density in g/cm^3 to kg m^2. Apply the parallel-axis theorem.
        moment = (
            (axis @ p.mesh.moment_inertia @ axis + p.mesh.volume * (radial @ radial)) * p.density * 1e-12
        )
        ratio = m["degrees"] / d.driver["span"]
        terms[p.id] = {"moment": float(moment), "ratio": ratio}
    inertia = sum(q["moment"] * q["ratio"] ** 2 for q in terms.values())
    if inertia <= 0 or not math.isfinite(inertia):
        raise ValueError("The moving components need nonzero inertia")
    return dict(
        **d.spin_settings,
        inertia=inertia,
        terms=terms,
        tau=inertia / d.spin_settings["damping"],
        omega=d.spin_settings["impulse"] / inertia,
    )


def inspect_motion(d, scene=None):
    """Boolean volume on the actual tessellations. Checks physical×physical and physical×checked-reference."""
    physical = [p.id for p in d.parts.values() if is_physical(p)]
    checked_refs = [
        p.id for p in d.parts.values()
        if is_reference(p) and getattr(p, "check_interference", False) and not getattr(p, "keepout", None)
    ]
    ids = [*physical, *checked_refs]
    pairs = list(itertools.combinations(physical, 2)) + list(itertools.product(physical, checked_refs))
    bodies = {k: as_manifold(d.parts[k].mesh.vertices, d.parts[k].mesh.faces) for k in ids}
    motions = scene.motions if scene else {k: p.motion for k, p in d.parts.items() if p.motion}
    samples = scene.samples if scene else d.samples if d.driver else 1
    times = {round(t, 14) for t in np.linspace(0, 1, samples)}
    for m in motions.values():
        times.update(round(f[0], 14) for f in m.get("frames", []))
    checks = 0
    maxvol = 0.0
    for t in sorted(times):
        states = {
            k: (b.transform(at(motions[k], t)[:3, :]) if t and k in motions else b)
            for k, b in bodies.items()
        }
        box = {k: np.array(v.bounding_box()).reshape(2, 3) for k, v in states.items()}
        for k, j in pairs:
            if t and motions.get(k) == motions.get(j):
                continue
            checks += 1
            overlap = np.minimum(box[k][1], box[j][1]) - np.maximum(box[k][0], box[j][0])
            if min(overlap) < 1e-6:
                continue
            common = states[k] ^ states[j]
            if common.status() != md.Error.NoError:
                raise ValueError(f"Boolean failed for {k} × {j}, t={t:g}")
            v = max(0.0, common.volume())
            maxvol = max(v, maxvol)
            if v > OVERLAP_THRESHOLD:
                raise Interference(k, j, t, v, common)
    result = {
        "pairs": len(pairs),
        "samples": len(times),
        "comparisons": checks,
        "maxOverlap": maxvol,
        "threshold": OVERLAP_THRESHOLD,
    }
    if checked_refs:
        result["checkedRefs"] = len(checked_refs)
    return result


# Shared rtree-free geometric primitives & unified keepout evaluator ---------------------------------


def ray_triangles_distances(
    origins: np.ndarray,
    directions: np.ndarray,
    triangles: np.ndarray,
    *,
    t_min: float = 1e-5,
    t_max: float = 1e6,
    exclude_faces: np.ndarray | None = None,
    chunk_rays: int = 64,
) -> tuple[np.ndarray, np.ndarray]:
    """Pure-NumPy vectorized Möller–Trumbore ray-triangle nearest hit (zero rtree dependency).

    Returns (best_dist[N], best_face[N]) with inf / -1 where no triangle is hit in (t_min, t_max].
    """
    orig_arr = np.asarray(origins, dtype=np.float64)
    dir_arr = np.asarray(directions, dtype=np.float64)
    if orig_arr.ndim == 1:
        orig_arr = np.broadcast_to(orig_arr[None, :], dir_arr.shape).copy()
    n = len(dir_arr)
    best_dist = np.full(n, np.inf, dtype=np.float64)
    best_face = np.full(n, -1, dtype=np.int64)
    tris = np.asarray(triangles, dtype=np.float64)
    if n == 0 or len(tris) == 0:
        return best_dist, best_face

    v0 = tris[:, 0, :]
    e1 = tris[:, 1, :] - v0
    e2 = tris[:, 2, :] - v0
    tri_lo = tris.min(axis=1) - 1e-6
    tri_hi = tris.max(axis=1) + 1e-6
    eps = 1e-9

    for start in range(0, n, chunk_rays):
        end = min(start + chunk_rays, n)
        orig = orig_arr[start:end]
        dirs = dir_arr[start:end]
        p_end = orig + t_max * dirs
        seg_lo = np.minimum(orig, p_end)
        seg_hi = np.maximum(orig, p_end)
        batch_lo, batch_hi = seg_lo.min(axis=0), seg_hi.max(axis=0)
        cand = np.flatnonzero(((tri_hi >= batch_lo) & (tri_lo <= batch_hi)).all(axis=1))
        if not len(cand):
            continue
        c_lo, c_hi = tri_lo[cand], tri_hi[cand]

        for r_local in range(end - start):
            r_idx = start + r_local
            o = orig[r_local]
            d = dirs[r_local]
            hit_box = ((c_hi >= seg_lo[r_local]) & (c_lo <= seg_hi[r_local])).all(axis=1)
            if not hit_box.any():
                continue
            sub_idx = cand[hit_box]
            if exclude_faces is not None:
                ex = exclude_faces[r_idx]
                keep = sub_idx != ex
                if not keep.any():
                    continue
                sub_idx = sub_idx[keep]
            sv0, se1, se2 = v0[sub_idx], e1[sub_idx], e2[sub_idx]
            h = np.cross(d, se2)
            a = np.einsum("ij,ij->i", se1, h)
            valid = np.abs(a) > eps
            if not valid.any():
                continue
            sub_idx, sv0, se1, se2, h, a = sub_idx[valid], sv0[valid], se1[valid], se2[valid], h[valid], a[valid]
            inv_a = 1.0 / a
            s = o - sv0
            u = inv_a * np.einsum("ij,ij->i", s, h)
            ok_u = (u >= -1e-6) & (u <= 1.0 + 1e-6)
            if not ok_u.any():
                continue
            sub_idx, s, se1, se2, inv_a, u = sub_idx[ok_u], s[ok_u], se1[ok_u], se2[ok_u], inv_a[ok_u], u[ok_u]
            q = np.cross(s, se1)
            v = inv_a * (q @ d)
            ok_v = (v >= -1e-6) & (u + v <= 1.0 + 1e-6)
            if not ok_v.any():
                continue
            sub_idx, se2, q, inv_a = sub_idx[ok_v], se2[ok_v], q[ok_v], inv_a[ok_v]
            t = inv_a * np.einsum("ij,ij->i", se2, q)
            ok_t = (t > t_min) & (t <= t_max)
            if not ok_t.any():
                continue
            t_hit = t[ok_t]
            i_min = int(np.argmin(t_hit))
            best_dist[r_idx] = float(t_hit[i_min])
            best_face[r_idx] = int(sub_idx[ok_t][i_min])

    return best_dist, best_face


def _point_to_triangles_min_dist(points: np.ndarray, mesh: trimesh.Trimesh) -> float:
    """Exact point-to-triangle min distance using scipy cKDTree + pure-NumPy projection (zero rtree)."""
    from scipy.spatial import cKDTree

    centers = mesh.triangles_center
    tris = mesh.triangles
    v_tree = cKDTree(mesh.vertices)
    d_v, _ = v_tree.query(points, k=1)
    best_upper = float(np.min(d_v))

    tri_radii = np.linalg.norm(tris - centers[:, None, :], axis=2).max(axis=1)
    max_r = float(tri_radii.max()) if len(tri_radii) else 0.0
    c_tree = cKDTree(centers)
    k = min(8, len(centers))
    d_c, idx_c = c_tree.query(points, k=k)
    if k == 1:
        d_c, idx_c = d_c[:, None], idx_c[:, None]
    cand_pts = np.flatnonzero(d_c[:, 0] <= best_upper + max_r + 1e-6)
    if len(cand_pts) == 0:
        return best_upper
    if len(cand_pts) > 256:
        cand_pts = cand_pts[np.argsort(d_c[cand_pts, 0])[:256]]
    tri_idx = idx_c[cand_pts].ravel()
    q_pts = np.repeat(points[cand_pts], k, axis=0)
    closest = trimesh.triangles.closest_point(tris[tri_idx], q_pts)
    dists = np.linalg.norm(closest - q_pts, axis=1)
    return float(min(best_upper, float(dists.min())))


def mesh_min_distance(
    mesh_a: trimesh.Trimesh,
    mesh_b: trimesh.Trimesh,
    *,
    search_length: float | None = None,
) -> float:
    """Exact minimum surface distance between two meshes in mm via manifold3d.min_gap (zero rtree).

    Falls back to rtree-free cKDTree point-to-triangle distance only for non-manifold/open meshes.
    """
    if search_length is None:
        lo = np.minimum(mesh_a.bounds[0], mesh_b.bounds[0])
        hi = np.maximum(mesh_a.bounds[1], mesh_b.bounds[1])
        search_length = float(np.linalg.norm(hi - lo)) + 1.0
    try:
        ma = as_manifold(mesh_a.vertices, mesh_a.faces)
        mb = as_manifold(mesh_b.vertices, mesh_b.faces)
        return float(ma.min_gap(mb, float(search_length)))
    except ValueError:
        pts_a = np.vstack([mesh_a.vertices, mesh_a.triangles_center])
        pts_b = np.vstack([mesh_b.vertices, mesh_b.triangles_center])
        return min(
            _point_to_triangles_min_dist(pts_a, mesh_b),
            _point_to_triangles_min_dist(pts_b, mesh_a),
        )


def _orthonormal_basis(axis) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    w = np.asarray(axis, dtype=np.float64)
    w = w / np.linalg.norm(w)
    ref = np.array([0.0, 0.0, 1.0]) if abs(w[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(ref, w)
    u /= np.linalg.norm(u)
    return u, np.cross(w, u), w


def _compute_cone_vignetting(spec: dict, obstruction_mesh: trimesh.Trimesh, n_rays: int = 2048) -> dict:
    """Deterministic equal-solid-angle Fibonacci ray-casting for optical FOV vignetting %."""
    orig = np.asarray(spec["origin"], dtype=np.float64)
    u, v, w = _orthonormal_basis(spec["axis"])
    cos_max = math.cos(math.radians(float(spec["fovDeg"]) / 2.0))
    range_mm = float(spec["rangeMm"])
    offset_tol = float(spec.get("offsetTolMm", 0.0))
    axial_tol = float(spec.get("axialTolMm", 0.0))
    aperture_r = float(spec.get("apertureRadiusMm", 0.0))

    idx = np.arange(n_rays, dtype=np.float64) + 0.5
    cos_t = 1.0 - (idx / n_rays) * (1.0 - cos_max)
    sin_t = np.sqrt(np.maximum(0.0, 1.0 - cos_t * cos_t))
    phi = idx * GOLDEN_ANGLE
    dirs = (
        (sin_t * np.cos(phi))[:, None] * u[None, :]
        + (sin_t * np.sin(phi))[:, None] * v[None, :]
        + cos_t[:, None] * w[None, :]
    )
    tris = np.asarray(obstruction_mesh.triangles, dtype=np.float64)

    nom_dist, _ = ray_triangles_distances(orig, dirs, tris, t_min=1e-5, t_max=range_mm, chunk_rays=128)
    nom_pct = 100.0 * float(np.isfinite(nom_dist).mean())
    worst_pct = nom_pct
    worst_offset = [0.0, 0.0, 0.0]

    eff_lat = offset_tol + aperture_r
    offsets = []
    if eff_lat > 1e-6:
        for k in range(8):
            ang = k * (math.tau / 8.0)
            lat = eff_lat * (math.cos(ang) * u + math.sin(ang) * v)
            offsets.append(lat)
            if axial_tol > 1e-6:
                offsets.append(lat - axial_tol * w)
    elif axial_tol > 1e-6:
        offsets.append(-axial_tol * w)

    for off in offsets:
        dist, _ = ray_triangles_distances(orig + off, dirs, tris, t_min=1e-5, t_max=range_mm + axial_tol, chunk_rays=128)
        pct = 100.0 * float(np.isfinite(dist).mean())
        if pct > worst_pct:
            worst_pct = pct
            worst_offset = [round(float(x), 4) for x in off]

    return {
        "vignettingPct": round(worst_pct, 3),
        "nominalVignettingPct": round(nom_pct, 3),
        "worstOffsetMm": worst_offset,
    }


def evaluate_keepouts(
    parts,
    manifolds=None,
    *,
    poses: list[tuple[str, dict[str, np.ndarray]]] | None = None,
    scope: str | None = None,
    clearance_slack: float = 0.0,
) -> list[dict]:
    """Unified keepout volume evaluator operating on either a Part dict (build) or Body list (verify).

    Validates `against` / `ignore` strictly (no silent green passes on typos or self-targets),
    supports rest pose, drive motion samples, and robot poses via `poses`, and uses exact
    `manifold3d.min_gap()` for mesh clearances.
    """
    items = list(parts.values()) if isinstance(parts, dict) else list(parts)
    by_id = {p.id: p for p in items}
    keepout_items = [p for p in items if getattr(p, "keepout", None) is not None]
    if not keepout_items:
        return []
    keepout_ids = {p.id for p in keepout_items}

    def _mesh_of(obj):
        return obj.mesh if hasattr(obj, "mesh") and obj.mesh is not None else obj.shape

    def _cad_of(obj):
        shape = getattr(obj, "shape", None)
        return shape if hasattr(shape, "distance") and not isinstance(shape, trimesh.Trimesh) else None

    # Strict validation of against / ignore before running any booleans (P1-3)
    for kp in keepout_items:
        spec = kp.keepout
        if spec.get("against") is not None:
            against = list(spec["against"])
            if not against:
                raise ValueError(f"{kp.id}: against must name at least one target part")
            unknown = [pid for pid in against if pid not in by_id]
            if unknown:
                raise ValueError(f"{kp.id}: unknown part(s) in against: {', '.join(unknown)}")
            bad_self = [pid for pid in against if pid == kp.id or pid in keepout_ids]
            if bad_self:
                raise ValueError(f"{kp.id}: against cannot target a keepout volume: {', '.join(bad_self)}")
        if spec.get("ignore"):
            unknown_ign = [pid for pid in spec["ignore"] if pid not in by_id]
            if unknown_ign:
                raise ValueError(f"{kp.id}: unknown part(s) in ignore: {', '.join(unknown_ign)}")

    physical_ids = [p.id for p in items if is_physical(p)]
    needed_ids = set(keepout_ids) | set(physical_ids)
    for kp in keepout_items:
        if kp.keepout.get("against"):
            needed_ids.update(kp.keepout["against"])

    manifolds = {} if manifolds is None else dict(manifolds)
    for pid in needed_ids:
        if pid not in manifolds and pid in by_id:
            mesh = _mesh_of(by_id[pid])
            manifolds[pid] = as_manifold(mesh.vertices, mesh.faces)

    eval_poses = poses if poses else [("rest", {})]
    eval_scope = scope or ("motion" if poses else "rest")

    def _xform_manifold(pid, mat):
        base = manifolds[pid]
        if mat is None:
            return base
        m = np.asarray(mat, dtype=float)
        return base.transform(m[:3, :])

    def _xform_mesh(pid, mat):
        mesh = _mesh_of(by_id[pid])
        if mat is None:
            return mesh
        m4 = np.eye(4, dtype=float)
        m = np.asarray(mat, dtype=float)
        m4[: m.shape[0], : m.shape[1]] = m
        return mesh.copy().apply_transform(m4)

    results = []
    for kp in keepout_items:
        spec = kp.keepout
        ignore = set(spec.get("ignore") or ())
        targets = (
            list(spec["against"])
            if spec.get("against") is not None
            else [pid for pid in physical_ids if pid not in ignore]
        )
        k_cad = _cad_of(kp)

        worst_overlap = 0.0
        worst_pose = None
        worst_offenders: list[dict] = []
        worst_offender_mats: list[tuple[str, np.ndarray | None]] = []
        min_clearance = float("inf")

        for pose_label, pose_mats in eval_poses:
            k_mat = pose_mats.get(kp.id)
            k_man = _xform_manifold(kp.id, k_mat)
            k_box = np.array(k_man.bounding_box()).reshape(2, 3)

            pose_overlap = 0.0
            pose_offenders = []
            pose_off_mats = []
            for tid in targets:
                t_obj = by_id[tid]
                t_mat = pose_mats.get(tid)
                t_man = _xform_manifold(tid, t_mat)
                t_box = np.array(t_man.bounding_box()).reshape(2, 3)

                ov_box = np.minimum(k_box[1], t_box[1]) - np.maximum(k_box[0], t_box[0])
                vol = 0.0
                if min(ov_box) >= 1e-6:
                    common = k_man ^ t_man
                    if common.status() != md.Error.NoError:
                        raise ValueError(f"Keepout boolean failed for {kp.id} × {tid}")
                    vol = max(0.0, float(common.volume()))
                if vol > OVERLAP_THRESHOLD:
                    pose_overlap += vol
                    min_clearance = 0.0
                    off = {"part": tid, "overlapMm3": round(vol, 4)}
                    if pose_label != "rest":
                        off["at"] = pose_label
                    pose_offenders.append(off)
                    pose_off_mats.append((tid, t_mat))
                else:
                    t_cad = _cad_of(t_obj)
                    if k_mat is None and t_mat is None and k_cad is not None and t_cad is not None:
                        dist = float(k_cad.distance(t_cad))
                    else:
                        lo = np.minimum(k_box[0], t_box[0])
                        hi = np.maximum(k_box[1], t_box[1])
                        search_len = float(np.linalg.norm(hi - lo)) + 1.0
                        dist = float(k_man.min_gap(t_man, search_len))
                    min_clearance = min(min_clearance, dist)

            if pose_overlap > worst_overlap:
                worst_overlap = pose_overlap
                worst_pose = pose_label
                worst_offenders = pose_offenders
                worst_offender_mats = pose_off_mats

        clearance_req = float(spec.get("clearanceMinMm", 0.0))
        effective_slack = float(clearance_slack) if (clearance_slack > 0 and min_clearance > 0.0) else 0.0
        ok = (worst_overlap <= OVERLAP_THRESHOLD) and (
            clearance_req <= 0.0 or min_clearance >= clearance_req - effective_slack - 1e-5
        )
        entry = {
            "id": kp.id,
            "label": getattr(kp, "label", kp.id),
            "kind": spec["kind"],
            "ok": bool(ok),
            "severity": spec.get("severity", "error"),
            "scope": eval_scope,
            "overlapMm3": round(worst_overlap, 4),
            "minClearanceMm": None if not math.isfinite(min_clearance) else round(min_clearance, 4),
            "clearanceMinMm": clearance_req,
            "offsetTolMm": float(spec.get("offsetTolMm", 0.0)),
            "offenders": worst_offenders,
        }
        if worst_pose and worst_pose != "rest":
            entry["worstPose"] = worst_pose
        if spec["kind"] == "cone":
            if worst_overlap <= OVERLAP_THRESHOLD:
                entry.update(vignettingPct=0.0, nominalVignettingPct=0.0, worstOffsetMm=[0.0, 0.0, 0.0])
            else:
                obstruct = trimesh.util.concatenate([_xform_mesh(tid, mat) for tid, mat in worst_offender_mats])
                entry.update(_compute_cone_vignetting(spec, obstruct))
        results.append(entry)
    return results


def split_spaces(spaces, x, y, w, h):
    # Subdivide every intersected free rectangle. The resulting free rectangles can overlap.
    free = []
    for a, b, u, v in spaces:
        if x >= a + u - 1e-7 or y >= b + v - 1e-7 or x + w <= a + 1e-7 or y + h <= b + 1e-7:
            free.append((a, b, u, v))
            continue
        if x > a + 1e-7:
            free.append((a, b, x - a, v))
        if x + w < a + u - 1e-7:
            free.append((x + w, b, a + u - x - w, v))
        if y > b + 1e-7:
            free.append((a, b, u, y - b))
        if y + h < b + v - 1e-7:
            free.append((a, y + h, u, b + v - y - h))
    return [
        (a, b, u, v)
        for i, (a, b, u, v) in enumerate(free)
        if not any(
            i != j
            and (i > j or (a, b, u, v) != (x, y, w, h))
            and x <= a
            and y <= b
            and x + w >= a + u
            and y + h >= b + v
            for j, (x, y, w, h) in enumerate(free)
        )
    ]


def pack(jobs, bed, gap, limit, blocks=(), reserve=0, margin=9):
    def key(p, n):
        a, b = p["stock"][:2]
        return -(a * b, max(a, b), min(a, b), a + b)[n]

    W, H, Z = bed
    edge = margin + reserve
    spacing = gap + 2 * reserve
    spaces0 = [(edge, edge, W - 2 * edge + spacing, H - 2 * edge + spacing)]
    clearance = max(gap, margin) + reserve
    for x0, y0, x1, y1 in blocks:
        # Occupied boxes extend by 'spacing' to the right and above.
        # Their physical footprint keeps at least 'edge' clearance around every blocked zone.
        spaces0 = split_spaces(
            spaces0,
            x0 + spacing - clearance,
            y0 + spacing - clearance,
            x1 - x0 + 2 * clearance - spacing,
            y1 - y0 + 2 * clearance - spacing,
        )
    best = None
    for order in range(4):
        plates = []
        result = {}
        for p in sorted(jobs, key=lambda o: key(o, order)):
            a, b, h = p["stock"]
            if h > Z + 1e-6:
                raise ValueError(f"{p['id']}: height {h:g} exceeds {Z:g} mm")
            material = p["material"]
            color = p.get("plateColor", p["color"]).upper()
            choice = None
            for index in range(len(plates) + 1):
                if index == len(plates):
                    plates.append([material, set(), list(spaces0)])
                stock, colors, spaces = plates[index]
                if stock != material or (limit and color not in colors and len(colors) >= limit):
                    continue
                for x, y, u, v in spaces:
                    for rot, (w, depth) in enumerate(
                        ((a + spacing, b + spacing), (b + spacing, a + spacing))
                    ):
                        if w > u + 1e-6 or depth > v + 1e-6:
                            continue
                        score = (min(u - w, v - depth), max(u - w, v - depth), y, x, rot)
                        if choice is None or score < choice[0]:
                            choice = (score, x, y, w, depth, rot)
                if choice is not None:
                    break
            if choice is None:
                raise ValueError(
                    f"{p['id']}: {p['stock']} will not fit bed {bed} with {edge:g} mm margin and keep-outs. "
                    'Turn it with print_rot, split it, or state process="cnc", "cut" or "buy" if nobody prints it'
                )
            _, x, y, w, depth, rot = choice
            plates[index][2] = split_spaces(spaces, x, y, w, depth)
            colors.add(color)
            result[p["id"]] = (index + 1, x, y, rot)
        quality = (len(plates), sum(len(b[1]) for b in plates))
        if best is None or quality < best[0]:
            best = quality, result
    count = best[0][0]
    by_id = {p["id"]: p for p in jobs}
    # Translate each set as a whole to improve bed adhesion and leave skirt space.
    for index in range(1, count + 1):
        boxes = {}
        for key_id, (n, x, y, rot) in best[1].items():
            if n != index:
                continue
            w, h = by_id[key_id]["stock"][:2]
            if rot:
                w, h = h, w
            boxes[key_id] = (x, y, x + w, y + h)
        dx = (W - min(p[0] for p in boxes.values()) - max(p[2] for p in boxes.values())) / 2
        dy = (H - min(p[1] for p in boxes.values()) - max(p[3] for p in boxes.values())) / 2
        for u, v in ((dx, dy), (dx, 0), (0, dy)):
            if all(
                x2 + u <= a - clearance + 1e-7
                or y2 + v <= b - clearance + 1e-7
                or x + u >= c + clearance - 1e-7
                or y + v >= d + clearance - 1e-7
                for x, y, x2, y2 in boxes.values()
                for a, b, c, d in blocks
            ):
                for key_id in boxes:
                    n, x, y, rot = best[1][key_id]
                    best[1][key_id] = (n, x + u, y + v, rot)
                break
    return count, best[1]


def layout(jobs, settings, gap, machine):
    """Return a plate count and transforms in the slicer's coordinate system."""
    origin = np.array([*machine["origin"], 0])
    limit = settings.get("colorLimit", 0)
    grouped = settings.get("assembled", False) and len(jobs) > 1
    if grouped:
        if len({p["material"] for p in jobs}) != 1:
            raise ValueError("Keeping the assembly together needs a single material")
        if limit and len({p["plateColor"].upper() for p in jobs}) > limit:
            raise ValueError("The assembly has more colors than one plate allows")
        lo = np.min([p["bounds"][0] for p in jobs], axis=0)
        hi = np.max([p["bounds"][1] for p in jobs], axis=0)
        if any(
            abs(p["bounds"][0][2] - lo[2]) > 0.0001 or any(p["printRot"]) or p["contactArea"] < 1e-4
            for p in jobs
        ):
            raise ValueError(
                "Printed as assembled, a part would float, lose its print orientation or lack a flat "
                "base. Arrange the parts one by one"
            )
        packable = [
            {
                **jobs[0],
                "id": "assembly",
                "stock": (hi - lo).tolist(),
                "pose": matrix(shift=-lo).tolist(),
            }
        ]
    else:
        packable = jobs
    count, placements = pack(
        packable, machine["bed"], gap, limit, machine["exclude"], machine["reserve"], machine["margin"]
    )
    poses = {}
    for p in packable:
        index, x, y, rot = placements[p["id"]]
        pose = matrix((0, 0, 90 * rot), origin + [x + rot * p["stock"][1], y, 0]) @ p["pose"]
        for part in jobs if grouped else [p]:
            poses[part["id"]] = (index, pose.tolist())
    return count, poses


def underside(corners):
    """Of triangles as they lie on the bed: the area touching it, the area that hangs free, and the height
    where that begins.

    45° prints without support. Rounded and chamfered edges come out a little flatter in places, so 5° more
    are allowed, and up to 1.5 mm above the bed everything steeper than 25°. The first layer covers what is
    lower than 0.3 mm. Short bridges, such as the top of a sideways screw hole, do not count either.
    """
    height = corners[:, :, 2] - corners[:, :, 2].min()
    cross = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    double = np.linalg.norm(cross, axis=1)
    top = height.max(axis=1)
    flat = top < 0.002
    limit = np.where(top < 1.5, math.cos(math.radians(25)), math.cos(math.radians(40)))
    free = (top > 0.3) & (-cross[:, 2] > limit * double) & (double > 0)
    if free.any():
        free &= ~bridged(corners, free)
    start = float(height[free].min()) if free.any() else 0.0
    return float(double[flat].sum() / 2), float(double[free].sum() / 2), start


def bridged(corners, free):
    """Which free triangles belong to surfaces that print well without help.

    Each connected surface is held where a wall goes down from its rim. Every point has to be close to such
    a place, and a rim over nothing must be short, because its outline is printed into the air.
    """
    import shapely
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    mesh = trimesh.Trimesh(corners.reshape(-1, 3), np.arange(len(corners) * 3).reshape(-1, 3))
    pairs, edges = mesh.face_adjacency, mesh.vertices[mesh.face_adjacency_edges]
    both = free[pairs].all(axis=1)
    link = coo_matrix((np.ones(both.sum()), pairs[both].T), shape=(len(free), len(free)))
    group = connected_components(link, directed=False)[1]
    rim = free[pairs[:, 0]] != free[pairs[:, 1]]
    pairs, edges = pairs[rim], edges[rim]
    first = free[pairs[:, 0]]
    surface, wall = np.where(first, *pairs.T), np.where(first, *pairs.T[::-1])
    held = corners[wall, :, 2].mean(axis=1) < edges[:, :, 2].mean(axis=1)
    lines = shapely.linestrings(edges[:, :, :2])
    easy = np.zeros(len(free), bool)
    for key in np.unique(group[free]):
        around = group[surface] == key
        support = shapely.multilinestrings(lines[around & held])
        if support.is_empty:
            continue
        faces = corners[group == key][:, :, :2]
        middle = (faces + np.roll(faces, 1, axis=1)) / 2
        points = np.concatenate((faces, middle, faces.mean(axis=1, keepdims=True)), axis=1)
        reach = shapely.distance(shapely.points(points.reshape(-1, 2)), support).max()
        loose = shapely.line_merge(shapely.multilinestrings(lines[around & ~held]))
        longest = max(shapely.length(shapely.get_parts(loose)), default=0)
        easy[group == key] = reach <= LEDGE or (reach <= BRIDGE / 2 and longest <= BRIDGE)
    return easy


def lay_out(d):
    jobs = []
    ids = d.settings.get("printIds")
    for p in d.parts.values():
        if not is_manufactured(p):
            continue
        pose = matrix(p.print_rot)
        posed = p.mesh.copy().apply_transform(pose)
        p.info["stock"] = posed.extents.tolist()
        if is_printable(p):
            pose[:3, 3] = -posed.bounds[0]
            p.info["pose"] = pose.tolist()
            defaults = d.printing.get(p.id)
            options = d.settings.get("sliceOverrides", {})
            p.info["designSetup"] = defaults
            p.info["setup"] = (
                {**(defaults or {"walls": 3, "infill": 20, "layer": 0.2}), **options}
                if options
                else defaults
            )
            base, area, start = underside(posed.triangles)
            p.info.update(contactArea=base, overhangArea=area, overhangStart=start)
            if ids is None or p.id in ids:
                jobs.append(p.info)
    from .printers import preflight, warning_texts

    for job in jobs:
        job["plateColor"] = d.settings.get("singleColor") or job["color"]
    count, plan = layout(jobs, d.settings, d.gap, d.machine)
    for key, (index, mat) in plan.items():
        d.parts[key].info.update(bed=index, placement=mat)
    d.print_hints = preflight(jobs, d.settings, d.machine, d.t, parts=d.parts) if jobs else []
    d.warnings = warning_texts(d.print_hints, d.parts, d.t)
    return count
