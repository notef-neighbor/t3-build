"""Optional small-strain isotropic linear elasticity. N, mm, MPa.

The stiffness of a study is factorised once. Three loads of 1 N at the loaded site then give, for every node,
a stress and a displacement that are linear in the force f, and so the six numbers of a quadratic form Q with
vm² = fᵀQf. So any force at that site is a multiplication, on the page too, and a load that moves to another
site is one more solve with the same factors.

The stress is read at the corners of the tetrahedra and averaged at each node, not read at their centroids:
bending is largest at the surface, which no centroid reaches.
"""

from __future__ import annotations

import base64
from collections import OrderedDict
import gzip
import math
from numbers import Real
from pathlib import Path
import re
import signal
import threading
import time

import numpy as np

from . import materials
from .answer import Say, japanese
from .scene import face, read

PAIRS = np.array([[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]])  # the order xx, yy, zz, xy, xz, yz in Q and in a stress
TWICE = np.array([1, 1, 1, 2, 2, 2])  # xy, xz and yz stand for two numbers of a symmetric tensor
KGF = 9.80665  # N per kg of load
WEAKER = 1.20  # how much more stress another direction must cause to be worth a warning. 1.1 to 1.5 is sensible
MOVED_SHARE = 0.02  # a moved load covers at most this part of the surface, on a palm-sized case about a fingertip
ALIKE = 0.7  # cosine of 45°. Faces that turn less than this from each other form one place
TOUCH_MM = 0.1  # what the meshes of two parts that touch may be apart. Curved faces are off by up to 0.055 mm
CACHED_MODELS = 2  # factorised studies kept in memory. A large one takes about 0.4 GB


def tetrahedra(path, size):
    try:
        import gmsh
        import skfem  # noqa: F401  Used below. Report both at once.
    except ImportError as exc:
        raise ValueError("Strength studies need the packages gmsh and scikit-fem") from exc

    # gmsh.initialize() resets POSIX SIGPIPE from Python's SIG_IGN to SIG_DFL, which can
    # terminate the process with exit 141 when an HTTP/Studio socket closes later in-process.
    save_sigpipe = hasattr(signal, "SIGPIPE") and threading.current_thread() is threading.main_thread()
    prev_sigpipe = signal.getsignal(signal.SIGPIPE) if save_sigpipe else None
    gmsh.initialize([], readConfigFiles=False, interruptible=False)
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("General.NumThreads", 1)
        gmsh.model.add("part")
        gmsh.model.occ.importShapes(str(path))
        gmsh.model.occ.synchronize()
        if len(gmsh.model.getEntities(3)) != 1:
            raise ValueError("FEA requires a single STEP solid")
        gmsh.option.setNumber("Mesh.MeshSizeMax", size)
        gmsh.option.setNumber("Mesh.MeshSizeMin", size * 0.65)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
        gmsh.model.mesh.generate(3)
        ids, xyz, _ = gmsh.model.mesh.getNodes()
        _, elements = gmsh.model.mesh.getElementsByType(4)
        order = np.argsort(ids)
        return xyz.reshape(-1, 3), order[np.searchsorted(ids[order], elements.reshape(-1, 4))]
    finally:
        try:
            gmsh.finalize()
        finally:
            if save_sigpipe and prev_sigpipe is not None:
                signal.signal(signal.SIGPIPE, prev_sigpipe)


class StudyNotFound(ValueError):
    """The project has no such study, or not with the mesh that a new solve needs."""


def _area_vectors(triangles):
    return np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]) / 2


def _normals(triangles):
    vectors = _area_vectors(triangles)
    return vectors / np.linalg.norm(vectors, axis=1)[:, None]


def _skin(mesh):
    """(facet, its tetrahedron, its nodes in an order that faces away from that) of the whole surface."""
    surface = mesh.boundary_facets()
    owner = mesh.f2t[0, surface]
    faces = mesh.facets[:, surface].T.copy()
    # Facet indices are sorted, so orient each face away from its tetrahedron's fourth node.
    apex = mesh.t[:, owner].sum(axis=0) - faces.sum(axis=1)
    corners = mesh.p.T[faces]
    inward = np.einsum("ij,ij->i", _area_vectors(corners), mesh.p.T[apex] - corners[:, 0]) > 0
    faces[inward] = faces[inward][:, [0, 2, 1]]
    return surface, owner, faces


def _away(triangles, point):
    from trimesh.triangles import closest_point

    return np.linalg.norm(closest_point(triangles, np.tile(point, (len(triangles), 1))) - point, axis=1)


def _around(nodes, faces, point, away):
    """The face with the least `away` and all that are connected to it and face alike, so never the back of a thin wall.

    Nearest first, with the distance of their centres from the point. Faces that are infinitely far away stay out.
    """
    from scipy.sparse import csr_matrix
    from scipy.sparse.csgraph import connected_components

    hit, corners = int(away.argmin()), nodes[faces]
    normals = _normals(corners)
    alike = np.flatnonzero(np.isfinite(away) & (normals @ normals[hit] > ALIKE))
    rows = np.repeat(np.arange(len(alike)), 3)
    touch = csr_matrix((np.ones(len(rows)), (rows, faces[alike].ravel())), (len(alike), len(nodes)))
    _, group = connected_components(touch @ touch.T, directed=False)
    alike = alike[group == group[np.searchsorted(alike, hit)]]
    distance = np.where(alike == hit, -1, np.linalg.norm(corners[alike].mean(axis=1) - point, axis=1))
    order = distance.argsort(kind="stable")
    return alike[order], distance[order]


def _against(points, normals, other):
    """Whether the surface of another mesh passes by each point, in the plane that its normal says."""
    corners = np.asarray(other.triangles)
    low, high, found = corners.min(axis=1) - TOUCH_MM, corners.max(axis=1) + TOUCH_MM, np.zeros(len(points), bool)
    for i in np.flatnonzero(((points >= low.min(axis=0)) & (points <= high.max(axis=0))).all(axis=1)):
        close = ((points[i] >= low) & (points[i] <= high)).all(axis=1)
        close[close] = np.abs(other.face_normals[close] @ normals[i]) > ALIKE
        found[i] = close.any() and _away(corners[close], points[i]).min() <= TOUCH_MM
    return found


def patch(mesh, site, others=None):
    """The boundary triangles of a Site. `others` has the meshes of the other parts, for `touch`."""
    if not site.near and not site.touch:
        return _flat(mesh, site)
    surface, _, faces = _skin(mesh)
    nodes, corners = mesh.p.T, mesh.p.T[faces]
    normals = _normals(corners)
    facing = np.ones(len(faces), bool)
    if site.normal:
        facing = normals @ np.divide(site.normal, np.linalg.norm(site.normal)) > ALIKE
    if site.near:
        point, radius = np.array(site.near[0]), site.near[1]
        away = np.where(facing, _away(corners, point), np.inf)
        if away.min() > radius:
            raise ValueError(f"{site.body}: no surface lies within {radius:g} mm of {list(site.near[0])}")
        found, distance = _around(nodes, faces, point, away)
        picked = found[distance <= radius]
        area = float(np.linalg.norm(_area_vectors(corners[picked]), axis=1).sum())
        expected = math.pi * radius**2
        if area > 1.5 * expected:
            suggested = max(0.2, round(min(radius, math.sqrt(expected / 2)), 2))
            raise ValueError(
                f"{site.body}: mesh is too coarse for near=({list(site.near[0])}, {radius:g} mm) "
                f"(picked {area:.2f} mm² vs requested {expected:.2f} mm²). Use a smaller size= (e.g. size={suggested:g} mm)."
            )
        return surface[picked]
    if site.touch not in (others or {}):
        raise ValueError(f"{site.body}: unknown part {site.touch!r} in touch=")
    # The centre of a triangle can be off a curved face, and its corners beyond the edge of the other part.
    points = np.concatenate([corners.mean(axis=1)[:, None], corners], axis=1).reshape(-1, 3)
    other = others[site.touch]
    close = _against(points, np.repeat(normals, 4, axis=0), other).reshape(-1, 4)
    found = facing & (close[:, 0] | close[:, 1:].all(axis=1))
    if not found.any():
        raise ValueError(f"{site.body}: no surface lies against {site.touch}. Close the gap between them, try a smaller size=, or use near=(point, radius)")
    area = float(np.linalg.norm(_area_vectors(corners[found]), axis=1).sum())
    oc, on = np.asarray(other.triangles), np.asarray(other.face_normals)
    sel_tri, sel_n = corners[found], normals[found]
    lo, hi = sel_tri.min(axis=(0, 1)) - TOUCH_MM, sel_tri.max(axis=(0, 1)) + TOUCH_MM
    cand = ((oc.max(axis=1) >= lo) & (oc.min(axis=1) <= hi)).all(axis=1)
    if cand.any():
        sel_lo, sel_hi = sel_tri.min(axis=1) - TOUCH_MM, sel_tri.max(axis=1) + TOUCH_MM
        op, on_c = oc[cand].mean(axis=1), on[cand]
        hit_o = np.zeros(len(op), bool)
        for i in range(len(op)):
            near_s = ((op[i] >= sel_lo) & (op[i] <= sel_hi)).all(axis=1)
            near_s[near_s] = np.abs(sel_n[near_s] @ on_c[i]) > ALIKE
            hit_o[i] = near_s.any() and _away(sel_tri[near_s], op[i]).min() <= TOUCH_MM
        other_area = float(np.linalg.norm(_area_vectors(oc[cand][hit_o]), axis=1).sum())
        if other_area > 0 and area > 1.5 * other_area:
            raise ValueError(
                f"{site.body}: mesh is too coarse for touch={site.touch!r} "
                f"(picked {area:.2f} mm² vs mating face {other_area:.2f} mm²). Use a smaller size=."
            )
    return surface[found]


def _flat(mesh, site):
    """The outermost flat face in the direction of the normal of a Site."""
    axis = int(np.argmax(np.abs(site.normal)))
    edges = mesh.boundary_facets()
    xyz = mesh.p.T[mesh.facets[:, edges].T]
    val = (np.max if site.normal[axis] > 0 else np.min)(mesh.p[axis])
    mask = (abs(xyz[:, :, axis] - val) < 1e-5).all(axis=1)
    side = f"{'+' if site.normal[axis] > 0 else '-'}{'xyz'[axis]}"
    if not mask.any():
        raise ValueError(
            f"{site.body}: the part has no flat face at its {side} end. "
            'Name the place as dict(near=((x, y, z), radius)) or dict(touch="part")'
        )
    if site.patch:
        low, high = site.patch
        center = xyz.mean(1)
        inside = mask & ((center >= low) & (center <= high)).all(1)
        if not inside.any():
            lower, upper = (np.round(end(xyz[mask], axis=(0, 1)), 2).tolist() for end in (np.min, np.max))
            raise ValueError(
                f"{site.body}: the box {list(low)} to {list(high)} misses the {side} face, "
                f"which spans {lower} to {upper}. Move the box, or try a smaller size="
            )
        mask = inside
    return edges[mask]


TARGET_SF = 2.0
VERDICTS = {
    "pass": Say("Estimated pass", "合格見込み"),
    "review": Say("Review required", "要確認"),
    "marginal": Say("Marginal", "余裕小"),
    "weak": Say("Likely weak", "強度不足の恐れ"),
    "notEvaluated": Say("Strength not evaluated", "強度は未評価"),
}


def strength(material, peak, p95, young=None) -> dict:
    """Yield, safety factor, linear strain and verdict for the stresses of a study.

    Without a known yield — or when linearized strain exceeds small-strain validity — there is no passing verdict.
    """
    peak, p95, name = max(float(peak), 1e-4), max(float(p95), 1e-4), (material or "").strip()
    # The peak decides. The filtered stress leaves single hot corners of the mesh out and is only a reference.
    filtered = max(p95, 0.72 * peak)
    found = materials.find(name)
    limit = found and found.yield_mpa
    linear_limit_pct = (
        found.linear_strain_limit_pct
        if (found is not None and found.linear_strain_limit_pct is not None)
        else 5.0
    )
    young_val = float(young) if (young is not None and float(young) > 0) else None
    peak_strain_pct = round(100.0 * peak / young_val, 2) if young_val is not None else None
    p95_strain_pct = round(100.0 * p95 / young_val, 2) if young_val is not None else None
    exceeds_linear = peak_strain_pct is not None and peak_strain_pct > linear_limit_pct
    strain_regime = (
        ("large_strain_nonlinear" if exceeds_linear else "small_strain_linear")
        if peak_strain_pct is not None
        else None
    )
    result = dict(
        yieldMpa=limit,
        targetSf=TARGET_SF,
        filteredStress=round(filtered, 2),
        safetyFactor=None,
        filteredSafetyFactor=None,
        peakPctStrength=None,
        peakStrainPct=peak_strain_pct,
        p95StrainPct=p95_strain_pct,
        linearStrainLimitPct=linear_limit_pct,
        strainRegime=strain_regime,
    )
    if limit is None:
        known = materials.knowing("yield_mpa")
        verdict, reason = "notEvaluated", Say(
            f"No yield strength is known for {f'the material {name!r}' if name else 'this part, because it names no material'}, "
            f"so stress and deflection are calculated, but not whether the part holds. Known materials: {known}.",
            f"{f'材料 {name!r}' if name else '材料が指定されていないため、この部品'} の降伏強度が分かりません。応力とたわみは計算しましたが、"
            f"耐えられるかどうかは判定していません。強度が分かる材料: {known}。",
        )
    else:
        factor, reference = limit / peak, limit / filtered
        verdict = (
            "pass" if factor >= TARGET_SF else "review" if reference >= TARGET_SF else "marginal" if factor >= 1 else "weak"
        )
        reason = "" if verdict != "review" else Say(
            f"Only the filtered value ({reference:.2f}×) reaches {TARGET_SF:.1f}×. The peak does not. "
            "Inspect the peak corner before printing.",
            f"目標の {TARGET_SF:.1f}× に届くのは平滑化した値（{reference:.2f}×）だけで、最大応力では届きません。印刷の前に、応力が最大の角を確かめてください。",
        )
        result.update(safetyFactor=round(factor, 2), filteredSafetyFactor=round(reference, 2),
                      peakPctStrength=round(min(999.0, 100 * peak / limit), 1))  # fmt: skip

    # B1 honesty gate: linear small-strain elasticity cannot issue a passing/marginal verdict
    # when linearized strain exceeds the small-strain validity limit (e.g. >5% on TPU 95A).
    if exceeds_linear and verdict != "weak":
        mat_label = found.name if found is not None else (name or "this material")
        verdict = "notEvaluated"
        reason = Say(
            f"Peak linear strain is {peak_strain_pct:.1f}% (p95 {p95_strain_pct:.1f}%), exceeding the "
            f"{linear_limit_pct:.1f}% small-strain linear-elasticity limit for {mat_label}. "
            "Hyperelastic / large-deformation strength is not evaluated by linear FEA.",
            f"最大線形ひずみは {peak_strain_pct:.1f}%（95%値 {p95_strain_pct:.1f}%）で、{mat_label} の微小ひずみ線形弾性の上限 "
            f"{linear_limit_pct:.1f}% を超えています。大変形・超弾性強度は線形 FEA では未評価です。",
        )
        result.update(safetyFactor=None, filteredSafetyFactor=None, peakPctStrength=None)

    result.update(verdict=verdict, verdictText=VERDICTS[verdict], reason=reason)
    return {**result, "ja": japanese(result)}


# The load as a variable --------------------------------------------------------------------------------


def von_mises(q, force):
    """The stress of each row of Q for a force, or for each row of many forces."""
    f = np.asarray(force, float)
    return np.sqrt(np.maximum((f[..., PAIRS[0]] * f[..., PAIRS[1]] * TWICE) @ q.T, 0))


def weakest(q):
    """(direction, MPa per N): the unit force that causes the highest stress anywhere, the largest eigenvalue of all Q."""
    values, vectors = np.linalg.eigh(q[:, [[0, 3, 4], [3, 1, 5], [4, 5, 2]]])
    worst = int(values[:, -1].argmax())
    return vectors[worst, :, -1], math.sqrt(values[worst, -1])


def quadratic(unit_stress):
    """Q[node] of the deviatoric stresses [node, load] of three unit loads."""
    return 1.5 * (unit_stress[:, PAIRS[0]] * unit_stress[:, PAIRS[1]]) @ TWICE


class Model:
    """A study without its load: mesh, support and, after factorise(), everything that a solve needs."""

    def __init__(self, nodes, cells, case, others=None):
        from skfem import Basis, ElementTetP2, ElementVector, MeshTet

        from .scene import Site

        self.mesh = MeshTet(nodes.T.copy(), cells.T.copy()).remove_unused_nodes()
        self.fixed, self.loaded = (
            patch(self.mesh, case[key] if isinstance(case[key], Site) else face(case.get("id", ""), case[key]), others)
            for key in ("fixed", "loaded")
        )
        if np.intersect1d(self.fixed, self.loaded).size:
            raise ValueError("Fixed and loaded faces overlap")
        self.size = case["size"]
        self.element = ElementVector(ElementTetP2())
        self.basis = Basis(self.mesh, self.element, intorder=2)

    def factorise(self, young, poisson):
        from scipy.sparse.linalg import splu
        from skfem import asm
        from skfem.models.elasticity import lame_parameters, linear_elasticity

        lame = lame_parameters(young, poisson)
        stiffness = asm(linear_elasticity(*lame), self.basis).tocsr()
        self.held = self.basis.get_dofs(facets=self.fixed).all()
        self.free = self.basis.complement_dofs(self.held)
        # Positive definite, so no pivoting is needed. This ordering halves time and memory of the default one.
        self.factors = splu(stiffness[self.free][:, self.free].tocsc(), permc_spec="MMD_AT_PLUS_A",
                            diag_pivot_thresh=0.0, options={"SymmetricMode": True})  # fmt: skip
        self.support = stiffness[self.held]
        axis = np.empty(self.basis.N, int)
        for i, dofs in enumerate(self.basis.split_indices()):
            axis[dofs] = i
        self.held_axis = axis[self.held]
        self.shear = lame[1]
        self._corners()
        self.surface, self.owner, self.faces = _skin(self.mesh)

    def _corners(self):
        """How the stress at the nodes follows from the displacement: the slope of each shape function at each corner."""
        from scipy.sparse import csr_matrix
        from skfem.refdom import RefTet

        mesh, cells = self.mesh, self.mesh.t.shape[1]
        square = np.concatenate([np.ones((cells, 4, 1)), mesh.p.T[mesh.t.T]], axis=2)
        inverse = np.linalg.inv(square)
        toward = inverse[:, 1:].transpose(0, 2, 1)  # [cell, corner, axis], the slope of each barycentric coordinate
        slopes = np.zeros((cells, 4, 10, 3))
        # A quadratic shape function is λ(2λ - 1) at a corner of the cell and 4λμ in the middle of an edge.
        for corner in range(4):
            slopes[:, corner, :4] = -toward
            slopes[:, corner, corner] = 3 * toward[:, corner]
            for edge, ends in enumerate(RefTet.edges):
                if corner in ends:
                    slopes[:, corner, 4 + edge] = 4 * toward[:, ends[0] + ends[1] - corner]
        self.slopes = slopes
        self.cell_dofs = np.concatenate([self.basis.nodal_dofs[:, mesh.t], self.basis.edge_dofs[:, mesh.t2e]], axis=1)
        volumes = np.repeat(np.abs(np.linalg.det(square)), 4)
        nodes = mesh.t.T.ravel()
        shares = volumes / np.bincount(nodes, volumes)[nodes]
        self.average = csr_matrix((shares, (nodes, np.arange(len(nodes)))), (mesh.p.shape[1], len(nodes)))

    def unit_stress(self, moved):
        """[node, load, 6] deviatoric stress for displacements[dof, load], averaged over the cells around each node by volume."""
        found = np.empty((self.mesh.p.shape[1], moved.shape[1], 6))
        for load, u in enumerate(moved.T):
            slope = np.einsum("tcka,bkt->tcab", self.slopes, u[self.cell_dofs], optimize=True)
            sigma = self.shear * (slope[:, :, PAIRS[0], PAIRS[1]] + slope[:, :, PAIRS[1], PAIRS[0]])
            sigma[:, :, :3] -= sigma[:, :, :3].mean(axis=2, keepdims=True)
            found[:, load] = self.average @ sigma.reshape(-1, 6)
        return found

    def press(self, facets):
        """1 N along x, y and z, spread evenly over the facets → (stress[node, load, 6], displacement[dof, load], reaction[load])."""
        from skfem import FacetBasis, LinearForm, asm
        from skfem.helpers import sym_grad

        spread = FacetBasis(self.mesh, self.element, facets=facets, intorder=2)
        area = spread.dx.sum()
        loads = np.stack([asm(LinearForm(lambda v, w, i=i: v[i] / area), spread) for i in range(3)], axis=1)
        moved = np.zeros_like(loads)
        moved[self.free] = self.factors.solve(loads[self.free])
        pull = self.support @ moved - loads[self.held]
        reaction = np.stack([np.bincount(self.held_axis, pull[:, i], 3) for i in range(3)])
        if not np.isfinite(moved).all() or np.linalg.norm(reaction + np.eye(3), axis=1).max() > 1e-5:
            raise ValueError("Unbalanced reactions. Review constraints and mesh.")
        return self.unit_stress(moved), moved, reaction

    def at_nodes(self, moved):
        """[node, load, axis] of the displacement at the corners of the tetrahedra."""
        return moved[self.basis.nodal_dofs].transpose(1, 2, 0)

    def site(self, facets):
        """Centre, area and contour, as segments, of a region of the surface."""
        corners = self.mesh.p.T[self.mesh.facets[:, facets].T]
        areas = np.linalg.norm(_area_vectors(corners), axis=1)
        edges, uses = np.unique(self.mesh.facets[:, facets].T[:, [[0, 1], [1, 2], [0, 2]]].reshape(-1, 2),
                                axis=0, return_counts=True)  # fmt: skip
        return dict(origin=(areas @ corners.mean(axis=1) / areas.sum()).tolist(), area=float(areas.sum()),
                    outline=np.round(self.mesh.p.T[edges[uses == 1]], 3).tolist())  # fmt: skip

    def footprint(self, point):
        """The facets under a load that moved to a point: connected, facing alike, and not on the support."""
        nodes = self.mesh.p.T
        gap = np.maximum(nodes.min(axis=0) - point, point - nodes.max(axis=0)).max()
        corners = nodes[self.faces]
        away = _away(corners, point) if gap <= self.size else np.full(len(corners), np.inf)
        # The exact part may bulge out of its mesh, but never by the size of an element.
        if away.min() > self.size:
            raise ValueError("loadOriginMm is not on the surface of the part")
        free = np.where(np.isin(self.surface, self.fixed), np.inf, away)
        if free.min() > away.min() + 1e-6:
            raise ValueError("loadOriginMm is on the fixed face, where a load does nothing")
        near, _ = _around(nodes, self.faces, point, free)
        areas = np.linalg.norm(_area_vectors(corners), axis=1)
        wanted = min(self.site(self.loaded)["area"], MOVED_SHARE * areas.sum())
        return self.surface[near[: np.searchsorted(areas[near].cumsum(), wanted) + 1]]


# What the numbers mean --------------------------------------------------------------------------------


def _entry(code, say, **more):
    return {"code": code, **more, "en": str(say), "ja": say.ja}


def _load_kg(stress_per_newton, limit):
    """The estimated load at which yielding starts, to two significant figures."""
    return float(f"{limit / stress_per_newton / KGF:.2g}") if limit else None


def _plain(value, digits=2):
    value = float(f"{value:.{digits}g}")
    return f"{value:,.0f}" if value >= 10 ** (digits - 1) else f"{value:g}"


def assess(case, model, q, facets, force, *, displacement=None) -> dict:
    """Everything that a force on these facets says about the part."""
    force = np.asarray(force, float)
    newtons = float(np.linalg.norm(force))
    towards, von = force / newtons, von_mises(q, force)
    peak = float(von.max())
    p95 = float(np.percentile(von, 95))
    young = float(case.get("young") or 0.0)
    judged = strength(case.get("material"), peak, p95, young=young if young > 0 else None)
    limit, fix, load = judged["yieldMpa"], model.site(model.fixed), model.site(facets)
    peak_strain_pct = judged["peakStrainPct"]
    linear_limit_pct = judged["linearStrainLimitPct"]
    exceeds_linear = judged["strainRegime"] == "large_strain_nonlinear"
    # Never extrapolate a linear yield load when strength is notEvaluated or when yield itself
    # lies beyond small-strain linear validity (e.g. TPU Shore 95A: 20 MPa / 26 MPa = 77% >> 5%).
    yield_beyond_linear = bool(limit and young > 0 and (100.0 * limit / young) > linear_limit_pct + 1e-6)
    report_yield = bool(limit) and judged["verdict"] != "notEvaluated" and not yield_beyond_linear

    weak, weak_peak = weakest(q)
    # A force and its opposite cause the same stress. Prefer the one that the study leans to.
    lean = weak @ towards
    weak = weak * np.sign(lean if abs(lean) > 1e-6 else weak[np.abs(weak).argmax()])
    ratio = weak_peak * newtons / peak
    holds = _load_kg(peak / newtons, limit) if report_yield else None
    weak_holds = _load_kg(weak_peak, limit) if report_yield else None
    notice, warnings = "", []
    if ratio >= WEAKER:
        way = ", ".join(f"{x + 0.0:.2f}" for x in np.round(weak, 2))
        notice = Say(
            f"This place is weaker in another direction. Along ({way}) the same force causes {ratio:.1f}× the stress"
            + (f", and the part starts to yield around ~{_plain(weak_holds)} kg (estimate)." if report_yield else "."),
            f"この場所には、もっと弱い向きがあります。({way}) の向きでは、同じ力で応力が {ratio:.1f} 倍になります。"
            + (f"その向きでは約 {_plain(weak_holds)} kg で変形し始めます（目安）。" if report_yield else ""),
        )
        warnings.append(_entry("weaker_direction", notice, params=dict(
            direction=weak.tolist(), ratio=round(ratio, 2), yieldLoadKg=weak_holds)))  # fmt: skip

    stiffness = round(newtons / max(float(displacement), 1e-9), 3) if displacement is not None else None
    # P2 geometric nonlinearity check: slender beams (e.g. thin TPU strip) can rotate/deflect
    # far beyond linear small-deflection assumptions even when local strain stays modest.
    if displacement is not None:
        extents = np.ptp(model.mesh.p, axis=1)
        max_span, min_span = float(extents.max()), float(extents.min())
        if max_span > 0 and (float(displacement) > 0.05 * max_span or (min_span > 0 and float(displacement) > 0.5 * min_span)):
            defl_msg = Say(
                f"Large deflection ({float(displacement):.2f} mm on a {min_span:.1f}–{max_span:.1f} mm part): "
                "geometric nonlinearity (large rotations / stress stiffening) is not modeled by linear static FEA.",
                f"大きなたわみ（{min_span:.1f}–{max_span:.1f} mm の部品で {float(displacement):.2f} mm）: "
                "幾何学的非線形（大変形・応力剛化）は線形静解析では計算されていません。",
            )
            warnings.append(_entry(
                "large_deflection", defl_msg,
                params=dict(displacementMm=round(float(displacement), 3), minSpanMm=round(min_span, 2), maxSpanMm=round(max_span, 2)),
            ))

    not_evaluated = []
    if limit is None:
        not_evaluated.append(_entry("unknown_yield_strength", judged["reason"], what="yieldLoadKg"))
    if exceeds_linear and judged["verdict"] == "notEvaluated":
        not_evaluated.append(_entry(
            "large_strain_hyperelastic", judged["reason"], what="largeDeformationStrength",
            peakStrainPct=peak_strain_pct, linearStrainLimitPct=linear_limit_pct,
        ))
    elif yield_beyond_linear and judged["verdict"] != "notEvaluated":
        extrap_msg = Say(
            f"Yield load is not extrapolated because {case.get('material') or 'this material'} reaches its "
            f"{linear_limit_pct:.1f}% linear-elastic strain limit well before yield ({limit:g} MPa).",
            f"{case.get('material') or 'この材料'} は降伏（{limit:g} MPa）より前に線形弾性上限（{linear_limit_pct:.1f}%）に"
            "達するため、降伏荷重の線形外挿は未評価です。",
        )
        not_evaluated.append(_entry("yield_load_nonlinear", extrap_msg, what="yieldLoadKg"))

    result = dict(
        judged,
        peak=peak,
        p95=p95,
        **({} if stiffness is None else {"stiffnessNPerMm": stiffness}),
        appliedLoadN=round(newtons, 4),
        appliedLoadKg=round(newtons / KGF, 4),
        peakPct=round(100 * peak / limit, 1) if (limit and judged["verdict"] != "notEvaluated") else None,
        yieldLoadKg=holds,
        yieldText=Say(f"Starts to yield around ~{_plain(holds)} kg (estimate)", f"約 {_plain(holds)} kg で変形し始める（目安）")
        if report_yield else "",
        weakestDir=weak.tolist(),
        weakestPeakMpaPerN=weak_peak,
        weakestRatio=round(ratio, 2),
        weakestYieldLoadKg=weak_holds,
        weakestNotice=notice,
        loadOriginMm=load["origin"],
        loadDir=towards.tolist(),
        loadAreaMm2=load["area"],
        loadOutlineMm=load["outline"],
        loadLabel=case.get("load_label") or Say("Load", "荷重"),
        fixOriginMm=fix["origin"],
        fixOutlineMm=fix["outline"],
        fixLabel=case.get("fix_label") or Say("Fixed", "固定"),
        disclaimer=Say(
            "Calculated estimate, not verified by a test. The peak depends on the mesh, and the weakness between "
            "printed layers, infill and impact are not modeled.",
            "計算による目安で、実物の試験では確かめていません。最大応力はメッシュの細かさで変わり、"
            "印刷の層の間の弱さ・充填率・衝撃は計算に入っていません。",
        ),
        notEvaluated=not_evaluated,
        warnings=warnings,
    )  # fmt: skip
    return {**result, "ja": japanese(result)}


def solve(path, case, volume, others=None):
    E, h = case["young"], case["size"]
    nu = case.get("poisson")
    if nu is None:
        known = materials.find(case.get("material"))
        nu = known.poisson if (known is not None and known.poisson is not None) else 0.33
        case = {**case, "poisson": nu}
    force = np.array(case["force"])
    if not (E > 0 and -1 < nu < 0.499 and h > 0 and np.linalg.norm(force) > 0):
        raise ValueError("Check E, poisson ratio, target size and force")
    study = case.get("label") or "Strength study"
    part = case.get("id") or Path(path).stem

    def mesh_limit(reason, ratio):
        # Element count scales roughly with inverse cell volume. Allow some
        # margin for curvature and boundary refinement on the next attempt.
        suggested = math.ceil(10 * h * max(1.25, 1.1 * ratio ** (1 / 3))) / 10
        return ValueError(f"{study} ({part}): {reason}. Try size={suggested:g} mm or simplify the part.")

    if volume / h**3 > 3000:
        raise mesh_limit("estimated mesh exceeds the workstation limit", volume / h**3 / 3000)
    xyz, cells = tetrahedra(path, h)
    if len(cells) > 20000:
        raise mesh_limit(f"{len(cells)} tetrahedra exceed the 20000 element limit", len(cells) / 20000)
    if len(cells) < 2:
        raise ValueError(f"{study} ({part}): {len(cells)} tetrahedra. Try a smaller size={h / 2:g} mm.")
    model = Model(xyz, cells, case, others)
    basis = model.basis
    if basis.N > 85000:
        raise mesh_limit(f"{basis.N} degrees of freedom exceed the 85000 memory limit", basis.N / 85000)
    error = float(abs(basis.dx.sum() / volume - 1))
    if error > 0.04:
        raise ValueError("Volume mesh deviates by >4% from CAD. Refine the study.")
    model.factorise(E, nu)
    unit_stress, moved, reaction = model.press(model.loaded)
    q = quadratic(unit_stress)
    disp_max = float(np.linalg.norm((moved @ force).reshape(-1, 3), axis=1).max())
    judged = assess(case, model, q, model.loaded, force, displacement=disp_max)
    unit, nodes, mesh = model.at_nodes(moved), model.mesh.p.T, model.mesh
    result = dict(
        case,
        elements=len(cells),
        dofs=int(basis.N),
        area=judged["loadAreaMm2"],
        reaction=(force @ reaction).tolist(),
        displacement=disp_max,
        volumeError=error,
        method="Quadratic tetrahedra / nodal averaged von Mises / linear static",
        **judged,
    )
    data = {
        "vertices": nodes,
        "faces": model.faces,
        "disp": np.einsum("nfa,f->na", unit, force),
        "stress": von_mises(q, force)[model.faces].max(axis=1),  # of the three nodes of each face
        "fixedCenter": nodes[mesh.facets[:, model.fixed]].mean(axis=(0, 1)).tolist(),
        "loadCenter": nodes[mesh.facets[:, model.loaded]].mean(axis=(0, 1)).tolist(),
        # For any other force or place: see pack_mesh, pack_basis and move_load_site.
        "tets": mesh.t.T.astype(np.uint32),
        "faceTet": model.owner.astype(np.uint32),
        "q": q,
        "unitStress": unit_stress.astype(np.float32),
        "unitDisp": unit.astype(np.float32),
    }
    return result, data


# For the page ------------------------------------------------------------------------------------------


def _packed(level, **arrays):
    """Little endian arrays, one after the other in one gzip stream. `layout` has [type, first byte, length] of each."""
    layout, raw = {}, b""
    for name, array in arrays.items():
        layout[name] = [array.dtype.str, len(raw), array.size]
        raw += array.tobytes()
    return {"layout": layout, "gz": base64.b64encode(gzip.compress(raw, level, mtime=0)).decode("ascii")}


def unpack(packed) -> dict:
    raw = gzip.decompress(base64.b64decode(packed["gz"]))
    return {name: np.frombuffer(raw, kind, count, first) for name, (kind, first, count) in packed["layout"].items()}


def pack_mesh(data, level=9) -> dict:
    """The tetrahedra of a study with their outer faces, for cuts through the inside. It stays the same when the load moves.

    A node is at `low + step * nodes`. `faceTet` is the tetrahedron behind each face.
    """
    nodes = np.asarray(data["vertices"], float)
    low = nodes.min(axis=0)
    step = np.ptp(nodes, axis=0) / 65535
    ids = {name: np.asarray(data[name]).ravel().astype("<u2" if len(nodes) < 65536 else "<u4") for name in ("tets", "faces")}
    return {"nodeCount": len(nodes), "tetCount": len(data["tets"]), "low": low.tolist(), "step": step.tolist(),
            **_packed(level, nodes=np.rint((nodes - low) / step).astype("<u2").ravel(),
                      faceTet=np.asarray(data["faceTet"]).astype("<u2"), **ids)}  # fmt: skip


def pack_basis(q, unit_disp, level=9, unit_stress=None) -> dict:
    """Stress and displacement for every force at one site, in 16 bits per number.

    With g = frame · f, the force in N in the axes in which the part is measured, `Q = q * qScale[0]` and `U = u * uScale[load]`:

        vm² = Q0 g0² + Q1 g1² + Q2 g2² + 2 (Q3 g0 g1 + Q4 g0 g2 + Q5 g1 g2)     MPa², per row of Q
        displacement[axis] = Σ g[load] U[load][axis]                               mm, per node

    `q` has 6 numbers per row and `u` 3 loads × 3 axes per node, the order that `fea_open` of the kernel takes.
    With `unit_stress` the page gets `s` instead, 3 loads × 6 numbers of the deviatoric stress `S = s * qScale[0]` per node
    in the axes of the part, and makes Q from it. Unlike Q, a stress may be interpolated between nodes, for a cut.
    Everything stays in the frame: give the kernel g instead of f. Its `fea_weakest` would then answer in the frame
    and per unit of g, so take the direction from `weakestDir`.
    A long part is thousands of times stiffer along its length than across. Without the frame, 16 bits would
    lose the small stress of a pull along it.
    """
    _, axes = np.linalg.eigh(q.sum(axis=0)[[[0, 3, 4], [3, 1, 5], [4, 5, 2]]])
    full = np.einsum("ia,eij,jb->eab", axes, q[:, [[0, 3, 4], [3, 1, 5], [4, 5, 2]]], axes)
    most = np.sqrt(np.einsum("eaa->ea", full).max(axis=0))
    # Q is positive semidefinite, so with its diagonal every number is at most 1.
    turned = (full / np.outer(most, most))[:, PAIRS[0], PAIRS[1]]
    moved = np.einsum("nfa,fg->nga", unit_disp, axes / most)
    reach = np.abs(moved).max(axis=(0, 2)) / 32767
    if unit_stress is None:
        lists = {"q": np.rint(turned * 32767).astype("<i2")}
    else:
        lists = {"s": np.rint(np.einsum("nfk,fg->ngk", unit_stress, axes / most) * 32767).astype("<i2")}
    return {"rowCount": len(q), "nodeCount": len(unit_disp), "frame": (most[:, None] * axes.T).tolist(),
            "qScale": [1 / 32767], "uScale": reach.tolist(),
            **_packed(level, **lists,
                      u=np.rint(moved / reach[:, None]).astype("<i2"))}  # fmt: skip


def unpack_basis(packed):
    """(frame, Q, U[node, load, axis]) in the axes of the frame, as the page computes them."""
    arrays = unpack(packed)
    u = arrays["u"].reshape(-1, 3, 3) * np.array(packed["uScale"])[:, None]
    scale = packed["qScale"][0]
    q = quadratic(arrays["s"].reshape(-1, 3, 6) * scale) if "s" in arrays else arrays["q"].reshape(-1, 6) * scale
    return np.array(packed["frame"]), q, u


# A load that moves ---------------------------------------------------------------------------------------

_models = OrderedDict()  # (version folder, study number) -> (case, Model), the last used one at the end
_models_lock = threading.Lock()


def _numbers(name, value, count):
    items = value if isinstance(value, (list, tuple, np.ndarray)) else [value]
    try:
        if len(items) == count and all(isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x) for x in items):
            return np.array([float(x) for x in items])
    except OverflowError:  # an integer beyond every float
        pass
    raise ValueError(f"{name} must be {'a finite number' if count == 1 else f'{count} finite numbers'}")


def _published(project, study):
    """(version folder, number) of a study: 1 or "study-1" is the first one of the newest version."""
    from .pipeline import versions

    found = re.fullmatch(r"(?:study-)?0*([1-9]\d{0,3})", str(study)) if type(study) in (int, str) else None
    if type(study) is not int and not found:
        raise ValueError('study must be a number from 1, or its name such as "study-1"')
    built = versions(Path(project).resolve())
    if not found or not built or not (built[-1] / f"files/study-{int(found[1]):02d}.npz").is_file():
        raise StudyNotFound(f"The newest version has no strength study {study}")
    return built[-1], int(found[1])


def _model(version, number):
    from .pipeline import read_json

    if (version, number) not in _models:
        from .scene import Relation, Site

        report = read_json(version / "files/report.json")
        case = report["studies"][number - 1]
        material = next((p.get("material") for p in report["parts"] if p["id"] == case.get("id")), None)
        case = {**case, "material": case.get("material") or material}
        if report.get("schema", 1) >= 2 and report.get("relations"):
            study_rels = [Relation.of(r) for r in report["relations"] if r.get("study") == number]
            fixed_rel = next((r for r in study_rels if r.kind == "joint"), None)
            load_rel = next((r for r in study_rels if r.kind == "load"), None)
            if fixed_rel is not None and load_rel is not None:
                case = {**case, "fixed": fixed_rel.a, "loaded": load_rel.a, "force": list(load_rel.value)}
        with np.load(version / f"files/study-{number:02d}.npz") as data:
            # gmsh would end the whole Studio when it runs in one of its threads, so the mesh is only read.
            if "tets" not in data:
                raise StudyNotFound("This version was built before loads could be moved. Build the project again")
            nodes, cells = data["vertices"], data["tets"].astype(np.int64)
        while len(_models) >= CACHED_MODELS:  # first, because two large ones and a third may not fit
            _models.popitem(last=False)
        touches = any((isinstance(case[key], Site) and case[key].touch) or (isinstance(case[key], dict) and "touch" in case[key])
                      for key in ("fixed", "loaded"))
        model = Model(nodes, cells, case, read(version / "files") if touches else None)
        model.factorise(case["young"], case["poisson"])
        _models[version, number] = case, model
    _models.move_to_end((version, number))
    return _models[version, number]


def move_load_site(project, study, load_origin_mm, load_dir=None, load_n=None) -> dict:
    """The study with its load at another place of the part. The first call prepares the study, which takes seconds."""
    origin = _numbers("loadOriginMm", load_origin_mm, 3)
    towards = None if load_dir is None else _numbers("loadDir", load_dir, 3)
    if towards is not None:
        if not towards.any():
            raise ValueError("loadDir must not be zero")
        towards /= np.abs(towards).max()  # so that no square overflows
    newtons = None if load_n is None else float(_numbers("loadN", load_n, 1)[0])
    if newtons is not None and not 1e-6 <= newtons <= 1e6:
        raise ValueError("loadN must be between 0.000001 and 1000000")
    version, number = _published(project, study)
    with _models_lock:
        case, model = _model(version, number)
        start = time.perf_counter()
        facets = model.footprint(origin)
        unit_stress, moved, _ = model.press(facets)
        q = quadratic(unit_stress)
    given = np.array(case["force"], float)
    towards = given if towards is None else towards
    force = towards / np.linalg.norm(towards) * (np.linalg.norm(given) if newtons is None else newtons)
    disp_max = float(np.linalg.norm((moved @ force).reshape(-1, 3), axis=1).max())
    result = assess(case, model, q, facets, force, displacement=disp_max)
    before, now = model.site(model.loaded)["area"], result["loadAreaMm2"]
    if abs(now / before - 1) > 0.1:
        result["warnings"].append(_entry("load_area", Say(
            f"The moved load presses on {_plain(now, 3)} mm², the load of the study on {_plain(before, 3)} mm². "
            "A smaller area alone raises the stress near the load.",
            f"移した荷重が押す面積は {_plain(now, 3)} mm²、元の荷重は {_plain(before, 3)} mm² です。面積が小さいだけでも、荷重の近くの応力は上がります。",
        ), params=dict(areaMm2=now, studyAreaMm2=before)))  # fmt: skip
    return {
        "study": f"study-{number}",
        "version": version.name,
        **result,
        "force": force.tolist(),
        "displacement": disp_max,
        "basis": pack_basis(q, model.at_nodes(moved), level=1, unit_stress=unit_stress),
        "solveMs": round((time.perf_counter() - start) * 1000, 1),
    }
