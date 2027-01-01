"""T3 Build zero-dependency WebGL 2 Studio & T3 Code inline viewer.

Supports BOTH:
- Inline rendering inside T3 Code threads (`html_render`, zero server, compact Base64 binary meshes)
- Full-viewport side-by-side mode in T3 Code's Preview pane (`open3dbuilds studio`, with Pin-to-Edit
  POST `/note` and 1-click 3MF / STEP / kit.zip / make.md downloads)

Tabs & UX:
- Editor: Matte CAD shading + crisp dark crease edges, terracotta-axis grid, floating Parts drawer
  (feature ops tree, weight, size, Joints angle control), bottom dock (Select, 2-point Measure,
  Explode, Change/Pin-to-Edit).
- Try it: Sunlit wooden desk + scale reference coin + direct mouse drag + a hand that turns the crank
  and holds what the mouse grabs. With the Studio server the parts follow the real MuJoCo engine
  (`/physics/*`); otherwise, or when it stops answering, an approximation runs in the page itself.
  `#try-engine` switches between the two.
- A robot has a joint tree with sliders and poses in both. Only MuJoCo moves it in Try it, the page alone shows poses.
- Stress FEA tabs: Von Mises heatmap + a force arrow and a load slider that solve every size and direction
  of the load at once in the page (`T3Kernel`), also without a server. The Studio moves the load to another
  place with `POST /fea/move-site`. Section view of the inside, weakest direction, margin and reset.
- Build it: Print bed (exact 3MF plate layout with a layer illustration) or Assembly (parts of each
  step move in) + numbered assembly steps + file download links. A project without printed parts has
  no Print bed; its first phase lists the cut parts with their DXF, SVG and PDF.
- PCB: board, connectors and cutouts inside a translucent case + EasyEDA bridge, board import,
  component heights, enclosure and outline export.
- Sculta: script editor, 4-view render, blueprint and format converter.

The panels of the last two and the hand are in `assets/studio/`, the server side is `studio_tools.py`.

Pages rendered without `live_server` never make a network request. Meshes, scripts and the 3D kernel are in
the page as gzip. `BOOT_JS` unpacks them and holds the `load` event back until the page is ready to use.
"""

from __future__ import annotations

import base64
import gzip
import hashlib
import html as html_lib
import inspect
import json
import math
import re
from collections import defaultdict
from functools import lru_cache
from pathlib import Path

import numpy as np

from . import __version__, materials
from .pipeline import fingerprint, revision, saved_settings, unbuilt_source_edits, versions
from .robot import robot_tree_summary
from .scene import GRAVITY, Body, face_text, is_keepout, is_locked_ref, load as load_scene
from .stress import VERDICTS, WEAKER, pack_basis, pack_mesh, strength
from .trajectory import load_trajectory

HAND_JS = ("kernel.js", "hand_draw.js", "hand_space.js", "hand_plan.js", "hand.js")  # in the order they need each other
STUDIO_JS_BEFORE_HAND = ("core.js", "stage.js", "joints.js", "try.js", "build_bed.js")
STUDIO_JS_AFTER_HAND = ("strength.js", "input.js", "drawer.js", "frame.js")
STUDIO_JS_BOOT = ("boot.js",)
PANELS = Path(__file__).resolve().parents[2] / "assets" / "studio"

MAX_INLINE_SVG = 300_000

# Triangles that the page draws. The whole scene shares one budget, so that a robot of 60 parts stays as light to send and
# to turn as a box of 6. 48,000 keeps phones smooth and the page below 1 MB; half to double of it is sensible.
SCENE_FACES = 48_000
PART_FACES = 8_000  # the most that one part gets: more is not visible at the size of the stage
PART_FACES_FLOOR = 600  # below it round parts look broken. Only a scene of more than 80 detailed parts goes under it

# What a page needs to know about the load, the support and the weakest direction of a study, see `stress.assess`.
LOAD_CASE = (
    "appliedLoadN", "appliedLoadKg", "peakPct", "yieldLoadKg", "yieldText", "weakestDir", "weakestPeakMpaPerN", "weakestRatio",
    "weakestYieldLoadKg", "weakestNotice", "loadOriginMm", "loadDir", "loadOutlineMm", "loadLabel", "fixOriginMm", "fixOutlineMm",
    "fixLabel", "disclaimer", "notEvaluated", "warnings",
)  # fmt: skip


def _count(number: int, noun: str) -> str:
    return f"{number} {noun}{'' if number == 1 else 's'}"


SHOP_FILES = {
    "cnc": (("step", "Machining Model", "Exact solid in mm for a mill, a lathe or a CNC service"),),
    "cut": (
        ("dxf", "Cut Profile", "Outline for a laser cutter or CNC in mm, without kerf allowance"),
        ("svg", "Cut Profile", "Outline in real size for a laser cutter or drawing program, without kerf allowance"),
        ("pdf", "Cut Sheet", "Paper template in real size on A4. Print it at 100%"),
    ),
}


def _cut_downloads(files_dir: Path, parts) -> list[dict]:
    """The files of every cut or machined part, next to each other so that the page can show one row per part."""
    cut = [p for p in parts if p.get("process") in SHOP_FILES]
    found = []
    for p in cut:
        name = "" if len(cut) == 1 else f" · {p.get('label') or p['id']}"
        for ext, label, desc in SHOP_FILES[p["process"]]:
            rel = f"parts/{p['id']}.{ext}"
            if (files_dir / rel).is_file():
                found.append({
                    "path": f"files/{rel}",
                    "url": f"/download/files/{rel}",
                    "label": f"{label}{name} ({ext.upper()})",
                    "group": "cut",
                    "part": p["id"],
                    "format": ext.upper(),
                    "desc": desc,
                })
    return found


def _b64(arr: np.ndarray, dtype) -> str:
    return base64.b64encode(np.ascontiguousarray(arr, dtype=dtype).tobytes()).decode("ascii")


def _extract_crease_edges(vertices: np.ndarray, faces: np.ndarray, angle_deg: float = 28.0) -> np.ndarray:
    """Return flat float32 array [x0,y0,z0, x1,y1,z1, ...] of sharp CAD crease & boundary edges."""
    v = np.asarray(vertices, dtype=np.float32)
    f = np.asarray(faces, dtype=np.int32)
    if len(f) == 0:
        return np.zeros((0,), dtype=np.float32)
    p0, p1, p2 = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    n = np.cross(p1 - p0, p2 - p0)
    lens = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, np.maximum(lens, 1e-9))

    edge_map = defaultdict(list)
    for fi, (a, b, c) in enumerate(f):
        for u, w in ((a, b), (b, c), (c, a)):
            key = (u, w) if u < w else (w, u)
            edge_map[key].append(fi)

    cos_thresh = float(np.cos(np.radians(angle_deg)))
    segs = []
    for (u, w), flist in edge_map.items():
        if len(flist) == 1:
            segs.append((u, w))
        elif len(flist) >= 2:
            if float(np.dot(n[flist[0]], n[flist[1]])) < cos_thresh:
                segs.append((u, w))
    if not segs:
        return np.zeros((0,), dtype=np.float32)
    idx = np.asarray(segs, dtype=np.int32)
    # Cap crease segments to keep HTML compact on very high-poly gears
    if len(idx) > 4200:
        stride = max(1, len(idx) // 4200)
        idx = idx[::stride]
    return np.concatenate([v[idx[:, 0]], v[idx[:, 1]]], axis=1).astype(np.float32).ravel()


def _display_budgets(counts: list[int]) -> list[int]:
    """How many triangles each part may show. What small parts leave over goes to the detailed ones, in proportion."""
    need = [min(n, PART_FACES) for n in counts]
    if sum(need) <= SCENE_FACES:
        return need
    floor = min(PART_FACES_FLOOR, SCENE_FACES // len(need))
    at = lambda scale: [min(most, max(floor, int(scale * n))) for most, n in zip(need, counts)]
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if sum(at(mid)) <= SCENE_FACES else (lo, mid)
    return at(lo)


def _pack_mesh_b64(vertices: np.ndarray, faces: np.ndarray, max_faces: int = PART_FACES):
    """Pack vertices, indices, and crisp CAD crease edges in compact Base64 binary buffers."""
    v = np.asarray(vertices, dtype=np.float32)
    f = np.asarray(faces, dtype=np.uint32)
    simplified = False
    if len(f) > max_faces:
        try:
            import trimesh

            m = trimesh.Trimesh(vertices=v, faces=f, process=False)
            if hasattr(m, "simplify_quadric_decimation"):
                s = m.simplify_quadric_decimation(face_count=max_faces)
                if 0 < len(s.faces) <= max_faces:
                    v = np.asarray(s.vertices, dtype=np.float32)
                    f = np.asarray(s.faces, dtype=np.uint32)
                    simplified = True
        except Exception:
            pass
        if not simplified:
            try:
                from .geometry import as_manifold

                solid = as_manifold(v, f)
                lo, hi = 0.0, float(np.ptp(v, axis=0).max())
                best = None
                for _ in range(14):
                    tol = (lo + hi) / 2
                    candidate = solid.simplify(tol)
                    if candidate.num_tri() > max_faces:
                        lo = tol
                    else:
                        hi = tol
                        if not candidate.is_empty():
                            best = candidate
                if best is not None:
                    mesh_out = best.to_mesh()
                    v = np.asarray(mesh_out.vert_properties[:, :3], dtype=np.float32)
                    f = np.asarray(mesh_out.tri_verts, dtype=np.uint32)
                    simplified = True
            except Exception:
                pass
        if not simplified:
            subset = f[np.linspace(0, len(f) - 1, max_faces, dtype=int)]
            used, indices = np.unique(subset.ravel(), return_inverse=True)
            v = v[used]
            f = indices.reshape(-1, 3).astype(np.uint32)
    edges = _extract_crease_edges(v, f, angle_deg=38.0 if simplified else 26.0)
    use_u16 = len(v) < 65535
    return {
        "vb": _b64(v.ravel(), "<f4"),
        "fb": _b64(f.ravel(), "<u2" if use_u16 else "<u4"),
        "fi": 2 if use_u16 else 4,
        "eb": _b64(edges, "<f4"),
        "ec": int(len(edges) // 3),
    }


def _rigid_body_props(part):
    """What the offline simulation of the page needs. It is a coarse one, so nothing may be too light or too thin for it."""
    body = Body.of(part)
    mesh, com = body.shape, body.com
    ext = np.maximum(np.asarray(mesh.extents, dtype=float), 1.0)
    slab = max(body.mass, 0.1) * ((ext**2).sum() - ext**2) / 12
    inertia = np.maximum(np.diag(body.inertia), 0.25 * slab)

    try:
        hull_v = np.asarray(mesh.convex_hull.vertices, dtype=float) - com
    except Exception:
        hull_v = np.asarray(mesh.vertices, dtype=float) - com
    if len(hull_v) > 48:
        chosen = [int(np.argmax(np.linalg.norm(hull_v, axis=1)))]
        dists = np.linalg.norm(hull_v - hull_v[chosen[0]], axis=1)
        for _ in range(47):
            nxt = int(np.argmax(dists))
            chosen.append(nxt)
            dists = np.minimum(dists, np.linalg.norm(hull_v - hull_v[nxt], axis=1))
        hull_v = hull_v[chosen]

    rad = float(np.max(np.linalg.norm(hull_v, axis=1))) if len(hull_v) else float(np.linalg.norm(ext) * 0.5)
    return {
        "com": [round(float(x), 2) for x in com],
        "inertia": [round(float(x), 1) for x in inertia],
        "hull": np.round(hull_v, 2).ravel().tolist(),
        "radius": round(rad, 2),
        "bounds": [[round(float(x), 2) for x in mesh.bounds[0]], [round(float(x), 2) for x in mesh.bounds[1]]],
    }


def _collect_live_ops(project: Path):
    """Read per-part CAD operation history from `.live/events.jsonl` if present."""
    ops = defaultdict(list)
    log = project / ".live" / "events.jsonl"
    if not log.is_file():
        return ops
    try:
        for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
            if not line.strip():
                continue
            ev = json.loads(line)
            if ev.get("type") == "op" and ev.get("part") and ev.get("op"):
                pid = ev["part"]
                ops[pid].append({"op": ev["op"], "info": ev.get("info") or {}})
    except Exception:
        pass
    return ops


def _page_language(project: Path, report_lang: str | None, texts) -> str:
    """Resolve the page language through the single canonical `live.resolve_language()` helper."""
    from .live import Live, resolve_language

    return resolve_language(explicit=report_lang, session=Live(project).language(), texts=texts)


def _sliders(params: dict, settings: dict) -> list[dict]:
    """The parameters of the shown design. A value set by hand since then is already the current one."""
    by_hand = settings.get("params", {})
    pinned = set(settings.get("pinned", by_hand)) & by_hand.keys()
    keep = ("label", "unit", "min", "max", "step", "integer")
    return [
        {"key": key, **{name: spec[name] for name in keep}, "default": spec.get("default"),
         "value": by_hand[key] if key in pinned else spec["value"]}  # fmt: skip
        for key, spec in params.items()
    ]


def _step_text(step) -> str:
    return str(step.get("text") or step.get("instruction") or "") if isinstance(step, dict) else str(step)


def _finite(number: str) -> float:
    value = float(number)
    if not math.isfinite(value):
        raise ValueError(f"{number} is not a finite number")
    return value


def _last_physics(path: Path) -> dict | None:
    """The last run of `t3build physics`. Python writes NaN into JSON, but no browser reads it, so such a file is ignored."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"), parse_float=_finite, parse_constant=_finite)
    except (OSError, ValueError, RecursionError):
        return None
    if not isinstance(data, dict):
        return None
    # Thousands of poses that nothing on the page reads.
    data.pop("frames", None)
    return data


def _shown_design(project: Path, revision: str, from_source: bool) -> str:
    """The revision that a stored result must have to describe the shown parts.

    After a build, `step` shows design.py while its revision still names the newest version. An edit since then makes
    every result of that version old.
    """
    built = versions(project) if from_source else []
    if not built:
        return revision
    report = json.loads((built[-1] / "files" / "report.json").read_text(encoding="utf-8"))
    same = report.get("sourceHash") == fingerprint(project) and report.get("settings") == saved_settings(project)
    return revision if same else f"{revision}+edited"


def _is_stale(result: dict | None, design: str) -> bool:
    """Results of older releases name no revision, so nothing can be said about them."""
    return bool(result and result.get("revision") and design and result["revision"] != design)


def _mechanism_links(scene: dict) -> dict:
    """The coupled and the fixed parts for the joint list of the page."""
    from .physics import describe_mechanism_links

    try:
        found = describe_mechanism_links(scene)
    except (KeyError, TypeError):
        # A version of an older release may describe its motions differently. Its page opens without the list.
        found = {"driver": scene.get("driver"), "joints": [], "fixedParts": [], "referenceParts": []}
    # Axes and pivots may be numpy values, which JSON does not know.
    return json.loads(json.dumps(found, default=lambda value: value.tolist()))


def _board_images(project: Path) -> dict:
    """The drawings of the board for a page without a server. Base64, because the page may not contain any address."""
    found = {}
    for key, name in (("layout", "pcb_layout.svg"), ("schematic", "schematic.svg")):
        file = project / name
        if file.is_file() and file.stat().st_size <= MAX_INLINE_SVG:
            found[key] = base64.b64encode(file.read_bytes()).decode("ascii")
    return found


def _board_counts(project: Path) -> dict | None:
    """Traces and vias of the generated board, as `pcb generate` reports them."""
    try:
        text = (project / "pcb_mfg" / "circuit.json").read_text(encoding="utf-8")
    except (OSError, ValueError):
        return None
    return {key: len(re.findall(rf'"type"\s*:\s*"{kind}"', text)) for key, kind in (("traces", "pcb_trace"), ("vias", "pcb_via"))}


def _rounded(values, digits=2):
    return [round(float(x), digits) for x in values]


def _shown_part(info: dict, ops: list, max_faces: int = PART_FACES, violated_keepouts: set[str] | None = None) -> dict:
    mesh, grams = info["mesh"], info.get("solidGrams")
    if grams is None:
        grams = float(info.get("volume", 0.0)) / 1000 * info["density"]
    extra = {}
    if is_locked_ref(info):
        extra["locked"] = True
        if info.get("sourcePath"):
            extra["sourcePath"] = info["sourcePath"]
        if info.get("sourceSha256"):
            extra["sourceSha256"] = info["sourceSha256"]
    if is_keepout(info):
        ko = dict(info["keepout"])
        if violated_keepouts and info["id"] in violated_keepouts:
            ko["violated"] = True
        extra["keepout"] = ko
    return {
        **{key: info[key] for key in ("id", "label", "color", "process", "material", "motion")},
        **{key: info.get(key) for key in ("bed", "placement")},
        "mass_g": round(float(grams), 1),
        "explode": _rounded(info["explode"], 1),
        "note": info.get("note", ""),
        "ops": ops[-12:],
        **extra,
        **_rigid_body_props(info),
        **_pack_mesh_b64(mesh.vertices, mesh.faces, max_faces),
    }


def _robot_tree(scene: dict) -> dict | None:
    """The joints of a robot. A draft whose joints do not fit together yet is still shown, without them."""
    try:
        return robot_tree_summary(scene)
    except ValueError:
        return None


def _shown_study(index: int, study: dict, field: Path, part: dict) -> dict:
    """A strength study. With its `basis` the page computes every load by itself, one of an older release has one fixed field."""
    with np.load(str(field)) as data:
        npz = {key: data[key] for key in data.files}
    stress = np.asarray(npz["stress"], np.float32)
    used, inv = np.unique(npz["faces"].ravel(), return_inverse=True)
    vertices, faces = np.asarray(npz["vertices"], np.float32)[used], inv.reshape(-1, 3).astype(np.uint32)
    edges = _extract_crease_edges(vertices, faces, angle_deg=30.0)
    material = study.get("material") or part["material"]
    young = study.get("young")
    if "young" in inspect.signature(strength).parameters:
        judged = strength(material, study["peak"], study["p95"], young=young)
    else:
        judged = strength(material, study["peak"], study["p95"])
    mat_info = materials.find(material)
    lin_limit = study.get("linearStrainLimitPct")
    if lin_limit is None and mat_info is not None:
        lin_limit = mat_info.linear_strain_limit_pct
    if lin_limit is None:
        lin_limit = 5.0
    peak_strain = study.get("peakStrainPct")
    if peak_strain is None and young and young > 0:
        peak_strain = round(100.0 * float(study["peak"]) / float(young), 3)
    if judged.get("verdict") != "weak" and peak_strain is not None and peak_strain > lin_limit:
        reason_en = (
            study.get("reason")
            or f"Peak linear strain ({peak_strain:.1f}%) exceeds the {lin_limit:g}% small-strain validity limit. Large-deformation / hyperelastic strength is not evaluated."
        )
        reason_ja = (
            f"最大ひずみ（{peak_strain:.1f}%）が微小変形仮定の上限（{lin_limit:g}%）を超えています。大変形・超弾性域の強度は未評価です。"
        )
        judged = {
            **judged,
            "verdict": "notEvaluated",
            "verdictText": VERDICTS["notEvaluated"],
            "safetyFactor": None,
            "filteredSafetyFactor": None,
            "reason": reason_en,
            "ja": {**(judged.get("ja") or {}), str(VERDICTS["notEvaluated"]): VERDICTS["notEvaluated"].ja, str(reason_en): reason_ja},
        }
    if "q" in npz and "loadOriginMm" in study:
        # A version of 0.6.0 has the stress per tetrahedron and no `unitStress`.
        basis = pack_basis(npz["q"], npz["unitDisp"], unit_stress=npz.get("unitStress"))
        lists = {"mesh": pack_mesh(npz), "basis": basis, **{key: study.get(key) for key in LOAD_CASE}}
    else:
        use_u16 = len(vertices) < 65535
        lists = {
            "vb": _b64(vertices.ravel(), "<f4"),
            "db": _b64(npz["disp"][used].ravel(), "<f4"),
            "fb": _b64(faces.ravel(), "<u2" if use_u16 else "<u4"),
            "fi": 2 if use_u16 else 4,
            "sb": _b64(stress.ravel(), "<f4"),
        }
    if judged.get("verdict") == "notEvaluated":
        lists["yieldLoadKg"] = None
        lists["yieldText"] = ""
    strain_regime = study.get("strainRegime") or (
        "large_strain" if peak_strain is not None and peak_strain > lin_limit else "small_strain"
    )
    return {
        "id": f"study-{index}",
        "label": study.get("label", f"Stress {index}"),
        "partId": part["id"],
        "partLabel": part["label"],
        "material": material,
        **judged,
        "ja": {**(study.get("ja") or {}), **judged["ja"]},
        "peak": round(study["peak"], 2),
        "surfacePeak": round(float(stress.max()), 2),
        "p95": round(study["p95"], 2),
        "peakStrainPct": peak_strain,
        "linearStrainLimitPct": lin_limit,
        "strainRegime": strain_regime,
        "fixedFace": face_text(study.get("fixed", "")),
        "loadedFace": face_text(study.get("loaded", "")),
        "displacement": round(study.get("displacement", 0.0), 3),
        "force": _rounded(study.get("force", [0, 0, 0])),
        "young": round(study.get("young", 0)),
        "poisson": round(study.get("poisson", 0.35), 2),
        "elements": study.get("elements", 0),
        "peakPt": _rounded(vertices[faces[int(stress.argmax())]].mean(axis=0)),
        **{key: _rounded(npz[key]) if key in npz else None for key in ("fixedCenter", "loadCenter")},
        **lists,
        "eb": _b64(edges, "<f4"),
        "ec": int(len(edges) // 3),
    }


def _downloads(version: Path, report: dict, hint: str) -> list[dict]:
    """The published files: print plates, the kit, cut parts, CAD and documents."""
    files, found = version / "files", []

    def add(path, label, group, desc):
        found.append({"path": path, "url": f"/download/{path}", "label": label, "group": group, "desc": desc})

    plates = sorted(files.glob("plate-*.3mf"))
    for i, plate in enumerate(plates, 1):
        add(f"files/{plate.name}", f"Print Plate {i} (3MF)" if len(plates) > 1 else "3MF Print Plate", "print", hint)
    cut_files = _cut_downloads(files, report.get("parts", []))
    if (version / "kit.zip").is_file():
        counts = ((len(plates), "plate"), (len([*files.glob("parts/*.stl")]), "STL"), (len({d["part"] for d in cut_files}), "cut part"))
        add("kit.zip", "Complete Kit (ZIP)", "print", ", ".join([*(_count(n, noun) for n, noun in counts if n), "STEP, BOM & guide"]))
    found += cut_files
    for name, label, group, desc in (
        ("assembly.step", "CAD Assembly (STEP)", "cad", "Exact B-Rep solids for Fusion, FreeCAD & SolidWorks"),
        ("model.glb", "3D Mesh (GLB)", "cad", "Web, Blender & AR viewer mesh"),
        ("make.md", "Build Guide (Markdown)", "docs", "Printable assembly instructions & checklists"),
        ("bom.csv", "Parts & Shopping List (CSV)", "docs", "Quantities, materials & hardware table"),
    ):
        if (files / name).is_file():
            add(f"files/{name}", label, group, desc)
    return found


def _collect_scene_data(project: Path, live_server: bool = False, **source):
    """Everything the page shows. `source` goes to `scene.load`: which version, or design.py as it is now."""
    from .exports import shopping_list
    from .pcb_gen import order_state
    from .printers import plate_hint
    from .studio_tools import board_summary, circuit_summary, firmware_summary, sculta_source

    project = Path(project).resolve()
    # Before anything is read: after a change in between, the page counts as old and offers to reload.
    shown_revision = revision(project)
    loaded = load_scene(project, physics=False, **source)
    ver, report, params = loaded["version_dir"], loaded["report"], loaded["report"].get("params") or {}
    live_ops = _collect_live_ops(project)
    print_warnings = [str(w) for w in report.get("printWarnings") or []]
    print_hints = list(report.get("printHints") or [])
    shown_revision = loaded["version"] or shown_revision
    shown_design = _shown_design(project, shown_revision, source.get("force_source", False))
    last_phys = _last_physics(project / "try_physics.json")
    ext_traj = load_trajectory(project)
    keepout_checks = list(report.get("keepoutChecks") or [])
    violated_keepouts = {k["id"] for k in keepout_checks if not k.get("ok")}
    budgets = _display_budgets([len(info["mesh"].faces) for info in loaded["parts"]])
    parts = {
        info["id"]: _shown_part(info, live_ops.get(info["id"], []), most, violated_keepouts)
        for info, most in zip(loaded["parts"], budgets)
    }
    studies, downloads = [], []
    if ver is not None:
        downloads = _downloads(ver, report, plate_hint(print_hints, print_warnings))
        for i, study in enumerate(report.get("studies", []), 1):
            field = ver / f"files/study-{i:02d}.npz"
            if field.is_file() and study.get("id") in parts:
                studies.append(_shown_study(i, study, field, parts[study["id"]]))
        if (project / "pcb_mfg" / "jlcpcb_order_pack.zip").is_file():
            # Its words and the name it is saved under come from `order`, which can change while the page is open.
            downloads.append({"path": "pcb_mfg/jlcpcb_order_pack.zip", "url": "/artifact/pcb_mfg/jlcpcb_order_pack.zip",
                              "group": "pcb"})  # fmt: skip
    texts = [loaded["title"], report.get("summary"), *(p["label"] for p in parts.values()),
             *(p.get("label") for p in params.values()), *map(_step_text, loaded["steps"])]  # fmt: skip
    return {
        "title": loaded["title"],
        "lang": _page_language(project, report.get("lang"), texts),
        **{key: report.get(key) or empty for key, empty in (("summary", ""), ("checks", []), ("supplies", []), ("notes", []))},
        "projectId": hashlib.sha256(str(project).encode("utf-8")).hexdigest()[:16],
        "version": loaded["version"] or "live",
        "t3BuildVersion": __version__,
        "revision": shown_revision,
        "size": _rounded(report.get("size", [0, 0, 0]), 1),
        "steps": loaded["steps"],
        "params": _sliders(params, saved_settings(project) if live_server else {}),
        "driver": loaded["driver"],
        "mechanismLinks": _mechanism_links(loaded),
        "robotTree": _robot_tree(loaded),
        **({"world": {"gravity": list(loaded["gravity"])}} if tuple(loaded["gravity"]) != GRAVITY else {}),
        "machine": {"name": (report.get("machine") or {}).get("name", "Bambu Lab P1S"), "bed": report.get("bed") or [256.0] * 3},
        "downloads": downloads,
        "printWarnings": print_warnings,
        "printHints": print_hints,
        "shopping": shopping_list(report.get("parts") or [*parts.values()], report.get("supplies", [])),
        "liveServer": live_server,
        "parts": [*parts.values()],
        **({"keepoutChecks": keepout_checks} if keepout_checks else {}),
        "studies": studies,
        "verdicts": {key: {"en": str(say), "ja": say.ja} for key, say in VERDICTS.items()},
        "weakerFrom": WEAKER,
        "physics": last_phys,
        "physicsStale": _is_stale(last_phys, shown_design),
        # Pages of design.py itself and of a version that is being made have nothing left to build.
        "unbuiltEdits": not any(source.values()) and unbuilt_source_edits(project),
        "externalTrajectory": ext_traj,
        "externalTrajectoryStale": _is_stale(ext_traj, shown_design),
        "pcbSpec": board_summary(project),
        "order": order_state(project),
        "boardCounts": _board_counts(project),
        "boardImages": {} if live_server else _board_images(project),
        "sculta": sculta_source(project),
        "circuit": circuit_summary(project),
        "firmware": firmware_summary(project),
    }


HTML_SHELL = """<!doctype html>
<html lang="@@LANG@@">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="icon" href="data:,">
<title>@@TITLE@@</title>
<script>globalThis.DATA = {}; // before anything large, so that whoever asks while the page loads hears "not yet" and no error</script>
<style>
@@STUDIO_CSS@@</style>
</head>
<body>
<div class="studio">
  <header class="topbar">
    <div class="top-left">
      <div class="brand" title="T3 Build — Design it · Try it · Build it">
        <span class="brand-mark" aria-hidden="true"><svg viewBox="0 0 24 24"><path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z"/><path d="M12 12 4 7.5M12 12l8-4.5M12 12v9"/></svg></span>
        <span class="brand-name">T3 Build</span>
      </div>
      <nav class="tabstrip" id="tabstrip"></nav>
      <button class="plus-btn" id="btn-plus" title="Add experiment or workflow" aria-label="Add experiment" aria-expanded="false">+</button>
    </div>
    <div class="top-right">
      <span class="doc-title" id="doc-title"></span>
      <button class="upd-pill" id="upd-pill" type="button" hidden></button>
      <span class="ver-pill" id="ver-pill"></span>
    </div>
  </header>

  <div class="plus-menu" id="plus-menu"></div>

  <main class="stage" id="stage">
    <canvas id="gl"></canvas>
    <svg id="sketch-svg" aria-hidden="true"></svg>
    <div class="callouts" id="callouts"></div>
    <div class="callouts" id="pins"></div>
    <div class="pin-pop" id="pin-pop" role="status" hidden></div>
    <div id="annotate-bar"><span id="ann-text">Click to pin, or drag to draw</span><button id="btn-ann-done" type="button">Done</button></div>
    <div class="toast" id="toast" role="status"></div>
    <div class="mob-step-strip" id="mob-step-strip"></div>
    <div class="live-bar" id="live-bar">
      <div id="follow-banner" role="status" hidden><span class="fb-dot"></span><span id="follow-text"></span></div>
      <button id="btn-reload" type="button" hidden></button>
      <div id="ext-badge" role="status" hidden></div>
      <div id="pin-pill" role="status" hidden><span id="pin-text"></span><button id="pin-clear" type="button" title="Hide the pins. The notes stay saved." aria-label="Hide the pins">×</button></div>
    </div>

    <div class="stage-tr" id="stage-tr">
      <button class="icbtn" id="btn-reset-view" title="Camera presets" aria-expanded="false">Reset ▾</button>
      <span class="sep"></span>
      <button class="icbtn active" id="btn-shade-matte" title="Matte + CAD edges">
        <svg viewBox="0 0 24 24"><path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z"/><path d="M12 12 4 7.5M12 12l8-4.5M12 12v9"/></svg>
      </button>
      <button class="icbtn" id="btn-shade-xray" title="X-Ray">
        <svg viewBox="0 0 24 24"><circle cx="12" cy="12" r="8"/><path d="M4.5 12h15M12 4.5v15"/></svg>
      </button>
      <button class="icbtn" id="btn-shade-wire" title="Blueprint wireframe">
        <svg viewBox="0 0 24 24"><path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z" stroke-dasharray="2.5 2"/></svg>
      </button>
      <span class="sep"></span>
      <button class="icbtn active" id="btn-drawer">Parts</button>
    </div>

    <div class="view-menu" id="view-menu">
      <button class="icbtn" data-view="iso">Isometric</button>
      <button class="icbtn" data-view="front">Front</button>
      <button class="icbtn" data-view="right">Right</button>
      <button class="icbtn" data-view="top">Top</button>
    </div>

    <aside class="drawer" id="drawer"></aside>
    <div class="dock-wrap" id="dock-wrap"></div>

    <div class="note-pop" id="note-pop">
      <div class="np-loc" id="np-loc"></div>
      <textarea id="np-input" rows="2" aria-label="Edit note" placeholder="Add edit note (e.g. increase fillet radius here)"></textarea>
      <div class="np-row">
        <span class="np-keys" id="np-keys">Enter saves</span>
        <button class="icbtn" id="np-cancel">Cancel</button>
        <button class="dock-btn cta" id="np-send" style="height:24px;padding:0 9px;font-size:11px">Save</button>
      </div>
    </div>
  </main>
  <div id="tab-tip" role="tooltip"></div>
</div>

<script id="scene-data" type="application/json">@@DATA@@</script>
<script id="scene-lists" type="application/octet-stream">@@LISTS@@</script>
<script id="hand-mesh" type="application/octet-stream">@@HAND_MESH@@</script>
<script id="studio-js" type="application/octet-stream">@@STUDIO_GZ@@</script>
<script id="t3-kernel-wasm" type="application/octet-stream">@@KERNEL_WASM@@</script>
@@EXTRA_SCRIPTS@@<script>
@@STUDIO_JS@@
</script>
</body>
</html>
"""


# Unpacks the page and starts the kernel first, so that the Studio can call it from its first line on.
BOOT_JS = """(async () => {
  // An open document inside the page holds back its `load` event. Whoever waits for `load`, such as a tool that takes
  // a picture, then sees the finished page.
  const hold = Object.assign(document.createElement('iframe'), { hidden: true }), nonce = document.currentScript.nonce;
  document.body.append(hold); hold.contentDocument?.open();
  const el = id => document.getElementById(id);
  const unzip = id => new Response(new Blob([Uint8Array.from(atob(el(id).textContent.trim()), c => c.charCodeAt(0))]).stream().pipeThrough(new DecompressionStream('gzip')));
  const run = js => document.body.append(Object.assign(document.createElement('script'), { nonce, textContent: js }));
  try {
    const [lists, hand, scripts] = await Promise.all([unzip('scene-lists').arrayBuffer(), unzip('hand-mesh').text(), unzip('studio-js').json()]);
    el('hand-mesh').textContent = hand;
    run(scripts.kernel);
    globalThis.T3Boot = { lists, kernel: Boolean(await globalThis.T3Kernel?.ready) };
    run(scripts.studio);
    await T3Boot.studies;
  } catch (error) {
    el('stage').append(Object.assign(document.createElement('p'), { textContent: `T3 Build could not start: ${error.message}`, style: 'padding:32px' }));
    throw error;
  } finally { hold.contentDocument?.close(); hold.remove(); }
})();"""


def _studio_scripts() -> dict:
    """The kernel bridge runs on its own first. All other files are one script and see each other's constants."""
    read = lambda name: (PANELS / name).read_text(encoding="utf-8")
    names = [*STUDIO_JS_BEFORE_HAND, *HAND_JS, *STUDIO_JS_AFTER_HAND, "panels.js", *STUDIO_JS_BOOT]
    return {"kernel": "".join(read(n) for n in names if n == "kernel.js"), "studio": "\n".join(read(n) for n in names if n != "kernel.js")}


def _studio_template(js: str) -> str:
    css = "".join((PANELS / name).read_text(encoding="utf-8") for name in ("studio.css", "panels.css"))
    return HTML_SHELL.replace("@@STUDIO_CSS@@", css + "\n").replace("@@STUDIO_JS@@", js)


HTML_TEMPLATE = _studio_template("".join(_studio_scripts().values()))


@lru_cache(maxsize=8)
def _zipped(raw: bytes) -> str:
    return base64.b64encode(gzip.compress(raw, 9, mtime=0)).decode("ascii")


LISTS = ("vb", "db", "fb", "sb", "eb")  # keys of `_pack_mesh_b64` and `_shown_study`


def _without_lists(data: dict) -> tuple[dict, bytes]:
    """The scene without its meshes, and all of these in one block. Each key keeps [from, bytes]."""
    block = bytearray()

    def moved(item):
        kept = dict(item)
        for key in LISTS:
            if key in item:
                raw = base64.b64decode(item[key])
                kept[key] = [len(block), len(raw)]
                block.extend(raw + bytes(-len(raw) % 4))  # typed arrays start at multiples of 4
        return kept

    return {**data, **{group: [moved(item) for item in data[group]] for group in ("parts", "studies")}}, bytes(block)


def render_html(project: Path, *, full_viewport: bool = False, live_server: bool = False, extra_scripts: str = "", **source):
    data = _collect_scene_data(project, live_server, **source)
    light, lists = _without_lists(data)
    raw = json.dumps(light, ensure_ascii=False, separators=(",", ":")).replace("<", r"\u003c")
    if not live_server:
        # Offline/inline HTML embeds SVG previews as base64 in DATA.boardImages and never hits the local server.
        # Escaping `/artifact/` prevents host inline renderers (such as T3 Code's html_render) from mistaking
        # server URLs inside the JSON payload for missing local image paths.
        raw = raw.replace('"/artifact/', r'"\u002fartifact\u002f')
    page = (
        _studio_template(BOOT_JS)
        .replace("@@LISTS@@", _zipped(lists))
        .replace("@@HAND_MESH@@", _zipped((PANELS / "hand_mesh.json").read_bytes().strip()))
        .replace("@@STUDIO_GZ@@", _zipped(json.dumps(_studio_scripts(), ensure_ascii=False).encode("utf-8")))
        .replace("@@KERNEL_WASM@@", _zipped((PANELS / "t3_kernel.wasm").read_bytes()))
        .replace("@@TITLE@@", html_lib.escape(data["title"]))
        .replace("@@LANG@@", data["lang"])
        .replace("@@BODY_BG@@", "#111110" if full_viewport else "transparent")
        .replace("@@STUDIO_HEIGHT@@", "100vh" if full_viewport else "540px; min-height: 400px")
        .replace("@@STUDIO_BORDER@@", "0" if full_viewport else "1px solid var(--border, rgba(255,255,255,0.12))")
        .replace("@@STUDIO_RADIUS@@", "0" if full_viewport else "var(--radius, 12px)")
        # Last, because a script or a label may contain anything.
        .replace("@@DATA@@", raw)
        .replace("@@EXTRA_SCRIPTS@@", extra_scripts)
    )
    return page, data


def export_preview(project: Path, output: Path | None = None, *, force_source: bool = False):
    project = Path(project).resolve()
    page, data = render_html(project, full_viewport=False, live_server=False, force_source=force_source)
    target = Path(output).resolve() if output else (project / "t3_preview.html")
    target.write_text(page, encoding="utf-8")
    return {
        "ok": True,
        "html": str(target),
        "bytes": target.stat().st_size,
        "parts": len(data["parts"]),
        "studies": len(data["studies"]),
        "hasMechanism": bool(data["driver"]),
        "hasPhysics": bool(data["physics"]),
    }
