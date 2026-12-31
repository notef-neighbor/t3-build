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
  (`/physics/*`); otherwise, or when it stops answering, an offline JS approximation runs in the page.
  `#try-engine` switches between the two.
- Stress FEA tabs: Von Mises heatmap + 3D Peak callout + Results card (Safety factor, margin bar,
  Find weak point camera jump, Exaggerate bending toggle, Details).
- Build it: Print bed (exact 3MF plate layout with a layer illustration) or Assembly (parts of each
  step move in) + numbered assembly steps + file download links. A project without printed parts has
  no Print bed; its first phase lists the cut parts with their DXF, SVG and PDF.
- PCB: board, connectors and cutouts inside a translucent case + EasyEDA bridge, board import,
  component heights, enclosure and outline export.
- Sculta: script editor, 4-view render, blueprint and format converter.

The panels of the last two and the hand are in `assets/studio/`, the server side is `studio_tools.py`.

Pages rendered without `live_server` never make a network request.
"""

from __future__ import annotations

import base64
import hashlib
import html as html_lib
import json
import math
import re
from collections import defaultdict
from pathlib import Path

import numpy as np

HAND_JS = ("hand_draw.js", "hand_space.js", "hand_plan.js", "hand.js")  # in the order they need each other
STUDIO_JS_BEFORE_HAND = ("core.js", "stage.js", "try.js", "build_bed.js")
STUDIO_JS_AFTER_HAND = ("input.js", "drawer.js", "frame.js")
STUDIO_JS_BOOT = ("boot.js",)
PANELS = Path(__file__).resolve().parents[2] / "assets" / "studio"

# Typical tensile/flexural yield strength (MPa) used for early safety-factor estimates
YIELD_MPA = {
    "PLA": 45.0,
    "PETG": 42.0,
    "ABS": 38.0,
    "ASA": 40.0,
    "NYLON": 55.0,
    "PA12": 48.0,
    "TPU": 20.0,
    "BIRCH PLYWOOD": 40.0,
    "PLYWOOD": 35.0,
    "ALUMINUM": 240.0,
    "STEEL": 250.0,
}

MAX_INLINE_SVG = 300_000


def _count(number: int, noun: str) -> str:
    return f"{number} {noun}{'' if number == 1 else 's'}"


CUT_FILES = (
    ("dxf", "Cut Profile", "Outline for a laser cutter or CNC in mm, without kerf allowance"),
    ("svg", "Cut Profile", "Outline in real size for a laser cutter or drawing program, without kerf allowance"),
    ("pdf", "Cut Sheet", "Paper template in real size on A4. Print it at 100%"),
)


def _cut_downloads(files_dir: Path, parts) -> list[dict]:
    """The files of every sheet part, next to each other so that the page can show one row per part."""
    cut = [p for p in parts if p.get("process") == "cut"]
    found = []
    for p in cut:
        name = "" if len(cut) == 1 else f" · {p.get('label') or p['id']}"
        for ext, label, desc in CUT_FILES:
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


def _pack_mesh_b64(vertices: np.ndarray, faces: np.ndarray, max_faces: int = 3200):
    """Pack vertices, indices, and crisp CAD crease edges in compact Base64 binary buffers."""
    v = np.asarray(vertices, dtype=np.float32)
    f = np.asarray(faces, dtype=np.uint32)
    if len(f) > max_faces:
        try:
            import trimesh

            m = trimesh.Trimesh(vertices=v, faces=f, process=False)
            if hasattr(m, "simplify_quadric_decimation"):
                s = m.simplify_quadric_decimation(face_count=max_faces)
                if len(s.faces) > 0:
                    v = np.asarray(s.vertices, dtype=np.float32)
                    f = np.asarray(s.faces, dtype=np.uint32)
        except Exception:
            pass
    edges = _extract_crease_edges(v, f, angle_deg=26.0)
    use_u16 = len(v) < 65535
    return {
        "vb": _b64(v.ravel(), "<f4"),
        "fb": _b64(f.ravel(), "<u2" if use_u16 else "<u4"),
        "fi": 2 if use_u16 else 4,
        "eb": _b64(edges, "<f4"),
        "ec": int(len(edges) // 3),
    }


def _rigid_body_props(mesh, density_g_cm3: float):
    try:
        com = np.asarray(mesh.center_mass if mesh.is_volume else mesh.centroid, dtype=float)
    except Exception:
        com = np.asarray(mesh.bounds.mean(axis=0), dtype=float)
    vol_mm3 = abs(float(mesh.volume)) if mesh.is_volume else float(np.prod(mesh.extents) * 0.5)
    mass_g = max((vol_mm3 / 1000.0) * float(density_g_cm3 or 1.24), 0.1)
    ext = np.maximum(np.asarray(mesh.extents, dtype=float), 1.0)
    box_i = [
        mass_g * (ext[1] ** 2 + ext[2] ** 2) / 12.0,
        mass_g * (ext[0] ** 2 + ext[2] ** 2) / 12.0,
        mass_g * (ext[0] ** 2 + ext[1] ** 2) / 12.0,
    ]
    try:
        if mesh.is_volume:
            rho = float(density_g_cm3 or 1.24) / 1000.0
            idiag = np.diag(np.asarray(mesh.moment_inertia, dtype=float)) * rho
            inertia = (
                [float(max(val, 0.25 * b)) for val, b in zip(idiag, box_i)]
                if np.all(np.isfinite(idiag)) and np.all(idiag > 1e-3)
                else box_i
            )
        else:
            inertia = box_i
    except Exception:
        inertia = box_i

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


def _page_meshes(version: Path):
    """Every part of a version, from the data inside its own page.

    `model.glb` and `parts/` are for manufacturing and leave the reference parts out.
    """
    import trimesh

    page = version / "index.html"
    raw = re.search(
        rb'<script id="project" type="application/json">([^<]+)</script>',
        page.read_bytes() if page.is_file() else b"",
    )
    if not raw:
        return {}
    return {
        key: trimesh.Trimesh(
            np.frombuffer(base64.b64decode(mesh["vertices"]), "<f4").reshape(-1, 3),
            np.frombuffer(base64.b64decode(mesh["faces"]), "<u4").reshape(-1, 3),
            process=False,
        )
        for key, mesh in json.loads(raw.group(1))["meshes"].items()
    }


def _page_language(project: Path, title: str, texts) -> str:
    """The language of the session, then of the design. Kanji alone may also be Chinese, so they need kana elsewhere."""
    from .live import CJK, KANA, Live, guess_language

    session = Live(project).session() or {}
    asked = session.get("lang")
    if asked == "ja":
        return "ja"
    # Without `--lang` the session keeps a guess, which is "en" for kana. It is a wish only if its title would not give it.
    opened = session.get("title")
    if asked and opened and not KANA.search(opened) and asked != guess_language(opened):
        return "en"
    japanese = KANA.search(title) or (CJK.search(title) and KANA.search(" ".join(str(t) for t in texts if t)))
    return "ja" if japanese else "en"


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


def _collect_scene_data(
    project: Path,
    live_server: bool = False,
    *,
    version_dir: Path | None = None,
    version_name: str | None = None,
    extra_meshes: dict | None = None,
):
    import trimesh

    from .exports import shopping_list
    from .pipeline import versions
    from .pcb_gen import order_state
    from .printers import plate_hint
    from .studio_tools import board_summary, circuit_summary, firmware_summary, sculta_source

    project = Path(project).resolve()
    vers = versions(project) if version_dir is None else []
    live_ops = _collect_live_ops(project)
    parts_data = []
    studies_data = []
    title = project.name
    summary = ""
    size = [0.0, 0.0, 0.0]
    checks = []
    steps = []
    supplies = []
    notes = []
    driver = None
    machine_bed = [256.0, 256.0, 256.0]
    machine_name = "Bambu Lab P1S"
    resolved_version = "live"
    downloads = []
    print_warnings = []
    print_hints = []
    shopping_parts = None
    params = {}

    ver = Path(version_dir) if version_dir is not None else (vers[-1] if vers else None)
    if ver is not None:
        resolved_version = version_name or ver.name
        report = json.loads((ver / "files" / "report.json").read_text(encoding="utf-8"))
        title = report.get("title", title)
        summary = report.get("summary", "")
        size = [round(float(x), 1) for x in report.get("size", [0, 0, 0])]
        checks = report.get("checks", [])
        steps = report.get("steps", [])
        supplies = report.get("supplies", [])
        notes = report.get("notes", [])
        driver = report.get("driver")
        params = report.get("params") or {}
        print_warnings = [str(w) for w in report.get("printWarnings") or []]
        print_hints = list(report.get("printHints") or [])
        shopping_parts = report.get("parts", [])
        if report.get("bed"):
            machine_bed = [float(x) for x in report["bed"]]
        if report.get("machine") and isinstance(report["machine"], dict):
            machine_name = report["machine"].get("name", machine_name)

        # Available downloadable files (ALL plates + purpose descriptions + JLCPCB pack if present)
        files_dir = ver / "files"
        plates_found = sorted(files_dir.glob("plate-*.3mf"))
        stl_parts = sorted((files_dir / "parts").glob("*.stl")) if (files_dir / "parts").is_dir() else []
        for idx_p, pf in enumerate(plates_found, 1):
            lbl = f"Print Plate {idx_p} (3MF)" if len(plates_found) > 1 else "3MF Print Plate"
            downloads.append({
                "path": f"files/{pf.name}",
                "url": f"/download/files/{pf.name}",
                "label": lbl,
                "group": "print",
                "desc": plate_hint(print_hints, print_warnings),
            })
        cut_files = _cut_downloads(files_dir, report.get("parts", []))
        if (ver / "kit.zip").is_file():
            made = [
                _count(number, noun)
                for number, noun in (
                    (len(plates_found), "plate"),
                    (len(stl_parts), "STL"),
                    (len({d["part"] for d in cut_files}), "cut part"),
                )
                if number
            ]
            downloads.append({
                "path": "kit.zip",
                "url": "/download/kit.zip",
                "label": "Complete Kit (ZIP)",
                "group": "print",
                "desc": ", ".join([*made, "STEP, BOM & guide"]),
            })
        downloads += cut_files
        for rel, label, group, desc in (
            ("assembly.step", "CAD Assembly (STEP)", "cad", "Exact B-Rep solids for Fusion, FreeCAD & SolidWorks"),
            ("model.glb", "3D Mesh (GLB)", "cad", "Web, Blender & AR viewer mesh"),
            ("make.md", "Build Guide (Markdown)", "docs", "Printable assembly instructions & checklists"),
            ("bom.csv", "Parts & Shopping List (CSV)", "docs", "Quantities, materials & hardware table"),
        ):
            if (files_dir / rel).is_file():
                downloads.append({"path": f"files/{rel}", "url": f"/download/files/{rel}", "label": label, "group": group, "desc": desc})

        glb = files_dir / "model.glb"
        assembled_meshes = {}
        if glb.is_file():
            from .geometry import matrix

            scene = trimesh.load(str(glb), force="scene")
            rot_back = matrix((90, 0, 0))
            for gname, geom in scene.geometry.items():
                m = geom.copy()
                m.apply_scale(1000.0)
                m.apply_transform(rot_back)
                assembled_meshes[gname] = m
        if extra_meshes:
            assembled_meshes = {**extra_meshes, **assembled_meshes}
        if any(
            p.get("process") == "reference" and p["id"] not in assembled_meshes for p in report.get("parts", [])
        ):
            assembled_meshes = {**_page_meshes(ver), **assembled_meshes}

        for info in report.get("parts", []):
            mesh = assembled_meshes.get(info["id"])
            if mesh is None:
                stl = files_dir / "parts" / f"{info['id']}.stl"
                if not stl.is_file():
                    continue
                mesh = trimesh.load_mesh(str(stl), force="mesh")
            density = float(info.get("density") or 1.24)
            mass_g = info.get("solidGrams")
            if mass_g is None:
                mass_g = (float(info.get("volume", 0.0)) / 1000.0) * density
            rb = _rigid_body_props(mesh, density)
            parts_data.append(
                {
                    "id": info["id"],
                    "label": info.get("label", info["id"]),
                    "color": info.get("color", "#247572"),
                    "process": info.get("process", "print"),
                    "material": info.get("material", "PLA"),
                    "mass_g": round(float(mass_g), 1),
                    "explode": [round(float(x), 1) for x in info.get("explode", [0, 0, 0])],
                    "motion": info.get("motion") or {},
                    "bed": info.get("bed"),
                    "placement": info.get("placement"),
                    "note": info.get("note", ""),
                    "ops": live_ops.get(info["id"], [])[-12:],
                    **rb,
                    **_pack_mesh_b64(mesh.vertices, mesh.faces, max_faces=3200),
                }
            )

        part_mat_map = {p["id"]: p["material"] for p in parts_data}
        part_label_map = {p["id"]: p["label"] for p in parts_data}
        for idx, st in enumerate(report.get("studies", []), 1):
            npz_path = files_dir / f"study-{idx:02d}.npz"
            if not npz_path.is_file():
                continue
            npz = np.load(str(npz_path))
            verts = np.asarray(npz["vertices"], dtype=np.float32)
            faces = np.asarray(npz["faces"], dtype=np.uint32)
            disp = np.asarray(npz["disp"], dtype=np.float32)
            stress = np.asarray(npz["stress"], dtype=np.float32)
            used, inv = np.unique(faces.ravel(), return_inverse=True)
            s_verts = verts[used]
            s_disp = disp[used]
            s_faces = inv.reshape(-1, 3).astype(np.uint32)
            edges = _extract_crease_edges(s_verts, s_faces, angle_deg=30.0)

            peak_idx = int(np.argmax(stress)) if len(stress) else 0
            peak_pt = s_verts[s_faces[peak_idx]].mean(axis=0).tolist() if len(s_faces) else [0, 0, 0]
            mat_name = part_mat_map.get(st.get("id", ""), "PLA")
            yield_est = YIELD_MPA.get(mat_name.upper(), 42.0)
            p95_val = max(float(st.get("p95", 0.0)), 1e-4)
            peak_val = max(float(st.get("peak", 0.0)), 1e-4)
            surface_peak = round(float(np.max(stress)), 2) if len(stress) else round(peak_val, 2)
            # The peak decides. The filtered stress leaves single hot corners of the mesh out and is only a reference.
            filtered_stress = max(p95_val, peak_val * 0.72)
            peak_sf = yield_est / peak_val
            filtered_sf = yield_est / filtered_stress
            peak_pct_strength = round(min(999.0, (peak_val / yield_est) * 100.0), 1)
            target_sf = 2.0
            straddles_target = filtered_sf >= target_sf > peak_sf
            use_u16 = len(s_verts) < 65535
            studies_data.append(
                {
                    "id": f"study-{idx}",
                    "label": st.get("label", f"Stress {idx}"),
                    "partId": st.get("id", ""),
                    "partLabel": part_label_map.get(st.get("id", ""), st.get("id", "")),
                    "material": mat_name,
                    "yieldMpa": yield_est,
                    "targetSf": target_sf,
                    "safetyFactor": round(peak_sf, 2),
                    "filteredSafetyFactor": round(filtered_sf, 2),
                    "filteredStress": round(filtered_stress, 2),
                    "peakPctStrength": peak_pct_strength,
                    "straddlesTarget": straddles_target,
                    "peak": round(peak_val, 2),
                    "surfacePeak": surface_peak,
                    "p95": round(p95_val, 2),
                    "fixedFace": st.get("fixed", ""),
                    "loadedFace": st.get("loaded", ""),
                    "displacement": round(float(st.get("displacement", 0.0)), 3),
                    "force": [round(float(x), 2) for x in st.get("force", [0, 0, 0])],
                    "young": round(float(st.get("young", 0.0)), 0),
                    "poisson": round(float(st.get("poisson", 0.35)), 2),
                    "elements": int(st.get("elements", 0)),
                    "peakPt": [round(float(x), 2) for x in peak_pt],
                    "fixedCenter": [round(float(x), 2) for x in npz["fixedCenter"].tolist()]
                    if "fixedCenter" in npz
                    else None,
                    "loadCenter": [round(float(x), 2) for x in npz["loadCenter"].tolist()]
                    if "loadCenter" in npz
                    else None,
                    "vb": _b64(s_verts.ravel(), "<f4"),
                    "db": _b64(s_disp.ravel(), "<f4"),
                    "fb": _b64(s_faces.ravel(), "<u2" if use_u16 else "<u4"),
                    "fi": 2 if use_u16 else 4,
                    "sb": _b64(stress.ravel(), "<f4"),
                    "eb": _b64(edges, "<f4"),
                    "ec": int(len(edges) // 3),
                }
            )
    else:
        import runpy

        from .design import Design
        from .geometry import prepare
        from .pipeline import saved_settings

        src = project / "design.py"
        if not src.is_file():
            if (project / "pcb_spec.json").is_file() or (project / "inputs" / "pcb_spec.json").is_file():
                raise ValueError(
                    f"No built version and no design.py in {project}. "
                    "Run `t3build easyeda enclosure <project>` to create design.py from the existing board before opening Studio."
                )
            raise ValueError(f"No built version and no design.py in {project}")
        d = Design(project, saved_settings(project), None)
        runpy.run_path(str(src))["build"](d)
        d.finish()
        prepare(d)
        title = d.title
        summary = d.summary
        driver = d.driver
        params = d.params
        steps = d.steps
        supplies = d.supplies
        notes = d.notes
        print_warnings = [str(w) for w in getattr(d, "warnings", None) or []]
        print_hints = list(getattr(d, "print_hints", None) or [])
        boxes = np.array([p.mesh.bounds for p in d.parts.values() if p.process != "reference"])
        if len(boxes):
            size = [round(float(x), 1) for x in (boxes[:, 1].max(axis=0) - boxes[:, 0].min(axis=0))]
        for p in d.parts.values():
            density = float(p.density or 1.24)
            mass_g = p.info.get("solidGrams")
            if mass_g is None:
                mass_g = (float(p.info.get("volume", 0.0)) / 1000.0) * density
            rb = _rigid_body_props(p.mesh, density)
            parts_data.append(
                {
                    "id": p.id,
                    "label": p.label,
                    "color": p.color,
                    "process": p.process,
                    "material": p.material,
                    "mass_g": round(float(mass_g), 1),
                    "explode": [round(float(x), 1) for x in p.explode],
                    "motion": p.motion or {},
                    "bed": p.info.get("bed"),
                    "placement": p.info.get("placement"),
                    "note": p.note,
                    "ops": live_ops.get(p.id, [])[-12:],
                    **rb,
                    **_pack_mesh_b64(p.mesh.vertices, p.mesh.faces, max_faces=3200),
                }
            )

    lang = _page_language(
        project, title,
        [summary, *(p["label"] for p in parts_data), *(p.get("label") for p in params.values()),
         *(_step_text(s) for s in steps)],
    )
    pcb = board_summary(project)
    circuit = circuit_summary(project)
    if ver is not None and (project / "pcb_mfg" / "jlcpcb_order_pack.zip").is_file():
        # Its words and the name it is saved under come from `order`, which can change while the page is open.
        downloads.append({"path": "pcb_mfg/jlcpcb_order_pack.zip", "url": "/artifact/pcb_mfg/jlcpcb_order_pack.zip",
                          "group": "pcb"})
    return {
        "title": title,
        "lang": lang,
        "summary": summary,
        "projectId": hashlib.sha256(str(project.resolve()).encode("utf-8")).hexdigest()[:16],
        "version": resolved_version,
        "size": size,
        "checks": checks,
        "steps": steps,
        "supplies": supplies,
        "notes": notes,
        "driver": driver,
        "machine": {"name": machine_name, "bed": machine_bed},
        "downloads": downloads,
        "printWarnings": print_warnings,
        "printHints": print_hints,
        "shopping": shopping_list(shopping_parts if shopping_parts is not None else parts_data, supplies),
        "liveServer": live_server,
        "parts": parts_data,
        "studies": studies_data,
        "physics": _last_physics(project / "try_physics.json"),
        "pcbSpec": pcb,
        "order": order_state(project),
        "boardCounts": _board_counts(project),
        "boardImages": {} if live_server else _board_images(project),
        "sculta": sculta_source(project),
        "circuit": circuit,
        "firmware": firmware_summary(project),
    }


HTML_SHELL = """<!doctype html>
<html lang="@@LANG@@">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="icon" href="data:,">
<title>@@TITLE@@</title>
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
<script id="hand-mesh" type="application/json">@@HAND_MESH@@</script>
<script>
@@STUDIO_JS@@
</script>
@@EXTRA_SCRIPTS@@</body>
</html>
"""


def _studio_template() -> str:
    read = lambda name: (PANELS / name).read_text(encoding="utf-8")
    css = read("studio.css") + read("panels.css") + "\n"
    js = (
        "".join(read(name) for name in STUDIO_JS_BEFORE_HAND)
        + "".join(read(name) for name in HAND_JS) + "\n"
        + "".join(read(name) for name in STUDIO_JS_AFTER_HAND)
        + read("panels.js") + "\n"
        + "".join(read(name) for name in STUDIO_JS_BOOT)
    )
    return HTML_SHELL.replace("@@STUDIO_CSS@@", css).replace("@@STUDIO_JS@@", js)


HTML_TEMPLATE = _studio_template()


def render_html(
    project: Path,
    *,
    full_viewport: bool = False,
    live_server: bool = False,
    version_dir: Path | None = None,
    version_name: str | None = None,
    extra_meshes: dict | None = None,
    extra_scripts: str = "",
):
    project = Path(project).resolve()
    data = _collect_scene_data(
        project,
        live_server=live_server,
        version_dir=version_dir,
        version_name=version_name,
        extra_meshes=extra_meshes,
    )
    raw = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("<", r"\u003c")
    page = (
        _studio_template()
        .replace("@@HAND_MESH@@", (PANELS / "hand_mesh.json").read_text(encoding="utf-8").strip())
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


def export_preview(project: Path, output: Path | None = None):
    project = Path(project).resolve()
    page, data = render_html(project, full_viewport=False, live_server=False)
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
