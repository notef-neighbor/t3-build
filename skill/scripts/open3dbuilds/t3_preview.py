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

# The hints of `printers.preflight` about parts that fail without supports, in both of its languages.
NEEDS_SUPPORT = re.compile(r"no flat first layer|hang free|无可靠首层|悬空面")
# Hints that a brim, another orientation or a lower part answers.
OTHER_GEOMETRY = re.compile(r"small first layer|close to the rated height|首层接触小|接近机型的标称高度")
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


def _plate_hint(print_warnings) -> str:
    """What the check of the plates found. It is no slicer, so it never promises a finished print."""
    if any(NEEDS_SUPPORT.search(w) for w in print_warnings):
        return "Opens in Bambu Studio, PrusaSlicer & OrcaSlicer. Enable supports there before you print"
    if any(OTHER_GEOMETRY.search(w) for w in print_warnings):
        return "Opens in Bambu Studio, PrusaSlicer & OrcaSlicer. Check the print warnings before you print"
    return "No geometry issues detected — preview in your slicer before printing"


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


def _order_download(pcb, mfg, circuit, lang):
    # Match the PCB panel: the imported board and the KiCad file in the pack may have different names.
    source = (pcb or {}).get("source") or {}
    kicad = mfg.get("files", {}).get("kicadPcb", {}).get("name")
    names = {name for name in (source.get("board") or source.get("file"), Path(kicad).stem if kicad else None) if name}
    sim = circuit.get("lastSim") or {}
    circuit_failed = sim.get("verdict") == "fail" and (
        not sim.get("board") or not names or sim["board"] in names
    )
    circuit_shorted = circuit_failed and any(
        c.get("id") == "power_short" and c.get("status") == "fail"
        for c in (sim.get("checks") or [])
    )
    pcb_blocked = circuit_failed or mfg.get("packReady") is False
    circuit_warning = ("⚠️ 回路エラー — 通電・発注禁止（調査用 ZIP）" if lang == "ja"
                       else "⚠️ Circuit Fail — Do not order (Inspect ZIP)")
    preflight_warning = ("⚠️ 基板チェック未通過 — 確認用 ZIP" if lang == "ja"
                         else "⚠️ DRC/Preflight Fail — Inspect ZIP only")
    short_desc = ("電源が短絡しています。通電・発注しないでください" if lang == "ja"
                  else "SHORT CIRCUIT — do not power or order this board")
    normal_desc = "Gerbers, LCSC BOM, Pick & Place CPL & KiCad project"
    return {
        "path": "pcb_mfg/jlcpcb_order_pack.zip",
        "url": "/artifact/pcb_mfg/jlcpcb_order_pack.zip",
        "group": "pcb",
        "blocked": pcb_blocked,
        "circuitFailed": circuit_failed,
        "primary": not pcb_blocked,
        "label": circuit_warning if circuit_failed else preflight_warning if pcb_blocked else "JLCPCB Order Pack (ZIP)",
        "circuitWarning": circuit_warning,
        "preflightWarning": preflight_warning,
        "shortDesc": short_desc,
        "normalDesc": normal_desc,
        "desc": short_desc if circuit_shorted else normal_desc,
    }


def _collect_scene_data(
    project: Path,
    live_server: bool = False,
    *,
    version_dir: Path | None = None,
    version_name: str | None = None,
    extra_meshes: dict | None = None,
):
    import trimesh

    from .pipeline import versions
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
                "desc": _plate_hint(print_warnings),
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
        from .pcb_gen import mfg_summary

        mfg = (pcb or {}).get("mfg") or mfg_summary(project)
        downloads.append(_order_download(pcb, mfg, circuit, lang))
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
        "liveServer": live_server,
        "parts": parts_data,
        "studies": studies_data,
        "physics": _last_physics(project / "try_physics.json"),
        "pcbSpec": pcb,
        "boardCounts": _board_counts(project),
        "boardImages": {} if live_server else _board_images(project),
        "sculta": sculta_source(project),
        "circuit": circuit,
        "firmware": firmware_summary(project),
    }


HTML_TEMPLATE = """<!doctype html>
<html lang="@@LANG@@">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="icon" href="data:,">
<title>@@TITLE@@</title>
<style>
  *, *::before, *::after { box-sizing: border-box; }
  :root {
    --c-bg: #111110;
    --c-bar: #171715;
    --c-panel: rgba(25, 25, 23, 0.92);
    --c-panel-solid: #1b1b19;
    --c-border: rgba(255, 255, 255, 0.11);
    --c-text: #ecebe7;
    --c-muted: #98968f;
    --c-terra: #d97757;
    --c-blue: #3b82f6;
    --c-green: #4ade80;
    --c-amber: #f59e0b;
    --c-red: #f87171;
    --c-purple: #a855f7;
  }
  html, body {
    margin: 0; padding: 0;
    font-family: var(--font-sans, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif);
    color: var(--c-text);
    background: @@BODY_BG@@;
  }
  .studio {
    display: flex; flex-direction: column; width: 100%;
    height: @@STUDIO_HEIGHT@@;
    background: var(--c-bg);
    border: @@STUDIO_BORDER@@;
    border-radius: @@STUDIO_RADIUS@@;
    overflow: hidden; position: relative;
  }
  /* Top T3 Build Studio Tab Bar */
  .topbar {
    display: flex; align-items: center; justify-content: space-between; gap: 8px;
    height: 44px; padding: 0 12px;
    background: var(--c-bar);
    border-bottom: 1px solid var(--c-border);
    flex-shrink: 0;
  }
  .top-left { display: flex; align-items: center; gap: 8px; min-width: 0; flex: 1; }
  .brand {
    display: inline-flex; align-items: center; gap: 7px; flex-shrink: 0;
    padding-right: 10px; border-right: 1px solid var(--c-border);
    color: var(--c-text); font: 600 12.5px/1 var(--font-sans, sans-serif); letter-spacing: -0.01em;
    user-select: none;
  }
  .brand-mark {
    width: 17px; height: 17px; border-radius: 5px; flex-shrink: 0;
    display: inline-flex; align-items: center; justify-content: center;
    background: linear-gradient(135deg, #e78a68 0%, #c86140 100%);
    color: #16110e; box-shadow: 0 1px 4px rgba(217,119,87,0.35);
  }
  .brand-mark svg { width: 11px; height: 11px; stroke: currentColor; fill: none; stroke-width: 2.3; }
  .tabstrip { display: flex; align-items: center; gap: 4px; overflow-x: auto; scrollbar-width: none; min-width: 0; }
  .tabstrip::-webkit-scrollbar { display: none; }
  .tabstrip.more-right { -webkit-mask-image: linear-gradient(90deg, #000 calc(100% - 30px), transparent); mask-image: linear-gradient(90deg, #000 calc(100% - 30px), transparent); }
  .tabstrip.more-left { -webkit-mask-image: linear-gradient(270deg, #000 calc(100% - 30px), transparent); mask-image: linear-gradient(270deg, #000 calc(100% - 30px), transparent); }
  .tabstrip.more-left.more-right {
    -webkit-mask-image: linear-gradient(90deg, transparent, #000 30px, #000 calc(100% - 30px), transparent);
    mask-image: linear-gradient(90deg, transparent, #000 30px, #000 calc(100% - 30px), transparent);
  }
  .navtab {
    display: inline-flex; align-items: center; gap: 6px; flex-shrink: 0;
    height: 30px; padding: 0 11px; border-radius: 7px; border: 1px solid transparent;
    background: transparent; color: var(--c-muted);
    font: 500 12.5px/1 var(--font-sans, sans-serif); cursor: pointer; white-space: nowrap;
    transition: background 0.14s, color 0.14s, border-color 0.14s;
  }
  .navtab:hover { color: var(--c-text); background: rgba(255,255,255,0.05); }
  .navtab.active {
    background: rgba(255,255,255,0.09); color: #fff;
    border-color: rgba(255,255,255,0.12);
  }
  .navtab svg { width: 14px; height: 14px; stroke: currentColor; fill: none; stroke-width: 1.8; }
  .navtab .dot { width: 6px; height: 6px; border-radius: 50%; flex-shrink: 0; }
  /* The full line height keeps the lower part of letters like "g", which the clipping would cut off. */
  .navtab .nt-label { max-width: 160px; overflow: hidden; text-overflow: ellipsis; line-height: 1.4; }
  .top-right { display: flex; align-items: center; gap: 6px; flex-shrink: 0; }
  .doc-title {
    max-width: min(240px, 22vw); overflow: hidden; text-overflow: ellipsis; white-space: nowrap;
    font: 500 12.5px/1.3 var(--font-sans, sans-serif); color: var(--c-text);
  }
  @media (max-width: 760px) { .doc-title { display: none; } }
  .ver-pill {
    font: 500 11px/1 ui-monospace, SFMono-Regular, Menlo, monospace;
    padding: 4px 7px; border-radius: 5px;
    background: rgba(255,255,255,0.07); color: var(--c-muted);
  }
  .upd-pill {
    display: inline-flex; align-items: center; gap: 4px;
    font: 600 11px/1 var(--font-sans, sans-serif);
    padding: 4px 8px; border-radius: 5px;
    border: 1px solid rgba(217,119,87,0.45);
    background: rgba(217,119,87,0.16); color: #f7b79c;
    cursor: pointer; white-space: nowrap;
  }
  .upd-pill:hover { background: rgba(217,119,87,0.28); color: #fff; }
  .upd-pill[hidden] { display: none; }
  /* Stage */
  .stage { position: relative; flex: 1; min-height: 0; overflow: hidden; }
  canvas#gl { width: 100%; height: 100%; display: block; cursor: grab; touch-action: none; }
  canvas#gl.hover-part { cursor: pointer; }
  canvas#gl.grabbing-part { cursor: grabbing; }
  canvas#gl.crosshair { cursor: crosshair; }

  /* Floating Top-Right Toolbar inside Stage */
  .stage-tr {
    position: absolute; top: 12px; right: 12px; z-index: 5;
    display: flex; align-items: center; gap: 4px;
    padding: 4px; border-radius: 9px;
    background: var(--c-panel); border: 1px solid var(--c-border);
    backdrop-filter: blur(10px);
  }
  .icbtn {
    display: inline-flex; align-items: center; justify-content: center; gap: 5px;
    height: 28px; padding: 0 8px; border-radius: 6px; border: 0;
    background: transparent; color: var(--c-muted);
    font: 500 12px/1 var(--font-sans, sans-serif); cursor: pointer;
  }
  .icbtn:hover { background: rgba(255,255,255,0.08); color: #fff; }
  .icbtn.active { background: rgba(255,255,255,0.13); color: #fff; }
  .icbtn svg { width: 15px; height: 15px; stroke: currentColor; fill: none; stroke-width: 1.7; }
  .sep { width: 1px; height: 16px; background: var(--c-border); margin: 0 2px; }

  /* View dropdown */
  .view-menu {
    position: absolute; top: 44px; right: 12px; z-index: 8; display: none;
    flex-direction: column; gap: 2px; padding: 5px; min-width: 112px;
    border-radius: 9px; background: var(--c-panel-solid); border: 1px solid var(--c-border);
    box-shadow: 0 12px 30px rgba(0,0,0,0.45);
  }
  .view-menu.open { display: flex; }

  /* Right Floating Drawer (Parts / Results / Steps) */
  .drawer {
    position: absolute; top: 52px; right: 12px; width: 292px; max-height: calc(100% - 124px); z-index: 4;
    display: flex; flex-direction: column;
    background: var(--c-panel); border: 1px solid var(--c-border);
    border-radius: 13px; backdrop-filter: blur(14px);
    box-shadow: 0 16px 40px rgba(0,0,0,0.45);
    overflow: hidden; transition: opacity 0.15s, transform 0.15s, max-height 0.18s;
  }
  .drawer.tall { bottom: 64px; max-height: none; }
  .drawer.hidden { opacity: 0; pointer-events: none; transform: translateX(12px); }
  .sheet-handle { display: none; }
  .drawer-scroll { flex: 1; overflow-y: auto; padding: 12px 13px; min-height: 0; }
  .drawer-scroll::-webkit-scrollbar { width: 5px; }
  .drawer-scroll::-webkit-scrollbar-thumb { background: rgba(255,255,255,0.15); border-radius: 99px; }

  /* Parts Tree */
  .part-item { margin-bottom: 4px; }
  .part-row {
    display: flex; align-items: center; gap: 7px; padding: 5px 6px; border-radius: 6px;
    cursor: pointer; font-size: 12.5px;
  }
  .part-row:hover { background: rgba(255,255,255,0.06); }
  .part-row.selected { background: rgba(217,119,87,0.18); }
  .swatch { width: 10px; height: 10px; border-radius: 3px; flex-shrink: 0; border: 1px solid rgba(255,255,255,0.2); }
  .pname { flex: 1; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  .pmat { font-size: 11px; color: var(--c-muted); font-family: ui-monospace, monospace; }
  .ops-list { padding: 2px 0 4px 22px; display: none; }
  .part-item.open .ops-list { display: block; }
  .op-row { display: flex; justify-content: space-between; font-size: 11px; color: var(--c-muted); padding: 2px 4px; }
  .drawer-foot {
    border-top: 1px solid var(--c-border); padding: 10px 12px;
    display: flex; flex-direction: column; gap: 6px; font-size: 12px;
  }
  .kv { display: flex; justify-content: space-between; align-items: center; color: var(--c-muted); }
  .kv b { color: var(--c-text); font-weight: 500; font-family: ui-monospace, monospace; font-size: 11.5px; }
  .joint-box {
    margin-top: 6px; padding-top: 8px; border-top: 1px solid var(--c-border);
    display: flex; flex-direction: column; gap: 6px;
  }
  .joint-row { display: flex; align-items: center; justify-content: space-between; gap: 8px; font-size: 12px; }
  .joint-row input[type=range] { flex: 1; accent-color: var(--c-terra); }
  .joint-num {
    width: 58px; text-align: right; font: 500 11.5px/1 ui-monospace, monospace;
    background: rgba(255,255,255,0.07); border: 1px solid var(--c-border);
    border-radius: 5px; padding: 4px 6px; color: var(--c-text);
  }

  /* Stress Results Card (Tinted Verdict + Honest Peak vs Blended Metrics) */
  .sf-banner {
    padding: 10px 11px; border-radius: 10px; margin-bottom: 10px;
    border: 1px solid var(--c-border); background: rgba(255,255,255,0.04);
  }
  .sf-banner.sf-pass { background: rgba(74,222,128,0.11); border-color: rgba(74,222,128,0.34); }
  .sf-banner.sf-warn { background: rgba(245,158,11,0.12); border-color: rgba(245,158,11,0.38); }
  .sf-banner.sf-bad { background: rgba(248,113,113,0.13); border-color: rgba(248,113,113,0.42); }
  .sf-head { display: flex; justify-content: space-between; align-items: baseline; gap: 6px; }
  .sf-num { font-size: 16px; font-weight: 600; color: #fff; }
  .sf-pass { font-size: 11.5px; font-weight: 600; color: var(--c-green); }
  .sf-warn { font-size: 11.5px; font-weight: 600; color: var(--c-amber); }
  .sf-bad { font-size: 11.5px; font-weight: 600; color: var(--c-red); }
  .sf-sub { display: flex; justify-content: space-between; font-size: 11px; color: var(--c-muted); margin-top: 4px; gap: 8px; }
  .sf-note { font-size: 11px; line-height: 1.4; color: #fde68a; margin-top: 6px; }
  .sf-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin: 8px 0 10px; }
  .sf-metric {
    padding: 7px 8px; border-radius: 8px; background: rgba(255,255,255,0.04); border: 1px solid var(--c-border);
  }
  .sf-metric span { display: block; font-size: 10.5px; color: var(--c-muted); margin-bottom: 2px; }
  .sf-metric b { font: 600 12.5px/1.2 ui-monospace, monospace; color: #fff; }
  .sf-metric small { display: block; font-size: 10px; color: var(--c-muted); margin-top: 2px; }
  .margin-wrap { margin: 10px 0; }
  .margin-labels { display: flex; justify-content: space-between; font-size: 11px; color: var(--c-muted); margin-bottom: 4px; }
  .margin-vals { display: flex; justify-content: space-between; font: 600 12px/1 ui-monospace, monospace; margin-bottom: 6px; }
  .margin-bar {
    position: relative; height: 10px; border-radius: 5px; overflow: hidden;
    background: linear-gradient(90deg, #3b82f6 0%, #06b6d4 22%, #22c55e 45%, #eab308 72%, #d97757 100%);
  }
  .margin-mark {
    position: absolute; top: -2px; bottom: -2px; width: 2.5px; background: #fff;
    box-shadow: 0 0 4px rgba(0,0,0,0.8);
  }
  .details-fold { margin-top: 8px; border-top: 1px solid var(--c-border); padding-top: 8px; }
  .details-fold summary { font-size: 12px; font-weight: 500; color: var(--c-muted); cursor: pointer; user-select: none; }
  .details-fold[open] summary { color: #fff; margin-bottom: 6px; }
  .action-btn {
    width: 100%; margin: 6px 0; padding: 7px 10px; border-radius: 7px;
    border: 1px solid var(--c-border); background: rgba(255,255,255,0.06);
    color: var(--c-text); font: 500 12px/1 var(--font-sans, sans-serif); cursor: pointer;
    text-align: center;
  }
  .action-btn:hover { background: rgba(255,255,255,0.12); border-color: var(--c-terra); }
  .toggle-row { display: flex; align-items: center; justify-content: space-between; margin: 10px 0 6px; font-size: 12px; }
  .switch {
    position: relative; width: 34px; height: 19px; border-radius: 99px; border: 0;
    background: rgba(255,255,255,0.18); cursor: pointer; transition: background 0.15s;
  }
  .switch.on { background: var(--c-blue); }
  .switch::after {
    content: ""; position: absolute; top: 2.5px; left: 2.5px; width: 14px; height: 14px;
    border-radius: 50%; background: #fff; transition: transform 0.15s;
  }
  .switch.on::after { transform: translateX(15px); }
  .caption { font-size: 11px; line-height: 1.45; color: var(--c-muted); margin-top: 8px; }
  .details-box { margin-top: 10px; padding-top: 8px; border-top: 1px solid var(--c-border); display: flex; flex-direction: column; gap: 5px; font-size: 11.5px; }

  /* Number scale of the stress colors */
  .mpa-scale { display: grid; grid-template-columns: auto 132px auto; align-items: center; gap: 3px 8px; font: 500 11px/1.2 ui-monospace, SFMono-Regular, Menlo, monospace; }
  .mpa-bar { height: 9px; border-radius: 5px; }
  .mpa-scale small { grid-column: 1 / -1; text-align: center; font: 500 11px/1.3 var(--font-sans, sans-serif); color: var(--c-muted); }

  /* Parts that need attention before printing */
  .print-warn {
    margin-bottom: 10px; padding: 9px 11px; border-radius: 9px; font-size: 12px; line-height: 1.42;
    background: rgba(245,158,11,0.13); border: 1px solid rgba(245,158,11,0.5); color: #fde9bd;
  }
  .print-warn > b { display: block; color: #fcd34d; font-weight: 600; }
  .print-warn ul { margin: 4px 0 0; padding-left: 16px; }
  .print-warn li + li { margin-top: 3px; }
  .print-warn .more-parts {
    padding: 2px 7px; border: 1px solid rgba(245,158,11,0.5); border-radius: 99px; cursor: pointer;
    background: rgba(245,158,11,0.16); color: #fcd34d; font: 600 11px/1.3 var(--font-sans, sans-serif);
  }
  .step-tip.warn { border-left-color: var(--c-amber); color: #fde9bd; }

  /* Build-it Phases, Purpose-Led Downloads, Steps & Parts */
  .build-head { display: flex; align-items: flex-start; justify-content: space-between; gap: 8px; margin-bottom: 8px; }
  .build-title { font-weight: 600; font-size: 14px; color: #fff; line-height: 1.25; }
  .build-meta { font-size: 11.5px; color: var(--c-muted); margin-top: 2px; }
  .dl-wrap { position: relative; flex-shrink: 0; }
  .dl-trigger {
    display: inline-flex; align-items: center; gap: 5px; height: 28px; padding: 0 10px; border-radius: 7px;
    background: #f4f3ef; color: #141413; font: 600 11.5px/1 var(--font-sans, sans-serif); border: 0; cursor: pointer;
  }
  .dl-trigger:hover { background: #fff; }
  .dl-menu {
    position: absolute; top: 34px; right: 0; z-index: 25; width: 256px; padding: 6px;
    border-radius: 11px; background: var(--c-panel-solid); border: 1px solid rgba(255,255,255,0.16);
    box-shadow: 0 16px 40px rgba(0,0,0,0.62); display: none; flex-direction: column; gap: 3px;
  }
  .dl-menu.open { display: flex; }
  .dl-item {
    display: flex; flex-direction: column; gap: 2px; padding: 7px 9px; border-radius: 7px;
    text-decoration: none; color: var(--c-text); background: transparent; border: 0; text-align: left; cursor: pointer;
  }
  .dl-item:hover { background: rgba(255,255,255,0.08); }
  .dl-item b { font: 600 12px/1.2 var(--font-sans, sans-serif); color: #fff; }
  .dl-item span { font: 400 11px/1.3 var(--font-sans, sans-serif); color: var(--c-muted); }
  .dl-item.primary { background: rgba(217,119,87,0.15); border: 1px solid rgba(217,119,87,0.35); }
  .dl-item.disabled { opacity: 0.6; cursor: default; }
  .dl-item.blocked { background: rgba(248,113,113,0.12); border: 1px solid var(--c-red); opacity: 1; }
  .dl-item.blocked b { color: var(--c-red); }
  .dl-item.cut { flex-direction: row; align-items: center; gap: 6px; cursor: default; }
  .dl-item.cut b { flex: 1; min-width: 0; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  .dl-item.cut:hover { background: transparent; }
  .cut-files { display: inline-flex; gap: 4px; }
  .cut-files :is(a, i) {
    padding: 5px 6px; border-radius: 6px; border: 1px solid var(--c-border); background: rgba(255,255,255,0.05);
    font: 600 11px/1 var(--font-sans, sans-serif); color: var(--c-text); text-decoration: none;
  }
  .cut-files a:hover { background: rgba(217,119,87,0.22); }
  .cut-files i { opacity: 0.6; }
  .phase-cards { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin-bottom: 10px; }
  .phase-card {
    padding: 8px 9px; border-radius: 9px; border: 1px solid var(--c-border); background: rgba(255,255,255,0.03);
    text-align: left; cursor: pointer; color: var(--c-text); transition: border-color 0.14s, background 0.14s;
  }
  .phase-card:hover { background: rgba(255,255,255,0.06); }
  .phase-card.active { background: rgba(217,119,87,0.14); border-color: rgba(217,119,87,0.5); }
  .phase-card .ph-k { font-size: 10px; text-transform: uppercase; letter-spacing: 0.04em; color: var(--c-muted); }
  .phase-card .ph-v { font: 600 12px/1.25 var(--font-sans, sans-serif); color: #fff; margin-top: 2px; }
  .build-subtabs { display: flex; gap: 4px; margin-bottom: 8px; }
  .build-subtabs button {
    flex: 1; height: 28px; border-radius: 7px; border: 1px solid var(--c-border);
    background: transparent; color: var(--c-muted); font: 500 12px/1 var(--font-sans, sans-serif); cursor: pointer;
  }
  .build-subtabs button.on { background: rgba(255,255,255,0.12); color: #fff; border-color: rgba(255,255,255,0.18); }
  .step-card {
    display: flex; gap: 9px; padding: 9px; border-radius: 9px; cursor: pointer;
    border: 1px solid transparent; margin-bottom: 6px;
  }
  .step-card:hover { background: rgba(255,255,255,0.05); }
  .step-card.active { background: rgba(217,119,87,0.15); border-color: rgba(217,119,87,0.42); }
  .step-num {
    width: 22px; height: 22px; border-radius: 50%; flex-shrink: 0;
    display: flex; align-items: center; justify-content: center;
    background: rgba(255,255,255,0.1); font: 600 11px/1 ui-monospace, monospace;
  }
  .step-card.active .step-num { background: #fff; color: #141413; }
  .step-body { flex: 1; min-width: 0; }
  .step-txt { font-size: 13px; line-height: 1.42; color: var(--c-text); white-space: pre-wrap; overflow-wrap: anywhere; }
  .step-tip {
    margin-top: 6px; padding: 6px 8px; border-radius: 7px; font-size: 11.5px; line-height: 1.38;
    background: rgba(255,255,255,0.06); color: #dcd9d0; border-left: 2px solid var(--c-terra);
  }
  .shop-box {
    margin-top: 10px; padding: 9px 10px; border-radius: 9px;
    background: rgba(255,255,255,0.03); border: 1px solid var(--c-border);
  }
  .shop-box h4 { margin: 0 0 6px; font: 600 12px/1.2 var(--font-sans, sans-serif); color: #fff; }
  .asm-segs { display: flex; gap: 3px; align-items: center; min-width: 110px; }
  .asm-seg {
    flex: 1; height: 5px; border-radius: 99px; background: rgba(255,255,255,0.16);
    border: 0; padding: 0; cursor: pointer; position: relative; overflow: hidden;
  }
  .asm-seg.done { background: var(--c-terra); }
  .asm-seg .asm-fill { display: block; height: 100%; background: #fff; width: 0%; }
  .dl-row { display: flex; flex-wrap: wrap; gap: 5px; margin: 8px 0 10px; }
  .dl-pill {
    display: inline-flex; align-items: center; gap: 4px; padding: 5px 9px; border-radius: 6px;
    background: #fff; color: #111; font: 600 11.5px/1 var(--font-sans, sans-serif);
    text-decoration: none; border: 0; cursor: pointer;
  }
  .dl-pill.sec { background: rgba(255,255,255,0.08); color: var(--c-text); border: 1px solid var(--c-border); font-weight: 500; }

  /* 3D Projected Callout Badges */
  .callouts { position: absolute; inset: 0; pointer-events: none; overflow: hidden; z-index: 3; }
  .callout {
    position: absolute; transform: translate(-50%, -125%);
    padding: 4px 9px; border-radius: 999px; font: 600 11px/1.2 var(--font-sans, sans-serif);
    white-space: nowrap; box-shadow: 0 4px 14px rgba(0,0,0,0.45);
  }
  .callout.peak { background: rgba(15,15,14,0.94); color: #fff; border: 1px solid rgba(255,255,255,0.24); }
  .callout.load { background: rgba(147,51,234,0.95); color: #fff; }
  .callout.fixed { background: rgba(35,35,33,0.9); color: #d6d3cd; border: 1px solid rgba(255,255,255,0.22); }
  .callout.meas { background: rgba(217,119,87,0.95); color: #fff; font-family: ui-monospace, monospace; }
  .callout.hint {
    background: rgba(20,20,18,0.9); color: #fff; border: 1px solid rgba(217,119,87,0.75);
    display: inline-flex; align-items: center; gap: 6px; padding: 5px 11px; font-size: 11.5px;
    box-shadow: 0 8px 22px rgba(0,0,0,0.45);
  }
  .callout.hint::before { content: ""; width: 7px; height: 7px; border-radius: 50%; background: var(--c-terra); }
  .callout.pin {
    transform: translate(-50%, -100%); min-width: 22px; height: 22px; padding: 0 5px; border-radius: 11px 11px 11px 2px;
    display: inline-flex; align-items: center; justify-content: center;
    background: #2563eb; color: #fff; border: 1.5px solid #fff; font: 700 11px/1 ui-monospace, monospace;
    pointer-events: auto; cursor: pointer;
  }
  /* A finger needs more room than the pin shows. */
  .callout.pin::after { content: ""; position: absolute; inset: -9px; }
  .callout.pin.replied { background: #15803d; }
  .callout.pin.old { border-style: dashed; opacity: 0.82; }
  .callout.pin:focus-visible { outline: 2px solid #93c5fd; outline-offset: 2px; }
  canvas#gl.crosshair ~ #pins .pin { pointer-events: none; }
  .pin-pop {
    position: absolute; z-index: 8; width: 236px; max-height: 190px; overflow-y: auto; padding: 9px 11px; border-radius: 10px;
    background: var(--c-panel-solid); border: 1px solid rgba(59,130,246,0.65); box-shadow: 0 14px 36px rgba(0,0,0,0.55);
    font-size: 12px; line-height: 1.45; white-space: pre-wrap; overflow-wrap: anywhere;
  }
  .pin-pop[hidden] { display: none; }
  .pin-pop b { display: block; font: 600 11px/1.4 ui-monospace, monospace; color: #93c5fd; }
  .pin-pop .pp-reply { margin-top: 6px; padding-top: 6px; border-top: 1px solid var(--c-border); }
  .pin-pop .pp-reply.none { color: var(--c-muted); }
  .callout.coin { background: rgba(20,20,18,0.72); color: #d6d3cd; font-size: 10px; font-weight: 500; padding: 3px 7px; }

  /* + Smart Scenario Popover & Persistent Change Mode Bar */
  .plus-btn {
    display: inline-flex; align-items: center; justify-content: center;
    width: 28px; height: 28px; border-radius: 7px; border: 1px solid var(--c-border);
    background: rgba(255,255,255,0.05); color: var(--c-text); font: 600 15px/1 sans-serif; cursor: pointer; flex-shrink: 0;
  }
  .plus-btn:hover { background: rgba(255,255,255,0.12); color: #fff; }
  .plus-menu {
    position: absolute; top: 46px; left: 16px; z-index: 25; width: 252px; max-height: calc(100% - 60px); overflow-y: auto; padding: 6px;
    border-radius: 11px; background: var(--c-panel-solid); border: 1px solid rgba(255,255,255,0.15);
    box-shadow: 0 16px 40px rgba(0,0,0,0.6); display: none; flex-direction: column; gap: 2px;
  }
  .plus-menu.open { display: flex; }
  .plus-item {
    display: flex; flex-direction: column; gap: 2px; padding: 7px 9px; border-radius: 7px;
    border: 0; background: transparent; color: var(--c-text); text-align: left; cursor: pointer;
  }
  .plus-item:hover { background: rgba(255,255,255,0.08); }
  .plus-item b { font: 600 12px/1.2 var(--font-sans, sans-serif); color: #fff; }
  .plus-item span { font: 400 11px/1.3 var(--font-sans, sans-serif); color: var(--c-muted); }
  #annotate-bar {
    position: absolute; top: 12px; left: 50%; transform: translateX(-50%); z-index: 9;
    display: none; align-items: center; gap: 8px; padding: 6px 12px; border-radius: 999px;
    background: rgba(37, 99, 235, 0.94); color: #fff; font: 600 12px/1.2 var(--font-sans, sans-serif);
    box-shadow: 0 8px 24px rgba(37,99,235,0.45);
  }
  #annotate-bar.open { display: inline-flex; }
  #annotate-bar button {
    border: 0; background: rgba(255,255,255,0.2); color: #fff; border-radius: 999px;
    padding: 3px 8px; font: 600 11px/1 var(--font-sans, sans-serif); cursor: pointer;
  }
  #sketch-svg { position: absolute; inset: 0; width: 100%; height: 100%; pointer-events: none; z-index: 4; }
  .mob-step-strip { display: none; }

  /* Bottom Floating Dock (Claude 3D Builds Signature!) */
  .dock-wrap {
    position: absolute; left: 50%; bottom: 14px; transform: translateX(-50%); z-index: 6;
    display: flex; flex-direction: column; align-items: center; gap: 6px; max-width: calc(100% - 24px);
  }
  .dock-sub {
    display: none; align-items: center; gap: 8px; padding: 6px 12px; border-radius: 9px;
    background: var(--c-panel); border: 1px solid var(--c-border); backdrop-filter: blur(10px);
    font-size: 12px;
  }
  .dock-sub.open { display: flex; }
  .dock-sub input[type=range] { width: 140px; accent-color: var(--c-terra); }
  .dock {
    display: flex; align-items: center; gap: 4px; padding: 5px 6px;
    border-radius: 12px; background: var(--c-panel); border: 1px solid var(--c-border);
    backdrop-filter: blur(12px); box-shadow: 0 12px 32px rgba(0,0,0,0.45);
  }
  .dock-btn {
    display: inline-flex; align-items: center; gap: 5px; height: 30px; padding: 0 10px;
    border-radius: 8px; border: 0; background: transparent; color: var(--c-text);
    font: 500 12px/1 var(--font-sans, sans-serif); cursor: pointer; white-space: nowrap;
  }
  .dock-btn:hover { background: rgba(255,255,255,0.08); }
  .dock-btn.primary { background: var(--c-blue); color: #fff; }
  .dock-btn.cta { background: #f4f3ef; color: #141413; font-weight: 600; }
  .dock-btn.cta:hover { background: #fff; }
  .dock-btn svg { width: 14px; height: 14px; stroke: currentColor; fill: none; stroke-width: 1.8; }

  /* Try-it Minimal Telemetry HUD */
  .try-hud {
    display: flex; flex-direction: column; align-items: center; gap: 6px;
    padding: 8px 14px; border-radius: 12px;
    background: rgba(20, 20, 18, 0.88); border: 1px solid rgba(255,255,255,0.12);
    backdrop-filter: blur(12px); box-shadow: 0 12px 32px rgba(0,0,0,0.38);
  }
  .try-stats { display: flex; gap: 14px; font: 500 12px/1 ui-monospace, monospace; color: #e8e6e0; }
  .try-stats span b { color: #fff; margin-left: 4px; }
  .try-actions { display: flex; align-items: center; gap: 6px; }

  /* Pin-to-Edit Popover */
  .note-pop {
    position: absolute; z-index: 9; display: none; flex-direction: column; gap: 6px;
    width: 230px; padding: 9px; border-radius: 10px;
    background: var(--c-panel-solid); border: 1px solid var(--c-terra);
    box-shadow: 0 14px 36px rgba(0,0,0,0.55);
  }
  .note-pop.open { display: flex; }
  .note-pop .np-loc { font: 500 10.5px/1.2 ui-monospace, monospace; color: var(--c-terra); }
  .note-pop textarea {
    display: block; width: 100%; height: 50px; max-height: 130px; padding: 6px 8px; border-radius: 6px; border: 1px solid var(--c-border);
    background: rgba(255,255,255,0.06); color: #fff; font: 400 12px/1.4 var(--font-sans, sans-serif); outline: none; resize: vertical;
  }
  .note-pop textarea:focus { border-color: var(--c-terra); }
  .note-pop .np-keys { margin-right: auto; align-self: center; font-size: 11px; color: var(--c-muted); }
  /* iOS zooms into the page when a field with smaller text gets the focus. */
  @media (max-width: 560px), (pointer: coarse) {
    .note-pop textarea { height: 62px; font-size: 16px; }
    .note-pop .np-keys { display: none; }
  }
  .note-pop .np-row { display: flex; justify-content: flex-end; gap: 5px; }
  .toast {
    position: absolute; top: 14px; left: 50%; transform: translateX(-50%); z-index: 10;
    padding: 6px 12px; border-radius: 999px; font-size: 12px; font-weight: 500;
    background: rgba(20,20,18,0.92); border: 1px solid var(--c-terra); color: #fff;
    display: none; pointer-events: none;
  }
  .stage.following .toast, .stage.has-reload .toast { top: 52px; }
  .stage:has(#annotate-bar.open) .toast { top: 56px; }
  /* The bar goes below the toolbar where both do not fit beside each other. */
  @media (max-width: 760px) {
    #annotate-bar { top: 52px; }
    .stage:has(#annotate-bar.open) :is(.toast, .live-bar) { top: 108px; }
  }

  /* Stress tab preview (hover / keyboard focus) */
  #tab-tip {
    position: absolute; top: 48px; left: 12px; z-index: 20; width: 236px; padding: 11px 12px;
    border-radius: 11px; background: var(--c-panel-solid); border: 1px solid var(--c-border);
    box-shadow: 0 16px 40px rgba(0,0,0,0.55); pointer-events: none;
    opacity: 0; visibility: hidden; transform: translateY(-4px);
    transition: opacity 0.12s, transform 0.12s, visibility 0.12s;
  }
  #tab-tip.open { opacity: 1; visibility: visible; transform: none; }
  #tab-tip .margin-wrap { margin: 9px 0 10px; }
  #tab-tip .kv { font-size: 11.5px; margin-top: 4px; }

  /* Following Agent: banner, viewport border, reload offer */
  .live-bar {
    position: absolute; top: 12px; left: 12px; z-index: 8; max-width: calc(100% - 290px);
    display: flex; flex-wrap: wrap; align-items: center; gap: 6px; pointer-events: none;
  }
  .live-bar > [hidden] { display: none !important; }
  #follow-banner {
    display: flex; align-items: center; gap: 7px; min-width: 0; max-width: 100%;
    padding: 7px 12px; border-radius: 999px; background: #d97757; color: #1a0f0a;
    font: 600 12px/1.2 var(--font-sans, sans-serif); box-shadow: 0 6px 20px rgba(0,0,0,0.35);
  }
  #follow-banner .fb-dot { width: 7px; height: 7px; border-radius: 50%; background: #1a0f0a; flex-shrink: 0; }
  #follow-text { overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
  #btn-reload {
    pointer-events: auto; padding: 7px 12px; border-radius: 999px; cursor: pointer;
    background: var(--c-panel-solid); color: #fff; border: 1px solid #d97757;
    font: 600 12px/1.2 var(--font-sans, sans-serif); white-space: nowrap;
  }
  #pin-pill {
    display: inline-flex; align-items: center; gap: 7px; padding: 5px 6px 5px 11px; border-radius: 999px; pointer-events: auto;
    background: var(--c-panel-solid); border: 1px solid rgba(59,130,246,0.65); color: var(--c-text);
    font: 500 12px/1.2 var(--font-sans, sans-serif);
  }
  #pin-pill button {
    width: 20px; height: 20px; padding: 0; border: 0; border-radius: 50%; cursor: pointer;
    background: rgba(255,255,255,0.1); color: var(--c-text); font-size: 12px; line-height: 1;
  }
  #btn-reload:hover { background: #d97757; color: #1a0f0a; }
  .stage.following::after {
    content: ""; position: absolute; inset: 0; z-index: 7; pointer-events: none;
    border: 2px solid #d97757; box-shadow: inset 0 0 22px rgba(217,119,87,0.35);
  }
  @media (prefers-reduced-motion: no-preference) {
    .stage.following::after { animation: follow-pulse 1.9s ease-in-out infinite; }
    #follow-banner .fb-dot { animation: follow-pulse 1.9s ease-in-out infinite; }
    #try-engine.connecting { animation: follow-pulse 1.2s ease-in-out infinite; }
  }
  @keyframes follow-pulse { 50% { opacity: 0.35; } }
  @media (max-width: 620px) {
    .live-bar { top: 56px; max-width: calc(100% - 24px); }
    .stage.following .toast, .stage.has-reload .toast { top: 96px; }
  }

  /* Reference layer switches, segmented control, build player */
  .layers-box { padding: 2px 6px 9px; margin-bottom: 8px; border-bottom: 1px solid var(--c-border); }
  .layers-box .toggle-row { margin: 7px 0 0; }
  .layers-box .lname { display: inline-flex; align-items: center; gap: 7px; }
  .layers-box .lcount { color: var(--c-muted); font: 500 11px/1 ui-monospace, monospace; }
  .part-item.off { opacity: 0.42; }
  .seg { display: inline-flex; gap: 2px; padding: 2px; border-radius: 9px; background: rgba(255,255,255,0.07); }
  .seg button {
    height: 26px; padding: 0 10px; border: 0; border-radius: 7px; background: transparent; color: var(--c-muted);
    font: 500 12px/1 var(--font-sans, sans-serif); cursor: pointer; white-space: nowrap;
  }
  .seg button.on { background: rgba(255,255,255,0.14); color: #fff; }
  .illus {
    font: 500 10.5px/1 var(--font-sans, sans-serif); color: var(--c-muted); white-space: nowrap;
    padding: 4px 7px; border-radius: 5px; border: 1px dashed rgba(255,255,255,0.24);
  }
  .try-tilt { display: inline-flex; align-items: center; gap: 6px; font-size: 12px; color: var(--c-muted); }
  .try-tilt input { width: 84px; accent-color: var(--c-terra); }
  .try-tilt output { min-width: 30px; font-family: ui-monospace, monospace; color: var(--c-text); }
  .dock, .try-stats, .try-actions { flex-wrap: wrap; justify-content: center; }
  .dock-wrap { width: max-content; }

  /* Mobile-first inline card ergonomics (360-560px): zero overlap between dock, active step & sheet */
  @media (max-width: 560px) {
    .topbar { height: 42px; padding: 0 8px; gap: 6px; }
    .top-left { gap: 5px; }
    .brand { padding-right: 6px; }
    .brand-name { display: none; }
    .navtab { height: 30px; padding: 0 8px; font-size: 12px; gap: 4px; }
    .ver-pill { padding: 3px 6px; font-size: 10.5px; }
    .stage-tr { top: 8px; right: 8px; padding: 3px; gap: 2px; }
    .icbtn { height: 28px; padding: 0 7px; font-size: 11.5px; }
    .view-menu { top: 42px; right: 8px; }
    .sheet-handle {
      display: flex; align-items: center; justify-content: center; gap: 6px;
      height: 22px; flex-shrink: 0; cursor: pointer; border: 0; background: transparent; width: 100%;
    }
    .sheet-handle::before { content: ""; width: 34px; height: 4px; border-radius: 99px; background: rgba(255,255,255,0.25); }
    .drawer, .drawer.tall, .drawer.wide-pcb, .drawer.wide-circuit, .drawer.wide-firmware, .drawer.wide-sculta {
      top: auto; left: 8px; right: 8px; bottom: calc(max(96px, 14px + var(--dock-h, 82px)) + env(safe-area-inset-bottom, 0px));
      width: auto; max-width: none; max-height: min(34vh, 42%);
      border-radius: 14px;
    }
    .drawer.sheet-collapsed { max-height: 24px; }
    .drawer.sheet-collapsed .drawer-scroll, .drawer.sheet-collapsed .drawer-foot { display: none; }
    .drawer.hidden { transform: translateY(14px); }
    /* --dock-h and --strip-h are the measured heights, see watchMobileBars(). */
    .mob-step-strip.show {
      display: flex; align-items: center; justify-content: space-between; gap: 8px;
      position: absolute; left: 8px; right: 8px; bottom: calc(14px + var(--dock-h, 86px) + env(safe-area-inset-bottom, 0px)); z-index: 5;
      padding: 6px 10px; border-radius: 11px;
      background: rgba(22,22,20,0.95); border: 1px solid rgba(217,119,87,0.42);
      backdrop-filter: blur(12px); box-shadow: 0 8px 24px rgba(0,0,0,0.45);
    }
    .mob-step-strip .ms-mid { flex: 1; min-width: 0; text-align: center; cursor: pointer; }
    .mob-step-strip .ms-k::after { content: " ▴"; }
    .mob-step-strip .ms-k { font: 600 10px/1.1 ui-monospace, monospace; color: var(--c-terra); }
    .mob-step-strip .ms-v { font: 600 12px/1.3 var(--font-sans, sans-serif); color: #fff; margin-top: 2px; overflow: hidden; display: -webkit-box; -webkit-line-clamp: 2; line-clamp: 2; -webkit-box-orient: vertical; }
    .mob-step-strip button {
      width: 30px; height: 30px; border-radius: 8px; border: 1px solid var(--c-border);
      background: rgba(255,255,255,0.06); color: #fff; font-size: 13px; cursor: pointer; flex-shrink: 0;
    }
    .mob-step-strip button:disabled { opacity: 0.35; }
    .stage.has-mob-step .drawer { bottom: calc(20px + var(--dock-h, 86px) + var(--strip-h, 52px) + env(safe-area-inset-bottom, 0px)); max-height: min(30vh, 36%); }
    .stage.has-mob-step .drawer.sheet-collapsed { max-height: 24px; }
    /* The open sheet shows the same step. */
    .stage.has-mob-step:has(.drawer:not(.hidden):not(.sheet-collapsed)) .mob-step-strip { display: none; }
    .stage.has-mob-step .dock-wrap { width: calc(100% - 16px); }
    .stage.has-mob-step .dock-sub { width: 100%; }
    .stage.has-mob-step .dock-sub input[type=range] { flex: 1; width: auto !important; min-width: 60px; height: 28px; }
    .stage.has-mob-step :is(#b-top, .asm-segs, .dock-count) { display: none; }
    .dock-wrap { bottom: calc(8px + env(safe-area-inset-bottom, 0px)); max-width: calc(100% - 16px); }
    .dock { padding: 4px 5px; gap: 3px; border-radius: 11px; }
    .dock-btn { height: 32px; padding: 0 9px; font-size: 11.5px; }
    .dock-sub { padding: 5px 9px; gap: 6px; font-size: 11.5px; }
    .dock-sub input[type=range] { width: 100px; }
    .try-hud { padding: 6px 10px; gap: 5px; }
    .try-stats { gap: 8px; font-size: 11px; }
    #annotate-bar { white-space: nowrap; }
    #annotate-bar button { min-width: 56px; min-height: 32px; }
    .build-head { flex-wrap: wrap; }
    .dl-wrap:has(.dl-menu.open) { flex-basis: 100%; }
    .dl-menu { position: static; width: auto; margin-top: 6px; padding: 3px; gap: 0; box-shadow: none; }
    .dl-item { padding: 4px 8px; gap: 1px; }
    .stage .drawer:not(.sheet-collapsed):has(.dl-menu.open) { max-height: calc(100% - 52px - var(--dock-h, 86px) - var(--strip-h, 52px)); }
    .stage .drawer:has(.dl-menu.open) .drawer-scroll { min-height: 0; }
  }

@@PANELS_CSS@@
</style>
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
'use strict';
const DATA = JSON.parse(document.getElementById('scene-data').textContent);
const canvas = document.getElementById('gl');
const gl = canvas.getContext('webgl2', { antialias: true, alpha: false, preserveDrawingBuffer: true });
if (!gl) {
  document.getElementById('stage').innerHTML = '<div style="padding:32px;text-align:center">WebGL 2 is not available.</div>';
  throw new Error('No WebGL 2');
}

// Decode compact Base64 typed arrays
function b64Bytes(s) {
  const bin = atob(s), u8 = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return u8.buffer;
}
function decF32(s) { return s ? new Float32Array(b64Bytes(s)) : new Float32Array(0); }
function decIdx(s, bytes) {
  const buf = b64Bytes(s);
  return bytes === 2 ? new Uint16Array(buf) : new Uint32Array(buf);
}

for (const p of DATA.parts) {
  p.v = decF32(p.vb);
  p.f = decIdx(p.fb, p.fi);
  p.e = decF32(p.eb);
}
for (const st of DATA.studies || []) {
  st.v = decF32(st.vb);
  st.d = decF32(st.db);
  st.f = decIdx(st.fb, st.fi);
  st.s = decF32(st.sb);
  st.e = decF32(st.eb);
}

document.getElementById('ver-pill').textContent = DATA.version || 'v1';
document.getElementById('doc-title').textContent = document.getElementById('doc-title').title = DATA.title;
const JAPANESE = document.documentElement.lang === 'ja';
const T = (ja, en) => JAPANESE ? ja : en;
// Short words that several places show or replace while the page runs.
const WORDS_JA = {
  Travel: '移動量', Angle: '角度', Speed: '速さ', Force: '力', Torque: 'トルク', Grab: 'つかむ力', Drive: '入力', Driven: '出力',
  Tilt: '傾き', Contact: '接触', Impact: '衝撃', Gravity: '重力', Auto: '自動', Stop: '停止', Flick: 'はじく', Drop: '落とす',
  Pause: '一時停止', Resume: '再開', Restart: '戻す',
};
const ui = word => T(WORDS_JA[word] || word, word);
const count = (n, one, ja) => T(`${n} ${ja}`, `${n} ${one}${n === 1 ? '' : 's'}`);
if (JAPANESE) {
  for (const [id, text] of [['ann-text', 'タップでピン、なぞって線を描く'], ['btn-ann-done', '完了'], ['np-cancel', 'やめる'], ['np-send', '保存'], ['np-keys', 'Enter で保存']]) document.getElementById(id).textContent = text;
  document.getElementById('np-input').placeholder = '例: ここの角を丸く';
  document.getElementById('np-input').setAttribute('aria-label', '修正メモ');
  document.getElementById('pin-clear').title = 'ピンを隠す（メモは残ります）';
  document.getElementById('pin-clear').setAttribute('aria-label', 'ピンを隠す');
}
if (!DATA.liveServer) {
  document.getElementById('np-send').textContent = T('メモをコピー', 'Copy note');
  document.getElementById('np-keys').textContent = T('Enter でコピー', 'Enter copies');
}

// Per visit and per project. Private windows and embedded pages may refuse the storage.
const STORE_SCOPE = DATA.projectId || DATA.title;
function recall(key, fallback) {
  try { return JSON.parse(sessionStorage.getItem(`${key}:${STORE_SCOPE}`)) ?? fallback; } catch { return fallback; }
}
function remember(key, value) {
  try { sessionStorage.setItem(`${key}:${STORE_SCOPE}`, JSON.stringify(value)); } catch { /* It is only lost after a reload. */ }
}

const ESC = { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' };
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ESC[c]);
const REDUCED = window.matchMedia('(prefers-reduced-motion: reduce)');

// Reference layers, shared by every tab --------------------------------------------------------
const LAYERS = [['pcb', 'PCB'], ['comp', 'Components'], ['port', 'Ports'], ['cut', 'Cutouts'], ['other', 'Other references']];
const layerOn = { pcb: true, comp: true, port: true, cut: false, other: true };
function layerOf(p) {
  if (p.process !== 'reference') return null;
  if (p.id === 'pcb') return 'pcb';
  for (const k of ['comp', 'port', 'cut']) if (p.id.startsWith(k + '_')) return k;
  return 'other';
}
for (const p of DATA.parts) {
  p.layer = layerOf(p);
  if (p.layer === 'cut') p.color = '#d97757';
}

// Vector / Quaternion / Matrix math ---------------------------------------------------------
const V3 = {
  add: (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]],
  sub: (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]],
  scale: (a, s) => [a[0]*s, a[1]*s, a[2]*s],
  dot: (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2],
  cross: (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]],
  len: a => Math.hypot(a[0], a[1], a[2]),
  norm: a => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0]/l, a[1]/l, a[2]/l]; },
};
const Q = {
  norm: q => { const l = Math.hypot(q[0],q[1],q[2],q[3]) || 1; return [q[0]/l,q[1]/l,q[2]/l,q[3]/l]; },
  mul: (a, b) => [
    a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
    a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0],
  ],
  conj: q => [q[0], -q[1], -q[2], -q[3]],
  rot(q, v) {
    const [w,x,y,z] = q;
    const tx=2*(y*v[2]-z*v[1]), ty=2*(z*v[0]-x*v[2]), tz=2*(x*v[1]-y*v[0]);
    return [v[0]+w*tx+(y*tz-z*ty), v[1]+w*ty+(z*tx-x*tz), v[2]+w*tz+(x*ty-y*tx)];
  },
  tiltDeg: q => Math.acos(Math.max(-1, Math.min(1, 1 - 2*(q[1]*q[1] + q[2]*q[2])))) * 180 / Math.PI,
};
const M4 = {
  ident: () => new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]),
  mul(a, b) {
    const o = new Float32Array(16);
    for (let c=0;c<4;c++) for (let r=0;r<4;r++)
      o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];
    return o;
  },
  persp(fov, aspect, near, far) {
    const f=1/Math.tan(fov/2), nf=1/(near-far);
    return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
  },
  lookAt(eye, tgt, up) {
    const z=V3.norm(V3.sub(eye,tgt)), x=V3.norm(V3.cross(up,z)), y=V3.cross(z,x);
    return new Float32Array([x[0],y[0],z[0],0, x[1],y[1],z[1],0, x[2],y[2],z[2],0, -V3.dot(x,eye),-V3.dot(y,eye),-V3.dot(z,eye),1]);
  },
  fromPose(pos, quat) {
    const [w,x,y,z] = quat;
    const x2=x+x,y2=y+y,z2=z+z, xx=x*x2,xy=x*y2,xz=x*z2, yy=y*y2,yz=y*z2,zz=z*z2, wx=w*x2,wy=w*y2,wz=w*z2;
    return new Float32Array([1-(yy+zz),xy+wz,xz-wy,0, xy-wz,1-(xx+zz),yz+wx,0, xz+wy,yz-wx,1-(xx+yy),0, pos[0],pos[1],pos[2],1]);
  },
  fromRowMajor(rows) {
    // Convert 4x4 row-major matrix (report.json placement) to column-major Float32Array
    const o = new Float32Array(16);
    for (let r=0;r<4;r++) for (let c=0;c<4;c++) o[c*4+r] = rows[r][c];
    return o;
  },
  rotAxis(axis, deg) {
    const a=V3.norm(axis), rad=deg*Math.PI/180, s=Math.sin(rad/2), c=Math.cos(rad/2);
    return M4.fromPose([0,0,0], [c, a[0]*s, a[1]*s, a[2]*s]);
  },
  translate: (x, y, z) => new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, x,y,z,1]),
};
function hexRgb(hex) {
  const c=(hex||'#247572').replace('#','');
  return [parseInt(c.slice(0,2),16)/255, parseInt(c.slice(2,4),16)/255, parseInt(c.slice(4,6),16)/255];
}
function jetColor(t) {
  t = Math.max(0, Math.min(1, t));
  const s = [[0,[0.18,0.34,0.78]],[0.25,[0.08,0.68,0.82]],[0.5,[0.2,0.78,0.42]],[0.75,[0.94,0.74,0.1]],[1,[0.93,0.28,0.25]]];
  for (let i=1;i<s.length;i++) if (t<=s[i][0]) {
    const u=(t-s[i-1][0])/(s[i][0]-s[i-1][0]), a=s[i-1][1], b=s[i][1];
    return [a[0]+(b[0]-a[0])*u, a[1]+(b[1]-a[1])*u, a[2]+(b[2]-a[2])*u];
  }
  return s[4][1];
}
const JET_CSS = `linear-gradient(90deg, ${[0, 0.25, 0.5, 0.75, 1].map(t => `rgb(${jetColor(t).map(c => Math.round(c * 255))})`).join(', ')})`;

// Motion kinematics -------------------------------------------------------------------------
function motionTransform(m, t) {
  if (!m || (!m.degrees && !m.frames && !(m.slide && m.slide.some(x => x !== 0)))) return M4.ident();
  let deg = 0, shift = [0, 0, 0];
  if (m.frames && m.frames.length >= 2) {
    const f = m.frames; let i = 1;
    while (i < f.length - 1 && f[i][0] < t) i++;
    const u = Math.max(0, Math.min(1, (t - f[i-1][0]) / Math.max(1e-6, f[i][0] - f[i-1][0])));
    const mix = k => f[i-1][k] + (f[i][k] - f[i-1][k]) * u;
    deg = mix(1); shift = [mix(2), mix(3), mix(4)];
  } else {
    deg = (m.degrees || 0) * t;
    shift = (m.slide || [0,0,0]).map(x => x * t);
  }
  const pv = m.pivot || [0,0,0], ax = m.axis || [0,0,1];
  return M4.mul(
    M4.translate(shift[0]+pv[0], shift[1]+pv[1], shift[2]+pv[2]),
    M4.mul(M4.rotAxis(ax, deg), M4.translate(-pv[0], -pv[1], -pv[2]))
  );
}
function matPt(m, p) {
  return [m[0]*p[0]+m[4]*p[1]+m[8]*p[2]+m[12], m[1]*p[0]+m[5]*p[1]+m[9]*p[2]+m[13], m[2]*p[0]+m[6]*p[1]+m[10]*p[2]+m[14]];
}
function invRigidPt(mat, p) {
  const dx=p[0]-mat[12], dy=p[1]-mat[13], dz=p[2]-mat[14];
  return [mat[0]*dx+mat[1]*dy+mat[2]*dz, mat[4]*dx+mat[5]*dy+mat[6]*dz, mat[8]*dx+mat[9]*dy+mat[10]*dz];
}
function invRigidDir(mat, d) {
  return [mat[0]*d[0]+mat[1]*d[1]+mat[2]*d[2], mat[4]*d[0]+mat[5]*d[1]+mat[6]*d[2], mat[8]*d[0]+mat[9]*d[1]+mat[10]*d[2]];
}

// WebGL 2 Matte Industrial Shader + Wood Tabletop / PEI Bed Shader --------------------------
const VS = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNor;
layout(location=2) in vec3 aCol;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vNor; out vec3 vCol; out vec3 vWorld;
void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorld = wp.xyz;
  gl_Position = uMVP * vec4(aPos, 1.0);
  vNor = normalize(mat3(uModel) * aNor);
  vCol = aCol;
}`;
const FS = `#version 300 es
precision highp float;
in vec3 vNor; in vec3 vCol; in vec3 vWorld;
uniform float uAlpha;
uniform int uMode; // 0=matte CAD, 1=unlit line, 2=sunlit wood desk, 3=PEI print bed
uniform float uBoost;
uniform vec4 uTint; // xyz=override RGB, w=blend factor (for live 3D emissive RGB LEDs)
uniform vec3 uEye;
uniform vec3 uObjCenter;
uniform float uObjRad;
uniform float uClipZ; // world height in mm above which nothing is drawn; 1e9 = off
uniform float uHand;   // how much of the hand of Try it is there; 0 = no shadow
uniform vec4 uStickA[13], uStickB[13]; // that hand as rounded sticks: place and radius of both ends
out vec4 frag;

float hash(vec2 p){ return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p){
  vec2 i=floor(p), f=fract(p); f=f*f*(3.0-2.0*f);
  return mix(mix(hash(i), hash(i+vec2(1,0)), f.x), mix(hash(i+vec2(0,1)), hash(i+vec2(1,1)), f.x), f.y);
}

const vec3 SUN = normalize(vec3(0.48, -0.58, 0.88));
// Share of the sunlight that gets past the hand. The edge of the shadow gets softer with the distance.
float pastHand(vec3 p) {
  float light = 1.0;
  if (uHand > 0.01) for (int i = 0; i < 13; i++) {
    vec3 a = uStickA[i].xyz - p, ab = uStickB[i].xyz - uStickA[i].xyz;
    float along = dot(ab, SUN), t = clamp((along * dot(a, SUN) - dot(ab, a)) / max(dot(ab, ab) - along * along, 1e-3), 0.0, 1.0);
    vec3 q = a + ab * t;
    float away = max(dot(q, SUN), 0.0), r = mix(uStickA[i].w, uStickB[i].w, t), soft = 2.5 + 0.17 * away;
    light *= 1.0 - (1.0 - smoothstep(-soft, soft, length(q - SUN * away) - r)) * min(1.0, 1.5 * r / soft);
  }
  return mix(1.0, light, uHand);
}

void main() {
  if (vWorld.z > uClipZ) discard;
  if (uMode == 1) { frag = vec4(vCol, uAlpha); return; }
  if (uMode == 4) {
    // Architectural grid with smooth radial depth fade (keeps major axes legible without clutter)
    float r = length(vWorld.xy - uObjCenter.xy) / max(uObjRad * 3.0, 40.0);
    float fade = smoothstep(1.05, 0.25, r);
    frag = vec4(vCol, uAlpha * fade);
    return;
  }
  if (uMode == 5) {
    // Workbench dark charcoal-teal cutting mat with subtle 10mm grid & dot markers
    vec2 p = vWorld.xy;
    vec3 mat = vec3(0.11, 0.14, 0.15);
    vec2 g = abs(fract(p / 10.0 - 0.5) - 0.5) / 0.045;
    float line = 1.0 - min(min(g.x, g.y), 1.0);
    vec2 dg = abs(fract(p / 50.0 - 0.5) - 0.5) / 0.06;
    float major = 1.0 - min(min(dg.x, dg.y), 1.0);
    mat = mix(mat, vec3(0.20, 0.27, 0.28), line * 0.35 + major * 0.35);
    float d = length(vWorld.xy - uObjCenter.xy) / max(uObjRad * 1.15, 10.0);
    mat *= mix(0.76, 1.0, smoothstep(0.35, 1.15, d));
    frag = vec4(mat, 1.0);
    return;
  }
  // Behind a cut only back faces are visible. One flat color makes them read as a solid section.
  if (uMode == 0 && uClipZ < 1e8 && !gl_FrontFacing) { frag = vec4(vCol * 0.72 + 0.12, uAlpha); return; }
  if (uMode == 2) {
    // Procedural sunlit warm oak desk + softer window-blind light + soft object AO shadow
    vec2 p = vWorld.xy * 0.013;
    float grain = noise(vec2(p.x * 1.3, p.y * 12.0 + noise(p * 2.5) * 1.8));
    float plank = smoothstep(0.0, 0.018, abs(fract(p.y * 1.6) - 0.5));
    vec3 wood = mix(vec3(0.60, 0.49, 0.38), vec3(0.72, 0.61, 0.48), grain) * (0.96 + 0.04 * plank);
    // Gentle sunlit streaks (quieter contrast so dark gears & fins stand out sharply)
    float blind = smoothstep(-0.30, 0.60, sin((vWorld.x * 0.024 + vWorld.y * 0.038) * 1.5));
    wood *= mix(0.84, 1.05, blind);
    // Soft contact shadow under the CAD assembly
    float d = length(vWorld.xy - uObjCenter.xy) / max(uObjRad * 1.12, 10.0);
    float shadow = smoothstep(0.42, 1.25, d);
    wood *= mix(0.72, 1.0, shadow) * mix(vec3(0.62, 0.55, 0.51), vec3(1.0), pastHand(vWorld));
    float edgeFade = smoothstep(uObjRad * 6.8, uObjRad * 2.0, length(vWorld.xy - uObjCenter.xy));
    frag = vec4(mix(vec3(0.22, 0.18, 0.15), wood, edgeFade), 1.0);
    return;
  }
  if (uMode == 3) {
    // Textured golden-tan PEI 3D printer build plate
    vec2 p = vWorld.xy;
    float speck = hash(floor(p * 2.5)) * 0.04;
    vec3 pei = vec3(0.74, 0.66, 0.50) + speck;
    vec2 g = abs(fract(p / 20.0 - 0.5) - 0.5) / 0.045;
    float gridLine = 1.0 - min(min(g.x, g.y), 1.0);
    pei = mix(pei, vec3(0.48, 0.43, 0.34), gridLine * 0.22);
    frag = vec4(pei, 1.0);
    return;
  }
  // Matte industrial CAD shading (soft key + cool fill + rim + warm bounce; dark parts stay legible)
  vec3 n = normalize(vNor);
  vec3 view = normalize(uEye - vWorld);
  vec3 l2 = normalize(vec3(-0.72, 0.45, 0.42));
  float sun = mix(0.35, 1.0, pastHand(vWorld));
  float diff1 = (max(dot(n, SUN), 0.0) * 0.54 + max(dot(-n, SUN), 0.0) * 0.14) * sun;
  float diff2 = max(dot(n, l2), 0.0) * 0.26;
  float hemi = 0.37 + 0.15 * n.z;
  vec3 h = normalize(SUN + view);
  float spec = pow(max(dot(n, h), 0.0), 28.0) * 0.09 * sun;
  vec3 baseCol = mix(vCol, uTint.rgb, uTint.a);
  vec3 col = baseCol * (hemi + diff1 + diff2) + vec3(spec + uBoost) + uTint.rgb * (uTint.a * 0.42);
  if (uClipZ < 1e8) {
    float layerBand = 0.96 + 0.04 * sin(vWorld.z * 9.0);
    col = col * layerBand;
    col = mix(col, vec3(1.0, 0.62, 0.42), 0.78 * step(uClipZ - vWorld.z, 0.55));
  }
  frag = vec4(pow(clamp(col, 0.0, 1.0), vec3(0.96)), uAlpha);
}`;

function compile(type, src) {
  const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(s));
  return s;
}
const prog = gl.createProgram();
gl.attachShader(prog, compile(gl.VERTEX_SHADER, VS));
gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, FS));
gl.linkProgram(prog);
const U = {
  mvp: gl.getUniformLocation(prog, 'uMVP'),
  model: gl.getUniformLocation(prog, 'uModel'),
  alpha: gl.getUniformLocation(prog, 'uAlpha'),
  mode: gl.getUniformLocation(prog, 'uMode'),
  boost: gl.getUniformLocation(prog, 'uBoost'),
  tint: gl.getUniformLocation(prog, 'uTint'),
  eye: gl.getUniformLocation(prog, 'uEye'),
  oc: gl.getUniformLocation(prog, 'uObjCenter'),
  orad: gl.getUniformLocation(prog, 'uObjRad'),
  clip: gl.getUniformLocation(prog, 'uClipZ'),
  hand: gl.getUniformLocation(prog, 'uHand'),
  stickA: gl.getUniformLocation(prog, 'uStickA'),
  stickB: gl.getUniformLocation(prog, 'uStickB'),
};

// Dedicated WebGL 2 Textured Quad Shader for Live 3D Gadget Touchscreen / OLED Display
const SCREEN_VS = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec2 aUv;
uniform mat4 uMVP;
out vec2 vUv;
void main(){ vUv = aUv; gl_Position = uMVP * vec4(aPos, 1.0); }`;
const SCREEN_FS = `#version 300 es
precision highp float;
in vec2 vUv;
uniform sampler2D uTex;
uniform float uBright;
out vec4 frag;
void main(){
  vec3 c = texture(uTex, vUv).rgb * uBright;
  // Subtle anti-glare glass specular diagonal sweep
  float sheen = smoothstep(0.62, 0.96, vUv.x * 0.55 + (1.0 - vUv.y) * 0.45) * 0.045;
  frag = vec4(clamp(c + vec3(sheen), 0.0, 1.0), 1.0);
}`;
const screenProg = gl.createProgram();
gl.attachShader(screenProg, compile(gl.VERTEX_SHADER, SCREEN_VS));
gl.attachShader(screenProg, compile(gl.FRAGMENT_SHADER, SCREEN_FS));
gl.linkProgram(screenProg);
const SU = {
  mvp: gl.getUniformLocation(screenProg, 'uMVP'),
  tex: gl.getUniformLocation(screenProg, 'uTex'),
  bright: gl.getUniformLocation(screenProg, 'uBright'),
};
const screenTex = gl.createTexture();
let screenTexReady = false;
function upload3dScreenPng(dataUrl) {
  if (!dataUrl) return;
  const img = new Image();
  img.onload = () => {
    gl.bindTexture(gl.TEXTURE_2D, screenTex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, img);
    screenTexReady = true;
  };
  img.src = dataUrl;
}

function makeVao(pos, nor, col) {
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  const mk = (loc, arr) => {
    const b = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, b);
    gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
    return b;
  };
  mk(0, pos); mk(1, nor); mk(2, col);
  gl.bindVertexArray(null);
  return { vao, count: pos.length / 3 };
}

function buildTriMesh(verts, faces, faceColsOrRgb) {
  const nTri = faces.length / 3;
  const pos = new Float32Array(nTri * 9), nor = new Float32Array(nTri * 9), col = new Float32Array(nTri * 9);
  const perFace = Array.isArray(faceColsOrRgb[0]);
  for (let i = 0; i < nTri; i++) {
    const i0 = faces[i*3]*3, i1 = faces[i*3+1]*3, i2 = faces[i*3+2]*3;
    const ax=verts[i0],ay=verts[i0+1],az=verts[i0+2], bx=verts[i1],by=verts[i1+1],bz=verts[i1+2], cx=verts[i2],cy=verts[i2+1],cz=verts[i2+2];
    let nx=(by-ay)*(cz-az)-(bz-az)*(cy-ay), ny=(bz-az)*(cx-ax)-(bx-ax)*(cz-az), nz=(bx-ax)*(cy-ay)-(by-ay)*(cx-ax);
    const l = Math.hypot(nx, ny, nz) || 1; nx/=l; ny/=l; nz/=l;
    const rgb = perFace ? faceColsOrRgb[i] : faceColsOrRgb;
    const o = i * 9;
    pos[o]=ax;pos[o+1]=ay;pos[o+2]=az; pos[o+3]=bx;pos[o+4]=by;pos[o+5]=bz; pos[o+6]=cx;pos[o+7]=cy;pos[o+8]=cz;
    for (let k=0;k<3;k++) {
      nor[o+k*3]=nx;nor[o+k*3+1]=ny;nor[o+k*3+2]=nz;
      col[o+k*3]=rgb[0];col[o+k*3+1]=rgb[1];col[o+k*3+2]=rgb[2];
    }
  }
  return makeVao(pos, nor, col);
}

function buildEdgeVao(edgeFloats, rgb) {
  const n = edgeFloats.length / 3;
  const nor = new Float32Array(n * 3).fill(1);
  const col = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) { col[i*3]=rgb[0]; col[i*3+1]=rgb[1]; col[i*3+2]=rgb[2]; }
  return makeVao(edgeFloats, nor, col);
}

// Scene bounds & meshes ---------------------------------------------------------------------
let minB = [Infinity, Infinity, Infinity], maxB = [-Infinity, -Infinity, -Infinity];
const partMeshes = DATA.parts.map(p => {
  // Cutouts are hidden at first and must not move the camera.
  if (p.layer !== 'cut') for (let i = 0; i < p.v.length; i += 3)
    for (let k = 0; k < 3; k++) { minB[k] = Math.min(minB[k], p.v[i+k]); maxB[k] = Math.max(maxB[k], p.v[i+k]); }
  return {
    part: p,
    gpu: buildTriMesh(p.v, p.f, hexRgb(p.color)),
    edgesDark: p.ec ? buildEdgeVao(p.e, [0.10, 0.10, 0.09]) : null,
    edgesTerra: p.ec ? buildEdgeVao(p.e, [0.85, 0.47, 0.34]) : null,
  };
});
if (!Number.isFinite(minB[0])) { minB = [-30,-30,0]; maxB = [30,30,25]; }
const center = [0,1,2].map(k => (minB[k] + maxB[k]) / 2);
// Height of the desk in CAD coordinates: the lowest real part, as in the physics engine.
const solidParts = DATA.parts.filter(p => p.process !== 'reference');
const floorZ = Math.min(...(solidParts.length ? solidParts : DATA.parts).map(p => p.bounds[0][2]), Infinity);
const deskShift = Number.isFinite(floorZ) ? -floorZ : 0;
const radius = Math.max(20, Math.hypot(maxB[0]-minB[0], maxB[1]-minB[1], maxB[2]-minB[2]) * 0.62);

// Claude-style dark architectural grid + warm terracotta X/Y axes with tick marks
function buildClaudeGrid(halfSize, step) {
  const pts = [], cols = [];
  const n = Math.ceil(halfSize / step), lim = n * step;
  for (let i = -n; i <= n; i++) {
    const p = i * step;
    const isAxis = i === 0;
    const c = isAxis ? [0.78, 0.42, 0.30] : [0.22, 0.22, 0.21];
    pts.push(-lim, p, 0, lim, p, 0, p, -lim, 0, p, lim, 0);
    for (let k=0;k<4;k++) cols.push(...c);
    if (!isAxis) {
      // Subtle axis tick marks
      const tk = step * 0.14;
      pts.push(p, -tk, 0, p, tk, 0, -tk, p, 0, tk, p, 0);
      for (let k=0;k<4;k++) cols.push(0.78, 0.42, 0.30);
    }
  }
  return makeVao(new Float32Array(pts), new Float32Array(pts.length).fill(1), new Float32Array(cols));
}
const gridStep = Math.max(10, Math.pow(10, Math.floor(Math.log10(radius / 2.2))));
const claudeGrid = buildClaudeGrid(radius * 3.2, gridStep);

// Sunlit wood desk plane & Ø22.6mm scale reference coin (Try it tab)
function buildQuad(x0, y0, x1, y1, z, rgb) {
  const pos = new Float32Array([x0,y0,z, x1,y0,z, x1,y1,z, x0,y0,z, x1,y1,z, x0,y1,z]);
  const nor = new Float32Array([0,0,1, 0,0,1, 0,0,1, 0,0,1, 0,0,1, 0,0,1]);
  const col = new Float32Array(18);
  for (let i=0;i<6;i++){ col[i*3]=rgb[0]; col[i*3+1]=rgb[1]; col[i*3+2]=rgb[2]; }
  return makeVao(pos, nor, col);
}
const deskPlane = buildQuad(center[0]-radius*9, center[1]-radius*9, center[0]+radius*9, center[1]+radius*9, 0, [0.7,0.58,0.44]);

// Ø22.6mm metallic reference coin placed next to the object
function buildCoin(cx, cy, r = 11.3, h = 1.75) {
  const segs = 36, verts = [], faces = [];
  verts.push(cx, cy, 0, cx, cy, h);
  for (let i=0;i<segs;i++) {
    const a = i * Math.PI * 2 / segs;
    verts.push(cx + r*Math.cos(a), cy + r*Math.sin(a), 0, cx + r*Math.cos(a), cy + r*Math.sin(a), h);
  }
  for (let i=0;i<segs;i++) {
    const b0 = 2 + i*2, t0 = b0+1, b1 = 2 + ((i+1)%segs)*2, t1 = b1+1;
    faces.push(1, t0, t1, 0, b1, b0, b0, b1, t1, b0, t1, t0);
  }
  return buildTriMesh(new Float32Array(verts), new Uint16Array(faces), [0.68, 0.70, 0.72]);
}
const refCoinPos = [minB[0] - 20, minB[1] + 14, 3.0];
const refCoin = buildCoin(refCoinPos[0], refCoinPos[1]);

// Detect 3D gadget touchscreen part (e.g., `tft_screen`) and build live textured display quad
// The plug that a display is wired to carries its name too (comp_J_TFT), and so does what holds the display.
const NO_DISPLAY = /(^|_)J[_0-9]|^(port|cut)_|header|hdr|conn|socket|jst|fpc|bezel|frame|holder|bracket|mount|stand|case|cover|screw/i;
const DISPLAY_MIN_MM = [10, 5]; // long and short side. The smallest common OLED module (0.49") has 14 × 8
const isDisplay = p => {
  if (!/tft|screen|oled|lcd|display/i.test(p.id) || NO_DISPLAY.test(p.id) || /header|connector|socket|pin.?hdr/i.test(p.label || '') || !p.bounds) return false;
  const [long, short] = [0, 1].map(k => p.bounds[1][k] - p.bounds[0][k]).sort((a, b) => b - a);
  return long >= DISPLAY_MIN_MM[0] && short >= DISPLAY_MIN_MM[1];
};
const screenPart = DATA.parts.find(isDisplay) || null;
const screenQuad = (() => {
  if (!screenPart?.bounds) return null;
  const [[x0, y0, _z0], [x1, y1, z1]] = screenPart.bounds;
  const inset = Math.min(0.7, (x1 - x0) * 0.03, (y1 - y0) * 0.03);
  const ax = x0 + inset, bx = x1 - inset, ay = y0 + inset, by = y1 - inset, z = z1 + 0.14;
  const pos = new Float32Array([ax,ay,z, bx,ay,z, bx,by,z, ax,ay,z, bx,by,z, ax,by,z]);
  const uv = new Float32Array([0,1, 1,1, 1,0, 0,1, 1,0, 0,0]);
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  const pb = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, pb); gl.bufferData(gl.ARRAY_BUFFER, pos, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
  const ub = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, ub); gl.bufferData(gl.ARRAY_BUFFER, uv, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 2, gl.FLOAT, false, 0, 0);
  gl.bindVertexArray(null);
  return { vao, count: 6, ax, bx, ay, by, z };
})();

// PEI 3D Print Bed (Build it tab)
const bedW = DATA.machine?.bed?.[0] || 256, bedD = DATA.machine?.bed?.[1] || 256;
const peiBed = buildQuad(0, 0, bedW, bedD, -0.2, [0.74, 0.66, 0.50]);
const peiFrame = buildQuad(-8, -8, bedW + 8, bedD + 8, -1.6, [0.18, 0.19, 0.21]);

// Dynamic line buffer (Measure / Tether / Multi-plate filament paths)
let dynLineCap = 48 * 3;
const dynLineVao = gl.createVertexArray();
gl.bindVertexArray(dynLineVao);
const dynPosBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, dynPosBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap), gl.DYNAMIC_DRAW);
gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
const dynNorBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, dynNorBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap).fill(1), gl.STATIC_DRAW);
gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 0, 0);
const dynColBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, dynColBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap), gl.DYNAMIC_DRAW);
gl.enableVertexAttribArray(2); gl.vertexAttribPointer(2, 3, gl.FLOAT, false, 0, 0);
gl.bindVertexArray(null);

// Stress GPU cache --------------------------------------------------------------------------
const stressCache = new Map();
let exaggerateBending = true;
// Cap exaggerated deflection to ~15% of part diagonal so large deflections stay legible instead of looking snapped.
const bendFactor = (st) => {
  if (!st || !st.v || !st.d || !st.v.length) return 6.0;
  if (st._maxBendScale == null) {
    let mnX = 1e9, mnY = 1e9, mnZ = 1e9, mxX = -1e9, mxY = -1e9, mxZ = -1e9, maxD = 0;
    for (let i = 0; i < st.v.length; i += 3) {
      const x = st.v[i], y = st.v[i + 1], z = st.v[i + 2];
      if (x < mnX) mnX = x; if (x > mxX) mxX = x;
      if (y < mnY) mnY = y; if (y > mxY) mxY = y;
      if (z < mnZ) mnZ = z; if (z > mxZ) mxZ = z;
      const dm = Math.hypot(st.d[i], st.d[i + 1], st.d[i + 2]);
      if (dm > maxD) maxD = dm;
    }
    const span = Math.hypot(mxX - mnX, mxY - mnY, mxZ - mnZ) || 1;
    st._maxBendScale = maxD > 1e-6 ? Math.min(6.0, (span * 0.15) / maxD) : 6.0;
  }
  return st._maxBendScale;
};
const bendScale = (st) => exaggerateBending ? bendFactor(st) : 0.0;
// Stress of the reddest color. It is below the peak, so that a single hot corner does not leave everything else blue.
const colorTop = st => Math.max(st.p95 * 1.35, st.peak * 0.55, 0.01);
function getStressGpu(st) {
  const key = st.id + ':' + (exaggerateBending ? '6' : '0');
  if (stressCache.has(key)) return stressCache.get(key);
  const scale = bendScale(st);
  const vmax = colorTop(st);
  const def = new Float32Array(st.v.length);
  for (let i=0;i<st.v.length;i++) def[i] = st.v[i] + st.d[i] * scale;
  const fCols = Array.from(st.s, val => jetColor(val / vmax));
  const gpu = buildTriMesh(def, st.f, fCols);
  const edges = st.ec ? buildEdgeVao(st.e, [0.12, 0.14, 0.18]) : null;
  const entry = { gpu, edges };
  stressCache.set(key, entry);
  return entry;
}

// Web Audio mechanical gear tick (Try it) ---------------------------------------------------
let audioCtx = null, soundOn = true, lastTickIdx = 0;
function playClick() {
  if (!soundOn) return;
  try {
    if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
    if (audioCtx.state === 'suspended') audioCtx.resume();
    const osc = audioCtx.createOscillator(), g = audioCtx.createGain();
    osc.type = 'triangle';
    osc.frequency.setValueAtTime(520 + Math.random() * 90, audioCtx.currentTime);
    osc.frequency.exponentialRampToValueAtTime(160, audioCtx.currentTime + 0.018);
    g.gain.setValueAtTime(0.035, audioCtx.currentTime);
    g.gain.exponentialRampToValueAtTime(0.0001, audioCtx.currentTime + 0.02);
    osc.connect(g); g.connect(audioCtx.destination);
    osc.start(); osc.stop(audioCtx.currentTime + 0.022);
  } catch {}
}

// State -------------------------------------------------------------------------------------
const hasMech = Boolean(DATA.driver && DATA.parts.some(p => p.motion && (p.motion.degrees || p.motion.frames || (p.motion.slide && p.motion.slide.some(x => x !== 0)))));
const hasStudies = (DATA.studies || []).length > 0;

// What the drive does, and how far it goes: 'slide' in mm, 'tilt' (less than one turn) in degrees, 'spin' in turns.
const slideLen = m => m?.slide ? V3.len(m.slide) : 0;
const driveKind = (() => {
  if (!hasMech) return null;
  const moving = DATA.parts.map(p => p.motion || {});
  if (DATA.driver.unit === 'mm' || (!moving.some(m => m.degrees || m.frames) && moving.some(slideLen))) return 'slide';
  const turn = DATA.driver.unit === '°' ? DATA.driver.span : Math.max(...moving.map(m => Math.abs(m.degrees || 0)));
  return !DATA.driver.loop && turn > 0 && turn < 360 ? 'tilt' : 'spin';
})();
const driveSpan = !hasMech ? 360
  : driveKind === 'slide' ? (DATA.driver.unit === 'mm' && DATA.driver.span) || Math.max(...DATA.parts.map(p => slideLen(p.motion)))
  : (DATA.driver.unit === '°' && DATA.driver.span) || Math.max(...DATA.parts.map(p => Math.abs(p.motion?.degrees || 0))) || 360;

let activeTab = 'editor'; // 'editor' | 'try' | 'build' | 'study-1' ...
let shadeMode = 'matte';  // 'matte' | 'xray' | 'wire'
let drawerOpen = window.innerWidth >= 820;
let editorTool = 'select'; // 'select' | 'measure' | 'change'
let explodeAmt = 0;
let explodeOpen = false;
let explodeGoal = null; // where the Explode slider is moving to by itself
const EXPLODE_START = 0.6;
let selectedPartId = DATA.parts[0]?.id || null;
let openParts = new Set([DATA.parts[0]?.id]);
let measurePts = [];
let activeBuildStep = 0;
const printParts = DATA.parts.filter(p => p.process === 'print');
const cutParts = DATA.parts.filter(p => p.process === 'cut');
const hasBed = printParts.length > 0;
let buildMode = hasBed ? 'bed' : 'assembly'; // 'bed' | 'assembly'
const PRINT_SECONDS = 4, MOVE_IN_MS = 900;
const bedRun = { t: 1, play: false };
let moveInStart = 0;
let tryRotateMode = false;

const mech = { t: 0, vel: 0, auto: false, dir: 1, grab: null, hoverId: null, hover: null, flickAt: -Infinity };

// 6-DOF Live Grab Physics (for non-mechanism assemblies in Try it)
const G_MM = 9810.0;
const sim = { tiltDeg: 0, friction: 0.65, restitution: 0.22, bonded: true, bodies: [], grab: null, hoverBody: null, peakImpactN: 0, maxTiltDeg: 0 };
function initLiveBodies(dropH = 22) {
  const dyn = DATA.parts.filter(p => p.process !== 'reference');
  const active = dyn.length ? dyn : DATA.parts;
  const shift = deskShift + dropH;
  sim.bodies = []; sim.grab = null; sim.peakImpactN = 0; sim.maxTiltDeg = 0;
  let totalM = 0, com = [0,0,0];
  for (const p of active) { const m = Math.max(p.mass_g||1, 0.1); totalM += m; com[0]+=p.com[0]*m; com[1]+=p.com[1]*m; com[2]+=p.com[2]*m; }
  com = V3.scale(com, 1/totalM);
  let I = [0,0,0]; const hull = [];
  for (const p of active) {
    const m = Math.max(p.mass_g||1, 0.1), d = V3.sub(p.com, com);
    I[0]+=(p.inertia[0]||100)+m*(d[1]*d[1]+d[2]*d[2]); I[1]+=(p.inertia[1]||100)+m*(d[0]*d[0]+d[2]*d[2]); I[2]+=(p.inertia[2]||100)+m*(d[0]*d[0]+d[1]*d[1]);
    for (let i=0;i<p.hull.length;i+=3) hull.push([p.hull[i]+d[0], p.hull[i+1]+d[1], p.hull[i+2]+d[2]]);
  }
  sim.bodies.push({
    id: '__asm__', parts: active, mass: totalM, invMass: 1/totalM,
    invI: [1/Math.max(I[0],10), 1/Math.max(I[1],10), 1/Math.max(I[2],10)],
    comOrig: com, pos: [com[0], com[1], com[2]+shift], quat: [1,0,0,0], vel: [0,0,0], ang: [0,0,0], hull, radius
  });
}
function bodyCadOrigin(b) { return V3.sub(b.pos, Q.rot(b.quat, b.comOrig)); }
function applyImpulse(b, imp, rW) {
  b.vel = V3.add(b.vel, V3.scale(imp, b.invMass));
  const tL = Q.rot(Q.conj(b.quat), V3.cross(rW, imp));
  b.ang = V3.add(b.ang, Q.rot(b.quat, [tL[0]*b.invI[0], tL[1]*b.invI[1], tL[2]*b.invI[2]]));
}
function stepLivePhysics(dtF) {
  const subs = 8, dt = Math.min(dtF, 0.033) / subs;
  const rad = sim.tiltDeg * Math.PI / 180, gx = G_MM*Math.sin(rad), gz = -G_MM*Math.cos(rad);
  for (let s=0;s<subs;s++) {
    for (const b of sim.bodies) {
      b.vel[0]+=gx*dt; b.vel[2]+=gz*dt;
      if (sim.grab && sim.grab.body === b) {
        const rW = Q.rot(b.quat, sim.grab.localPt), anchor = V3.add(b.pos, rW);
        const ptV = V3.add(b.vel, V3.cross(b.ang, rW));
        let f = V3.sub(V3.scale(V3.sub(sim.grab.target, anchor), b.mass*220), V3.scale(ptV, b.mass*24));
        const fm = V3.len(f), cap = b.mass*G_MM*14; if (fm > cap) f = V3.scale(f, cap/fm);
        sim.grab.forceN = V3.len(f)/1e6;
        applyImpulse(b, V3.scale(f, dt), rW);
      }
      b.vel = V3.scale(b.vel, Math.exp(-0.35*dt)); b.ang = V3.scale(b.ang, Math.exp(-0.9*dt));
      b.pos = V3.add(b.pos, V3.scale(b.vel, dt));
      const dq = Q.mul([0,b.ang[0],b.ang[1],b.ang[2]], b.quat);
      b.quat = Q.norm([b.quat[0]+0.5*dq[0]*dt, b.quat[1]+0.5*dq[1]*dt, b.quat[2]+0.5*dq[2]*dt, b.quat[3]+0.5*dq[3]*dt]);
      let deepest = 0; const cts = [];
      for (const lv of b.hull) { const rW=Q.rot(b.quat,lv), wz=b.pos[2]+rW[2]; if (wz<0){ cts.push({rW,pen:-wz}); if(-wz>deepest)deepest=-wz; } }
      if (cts.length) {
        b.pos[2] += deepest * 0.78;
        const sh = 1/Math.sqrt(cts.length); let impSum = 0;
        for (const ct of cts) {
          const rW=ct.rW, vP=V3.add(b.vel,V3.cross(b.ang,rW));
          if (vP[2] < 0) {
            const rnL=Q.rot(Q.conj(b.quat),[rW[1],-rW[0],0]);
            const angT=rnL[0]*rnL[0]*b.invI[0]+rnL[1]*rnL[1]*b.invI[1]+rnL[2]*rnL[2]*b.invI[2];
            const jn = -(1+(Math.abs(vP[2])>120?sim.restitution:0))*vP[2]/(b.invMass+angT)*sh;
            impSum += jn; applyImpulse(b, [0,0,jn], rW);
            const vP2=V3.add(b.vel,V3.cross(b.ang,rW)), vtL=Math.hypot(vP2[0],vP2[1]);
            if (vtL > 1e-3) {
              const td=[vP2[0]/vtL,vP2[1]/vtL,0], rtL=Q.rot(Q.conj(b.quat),V3.cross(rW,td));
              const at=rtL[0]*rtL[0]*b.invI[0]+rtL[1]*rtL[1]*b.invI[1]+rtL[2]*rtL[2]*b.invI[2];
              const jt=Math.max(-sim.friction*jn, Math.min(sim.friction*jn, -vtL/(b.invMass+at)*sh));
              applyImpulse(b, V3.scale(td, jt), rW);
            }
          }
        }
        sim.peakImpactN = Math.max(sim.peakImpactN, (impSum/dt)/1e6);
        if (!sim.grab && V3.len(b.vel)<12 && V3.len(b.ang)<0.25) { b.vel=V3.scale(b.vel,0.85); b.ang=V3.scale(b.ang,0.82); }
      }
      sim.maxTiltDeg = Math.max(sim.maxTiltDeg, Q.tiltDeg(b.quat));
    }
  }
}
initLiveBodies(20);

// MuJoCo engine of the Studio server ---------------------------------------------------------
const SILENCE_MS = 3000;     // without a state message for this long the page goes offline
const GRAB_REPEAT_MS = 250;  // the engine lets go after 2 s without grab_move; at most 500
const mj = {
  on: false, connecting: false, want: true, gen: 0, info: null, es: null, state: null, lastMsg: 0,
  queue: [], sending: false, grab: null, grabTimer: 0,
};
function sendCmd(payload) {
  if (!mj.on) return;
  const last = mj.queue[mj.queue.length - 1];
  if (last && last.cmd === payload.cmd && (payload.cmd === 'grab_move' || payload.cmd === 'tilt')) mj.queue[mj.queue.length - 1] = payload;
  else mj.queue.push(payload);
  if (!mj.sending) pumpCommands(mj.gen);
}
// One request at a time: a grab_end that overtakes its grab_start would leave the part hanging.
async function pumpCommands(gen) {
  mj.sending = true;
  while (gen === mj.gen && mj.queue.length) {
    const payload = mj.queue.shift();
    try {
      const res = await postCmd(payload);
      if (gen !== mj.gen) return;
      if (!res.ok) commandRefused(payload, res.status, await res.json().catch(() => ({})));
    } catch { /* The watchdog notices an engine that is gone. */ }
  }
  if (gen === mj.gen) mj.sending = false;
}
function postCmd(payload) {
  return fetch('/physics/cmd', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(payload), keepalive: true });
}
function commandRefused(payload, status, reply) {
  if (payload.cmd === 'grab_start') dropGrab();
  if (payload.cmd === 'grab_move' || payload.cmd === 'grab_end') return;
  showToast(reply.code === 'not_movable' ? 'This part is fixed and cannot be moved'
    : reply.code === 'not_applicable' ? 'Action not available for this mechanism' : `Command error (${status})`);
}
function dropGrab() {
  mj.grab = null;
  clearInterval(mj.grabTimer);
  canvas.classList.remove('grabbing-part');
}
async function startPhysics(asked = false) {
  if (!DATA.liveServer || mj.on || mj.connecting) return;
  const gen = ++mj.gen;
  mj.connecting = true; mj.queue = []; mj.sending = false;
  renderEngineToggle();
  let info;
  try { info = await (await fetch('/physics/info', { cache: 'no-store' })).json(); }
  catch { info = { available: false, reason: 'Cannot connect to Studio server' }; }
  if (gen !== mj.gen) return;
  mj.info = info;
  if (!info.available) {
    mj.connecting = false;
    renderEngineToggle();
    if (asked) showToast(`MuJoCo unavailable: ${info.reason || 'unknown error'}`);
    return;
  }
  mj.lastMsg = performance.now();
  const es = mj.es = new EventSource('/physics/stream');
  es.onmessage = e => {
    if (gen !== mj.gen) return;
    let state;
    try { state = JSON.parse(e.data); } catch { return; }
    if (!state.poses) return;
    mj.state = state; mj.lastMsg = performance.now();
    if (!mj.on) {
      mj.on = true; mj.connecting = false;
      mech.grab = null; sim.grab = null;
      renderEngineToggle(); renderDock();
    }
  };
  // The browser reconnects by itself unless the server refused the stream.
  es.onerror = () => { if (gen === mj.gen && es.readyState === EventSource.CLOSED) stopPhysics('MuJoCo stopped — switched to Offline JS'); };
}
function stopPhysics(message = '') {
  if (mj.grab) postCmd({ cmd: 'grab_end' }).catch(() => {});
  dropGrab();
  const wasOn = mj.on;
  mj.gen++;
  mj.es?.close();
  Object.assign(mj, { es: null, on: false, connecting: false, queue: [], sending: false });
  if (wasOn && mj.state?.mode === 'mechanism' && DATA.driver) {
    // The offline drive goes on where the engine stopped.
    const ph = mj.state.phase || 0;
    mech.t = DATA.driver.loop ? ((ph % 1) + 1) % 1 : Math.max(0, Math.min(1, ph));
    mech.vel = 0; mech.auto = false;
  } else if (wasOn && !hasMech) initLiveBodies(4);
  mj.state = null;
  if (message) showToast(message);
  if (activeTab === 'try') { renderEngineToggle(); renderDock(); }
}
if (DATA.liveServer) {
  setInterval(() => {
    if (!mj.es || performance.now() - mj.lastMsg < SILENCE_MS) return;
    stopPhysics('MuJoCo timed out — switched to Offline JS');
  }, 250);
  // Timers of a hidden page sleep, so its last message looks older than it is.
  document.addEventListener('visibilitychange', () => { mj.lastMsg = performance.now(); });
}
function engineName() {
  return ((mj.info?.engine || 'MuJoCo 4.2').split('.').slice(0, 2).join('.')) + ' Live';
}
function renderEngineToggle() {
  const b = document.getElementById('try-engine');
  if (!b) return;
  b.textContent = mj.on ? engineName() : 'Offline JS';
  b.classList.toggle('active', mj.on);
  b.classList.toggle('connecting', mj.connecting);
  b.setAttribute('aria-pressed', String(mj.on));
  b.title = mj.on ? 'Click to switch to Offline JS'
    : mj.connecting ? 'Starting MuJoCo…'
    : mj.info && !mj.info.available ? `MuJoCo unavailable: ${mj.info.reason || ''}` : 'Click to switch to MuJoCo';
}
const tryIsMech = () => mj.on ? mj.state.mode === 'mechanism' : hasMech;
function canGrab(p) {
  if (mj.on) return mj.info.movable ? mj.info.movable.includes(p.id) : p.process !== 'reference';
  return hasMech ? Boolean(p.motion && (p.motion.degrees || slideLen(p.motion))) : sim.bodies.some(b => b.parts.includes(p));
}
function grabTarget(e, g) {
  const { ro, rd, fwd } = pointerRay(e);
  // A turning part is pulled within its own plane of rotation, unless that plane is seen edge-on.
  const flat = g.axis && Math.abs(V3.dot(rd, g.axis)) > 0.12 && rayPlanePt(ro, rd, g.start, g.axis);
  const pt = flat || V3.add(ro, V3.scale(rd, g.depth / Math.max(0.15, V3.dot(rd, fwd))));
  if (mj.state.mode !== 'mechanism') pt[2] = Math.max(1.0, pt[2]);
  return pt;
}

// What each tab shows ------------------------------------------------------------------------
const cutCount = () => T(`切り出し ${cutParts.length} 部品`, count(cutParts.length, 'cut part'));
const onlyStep = () => hasBed ? T(`${DATA.machine.name} で ${printParts.length} 部品を印刷する`, `Print ${count(printParts.length, 'part')} on ${DATA.machine.name}`)
  : cutParts.length ? T(`${cutParts.length} 部品をレーザーか CNC で切り出す`, `Cut ${count(cutParts.length, 'part')} with a laser or CNC`) : T('部品を組み立てる', 'Put the parts together');
const buildSteps = () => (DATA.steps && DATA.steps.length ? DATA.steps : [{ text: onlyStep() }]);
// A step without parts is about all of them.
const inStep = (s, p) => !s?.parts?.length || s.parts.includes(p.id);
function assemblyRole(p) {
  const steps = buildSteps();
  if (inStep(steps[activeBuildStep], p)) return 'active';
  if (steps.slice(0, activeBuildStep).some(s => inStep(s, p))) return 'past';
  // Without this a part that no step mentions would never appear.
  return !p.layer && !steps.some(s => inStep(s, p)) ? 'past' : null;
}
const asmRun = { scrub: null, auto: false, holdUntil: 0 };
function moveIn() {
  if (asmRun.scrub !== null) return 1 - Math.pow(1 - Math.max(0, Math.min(1, asmRun.scrub)), 3);
  const u = REDUCED.matches ? 1 : Math.min(1, (performance.now() - moveInStart) / MOVE_IN_MS);
  return 1 - Math.pow(1 - u, 3);
}
// The PCB tab shows the board and its cutouts whatever the layer switches of the Editor say.
function boardStyle(p) {
  if (p.layer === 'pcb' || p.layer === 'comp') return { alpha: 1, boost: 0, ghost: false, terra: false };
  if (p.layer === 'cut') return { alpha: 0.62, boost: 0.08, ghost: true, terra: true };
  if (p.layer) return { alpha: 0.55, boost: 0, ghost: true, terra: false };
  const inside = DATA.parts.some(q => q.layer === 'pcb');
  return { alpha: inside ? 0.26 : shadeMode === 'xray' ? 0.38 : 1, boost: 0, ghost: inside, terra: false };
}
// How to draw a part now, or null when it is hidden. Picking uses the same answer.
function partStyle(p) {
  if (activeTab === 'pcb') return boardStyle(p);
  if (p.layer && !layerOn[p.layer]) return null;
  const xray = shadeMode === 'xray' && activeTab !== 'try';
  const style = { alpha: p.layer ? (p.layer === 'cut' ? 0.4 : p.layer === 'other' ? 0.25 : 0.55) : xray ? 0.38 : 1, boost: 0, ghost: Boolean(p.layer), terra: p.layer === 'cut' };
  if (activeTab === 'build' && buildMode === 'bed') {
    if (p.process !== 'print') return null;
    const step = buildSteps()[activeBuildStep], hot = printParts.filter(q => inStep(step, q));
    if (hot.length && hot.length < printParts.length) {
      style.terra = hot.includes(p);
      style.boost = style.terra ? 0.04 : -0.13;
    }
  } else if (activeTab === 'build') {
    const role = assemblyRole(p);
    if (!role) return null;
    if (role === 'past') Object.assign(style, { alpha: Math.min(style.alpha, 0.35), ghost: true });
  }
  return style;
}

// Print bed: plates side by side, in the exact layout of the 3MF files -------------------------
const PLATE_GAP = 56;
const plateCount = Math.max(1, ...printParts.map(p => Number(p.bed) || 1));
const bedSpan = plateCount * bedW + (plateCount - 1) * PLATE_GAP;
const plateX = i => i * (bedW + PLATE_GAP);
function bedMatrix(p) {
  if (!p.bedM) {
    const place = p.placement ? M4.fromRowMajor(p.placement)
      : M4.translate(bedW/2 - (p.bounds[0][0]+p.bounds[1][0])/2, bedD/2 - (p.bounds[0][1]+p.bounds[1][1])/2, -p.bounds[0][2]);
    p.bedM = M4.mul(M4.translate(plateX((Number(p.bed) || 1) - 1), 0, 0), place);
  }
  return p.bedM;
}
let printTop = 1;
const plateBoxes = Array.from({ length: plateCount }, () => ({ x0: Infinity, y0: Infinity, x1: -Infinity, y1: -Infinity }));
for (const p of printParts) {
  const idx = Math.max(0, Math.min(plateCount - 1, (Number(p.bed) || 1) - 1));
  const ox = plateX(idx), box = plateBoxes[idx], m = bedMatrix(p);
  for (let i = 0; i < p.v.length; i += 3) {
    const vx = p.v[i], vy = p.v[i+1], vz = p.v[i+2];
    const wx = m[0]*vx + m[4]*vy + m[8]*vz + m[12] - ox;
    const wy = m[1]*vx + m[5]*vy + m[9]*vz + m[13];
    const wz = m[2]*vx + m[6]*vy + m[10]*vz + m[14];
    printTop = Math.max(printTop, wz);
    if (wx < box.x0) box.x0 = wx; if (wx > box.x1) box.x1 = wx;
    if (wy < box.y0) box.y0 = wy; if (wy > box.y1) box.y1 = wy;
  }
}
for (const box of plateBoxes) {
  if (!Number.isFinite(box.x0)) Object.assign(box, { x0: bedW * 0.3, y0: bedD * 0.3, x1: bedW * 0.7, y1: bedD * 0.7 });
}

// Stylized CoreXY 3D Printer Diorama for Build it tab (chassis, rear spool, moving gantry & hotend)
const printerFrameH = Math.max(132, Math.min(230, printTop + 74));
function buildPartSoup(partsFn) {
  const pos = [], nor = [], col = [];
  const pushTri = (a, b, c, n, rgb) => {
    pos.push(a[0],a[1],a[2], b[0],b[1],b[2], c[0],c[1],c[2]);
    nor.push(n[0],n[1],n[2], n[0],n[1],n[2], n[0],n[1],n[2]);
    col.push(rgb[0],rgb[1],rgb[2], rgb[0],rgb[1],rgb[2], rgb[0],rgb[1],rgb[2]);
  };
  const addBox = (x0, y0, z0, x1, y1, z1, rgb) => {
    const q = (a, b, c, d, n) => { pushTri(a, b, c, n, rgb); pushTri(a, c, d, n, rgb); };
    q([x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1], [0,0,1]);
    q([x0,y1,z0],[x1,y1,z0],[x1,y0,z0],[x0,y0,z0], [0,0,-1]);
    q([x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1], [0,-1,0]);
    q([x1,y1,z0],[x0,y1,z0],[x0,y1,z1],[x1,y1,z1], [0,1,0]);
    q([x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1], [1,0,0]);
    q([x0,y1,z0],[x0,y0,z0],[x0,y0,z1],[x0,y1,z1], [-1,0,0]);
  };
  const addCylY = (cx, y0, y1, cz, r, segs, rgb) => {
    for (let i = 0; i < segs; i++) {
      const a0 = i * Math.PI * 2 / segs, a1 = (i + 1) * Math.PI * 2 / segs;
      const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
      const p00 = [cx + r*c0, y0, cz + r*s0], p10 = [cx + r*c1, y0, cz + r*s1];
      const p01 = [cx + r*c0, y1, cz + r*s0], p11 = [cx + r*c1, y1, cz + r*s1];
      const nm = [Math.cos((a0+a1)/2), 0, Math.sin((a0+a1)/2)];
      pushTri(p00, p10, p11, nm, rgb); pushTri(p00, p11, p01, nm, rgb);
      pushTri([cx, y0, cz], p10, p00, [0,-1,0], rgb);
      pushTri([cx, y1, cz], p01, p11, [0,1,0], rgb);
    }
  };
  partsFn(addBox, addCylY);
  return makeVao(new Float32Array(pos), new Float32Array(nor), new Float32Array(col));
}

const printerChassis = buildPartSoup((box, cylY) => {
  const fh = printerFrameH;
  const white = [0.87, 0.86, 0.83], dark = [0.21, 0.22, 0.24], rail = [0.17, 0.18, 0.20];
  const steel = [0.72, 0.75, 0.78], foot = [0.14, 0.14, 0.14], terra = [0.85, 0.47, 0.34];
  const redKnob = [0.82, 0.26, 0.22], spoolFlange = [0.90, 0.89, 0.86];
  // Sleek matte-white base deck & rubber feet
  box(-22, -24, -18, bedW + 22, bedD + 24, -4.2, white);
  box(-20, -22, -22.5, -6, -8, -18, foot);
  box(bedW + 6, -22, -22.5, bedW + 20, -8, -18, foot);
  box(-20, bedD + 8, -22.5, -6, bedD + 22, -18, foot);
  box(bedW + 6, bedD + 8, -22.5, bedW + 20, bedD + 22, -18, foot);
  // 4 signature red bed-leveling thumbwheels under the PEI plate corners
  for (const [kx, ky] of [[18, 18], [bedW - 18, 18], [18, bedD - 18], [bedW - 18, bedD - 18]]) {
    box(kx - 9, ky - 9, -4.2, kx + 9, ky + 9, -2.0, redKnob);
  }
  // Front bed lip grip handle
  box(bedW * 0.36, -13.5, -2.0, bedW * 0.64, -7.2, -0.2, rail);
  // Open-front CoreXY chassis: rear towers + steel Z-leadscrews (zero front rail obstruction!)
  box(-20, bedD + 10, -4.2, -10, bedD + 22, fh, dark);
  box(bedW + 10, bedD + 10, -4.2, bedW + 20, bedD + 22, fh, dark);
  box(-20, bedD * 0.54, -4.2, -11, bedD * 0.64, fh, dark);
  box(bedW + 11, bedD * 0.54, -4.2, bedW + 20, bedD * 0.64, fh, dark);
  box(-15, -14, -4.2, -12.5, bedD + 12, 1.5, rail);
  box(bedW + 12.5, -14, -4.2, bedW + 15, bedD + 12, 1.5, rail);
  box(-15.5, bedD * 0.50, -4.2, -13.2, bedD * 0.52, fh - 9, steel);
  box(bedW + 13.2, bedD * 0.50, -4.2, bedW + 15.5, bedD * 0.52, fh - 9, steel);
  // Top portal bridge & cantilevered Y-rails (open front!)
  box(-20, bedD + 10, fh - 9, bedW + 20, bedD + 22, fh, rail);
  box(-20, bedD * 0.54, fh - 9, -10, bedD + 10, fh, rail);
  box(bedW + 10, bedD * 0.54, fh - 9, bedW + 20, bedD + 10, fh, rail);
  // Crisp front OLED status display bezel + teal progress bar + green ready LED
  box(14, -26.2, -15.0, 82, -23.8, -5.0, [0.09, 0.10, 0.12]);
  box(19, -26.5, -11.5, 66, -26.0, -9.4, [0.22, 0.78, 0.80]);
  box(19, -26.5, -8.2, 48, -26.0, -6.8, [0.70, 0.72, 0.75]);
  box(71, -26.5, -11.6, 76, -26.0, -9.2, [0.29, 0.87, 0.50]);
  // Rear spool holder arm + white-flange wound terracotta filament spool
  const sx = bedW * 0.76, sz = fh * 0.68;
  box(sx - 4, bedD + 20, sz - 4, sx + 4, bedD + 46, sz + 4, rail);
  cylY(sx, bedD + 25, bedD + 27.5, sz, 35, 24, spoolFlange);
  cylY(sx, bedD + 43.5, bedD + 46, sz, 35, 24, spoolFlange);
  cylY(sx, bedD + 27.5, bedD + 31.5, sz, 29, 24, terra);
  cylY(sx, bedD + 31.8, bedD + 35.8, sz, 28.4, 24, [0.78, 0.41, 0.29]);
  cylY(sx, bedD + 36.1, bedD + 40.1, sz, 29, 24, terra);
  cylY(sx, bedD + 40.4, bedD + 43.5, sz, 28.4, 24, [0.78, 0.41, 0.29]);
  cylY(sx, bedD + 24.5, bedD + 46.5, sz, 11, 16, dark);
});

const printerWorkMat = buildPartSoup(box => {
  box(bedW + 34, -8, -22.5, bedW + 124, bedD + 8, -20.0, [0.48, 0.36, 0.25]);
  box(bedW + 39, -2, -20.0, bedW + 119, bedD + 2, -18.8, [0.16, 0.28, 0.26]);
});

const printerGantry = buildPartSoup(box => {
  const beam = [0.24, 0.25, 0.27], steel = [0.78, 0.81, 0.84], block = [0.30, 0.31, 0.34];
  // Slim high-clearance X-axis gantry rail (positioned behind nozzle so front parts stay 100% visible)
  box(-14, 2.5, 25, bedW + 14, 10.5, 33, beam);
  box(-14, 1.0, 27.6, bedW + 14, 2.5, 30.0, steel);
  box(-20, -2, 22, -10, 14, 35, block);
  box(bedW + 10, -2, 22, bedW + 20, 14, 35, block);
});

const printerHead = buildPartSoup(box => {
  // Origin (0,0,0) is the exact hotend nozzle tip — tapered brass nozzle + finned heatsink + vented fan
  box(-0.9, -0.9, 0.0, 0.9, 0.9, 1.6, [0.98, 0.72, 0.26]);
  box(-2.0, -2.0, 1.6, 2.0, 2.0, 3.6, [0.94, 0.63, 0.22]);
  box(-3.6, -3.2, 3.6, 3.6, 3.2, 6.4, [0.86, 0.50, 0.18]);
  // Silicone sock & dual cooling ducts
  box(-5.8, -4.8, 6.4, 5.8, 4.8, 11.4, [0.16, 0.17, 0.19]);
  // Main matte toolhead shroud
  box(-10.5, -8.5, 11.4, 10.5, 10.5, 35.5, [0.87, 0.86, 0.83]);
  // Terracotta accent stripe + vented cooling fan grille slats
  box(-10.8, -8.9, 26.8, 10.8, -8.2, 30.0, [0.85, 0.47, 0.34]);
  box(-7.2, -8.9, 13.4, 7.2, -8.2, 24.0, [0.13, 0.14, 0.16]);
  for (let z = 14.8; z <= 22.4; z += 2.4) box(-6.2, -9.1, z, 6.2, -8.8, z + 0.9, [0.28, 0.29, 0.32]);
  // Top PTFE Bowden collar
  box(-2.2, -2.2, 35.5, 2.2, 2.2, 46.5, [0.93, 0.93, 0.90]);
});

// Workbench Cutting Mat & Stable Knolling Slots for Build it -> Assembly (P0.3 & P1.5)
const matHalf = Math.max(radius * 2.15, 115);
const matZ = minB[2] - 0.6;
const assemblyWoodBase = buildPartSoup(box => {
  box(center[0] - matHalf - 10, center[1] - matHalf - 10, matZ - 5.5, center[0] + matHalf + 10, center[1] + matHalf + 10, matZ - 0.8, [0.46, 0.35, 0.25]);
});
const assemblyCuttingMat = buildQuad(center[0] - matHalf, center[1] - matHalf, center[0] + matHalf, center[1] + matHalf, matZ, [0.12, 0.16, 0.17]);
const knollSlotMap = new Map();
(() => {
  // Arrange printable parts cleanly along the visible front-left & front-right mat apron around the assembly
  const items = printParts;
  if (!items.length) return;
  const frontY = minB[1] - 28;
  let cursorX = minB[0] - 32;
  let rowY = frontY;
  const maxX = maxB[0] + 44;
  for (let i = 0; i < items.length; i++) {
    const p = items[i];
    const bw = Math.max(10, p.bounds[1][0] - p.bounds[0][0]);
    const bd = Math.max(10, p.bounds[1][1] - p.bounds[0][1]);
    if (cursorX + bw > maxX) {
      cursorX = minB[0] - 32;
      rowY -= Math.max(bd, 24) + 12;
    }
    const cx = cursorX + bw * 0.5;
    const cy = rowY - bd * 0.5;
    const dx = cx - (p.bounds[0][0] + p.bounds[1][0]) * 0.5;
    const dy = cy - (p.bounds[0][1] + p.bounds[1][1]) * 0.5;
    const dz = matZ + 0.3 - p.bounds[0][2];
    knollSlotMap.set(p.id, M4.translate(dx, dy, dz));
    cursorX += bw + 11;
  }
})();

@@HAND_JS@@
function headPose(plateIdx) {
  const b = plateBoxes[plateIdx] || { x0: bedW * 0.3, y0: bedD * 0.3, x1: bedW * 0.7, y1: bedD * 0.7 };
  if (bedRun.t >= 0.999) {
    return { x: 22, y: bedD - 20, z: Math.min(printerFrameH - 44, printTop + 16), active: false };
  }
  const u = bedRun.t;
  const px = 0.5 + 0.48 * Math.sin(u * Math.PI * 2 * 14 + plateIdx * 1.3);
  const py = 0.5 + 0.48 * Math.sin(u * Math.PI * 2 * 3.7 + 0.7 + plateIdx);
  const x = Math.max(12, Math.min(bedW - 12, b.x0 + (b.x1 - b.x0) * px));
  const y = Math.max(12, Math.min(bedD - 12, b.y0 + (b.y1 - b.y0) * py));
  const z = Math.max(0.4, Math.min(printerFrameH - 42, u * printTop));
  const pxPrev = 0.5 + 0.48 * Math.sin(Math.max(0, u - 0.008) * Math.PI * 2 * 14 + plateIdx * 1.3);
  const pyPrev = 0.5 + 0.48 * Math.sin(Math.max(0, u - 0.008) * Math.PI * 2 * 3.7 + 0.7 + plateIdx);
  const lx = Math.max(12, Math.min(bedW - 12, b.x0 + (b.x1 - b.x0) * pxPrev));
  const ly = Math.max(12, Math.min(bedD - 12, b.y0 + (b.y1 - b.y0) * pyPrev));
  return { x, y, z, lx, ly, active: u > 0.005 };
}

function clipHeight() {
  return activeTab === 'build' && buildMode === 'bed' && bedRun.t < 1 ? bedRun.t * printTop : 1e9;
}

// Camera ------------------------------------------------------------------------------------
const FOV = 0.62; // vertical, in radians
const cam = { yaw: -0.78, pitch: 0.56, dist: radius * 2.55, target: [...center], goal: null };
function getEye() {
  const cp=Math.cos(cam.pitch), sp=Math.sin(cam.pitch);
  return [cam.target[0]+cam.dist*cp*Math.cos(cam.yaw), cam.target[1]+cam.dist*cp*Math.sin(cam.yaw), cam.target[2]+cam.dist*sp];
}
function setView(v, targetOverride = null, distOverride = null) {
  cam.goal = null;
  const cssW = canvas.clientWidth || window.innerWidth || 1000;
  const cssH = canvas.clientHeight || window.innerHeight || 640;
  const aspect = cssW / Math.max(cssH, 1);
  const mobilePad = aspect < 0.78 ? Math.min(1.62, 1.05 / Math.max(aspect, 0.46)) : 1.0;
  if (activeTab === 'build' && buildMode === 'bed') {
    // Fit occupied plate bounds cleanly higher & clear of the right drawer and bottom dock
    const occX = (plateBoxes[0].x0 + plateBoxes[plateCount - 1].x1 + plateX(plateCount - 1)) * 0.5;
    const occY = (plateBoxes[0].y0 + plateBoxes[0].y1) * 0.5;
    cam.target = [Number.isFinite(occX) ? occX * 0.65 + bedSpan * 0.2 : bedSpan * 0.5, Number.isFinite(occY) ? occY * 0.5 + bedD * 0.24 : bedD * 0.48, Math.max(16, printTop * 0.45)];
    cam.dist = Math.max(bedSpan, bedD) * 1.98 * mobilePad;
  } else {
    const baseTgt = targetOverride ? [...targetOverride] : [...center];
    if (aspect < 0.78 && !targetOverride) baseTgt[2] -= radius * 0.26; // keep model centered in upper exposed mobile stage
    cam.target = baseTgt;
    const asmBoost = (activeTab === 'build' && buildMode === 'assembly') ? 1.18 : 1.0;
    cam.dist = (distOverride || radius * 2.55 * asmBoost) * mobilePad;
  }
  if (v === 'iso') {
    cam.yaw = activeTab === 'build' && buildMode === 'bed' ? -0.92 : -0.78;
    cam.pitch = activeTab === 'build' && buildMode === 'bed' ? 0.72 : 0.56;
  }
  if (v === 'front') { cam.yaw = -Math.PI/2; cam.pitch = 0.08; }
  if (v === 'right') { cam.yaw = 0; cam.pitch = 0.08; }
  if (v === 'top') { cam.yaw = -Math.PI/2; cam.pitch = 1.48; }
  if (!targetOverride) fitWidth();
  framed = { cam: camKey(), area: '', width: 0 };
}
// Every solid part where it belongs, whatever the current step shows, so that the view stays still from step to step.
const assembledBodies = () => DATA.parts.filter(p => !p.layer || (p.layer !== 'cut' && layerOn[p.layer])).map(p => [p.v, M4.ident()]);
// On a portrait screen a wide model would run out on both sides. Moves away until it fits, never closer.
const FIT_WIDTH = 0.9;
function fitWidth() {
  const cssW = canvas.clientWidth || window.innerWidth || 1000, cssH = canvas.clientHeight || window.innerHeight || 640;
  if (cssW >= cssH || (activeTab === 'build' && buildMode === 'bed')) return;
  const st = activeStudy(), rest = M4.ident();
  const bodies = st ? [[st.v, rest]] : activeTab === 'build' ? assembledBodies()
    : DATA.parts.filter(p => p.layer !== 'cut' && partStyle(p)).map(p => [p.v, partMatrix(p)]);
  const span = () => {
    const vp = M4.mul(M4.persp(FOV, cssW / cssH, 0.5, Math.max(radius * 50, cam.dist * 4)), M4.lookAt(getEye(), cam.target, [0,0,1]));
    let half = 0;
    for (const [v, m] of bodies) {
      const mvp = M4.mul(vp, m);
      for (let i = 0; i < v.length; i += 3) {
        const s = project2D(mvp, [v[i], v[i+1], v[i+2]], cssW, cssH);
        if (s) half = Math.max(half, Math.abs(s[0] - cssW / 2));
      }
    }
    return half * 2;
  };
  for (let k = 0; k < 3; k++) {
    const over = span() / (FIT_WIDTH * cssW);
    if (over <= 1.001) break;
    cam.dist *= over;
  }
}
const WIDE_STAGE = 820; // from here on the panel opens by itself
// The part of the stage that neither the panel nor the bars cover.
function freeArea() {
  const d = document.getElementById('drawer'), cssW = canvas.clientWidth, sheet = cssW <= 560;
  const shown = drawerOpen && activeTab !== 'try', open = shown && !(sheet && d.classList.contains('sheet-collapsed'));
  // Everything that stands at the bottom. A sheet that is folded up still shows its handle.
  const bars = [document.getElementById('dock-wrap'), document.getElementById('mob-step-strip'), ...(shown && sheet ? [d] : [])].filter(el => el.offsetHeight);
  return {
    open, left: 10, top: 56, right: open && !sheet ? d.offsetLeft - 8 : cssW - 10,
    bottom: Math.min(canvas.clientHeight, ...bars.map(el => el.offsetTop)) - 8,
  };
}
// Where the page itself put the camera last, to tell whether somebody moved it since.
let framed = { cam: '', area: '', width: 0 };
const camKey = () => [cam.dist, ...cam.target].map(x => x.toFixed(3)).join();
// What has to stay visible: a study, the parts of the tab, and in Try it also where a drawer ends up.
function shownBodies() {
  const st = activeStudy(), rest = M4.ident();
  if (st) return [[st.v, rest]];
  if (activeTab === 'build') return buildMode === 'bed' ? printParts.map(p => [p.v, bedMatrix(p)]) : assembledBodies();
  const bodies = DATA.parts.filter(p => p.layer !== 'cut' && partStyle(p)).map(p => [p.v, partMatrix(p)]);
  if (activeTab === 'try') for (const p of DATA.parts) if (slideLen(p.motion) > 0)
    bodies.push([p.v, M4.mul(M4.translate(0, 0, deskShift), motionTransform(p.motion, 1))]);
  return bodies;
}
// Moves the model out from under the side panel, the bottom sheet and the bars. Zooms out only, never in.
function frameAroundPanel(only = null) {
  const area = freeArea(), { left, top, right, bottom } = area, cssW = canvas.clientWidth, cssH = canvas.clientHeight;
  framed = { cam: camKey(), area: JSON.stringify(area), width: cssW };
  const slides = activeTab === 'try' && DATA.parts.some(p => slideLen(p.motion) > 0);
  if ((activeTab === 'try' && !slides && !only) || right - left < 120 || bottom - top < 60) return;
  // On a wide stage setView() composes the printer and the workbench beside the panel.
  if (activeTab === 'build' && cssW >= WIDE_STAGE) return;
  const bodies = only || shownBodies();
  const box = () => {
    const vp = M4.mul(M4.persp(FOV, cssW / cssH, 0.5, Math.max(radius * 50, cam.dist * 4)), M4.lookAt(getEye(), cam.target, [0,0,1]));
    let x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (const [v, m] of bodies) {
      const mvp = M4.mul(vp, m);
      for (let i = 0; i < v.length; i += 3) {
        const s = project2D(mvp, [v[i], v[i+1], v[i+2]], cssW, cssH);
        if (s) { x0 = Math.min(x0, s[0]); y0 = Math.min(y0, s[1]); x1 = Math.max(x1, s[0]); y1 = Math.max(y1, s[1]); }
      }
    }
    return x1 < x0 ? null : { x0, y0, x1, y1 };
  };
  for (let k = 0; k < 4; k++) {
    let b = box();
    if (!b) break; // Nothing to look at. The camera stays where setView() put it.
    const over = Math.max((b.y1 - b.y0) / (bottom - top), (b.x1 - b.x0) / (right - left));
    if (over > 1.001) { cam.dist *= over; b = box() || b; }
    const fwd = V3.norm(V3.sub(cam.target, getEye())), rt = V3.norm(V3.cross(fwd, [0,0,1])), up = V3.cross(rt, fwd);
    const unit = 2 * cam.dist * Math.tan(FOV / 2) / cssH;
    const dx = (b.x0 + b.x1) / 2 - (left + right) / 2, dy = (b.y0 + b.y1) / 2 - (top + bottom) / 2;
    cam.target = V3.add(V3.add(cam.target, V3.scale(rt, dx * unit)), V3.scale(up, -dy * unit));
  }
  framed.cam = camKey();
}
// The box around bodies, each given as [vertices, matrix].
function boundsOf(bodies) {
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (const [v, m] of bodies) for (let i = 0; i < v.length; i += 3) {
    const at = matPt(m, [v[i], v[i+1], v[i+2]]);
    for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], at[k]); hi[k] = Math.max(hi[k], at[k]); }
  }
  return [lo, hi];
}
const STAYED_MM = 2; // less than this is only the parts settling on the desk
// In Try it the parts may have fallen or slid away. Looks at where they are now, not at where they started.
function resetTryView() {
  const bodies = DATA.parts.filter(p => p.layer !== 'cut' && partStyle(p)).map(p => [p.v, partMatrix(p)]);
  const [lo, hi] = boundsOf(bodies), [lo0, hi0] = boundsOf(bodies.map(([v]) => [v, M4.translate(0, 0, deskShift)]));
  if (![...lo, ...hi].every(Number.isFinite) || [0,1,2].every(k => Math.abs(lo[k] - lo0[k]) < STAYED_MM && Math.abs(hi[k] - hi0[k]) < STAYED_MM)) return setView('iso');
  const size = Math.max(radius, V3.len(V3.sub(hi, lo)) * 0.62); // as `radius` is made from the model
  setView('iso', V3.scale(V3.add(lo, hi), 0.5), size * 2.55);
  frameAroundPanel(bodies);
}
// Runs in every frame: after setView(), and when the panel or the stage changed its size.
// A camera that somebody moved only follows when `asked`.
function followPanel(asked = false) {
  if (cam.goal || document.getElementById('note-pop').classList.contains('open')) return;
  const fresh = !framed.area, untouched = framed.cam === camKey();
  // The numbers in the bar of Try it change its height all the time, so only another width counts there.
  if (activeTab === 'try' && !fresh && framed.width === canvas.clientWidth) return;
  const area = freeArea();
  if (JSON.stringify(area) === framed.area || !(untouched || (asked && area.open))) return;
  if (untouched && !fresh) setView(null);
  frameAroundPanel();
}
function flyTo(pt, dist) {
  // The point goes to the middle of what is visible, not under the sheet.
  const { left, top, right, bottom } = freeArea(), unit = 2 * dist * Math.tan(FOV / 2) / canvas.clientHeight;
  const fwd = V3.norm(V3.sub(cam.target, getEye())), rt = V3.norm(V3.cross(fwd, [0,0,1])), up = V3.cross(rt, fwd);
  const dx = (left + right - canvas.clientWidth) / 2 * unit, dy = (top + bottom - canvas.clientHeight) / 2 * unit;
  cam.goal = { target: V3.add(V3.add(pt, V3.scale(rt, -dx)), V3.scale(up, dy)), dist, t0: performance.now() };
}

function pointerRay(e) {
  const r = canvas.getBoundingClientRect();
  const nx = ((e.clientX-r.left)/r.width)*2-1, ny = 1-((e.clientY-r.top)/r.height)*2;
  const eye = getEye(), fwd = V3.norm(V3.sub(cam.target, eye));
  const right = V3.norm(V3.cross(fwd, [0,0,1])), up = V3.cross(right, fwd);
  const tanH = Math.tan(FOV / 2);
  return { ro: eye, rd: V3.norm(V3.add(V3.add(fwd, V3.scale(right, nx*tanH*(r.width/Math.max(r.height,1)))), V3.scale(up, ny*tanH))), fwd };
}
function rayTri(ro, rd, a, b, c) {
  const e1=V3.sub(b,a), e2=V3.sub(c,a), p=V3.cross(rd,e2), det=V3.dot(e1,p);
  if (Math.abs(det)<1e-7) return null;
  const id=1/det, tv=V3.sub(ro,a), u=V3.dot(tv,p)*id; if(u<0||u>1)return null;
  const q=V3.cross(tv,e1), v=V3.dot(rd,q)*id; if(v<0||u+v>1)return null;
  const t=V3.dot(e2,q)*id; return t>0.5?t:null;
}

function partMatrix(p) {
  if (activeTab === 'build') {
    if (buildMode === 'bed') return bedMatrix(p);
    const away = assemblyRole(p) === 'active' ? 1 - moveIn() : 0, from = p.explode || [0,0,0];
    return M4.translate(from[0]*away, from[1]*away, from[2]*away);
  }
  if (activeTab === 'try' || (activeTab === 'circuit' && mj.on)) {
    if (mj.on) {
      const pose = mj.state.poses[p.id];
      return pose ? M4.fromPose(pose.origin, pose.quat) : M4.translate(0, 0, mj.info.zShiftMm || 0);
    }
    if (hasMech) return M4.mul(M4.translate(0, 0, deskShift), motionTransform(p.motion, mech.t));
    const body = sim.bodies.find(b => b.parts.includes(p));
    return body ? M4.fromPose(bodyCadOrigin(body), body.quat) : M4.translate(0, 0, deskShift);
  }
  // Editor / Firmware / Circuit / PCB
  const ex = p.explode || [0,0,0];
  let m = M4.mul(M4.translate(ex[0]*explodeAmt, ex[1]*explodeAmt, ex[2]*explodeAmt), motionTransform(p.motion, mech.t));
  if (typeof fwLive !== 'undefined' && fwLive.pressedBtns[p.id]) {
    m = M4.mul(M4.translate(0, 0, -0.85), m);
  }
  return m;
}

// A strength tab shows nothing but its own mesh, so nothing else can be meant. The ray meets the mesh as it is drawn,
// bent, and the place is given on the part as it was designed.
function pickStudy(st, { ro, rd, fwd }) {
  const bend = bendScale(st), at = (i, k) => st.v[i+k] + st.d[i+k] * bend;
  let best = null;
  for (let i=0;i<st.f.length;i+=3) {
    const [a, b, c] = [0,1,2].map(j => { const n = st.f[i+j]*3; return [at(n,0), at(n,1), at(n,2)]; });
    const t = rayTri(ro, rd, a, b, c);
    if (t !== null && (!best || t < best.t)) best = { tri: i, t, a, b, c };
  }
  if (!best) return null;
  const { tri, t, a, b, c } = best, hitWorld = V3.add(ro, V3.scale(rd, t));
  const e1 = V3.sub(b, a), e2 = V3.sub(c, a), n = V3.cross(e1, e2), nn = V3.dot(n, n), w = V3.sub(hitWorld, a);
  const v = V3.dot(V3.cross(w, e2), n) / nn, u = V3.dot(V3.cross(e1, w), n) / nn, share = [1 - v - u, v, u];
  const hitCad = [0,1,2].map(k => share.reduce((sum, x, j) => sum + x * st.v[st.f[tri+j]*3+k], 0));
  const part = DATA.parts.find(p => p.id === st.partId) || { id: st.partId, label: st.partLabel || st.partId };
  return { part, tri, t, hitWorld, hitCad, depth: V3.dot(V3.sub(hitWorld, ro), fwd) };
}
function pickSurface(e, onlyMoving = false) {
  const st = activeStudy();
  if (st) return onlyMoving ? null : pickStudy(st, pointerRay(e));
  const { ro, rd, fwd } = pointerRay(e), clip = clipHeight();
  let best = null;
  for (const p of DATA.parts) {
    if (!partStyle(p) || (onlyMoving && !canGrab(p))) continue;
    const mat = partMatrix(p);
    const roL = invRigidPt(mat, ro), rdL = invRigidDir(mat, rd);
    for (let i=0;i<p.f.length;i+=3) {
      const i0=p.f[i]*3, i1=p.f[i+1]*3, i2=p.f[i+2]*3;
      const t = rayTri(roL, rdL, [p.v[i0],p.v[i0+1],p.v[i0+2]], [p.v[i1],p.v[i1+1],p.v[i1+2]], [p.v[i2],p.v[i2+1],p.v[i2+2]]);
      if (t !== null && (!best || t < best.t)) {
        const hitWorld = V3.add(ro, V3.scale(rd, t));
        if (hitWorld[2] > clip) continue;
        best = { part: p, tri: i, t, hitWorld, hitCad: V3.add(roL, V3.scale(rdL, t)), depth: V3.dot(V3.sub(hitWorld, ro), fwd) };
      }
    }
  }
  return best;
}
function rayPlanePt(ro, rd, o, n) {
  const d = V3.dot(rd, n); if (Math.abs(d)<1e-4) return null;
  const s = V3.dot(V3.sub(o, ro), n) / d; return s > 0 ? V3.add(ro, V3.scale(rd, s)) : null;
}
// How far along a line through `o` the pointer is, or null when one looks along the line.
function alongLine(ro, rd, o, dir) {
  const w = V3.sub(o, ro), b = V3.dot(dir, rd), across = 1 - b * b;
  return across < 0.02 ? null : (b * V3.dot(rd, w) - V3.dot(dir, w)) / across;
}
function angleInPlane(pt, pv, ax) {
  const n=V3.norm(ax), ref=Math.abs(n[2])<0.9?[0,0,1]:[1,0,0], u=V3.norm(V3.cross(ref,n)), v=V3.cross(n,u), d=V3.sub(pt,pv);
  return Math.atan2(V3.dot(d,v), V3.dot(d,u));
}

function showToast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg; el.style.display = 'block';
  clearTimeout(showToast._t);
  showToast._t = setTimeout(() => { el.style.display = 'none'; }, 2600);
}

// Pin-to-Edit popover & Freehand Sketch Stroke (P1.10)
let pendingNote = null;
let sketchPts = [];
let sketchDrag = null;
function paintSketchSvg() {
  const svg = document.getElementById('sketch-svg');
  if (!svg) return;
  if (sketchPts.length < 2) { svg.innerHTML = ''; return; }
  const d = sketchPts.map((p, i) => `${i === 0 ? 'M' : 'L'}${p[0].toFixed(1)},${p[1].toFixed(1)}`).join(' ');
  svg.innerHTML = `<path d="${d}" fill="none" stroke="#3b82f6" stroke-width="3.2" stroke-linecap="round" stroke-linejoin="round" opacity="0.92"/>`;
}
function clearSketch() { sketchPts = []; sketchDrag = null; paintSketchSvg(); }
function setAnnotateMode(on) {
  editorTool = on ? 'change' : 'select';
  measurePts = [];
  canvas.classList.toggle('crosshair', on);
  document.getElementById('annotate-bar')?.classList.toggle('open', on);
  if (!on) clearSketch();
}
document.getElementById('btn-ann-done')?.addEventListener('click', () => { setAnnotateMode(false); renderDock(); });
// The text that was put on the clipboard last, on a page without a server.
let copiedNote = null;
const NARROW_NOTE = 480; // px of stage width up to which the note opens above or below the point
const NOTE_GAP = 18; // px, leaves the pin of 22 px and the fingertip free
function openNotePop(e, hit, stroke = null) {
  const rect = canvas.getBoundingClientRect(), pop = document.getElementById('note-pop'), input = document.getElementById('np-input');
  const wasOpen = pop.classList.contains('open'), draft = wasOpen && pendingNote && input.value.trim();
  pendingNote = {
    // A stroke beside the model belongs to the part that the open draft is about.
    ...(!hit && draft ? { part: pendingNote.part, label: pendingNote.label, point: pendingNote.point } : {
      part: hit ? hit.part.id : null,
      label: hit ? hit.part.label : (stroke ? T('画面のスケッチ', 'Viewport sketch') : T('モデル', 'Model')),
      point: hit ? hit.hitCad.map(x => Number(x.toFixed(1))) : center.map(x => Number(x.toFixed(1))),
    }),
    ...(stroke && stroke.length > 1 ? {
      kind: 'sketch',
      stroke: stroke.map(p => [Number((p[0] / Math.max(rect.width, 1)).toFixed(3)), Number((p[1] / Math.max(rect.height, 1)).toFixed(3))]),
      camera: { yaw: Number(cam.yaw.toFixed(3)), pitch: Number(cam.pitch.toFixed(3)), dist: Number(cam.dist.toFixed(1)) },
    } : {}),
  };
  document.getElementById('np-loc').textContent = stroke
    ? T(`${pendingNote.label} · スケッチ`, `${pendingNote.label} · sketch (${stroke.length} pts)`)
    : `${pendingNote.label} · (${pendingNote.point.join(', ')}) mm`;
  dropCopied();
  showPin(null);
  pop.classList.add('open');
  const x = e.clientX - rect.left, y = e.clientY - rect.top, w = pop.offsetWidth, h = pop.offsetHeight;
  if (rect.width <= NARROW_NOTE) {
    // Beside the point there is no room. Above comes first, because the keyboard of a phone covers the lower half.
    const above = y - NOTE_GAP - h, below = y + NOTE_GAP, fits = above >= 12 || y > rect.height / 2;
    pop.style.left = Math.max(8, Math.min(rect.width - w - 8, x - w / 2)) + 'px';
    pop.style.top = (fits ? Math.max(12, above) : below) + 'px';
  } else {
    pop.style.left = Math.max(8, Math.min(rect.width - w - 15, x + 12)) + 'px';
    pop.style.top = Math.max(12, Math.min(rect.height - h - 12, y - 16)) + 'px';
  }
  input.focus();
}
// What was copied already is finished. Anything else that was written stays a draft.
function dropCopied() {
  const input = document.getElementById('np-input');
  if (copiedNote && input.value.startsWith(copiedNote.head)) input.value = input.value === copiedNote.text ? '' : input.value.slice(copiedNote.head.length);
  copiedNote = null;
}
// The text stays for the next time. Only `discardNote` throws it away.
function closeNotePop() {
  dropCopied();
  document.getElementById('note-pop').classList.remove('open');
  pendingNote = null;
  clearSketch();
}
function discardNote() {
  closeNotePop();
  document.getElementById('np-input').value = '';
}
// For the page that follows this one: the text, and the open note with its place.
function noteDraft() {
  const pop = document.getElementById('note-pop'), text = document.getElementById('np-input').value;
  if (!text.trim()) return null;
  const open = pop.classList.contains('open') && { note: pendingNote, place: document.getElementById('np-loc').textContent, left: pop.style.left, top: pop.style.top };
  return { text, tab: activeTab, open };
}
function restoreNoteDraft({ text, tab, open }) {
  const pop = document.getElementById('note-pop'), input = document.getElementById('np-input');
  input.value = text;
  if (!open || tab !== activeTab) return;
  pendingNote = open.note;
  document.getElementById('np-loc').textContent = open.place;
  pop.style.left = open.left; pop.style.top = open.top;
  pop.classList.add('open');
  input.focus();
}
document.getElementById('np-cancel').addEventListener('click', discardNote);
document.getElementById('np-input').addEventListener('keydown', e => {
  // Enter and Escape also confirm and cancel the conversion of a Japanese input method. 229 is what Safari reports then.
  if (e.isComposing || e.keyCode === 229) return;
  if (e.key === 'Enter' && !e.shiftKey) { e.preventDefault(); sendNote(); }
  if (e.key === 'Escape') { e.stopPropagation(); closeNotePop(); }
});
document.getElementById('np-send').addEventListener('click', sendNote);

// Numbered pins of the notes that were saved in this visit. They outlive a new version, because the answer often comes with it.
const keptPins = recall('open3dbuilds-pins', null);
const pins = { list: (keptPins?.list || []).map(p => ({ ...p, from: p.from || keptPins.version })), last: keptPins?.last || 0, savedAt: 0, status: null, open: null };
const isOldPin = p => Boolean(p.from) && p.from !== DATA.version;
const nextPinNumber = () => Math.max(pins.last, pins.list.at(-1)?.n || 0) + 1;
function setPins(list) {
  pins.list = list;
  // Hidden pins keep their numbers, so that "pin 1" never means two notes.
  pins.last = nextPinNumber() - 1;
  remember('open3dbuilds-pins', { version: DATA.version, list, last: pins.last });
  paintPins();
}
function pinStateText() {
  const s = pins.status;
  if (pins.list.some(p => p.reply)) return T('。AI が返信しました。ピンをタップ', ' · AI replied, click a pin to read it');
  if (s?.unreadNotes === 0) return T('。AI がメモを読みました', ' · AI has read your notes');
  if (s?.listening) return T('。AI が待っています', ' · AI listening');
  return T('。チャットで「メモを読んで」と伝えてください', ' — ask your AI to apply notes');
}
// On the print bed the parts lie somewhere else, so a pin would point at the printer.
const onPrintBed = () => activeTab === 'build' && buildMode === 'bed';
const paintPinPill = () => { document.getElementById('pin-pill').hidden = !pins.list.length || onPrintBed(); };
function paintPins() {
  const n = pins.list.length, box = document.getElementById('pins');
  paintPinPill();
  setText('pin-text', `${n > 1 ? T(`${n} 件ピン済み`, `${n} pinned`) : T('ピン済み', 'Pinned')}${pinStateText()}`);
  const name = p => T(`ピン ${p.n}`, `Pin ${p.n}`) + (p.reply ? T('、返信あり', ', replied') : '') + (isOldPin(p) ? T(`、${p.from} のメモ`, `, note on ${p.from}`) : '');
  const html = pins.list.map(p => `<button type="button" class="callout pin ${p.reply ? 'replied' : ''} ${isOldPin(p) ? 'old' : ''}" style="display:none" data-pin="${p.n}" title="${esc(p.reply || p.text || '')}" aria-label="${esc(name(p))}">${p.n}${p.reply ? ' ✓' : ''}</button>`).join('');
  // Only when something changed: a new button would lose the focus and a click that has begun.
  if (box.dataset.html !== html) { box.dataset.html = html; box.innerHTML = html; }
  showPin(pins.open);
}
function showPin(n) {
  const pin = pins.list.find(p => p.n === n), box = document.getElementById('pin-pop');
  pins.open = pin ? n : null;
  box.hidden = !pin;
  if (!pin) return;
  const reply = pin.reply || T('まだ返信はありません', 'No reply yet');
  const html = `<b>${T('ピン', 'Pin')} ${n}${pin.label ? ` · ${esc(pin.label)}` : ''}${isOldPin(pin) ? ` · ${esc(pin.from)}` : ''}</b>${esc(pin.text || '')}<div class="pp-reply ${pin.reply ? '' : 'none'}">${pin.reply ? '<b>AI</b>' : ''}${esc(reply)}</div>`;
  if (box.dataset.html !== html) { box.dataset.html = html; box.innerHTML = html; }
}
// Answers of the agent. They name the notes by the ids that `/note` gave them.
function takeReplies(replies) {
  const answered = [];
  const list = pins.list.map(p => {
    const found = p.id && replies.filter(r => Array.isArray(r?.ids) && r.ids.includes(p.id)).at(-1);
    const reply = found && (String(found.text || '').trim() || T('対応しました', 'Done'));
    if (!reply || reply === p.reply) return p;
    answered.push(p.n);
    return { ...p, reply };
  });
  if (!answered.length) return;
  setPins(list);
  showToast(T(`AI がピン ${answered.join('、')} に返信しました`, `AI replied to pin ${answered.join(', ')}`));
}
// Follows the model in every frame.
function placePins(vp, st, cssW, cssH) {
  const els = document.getElementById('pins').children, pop = document.getElementById('pin-pop');
  const onBed = onPrintBed();
  pins.list.forEach((pin, i) => {
    const p = DATA.parts.find(q => q.id === pin.part), el = els[i];
    // A strength tab shows one part only.
    const away = onBed || (st ? pin.part && pin.part !== st.partId : p && !partStyle(p));
    const at = away ? null : project2D(vp, p && !st ? matPt(partMatrix(p), pin.point) : pin.point, cssW, cssH);
    el.style.display = at ? '' : 'none';
    if (!at) { if (pin.n === pins.open) showPin(null); return; }
    el.style.left = at[0] + 'px'; el.style.top = at[1] + 'px';
    if (pin.n !== pins.open) return;
    pop.style.left = Math.max(8, Math.min(cssW - pop.offsetWidth - 8, at[0] - pop.offsetWidth / 2)) + 'px';
    pop.style.top = Math.max(8, Math.min(cssH - pop.offsetHeight - 8, at[1] + 8)) + 'px';
  });
}
document.getElementById('pins').addEventListener('click', e => {
  const n = Number(e.target.closest('[data-pin]')?.dataset.pin);
  if (n) showPin(pins.open === n ? null : n);
});
document.getElementById('pin-clear').addEventListener('click', () => setPins([]));

let sendingNote = false;
async function sendNote() {
  const text = document.getElementById('np-input').value.trim();
  if (!text || !pendingNote || sendingNote) return;
  if (!DATA.liveServer) return copyNote(text);
  const note = pendingNote, pin = nextPinNumber();
  sendingNote = true;
  try {
    const res = await fetch('/note', { method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({...note, text, pin}) });
    if (!res.ok) throw new Error('HTTP ' + res.status);
    const answer = await res.json().catch(() => null);
    discardNote();
    showToast(T(`保存しました: ${note.label}`, `Note saved: ${note.label}`));
    pins.savedAt = performance.now(); pins.status = null;
    setPins([...pins.list, { n: pin, id: answer?.id || null, part: note.part, label: note.label, point: note.point, text }]);
    setAnnotateMode(false);
    renderDock();
  } catch { showToast(T('送れませんでした。下書きは残っています', 'Failed to send note — draft kept')); }
  finally { sendingNote = false; }
}
// Without a server nobody receives the note, so it becomes a text for the chat and stays on the screen.
async function copyNote(text) {
  const input = document.getElementById('np-input');
  const place = `${pendingNote.label} / ${pendingNote.point.join(', ')} mm`, head = T(`修正依頼（${place}）: `, `Edit note (${place}): `);
  input.value = text.startsWith(head) ? text : head + text;
  copiedNote = { head, text: input.value };
  input.focus(); input.select();
  let copied = false;
  // First, because Safari allows it only directly within the key press or click.
  try { copied = document.execCommand('copy'); } catch { /* The other way may still work. */ }
  if (!copied) try { await navigator.clipboard.writeText(copiedNote.text); copied = true; } catch { /* An embedded page may refuse both. */ }
  document.getElementById('np-loc').textContent = copied ? T('コピー済み · チャットに貼ってください', 'Copied · paste it into the chat') : T('まだ送られていません · コピーしてチャットへ', 'Not sent yet · copy it into the chat');
  showToast(copied ? T('コピーしました。チャットに貼ってください', 'Copied! Paste into chat to ask your AI')
    : T('まだ送られていません。この文をコピーしてチャットに貼ってください', 'Not sent yet. Copy this text and paste it into the chat'));
}

// Pointer interaction (mouse + single-finger orbit/grab + 2-finger pinch-zoom & pan) --------
const pointers = new Map();
let pinch = null;
let drag = null;
let tryHintDismissed = false;
let fw3dTouch = false;
let fw3dBtnId = null;
// A finger on the 3D gadget may be the first one of a pinch. Its press waits until the finger stays, moves or lifts.
// 80-150 ms: shorter lets slow pinches through, longer makes a held button feel late.
const PINCH_WAIT_MS = 120, PINCH_SLOP_PX = 6;
let fw3dWaiting = null;
function press3d(e, press) {
  if (e.pointerType !== 'touch') return press();
  fw3dWaiting = { press, x: e.clientX, y: e.clientY, timer: setTimeout(pressWaiting, PINCH_WAIT_MS) };
}
function dropWaiting() {
  const waiting = fw3dWaiting;
  clearTimeout(waiting?.timer);
  fw3dWaiting = null;
  return waiting;
}
function pressWaiting() { dropWaiting()?.press(); }
// Lets go of what the 3D gadget has pressed. False when nothing was.
function release3d() {
  if (fw3dTouch) {
    fw3dTouch = false; fwLive.touchDown = false;
    stepFirmwareLive({ touch: { x: fwLive.touchX, y: fwLive.touchY, down: 0 }, checkElectrical: true });
    return true;
  }
  if (!fw3dBtnId) return false;
  const bid = fw3dBtnId; fw3dBtnId = null;
  fwLive.pressedBtns[bid] = 0;
  stepFirmwareLive({ buttons: { [bid]: 0 }, checkElectrical: true });
  return true;
}
function map3dScreenHit(hit) {
  if (!screenQuad || !hit) return null;
  const u = (hit.hitCad[0] - screenQuad.ax) / Math.max(screenQuad.bx - screenQuad.ax, 1e-3);
  const v = 1 - (hit.hitCad[1] - screenQuad.ay) / Math.max(screenQuad.by - screenQuad.ay, 1e-3);
  return { x: Math.max(0, Math.min(239, Math.round(u * 239))), y: Math.max(0, Math.min(159, Math.round(v * 159))) };
}
canvas.addEventListener('pointerdown', e => {
  canvas.setPointerCapture(e.pointerId);
  cam.goal = null;
  closeMenus();
  showPin(null);
  pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
  if (pointers.size === 2) {
    drag = null; clearSketch();
    dropWaiting(); release3d();
    if (mj.grab) { sendCmd({ cmd: 'grab_end' }); dropGrab(); }
    if (mech.grab) { mech.grab = null; canvas.classList.remove('grabbing-part'); }
    if (sim.grab) { sim.grab = null; canvas.classList.remove('grabbing-part'); }
    const [a, b] = [...pointers.values()];
    pinch = { dist: Math.max(1, Math.hypot(b.x - a.x, b.y - a.y)), mid: [(a.x + b.x) / 2, (a.y + b.y) / 2] };
    return;
  }
  if (pointers.size > 2) return;

  // Pin-to-Edit OR Drag-to-Draw Change tool (P1.10)
  if (editorTool === 'change' && e.button === 0) {
    // Otherwise a touch is followed by a mousedown that takes the focus from the note, and no keyboard opens.
    e.preventDefault();
    const r = canvas.getBoundingClientRect();
    const hit = pickSurface(e);
    sketchDrag = { x0: e.clientX, y0: e.clientY, hit, drawn: false };
    sketchPts = [[e.clientX - r.left, e.clientY - r.top]];
    paintSketchSvg();
    return;
  }
  // 2-Point Measure tool
  if (isModelTab() && editorTool === 'measure' && e.button === 0) {
    const hit = pickSurface(e);
    if (hit) {
      if (measurePts.length >= 2) measurePts = [];
      measurePts.push(hit.hitWorld);
      if (measurePts.length === 2) {
        const d = V3.len(V3.sub(measurePts[1], measurePts[0]));
        showToast(`Distance: ${d.toFixed(2)} mm`);
      }
      renderDock();
      return;
    }
  }
  // Direct 3D Hardware-in-the-Loop (Touchscreen & Physical Tactile Buttons on the 3D gadget!)
  if ((activeTab === 'firmware' || (activeTab === 'try' && tools.fwCompiled && !tryRotateMode)) && editorTool === 'select' && !e.shiftKey && e.button === 0) {
    const hit = pickSurface(e);
    if (hit && screenPart && hit.part.id === screenPart.id) {
      const pt = map3dScreenHit(hit);
      if (pt) {
        press3d(e, () => {
          fw3dTouch = true;
          fwLive.touchX = pt.x; fwLive.touchY = pt.y; fwLive.touchDown = true;
          stepFirmwareLive({ touch: { x: pt.x, y: pt.y, down: 1 }, checkElectrical: true });
        });
        return;
      }
    }
    if (hit && /^btn_/i.test(hit.part.id)) {
      press3d(e, () => {
        fw3dBtnId = hit.part.id;
        fwLive.pressedBtns[fw3dBtnId] = 1;
        playClick();
        stepFirmwareLive({ buttons: { [fw3dBtnId]: 1 }, checkElectrical: true });
      });
      return;
    }
  }
  // Try it: direct grab-to-spin (mechanisms) or 6-DOF Live Grab (free assemblies)
  if (activeTab === 'try' && !tryRotateMode && !e.shiftKey && e.button === 0) {
    if (mj.on) {
      const hit = pickSurface(e, true);
      if (hit) {
        tryHintDismissed = true;
        const turning = mj.state.mode === 'mechanism' && hit.part.motion?.degrees;
        mj.grab = { part: hit.part, hit, depth: hit.depth, start: [...hit.hitWorld], axis: turning ? V3.norm(hit.part.motion.axis || [0,0,1]) : null, target: [...hit.hitWorld] };
        sendCmd({ cmd: 'grab_start', part: hit.part.id, world_mm: hit.hitWorld });
        clearInterval(mj.grabTimer);
        mj.grabTimer = setInterval(() => { if (mj.grab) sendCmd({ cmd: 'grab_move', target_mm: mj.grab.target }); }, GRAB_REPEAT_MS);
        canvas.classList.add('grabbing-part');
        return;
      }
    } else if (hasMech) {
      const hit = pickSurface(e, true);
      if (hit && hit.part.motion.degrees) {
        tryHintDismissed = true;
        const m = hit.part.motion, ax = V3.norm(m.axis || [0,0,1]), pv = V3.add(m.pivot || [0,0,0], [0, 0, deskShift]);
        const planeOrig = V3.add(pv, V3.scale(ax, V3.dot(V3.sub(hit.hitWorld, pv), ax)));
        mech.auto = false; mech.vel = 0;
        mech.grab = { part: hit.part, hit, motion: m, planeOrig, axis: ax, prevAngle: angleInPlane(hit.hitWorld, planeOrig, ax), lastTime: performance.now(), smoothVel: 0 };
        canvas.classList.add('grabbing-part');
        return;
      }
      if (hit && slideLen(hit.part.motion)) {
        tryHintDismissed = true;
        mech.auto = false; mech.vel = 0;
        mech.grab = { part: hit.part, hit, slide: V3.norm(hit.part.motion.slide), length: slideLen(hit.part.motion), from: mech.t, lastTime: performance.now(), smoothVel: 0 };
        canvas.classList.add('grabbing-part');
        return;
      }
    } else {
      const hit = pickSurface(e, false);
      if (hit) {
        const body = sim.bodies.find(b => b.parts.includes(hit.part));
        if (body) {
          tryHintDismissed = true;
          sim.grab = { body, hit, localPt: Q.rot(Q.conj(body.quat), V3.sub(hit.hitWorld, body.pos)), target: [...hit.hitWorld], depth: hit.depth, forceN: 0 };
          canvas.classList.add('grabbing-part');
          return;
        }
      }
    }
  }
  drag = { x: e.clientX, y: e.clientY, shift: e.shiftKey || e.button === 2, moved: false };
});

canvas.addEventListener('pointermove', e => {
  if (pointers.has(e.pointerId)) {
    pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (pointers.size >= 2 && pinch) {
      const [a, b] = [...pointers.values()];
      const dist = Math.max(1, Math.hypot(b.x - a.x, b.y - a.y));
      const mid = [(a.x + b.x) / 2, (a.y + b.y) / 2];
      const maxD = Math.max(radius * 12, activeTab === 'build' ? bedSpan * 3.2 : 0);
      cam.goal = null;
      cam.dist = Math.max(radius * 0.35, Math.min(maxD, cam.dist * (pinch.dist / dist)));
      const dx = mid[0] - pinch.mid[0], dy = mid[1] - pinch.mid[1];
      const s = cam.dist * 0.002;
      cam.target[0] -= (-Math.sin(cam.yaw) * dx) * s;
      cam.target[1] -= (Math.cos(cam.yaw) * dx) * s;
      cam.target[2] += dy * s;
      pinch = { dist, mid };
      return;
    }
  }
  if (sketchDrag) {
    const r = canvas.getBoundingClientRect();
    if (Math.hypot(e.clientX - sketchDrag.x0, e.clientY - sketchDrag.y0) > 6) sketchDrag.drawn = true;
    if (sketchDrag.drawn && sketchPts.length < 220) {
      const pt = [e.clientX - r.left, e.clientY - r.top];
      const last = sketchPts[sketchPts.length - 1];
      if (!last || Math.hypot(pt[0] - last[0], pt[1] - last[1]) > 3) {
        sketchPts.push(pt);
        paintSketchSvg();
      }
    }
    return;
  }
  if (fw3dWaiting) {
    if (Math.hypot(e.clientX - fw3dWaiting.x, e.clientY - fw3dWaiting.y) <= PINCH_SLOP_PX) return;
    pressWaiting();
  }
  if (fw3dTouch && screenPart) {
    const hit = pickSurface(e);
    if (hit && hit.part.id === screenPart.id) {
      const pt = map3dScreenHit(hit);
      if (pt) {
        fwLive.touchX = pt.x; fwLive.touchY = pt.y;
        stepFirmwareLive({ touch: { x: pt.x, y: pt.y, down: 1 }, checkElectrical: false });
      }
    }
    return;
  }
  if (mj.grab) {
    mj.grab.target = grabTarget(e, mj.grab);
    sendCmd({ cmd: 'grab_move', target_mm: mj.grab.target });
    return;
  }
  if (mech.grab?.slide) {
    const g = mech.grab, { ro, rd } = pointerRay(e), along = alongLine(ro, rd, g.hit.hitWorld, g.slide);
    if (along !== null) {
      const raw = g.from + along / g.length, now = performance.now(), dtSec = Math.max(0.008, (now - g.lastTime) / 1000);
      const t = DATA.driver.loop ? ((raw % 1) + 1) % 1 : Math.max(0, Math.min(1, raw));
      g.smoothVel = g.smoothVel * 0.55 + ((t - mech.t) / dtSec) * 0.45;
      g.lastTime = now;
      mech.t = t;
      tick(mech.t, true);
    }
    return;
  }
  if (mech.grab) {
    const { ro, rd } = pointerRay(e);
    const pt = rayPlanePt(ro, rd, mech.grab.planeOrig, mech.grab.axis);
    if (pt) {
      const ang = angleInPlane(pt, mech.grab.planeOrig, mech.grab.axis);
      let dAng = ang - mech.grab.prevAngle;
      if (dAng > Math.PI) dAng -= 2*Math.PI; if (dAng < -Math.PI) dAng += 2*Math.PI;
      mech.grab.prevAngle = ang;
      const dtPhase = (dAng * 180 / Math.PI) / mech.grab.motion.degrees;
      const now = performance.now(), dtSec = Math.max(0.008, (now - mech.grab.lastTime) / 1000);
      mech.grab.lastTime = now;
      mech.grab.smoothVel = mech.grab.smoothVel * 0.55 + (dtPhase / dtSec) * 0.45;
      mech.t += dtPhase;
      if (DATA.driver.loop) mech.t = ((mech.t % 1) + 1) % 1;
      else mech.t = Math.max(0, Math.min(1, mech.t));
      tick(mech.t, true);
    }
    return;
  }
  if (sim.grab) {
    const { ro, rd, fwd } = pointerRay(e);
    const tgt = V3.add(ro, V3.scale(rd, sim.grab.depth / Math.max(0.15, V3.dot(rd, fwd))));
    tgt[2] = Math.max(1.0, tgt[2]);
    sim.grab.target = tgt;
    return;
  }
  if (drag) {
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 2) drag.moved = true;
    drag.x = e.clientX; drag.y = e.clientY;
    if (drag.shift) {
      const s = cam.dist * 0.002;
      cam.target[0] -= (-Math.sin(cam.yaw) * dx) * s;
      cam.target[1] -= (Math.cos(cam.yaw) * dx) * s;
      cam.target[2] += dy * s;
    } else {
      cam.yaw -= dx * 0.008;
      cam.pitch = Math.max(-1.5, Math.min(1.5, cam.pitch + dy * 0.008));
    }
    return;
  }
  if (activeTab === 'try' && !tryRotateMode) {
    const hit = pickSurface(e, true);
    mech.hoverId = hit ? hit.part.id : null;
    mech.hover = hit;
    canvas.classList.toggle('hover-part', Boolean(hit));
  } else endHover();
});
function endHover() {
  mech.hoverId = null; mech.hover = null;
  canvas.classList.remove('hover-part');
}
canvas.addEventListener('pointerleave', endHover);

function endPointer(e) {
  pointers.delete(e.pointerId);
  endHover();
  if (e.type === 'pointercancel') dropWaiting(); else pressWaiting();
  if (release3d()) return;
  if (sketchDrag) {
    const sd = sketchDrag; sketchDrag = null;
    if (sd.drawn && sketchPts.length > 2) {
      openNotePop(e, sd.hit, [...sketchPts]);
    } else if (sd.hit) {
      clearSketch();
      openNotePop(e, sd.hit);
    } else {
      clearSketch();
    }
    return;
  }
  if (pinch) {
    if (pointers.size < 2) pinch = null;
    drag = null;
    return;
  }
  if (drag && !drag.moved && activeTab === 'editor' && editorTool === 'select') {
    const hit = pickSurface(e);
    if (hit) { selectedPartId = hit.part.id; openParts.add(hit.part.id); renderDrawer(); }
  }
  drag = null;
  if (mj.grab) { sendCmd({ cmd: 'grab_end' }); dropGrab(); }
  if (mech.grab) {
    mech.vel = Math.max(-4.5, Math.min(4.5, mech.grab.smoothVel));
    mech.grab = null; canvas.classList.remove('grabbing-part');
  }
  if (sim.grab) { sim.grab = null; canvas.classList.remove('grabbing-part'); }
}
canvas.addEventListener('pointerup', endPointer);
canvas.addEventListener('pointercancel', endPointer);
canvas.addEventListener('wheel', e => {
  e.preventDefault(); cam.goal = null;
  cam.dist = Math.max(radius * 0.35, Math.min(Math.max(radius * 12, activeTab === 'build' ? bedSpan * 3 : 0), cam.dist * Math.exp(e.deltaY * 0.0012)));
}, { passive: false });

// Letters of every language stay. File systems allow 255 bytes for a name, and one character may take four.
const STEM_CHARS = 60;
function fileStem(title) {
  const clean = (title || '').normalize('NFC').replace(/[^\\p{L}\\p{M}\\p{N}_-]+/gu, '-');
  return [...clean].slice(0, STEM_CHARS).join('').replace(/^-+|-+$/g, '') || 't3-build';
}

// UI Builders -------------------------------------------------------------------------------
// The headline is yield / peak stress. The filtered value is a reference and never makes the verdict better.
function safetyStatus(st) {
  const sf = st.safetyFactor, target = st.targetSf || 2.0;
  if (sf >= target) return { cls: 'sf-pass', text: 'Estimated pass', color: '#4ade80' };
  if (st.straddlesTarget) return { cls: 'sf-warn', text: 'Review required', color: '#f59e0b' };
  // Below 1 the peak is beyond the assumed yield.
  return sf >= 1 ? { cls: 'sf-warn', text: 'Marginal', color: '#f59e0b' } : { cls: 'sf-bad', text: 'Likely weak', color: '#f87171' };
}
// Rounded down, so that 1.96 does not read as a passed 2.0.
const sfText = sf => (Math.floor(sf * 10 + 1e-6) / 10).toFixed(1);
function safetyHead(st) {
  const s = safetyStatus(st);
  return `<div class="sf-head"><span class="sf-num">Safety factor ${sfText(st.safetyFactor)}</span><span class="${s.cls}">${s.text}</span></div>`;
}
// Some stress is never 0%.
const percent = x => x >= 10 ? `${Math.round(x)}%` : x >= 0.1 ? `${x.toFixed(1)}%` : x > 0 ? '< 0.1%' : '0%';
const peakShare = st => st.peakPctStrength > 0 ? `${st.peakPctStrength}%` : percent(st.peak / Math.max(st.yieldMpa, 0.01) * 100);
function mpaScaleHtml(st) {
  const top = colorTop(st), share = percent(top / Math.max(st.yieldMpa, 0.01) * 100);
  const note = top < st.yieldMpa ? `Red = ${share} of yield, not failure` : 'Red is beyond the assumed yield';
  return `<div class="mpa-scale" id="mpa-scale"><span>0</span><span class="mpa-bar" style="background:${JET_CSS}"></span><span>≥ ${top.toFixed(2)} MPa</span><small>${esc(note)}</small></div>`;
}
function marginBar(sf) {
  const pct = Math.max(4, Math.min(96, (1.0 / Math.max(sf, 0.2)) * 100));
  return `<div class="margin-bar"><div class="margin-mark" style="left:${pct}%"></div></div>`;
}

const tabTip = document.getElementById('tab-tip');
let tabTipTimer = 0;
function hideTabTip() { clearTimeout(tabTipTimer); tabTip.classList.remove('open'); }
function showTabTip(btn, st) {
  tabTip.innerHTML = `
    ${safetyHead(st)}
    <div class="sf-sub"><span>${esc(st.label)}</span><span>Target ${(st.targetSf || 2.0).toFixed(1)}</span></div>
    <div class="margin-wrap">
      <div class="margin-labels"><span>Applied load (1×)</span><span>Yield capacity</span></div>
      ${marginBar(st.safetyFactor)}
    </div>
    <div class="kv"><span>Peak von Mises (${esc(peakShare(st))})</span><b>${st.peak} MPa</b></div>
    <div class="kv"><span>Filtered SF (reference)</span><b>${st.filteredSafetyFactor.toFixed(2)}×</b></div>
    <div class="kv"><span>Assumed yield (${esc(st.material)})</span><b>${st.yieldMpa} MPa</b></div>`;
  const box = tabTip.parentElement.getBoundingClientRect(), r = btn.getBoundingClientRect();
  tabTip.style.left = Math.max(8, Math.min(r.left - box.left, box.width - tabTip.offsetWidth - 8)) + 'px';
  tabTip.classList.add('open');
}
function bindTabTip(btn, st) {
  const soon = () => { clearTimeout(tabTipTimer); tabTipTimer = setTimeout(() => showTabTip(btn, st), 120); };
  btn.setAttribute('aria-describedby', 'tab-tip');
  btn.addEventListener('pointerenter', soon);
  btn.addEventListener('pointerleave', hideTabTip);
  btn.addEventListener('focus', () => { if (btn.matches(':focus-visible')) soon(); });
  btn.addEventListener('blur', hideTabTip);
  btn.addEventListener('click', hideTabTip);
}
document.addEventListener('keydown', e => {
  // The Escape that cancels a Japanese conversion must not close the note.
  if (e.isComposing || e.keyCode === 229) return;
  if (e.key === 'Escape') {
    hideTabTip();
    closeMenus()?.focus();
    // One step back at a time: first the open note, then the tool.
    if (document.getElementById('note-pop').classList.contains('open')) closeNotePop();
    else if (pins.open !== null) showPin(null);
    else if (editorTool === 'change' || editorTool === 'measure') { setAnnotateMode(false); renderDock(); }
  }
});
const MENUS = { 'plus-menu': 'btn-plus', 'view-menu': 'btn-reset-view', 'dl-menu': 'btn-dl-menu' };
function setMenu(id, open) {
  document.getElementById(id)?.classList.toggle('open', open);
  document.getElementById(MENUS[id])?.setAttribute('aria-expanded', String(open));
}
const menuOpen = id => Boolean(document.getElementById(id)?.classList.contains('open'));
// Returns the button of the menu that was open, for the keyboard focus.
function closeMenus() {
  const open = Object.keys(MENUS).filter(menuOpen);
  for (const id of open) setMenu(id, false);
  return document.getElementById(MENUS[open[0]]);
}
// Opens a menu under its button, inside the box that it is placed in.
function anchorMenu(menu, button) {
  const box = menu.offsetParent?.getBoundingClientRect();
  if (!box) return;
  const r = button.getBoundingClientRect();
  menu.style.right = 'auto';
  menu.style.left = Math.max(8, Math.min(r.left - box.left, box.width - menu.offsetWidth - 8)) + 'px';
  menu.style.top = r.bottom - box.top + 6 + 'px';
}

// + Smart Scenario Menu (P1.9)
function renderPlusMenu() {
  const menu = document.getElementById('plus-menu');
  if (!menu) return;
  const items = [
    ...(DATA.studies?.length ? [{ id: 'pm-study', title: `Inspect ${DATA.studies[0].label}`, desc: 'Review von Mises stress & weak points', fn: () => switchTab(DATA.studies[0].id) }] : []),
    { id: 'pm-try', title: hasMech ? 'Test mechanism in MuJoCo 4.2' : 'Drop & tilt test in MuJoCo 4.2', desc: 'Interactive 500 Hz physics on desk', fn: () => switchTab('try') },
    { id: 'pm-circuit', title: 'Simulate motor & power circuit', desc: 'Real ngspice 47 PWM & PCB power tree', fn: () => switchTab('circuit') },
    { id: 'pm-firmware', title: 'Flash & test live C / Rust firmware (HIL)', desc: `Interactive ${screenPart ? '3D touchscreen' : 'screen'}, buttons & ngspice check`, fn: () => switchTab('firmware') },
    { id: 'pm-pcb', title: 'Generate JLCPCB PCB & Enclosure', desc: 'Code → Gerbers, LCSC BOM, CPL & KiCad', fn: () => switchTab('pcb') },
    { id: 'pm-sculta', title: 'Model with a Sculta script', desc: 'Script editor, 4-view render, blueprint & converter', fn: () => switchTab('sculta') },
    { id: 'pm-build', ...(hasBed ? { title: 'Prepare 3D print & assembly plan', desc: 'Print bed plates, cutting-mat steps & downloads' } : { title: 'Prepare parts & assembly plan', desc: 'Assembly steps & downloads' }), fn: () => switchTab('build') },
    { id: 'pm-change', title: 'Pin or sketch a design change', desc: 'Click to pin a part or drag to draw', fn: () => { setAnnotateMode(true); renderDock(); } },
  ];
  menu.innerHTML = items.map(it => `<button class="plus-item" id="${it.id}"><b>${esc(it.title)}</b><span>${esc(it.desc)}</span></button>`).join('');
  for (const it of items) {
    document.getElementById(it.id)?.addEventListener('click', () => { setMenu('plus-menu', false); it.fn(); });
  }
}
document.getElementById('btn-plus')?.addEventListener('click', e => {
  e.stopPropagation();
  const show = !menuOpen('plus-menu');
  renderPlusMenu();
  closeMenus();
  setMenu('plus-menu', show);
  if (show) anchorMenu(document.getElementById('plus-menu'), e.currentTarget);
});

const TABS = {
  editor: ['Editor', '<path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z"/><path d="M12 12 4 7.5M12 12l8-4.5M12 12v9"/>'],
  try: ['Try it', '<path d="M18 11V6a2 2 0 0 0-4 0v4M14 10V4a2 2 0 0 0-4 0v6M10 10.5V6a2 2 0 0 0-4 0v8a6 6 0 0 0 12 0v-3a2 2 0 0 0-4 0"/>'],
  build: ['Build it', '<path d="M14.7 6.3a1 1 0 0 0 0 1.4l1.6 1.6a1 1 0 0 0 1.4 0l3.77-3.77a6 6 0 0 1-7.94 7.94l-6.91 6.91a2.12 2.12 0 0 1-3-3l6.91-6.91a6 6 0 0 1 7.94-7.94l-3.76 3.76Z"/>'],
  pcb: ['PCB', '<rect x="3.5" y="3.5" width="17" height="17" rx="2"/><rect x="9" y="9" width="6" height="6" rx="0.8"/><path d="M12 9V3.5M9 13H3.5M15 11h5.5M12 15v5.5"/>'],
  circuit: ['Circuit', '<path d="M13 2 3 14h9l-1 8 10-12h-9l1-8Z"/>'],
  firmware: ['Firmware', '<rect x="5" y="5" width="14" height="14" rx="2"/><path d="M9 9h6v6H9zM9 2v3M15 2v3M9 19v3M15 19v3M2 9h3M2 15h3M19 9h3M19 15h3"/>'],
  sculta: ['Sculta', '<path d="M12 3 21 19H3Z"/><path d="M12 3v11M12 14 3 19M12 14l9 5"/>'],
};
// Tools that most models do not need. They get a tab when the project has something for them or somebody opened them.
const EXTRA_TABS = ['pcb', 'circuit', 'firmware', 'sculta'];
const openedTabs = new Set(recall('open3dbuilds-tabs', []));
const hasFirmware = () => { const f = DATA.firmware || {}; return Boolean(f.compiled || f.flashed || (f.source && f.source !== 'starter')); };
function hasTabData(id) {
  if (id === 'pcb') return Boolean(DATA.pcbSpec);
  if (id === 'circuit') return Boolean(DATA.circuit?.lastSim || DATA.circuit?.netlist);
  if (id === 'firmware') return hasFirmware();
  return Boolean(DATA.sculta?.code || DATA.sculta?.tooLong);
}
function makeTab(id) {
  const st = (DATA.studies || []).find(s => s.id === id), b = document.createElement('button');
  b.className = 'navtab'; b.dataset.tab = id;
  b.title = st ? st.label : TABS[id][0];
  b.innerHTML = `${st ? `<span class="dot" style="background:${safetyStatus(st).color}"></span>` : `<svg viewBox="0 0 24 24">${TABS[id][1]}</svg>`}<span class="nt-label">${esc(b.title)}</span>`;
  b.addEventListener('click', () => switchTab(id));
  if (st) bindTabTip(b, st);
  return b;
}
function buildTabs() {
  const strip = document.getElementById('tabstrip');
  if (EXTRA_TABS.includes(activeTab) && !openedTabs.has(activeTab)) {
    openedTabs.add(activeTab);
    remember('open3dbuilds-tabs', [...openedTabs]);
  }
  const ids = ['editor', 'try', 'build', ...(DATA.studies || []).map(s => s.id), ...EXTRA_TABS.filter(id => openedTabs.has(id) || hasTabData(id))];
  // Tabs are only added, never made anew, so that the keyboard focus stays where it is.
  const have = new Map([...strip.children].map(b => [b.dataset.tab, b]));
  let next = null;
  for (const id of ids.reverse()) {
    const b = have.get(id) || strip.insertBefore(makeTab(id), next);
    b.classList.toggle('active', id === activeTab);
    if (id === activeTab) b.setAttribute('aria-current', 'page'); else b.removeAttribute('aria-current');
    next = b;
  }
  const on = strip.querySelector('.active'), left = on.offsetLeft - strip.offsetLeft, room = 34;
  if (left - room < strip.scrollLeft) strip.scrollLeft = left - room;
  else if (left + on.offsetWidth + room > strip.scrollLeft + strip.clientWidth) strip.scrollLeft = left + on.offsetWidth + room - strip.clientWidth;
  fadeTabs();
}
function fadeTabs() {
  const strip = document.getElementById('tabstrip');
  strip.classList.toggle('more-left', strip.scrollLeft > 4);
  strip.classList.toggle('more-right', strip.scrollLeft + strip.clientWidth < strip.scrollWidth - 4);
}
document.getElementById('tabstrip').addEventListener('scroll', fadeTabs, { passive: true });
new ResizeObserver(fadeTabs).observe(document.getElementById('tabstrip'));

// The bars at the bottom of Build it stack up on a phone and wrap differently for every step.
(function watchMobileBars() {
  const stage = document.getElementById('stage'), bars = [['--dock-h', 'dock-wrap'], ['--strip-h', 'mob-step-strip']];
  const watch = new ResizeObserver(() => { for (const [name, id] of bars) stage.style.setProperty(name, document.getElementById(id).offsetHeight + 'px'); });
  for (const [, id] of bars) watch.observe(document.getElementById(id));
})();

function activeStudy() {
  return (DATA.studies || []).find(s => s.id === activeTab) || null;
}

let buildSubTab = 'steps'; // 'steps' | 'parts'
let sheetCollapsed = false;

// What the check of the plates found per part. printers.py words it as "<part> · <hint>, <hint>".
// Hints without a part, like the one about several colors, are no reason to stop.
const RISKS = {
  flat: { find: /no flat first layer|无可靠首层/, support: true, one: 'has no flat side on the bed. Rotate the part flat or enable supports in your slicer.', many: 'have no flat side on the bed. Rotate the parts flat or enable supports in your slicer.', ja: 'はベッドに平らに付く面がありません。向きを変えるか、スライサーでサポートを付けてください。' },
  hang: { find: /hang free|悬空面/, support: true, one: 'has areas that hang in the air. Enable supports in your slicer.', many: 'have areas that hang in the air. Enable supports in your slicer.', ja: 'に宙に浮く面があります。スライサーでサポートを付けてください。' },
  small: { find: /small first layer|首层接触小/, support: false, one: 'touches the bed only in a small spot. Add a brim in your slicer.', many: 'touch the bed only in a small spot. Add a brim in your slicer.', ja: 'はベッドに付く面が小さめです。スライサーでブリムを付けてください。' },
};
const printRisks = (DATA.printWarnings || []).flatMap(w => {
  const p = printParts.filter(q => w.startsWith(q.label + ' · ')).sort((a, b) => b.label.length - a.label.length)[0];
  if (!p) return [];
  const hint = w.slice(p.label.length + 3), kinds = Object.keys(RISKS).filter(k => RISKS[k].find.test(hint));
  return (kinds.length ? kinds : [null]).map(kind => ({ part: p, kind, hint }));
});
const needSupports = [...new Set(printRisks.filter(r => RISKS[r.kind]?.support).map(r => r.part))];
const NAMED = 3;
const joinNames = (parts, ja = JAPANESE) => parts.map(p => p.label).join(ja ? '、' : ', ');
const someNames = (parts, ja = JAPANESE) => joinNames(parts.slice(0, NAMED), ja) + (parts.length > NAMED ? (ja ? ` ほか ${parts.length - NAMED} 点` : ` +${parts.length - NAMED} more`) : '');
const openRisks = new Set(); // the kinds whose parts are all listed
function riskNames(parts, kind) {
  const more = parts.length - NAMED, open = openRisks.has(kind);
  if (more <= 0) return `<b>${esc(joinNames(parts))}</b>`;
  return `<b>${esc(joinNames(open ? parts : parts.slice(0, NAMED)))}</b> <button type="button" class="more-parts" data-more="${kind}" aria-expanded="${open}">${open ? T('閉じる', 'Show less') : T(`ほか ${more} 点`, `+${more} more`)}</button>`;
}
function printWarnHtml() {
  if (!printRisks.length) return '';
  const lines = Object.entries(RISKS).map(([kind, say]) => {
    const parts = printRisks.filter(r => r.kind === kind).map(r => r.part);
    return parts.length ? `<li>${riskNames(parts, kind)}${T(say.ja, ` ${parts.length > 1 ? say.many : say.one}`)}</li>` : '';
  }).join('') + printRisks.filter(r => !r.kind).map(r => `<li><b>${esc(r.part.label)}</b>: ${esc(r.hint)}</li>`).join('');
  const n = new Set(printRisks.map(r => r.part)).size;
  return `<div class="print-warn" id="print-warn" role="note"><b>⚠ ${T(`印刷する前に ${n} 部品を確認してください`, `Check ${n} part${n > 1 ? 's' : ''} before you print`)}</b><ul>${lines}</ul></div>`;
}
document.getElementById('drawer').addEventListener('click', e => {
  const kind = e.target.closest('[data-more]')?.dataset.more;
  if (!kind) return;
  if (!openRisks.delete(kind)) openRisks.add(kind);
  document.getElementById('print-warn').outerHTML = printWarnHtml();
  document.querySelector(`[data-more="${kind}"]`).focus();
});
// The text of a step comes from the design and may promise what the check of the plates does not confirm.
const NO_SUPPORTS = new RegExp([
  '(without|no|zero|no need for|(not|don.?t|doesn.?t) (need|require|use)) (any )?supports?', 'support[- ]free', 'unsupported',
  'supports? ((is|are) not|isn.?t|aren.?t|not) (needed|required|necessary)',
  'サポート(材)?(は|が|を)?(なし|無し|不要|いら|要ら|必要ない|必要なし|必要ありません|付けず|使わず)',
].join('|'), 'i');
const wrongPromise = (step, text) => NO_SUPPORTS.test(text) ? needSupports.filter(p => inStep(step, p)) : [];
// A Japanese step stays Japanese, also in a model whose title and labels are English.
const isJa = text => JAPANESE || /[ぁ-ヿ]/.test(text);
const supportStep = (parts, text) => isJa(text) ? `${someNames(parts, true)}はサポートを付けて印刷してください` : `Enable supports for ${someNames(parts)}, then print the parts.`;
const printLabel = () => `${T('印刷', 'PRINT')} · ${Math.round(bedRun.t * 100)}%${needSupports.length ? T(' · ⚠ サポートが必要', ' · ⚠ SUPPORTS NEEDED') : ''}`;
const turns = p => Boolean(p.motion?.degrees || p.motion?.frames?.some(f => f[1]));
// A step that prints parts and does not put them anywhere yet.
const PRINTS = /\\bprint(s|ing)?\\b|印刷|プリント/i;
const PUTS = /\\b(add|insert|attach|mount|slide|press|push|snap|screw|bolt|glue|fit|drop|place|put|join|assemble|install|thread|clip)\\b|差し|差す|挿|はめ|嵌|取り付|組み|通す|通し|押し|貼|接着|ねじ|ネジ|載せ|乗せ|置|落とし|かぶせ|固定/i;
function stepAdvice(step) {
  const text = typeof step === 'string' ? step : (step?.text || step?.instruction || '');
  if (PRINTS.test(text) && !PUTS.test(text)) return T('反りや欠けがないか確かめてから次へ進みます。', 'Check the prints for warping or gaps before moving on.');
  return DATA.parts.some(p => step?.parts?.includes(p.id) && turns(p)) ? T('向きと、なめらかに回ることを確かめてから次へ進みます。', 'Check orientation & smooth rotation before moving on.')
    : T('はまり具合と位置を確かめてから次へ進みます。', 'Check part fit and alignment before moving on.');
}

function renderMobStepStrip() {
  const strip = document.getElementById('mob-step-strip');
  const stage = document.getElementById('stage');
  if (!strip || !stage) return;
  const show = activeTab === 'build';
  strip.classList.toggle('show', show);
  stage.classList.toggle('has-mob-step', show);
  if (!show) return;
  const stepList = buildSteps();
  const cur = stepList[activeBuildStep];
  const txt = typeof cur === 'string' ? cur : (cur?.text || cur?.instruction || '');
  const wrong = wrongPromise(cur, txt);
  const phaseLabel = buildMode === 'bed'
    ? printLabel()
    : `${T('手順', 'STEP')} ${activeBuildStep + 1} / ${stepList.length}`;
  strip.innerHTML = `
    <button id="ms-prev" aria-label="${T('前の手順', 'Previous step')}" ${activeBuildStep <= 0 ? 'disabled' : ''}>◀</button>
    <div class="ms-mid" id="ms-open" role="button" tabindex="0" title="${T('手順をすべて表示', 'Show the full step')}"><div class="ms-k">${phaseLabel}</div><div class="ms-v">${esc(wrong.length ? supportStep(wrong, txt) : txt)}</div></div>
    <button id="ms-next" aria-label="${T('次の手順', 'Next step')}" ${activeBuildStep >= stepList.length - 1 ? 'disabled' : ''}>▶</button>`;
  document.getElementById('ms-prev')?.addEventListener('click', () => setBuildStep(activeBuildStep - 1));
  document.getElementById('ms-next')?.addEventListener('click', () => setBuildStep(activeBuildStep + 1));
  const mid = document.getElementById('ms-open');
  mid.addEventListener('click', openStepSheet);
  mid.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); openStepSheet(); } });
}
// The strip cuts a long step off after two lines. The sheet shows all of it.
function openStepSheet() {
  drawerOpen = true; sheetCollapsed = false; buildSubTab = 'steps';
  document.getElementById('btn-drawer')?.classList.add('active');
  renderDrawer();
  const box = document.querySelector('#drawer .drawer-scroll'), card = box?.querySelector('.step-card.active');
  if (card) box.scrollTop += card.getBoundingClientRect().top - box.getBoundingClientRect().top - 6;
  setTimeout(followPanel, SHEET_MS, true);
}

function switchTab(id) {
  if ((activeTab === 'try' || activeTab === 'circuit') && id !== 'try' && id !== 'circuit') stopPhysics();
  activeTab = id;
  stopFirmwareTicks();
  resetHand();
  tools.say = null;
  bedRun.play = false; bedRun.t = 1;
  asmRun.scrub = null; asmRun.auto = false;
  moveInStart = performance.now();
  setAnnotateMode(false);
  // A model that is still pulled apart keeps the slider that puts it together again.
  if (explodeGoal !== null) { explodeAmt = explodeGoal; explodeGoal = null; }
  explodeOpen = explodeAmt > 0;
  sheetCollapsed = false;
  closeNotePop();
  closeMenus();
  buildTabs();

  // Top-right toolbar adapts per tab (Claude 3D Builds exact behavior)
  const tr = document.getElementById('stage-tr');
  if (id === 'try') {
    tr.innerHTML = (DATA.liveServer ? '<button class="icbtn" id="try-engine"></button><span class="sep"></span>' : '')
      + `<button class="icbtn" id="btn-try-resetview" title="Reset camera view">Reset view</button>`
      + `<button class="icbtn ${handOn?'active':''}" id="btn-try-hand" title="Show 3D hand on desk">✋ Hand</button>`
      + `<button class="icbtn ${tryRotateMode?'active':''}" id="btn-try-rot">↻ Rotate</button>`;
    document.getElementById('try-engine')?.addEventListener('click', () => {
      mj.want = !(mj.on || mj.connecting);
      if (mj.want) startPhysics(true); else stopPhysics();
    });
    renderEngineToggle();
    document.getElementById('btn-try-resetview').addEventListener('click', resetTryView);
    document.getElementById('btn-try-hand').addEventListener('click', e => {
      handOn = !handOn;
      e.currentTarget.classList.toggle('active', handOn);
    });
    document.getElementById('btn-try-rot').addEventListener('click', e => {
      tryRotateMode = !tryRotateMode;
      e.target.classList.toggle('active', tryRotateMode);
      showToast(tryRotateMode ? 'Orbit camera mode' : (tryIsMech() ? 'Drag parts directly to drive' : 'Drag parts to grab'));
    });
    drawerOpen = false;
  } else {
    const panel = ['pcb', 'circuit', 'firmware', 'sculta'].includes(id);
    drawerOpen = panel || Boolean(activeStudy()) || window.innerWidth >= WIDE_STAGE;
    tr.innerHTML = `
      <button class="icbtn" id="btn-reset-view" aria-expanded="false">Reset ▾</button><span class="sep"></span>
      <button class="icbtn ${shadeMode==='matte'?'active':''}" id="btn-shade-matte" title="Matte + Edges"><svg viewBox="0 0 24 24"><path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z"/><path d="M12 12 4 7.5M12 12l8-4.5M12 12v9"/></svg></button>
      <button class="icbtn ${shadeMode==='xray'?'active':''}" id="btn-shade-xray" title="X-Ray"><svg viewBox="0 0 24 24"><circle cx="12" cy="12" r="8"/><path d="M4.5 12h15M12 4.5v15"/></svg></button>
      <button class="icbtn ${shadeMode==='wire'?'active':''}" id="btn-shade-wire" title="Blueprint"><svg viewBox="0 0 24 24"><path d="M12 3 4 7.5v9L12 21l8-4.5v-9Z" stroke-dasharray="2.5 2"/></svg></button>
      <span class="sep"></span>
      <button class="icbtn ${drawerOpen?'active':''}" id="btn-drawer">${id==='build'?'Steps':activeStudy()?'Results':panel?'Panel':'Parts'}</button>`;
    bindTopRight();
  }
  setView('iso');
  renderDrawer();
  renderDock();
  renderMobStepStrip();
  frameAroundPanel();
  if (id === 'try' && mj.want) startPhysics();
}

function bindTopRight() {
  document.getElementById('btn-reset-view')?.addEventListener('click', e => {
    const show = !menuOpen('view-menu');
    closeMenus();
    setMenu('view-menu', show);
    if (show) anchorMenu(document.getElementById('view-menu'), e.currentTarget);
  });
  for (const m of ['matte', 'xray', 'wire']) {
    document.getElementById('btn-shade-' + m)?.addEventListener('click', () => {
      shadeMode = m;
      for (const k of ['matte', 'xray', 'wire']) document.getElementById('btn-shade-' + k)?.classList.toggle('active', k === m);
    });
  }
  document.getElementById('btn-drawer')?.addEventListener('click', e => {
    drawerOpen = !drawerOpen;
    sheetCollapsed = false;
    e.currentTarget.classList.toggle('active', drawerOpen);
    hideDrawer(!drawerOpen);
    document.getElementById('drawer').classList.remove('sheet-collapsed');
    setTimeout(followPanel, SHEET_MS, true);
  });
}
document.querySelectorAll('#view-menu [data-view]').forEach(b => b.addEventListener('click', () => {
  setView(b.dataset.view);
  setMenu('view-menu', false);
}));

const SHEET_MS = 220; // a little longer than the transition of .drawer
function wireSheetHandle(el) {
  const h = document.createElement('button');
  h.type = 'button'; h.className = 'sheet-handle';
  h.setAttribute('aria-label', 'Toggle sheet height');
  h.addEventListener('click', () => {
    sheetCollapsed = !sheetCollapsed;
    el.classList.toggle('sheet-collapsed', sheetCollapsed);
    setTimeout(followPanel, SHEET_MS, true);
  });
  el.prepend(h);
  el.classList.toggle('sheet-collapsed', sheetCollapsed);
}

// A hidden drawer only fades out, so without `inert` the Tab key would still enter it.
function hideDrawer(hidden) {
  const el = document.getElementById('drawer');
  el.classList.toggle('hidden', hidden);
  el.inert = hidden;
}
function renderDrawer() {
  const el = document.getElementById('drawer');
  hideDrawer(!drawerOpen || activeTab === 'try');
  el.classList.toggle('tall', ['pcb', 'circuit', 'firmware', 'sculta'].includes(activeTab));
  for (const k of ['pcb', 'circuit', 'firmware', 'sculta']) el.classList.toggle('wide-' + k, activeTab === k);
  if (activeTab === 'try') return;

  if (activeTab === 'pcb') { renderPcbPanel(el); wireSheetHandle(el); return; }
  if (activeTab === 'circuit') { renderCircuitPanel(el); wireSheetHandle(el); return; }
  if (activeTab === 'firmware') { renderFirmwarePanel(el); wireSheetHandle(el); return; }
  if (activeTab === 'sculta') { renderScultaPanel(el); wireSheetHandle(el); return; }
  const st = activeStudy();
  if (st) {
    const s = safetyStatus(st), target = (st.targetSf || 2.0).toFixed(1);
    el.innerHTML = `
      <div class="drawer-scroll">
        <div class="sf-banner ${s.cls}">
          ${safetyHead(st)}
          <div class="sf-sub"><span>${esc(st.partLabel || st.partId)} · ${Math.hypot(...st.force).toFixed(1)} N</span><span>Target ${target}×</span></div>
          ${st.straddlesTarget ? `<div class="sf-note">Only the filtered value (${st.filteredSafetyFactor.toFixed(2)}×) reaches ${target}×. The peak does not. Inspect the peak corner before printing.</div>` : ''}
        </div>
        <div class="sf-grid">
          <div class="sf-metric"><span>Peak von Mises</span><b>${st.peak} MPa</b><small>${esc(peakShare(st))} of yield · SF ${st.safetyFactor.toFixed(2)}×</small></div>
          <div class="sf-metric"><span>Filtered (reference)</span><b>${st.filteredStress} MPa</b><small>p95 or 72% of peak · SF ${st.filteredSafetyFactor.toFixed(2)}×</small></div>
        </div>
        <div class="margin-wrap">
          <div class="margin-labels"><span>Peak at this load</span><span>Estimated yield</span></div>
          <div class="margin-vals"><span>${esc(peakShare(st))}</span><span>${st.yieldMpa} MPa</span></div>
          ${marginBar(st.safetyFactor)}
        </div>
        <button class="action-btn" id="btn-find-weak">Find weak point</button>
        <div class="toggle-row">
          <span>Exaggerate bending <span style="color:var(--c-muted);font-family:monospace">×${Number(bendFactor(st).toFixed(1))}</span></span>
          <button class="switch ${exaggerateBending?'on':''}" id="sw-bend"></button>
        </div>
        <details class="details-fold">
          <summary>Analysis details &amp; assumptions</summary>
          <div class="details-box" style="margin-top:6px;padding-top:6px">
            <div class="kv"><span>Part</span><b>${esc(st.partLabel || st.partId)}</b></div>
            <div class="kv"><span>Fixed / Loaded</span><b>${esc(st.fixedFace || 'clamp')} / ${esc(st.loadedFace || 'load')}</b></div>
            <div class="kv"><span>Peak / Surface peak</span><b>${st.peak} / ${st.surfacePeak ?? st.peak} MPa</b></div>
            <div class="kv"><span>95th percentile</span><b>${st.p95} MPa</b></div>
            <div class="kv"><span>Max deflection</span><b>${st.displacement} mm</b></div>
            <div class="kv"><span>Material (${esc(st.material)})</span><b>E=${st.young} MPa · Yield≈${st.yieldMpa}</b></div>
            <div class="kv"><span>Mesh</span><b>${st.elements} quad tets</b></div>
          </div>
          <div class="caption">Linear static isotropic FEA estimate; 3D-printed layer anisotropy and stress concentrations require physical testing.</div>
        </details>
      </div>`;
    wireSheetHandle(el);
    document.getElementById('btn-find-weak').addEventListener('click', () => {
      flyTo(st.peakPt, radius * 1.15 * Math.max(1, Math.min(1.8, canvas.clientHeight / Math.max(1, canvas.clientWidth))));
      showToast(`Peak ${st.peak} MPa (${peakShare(st)} of ${st.yieldMpa} MPa yield · SF ${st.safetyFactor.toFixed(2)}×)`);
    });
    document.getElementById('sw-bend').addEventListener('click', e => {
      exaggerateBending = !exaggerateBending;
      e.currentTarget.classList.toggle('on', exaggerateBending);
    });
    return;
  }

  if (activeTab === 'build') {
    const stepList = buildSteps();
    const hasOfflineKit = !DATA.liveServer && Boolean(document.getElementById('archive'));
    // Offline only the kit can be saved, so it comes before what needs the Studio.
    const isKit = d => hasOfflineKit && d.path === 'kit.zip', all = DATA.downloads || [];
    const dls = [...all.filter(isKit), ...all.filter(d => !isKit(d))];
    const cutFilesHtml = id => `<span class="cut-files">${all.filter(d => d.part === id).map(d => DATA.liveServer
      ? `<a href="${esc(d.url)}" download title="${esc(d.desc)}" aria-label="${esc(d.label)}">${esc(d.format)}</a>` : `<i title="${esc(d.label)}">${esc(d.format)}</i>`).join('')}</span>`;
    const dlMenuItems = dls.length
      ? dls.map((d, i) => {
          if (d.group === 'cut') {
            if (dls.findIndex(q => q.part === d.part) !== i) return '';
            const name = esc(cutParts.find(p => p.id === d.part)?.label || d.part);
            return `<div class="dl-item cut"><b title="${name}">${name}</b>${cutFilesHtml(d.part)}</div>`;
          }
          const href = d.url || `/download/${d.path}`;
          // A simulation or preflight can also finish after this page was loaded.
          const warning = d.group !== 'pcb' ? '' : circuitFailed() ? d.circuitWarning
            : d.blocked ? d.label : pcbPack()?.packReady === false ? d.preflightWarning : '';
          const label = esc(warning || d.label);
          const desc = d.group === 'pcb' && typeof circuitShorted === 'function' && circuitShorted()
            ? (d.shortDesc || SHORTED()) : (d.normalDesc || d.desc || '');
          const style = warning ? 'blocked' : i === 0 || d.primary ? 'primary' : '';
          const dlAttr = d.group === 'pcb'
            ? ` download="${circuitFailed() ? 'INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip' : 'jlcpcb_order_pack.zip'}"`
            : ' download';
          if (DATA.liveServer) {
            return `<a class="dl-item ${style}" href="${esc(href)}"${dlAttr}><b>${label}</b><span>${esc(desc)}</span></a>`;
          }
          if (isKit(d)) {
            return `<button type="button" class="dl-item primary" id="dl-offline-kit"><b>${esc(d.label)}</b><span>${esc(d.desc || '')}</span></button>`;
          }
          return `<div class="dl-item disabled ${warning ? 'blocked' : ''}"><b>${label}</b><span>${esc(desc || 'Open in Studio to download')}</span></div>`;
        }).join('') + (DATA.liveServer
          ? ''
          : hasOfflineKit
            ? `<div class="caption" style="padding:4px 8px;margin:0">${T('Complete Kit (ZIP) はオフラインでもそのまま保存できます。個別ファイルは <code>t3build studio</code> で開いてください。', 'Complete Kit (ZIP) downloads directly offline. Run <code>t3build studio</code> for individual files.')}</div>`
            : '<div class="caption" style="padding:4px 8px;margin:0">Run <code>t3build studio</code> to enable direct file downloads.</div>')
      : `<div class="caption" style="padding:6px 8px;margin:0">Build once (<code>t3build build</code>) to generate ${hasBed ? '3MF' : 'DXF'}, STEP &amp; kit files.</div>`;

    const groupedBuy = new Map();
    for (const p of DATA.parts.filter(x => x.process === 'buy')) {
      const mat = p.material && !/^(PLA|PETG|TPU|ABS|ASA|Nylon|Resin)$/i.test(p.material) ? p.material : '';
      const key = `${(p.label || p.id || '').trim().toLowerCase()}|${mat.toLowerCase()}`;
      const prev = groupedBuy.get(key);
      if (prev) prev.count += 1;
      else groupedBuy.set(key, { label: mat && !(p.label || '').toLowerCase().includes(mat.toLowerCase()) ? `${p.label} (${mat})` : p.label, rawLabel: (p.label || '').trim().toLowerCase(), count: 1 });
    }
    const buyLabels = new Set([...groupedBuy.values()].map(g => g.rawLabel));
    const supplyItems = (DATA.supplies || [])
      .map(s => typeof s === 'string' ? { label: s.trim(), qty: '' } : { label: String(s.label || s.name || s).trim(), qty: s.qty != null ? String(s.qty) : '' })
      .filter(s => s.label && !buyLabels.has(s.label.toLowerCase()));
    const buyItems = [
      ...[...groupedBuy.values()].map(g => ({ label: g.label, qty: `×${g.count}` })),
      ...supplyItems.map(s => ({ label: s.label, qty: s.qty })),
    ];
    const shopHtml = `<div class="shop-box"><h4>Shopping list</h4>${
      buyItems.length
        ? buyItems.map(b => `<div class="kv"><span>${esc(b.label)}</span>${b.qty ? `<b>${esc(b.qty)}</b>` : ''}</div>`).join('')
        : `<div class="caption" style="margin:0">No purchased hardware declared${cutParts.length ? '' : ' — 100% 3D printed parts'}.</div>`
    }</div>`;

    const partsInvHtml = printParts.map(p => {
      const stepIdx = stepList.findIndex(s => inStep(s, p));
      return `<div class="part-row" data-jump-step="${stepIdx}" style="margin-bottom:3px">
        <span class="swatch" style="background:${p.color}"></span>
        <span class="pname">${esc(p.label)}</span>
        <span class="pmat">P${p.bed || 1} · ${p.mass_g}g</span>
      </div>`;
    }).join('') + cutParts.map(p => `<div class="part-row" data-jump-step="${stepList.findIndex(s => inStep(s, p))}" style="margin-bottom:3px">
        <span class="swatch" style="background:${p.color}"></span>
        <span class="pname">${esc(p.label)}</span>
        ${all.some(d => d.part === p.id) ? cutFilesHtml(p.id) : `<span class="pmat">${p.mass_g}g</span>`}
      </div>`).join('');
    const phase = (id, on, kind, value) => `
          <button class="phase-card ${on ? 'active' : ''}" data-phase="${id}">
            <div class="ph-k">${kind}</div>
            <div class="ph-v">${value}</div>
          </button>`;
    const plates = count(plateCount, 'plate', 'プレート'), alsoCut = cutParts.length ? ` + ${cutCount()}` : '';
    const makePhase = hasBed ? phase('bed', buildMode === 'bed', T('工程 1 · 印刷', 'Phase 1 · Print'), `${count(printParts.length, 'part', '部品')} (${plates})${alsoCut}`)
      : cutParts.length ? phase('cut', buildSubTab === 'parts', T('工程 1 · レーザー / CNC 切断', 'Phase 1 · Laser / CNC cut'), cutCount()) : '';
    const made = hasBed ? `${esc(DATA.machine.name)} · ${count(printParts.length, 'part', '部品')} · ${plates}${alsoCut}`
      : cutParts.length ? `${T('レーザー / CNC 切断', 'Laser / CNC cut')} · ${cutCount()}` : count(DATA.parts.filter(p => !p.layer).length, 'part', '部品');

    const stepsBody = stepList.map((s, i) => {
      const txt = typeof s === 'string' ? s : (s.text || s.instruction || '');
      const ids = s?.parts || [];
      const partNames = ids.length ? DATA.parts.filter(p => ids.includes(p.id)).map(p => p.label) : [];
      const checkTip = activeBuildStep === i && partNames.length
        ? `<div class="step-tip"><b>${T('使う部品', 'Pick up')} (${partNames.length}):</b> ${esc(partNames.join(T('、', ', ')))}${T('。', '. ')}${esc(stepAdvice(s))}</div>`
        : '';
      const wrong = wrongPromise(s, txt);
      const fixTip = wrong.length ? `<div class="step-tip warn">⚠ ${isJa(txt) ? `${esc(someNames(wrong, true))}はサポートが必要です（この手順の文とは違います）。` : `${esc(someNames(wrong))}: supports are needed, although this step says otherwise.`}</div>` : '';
      return `
        <div class="step-card ${activeBuildStep===i?'active':''}" data-step="${i}">
          <div class="step-num">${i+1}</div>
          <div class="step-body"><div class="step-txt">${esc(txt)}</div>${fixTip}${checkTip}</div>
        </div>`;
    }).join('');

    el.innerHTML = `
      <div class="drawer-scroll">
        ${printWarnHtml()}
        <div class="build-head">
          <div>
            <div class="build-title">${esc(DATA.title)}</div>
            <div class="build-meta">${made}</div>
          </div>
          <div class="dl-wrap">
            <button class="dl-trigger" id="btn-dl-menu" type="button" aria-expanded="false">${T('ダウンロード', 'Download')} ▾</button>
            <div class="dl-menu" id="dl-menu">${dlMenuItems}</div>
          </div>
        </div>
        <div class="phase-cards">${makePhase}${phase('assembly', buildMode === 'assembly' && (hasBed || !makePhase || buildSubTab === 'steps'),
          makePhase ? T('工程 2 · 組み立て', 'Phase 2 · Assemble') : T('組み立て', 'Assemble'), `${T('組み立てる', 'Put together')} (${count(stepList.length, 'step', '手順')})`)}
        </div>
        <div class="build-subtabs" role="tablist">
          <button data-bsub="steps" class="${buildSubTab==='steps'?'on':''}">${T('手順', 'Steps')} (${stepList.length})</button>
          <button data-bsub="parts" class="${buildSubTab==='parts'?'on':''}">${T('部品', 'Parts')} (${printParts.length + cutParts.length})</button>
        </div>
        ${buildSubTab === 'steps' ? stepsBody + quickStripHtml() : partsInvHtml + shopHtml}
      </div>${DATA.liveServer ? SAY_BOX : ''}`;
    wireSheetHandle(el);
    bindQuickStrip();
    document.getElementById('btn-dl-menu')?.addEventListener('click', e => {
      e.stopPropagation();
      // In the sheet of a phone the list opens below the button and pushes the rest down.
      const menu = document.getElementById('dl-menu'), show = !menuOpen('dl-menu');
      setMenu('dl-menu', show);
      if (!show) return;
      if (canvas.clientWidth <= 560) e.currentTarget.scrollIntoView({ block: 'start' }); else menu.scrollIntoView({ block: 'nearest' });
    });
    document.getElementById('dl-offline-kit')?.addEventListener('click', () => {
      const elArch = document.getElementById('archive');
      if (!elArch) return;
      try {
        const bin = atob(elArch.textContent.trim());
        const bytes = new Uint8Array(bin.length);
        for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
        const blob = new Blob([bytes], { type: 'application/zip' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        const safe = fileStem(DATA.title);
        a.href = url; a.download = `${safe}-${DATA.version || 'kit'}.zip`;
        document.body.appendChild(a); a.click(); a.remove();
        setTimeout(() => URL.revokeObjectURL(url), 4000);
        setMenu('dl-menu', false);
      } catch {
        showToast(T('ZIP の展開に失敗しました', 'Could not unpack embedded kit.zip'));
      }
    });
    el.querySelectorAll('[data-phase]').forEach(b => b.addEventListener('click', () => {
      const next = b.dataset.phase;
      // Without a print bed there is one view of the model, so the cards only choose between the lists.
      if (!hasBed) { buildSubTab = next === 'cut' ? 'parts' : 'steps'; renderDrawer(); return; }
      if (buildMode !== next) {
        buildMode = next; bedRun.play = false; asmRun.scrub = null; moveInStart = performance.now();
        setView('iso'); renderDrawer(); renderDock(); renderMobStepStrip();
      }
    }));
    el.querySelectorAll('[data-bsub]').forEach(b => b.addEventListener('click', () => {
      buildSubTab = b.dataset.bsub; renderDrawer();
    }));
    el.querySelectorAll('.step-card').forEach(c => c.addEventListener('click', () => {
      if (buildMode !== 'assembly') { buildMode = 'assembly'; setView('iso'); }
      setBuildStep(Number(c.dataset.step));
    }));
    el.querySelectorAll('[data-jump-step]').forEach(r => r.addEventListener('click', e => {
      if (e.target.closest('.cut-files')) return;
      const idx = Number(r.dataset.jumpStep);
      if (idx >= 0) { buildMode = 'assembly'; buildSubTab = 'steps'; setView('iso'); setBuildStep(idx); }
    }));
    return;
  }

  // Editor -> Parts tree + Weight / Size + Joints
  const totalMass = DATA.parts.reduce((s, p) => s + (p.process === 'reference' ? 0 : p.mass_g), 0);
  const partsHtml = DATA.parts.map(p => {
    const isOpen = openParts.has(p.id);
    const ops = (p.ops && p.ops.length)
      ? p.ops.map((o, idx) => `<div class="op-row"><span>${idx+1} ${esc(o.op)}</span><span>${esc(p.material)}</span></div>`).join('')
      : `<div class="op-row"><span>1 Solid body</span><span>${p.mass_g} g</span></div>`;
    return `
      <div class="part-item ${isOpen?'open':''} ${p.layer && !layerOn[p.layer] ? 'off' : ''}" data-pid="${p.id}">
        <div class="part-row ${selectedPartId===p.id?'selected':''}">
          <span style="color:var(--c-muted);font-size:10px">${isOpen?'▾':'▸'}</span>
          <span class="swatch" style="background:${p.color}"></span>
          <span class="pname">${esc(p.label)}</span>
          <span class="pmat">${esc(p.material)}</span>
        </div>
        <div class="ops-list">${ops}</div>
      </div>`;
  }).join('');

  const jointsHtml = hasMech ? `
    <div class="joint-box">
      <div class="kv"><span>Joints 1</span><b>${esc(DATA.driver.label || 'Drive')}</b></div>
      <div class="joint-row">
        <input id="ed-joint-sl" type="range" min="0" max="1000" aria-label="${esc(DATA.driver.label || 'Drive')}" value="${Math.round(mech.t*1000)}">
        <span class="joint-num" id="ed-joint-val">${Math.round(mech.t*(DATA.driver.span||360))}${DATA.driver.unit||'°'}</span>
      </div>
    </div>` : '';

  const present = LAYERS.map(([k, name]) => [k, name, DATA.parts.filter(p => p.layer === k).length]).filter(l => l[2]);
  const layersHtml = present.length ? `
    <div class="layers-box" id="layers-box">
      ${present.map(([k, name, n]) => `
        <div class="toggle-row">
          <span class="lname">${name}<span class="lcount">${n}</span></span>
          <button class="switch ${layerOn[k]?'on':''}" role="switch" aria-checked="${layerOn[k]}" aria-label="${name}" data-layer="${k}"></button>
        </div>`).join('')}
    </div>` : '';

  el.innerHTML = `
    <div class="drawer-scroll">${layersHtml}${partsHtml}</div>
    <div class="drawer-foot">
      <div class="kv"><span>Total weight</span><b>About ${Math.round(totalMass)} g</b></div>
      <div class="kv"><span>Overall size</span><b>${DATA.size.map(x=>Math.round(x)).join(' × ')} mm</b></div>
      <div class="kv"><span>Units</span><b>Metric (mm)</b></div>
      ${jointsHtml}
    </div>`;
  wireSheetHandle(el);

  el.querySelectorAll('[data-layer]').forEach(sw => sw.addEventListener('click', () => {
    const k = sw.dataset.layer;
    layerOn[k] = !layerOn[k];
    sw.classList.toggle('on', layerOn[k]);
    sw.setAttribute('aria-checked', String(layerOn[k]));
    for (const p of DATA.parts) if (p.layer === k) el.querySelector(`.part-item[data-pid="${p.id}"]`).classList.toggle('off', !layerOn[k]);
  }));
  el.querySelectorAll('.part-item').forEach(item => {
    item.querySelector('.part-row').addEventListener('click', () => {
      const pid = item.dataset.pid;
      selectedPartId = pid;
      if (openParts.has(pid)) openParts.delete(pid); else openParts.add(pid);
      renderDrawer();
    });
  });
  document.getElementById('ed-joint-sl')?.addEventListener('input', e => {
    mech.auto = false; mech.vel = 0;
    mech.t = Number(e.target.value) / 1000;
    document.getElementById('ed-joint-val').textContent = Math.round(mech.t * (DATA.driver.span||360)) + (DATA.driver.unit||'°');
  });
}

function bindChange(message, after = () => {}) {
  document.getElementById('dock-change').addEventListener('click', () => {
    const next = editorTool !== 'change';
    setAnnotateMode(next);
    if (next) showToast(message);
    after();
  });
}

function renderTryDock(wrap) {
  const isMech = tryIsMech(), on = mj.on;
  const canDrop = !isMech || (on && mj.info.freeBase);
  const kind = shownDrive(), follows = DATA.parts.some(p => p.motion?.degrees);
  const stats = !isMech ? null
    : kind === 'tilt' ? [['Angle', 'try-c1'], ...(on ? [['Grab', 'try-f']] : [])]
    : kind === 'slide' ? [['Travel', 'try-c1'], ...(follows ? [['Driven', 'try-c2']] : []), ['Speed', 'try-rpm'], ...(on ? [['Force', 'try-torque'], ['Grab', 'try-f']] : [])]
    : [['Drive', 'try-c1'], ['Driven', 'try-c2'], ['Speed', 'try-rpm'], ...(on ? [['Torque', 'try-torque'], ['Grab', 'try-f']] : [])];
  const free = [['Grab', 'try-f'], ['Tilt', 'try-tilt'], [on ? 'Contact' : 'Impact', 'try-imp']];
  const tilt = on ? Math.round(mj.state.gravityTilt || 0) : sim.tiltDeg;
  const btn = (id, label) => `<button class="dock-btn" id="${id}">${label}</button>`;
  wrap.innerHTML = `
    <div class="try-hud">
      <div class="try-stats">${(stats || free).map(([label, id]) => `<span>${ui(label)}<b id="${id}">–</b></span>`).join('')}</div>
      <div class="try-actions">
        ${isMech ? btn('try-auto', ui('Auto')) : ''}
        ${btn('try-flick', ui('Flick'))}
        ${canDrop ? btn('try-drop', ui('Drop')) : ''}
        ${on ? btn('try-pause', ui('Pause')) : ''}
        ${btn('try-restart', ui('Restart'))}
        ${on || !isMech ? `<label class="try-tilt">${ui('Gravity')}<input id="try-gravity" type="range" min="-40" max="40" step="1" value="${tilt}"><output id="try-gravity-val">${tilt}°</output></label>` : ''}
        ${isMech ? `<button class="dock-btn" id="try-snd" title="Toggle click sound">${soundOn?'🔊':'🔇'}</button>` : ''}
        <button class="dock-btn cta" id="dock-change">Change</button>
      </div>
    </div>`;
  const click = (id, fn) => document.getElementById(id)?.addEventListener('click', fn);
  const setTilt = deg => {
    const slider = document.getElementById('try-gravity');
    if (!slider) return;
    slider.value = deg; document.getElementById('try-gravity-val').textContent = `${deg}°`;
    if (mj.on) sendCmd({ cmd: 'tilt', degrees: deg }); else sim.tiltDeg = deg;
  };
  document.getElementById('try-gravity')?.addEventListener('input', e => setTilt(Number(e.target.value)));
  click('try-auto', () => {
    tryHintDismissed = true;
    if (mj.on) return sendCmd({ cmd: 'drive', value: !mj.state.driving });
    mech.auto = !mech.auto; if (mech.auto) mech.vel = 0;
  });
  click('try-flick', () => {
    tryHintDismissed = true;
    mech.flickAt = performance.now();
    if (mj.on) return sendCmd({ cmd: 'flick', dir: 1 });
    if (hasMech) {
      mech.auto = false;
      const wDeg = DATA.driver.spin?.omega ? DATA.driver.spin.omega * 180 / Math.PI : 420;
      // A drive with two ends goes to the far one: a drawer opens or closes.
      if (!DATA.driver.loop) mech.dir = mech.t > 0.5 ? -1 : 1;
      mech.vel = (driveKind === 'spin' ? wDeg / Math.max(driveSpan, 1) : 2.2) * mech.dir;
    } else for (const b of sim.bodies) { b.vel[0]+=360; b.vel[2]+=220; b.ang[1]+=4.5; }
  });
  click('try-drop', () => { tryHintDismissed = true; if (mj.on) sendCmd({ cmd: 'drop', height: 45 }); else initLiveBodies(45); });
  click('try-pause', () => sendCmd({ cmd: 'pause', value: !mj.state.paused }));
  click('try-restart', () => {
    if (mj.on) sendCmd({ cmd: 'reset' });
    else if (hasMech) { mech.t = 0; mech.vel = 0; mech.auto = false; }
    else initLiveBodies(4);
    setTilt(0);
  });
  click('try-snd', e => { soundOn = !soundOn; e.currentTarget.textContent = soundOn ? '🔊' : '🔇'; });
  bindChange(T('直したい部品をタップ', 'Click any part on the model to pin a note'));
}

function setBuildStep(i) {
  activeBuildStep = Math.max(0, Math.min(buildSteps().length - 1, i));
  asmRun.scrub = null;
  moveInStart = performance.now();
  renderDrawer(); renderDock(); renderMobStepStrip();
}
function renderBuildDock(wrap) {
  const nSteps = buildSteps().length, bed = buildMode === 'bed';
  const note = '<span class="illus" title="Illustrative preview — not slicer toolpath or print time">Illustration</span>';
  const segsHtml = Array.from({ length: nSteps }, (_, idx) =>
    `<button class="asm-seg ${idx < activeBuildStep ? 'done' : ''}" data-seg="${idx}" aria-label="Jump to step ${idx+1}"><span class="asm-fill" style="width:${idx < activeBuildStep ? 100 : idx === activeBuildStep ? 100 : 0}%"></span></button>`
  ).join('');
  wrap.innerHTML = `
    <div class="dock-sub open">
      ${bed ? `
        <button class="dock-btn" id="b-play" style="min-width:58px"></button>
        <input id="b-slider" type="range" min="0" max="100" step="0.5" aria-label="Print progress">
        <span id="b-pct" style="font-family:monospace;min-width:36px;text-align:right"></span>
        <button class="dock-btn" id="b-top" title="Top-down bed view">Top</button>`
      : `<button class="dock-btn" id="b-replay">Replay step</button>
         <input id="b-asm-scrub" type="range" min="0" max="100" value="${Math.round(moveIn()*100)}" style="width:92px" aria-label="Scrub step insertion">
         <div class="asm-segs">${segsHtml}</div>`}
      ${note}
    </div>
    <div class="dock">
      ${hasBed ? `<span class="seg" role="group" aria-label="Build view">
        <button data-build="bed" class="${bed?'on':''}" aria-pressed="${bed}">Print bed</button>
        <button data-build="assembly" class="${bed?'':'on'}" aria-pressed="${!bed}">Assembly</button>
      </span>` : ''}
      <span class="dock-count" style="font-size:12px;color:var(--c-muted);padding:0 4px 0 8px;white-space:nowrap">${bed ? count(plateCount, 'plate', 'プレート') : T(`手順 ${activeBuildStep+1} / ${nSteps}`, `Step ${activeBuildStep+1} of ${nSteps}`)}</span>
      <button class="dock-btn" id="b-prev" aria-label="Previous step" ${activeBuildStep <= 0 ? 'disabled' : ''}>◀</button>
      <button class="dock-btn" id="b-next" aria-label="Next step" ${activeBuildStep >= nSteps - 1 ? 'disabled' : ''}>▶</button>
      <button class="dock-btn cta" id="dock-change">Change</button>
    </div>`;
  wrap.querySelectorAll('[data-build]').forEach(b => b.addEventListener('click', () => {
    if (buildMode === b.dataset.build) return;
    buildMode = b.dataset.build;
    bedRun.play = false; asmRun.scrub = null; moveInStart = performance.now();
    setView('iso'); renderDrawer(); renderDock(); renderMobStepStrip();
  }));
  document.getElementById('b-play')?.addEventListener('click', () => {
    if (!bedRun.play && bedRun.t >= 1) bedRun.t = 0;
    bedRun.play = !bedRun.play;
    updatePrintRow();
  });
  document.getElementById('b-slider')?.addEventListener('input', e => {
    bedRun.play = false; bedRun.t = Number(e.target.value) / 100;
    updatePrintRow();
  });
  document.getElementById('b-top')?.addEventListener('click', () => setView('top'));
  document.getElementById('b-replay')?.addEventListener('click', () => { asmRun.scrub = null; moveInStart = performance.now(); });
  document.getElementById('b-asm-scrub')?.addEventListener('input', e => { asmRun.scrub = Number(e.target.value) / 100; });
  wrap.querySelectorAll('[data-seg]').forEach(s => s.addEventListener('click', () => setBuildStep(Number(s.dataset.seg))));
  document.getElementById('b-prev').addEventListener('click', () => setBuildStep(activeBuildStep - 1));
  document.getElementById('b-next').addEventListener('click', () => setBuildStep(activeBuildStep + 1));
  bindChange(T('直したい部品をタップ', 'Click any part on the model to pin a note'));
  updatePrintRow();
}
function updatePrintRow() {
  const play = document.getElementById('b-play');
  if (!play) return;
  play.textContent = bedRun.play ? 'Pause' : 'Play';
  document.getElementById('b-slider').value = bedRun.t * 100;
  document.getElementById('b-pct').textContent = `${Math.round(bedRun.t * 100)}%`;
  const msK = document.querySelector('#mob-step-strip .ms-k');
  if (msK && buildMode === 'bed') msK.textContent = printLabel();
}

function renderDock() {
  paintPinPill();
  const wrap = document.getElementById('dock-wrap');
  if (activeTab === 'try') return renderTryDock(wrap);
  if (activeTab === 'build') return renderBuildDock(wrap);
  const st = activeStudy();
  if (st) {
    // Study-specific dock (P1.11)
    wrap.innerHTML = `
      <div class="dock-sub open">${mpaScaleHtml(st)}</div>
      <div class="dock">
        <button class="dock-btn" id="st-explain">Explain result</button>
        <button class="dock-btn" id="st-force">Request load case</button>
        <button class="dock-btn cta" id="dock-change">Change</button>
      </div>`;
    document.getElementById('st-explain')?.addEventListener('click', () => {
      showToast(`${safetyStatus(st).text}: peak ${st.peak} MPa of ${st.yieldMpa} MPa yield (SF ${st.safetyFactor.toFixed(2)}×) under ${Math.hypot(...st.force).toFixed(1)} N.`);
    });
    document.getElementById('st-force')?.addEventListener('click', () => {
      setAnnotateMode(true);
      showToast(T('力をかける面、または固定する面をタップ', 'Click a face to request a new force or clamp load case'));
    });
    bindChange(T('荷重や形を変えたい面をタップ', 'Click a face to request a load/geometry change'), renderDock);
    return;
  }

  // Editor & Stress dock
  const gauge = measurePts.length === 2 ? `<b style="font-family:monospace">${V3.len(V3.sub(measurePts[1], measurePts[0])).toFixed(2)} mm</b>`
    : `<span style="color:var(--c-muted)">${measurePts.length ? 'Pick the second point' : 'Pick two points on the model'}</span>`;
  wrap.innerHTML = `
    <div class="dock-sub ${editorTool==='measure'?'open':''}" id="dock-gauge">
      ${gauge}
      <button class="dock-btn" id="meas-clear" style="height:24px" ${measurePts.length ? '' : 'disabled'}>Clear</button>
    </div>
    <div class="dock-sub ${explodeOpen?'open':''}" id="dock-exp">
      <span style="color:var(--c-muted)">Explode</span>
      <input id="sl-exp" type="range" min="0" max="100" value="${Math.round(explodeAmt*100)}">
      <span id="val-exp" style="font-family:monospace;min-width:34px">${Math.round(explodeAmt*100)}%</span>
    </div>
    <div class="dock">
      <button class="dock-btn ${editorTool==='select'?'primary':''}" id="dock-sel" title="Select / Orbit">
        <svg viewBox="0 0 24 24"><path d="M5 3l14 9-6 1.5L10.5 20Z"/></svg>
      </button>
      <button class="dock-btn ${editorTool==='measure'?'primary':''}" id="dock-meas" title="Measure distance">
        <svg viewBox="0 0 24 24"><path d="M21 6 6 21M16 7l2 2M12 11l2 2M8 15l2 2"/></svg>
      </button>
      <button class="dock-btn ${explodeOpen?'primary':''}" id="dock-explode-btn" title="Explode assembly">
        <svg viewBox="0 0 24 24"><rect x="3" y="3" width="7" height="7" rx="1"/><rect x="14" y="14" width="7" height="7" rx="1"/><path d="M14 4h6v6M4 14v6h6"/></svg>
      </button>
      <button class="dock-btn cta" id="dock-change">
        <svg viewBox="0 0 24 24"><path d="M21 11.5a8.38 8.38 0 0 1-.9 3.8 8.5 8.5 0 0 1-7.6 4.7 8.38 8.38 0 0 1-3.8-.9L3 21l1.9-5.7a8.38 8.38 0 0 1-.9-3.8 8.5 8.5 0 0 1 4.7-7.6 8.38 8.38 0 0 1 3.8-.9h.5a8.48 8.48 0 0 1 8 8v.5Z"/></svg>
        Change
      </button>
    </div>`;

  document.getElementById('dock-sel').addEventListener('click', () => {
    editorTool = 'select'; measurePts = []; canvas.classList.remove('crosshair'); renderDock();
  });
  document.getElementById('dock-meas').addEventListener('click', () => {
    editorTool = editorTool === 'measure' ? 'select' : 'measure';
    measurePts = [];
    canvas.classList.toggle('crosshair', editorTool === 'measure');
    if (editorTool === 'measure') showToast('Click two points on the model to measure distance');
    renderDock();
  });
  document.getElementById('meas-clear').addEventListener('click', () => { measurePts = []; renderDock(); });
  document.getElementById('dock-explode-btn').addEventListener('click', () => {
    explodeOpen = !explodeOpen;
    if (!explodeOpen) explodeGoal = 0;
    else if (explodeAmt < 0.01 || explodeGoal === 0) explodeGoal = EXPLODE_START;
    renderDock();
  });
  document.getElementById('sl-exp')?.addEventListener('input', e => {
    explodeGoal = null;
    explodeAmt = Number(e.target.value) / 100;
    setText('val-exp', `${e.target.value}%`);
  });
  bindChange(T('直したい部品をタップ', 'Click a part to add a pinned edit note'), renderDock);
}

// Numbers under the model in Try it -----------------------------------------------------------
function setText(id, text) {
  const el = document.getElementById(id);
  if (el && el.textContent !== text) el.textContent = text;
}
const fixed = (x, digits) => { const s = (x || 0).toFixed(digits); return Number(s) === 0 ? (0).toFixed(digits) : s; };
// The engine knows the joint that is driven. Without it the design has to tell.
const shownDrive = () => !mj.on ? driveKind : mj.info.driver?.type === 'slide' ? 'slide' : driveKind === 'tilt' ? 'tilt' : 'spin';
const travel = j => !j ? '–' : j.type === 'slide' ? `${fixed(j.q, 1)} mm` : shownDrive() === 'tilt' ? `${fixed(j.q, 0)}°` : fixed(j.q / 360, 2);
function effort(x, slide) {
  if (slide) return `${fixed(x, 2)} N`;
  return Math.abs(x || 0) < 0.01 ? `${fixed(x * 1000, 2)} mN·m` : `${fixed(x, 3)} N·m`;
}
const PULLS = { slide: 'to slide', tilt: 'to tilt', spin: 'to spin' };
function dragHint(p) {
  if (JAPANESE) return `${p.label}をドラッグして動かす`;
  const joint = mj.on ? Object.values(mj.state.joints || {}).find(j => j.part === p.id) : null;
  const slides = joint ? joint.type === 'slide' : !p.motion?.degrees && slideLen(p.motion) > 0;
  return `Drag ${p.label} ${!tryIsMech() ? 'to move' : PULLS[slides ? 'slide' : shownDrive() === 'tilt' ? 'tilt' : 'spin']}`;
}
function tick(phase, moving) {
  const idx = Math.floor(phase * 36);
  if (idx !== lastTickIdx) { lastTickIdx = idx; if (moving) playClick(); }
}
// A connecting rod only swings (ratio 0) and a joint with ratio 1 repeats the drive. A gear in between is what `Driven` means.
function drivenJoint(joints) {
  const close = (a, b) => Math.abs(a - b) < 1e-6;
  const geared = (mj.info?.joints || []).find(({ name, ratio }) => {
    const j = joints[name];
    return j && !j.driver && j.type !== 'slide' && Number.isFinite(ratio) && !close(ratio, 0) && !close(ratio, 1);
  });
  return geared && joints[geared.name];
}
function updateLiveHud() {
  const s = mj.state;
  setText('try-f', `${fixed(s.grabN, 2)} N`);
  setText('try-pause', ui(s.paused ? 'Resume' : 'Pause'));
  if (s.mode !== 'mechanism') {
    setText('try-tilt', `${fixed(s.tilt, 1)}°`);
    setText('try-imp', `${fixed(s.contactN, 2)} N`);
    return;
  }
  const joints = Object.values(s.joints), drv = joints.find(j => j.driver), others = joints.filter(j => !j.driver);
  setText('try-c1', travel(drv));
  setText('try-c2', travel(drivenJoint(s.joints) || others.find(j => j.type !== 'slide') || others[0]));
  setText('try-rpm', drv?.type === 'slide' ? `${fixed(drv.qd, 0)} mm/s` : `${fixed(s.rpm, 0)} RPM`);
  setText('try-torque', effort(s.torqueNm, drv?.type === 'slide'));
  setText('try-auto', ui(s.driving ? 'Stop' : 'Auto'));
  tick(s.phase || 0, true);
}

// 3D -> 2D projection for floating callouts --------------------------------------------------
function project2D(vp, pt, cssW, cssH) {
  const x=pt[0], y=pt[1], z=pt[2];
  const cx = vp[0]*x + vp[4]*y + vp[8]*z + vp[12];
  const cy = vp[1]*x + vp[5]*y + vp[9]*z + vp[13];
  const cw = vp[3]*x + vp[7]*y + vp[11]*z + vp[15];
  if (cw <= 0.1) return null;
  return [(cx/cw * 0.5 + 0.5) * cssW, (0.5 - cy/cw * 0.5) * cssH];
}

function drawDynLines(vp, pts, cols) {
  if (!pts.length) return;
  gl.bindVertexArray(dynLineVao);
  if (pts.length > dynLineCap) {
    dynLineCap = Math.max(pts.length, dynLineCap * 2);
    gl.bindBuffer(gl.ARRAY_BUFFER, dynPosBuf); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap), gl.DYNAMIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, dynNorBuf); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap).fill(1), gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, dynColBuf); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap), gl.DYNAMIC_DRAW);
  }
  gl.bindBuffer(gl.ARRAY_BUFFER, dynPosBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, new Float32Array(pts));
  gl.bindBuffer(gl.ARRAY_BUFFER, dynColBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, new Float32Array(cols));
  gl.uniformMatrix4fv(U.model, false, M4.ident());
  gl.uniformMatrix4fv(U.mvp, false, vp);
  gl.uniform1i(U.mode, 1); gl.uniform1f(U.alpha, 1.0);
  gl.disable(gl.DEPTH_TEST);
  gl.drawArrays(gl.LINES, 0, pts.length / 3);
  gl.enable(gl.DEPTH_TEST);
}

function moveExplode(dt) {
  if (explodeGoal === null) return;
  explodeAmt += (explodeGoal - explodeAmt) * (1 - Math.exp(-dt / 0.13));
  if (REDUCED.matches || Math.abs(explodeGoal - explodeAmt) < 0.004) {
    explodeAmt = explodeGoal; explodeGoal = null;
    if (explodeAmt) fitWidth();
  }
  const slider = document.getElementById('sl-exp');
  if (slider) slider.value = explodeAmt * 100;
  setText('val-exp', `${Math.round(explodeAmt * 100)}%`);
}

// Labels over the model. The first ones stay closest to their point, later ones make room above or below them.
const LABEL_GAP = 4, TOOLBAR_H = 52;
const label = (cls, text, [x, y]) => `<div class="callout ${cls}" data-x="${x.toFixed(1)}" data-y="${y.toFixed(1)}" style="left:0;top:0;transform:none">${esc(text)}</div>`;
function placeLabels(cssW, cssH) {
  const els = [...document.querySelectorAll('#callouts [data-x]')];
  if (!els.length) return;
  const drawer = document.getElementById('drawer'), covers = drawerOpen && activeTab !== 'try', sheet = cssW <= 560;
  const right = (covers && !sheet ? drawer.offsetLeft : cssW) - 6;
  const bottom = (covers && sheet ? drawer.offsetTop : document.getElementById('dock-wrap').offsetTop) - 6;
  const placed = [];
  for (const [el, w, h] of els.map(el => [el, el.offsetWidth, el.offsetHeight])) {
    let x = Math.max(6, Math.min(Number(el.dataset.x) - w / 2, right - w));
    let y = Math.max(TOOLBAR_H, Math.min(Number(el.dataset.y) - h * 1.25, bottom - h)), way = 0;
    for (let k = 0; k <= placed.length; k++) {
      const hit = placed.find(p => x < p.x + p.w + LABEL_GAP && p.x < x + w + LABEL_GAP && y < p.y + p.h + LABEL_GAP && p.y < y + h + LABEL_GAP);
      if (!hit) break;
      const up = hit.y - h - LABEL_GAP, down = hit.y + hit.h + LABEL_GAP;
      way = way || (up < TOOLBAR_H || (y > hit.y && down + h <= bottom) ? 1 : -1);
      y = way > 0 ? down : up;
    }
    // A full column: go beside it, on the side with more room.
    if (placed.length && (y < TOOLBAR_H || y + h > bottom)) {
      const left = placed.reduce((a, b) => b.x < a.x ? b : a), last = placed.reduce((a, b) => b.x + b.w > a.x + a.w ? b : a);
      const onLeft = left.x >= right - last.x - last.w, at = onLeft ? left : last;
      x = onLeft ? Math.max(6, left.x - w - LABEL_GAP) : Math.min(right - w, last.x + last.w + LABEL_GAP);
      y = at.y;
    }
    placed.push({ x, y, w, h });
    el.style.left = x + 'px'; el.style.top = y + 'px';
  }
}

// Main Render Loop --------------------------------------------------------------------------
let lastTick = performance.now();
function drawFrame(now) {
  const dt = Math.min(0.05, Math.max(0.001, (now - lastTick) / 1000));
  followPanel();
  if (bedRun.play) {
    bedRun.t = Math.min(1, bedRun.t + (now - lastTick) / 1000 / PRINT_SECONDS);
    if (bedRun.t >= 1) bedRun.play = false;
    updatePrintRow();
  }
  lastTick = now;
  moveExplode(dt);

  if (cam.goal) {
    const u = Math.min(1, (now - cam.goal.t0) / 420);
    const e = 1 - Math.pow(1 - u, 3);
    for (let k=0;k<3;k++) cam.target[k] += (cam.goal.target[k] - cam.target[k]) * e * 0.28;
    cam.dist += (cam.goal.dist - cam.dist) * e * 0.28;
    if (u >= 1) cam.goal = null;
  }

  // Advance mechanism or 6-DOF live physics
  if (activeTab === 'try' && mj.on) updateLiveHud();
  else if (activeTab === 'try' && hasMech) {
    const drv = DATA.driver, span = driveSpan;
    if (!mech.grab) {
      if (mech.auto) mech.t += (dt / Math.max(drv.seconds || 10, 1)) * mech.dir;
      else if (Math.abs(mech.vel) > 1e-4) {
        mech.t += mech.vel * dt;
        const tau = Math.max(0.3, (drv.spin?.tau || 0.5) * 2.4);
        mech.vel *= Math.exp(-dt / tau);
      }
      if (drv.loop) mech.t = ((mech.t % 1) + 1) % 1;
      else if (mech.t <= 0 || mech.t >= 1) {
        mech.t = mech.t <= 0 ? 0 : 1; mech.vel = 0;
        if (mech.auto) mech.dir = mech.t ? -1 : 1;
      }
      tick(mech.t, mech.auto || Math.abs(mech.vel) > 0.04);
    }
    const instVel = mech.grab ? mech.grab.smoothVel : mech.auto ? (mech.dir / Math.max(drv.seconds || 10, 1)) : mech.vel;
    const turnsIn = mech.t * (span / 360);
    const outPart = DATA.parts.find(p => p.motion && p.motion.degrees && Math.abs(p.motion.degrees) !== span);
    const turnsOut = outPart ? mech.t * (Math.abs(outPart.motion.degrees) / 360) : turnsIn;
    setText('try-c1', driveKind === 'slide' ? `${(mech.t * span).toFixed(1)} mm` : driveKind === 'tilt' ? `${(mech.t * span).toFixed(0)}°` : turnsIn.toFixed(1));
    setText('try-c2', turnsOut.toFixed(1));
    setText('try-rpm', driveKind === 'slide' ? `${Math.abs(instVel * span).toFixed(0)} mm/s` : `${Math.abs(instVel * span / 360 * 60).toFixed(0)} RPM`);
    setText('try-auto', ui(mech.auto ? 'Pause' : 'Auto'));
  } else if (activeTab === 'try' && !hasMech) {
    stepLivePhysics(dt);
    setText('try-f', `${(sim.grab ? sim.grab.forceN : 0).toFixed(2)} N`);
    setText('try-tilt', `${(sim.bodies[0] ? Q.tiltDeg(sim.bodies[0].quat) : 0).toFixed(1)}°`);
    setText('try-imp', `${sim.peakImpactN.toFixed(2)} N`);
  }

  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const cssW = canvas.clientWidth, cssH = canvas.clientHeight;
  const w = Math.floor(cssW * dpr), h = Math.floor(cssH * dpr);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  gl.viewport(0, 0, w, h);

  // Background color: warm sunlit desk in Try it, deep obsidian in Editor/Stress/Build
  if (activeTab === 'try') gl.clearColor(0.24, 0.19, 0.15, 1.0);
  else gl.clearColor(0.067, 0.067, 0.063, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.useProgram(prog);

  const eye = getEye();
  const vp = M4.mul(M4.persp(FOV, w / Math.max(h, 1), 0.5, Math.max(radius * 50, cam.dist * 4)), M4.lookAt(eye, cam.target, [0,0,1]));
  gl.uniform3fv(U.eye, eye);
  gl.uniform3fv(U.oc, center);
  gl.uniform1f(U.orad, radius);
  gl.uniform1f(U.clip, 1e9);
  gl.uniform4f(U.tint, 0, 0, 0, 0);
  updateHand(now, dt);

  // Environment floor / grid / PEI bed
  if (activeTab === 'try') {
    gl.uniformMatrix4fv(U.model, false, M4.ident());
    gl.uniformMatrix4fv(U.mvp, false, vp);
    gl.uniform1i(U.mode, 2); gl.uniform1f(U.alpha, 1.0); gl.uniform1f(U.boost, 0);
    gl.bindVertexArray(deskPlane.vao); gl.drawArrays(gl.TRIANGLES, 0, deskPlane.count);
    // Metallic reference coin
    gl.uniform1i(U.mode, 0);
    gl.bindVertexArray(refCoin.vao); gl.drawArrays(gl.TRIANGLES, 0, refCoin.count);
  } else if (activeTab === 'build' && buildMode === 'bed') {
    gl.uniform1f(U.alpha, 1.0); gl.uniform1f(U.boost, 0);
    gl.uniform1f(U.clip, 1e9);
    const hotTrails = [];
    for (let i = 0; i < plateCount; i++) {
      const px = plateX(i);
      const at = M4.translate(px, 0, 0);
      gl.uniformMatrix4fv(U.model, false, at);
      gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, at));
      gl.uniform1i(U.mode, 0);
      gl.bindVertexArray(printerChassis.vao); gl.drawArrays(gl.TRIANGLES, 0, printerChassis.count);
      if (i === plateCount - 1) {
        gl.bindVertexArray(printerWorkMat.vao); gl.drawArrays(gl.TRIANGLES, 0, printerWorkMat.count);
      }
      gl.bindVertexArray(peiFrame.vao); gl.drawArrays(gl.TRIANGLES, 0, peiFrame.count);
      gl.uniform1i(U.mode, 3);
      gl.bindVertexArray(peiBed.vao); gl.drawArrays(gl.TRIANGLES, 0, peiBed.count);

      // Animated CoreXY gantry + hotend printhead
      const hp = headPose(i);
      gl.uniform1i(U.mode, 0);
      const gm = M4.translate(px, hp.y, hp.z);
      gl.uniformMatrix4fv(U.model, false, gm);
      gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, gm));
      gl.bindVertexArray(printerGantry.vao); gl.drawArrays(gl.TRIANGLES, 0, printerGantry.count);

      const hm = M4.translate(px + hp.x, hp.y, hp.z);
      gl.uniformMatrix4fv(U.model, false, hm);
      gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, hm));
      gl.uniform1f(U.boost, hp.active ? 0.08 : 0.0);
      gl.bindVertexArray(printerHead.vao); gl.drawArrays(gl.TRIANGLES, 0, printerHead.count);
      gl.uniform1f(U.boost, 0.0);
      if (hp.active) hotTrails.push(px + hp.lx, hp.ly, hp.z + 0.3, px + hp.x, hp.y, hp.z + 0.3);
    }
    if (hotTrails.length) {
      const cols = [];
      for (let k = 0; k < hotTrails.length / 6; k++) cols.push(0.95, 0.45, 0.20, 1.0, 0.85, 0.35);
      drawDynLines(vp, hotTrails, cols);
    }
    // Draw PTFE filament feed path from rear spool to toolhead collar
    const feedPts = [], feedCols = [];
    for (let i = 0; i < plateCount; i++) {
      const px = plateX(i), hp = headPose(i);
      const sx = px + bedW * 0.76, sy = bedD + 35, sz = printerFrameH * 0.68 + 28;
      const tx = px + hp.x, ty = hp.y, tz = hp.z + 46;
      const mx = (sx + tx) * 0.5, my = (sy + ty) * 0.5, mz = Math.max(sz, tz) + 28;
      for (let s = 0; s < 10; s++) {
        const u0 = s / 10, u1 = (s + 1) / 10;
        const bez = u => [(1-u)*(1-u)*sx + 2*(1-u)*u*mx + u*u*tx, (1-u)*(1-u)*sy + 2*(1-u)*u*my + u*u*ty, (1-u)*(1-u)*sz + 2*(1-u)*u*mz + u*u*tz];
        const a = bez(u0), b = bez(u1);
        feedPts.push(a[0], a[1], a[2], b[0], b[1], b[2]);
        feedCols.push(0.85, 0.47, 0.34, 0.85, 0.47, 0.34);
      }
    }
    if (feedPts.length) drawDynLines(vp, feedPts, feedCols);
  } else if (activeTab === 'build' && buildMode === 'assembly') {
    // Workbench oak slab + dark dotted cutting mat (P1.5)
    gl.uniformMatrix4fv(U.model, false, M4.ident());
    gl.uniformMatrix4fv(U.mvp, false, vp);
    gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, 1.0); gl.uniform1f(U.boost, 0);
    gl.bindVertexArray(assemblyWoodBase.vao); gl.drawArrays(gl.TRIANGLES, 0, assemblyWoodBase.count);
    gl.uniform1i(U.mode, 5);
    gl.bindVertexArray(assemblyCuttingMat.vao); gl.drawArrays(gl.TRIANGLES, 0, assemblyCuttingMat.count);
  } else {
    const gM = M4.translate(center[0], center[1], minB[2] - 0.15);
    gl.uniformMatrix4fv(U.model, false, gM);
    gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, gM));
    gl.uniform1i(U.mode, 4); gl.uniform1f(U.alpha, 0.72); gl.uniform1f(U.boost, 0);
    gl.bindVertexArray(claudeGrid.vao); gl.drawArrays(gl.LINES, 0, claudeGrid.count);
  }

  const calloutHtml = [];
  const st = activeStudy();
  if (st) {
    const sg = getStressGpu(st);
    gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.0, 1.0);
    gl.uniformMatrix4fv(U.model, false, M4.ident());
    gl.uniformMatrix4fv(U.mvp, false, vp);
    gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, shadeMode==='xray'?0.45:1.0); gl.uniform1f(U.boost, 0);
    if (shadeMode !== 'wire') { gl.bindVertexArray(sg.gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, sg.gpu.count); }
    gl.disable(gl.POLYGON_OFFSET_FILL);
    if (sg.edges) {
      gl.uniform1i(U.mode, 1); gl.uniform1f(U.alpha, shadeMode==='wire'?0.85:0.45);
      gl.bindVertexArray(sg.edges.vao); gl.drawArrays(gl.LINES, 0, sg.edges.count);
    }
    const p2 = project2D(vp, st.peakPt, cssW, cssH);
    if (p2) calloutHtml.push(label('peak', `Peak ${st.peak.toFixed(2)} MPa`, p2));
    if (st.loadCenter) {
      const l2 = project2D(vp, st.loadCenter, cssW, cssH);
      if (l2) calloutHtml.push(label('load', `Load ${Math.hypot(...st.force).toFixed(1)} N`, l2));
    }
    if (st.fixedCenter) {
      const f2 = project2D(vp, st.fixedCenter, cssW, cssH);
      if (f2) calloutHtml.push(label('fixed', 'Fixed clamp', f2));
    }
  } else {
    // Solid parts first, so that they show through the translucent ones.
    const shown = partMeshes.map(item => ({ item, style: partStyle(item.part) })).filter(x => x.style);
    shown.sort((a, b) => Number(a.style.ghost) - Number(b.style.ghost));
    gl.uniform1f(U.clip, clipHeight());
    for (const { item, style } of shown) {
      const p = item.part;
      const model = partMatrix(p);
      const mvp = M4.mul(vp, model);
      const isLed = /^led/i.test(p.id) && typeof tools !== 'undefined' && tools.fwCompiled;
      const ledMax = isLed ? Math.max(fwLive.ledRgb[0], fwLive.ledRgb[1], fwLive.ledRgb[2]) : 0;
      const ledBoost = ledMax * 0.25;
      const boost = style.boost + ledBoost + ((mj.grab?.part.id===p.id || mech.grab?.part.id===p.id || sim.grab?.body.parts.includes(p)) ? 0.12
        : (mech.hoverId===p.id || (activeTab==='editor' && selectedPartId===p.id)) ? 0.05 : 0.0);
      gl.depthMask(!style.ghost);
      if (style.ghost) gl.enable(gl.CULL_FACE); else gl.disable(gl.CULL_FACE);

      gl.uniformMatrix4fv(U.model, false, model);
      gl.uniformMatrix4fv(U.mvp, false, mvp);
      if (shadeMode !== 'wire' || activeTab === 'try') {
        gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.0, 1.0);
        gl.uniform1i(U.mode, 0);
        gl.uniform1f(U.alpha, style.alpha);
        gl.uniform1f(U.boost, boost);
        if (isLed && ledMax > 0.04) gl.uniform4f(U.tint, fwLive.ledRgb[0], fwLive.ledRgb[1], fwLive.ledRgb[2], 0.92);
        else gl.uniform4f(U.tint, 0, 0, 0, 0);
        gl.bindVertexArray(item.gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, item.gpu.count);
        if (isLed && ledMax > 0.04) gl.uniform4f(U.tint, 0, 0, 0, 0);
        gl.disable(gl.POLYGON_OFFSET_FILL);
      }
      // Crisp CAD crease edges!
      const edgeVao = (style.terra || (shadeMode === 'wire' && activeTab !== 'try')) ? item.edgesTerra : item.edgesDark;
      if (edgeVao) {
        gl.uniform1i(U.mode, 1);
        gl.uniform1f(U.alpha, shadeMode==='wire' && activeTab!=='try' ? 0.85 : activeTab==='try' ? 0.38 : 0.62);
        gl.bindVertexArray(edgeVao.vao); gl.drawArrays(gl.LINES, 0, edgeVao.count);
      }
    }
    // Knolled waiting parts resting on the workbench cutting mat during Build it -> Assembly (P0.3)
    if (activeTab === 'build' && buildMode === 'assembly') {
      gl.depthMask(true); gl.disable(gl.CULL_FACE);
      for (const item of partMeshes) {
        const p = item.part;
        if (p.process !== 'print' || assemblyRole(p) !== null) continue;
        const km = knollSlotMap.get(p.id);
        if (!km) continue;
        gl.uniformMatrix4fv(U.model, false, km);
        gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, km));
        gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.0, 1.0);
        gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, 0.88); gl.uniform1f(U.boost, -0.06);
        gl.bindVertexArray(item.gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, item.gpu.count);
        gl.disable(gl.POLYGON_OFFSET_FILL);
        if (item.edgesDark) {
          gl.uniform1i(U.mode, 1); gl.uniform1f(U.alpha, 0.45);
          gl.bindVertexArray(item.edgesDark.vao); gl.drawArrays(gl.LINES, 0, item.edgesDark.count);
        }
      }
    }
    gl.depthMask(true);
    gl.disable(gl.CULL_FACE);
    gl.uniform1f(U.clip, 1e9);
    // Render live 3D touchscreen framebuffer directly onto the gadget's display face!
    if (screenPart && screenQuad && screenTexReady && activeTab !== 'build' && shadeMode !== 'wire') {
      const sModel = partMatrix(screenPart);
      const sMvp = M4.mul(vp, sModel);
      const flicker = fwLive.brownout ? (0.35 + 0.55 * Math.abs(Math.sin(now * 0.035))) : 1.0;
      const bright = Math.max(0.18, (fwLive.backlightPct / 100) * flicker);
      gl.useProgram(screenProg);
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, screenTex);
      gl.uniform1i(SU.tex, 0);
      gl.uniformMatrix4fv(SU.mvp, false, sMvp);
      gl.uniform1f(SU.bright, bright);
      gl.bindVertexArray(screenQuad.vao);
      gl.drawArrays(gl.TRIANGLES, 0, screenQuad.count);
      gl.useProgram(prog);
    }
    if (activeTab === 'try' && mj.on && mj.state.tether) {
      drawDynLines(vp, mj.state.tether.flat(), [0.95,0.55,0.2, 1.0,0.86,0.3]);
    }
    // Live grab spring tether
    if (activeTab === 'try' && sim.grab) {
      const a = V3.add(sim.grab.body.pos, Q.rot(sim.grab.body.quat, sim.grab.localPt)), b = sim.grab.target;
      drawDynLines(vp, [a[0],a[1],a[2], b[0],b[1],b[2]], [0.95,0.55,0.2, 1.0,0.86,0.3]);
    }
    drawHand(handState.pose, handState.alpha, vp, eye);
    // Try it floating 3D onboarding callout hint (P0.7) + scale coin label (hidden when hand overlaps!)
    if (activeTab === 'try') {
      const c2 = project2D(vp, refCoinPos, cssW, cssH);
      if (handState.alpha < 0.2 && c2 && c2[0] > 40 && c2[0] < cssW - 40 && c2[1] > 40 && c2[1] < cssH - 95) {
        calloutHtml.push(label('coin', 'Ø22.6 mm scale', c2));
      }
      const userDriving = (mj.on && mj.state?.driving) || mech.auto || mj.grab || mech.grab || sim.grab;
      if (!tryHintDismissed && !userDriving && !tryRotateMode) {
        const tgtPart = DATA.parts.find(p => canGrab(p) && /knob|handle|crank|pin/i.test(p.id))
          || DATA.parts.find(p => canGrab(p));
        if (tgtPart) {
          const m = partMatrix(tgtPart);
          const c = tgtPart.com || [0, 0, 0];
          const wpt = [m[0]*c[0]+m[4]*c[1]+m[8]*c[2]+m[12], m[1]*c[0]+m[5]*c[1]+m[9]*c[2]+m[13], m[2]*c[0]+m[6]*c[1]+m[10]*c[2]+m[14]];
          const h2 = project2D(vp, wpt, cssW, cssH);
          if (h2 && h2[0] > 60 && h2[0] < cssW - 60 && h2[1] > 55 && h2[1] < cssH - 125) {
            calloutHtml.unshift(label('hint', dragHint(tgtPart), h2));
          }
        }
      }
    }
    // 2-Point Measure overlay
    if (isModelTab() && measurePts.length === 2) {
      const [a, b] = measurePts;
      drawDynLines(vp, [a[0],a[1],a[2], b[0],b[1],b[2]], [0.85,0.47,0.34, 0.85,0.47,0.34]);
      const mid = project2D(vp, [(a[0]+b[0])/2, (a[1]+b[1])/2, (a[2]+b[2])/2], cssW, cssH);
      if (mid) calloutHtml.push(label('meas', `${V3.len(V3.sub(b,a)).toFixed(2)} mm`, mid));
    }
  }
  document.getElementById('callouts').innerHTML = calloutHtml.join('');
  placeLabels(cssW, cssH);
  placePins(vp, st, cssW, cssH);
  requestAnimationFrame(drawFrame);
}

@@PANELS_JS@@
// Start on Editor (or Try it when opened directly with ?tab=try)
const askedTab = new URLSearchParams(location.search).get('tab');
switchTab(['try', 'build', 'pcb', 'circuit', 'firmware', 'sculta', ...(DATA.studies || []).map(s => s.id)].includes(askedTab) ? askedTab : 'editor');
restorePage();
paintPins();
requestAnimationFrame(drawFrame);

// Following Agent -----------------------------------------------------------------------------
const POLL_MS = 1500;
const follow = { timer: 0, busy: false };
function showStatus(status) {
  const stage = document.getElementById('stage');
  const banner = document.getElementById('follow-banner'), text = document.getElementById('follow-text');
  const active = Boolean(status?.agent?.active);
  stage.classList.toggle('following', active);
  banner.hidden = !active;
  if (active) {
    const line = `Following Agent · ${status.agent.label || status.agent.kind || 'working'}`;
    if (text.textContent !== line) { text.textContent = line; banner.title = line; }
  }
  if (!status) return;
  const updPill = document.getElementById('upd-pill');
  if (updPill) {
    const upd = status.update;
    const avail = Boolean(upd?.available && upd?.latest);
    updPill.hidden = !avail;
    if (avail) {
      const cmd = upd.command || 't3build update skill';
      updPill.textContent = `↑ v${upd.latest}`;
      updPill.title = T(`新バージョン v${upd.latest} があります（クリックで更新コマンドをコピー: ${cmd}）`, `T3 Build v${upd.latest} available — click to copy: ${cmd}`);
      updPill.dataset.cmd = cmd;
    }
  }
  // Never reload by itself: someone may be measuring or writing a note.
  const reload = document.getElementById('btn-reload'), newer = Boolean(status.version) && status.version !== DATA.version;
  reload.hidden = !newer;
  stage.classList.toggle('has-reload', newer);
  if (newer) reload.textContent = `${status.version} ready · Reload`;
}
async function pollStatus() {
  clearTimeout(follow.timer);
  if (document.hidden || follow.busy) return;
  follow.busy = true;
  const asked = performance.now();
  let status = null;
  try {
    const res = await fetch('/live-status', { cache: 'no-store' });
    if (res.ok) status = await res.json();
  } catch { /* The server is gone, so nothing is known about the agent. */ }
  showStatus(status);
  // An answer from before the last note was saved does not know that note yet.
  if (status && asked > pins.savedAt) { pins.status = status; paintPins(); }
  if (Array.isArray(status?.replies)) takeReplies(status.replies);
  follow.busy = false;
  follow.timer = setTimeout(pollStatus, POLL_MS);
}
if (DATA.liveServer) {
  document.getElementById('btn-reload').addEventListener('click', () => reopen(null));
  document.getElementById('upd-pill')?.addEventListener('click', e => {
    const cmd = e.currentTarget.dataset.cmd || 't3build update skill';
    if (navigator.clipboard?.writeText) navigator.clipboard.writeText(cmd).catch(() => {});
    showToast(T(`コピーしました: ${cmd}（ターミナルで実行）`, `Copied: ${cmd} — run in terminal to update`));
  });
  document.addEventListener('visibilitychange', pollStatus);
  pollStatus();
}
</script>
@@EXTRA_SCRIPTS@@</body>
</html>
"""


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
        HTML_TEMPLATE.replace("@@PANELS_CSS@@", (PANELS / "panels.css").read_text(encoding="utf-8"))
        .replace("@@PANELS_JS@@", (PANELS / "panels.js").read_text(encoding="utf-8"))
        .replace("@@HAND_JS@@", "".join((PANELS / name).read_text(encoding="utf-8") for name in HAND_JS))
        .replace("@@HAND_MESH@@", (PANELS / "hand_mesh.json").read_text(encoding="utf-8").strip())
        .replace("@@TITLE@@", html_lib.escape(data["title"]))
        .replace("@@LANG@@", data["lang"])
        .replace("@@BODY_BG@@", "#111110" if full_viewport else "transparent")
        .replace("@@STUDIO_HEIGHT@@", "100vh" if full_viewport else "min(540px, 100vh); min-height: 400px")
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
