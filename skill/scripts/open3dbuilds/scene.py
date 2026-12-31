"""Load assembly geometry and metadata for physics and Studio from one revision."""

from __future__ import annotations

import base64
import json
import re
import runpy
from pathlib import Path

import numpy as np
import trimesh

from .pipeline import saved_settings, versions


def _load_assembled_meshes_from_glb(glb_path: Path):
    """Load parts from model.glb and convert glTF (Y-up meters) back to CAD (Z-up mm)."""
    from .geometry import matrix

    scene = trimesh.load(str(glb_path), force="scene")
    out = {}
    rot_back = matrix((90, 0, 0))
    for name, geom in scene.geometry.items():
        m = geom.copy()
        m.apply_scale(1000.0)
        m.apply_transform(rot_back)
        out[name] = m
    return out


def _page_meshes(version: Path):
    """Read embedded meshes, including references omitted from manufacturing files."""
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


def _preview_meshes(ver, parts, meshes):
    """Use published geometry only. A staged page can supply its references in memory."""
    if any(p.get("process") == "reference" and p["id"] not in meshes for p in parts):
        meshes = {**_page_meshes(ver), **meshes}
    for info in parts:
        key = info["id"]
        if meshes.get(key) is None:
            stl = ver / "files" / "parts" / f"{key}.stl"
            if stl.is_file():
                meshes[key] = trimesh.load_mesh(str(stl), force="mesh")
    return meshes


def _from_source(root, settings, *, physics):
    from .design import Design
    from .geometry import prepare, spin_model

    src = root / "design.py"
    if not src.is_file():
        problem = "No complete built version or design.py" if physics else "No built version and no design.py"
        message = f"{problem} in {root}"
        if (root / "pcb_spec.json").is_file() or (root / "inputs/pcb_spec.json").is_file():
            message += (
                ". Run `t3build easyeda enclosure <project>` to create design.py "
                "from the existing board before opening Studio."
            )
        raise ValueError(message)

    d = Design(root, settings if settings is not None else saved_settings(root))
    runpy.run_path(str(src))["build"](d)
    d.finish()
    prepare(d)
    if physics and d.driver:
        d.driver["spin"] = spin_model(d)
    boxes = np.array([p.mesh.bounds for p in d.parts.values() if p.process != "reference"])
    report = dict(
        title=d.title, summary=d.summary, lang=d.language, driver=d.driver, params=d.params,
        steps=d.steps, supplies=d.supplies, notes=d.notes, checks=d.checks,
        printWarnings=getattr(d, "warnings", []), printHints=getattr(d, "print_hints", []),
        size=(boxes[:, 1].max(axis=0) - boxes[:, 0].min(axis=0)).tolist(),
        parts=[p.info for p in d.parts.values()],
    )
    return report, {p.id: p.mesh for p in d.parts.values()}


def _part(info, mesh):
    return dict(info, label=info.get("label", info["id"]), color=info.get("color", "#247572"),
                process=info.get("process", "print"), density=float(info.get("density") or 1.24),
                explode=info.get("explode", [0, 0, 0]), motion=info.get("motion") or {}, mesh=mesh)


def load(project, *, version_dir=None, version_name=None, extra_meshes=None,
         include_reference_from_source=True, force_source=False) -> dict:
    """Return a scene with assembled parts (Z-up mm), report metadata and version_dir.

    The report is the original publication metadata or its live equivalent.
    Each entry in parts includes the part metadata and a ready-to-use mesh.
    Physics requires a complete assembly. If the GLB omits parts, rebuild the
    entire matching snapshot with its saved settings. Studio passes False to
    read a published version without executing code, using page meshes and STL
    as fallbacks. An unpublished design runs in either mode.
    """
    project = Path(project)
    if force_source:
        ver = None
    elif version_dir is None:
        found = versions(project)
        ver = found[-1] if found else None
    else:
        ver = Path(version_dir)

    if ver is None:
        report, meshes = _from_source(project, None, physics=include_reference_from_source)
        assembly = report
    else:
        files = ver / "files"
        report = json.loads((files / "report.json").read_text(encoding="utf-8"))
        assembly = report
        parts = report.get("parts", [])
        meshes = dict(extra_meshes or {})
        glb = files / "model.glb"
        if glb.is_file():
            meshes.update(_load_assembled_meshes_from_glb(glb))
        if not include_reference_from_source:
            meshes = _preview_meshes(ver, parts, meshes)
        elif not parts or any(meshes.get(p["id"]) is None for p in parts):
            snapshot = files / "source"
            root = snapshot if (snapshot / "design.py").is_file() else project
            assembly, meshes = _from_source(root, report.get("settings"), physics=True)

    return dict(
        title=assembly.get("title", project.name), driver=assembly.get("driver") or None,
        steps=assembly.get("steps", []), version=(version_name or ver.name) if ver else None,
        version_dir=ver, report=report,
        parts=[_part(p, meshes[p["id"]]) for p in assembly.get("parts", []) if meshes.get(p["id"]) is not None],
    )
