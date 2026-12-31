"""The assembly that every solver and the Studio read: bodies, the places on them and what ties them together.

A build publishes the geometry of all parts, references included, once in `files/scene.npz`. Metadata is in
`files/report.json` next to it. Physics, strength and the page read these two and never run design.py for it.
"""

from __future__ import annotations

import base64
import json
import re
import runpy
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import trimesh

from .pipeline import saved_settings, versions

GEOMETRY = "scene.npz"
GROUND = "ground"


# Bodies, sites and relations -----------------------------------------------------------------------


def _closed(mesh):
    """A mirrored solid is turned inside out, but it is still a solid."""
    return bool(mesh.is_watertight and mesh.is_winding_consistent and mesh.volume)


@dataclass(frozen=True)
class Body:
    """One rigid part in mm and g. A stated `mass_g` wins over the density.

    A mesh that is not closed counts as half of its bounding box.
    """

    id: str
    shape: trimesh.Trimesh  # in assembly coordinates
    mass: float
    material: str = ""

    @classmethod
    def of(cls, part):
        mesh = part["mesh"]
        mass = part.get("mass_g")
        if mass is None:
            volume = abs(float(mesh.volume)) if _closed(mesh) else float(np.prod(mesh.extents)) / 2
            # A flat sheet would weigh nothing, and no centre of mass can be averaged from that.
            mass = max(volume, 1e-3) * part["density"] / 1000
        return cls(part["id"], mesh, mass, part.get("material") or "")

    @property
    def com(self):
        if _closed(self.shape):
            return np.asarray(self.shape.center_mass, float)
        try:
            return np.asarray(self.shape.centroid, float)
        except ValueError:
            return self.shape.bounds.mean(axis=0)

    @property
    def inertia(self):
        """3 × 3 around the centre of mass in g·mm²."""
        if _closed(self.shape):
            props = self.shape.mass_properties
            return np.asarray(props.inertia) / float(props.volume) * self.mass
        squares = self.shape.extents**2
        return np.diag(squares.sum() - squares) * self.mass / 12


@dataclass(frozen=True)
class Site:
    """A place on a body: a point with a direction, or the extremal face in that direction.

    `patch` bounds the face with its lower and upper corner. None is the whole face.
    """

    body: str
    at: tuple | None = None
    normal: tuple | None = None
    patch: tuple | None = None


@dataclass(frozen=True)
class Relation:
    """What ties site `a` to `b`: "fix", "load" with the force in N, or "joint" with its motion."""

    kind: str
    a: Site
    b: Site | str = GROUND
    value: object = None


def _face(body, selector):
    side, *corners = [selector] if isinstance(selector, str) else selector
    if side not in ("+x", "-x", "+y", "-y", "+z", "-z"):
        raise ValueError("Fixed and loaded faces must be +/-x, +/-y or +/-z")
    normal = [0, 0, 0]
    normal["xyz".index(side[1])] = 1 if side[0] == "+" else -1
    return Site(body, normal=tuple(normal), patch=tuple(corners) or None)


def study_relations(case) -> list[Relation]:
    """A d.stress() case: one face held by the ground, one pushed."""
    body = case.get("id", "")
    return [Relation("fix", _face(body, case["fixed"])),
            Relation("load", _face(body, case["loaded"]), value=tuple(case["force"]))]  # fmt: skip


def joint_relations(parts) -> list[Relation]:
    """The joints that d.move() makes. References are shown, but no joint carries them."""
    return [
        Relation("joint", Site(p["id"], at=tuple(p["motion"]["pivot"]), normal=tuple(p["motion"]["axis"])), value=p["motion"])
        for p in parts
        if p.get("motion") and p.get("process") != "reference"
    ]


def robot_relations(spec) -> list[Relation]:
    """What d.fix() and d.joint() tie together in Design.robot_spec(). The value of a joint is its entry there.

    Several children of one joint are a fix between them. A joint at the world has GROUND as its `b`.
    """
    found = [Relation("fix", Site(pair["a"]), Site(pair["b"])) for pair in spec["fixes"]]
    for joint in spec["joints"]:
        first, *others = joint["child"]
        found += [Relation("fix", Site(key), Site(first)) for key in others]
        where = dict(at=tuple(joint["at"]), normal=tuple(joint["axis"]))
        parent = GROUND if joint["parent"] == "@world" else Site(joint["parent"], **where)
        kind = "fix" if joint["kind"] == "fixed" else "joint"
        found.append(Relation(kind, Site(first, **where), parent, value=joint))
    return found


# Published geometry ----------------------------------------------------------------------------------


def save(files: Path, meshes: dict):
    arrays = {}
    for key, mesh in meshes.items():
        arrays[key + ".vertices"] = np.asarray(mesh.vertices, "<f4")
        arrays[key + ".faces"] = np.asarray(mesh.faces, "<u4")
    np.savez_compressed(files / GEOMETRY, **arrays)


def read(files: Path) -> dict:
    with np.load(files / GEOMETRY) as data:
        return {
            key[: -len(".faces")]: trimesh.Trimesh(data[key[: -len("faces")] + "vertices"], data[key], process=False)
            for key in data.files
            if key.endswith(".faces")
        }


def _before_scene_files(version: Path, parts):
    """Versions of older releases: solids from the GLB, references from the page, else a print file."""
    from .geometry import matrix

    files, page, meshes = version / "files", version / "index.html", {}
    raw = re.search(rb'<script id="project" type="application/json">([^<]+)</script>', page.read_bytes()) if page.is_file() else None
    for key, mesh in (json.loads(raw.group(1)).get("meshes", {}) if raw else {}).items():
        points, faces = (np.frombuffer(base64.b64decode(mesh[k]), kind) for k, kind in (("vertices", "<f4"), ("faces", "<u4")))
        meshes[key] = trimesh.Trimesh(points.reshape(-1, 3), faces.reshape(-1, 3), process=False)
    if (files / "model.glb").is_file():
        for key, mesh in trimesh.load(str(files / "model.glb"), force="scene").geometry.items():
            # glTF is in metres with Y up.
            meshes[key] = mesh.copy().apply_scale(1000.0).apply_transform(matrix((90, 0, 0)))
    for p in parts:
        stl = files / "parts" / f"{p['id']}.stl"
        if p["id"] not in meshes and stl.is_file():
            meshes[p["id"]] = trimesh.load_mesh(str(stl), force="mesh")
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
        parts=[p.info for p in d.parts.values()], **d.declared(),
    )
    return report, {p.id: p.mesh for p in d.parts.values()}


def _part(info, mesh):
    return dict(info, label=info.get("label", info["id"]), color=info.get("color", "#247572"),
                process=info.get("process", "print"), material=info.get("material", ""), density=float(info.get("density") or 1.24),
                explode=info.get("explode", [0, 0, 0]), motion=info.get("motion") or {}, mesh=mesh)


def load(project, *, version_dir=None, version_name=None, force_source=False, physics=True) -> dict:
    """The parts (Z up, mm) with their metadata, the robot graph or None, the report and version_dir.

    A published version is only read. Without one, or with force_source, design.py runs. Physics needs
    every part and, for a design that is not published yet, the model of the free spin. The page shows
    what is there.
    """
    project = Path(project)
    found = [] if force_source or version_dir else versions(project)
    ver = Path(version_dir) if version_dir and not force_source else found[-1] if found else None
    if ver is None:
        report, meshes = _from_source(project, None, physics=physics)
    else:
        report = json.loads((ver / "files/report.json").read_text(encoding="utf-8"))
        parts = report.get("parts", [])
        current = (ver / "files" / GEOMETRY).is_file()
        meshes = read(ver / "files") if current else _before_scene_files(ver, parts)
        missing = [p["id"] for p in parts if p["id"] not in meshes]
        if physics and (missing or not parts):
            raise ValueError(f"{ver.name} has no geometry for {', '.join(missing) or 'any part'}. Run build again")
    robot = report.get("robot")
    # mass_g, collide and weighed. Parts of a design that says nothing about them do not have the keys.
    meta = (robot or report).get("partMeta", {})
    return dict(
        title=report.get("title", project.name), driver=report.get("driver") or None, steps=report.get("steps", []),
        version=(version_name or ver.name) if ver else None, version_dir=ver, report=report, robot=robot,
        parts=[_part({**p, **meta.get(p["id"], {})}, meshes[p["id"]]) for p in report.get("parts", []) if p["id"] in meshes],
    )
