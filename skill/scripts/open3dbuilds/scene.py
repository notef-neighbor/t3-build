"""The assembly that every solver and the Studio read, in four words: Body, Site, Relation and State.

A build publishes the geometry of all parts, references included, once in `files/scene.npz`, and everything else in
`files/report.json` next to it. Physics, strength and the page read these two and never run design.py for it.
"""

from __future__ import annotations

import base64
import hashlib
import json
import math
import re
import runpy
from dataclasses import dataclass, field
from functools import cached_property
from pathlib import Path

import numpy as np
import trimesh

from . import materials
from .pipeline import saved_settings, versions

GEOMETRY = "scene.npz"
SCHEMA = 2  # of report.json. Version 1 had no `relations`, see relations_of()
GROUND = "@world"  # "@" cannot start a part id, so a part may be called "world"
GRAVITY = (0., 0., -9.81)  # m/s²


# Manufacturing process taxonomy & shared part-role predicates ----------------------------------------


@dataclass(frozen=True)
class ProcessSpec:
    """Capability model for a generic manufacturing process (zero vendor hardcoding)."""

    canonical: str            # fdm | sla | sls | cnc | cut | buy | reference
    manufactured: bool        # STEP export + FEA eligible + density warning
    bed_layout: bool          # 3D-printer bed packing + 3MF plates + print_setup
    overhang_check: bool      # FDM 45° overhang & floating-island check
    export_stl: bool          # export parts/<id>.stl + verify STL volume
    export_cut_2d: bool       # export DXF/SVG/PDF 2D cutting template
    default_material: str     # default if material=None in d.part()
    labels: tuple[str, str]   # (zh, en) for BOM / make.md


PROCESSES: dict[str, ProcessSpec] = {
    "print": ProcessSpec("fdm", True, True, True, True, False, "PLA", ("打印", "print")),
    "fdm": ProcessSpec("fdm", True, True, True, True, False, "PLA", ("FDM 打印", "fdm")),
    "sla": ProcessSpec("sla", True, False, False, True, False, "", ("SLA 光固化", "sla")),
    "sls": ProcessSpec("sls", True, False, False, True, False, "", ("SLS 烧结", "sls")),
    "cnc": ProcessSpec("cnc", True, False, False, False, False, "", ("CNC 机加工", "cnc")),
    "cut": ProcessSpec("cut", True, False, False, False, True, "", ("切割", "cut")),
    "buy": ProcessSpec("buy", False, False, False, False, False, "", ("采购", "buy")),
    "reference": ProcessSpec("reference", False, False, False, False, False, "", ("参照", "reference")),
}
VALID_PROCESSES: tuple[str, ...] = tuple(PROCESSES)


def _proc_name(item) -> str:
    if isinstance(item, str):
        return item
    if isinstance(item, dict):
        return item.get("process", "print")
    return getattr(item, "process", "print")


def process_spec(item) -> ProcessSpec:
    name = _proc_name(item)
    if name not in PROCESSES:
        raise ValueError(f"Unknown process {name!r}. Valid: {', '.join(VALID_PROCESSES)}")
    return PROCESSES[name]


def is_reference(item) -> bool:
    return process_spec(item).canonical == "reference"


def is_physical(item) -> bool:
    return not is_reference(item)


def is_manufactured(item) -> bool:
    return process_spec(item).manufactured


def is_printable(item) -> bool:
    return process_spec(item).bed_layout


def needs_overhang_check(item) -> bool:
    return process_spec(item).overhang_check


def exports_stl(item) -> bool:
    return process_spec(item).export_stl


def is_locked_ref(item) -> bool:
    return bool(item.get("locked") if isinstance(item, dict) else getattr(item, "locked", False))


def is_keepout(item) -> bool:
    return bool(item.get("keepout") if isinstance(item, dict) else getattr(item, "keepout", None))


# The words -------------------------------------------------------------------------------------------


def _closed(mesh):
    """A mirrored solid is turned inside out, but it is still a solid."""
    return bool(mesh.is_watertight and mesh.is_winding_consistent and mesh.volume)


def numbers(values, count, name):
    if isinstance(values, (str, bytes)):
        found = ()
    else:
        try:
            found = tuple(math.nan if isinstance(v, (bool, str, bytes)) else float(v) for v in values)
        except (TypeError, ValueError):
            found = ()
    if len(found) != count or not all(map(math.isfinite, found)):
        raise ValueError(f"{name} must be {'a finite number' if count == 1 else f'{count} finite numbers'}")
    return found


_numbers = numbers


def placement(place, name="place"):
    """A checked 4 × 4 matrix that turns and moves a shape, but never scales or mirrors it. None if it leaves it where it is."""
    if place is None:
        return None
    if hasattr(place, "wrapped"):
        moved = place.wrapped.Transformation()
        place = [*([moved.Value(i, j) for j in range(1, 5)] for i in range(1, 4)), [0, 0, 0, 1]]
    try:
        place = np.array(place, float)
    except (TypeError, ValueError):
        place = np.zeros(0)
    if place.shape != (4, 4) or not np.allclose(place[3], (0, 0, 0, 1)) or not np.allclose(
            place[:3, :3] @ place[:3, :3].T, np.eye(3), atol=1e-6) or np.linalg.det(place[:3, :3]) < 0:
        raise ValueError(f"{name} must be a 4 × 4 matrix, or a cq.Location, that only turns and moves the shape")
    return None if (place == np.eye(4)).all() else place


def weight(mesh, density):
    """In g. A mesh that is not closed counts as half of its bounding box."""
    volume = abs(float(mesh.volume)) if _closed(mesh) else float(np.prod(mesh.extents)) / 2
    # A flat sheet would weigh nothing, and no centre of mass can be averaged from that.
    return max(volume, 1e-3) * density / 1000


@dataclass(frozen=True, eq=False)
class Body:
    """One part in mm and g: its shape as it was made, and where that shape stands in the assembly.

    `rest` may be an open surface, such as a cut of cloth, whose mass has to be stated.
    """

    id: str
    rest: trimesh.Trimesh
    place: np.ndarray | None = None  # 4 × 4. None: the rest shape is already in assembly coordinates
    material: str = ""
    mass: float | None = None  # None: by the density of the material
    process: str = "print"
    locked: bool = False
    source_path: str | None = None
    source_sha256: str | None = None
    keepout: dict | None = None

    def __post_init__(self):
        object.__setattr__(self, "place", placement(self.place, f"{self.id}: place"))
        if self.mass is None:
            if not _closed(self.rest):
                raise ValueError(f"{self.id}: an open surface has no volume to weigh. State its mass in g")
            object.__setattr__(self, "mass", weight(self.rest, materials.density(self.material)))
        mass, = numbers([self.mass], 1, f"{self.id}: mass")
        if mass <= 0:
            raise ValueError(f"{self.id}: mass must be positive, in grams")
        object.__setattr__(self, "mass", mass)

    @classmethod
    def of(cls, part):
        """A part of load(), whose mesh is in assembly coordinates."""
        mass = part.get("mass_g")
        return cls(
            part["id"], part["mesh"], material=part.get("material") or "",
            mass=weight(part["mesh"], part["density"]) if mass is None else mass,
            process=part.get("process", "print"),
            locked=bool(part.get("locked", False)),
            source_path=part.get("sourcePath"),
            source_sha256=part.get("sourceSha256"),
            keepout=part.get("keepout"),
        )

    @cached_property
    def shape(self):
        """In assembly coordinates."""
        return self.rest if self.place is None else self.rest.copy().apply_transform(self.place)

    @property
    def com(self):
        if _closed(self.rest):
            center = np.asarray(self.rest.center_mass, float)
        else:
            try:
                center = np.asarray(self.rest.centroid, float)
            except ValueError:
                center = self.rest.bounds.mean(axis=0)
        return center if self.place is None else self.place[:3, :3] @ center + self.place[:3, 3]

    @property
    def inertia(self):
        """3 × 3 around the centre of mass in g·mm², along the assembly axes."""
        if _closed(self.rest):
            props = self.rest.mass_properties
            own = np.asarray(props.inertia) / float(props.volume) * self.mass
        else:
            squares = self.rest.extents**2
            own = np.diag(squares.sum() - squares) * self.mass / 12
        return own if self.place is None else self.place[:3, :3] @ own @ self.place[:3, :3].T


@dataclass(frozen=True)
class Site:
    """A place on a body, in assembly coordinates: a point, or a region of its surface.

    Without `near` and `touch`, a region is the outermost flat face in the direction of `normal`, and `patch` bounds it
    with its lower and upper corner. `near` is (point, radius), and `touch` names the other body that lies against it.
    `normal` and `x_axis` say how something sits there, such as a screen, and `net` which net of the board ends there.
    """

    body: str
    at: tuple | None = None
    normal: tuple | None = None
    x_axis: tuple | None = None
    patch: tuple | None = None
    near: tuple | None = None
    touch: str | None = None
    net: str | None = None

    def __post_init__(self):
        for key in ("at", "normal", "x_axis"):
            if getattr(self, key) is not None:
                vec = _numbers(getattr(self, key), 3, f"{self.body}: {key}")
                if key in ("normal", "x_axis") and float(np.linalg.norm(vec)) < 1e-9:
                    raise ValueError(f"{self.body}: {key} must not be zero")
                object.__setattr__(self, key, vec)
        if sum(getattr(self, key) is not None for key in ("patch", "near", "touch")) > 1:
            raise ValueError(f"{self.body}: a place is bounded by corners, near= or touch=, not by several of them")
        if self.patch is not None:
            if not isinstance(self.patch, (tuple, list)) or len(self.patch) != 2:
                raise ValueError(f"{self.body}: patch must be two 3D corners")
            object.__setattr__(self, "patch", tuple(_numbers(corner, 3, f"{self.body}: a corner") for corner in self.patch))
        if self.near is not None:
            point, radius = self.near if isinstance(self.near, (tuple, list)) and len(self.near) == 2 else (None, None)
            radius, = numbers([radius], 1, f"{self.body}: the radius of near=(point, radius)")
            if radius <= 0:
                raise ValueError(f"{self.body}: the radius of near=(point, radius) must be positive")
            object.__setattr__(self, "near", (numbers(point, 3, f"{self.body}: the point of near=(point, radius)"), radius))

    def data(self):
        return {key: value for key, value in vars(self).items() if value is not None}


KINDS = ("joint", "seam", "load", "contact")


@dataclass(frozen=True)
class Relation:
    """What ties site `a` to site `b` or to the ground.

    - joint: how `a` may move against `b`. The value has the `kind` and what else d.joint() says. "fixed" and "free" are
      the joints that leave nothing and everything open. A joint that `follows` another one is geared to it. Without a
      kind, the value is the motion that d.move() or d.track() prescribes along the drive of the design.
    - seam: pairs of points of two sheets that are sewn together.
    - load: a force in N, or a pressure in MPa as dict(pressure=...).
    - contact: two surfaces that meet as designed. All parts can touch anyway, so only name what that does not say.

    With `study`, it holds only in that strength study, counted from 1.
    """

    kind: str
    a: Site
    b: Site | str = GROUND
    value: object = None
    study: int | None = None

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError(f"The kind of a relation must be one of {', '.join(KINDS)}, not {self.kind!r}")
        if self.kind == "joint" and not isinstance(self.value, dict):
            raise ValueError('A joint needs a value that says how it moves, such as {"kind": "fixed"}')

    @property
    def motion(self):
        """What d.move() or d.track() said, or None."""
        if self.kind != "joint" or "kind" in self.value:
            return None
        return dict(self.value, axis=list(self.a.normal), pivot=list(self.a.at))

    def data(self):
        found = dict(kind=self.kind, a=self.a.data(), b=self.b if self.b == GROUND else self.b.data(), value=self.value,
                     study=self.study)
        return {key: value for key, value in found.items() if value is not None}

    @classmethod
    def of(cls, data):
        return cls(**{**data, "a": Site(**data["a"]), "b": data["b"] if data["b"] == GROUND else Site(**data["b"])})


@dataclass(frozen=True)
class State:
    """Where things are at one time: a named pose, one moment of a prescribed motion, of a physics run or of another solver.

    `place` maps a part to its pose, as in the frames of t3build-trajectory-v1: dict(origin in mm, quat as w, x, y, z), both
    relative to the assembly. `q` maps a joint to its angle in degrees or its travel in mm. What is left out is as assembled.
    """

    t: float = 0.
    place: dict = field(default_factory=dict)
    q: dict = field(default_factory=dict)
    name: str = ""

    def data(self):
        return dict(t=self.t, **{key: value for key, value in (("parts", self.place), ("q", self.q), ("name", self.name)) if value})

    @classmethod
    def of(cls, frame):
        """Of a stored state, or of a frame of a trajectory, of try_physics.json or of the live stream."""
        q = frame.get("q") or {name: joint["q"] for name, joint in (frame.get("joints") or {}).items() if "q" in joint}
        return cls(frame.get("t", 0.), frame.get("parts") or frame.get("poses") or {}, q, frame.get("name", ""))


def pose_of(matrix) -> dict:
    """A 4 × 4 matrix as a pose of State.place."""
    quat = trimesh.transformations.quaternion_from_matrix(matrix)
    return dict(origin=np.asarray(matrix)[:3, 3].tolist(), quat=quat.tolist())


def swept(parts, t) -> State:
    """Where d.move() and d.track() put their parts at a share of the stroke, 0 to 1."""
    from .geometry import at

    return State(t, {p["id"]: pose_of(at(p["motion"], t)) for p in parts if p.get("motion")})


# What design.py says, as relations ---------------------------------------------------------------------


def face(body, selector) -> Site:
    """The place that `fixed=` or `loaded=` of d.stress() names."""
    if isinstance(selector, dict) and len({"near", "touch"} & set(selector)) == 1 and set(selector) <= {"near", "touch", "normal"}:
        normal = selector.get("normal")
        return Site(body, **{**selector, "normal": _face_normal(normal) if isinstance(normal, str) else normal})
    side, *corners = [selector] if isinstance(selector, (str, dict)) else selector
    return Site(body, normal=_face_normal(side), patch=tuple(corners) or None)


def face_text(selector):
    """What people read for a place that no face names, in any language: a point with its radius, or the other part."""
    if not isinstance(selector, dict):
        return selector
    if "touch" in selector:
        return f"↔ {selector['touch']}"
    point, radius = selector["near"]
    return f"({', '.join(f'{v:g}' for v in point)}) ± {radius:g} mm"


def _face_normal(side):
    if side not in ("+x", "-x", "+y", "-y", "+z", "-z"):
        raise ValueError('Fixed and loaded faces must be +/-x, +/-y or +/-z, dict(near=(point, radius)) or dict(touch="part")')
    normal = [0, 0, 0]
    normal["xyz".index(side[1])] = 1 if side[0] == "+" else -1
    return normal


def relations_of(parts=(), studies=(), robot=None) -> list[Relation]:
    """What d.base, d.fix, d.joint and d.couple say, then d.move and d.track, then d.stress.

    `robot` is the graph of Design.robot_spec(). Reports before schema 2 stored the same three forms and no relations.
    Several children of one joint are fixed to the first of them.
    """
    found, fixed = [], {"kind": "fixed"}
    if robot:
        if robot["base"]:
            found.append(Relation("joint", Site(robot["base"]["part"]), value={"kind": "free"} if robot["base"]["free"] else fixed))
        found += [Relation("joint", Site(pair["a"]), Site(pair["b"]), fixed) for pair in robot["fixes"]]
        leaders = {c["child"]: (idx, {"joint": c["parent"], "ratio": c["ratio"]}) for idx, c in enumerate(robot["couples"])}
        joint_order = [leaders[j["name"]][0] for j in robot["joints"] if j["name"] in leaders]
        keep_order = joint_order != sorted(joint_order)
        for joint in robot["joints"]:
            value = dict(joint)
            (first, *others), parent = value.pop("child"), value.pop("parent")
            where = dict(at=value.pop("at"), normal=value.pop("axis"))
            if value["name"] in leaders:
                idx, follow = leaders[value["name"]]
                value["follows"] = {**follow, "order": idx} if keep_order else follow
            found += [Relation("joint", Site(key), Site(first), fixed) for key in others]
            found.append(Relation("joint", Site(first, **where), GROUND if parent == GROUND else Site(parent, **where), value))
    for part in parts:
        motion = dict(part.get("motion") or {})
        if {"axis", "pivot"} <= set(motion):  # very old versions describe a motion in another way
            where = dict(at=motion.pop("pivot"), normal=motion.pop("axis"))
            found.append(Relation("joint", Site(part["id"], **where), value=motion))
    for number, case in enumerate(studies, 1):
        if "fixed" in case:
            found += [Relation("joint", face(case["id"], case["fixed"]), value=fixed, study=number),
                      Relation("load", face(case["id"], case["loaded"]), value=list(case["force"]), study=number)]  # fmt: skip
    return found


# The scene and its two files -----------------------------------------------------------------------------


@dataclass
class Scene:
    """Bodies and what ties them together. `states` are its named poses. Solvers that are not part of T3 Build can use it alone."""

    bodies: list = field(default_factory=list)
    relations: list = field(default_factory=list)
    states: list = field(default_factory=list)
    sensors: list = field(default_factory=list)  # dict(name, part, kind, at) of d.sensor()
    gravity: tuple = GRAVITY

    def data(self):
        """Its keys in report.json. What says nothing is left out."""
        found = dict(relations=[r.data() for r in self.relations], states=[s.data() for s in self.states], sensors=self.sensors,
                     world={} if tuple(self.gravity) == GRAVITY else {"gravity": list(self.gravity)})
        return {key: value for key, value in found.items() if value}

    @property
    def robot(self):
        """What d.base(), d.joint() and the words around them declared, or None for a design without them."""
        ties = [r for r in self.relations if r.kind == "joint" and r.study is None and r.motion is None]
        return dict(relations=ties, states=self.states, sensors=self.sensors) if ties or self.states or self.sensors else None

    def save(self, files: Path):
        """Both files, for a scene that no design.py made. A build writes a longer report.json itself."""
        save(files, self.bodies)
        parts = [dict(id=b.id, material=b.material, mass_g=b.mass) for b in self.bodies]
        (Path(files) / "report.json").write_text(json.dumps(dict(schema=SCHEMA, parts=parts, **self.data()), ensure_ascii=False,
                                                            allow_nan=False, indent=2) + "\n", encoding="utf-8")  # fmt: skip

    @classmethod
    def read(cls, files: Path):
        """A saved scene, or the `files` folder of a published version."""
        report = json.loads((Path(files) / "report.json").read_text(encoding="utf-8"))
        shapes, meta, bodies = _rests(Path(files)), _stated(report), []
        for p in report["parts"]:
            rest, place = shapes[p["id"]]
            pm = meta.get(p["id"], {})
            merged = {**p, **pm}
            mass = merged.get("mass_g")
            if mass is None and p.get("density"):
                mass = weight(rest, p["density"])
            bodies.append(Body(
                p["id"], rest, place, p.get("material") or "", mass,
                process=p.get("process", "print"),
                locked=bool(merged.get("locked", False)),
                source_path=merged.get("sourcePath"),
                source_sha256=merged.get("sourceSha256"),
                keepout=merged.get("keepout"),
            ))
        return cls(bodies, **_understood(report))


def _understood(report) -> dict:
    """What a report.json of any schema says about the scene beyond its bodies."""
    if report.get("schema", 1) >= SCHEMA:
        relations = [Relation.of(r) for r in report.get("relations", [])]
        states, sensors = [State.of(s) for s in report.get("states", [])], report.get("sensors", [])
    else:
        robot = report.get("robot")
        relations = relations_of(report.get("parts", []), report.get("studies", []), robot)
        states = [State(q=q, name=name) for name, q in robot["poses"].items()] if robot else []
        sensors = robot["sensors"] if robot else []
    return dict(relations=relations, states=states, sensors=sensors, gravity=tuple(report.get("world", {}).get("gravity", GRAVITY)))


def _stated(report):
    """Part id -> mass_g, collide and weighed. Parts of a design that says nothing about them are missing."""
    return (report.get("robot") or report).get("partMeta", {})


def save(files: Path, bodies):
    """The shapes of all bodies. A rest shape that several of them share is written once, next to the place of each."""
    arrays, known = {}, {}
    for body in bodies:
        points, faces = np.asarray(body.rest.vertices, "<f4"), np.asarray(body.rest.faces, "<u4")
        first = known.setdefault(hashlib.sha256(points.tobytes() + faces.tobytes()).digest(), body.id)
        if first == body.id:
            arrays[body.id + ".vertices"], arrays[body.id + ".faces"] = points, faces
        else:
            arrays[body.id + ".rest"] = np.array(first)
        if body.place is not None:
            arrays[body.id + ".place"] = body.place
    np.savez_compressed(Path(files) / GEOMETRY, **arrays)


def _rests(files):
    """Part id -> (rest shape, place or None)."""
    with np.load(files / GEOMETRY) as data:
        names, own = set(data.files), {}
        for key in data.files:
            if key.endswith(".faces"):
                own[key[: -len(".faces")]] = trimesh.Trimesh(data[key[: -len("faces")] + "vertices"], data[key], process=False)
        shared = {key[: -len(".rest")]: str(data[key]) for key in data.files if key.endswith(".rest")}
        return {key: (own[shared.get(key, key)], data[key + ".place"] if key + ".place" in names else None) for key in (*own, *shared)}


def read(files: Path) -> dict:
    """Part id -> its mesh in assembly coordinates."""
    return {key: Body(key, rest, place, mass=1.).shape for key, (rest, place) in _rests(files).items()}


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
    from .geometry import evaluate_keepouts, prepare, spin_model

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

    d = Design(root, settings if settings is not None else saved_settings(root), source_root=root)
    runpy.run_path(str(src))["build"](d)
    d.finish()
    prepare(d)
    if physics and d.driver:
        d.driver["spin"] = spin_model(d)
    keepout_checks = evaluate_keepouts(d.parts)
    boxes = np.array([p.mesh.bounds for p in d.parts.values() if is_physical(p)])
    report = dict(
        schema=SCHEMA, title=d.title, summary=d.summary, lang=d.language, driver=d.driver, params=d.params,
        steps=d.steps, supplies=d.supplies, notes=d.notes, checks=d.checks,
        printWarnings=getattr(d, "warnings", []), printHints=getattr(d, "print_hints", []),
        size=(boxes[:, 1].max(axis=0) - boxes[:, 0].min(axis=0)).tolist(),
        parts=[p.info for p in d.parts.values()],
        **({"keepoutChecks": keepout_checks} if keepout_checks else {}),
        **d.declared(),
    )
    return report, {p.id: p.mesh for p in d.parts.values()}


def _part(info, mesh):
    return dict(info, label=info.get("label", info["id"]), color=info.get("color", "#247572"),
                process=info.get("process", "print"), material=info.get("material", ""),
                density=float(info.get("density") or materials.density(info.get("material"))),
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
    scene, meta = Scene(**_understood(report)), _stated(report)
    motions = {r.a.body: {"motion": r.motion} for r in scene.relations if r.motion}
    return dict(
        title=report.get("title", project.name), driver=report.get("driver") or None, steps=report.get("steps", []),
        version=(version_name or ver.name) if ver else None, version_dir=ver, report=report, robot=scene.robot,
        gravity=scene.gravity, relations=scene.relations,
        parts=[_part({**p, **motions.get(p["id"], {}), **meta.get(p["id"], {})}, meshes[p["id"]])
               for p in report.get("parts", []) if p["id"] in meshes],
    )
