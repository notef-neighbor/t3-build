"""Project API. Geometry and linear distances are in mm. Z is up."""

import copy
import difflib
import itertools
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from . import materials
from .live import Live, resolve_language
from .robot import COLLISION_SHAPES, MOTOR_KEYS, SENSORS, joint_spec, one_of
from .scene import GRAVITY, GROUND, Scene, State, face, placement, relations_of


def scalar(x, key="number"):
    if isinstance(x, bool) or not isinstance(x, (float, int, np.number)) or not math.isfinite(x):
        raise ValueError(f"{key} must be a finite number")
    return float(x)


def vec(x, n=3):
    if len(x) != n:
        raise ValueError(f"Expected {n} coordinates")
    return [scalar(v) for v in x]


def uid(name):
    if not isinstance(name, str) or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_-]{0,60}", name):
        raise ValueError(f"Use a short ASCII identifier, starting with a letter: {name!r}")
    return name


def normal(x):
    x = np.array(vec(x))
    if np.linalg.norm(x) < 1e-9:
        raise ValueError("Axis cannot be zero")
    return (x / np.linalg.norm(x)).tolist()


def several(x, key):
    """One name, or a list of names without repeats."""
    names = [x] if isinstance(x, str) else list(x) if isinstance(x, (list, tuple)) else []
    if not names or not all(isinstance(name, str) for name in names):
        raise ValueError(f"{key} must be a part or a non-empty list of parts")
    if len(set(names)) != len(names):
        raise ValueError(f"{key} names a part twice")
    return names


def solid(shape):
    if isinstance(shape, cq.Workplane):
        values = shape.vals()
        if len(values) != 1:
            raise ValueError(f"Expected one shape per instance, found {len(values)}")
        shape = values[0]
    if isinstance(shape, trimesh.Trimesh):
        return shape.copy()
    count = len(shape.Solids()) if isinstance(shape, cq.Shape) and not shape.isNull() else 0
    if count != 1:
        raise ValueError(
            f"Each part must be exactly one solid or one mesh, found {count}"
            + (
                ". A union that does not touch or a cut through the body leaves loose pieces"
                * (count > 1)
            )
        )
    return shape.Solids()[0]


def placed(shape, place):
    if isinstance(shape, trimesh.Trimesh):
        return shape.copy().apply_transform(place)
    x, _, z, origin = (tuple(column) for column in place[:3].T)
    return shape.moved(cq.Location(cq.Plane(origin, x, z)))


@dataclass
class Part:
    id: str
    shape: object  # in assembly coordinates
    label: str
    color: str
    material: str
    process: str
    density: float
    explode: list
    print_rot: list
    note: str
    metallic: float
    roughness: float
    weighed: bool = True  # nobody named the density of a bought part
    motion: dict = field(default_factory=dict)
    mesh: object = None
    info: dict = field(default_factory=dict)
    mass_g: float = None  # as weighed. It decides the density
    collide: str = "hull"
    assumed: bool = False  # neither a density nor a mass was stated
    rest: object = None  # the shape before `place` moved it. None for a part that was made where it stands
    place: np.ndarray = None
    body: object = None  # its scene.Body, after geometry.prepare()

    def weigh(self, volume=None):
        """Everything that computes a mass reads the density, so let it lead to the stated mass."""
        if self.mass_g is not None:
            if volume is None:
                mesh = isinstance(self.shape, trimesh.Trimesh)
                volume = abs(float(self.shape.volume if mesh else self.shape.Volume()))
            if volume > 1e-8:  # prepare() refuses anything smaller
                self.density = self.mass_g * 1000 / volume


def driver_spec(label, span, unit, seconds, loop, samples, description):
    if (
        scalar(span) <= 0
        or scalar(seconds) <= 0
        or not isinstance(samples, int)
        or not 2 <= samples <= 181
    ):
        raise ValueError("Use a positive stroke, time and 2–181 integer samples")
    return {
        "label": label,
        "span": span,
        "unit": unit,
        "seconds": seconds,
        "loop": bool(loop),
        "description": description,
    }


def movement(slide=(0, 0, 0), axis=(0, 0, 1), pivot=(0, 0, 0), degrees=0):
    return {"slide": vec(slide), "axis": normal(axis), "pivot": vec(pivot), "degrees": scalar(degrees)}


def path_motion(poses, axis=(0, 0, 1), pivot=(0, 0, 0)):
    """Piecewise linear angles and offsets in world space. Cases begin assembled."""
    frames = [vec(p, 5) for p in poses]
    if (
        not 2 <= len(frames) <= 181
        or frames[0] != [0.0] * 5
        or frames[-1][0] != 1
        or any(a[0] >= b[0] for a, b in itertools.pairwise(frames))
    ):
        raise ValueError("Supply 2–181 increasing [t,deg,dx,dy,dz] frames, from all zeros to t=1")
    return {"axis": normal(axis), "pivot": vec(pivot), "frames": frames}


class Scenario:
    """Independent test of the same assembled geometry."""

    def __init__(self, label, span=100, *, unit="%", seconds=6, loop=False, samples=17, description=""):
        self.driver = driver_spec(label, span, unit, seconds, loop, samples, description)
        self.motions = {}
        self.samples = samples

    def move(self, key, **kwargs):
        self.motions[key] = movement(**kwargs)

    def track(self, key, poses, **kwargs):
        self.motions[key] = path_motion(poses, **kwargs)


def validate_motion(driver, motions, parts):
    if not motions or not driver or not any(parts[k].process != "reference" for k in motions):
        raise ValueError("A drive or scenario requires motion for at least one physical part")
    for k, m in motions.items():
        if k not in parts:
            raise ValueError(f"Unknown moving part {k}")
        deg, *end = m["frames"][-1][1:] if "frames" in m else [m["degrees"], *m["slide"]]
        if driver["loop"] and (abs(math.remainder(deg, 360)) > 1e-8 or any(abs(v) > 1e-8 for v in end)):
            raise ValueError(
                f"{k}: a loop has to end where it began, but this part ends at {deg:g}°"
                + (f", shifted by {end}" if any(end) else "")
                + ". Let the drive run until every part has made whole turns, or leave out loop=True"
            )


class Design:
    def __init__(self, root: Path, settings: dict, recorder=None, preview=False):
        self.root = root
        self.settings = settings
        self.recorder = recorder
        self.preview = preview
        self.sketched = {e.get("part"): None for e in settings.get("sketches", [])}
        self.lang = None
        # During publication root is the source snapshot. The recorder owns the project session.
        self._session_lang = (recorder.live if recorder else Live(root)).language()
        self.title, self.summary = "Untitled", ""
        self.bed = None
        self.gap = 5.0
        self.params, self.parts = {}, {}
        self.steps, self.checks, self.notes, self.supplies = [], [], [], []
        self.studies = []
        self.clearances = []
        self.printing = {}
        self.driver = {}
        self.scenes = []
        self.spin_settings = None
        self.robot = {"base": None, "joints": {}, "fixes": [], "couples": [], "poses": {}, "sensors": {}}
        self.gravity = GRAVITY
        self.obstacle = None  # why this could not be published yet
        self.samples = 9
        self.view = [0.86, -1.35, 1.05]
        self.tolerance = 0.055
        self.angle = 0.13

    @property
    def language(self):
        """Reconsider the text as parts and assembly steps are added."""
        texts = [
            self.title,
            self.summary,
            *(p.label for p in self.parts.values()),
            *(p.get("label", "") for p in self.params.values()),
            *(s.get("text", "") if isinstance(s, dict) else str(s) for s in self.steps),
        ]
        return resolve_language(self.lang, self._session_lang, texts)

    def t(self, zh, en, ja=None):
        lang = self.language
        if lang == "zh":
            return zh
        if lang == "ja" and ja is not None:
            return ja
        return en

    def param(self, key, default, low, high, *, label=None, unit="mm", step=0.1, integer=False):
        uid(key)
        if key in self.params:
            raise ValueError(f"Duplicate parameter {key}")
        # A value set by hand wins. Otherwise a new default in the code takes effect right away.
        pinned = self.settings.get("pinned")
        saved = self.settings.get("params", {})
        v = scalar(saved.get(key, default) if pinned is None or key in pinned else default, key)
        if not scalar(low) <= v <= scalar(high) or (integer and v != int(v)) or scalar(step) <= 0:
            raise ValueError(
                f"{label or key} = {v:g} outside {low} – {high} {unit}"
                + (" (integer required)" if integer else "")
            )
        v = int(v) if integer else v
        self.params[key] = {
            "value": v,
            "default": default,
            "min": low,
            "max": high,
            "step": 1 if integer else step,
            "label": label or key,
            "unit": unit,
            "integer": integer,
        }
        return v

    def part(
        self,
        key,
        shape,
        *,
        label=None,
        color="#4e8c89",
        material=None,
        process="print",
        density=None,
        explode=(0, 0, 0),
        print_rot=(0, 0, 0),
        note="",
        metallic=0.06,
        roughness=0.44,
        mass=None,
        collide="hull",
        place=None,
    ):
        """`mass` is the weight in grams and wins over the density, which wins over that of the material.

        `collide` is the shape for contacts. `place` is a 4 × 4 matrix or a cq.Location that moves the shape to where it
        stands in the assembly. Parts that share one shape and only differ in their place are meshed and stored once.
        """
        uid(key)
        if key.lower() in (s.lower() for s in self.parts):
            raise ValueError(f"Duplicate part {key}")
        if not re.fullmatch(r"#[\da-fA-F]{6}", color) or process not in (
            "print",
            "cut",
            "buy",
            "reference",
        ):
            raise ValueError(f"{key}: invalid color or fabrication process")
        if material is None:
            material = "PLA" if process == "print" else ""
        if (
            (density is not None and scalar(density) <= 0)
            or not 0 <= scalar(metallic) <= 1
            or not 0 <= scalar(roughness) <= 1
        ):
            raise ValueError(f"{key}: check density, metalness and roughness")
        if mass is not None and scalar(mass, f"{key}: mass") <= 0:
            raise ValueError(f"{key}: mass must be positive, in grams")
        one_of(collide, COLLISION_SHAPES, f"{key}: collide")
        place = placement(place, f"{key}: place")
        try:
            body = solid(shape)
        except ValueError as exc:
            raise ValueError(f"{key}: {exc}") from exc
        self.parts[key] = Part(
            key,
            body if place is None else placed(body, place),
            label or key,
            color,
            material,
            process,
            materials.density(material) if density is None else density,
            vec(explode),
            vec(print_rot),
            note,
            metallic,
            roughness,
            weighed=density is not None or mass is not None or process == "print",
            mass_g=None if mass is None else float(mass),
            collide=collide,
            assumed=density is None and mass is None,
            rest=None if place is None else body,
            place=place,
        )
        self.parts[key].weigh()
        if key in self.sketched:
            self.sketched[key] = shape
        elif self.recorder:
            self.recorder.part(self.parts[key], shape)
        return self.parts[key]

    def check(self, label, value, *, minimum=None, maximum=None, unit="mm", note=""):
        value = scalar(value)
        if minimum is None and maximum is None:
            raise ValueError("A design check needs a bound")
        ok = (minimum is None or value >= scalar(minimum) - 1e-8) and (
            maximum is None or value <= scalar(maximum) + 1e-8
        )
        self.checks.append(
            {
                "label": label,
                "value": value,
                "min": minimum,
                "max": maximum,
                "unit": unit,
                "ok": ok,
                "note": note,
            }
        )
        if not ok and not self.preview:
            bounds = [
                f"≥ {minimum:g}" if minimum is not None else "",
                f"≤ {maximum:g}" if maximum is not None else "",
            ]
            wanted = " and ".join(filter(None, bounds))
            raise ValueError(f"{label} = {value:g} {unit}, expected {wanted}. {note}".strip())

    def clearance(self, first, second, minimum, *, label=None, maximum=None):
        """Minimum distance in the assembled position, evaluated AFTER all sketch edits."""
        self.clearances.append((first, second, minimum, maximum, label))

    def print_setup(self, key, *, walls=3, infill=20, layer=0.2):
        if (
            self.parts[key].process != "print"
            or type(walls) is not int
            or not 1 <= walls <= 100
            or not 0 <= scalar(infill) <= 100
            or not 0.01 <= scalar(layer) <= 2
        ):
            raise ValueError("Check wall count, infill percent, layer height and print process")
        self.printing[key] = {"walls": walls, "infill": infill, "layer": layer}

    def step(self, text, *part_ids):
        self.steps.append({"text": text, "parts": list(part_ids)})

    def drive(self, label, span, *, unit="°", seconds=6, loop=False, samples=9, description=""):
        self.driver = driver_spec(label, span, unit, seconds, loop, samples, description)
        self.samples = samples

    def move(self, key, **kwargs):
        self.parts[key].motion = movement(**kwargs)

    def track(self, key, poses, **kwargs):
        self.parts[key].motion = path_motion(poses, **kwargs)

    def scenario(self, *args, **kwargs):
        scene = Scenario(*args, **kwargs)
        self.scenes.append(scene)
        return scene

    def spin(self, *, impulse, damping):
        """Single generalized coordinate. Angular impulse N m s, viscous drag N m s/rad."""
        if scalar(impulse) <= 0 or scalar(damping) <= 0:
            raise ValueError("Use positive angular impulse and damping")
        self.spin_settings = {"impulse": impulse, "damping": damping}

    def world(self, *, gravity):
        """What holds everywhere. `gravity` is in m/s² along x, y and z, such as (0, 0, -1.62) on the moon or (0, 0, 0) in orbit."""
        self.gravity = tuple(vec(gravity))

    def stress(self, key, *, fixed, loaded, force, young=None, poisson=None, size=3, material=None, label=None, fix_label="",
               load_label=""):
        """The strength of one part under one load, solved by build.

        `fixed` and `loaded` are an outermost flat face like "-x", bounded as in ["+z", [xmin,ymin,zmin], [xmax,ymax,zmax]],
        the surface around a point as dict(near=((x, y, z), radius)), or where another part lies against this one as
        dict(touch="part"). Stiffness and strength come from the material of the part, or from `material` to try another
        one. `young` in MPa and `poisson` win over both.

        `fix_label` and `load_label` name the two patches for people, such as "Wall" and "Motor".
        """
        names = {"fix_label": fix_label, "load_label": load_label}
        if not all(isinstance(name, str) for name in names.values()):
            raise ValueError(f"{key}: fix_label and load_label must be text")
        part = self.parts[self._robot_part(key, "stress")]
        name = part.material if material is None else material
        known = materials.find(name)
        if young is None:
            if known is None or known.young is None:
                raise ValueError(f"{key}: no stiffness is known for the material {name!r}. Set young= in MPa, or material= to one of "
                                 + materials.knowing("young"))
            young, poisson = known.young, known.poisson if poisson is None else poisson
        for selector in (fixed, loaded):
            face(key, selector)
        self.studies.append(
            {
                "id": key,
                "fixed": fixed,
                "loaded": loaded,
                "force": vec(force),
                "young": scalar(young),
                "poisson": scalar(.33 if poisson is None else poisson),
                "size": scalar(size),
                "label": label or part.label,
                **({} if material is None else {"material": material}),
                **{k: name.strip() for k, name in names.items() if name.strip()},
            }
        )

    study = stress

    # A robot is a graph of parts and joints, in assembly coordinates: mm, degrees and grams. Entries keep the
    # argument names of robot.AssemblyGraph, so that each of them can be passed on as it is.

    def base(self, part, *, free=False):
        """The part that carries the rest: fixed in space, or free to move and fall."""
        if not isinstance(free, bool):
            raise ValueError("base: free must be True or False")
        if self.robot["base"]:
            raise ValueError(f"The base is already {self.robot['base']['part']}. Call base() once")
        self.robot["base"] = {"part": self._robot_part(part, "base"), "free": free}

    def joint(self, name, parent, child, *, kind="hinge", axis="z", at=(0, 0, 0), limits=None, motor=None,
              damping=0.0, frictionloss=0.0, armature=None, stiffness=0.0, springref=0.0):
        """Let `child`, one part or a list that moves as one, move against `parent`.

        `at` is a point on the axis. Limits are degrees or mm from the assembled pose. A motor is
        dict(volts=, stall_nm=, rpm=) on a hinge, dict(volts=, stall_n=, mm_s=) on a slide, the name of a motor
        preset, or what its data sheet says: dict(volts=, kt=, r=, gear=1, eff=1, rotor=None, i_peak=None, i_cont=None)
        with kt in N·m/A (N/A on a slide), r in Ω, rotor in kg·m² and currents in A. `armature` is the rotor inertia
        at the output in kg·m² or kg. None lets the compiler estimate it for a motor. 0 adds nothing, for a rotor that is
        a part itself, such as a reaction wheel. A spring of `stiffness` in N·m/rad or N/m pulls towards `springref`,
        in degrees or mm, which may lie beyond the limits.
        """
        uid(name)
        if name in self.robot["joints"]:
            raise ValueError(f"Duplicate joint {name}")
        if parent != GROUND:
            self._robot_part(parent, name)
        children = [self._robot_part(key, name) for key in several(child, f"{name}: child")]
        if parent in children:
            raise ValueError(f"{name}: {parent} cannot be both parent and child")
        spec = joint_spec(name, kind, axis, at, limits, motor, damping, frictionloss, armature, stiffness, springref)
        self.robot["joints"][name] = {**spec, "parent": parent, "child": children}

    def fix(self, a, b):
        """Make part `a` and part `b`, or every part of the list `b`, one rigid piece."""
        self._robot_part(a, "fix")
        others = [self._robot_part(key, "fix") for key in several(b, "fix: b")]
        if a in others:
            raise ValueError(f"fix: {a} cannot be fixed to itself")
        self.robot["fixes"] += [{"a": a, "b": key} for key in others]

    def couple(self, child_joint, parent_joint, *, ratio=1.0):
        """Gear one joint to another: degrees or mm of the child per degree or mm of the parent."""
        for name in (child_joint, parent_joint):
            self._robot_joint(name, "couple")
        if scalar(ratio, f"{child_joint}: ratio") == 0:
            raise ValueError(f"{child_joint}: ratio must not be zero")
        leaders = {c["child"]: c["parent"] for c in self.robot["couples"]}
        if child_joint in leaders:
            raise ValueError(f"Joint {child_joint} already follows {leaders[child_joint]}")
        leader = parent_joint
        while leader != child_joint and leader in leaders:
            leader = leaders[leader]
        if leader == child_joint:
            raise ValueError(f"Joint {child_joint} would follow itself through {parent_joint}")
        self.robot["couples"].append({"child": child_joint, "parent": parent_joint, "ratio": float(ratio)})

    def pose(self, name, **joints):
        """Name a pose by joint values in degrees or mm. Joints left out stay as assembled. A robot starts in "stand"."""
        uid(name)
        if name in self.robot["poses"]:
            raise ValueError(f"Duplicate pose {name}")
        values = {}
        for key, value in joints.items():
            limits = self._robot_joint(key, f"Pose {name}")["limits"]
            values[key] = scalar(value, f"Pose {name}: {key}")
            if limits and not limits[0] - 1e-9 <= value <= limits[1] + 1e-9:
                raise ValueError(f"Pose {name}: {key} = {value:g} is outside its limits ({limits[0]:g}, {limits[1]:g})")
        self.robot["poses"][name] = values

    def sensor(self, name, part, *, kind="imu", at=(0, 0, 0)):
        """A sensor on a part, its axes along the assembly axes."""
        uid(name)
        if name in self.robot["sensors"]:
            raise ValueError(f"Duplicate sensor {name}")
        one_of(kind, SENSORS, f"{name}: kind")
        self.robot["sensors"][name] = {"name": name, "part": self._robot_part(part, name), "kind": kind, "at": vec(at)}

    def _robot_part(self, key, where):
        if isinstance(key, str) and key in self.parts:
            return key
        close = difflib.get_close_matches(str(key), self.parts, 1)
        raise ValueError(f"{where}: unknown part {key!r}. "
                         + (f"Did you mean {close[0]!r}?" if close else "Create it with part() first"))

    def _robot_joint(self, key, where):
        joint = self.robot["joints"].get(key) if isinstance(key, str) else None
        if joint is None:
            close = difflib.get_close_matches(str(key), self.robot["joints"], 1)
            raise ValueError(f"{where}: unknown joint {key!r}. "
                             + (f"Did you mean {close[0]!r}?" if close else "Declare it with joint() first"))
        if joint["kind"] not in MOTOR_KEYS:
            raise ValueError(f"{where}: {key} is a {joint['kind']} joint. Only a hinge or a slide has one value")
        return joint

    def has_robot_graph(self):
        return any(self.robot.values())

    def validate_robot_graph(self):
        """Check that every part of the graph still exists. Each word has checked the rest already."""
        graph = self.robot
        if self.has_robot_graph() and (self.driver or any(p.motion for p in self.parts.values())):
            raise ValueError("A design moves either with drive() and move(), or as a robot with base() and joint(). Use one of them")
        named = [("base", graph["base"]["part"])] if graph["base"] else []
        named += [(name, key) for name, j in graph["joints"].items() for key in (j["parent"], *j["child"]) if key != GROUND]
        named += [("fix", key) for pair in graph["fixes"] for key in pair.values()]
        named += [(name, sensor["part"]) for name, sensor in graph["sensors"].items()]
        named += [("stress", case[k]["touch"]) for case in self.studies for k in ("fixed", "loaded")
                  if isinstance(case[k], dict) and "touch" in case[k]]
        for where, key in named:
            self._robot_part(key, where)

    def robot_spec(self):
        """The robot graph as JSON data that shares nothing with this design."""
        self.validate_robot_graph()
        return copy.deepcopy({k: list(v.values()) if k in ("joints", "sensors") else v for k, v in self.robot.items()})

    def assembly(self) -> Scene:
        """This design in the words that every solver reads. It has its bodies after geometry.prepare()."""
        graph = self.robot_spec()
        return Scene([p.body for p in self.parts.values() if p.body],
                     relations_of([{"id": key, "motion": p.motion} for key, p in self.parts.items()], self.studies, graph),
                     [State(q=q, name=name) for name, q in graph["poses"].items()], graph["sensors"], self.gravity)

    def declared(self):
        """What report.json holds beyond the older keys. A design that says nothing of it adds nothing."""
        usual = {"mass_g": None, "collide": "hull", "weighed": True}
        meta = {key: {k: getattr(p, k) for k, v in usual.items() if getattr(p, k) != v} for key, p in self.parts.items()
                if p.process != "reference"}
        meta = {key: values for key, values in meta.items() if values}
        return {**({"partMeta": meta} if meta else {}), **self.assembly().data()}

    def input(self, name):
        base = (self.root / "inputs").resolve()
        p = (base / name).resolve()
        if not p.is_relative_to(base) or not p.is_file():
            raise ValueError(f"Input missing or outside inputs/: {name}")
        return p

    def density_warnings(self):
        """A sentence for each unknown material whose made parts silently weigh as much as PLA. Bought ones are reported without a weight."""
        groups = {}
        for p in self.parts.values():
            if p.assumed and p.process in ("print", "cut") and p.material.strip() and not materials.find(p.material):
                groups.setdefault(p.material.strip(), []).append(p.id)
        found, used = [], f"{materials.density():g} g/cm³"
        for material, keys in groups.items():
            names = ", ".join(keys)
            only_cut = all(self.parts[k].process == "cut" for k in keys)
            found.append(self.t(
                f"{names}：不认识材料“{material}”，也没有给出密度，" + ("报告不列重量，物理计算" if only_cut else "重量")
                + f"按 PLA 的 {used} 计算。请在 d.part() 中设置 density= 或 mass=",
                f"{names}: the material \"{material}\" is not in the table and no density is stated, so "
                + ("the report omits weight and physics assumes " if only_cut else "the weight is computed with ")
                + f"{used}, the density of PLA. Set density= or mass= in d.part()",
                f"{names}: 材料「{material}」は表に無く、密度も指定されていないため、"
                + ("レポートでは重さを未記載とし、物理計算では " if only_cut else "重さを ")
                + f"PLA の {used} で計算しています。d.part() に density= か mass= を指定してください",
            ))
        return found

    def consistent(self):
        """Do the steps and motions fit the parts? Raises what is wrong."""
        if not self.parts:
            raise ValueError("No parts defined in design.py")
        for step in self.steps:
            for key in step["parts"]:
                if key not in self.parts:
                    raise ValueError(f"Unknown part in step: {key}")
        self.validate_robot_graph()
        if any(bool(p.motion) for p in self.parts.values()) != bool(self.driver):
            raise ValueError("Use drive() and move() together")
        if self.driver:
            validate_motion(
                self.driver, {k: p.motion for k, p in self.parts.items() if p.motion}, self.parts
            )
        elif self.scenes or self.spin_settings:
            raise ValueError("Define a primary drive before using scenario() or spin()")
        for scene in self.scenes:
            validate_motion(scene.driver, scene.motions, self.parts)

    def finish(self):
        self.consistent()
        self.settings["pinned"] = self.pinned()
        from .printers import configure

        self.machine = configure(self.settings, self.bed)
        self.bed = vec(self.machine["bed"])
        self.view = normal(self.view)
        if min(self.bed) <= 0 or scalar(self.gap) < 0 or min(self.tolerance, self.angle) <= 0:
            raise ValueError("Invalid bed, gap or mesh tolerance")
        self.settings.update(params={k: v["value"] for k, v in self.params.items()}, bed=self.bed)
        colors = self.settings.get("colors", {})
        for key, col in colors.items():
            if not isinstance(col, str) or not re.fullmatch(r"#[0-9a-fA-F]{6}", col):
                raise ValueError(f"Invalid color for {key}")
            self.parts[key].color = col
        limit = self.settings.get("colorLimit", 0)
        if not isinstance(limit, int) or not 0 <= limit <= 64:
            raise ValueError("Use colorLimit = 0 (unlimited) or 1 to 64")
        allowed = self.settings.get("printIds")
        if allowed is not None and (
            not isinstance(allowed, list)
            or not allowed
            or any(k not in self.parts or self.parts[k].process != "print" for k in allowed)
        ):
            raise ValueError("Choose one or more printable parts or null for all")
        self.apply_sketches()
        self.check_clearances()

    def finish_preview(self):
        """The useful half of finish() for a design that is still being written."""
        from .printers import configure

        try:
            self.consistent()
        except ValueError as exc:
            self.obstacle = str(exc)
        self.apply_sketches()
        self.clearances = [c for c in self.clearances if c[0] in self.parts and c[1] in self.parts]
        self.check_clearances()
        self.check_solids()
        self.machine = configure(dict(self.settings), self.bed)

    def check_solids(self):
        """Hold every part against what a build asks of it, with the triangles that the recorder already has."""
        if not self.recorder:
            return
        from .geometry import measure

        for key, p in self.parts.items():
            entry, mesh = self.recorder.now[key], None
            if (self.tolerance, self.angle) == self.recorder.quality and isinstance(p.shape, cq.Shape):
                shown = self.recorder.load(entry["mesh"])
                mesh = trimesh.Trimesh(*shown.shell(), process=False) if shown else None
            try:
                entry["volume"] = measure(p, self.tolerance, self.angle, mesh)[1]
            except ValueError as exc:
                self.obstacle = self.obstacle or str(exc)

    def pinned(self):
        """Parameters set by hand to something other than the default in the code."""
        return sorted(k for k, v in self.params.items() if v["value"] != v["default"])

    def apply_sketches(self):
        for edit in self.settings.get("sketches", []):
            if edit["part"] in self.parts or not self.preview:
                self.apply_sketch(edit)
        for key, source in self.sketched.items():
            if self.recorder and key in self.parts:
                self.recorder.part(self.parts[key], source)

    def check_clearances(self):
        for a, b, lo, hi, label in self.clearances:
            sa, sb = self.parts[a].shape, self.parts[b].shape
            if not isinstance(sa, cq.Shape) or not isinstance(sb, cq.Shape):
                raise TypeError("clearance() requires CAD solids")
            self.check(
                label or f"{a} ↔ {b}",
                sa.distance(sb),
                minimum=lo,
                maximum=hi,
                note=self.t(
                    "装配状态下两个零件之间的最短距离。",
                    "Shortest distance between the two parts as assembled.",
                ),
            )

    def apply_sketch(self, e):
        """Editable closed polyline, circle or rectangle in a principal projection."""
        p = self.parts[e["part"]]
        if isinstance(p.shape, trimesh.Trimesh):
            raise TypeError("Sketches require a CAD solid")
        plane = e["plane"]
        if plane not in ("XY", "XZ", "YZ") or e["op"] not in ("cut", "add"):
            raise ValueError("Choose XY, XZ or YZ and add or cut")
        depth = scalar(e["depth"])
        if abs(depth) < 0.01:
            raise ValueError("Extrusion must have nonzero depth")
        wp = cq.Workplane(plane).workplane(offset=scalar(e["offset"]))
        pts = [tuple(vec(q, 2)) for q in e["points"]]
        if e["kind"] == "circle" and len(pts) == 2:
            wp = wp.center(*pts[0]).circle(math.dist(*pts))
        elif e["kind"] == "rect" and len(pts) == 2:
            (x, y), (a, b) = pts
            wp = wp.center((x + a) / 2, (y + b) / 2).rect(abs(x - a), abs(y - b))
        elif e["kind"] == "polygon" and 3 <= len(pts) <= 128:
            from shapely.geometry import Polygon

            poly = Polygon(pts)
            if not poly.is_valid or poly.area < 1e-6:
                raise ValueError("Invalid sketch polygon")
            wp = wp.polyline(pts).close()
        else:
            raise ValueError("Invalid sketch")
        tool = wp.extrude(depth).val()
        old = p.shape.Volume()
        p.shape = solid((p.shape.cut(tool) if e["op"] == "cut" else p.shape.fuse(tool)).clean())
        p.rest = p.place = None  # from here on it differs from the parts that it shared its shape with
        if abs(old - p.shape.Volume()) < 1e-6:
            raise ValueError(f"{p.label}: sketch has no effect, check its plane, offset and depth")
        p.weigh()
