"""Assembly graph of rigid parts and joints, compiled to one canonical MJCF model.

    Robot = Graph(parts, joints) + Ports(motors, sensors)

Users write a graph in assembly coordinates: every part where the CAD model shows it, lengths in mm,
angles in degrees, masses in grams. The compiler chooses the tree that a solver needs. In the
assembled pose no link frame is rotated, so each transform is a subtraction:

    link origin      o     the position of its joint
    body position    o - o_parent
    mesh position    -o
    pose of a part   xpos - R @ o, which is where its CAD frame lies now

Live physics, batch runs and exports all read the string `CompiledRobot.xml`. URDF is derived from the
same tables and holds less, see `urdf_losses`.
"""

from __future__ import annotations

import hashlib
import itertools
import json
import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import materials
from .answer import Say
from .scene import GRAVITY, GROUND, Body

AXES = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1), "-x": (-1, 0, 0), "-y": (0, -1, 0), "-z": (0, 0, -1)}
COLLISION_SHAPES = ("hull", "sdf", "box", "capsule", "none")
JOINT_KINDS = ("hinge", "slide", "ball", "fixed")
MOTOR_KEYS = {"hinge": ("stall_nm", "rpm"), "slide": ("stall_n", "mm_s")}  # force and speed at the output
ELECTRIC = ("kt", "r", "gear", "eff", "rotor", "i_peak", "i_cont")  # the other way to describe a motor, from its data sheet
# Kind -> MJCF tag, name and size of each signal. The unit of an encoder is that of its joint.
SENSORS = {
    "imu": (("gyro", "gyro", "rad/s", 3), ("accelerometer", "accelerometer", "m/s²", 3), ("framequat", "quat", "quaternion wxyz", 4)),
    "force": (("force", "force", "N", 3),), "torque": (("torque", "torque", "N·m", 3),), "touch": (("touch", "touch", "N", 1),),
    "encoder": (("jointpos", "position", "", 1), ("jointvel", "velocity", "/s", 1)),
}  # fmt: skip
TARGETS = ("warp", "mjx-jax")  # MuJoCo Warp takes the model as it is
FORMAT = "t3build-robot-v1"

# Constraints that act as rigid at steps up to 2 ms. A shorter time constant would need smaller steps.
STIFF = dict(solref="0.004 1", solimp="0.99 0.9999 0.0001")
STIFF_LIMIT = dict(solreflimit="0.004 1", solimplimit="0.99 0.9999 0.0001")
SDF_OPTIONS = dict(sdf_iterations="12", sdf_initpoints="40")
STEP_S, SDF_STEP_S = .002, .0005  # two SDF surfaces sink into each other at the coarse step
HULL_OVERLAP_MM = .1  # deeper than this, two hulls push each other apart visibly at the start
COMMON_VOLUME_MM3 = 1e-4  # below this, shared volume is rounding. The same limit as in the interference check
# Error at which a default position controller asks for the full force of its motor. At 20 degrees the
# ankles of a standing robot are softer than gravity is strong, and it falls.
FULL_FORCE_AT = dict(hinge=math.radians(5), slide=.002)
DAMPING_TIME_S = .05  # kd / kp of the default controller
# Time in which a free motor nears its top speed, which gives its rotor inertia at the output. Datasheets
# say 10 to 50 ms. Without rotor inertia, the controller acts on grams of plastic and no step is short enough.
ROTOR_TIME_S = .02
ASSEMBLED = "assembled"  # the pose without a name: every joint at 0
DEFAULT_VOLTS = 12.  # if nobody says. It sets the current of a motor, not its force or speed
# Parts that touch in a turned pose share this much by rounding alone: a hundredth of a millimetre over a square centimetre.
POSE_OVERLAP_MM3 = 1.
SENSOR_GROUP = "5"  # viewers and renderers hide this group until somebody asks for it
# Directional, so that they suit a gear as well as a humanoid.
LIGHTS = (dict(name="key", dir="-0.4 0.6 -1", diffuse="0.55 0.55 0.55", specular="0.2 0.2 0.2", castshadow="true"),
          dict(name="fill", dir="0.7 -0.3 -0.5", diffuse="0.2 0.2 0.22", specular="0 0 0", castshadow="false"))


def spaced(values):
    return " ".join(str(float(v)) for v in values)


def rgba(color):
    """The attribute of a geom or a URDF material for the "#rrggbb" of a part. Parts without a color keep that of the viewer."""
    if not re.fullmatch("#[0-9a-fA-F]{6}", color or ""):
        return {}
    return dict(rgba=" ".join(f"{int(color[i:i + 2], 16) / 255:.4g}" for i in (1, 3, 5)) + " 1")


def _principal(inertia):
    """Principal moments and the quaternion of their axes."""
    import mujoco

    moments, axes = np.linalg.eigh(inertia)
    axes[:, 2] *= np.sign(np.linalg.det(axes))
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, axes.flatten())
    return moments, quat


# --- what a joint may say, for d.joint() and for the graph ------------------------------------------


def _number(value, name, *, low=None):
    if isinstance(value, bool) or not isinstance(value, (int, float, np.number)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    if low is not None and value < low:
        raise ValueError(f"{name} must not be negative")
    return float(value)


def _vector(value, name):
    try:
        value = np.array(value, float)
        fine = value.shape == (3,) and np.isfinite(value).all()
    except (TypeError, ValueError):
        fine = False
    if not fine:
        raise ValueError(f"{name} must be three finite numbers")
    return value


def one_of(value, options, name):
    if value not in options:
        raise ValueError(f"{name} must be one of {', '.join(options)}, not {value!r}")
    return value


def motor_preset(name, key) -> dict:
    """A motor of the circuit simulation as volts, stall torque and free speed at its output."""
    from .circuit import MOTOR_PRESETS

    if key not in MOTOR_PRESETS:
        raise ValueError(f"{name}: unknown motor {key!r}. Presets: {', '.join(MOTOR_PRESETS)}")
    m = MOTOR_PRESETS[key]
    per_amp = m["ktNmPerA"] * m.get("gearEfficiency", 1.)
    return dict(volts=m["ratedV"], stall_nm=per_amp * m["stallA"], rpm=m["noLoadRpm"],
                coil=dict(forcePerA=per_amp, ohm=m["raOhm"], eff=m["eff"], iPeak=m["stallA"], iCont=None))


def motor_spec(name, kind, motor):
    """The checked motor of a joint: the name of a preset, or its numbers in the units of the user."""
    if kind not in MOTOR_KEYS:
        raise ValueError(f"{name}: a motor needs a hinge or a slide, not a {kind} joint")
    if isinstance(motor, str) and motor.strip():
        motor_preset(name, motor.strip())
        if kind != "hinge":
            raise ValueError(f"{name}: {motor.strip()} is a rotary motor. A slide needs stall_n and mm_s")
        return motor.strip()
    if not isinstance(motor, dict):
        raise ValueError(f"{name}: motor must be a dict of numbers or the name of a preset")
    (force, speed), by_coil = MOTOR_KEYS[kind], "kt" in motor or "r" in motor
    needed, more = ({"volts", "kt", "r"}, ELECTRIC) if by_coil else ({force, speed}, (force, speed))
    # None is how a data sheet without a number is written down.
    values = {key: value for key, value in motor.items() if value is not None}
    unknown = sorted(str(key) for key in motor if key not in ("volts", *more, "kp", "kd"))
    if unknown or not needed <= set(values):
        wanted = "volts, kt and r, and may set gear, eff, rotor, i_peak, i_cont, kp and kd" if by_coil else (
            f"{force} and {speed}, and may set volts, kp and kd")
        raise ValueError(f"{name}: a {kind} motor needs {wanted}" + (f". Unknown: {', '.join(unknown)}" if unknown else ""))
    for key, value in values.items():
        values[key] = _number(value, f"{name}: motor {key}", low=0)
        if not value and key not in ("kp", "kd", "rotor"):
            raise ValueError(f"{name}: motor {key} must be positive")
    if values.get("eff", 0) > 1:
        raise ValueError(f"{name}: motor eff must not exceed 1")
    return values


def joint_spec(name, kind="hinge", axis="z", at=(0, 0, 0), limits=None, motor=None, damping=0., frictionloss=0.,
               armature=None, stiffness=0., springref=0.) -> dict:
    """A joint as JSON data, checked, in mm and degrees, with a unit axis. See Design.joint."""
    one_of(kind, JOINT_KINDS, f"{name}: kind")
    if kind in ("ball", "fixed"):
        axis = "z"  # it has none
    if isinstance(axis, str):
        axis = AXES[one_of(axis, AXES, f"{name}: axis")]
    direction = _vector(axis, f"{name}: axis")
    if not direction.any():
        raise ValueError(f"{name}: axis must not be zero")
    if limits is not None:
        if kind not in MOTOR_KEYS:
            raise ValueError(f"{name}: limits need a hinge or a slide, not a {kind} joint")
        if not isinstance(limits, (list, tuple)) or len(limits) != 2:
            raise ValueError(f"{name}: limits must be (low, high)")
        low, high = limits = [_number(v, f"{name}: limits") for v in limits]
        if not low < high or not low <= 0 <= high:
            raise ValueError(f"{name}: limits ({low:g}, {high:g}) must rise and include 0, the assembled pose")
    if armature is not None:
        armature = _number(armature, f"{name}: armature", low=0)
        if isinstance(motor, dict) and motor.get("rotor") is not None:
            raise ValueError(f"{name}: motor rotor= and armature= both state the rotor. Keep one of them")
    elif motor is None:
        armature = 0.  # only a motor has a rotor
    stiffness, springref = _number(stiffness, f"{name}: stiffness", low=0), _number(springref, f"{name}: springref")
    if stiffness and kind not in MOTOR_KEYS:
        raise ValueError(f"{name}: a spring needs a hinge or a slide, not a {kind} joint")
    if springref and not stiffness:
        raise ValueError(f"{name}: springref needs a stiffness")
    return dict(
        name=name, kind=kind, axis=(direction / np.linalg.norm(direction)).tolist(), at=_vector(at, f"{name}: at").tolist(),
        limits=limits, motor=None if motor is None else motor_spec(name, kind, motor),
        damping=_number(damping, f"{name}: damping", low=0), frictionloss=_number(frictionloss, f"{name}: frictionloss", low=0),
        # None: nobody knows the rotor of this motor, so the graph estimates it. 0 states that the parts already contain it.
        armature=armature, **(dict(stiffness=stiffness, springref=springref) if stiffness else {}))


# --- the graph ----------------------------------------------------------------------------------------


@dataclass
class Part:
    """A rigid piece. Without a mesh it is a bare frame, such as a carrier or a contact probe."""

    id: str
    mesh: object = None
    density: float = materials.density()
    mass_g: float | None = None
    collide: str = "hull"
    weighed: bool = True
    geom: dict = field(default_factory=dict)  # more MJCF attributes of its geom
    exact: bool = True  # ask MuJoCo for the exact frame of the mesh. It refuses meshes that are not solid
    _inertial: tuple | None = None

    @property
    def inertial(self):
        """Mass in kg, centre in mm and inertia about the centre in kg·mm²."""
        if self._inertial is None:
            body = Body.of(dict(id=self.id, mesh=self.mesh, density=self.density, mass_g=self.mass_g))
            self._inertial = body.mass / 1000, body.com, body.inertia / 1000
        return self._inertial


@dataclass
class Joint:
    """One way to move, in SI units: radians, metres, N·m or N."""

    name: str
    kind: str
    axis: np.ndarray
    limits: tuple | None = None
    motor: dict | None = None
    damping: float = 0.
    frictionloss: float = 0.
    armature: float = 0.
    stiffness: float = 0.
    springref: float = 0.

    @property
    def si(self):
        """SI value of one user unit, a degree or a millimetre."""
        return .001 if self.kind == "slide" else math.pi / 180

    @property
    def unit(self):
        return dict(slide="mm", ball="quat").get(self.kind, "deg")

    @property
    def range(self):
        """Its limits in user units."""
        return [round(v / self.si, 9) for v in self.limits] if self.limits else None


@dataclass
class Edge:
    """Joins two parts. Several joints on one edge act in series at the same place."""

    parent: str
    child: str
    at: np.ndarray
    joints: list


@dataclass
class Coupling:
    child: str
    parent: str
    ratio: float  # SI
    table: bool = False  # the ratio changes along a table while the model runs


@dataclass
class Link:
    """Parts that never move against each other."""

    name: str
    parts: list
    origin: np.ndarray  # mm, assembly coordinates
    parent: Link | None = None
    edge: Edge | None = None
    sign: int = 1  # -1 when the tree crosses the edge from child to parent
    free: bool = False
    graph: AssemblyGraph | None = field(default=None, repr=False)
    _inertial: tuple | None = field(default=None, repr=False)

    @property
    def inertial(self):
        """Mass in kg, centre in mm (assembly coordinates) and inertia about it in kg·mm²."""
        if self._inertial is None:
            rows = [self.graph.parts[key].inertial for key in self.parts]
            kg = sum(row[0] for row in rows)
            center = sum(m * c for m, c, _ in rows) / kg if kg else np.array(self.origin, float)
            inertia = np.zeros((3, 3))
            for m, c, own in rows:
                d = c - center
                inertia += own + m * (d @ d * np.eye(3) - np.outer(d, d))  # the parallel-axis term
            self._inertial = kg, center, inertia
        return self._inertial

    @property
    def joints(self):
        """Its joints in solver order, with the axis as this link sees it."""
        joints = self.edge.joints if self.edge else []
        return [(joint, joint.axis * self.sign) for joint in joints[::self.sign]]


@dataclass
class Layout:
    """The graph as a tree of links, and the edges that the tree leaves out."""

    links: list  # parents come first
    of: dict  # part id -> Link
    cut: list

    def effective_inertia(self, rates):
        """Inertia that a coordinate feels when it moves each joint at these SI rates, assembled pose."""
        total, twists = 0., {}
        for link in self.links:
            spin, speed = twists.get(link.parent and link.parent.name, (np.zeros(3), np.zeros(3)))
            for joint, axis in link.joints:
                rate = rates.get(joint.name, 0.)
                if joint.kind == "hinge":
                    spin, speed = spin + rate * axis, speed + rate * np.cross(link.origin, axis)
                elif joint.kind == "slide":
                    speed = speed + rate * 1000 * axis
            twists[link.name] = spin, speed
            if spin.any() or speed.any():
                kg, center, inertia = link.inertial
                velocity = speed + np.cross(spin, center)
                total += kg * (velocity @ velocity) + spin @ inertia @ spin
        return float(total) * 1e-6


class _Sets:
    """Union-find that keeps the first member as the name of a set."""

    def __init__(self, keys):
        self.up = {key: key for key in keys}

    def find(self, key):
        while self.up[key] != key:
            key = self.up[key]
        return key

    def join(self, a, b):
        a, b = self.find(a), self.find(b)
        self.up[b] = a
        return a != b


class AssemblyGraph:
    """Parts and joints in assembly coordinates.

    A strict graph is a robot: every part must be connected and weighed, and contacts follow one rule.
    Parts that an edge connects never touch, all others do. The adapters of the older motion and
    free-body scenes are not strict and state their contact groups themselves.
    """

    def __init__(self, *, strict=True, shift=(0, 0, 0), option=None, floor=None, target="warp"):
        self.strict, self.target = strict, one_of(target, TARGETS, "target")
        self.shift = np.array(shift, float)  # mm from assembly to world coordinates
        self.option = dict(option or {})
        self.floor = floor  # MJCF attributes of a ground plane at z = 0, or None
        self.parts, self.joints, self.edges, self.fixed = {}, {}, [], []
        self.couplings, self.sensors, self.poses = [], [], {}
        self.bases = []  # part, origin
        self.bodies = {}  # part id -> body name
        self.losses = []  # what the target cannot do

    def lose(self, item, reason):
        self.losses.append(dict(format="mjcf", item=item, reason=reason))

    # --- what users write -------------------------------------------------------------------------

    def part(self, key, mesh, *, density=materials.density(), mass=None, collide="hull", weighed=True, geom=None, exact=None):
        """`mass` in grams wins over the density. `weighed=False` marks a bought part of unknown weight."""
        one_of(collide, COLLISION_SHAPES, f"{key}: collide")
        if mass is not None and _number(mass, f"{key}: mass", low=0) == 0:
            raise ValueError(f"{key}: mass must be positive")
        if collide == "sdf" and self.target == "mjx-jax":
            collide = "hull"
            self.lose(key, "MJX-JAX has no SDF collision. The part collides as its convex hull, which fills holes and pockets.")
        return self._add(Part(key, mesh, density, mass, collide, weighed or mass is not None, dict(geom or {}),
                              mesh.is_volume if exact is None else exact))

    def frame(self, key, *, at=(0, 0, 0), kg=0., inertia=(0, 0, 0), body=None, geom=None):
        """A piece without a mesh. `inertia` is its diagonal in kg·m²."""
        if body:
            self.bodies[key] = body
        return self._add(Part(key, geom=dict(geom or {}),
                              _inertial=(kg, _vector(at, "at"), np.diag(np.array(inertia, float)) * 1e6)))

    def base(self, part, free=False, *, at=None, body=None):
        """The part that carries the rest: fixed in space, or free to move and fall."""
        part = self._known(part)
        if body:
            self.bodies[part] = body
        if free:
            self.bases.append((part, None if at is None else _vector(at, "at")))
        else:
            self.fix(part, GROUND)

    def joint(self, name, parent, child, kind="hinge", **more):
        """Let `child`, one part or a list that moves as one, move against `parent`. See `joint_spec` for the rest."""
        spec = joint_spec(name, kind, **more)
        children = [child] if isinstance(child, str) else list(child)
        if kind == "fixed":
            for key in children:
                self.fix(key, parent)
            return None
        joint = Joint(name, kind, np.array(spec["axis"]), None, None, spec["damping"], spec["frictionloss"], spec["armature"] or 0.)
        if spec["limits"]:
            joint.limits = tuple(v * joint.si for v in spec["limits"])
        if spec["motor"]:
            joint.motor = self._motor(joint, spec["motor"])
            rotor = joint.motor.pop("armature") if spec["armature"] is None else joint.armature
            joint.motor["estimated"] = rotor is None
            joint.armature = ROTOR_TIME_S * joint.motor["force"] / joint.motor["speed"] if rotor is None else rotor
        if "stiffness" in spec:
            joint.stiffness, joint.springref = spec["stiffness"], spec["springref"] * joint.si
        self.compound(parent, children, spec["at"], [joint])
        return joint

    def fix(self, a, b):
        """Make two parts one rigid piece."""
        self.fixed.append((self._known(a), self._known(b)))

    def couple(self, child, parent, *, ratio):
        """Gear joint `child` to joint `parent`: degrees or mm of the child per degree or mm of the parent."""
        for name in (child, parent):
            if name not in self.joints or self.joints[name].kind == "ball":
                raise ValueError(f"Unknown hinge or slide {name!r} in couple()")
        if child == parent or any(c.child == child for c in self.couplings):
            raise ValueError(f"Joint {child} can follow exactly one other joint")
        si = self.joints[child].si / self.joints[parent].si
        self.couplings.append(Coupling(child, parent, _number(ratio, f"{child}: ratio") * si))

    def sensor(self, name, part, *, at=(0, 0, 0), kind="imu"):
        """A sensor on a part, its axes along the assembly axes. An encoder reads the joint that moves the part."""
        one_of(kind, SENSORS, f"{name}: kind")
        if any(s["name"] == name for s in self.sensors):
            raise ValueError(f"Duplicate sensor {name}")
        self.sensors.append(dict(name=name, part=self._known(part), kind=kind, at=_vector(at, f"{name}: at")))

    def pose(self, name, **values):
        """Name a pose by joint values in degrees or mm. Joints left out stay as assembled, or follow."""
        if name in self.poses:
            raise ValueError(f"Duplicate pose {name}")
        for key, value in values.items():
            joint = self.joints.get(key)
            if joint is None or joint.kind == "ball":
                raise ValueError(f"Pose {name}: unknown hinge or slide {key!r}")
            self.inside(joint, _number(value, f"Pose {name}: {key}"), f"Pose {name}: ")
        self.poses[name] = dict(values)

    @staticmethod
    def inside(joint, value, where=""):
        """The SI value of a joint for one in user units, refused outside its limits."""
        if joint.limits and not joint.limits[0] - 1e-9 <= value * joint.si <= joint.limits[1] + 1e-9:
            low, high = joint.range
            raise ValueError(f"{where}{joint.name} = {value:g} {joint.unit} is outside its limits ({low:g}, {high:g})")
        return value * joint.si

    def compound(self, parent, children, at, joints):
        """An edge with several joints in series, already in SI units."""
        for joint in joints:
            if joint.name in self.joints:
                raise ValueError(f"Duplicate joint {joint.name}")
        edge = Edge(self._known(parent), self._known(children[0]), _vector(at, "at"), list(joints))
        for key in children[1:]:
            self.fix(key, children[0])
        self.joints.update({joint.name: joint for joint in joints})
        self.edges.append(edge)

    def _add(self, part):
        if part.id in self.parts:
            raise ValueError(f"Duplicate part {part.id}")
        self.parts[part.id] = part
        return part

    def _known(self, key):
        if key in self.parts or key == GROUND:
            return key
        import difflib

        close = difflib.get_close_matches(str(key), [k for k in self.parts if k[0] != "@"], 1)
        raise ValueError(f"Unknown part {key!r}" + (f". Did you mean {close[0]!r}?" if close else ""))

    def _motor(self, joint, motor):
        """Its values in SI units, with the gains of its position controller.

        Both descriptions end in one line from the force at standstill to the free speed. `force` is what the motor can
        really give: a limit of the current cuts the line off. `coil` leads from a force back to the current and its heat.
        """
        values = motor_preset(joint.name, motor) if isinstance(motor, str) else motor
        (force, speed), si = MOTOR_KEYS[joint.kind], .001 if joint.kind == "slide" else math.tau / 60
        volts, rotor = values.get("volts", DEFAULT_VOLTS), None
        if "kt" in values:
            gear, eff = values.get("gear", 1.), values.get("eff", 1.)
            per_amp, peak = eff * gear * values["kt"], volts / values["r"]
            most, fastest = per_amp * peak, volts / (gear * values["kt"])
            coil = dict(forcePerA=per_amp, ohm=values["r"], eff=eff, iPeak=min(peak, values.get("i_peak", peak)), iCont=values.get("i_cont"))
            if "rotor" in values:
                rotor = gear**2 * values["rotor"]
        else:
            most, fastest, coil = values[force], values[speed] * si, values.get("coil")
        limit = coil["forcePerA"] * values["i_peak"] if "i_peak" in values else None
        strongest = most if limit is None else min(most, limit)
        kp = values.get("kp", strongest / FULL_FORCE_AT[joint.kind])
        if self.target == "mjx-jax":
            self.lose(joint.name, "MJX-JAX has no dcmotor. A position actuator with the same gains and a limit at the stall force "
                                  "replaces it, so the force no longer drops with speed and there is no current.")
        return dict(volts=volts, stall=most, force=strongest, speed=fastest, limit=limit, kp=kp, kd=values.get("kd", kp * DAMPING_TIME_S),
                    preset=motor if isinstance(motor, str) else None, voltsAssumed="volts" not in values, coil=coil, armature=rotor)

    # --- the compiler -----------------------------------------------------------------------------

    def joined(self, layout) -> list:
        """Pairs of links that overlap around a joint by design: they never touch in a model and count as no clash."""
        moves = {joint.name: link for link in layout.links for joint, _ in link.joints}
        pairs = [(link, link.parent) for link in layout.links if link.parent]
        pairs += [(layout.of[e.parent], layout.of[e.child]) for e in layout.cut]
        return pairs + [(moves[c.child], moves[c.parent]) for c in self.couplings]

    def resolve(self) -> Layout:
        """Contract rigid parts to links, choose a tree, and direct it away from the bases."""
        fixed = list(self.fixed)
        if self.strict and not self.bases and not any(GROUND in (*pair,) for pair in fixed) and not any(
                GROUND in (e.parent, e.child) for e in self.edges) and self.parts:
            fixed.append((next(iter(self.parts)), GROUND))  # without a base, the first part stands still
        sets, order = _Sets([GROUND, *self.parts]), {key: i for i, key in enumerate([GROUND, *self.parts])}
        for a, b in fixed:
            sets.join(*sorted((sets.find(a), sets.find(b)), key=order.get))
        members = {}
        for key in self.parts:
            members.setdefault(sets.find(key), []).append(key)

        tree, cut = self._spanning_tree(sets)
        near = {}
        for edge in tree:
            parent, child = sets.find(edge.parent), sets.find(edge.child)
            near.setdefault(parent, []).append((child, edge, 1))
            near.setdefault(child, []).append((parent, edge, -1))

        def link(key, origin, **more):
            keys = members.get(key, [])
            name = next((self.bodies[k] for k in keys if k in self.bodies), None)
            # A robot stands on a body of its own, because MuJoCo cannot exclude contacts of the world alone.
            solid = keys if key != GROUND or self.strict else []
            made = Link(name or ("b_" + solid[0] if solid else "world"), keys, origin, graph=self, **more)
            links.append(made)
            found[key] = made
            return made

        links, found = [], {}
        link(GROUND, -self.shift)
        self._grow(GROUND, near, found, link)
        for part, at in self.bases:
            key = sets.find(part)
            if key in found:
                raise ValueError(f"{part} cannot be a free base: a chain of joints or fixed parts already connects it "
                                 "to the world or to another base")
            root = link(key, at, free=True)
            if at is None:
                root.origin = root.inertial[1]
            self._grow(key, near, found, link)
        loose = [keys for key, keys in members.items() if key not in found]
        if loose:
            raise ValueError(self._loose_message(loose, near, sets))
        return Layout(links, {key: found[sets.find(key)] for key in (GROUND, *self.parts)}, cut)

    @staticmethod
    def _grow(start, near, found, link):
        queue = [start]
        while queue:
            key = queue.pop(0)
            for other, edge, sign in near.get(key, []):
                if other not in found:
                    link(other, edge.at, parent=found[key], edge=edge, sign=sign)
                    queue.append(other)

    def _spanning_tree(self, sets):
        """Kruskal: joints that must have a coordinate first, then as declared."""
        coupled = {name for c in self.couplings for name in (c.child, c.parent)}

        def rank(edge):
            if any(j.motor or j.name in coupled for j in edge.joints) or len(edge.joints) > 1:
                return 0
            if edge.joints[0].kind == "slide":
                return 1  # MuJoCo has no constraint that closes a loop with a slide
            return 2 if edge.joints[0].limits else 3

        reach, tree, cut = _Sets(sets.up), [], []
        for edge in sorted(self.edges, key=rank):
            parent, child = sets.find(edge.parent), sets.find(edge.child)
            names = ", ".join(j.name for j in edge.joints)
            if parent == child:
                raise ValueError(f"Joint {names} connects {edge.parent} and {edge.child}, which are fixed to each other. "
                                 "Remove the joint or the fix() between them.")
            if reach.join(parent, child):
                tree.append(edge)
                continue
            joint = edge.joints[0]
            if rank(edge) < 2:
                why = "has a motor" if joint.motor else "is coupled to another joint" if joint.name in coupled else "slides"
                around = self._loop_names(sets, tree, parent, child)
                raise ValueError(
                    f"Joint {names} {why}, but it closes a loop in which every other joint is driven, coupled or slides "
                    f"already: {', '.join(around)}. A closed loop needs at least one passive hinge or ball. "
                    f"Remove motor= or couple() from one of {', '.join([*around, names])}.")
            cut.append(edge)
        tree.sort(key=self.edges.index)
        return tree, cut

    @staticmethod
    def _loop_names(sets, tree, start, end):
        """Joints on the way between two links of the tree."""
        ways, queue = {start: []}, [start]
        while end not in ways:
            here = queue.pop(0)
            for edge in tree:
                ends = sets.find(edge.parent), sets.find(edge.child)
                if here in ends and ends[ends[0] == here] not in ways:
                    other = ends[ends[0] == here]
                    ways[other] = [*ways[here], *(j.name for j in edge.joints)]
                    queue.append(other)
        return ways[end]

    def _loose_message(self, loose, near, sets):
        """Say which parts float, and the line that connects each of them."""
        islands = []
        for keys in loose:
            island = {sets.find(keys[0])}
            queue = list(island)
            while queue:
                fresh = {other for other, _, _ in near.get(queue.pop(), [])} - island
                island |= fresh
                queue += fresh
            if island not in islands:
                islands.append(island)
        floating = [[k for k in self.parts if sets.find(k) in island] for island in islands]
        rest = [k for k in self.parts if not any(k in keys for keys in floating)]
        lines = []
        for keys in floating:
            text = f"{', '.join(keys)} {'is' if len(keys) == 1 else 'are'} not connected to the base and would float"
            found = self._nearest(keys, rest)
            if found:
                key, other, gap = found
                text += f'. The nearest connected part is {other}, {gap:.3g} mm away. Add d.fix("{key}", "{other}")'
            lines.append(text + ".")
        return "\n".join(lines)

    def _nearest(self, keys, others):
        """The closest pair between two groups, by the true surfaces."""
        from .geometry import as_manifold

        pairs = []
        for a, b in itertools.product(keys, others):
            if self.parts[a].mesh is not None and self.parts[b].mesh is not None:
                (low_a, high_a), (low_b, high_b) = self.parts[a].mesh.bounds, self.parts[b].mesh.bounds
                pairs.append((float(np.linalg.norm(np.maximum(0, np.maximum(low_a - high_b, low_b - high_a)))), a, b))
        best = None
        for bound, a, b in sorted(pairs, key=lambda pair: pair[0]):
            # The distance of the bounding boxes is never larger than that of the parts.
            if best and bound >= best[2]:
                break
            try:
                solids = [as_manifold(m.vertices, m.faces) for m in (self.parts[a].mesh, self.parts[b].mesh)]
                gap = float(solids[0].min_gap(solids[1], max(1., 2 * bound + float(self.parts[a].mesh.scale))))
            except ValueError:
                gap = bound
            if best is None or gap < best[2]:
                best = a, b, gap
        return best

    def check(self) -> Layout:
        """The tree, if this graph can be a robot. Raises what is missing, with the line that adds it."""
        layout = self.resolve()
        moving = [link for link in layout.links if link.parent or link.free]
        unknown = [key for link in moving for key in link.parts if not self.parts[key].weighed]
        if unknown:
            raise ValueError("\n".join(
                f'{key} is a bought part of unknown weight, which decides how the robot moves. Weigh it and add '
                f'mass=<grams> to d.part("{key}", ...).' for key in unknown))
        for link in moving:
            if not link.inertial[0]:
                raise ValueError(f"{', '.join(link.parts)} can move but has no mass, because reference parts are only shown. "
                                 "Add the part that carries it to the joint.")
        return layout

    def compile(self) -> CompiledRobot:
        """The one place that turns a graph into a model."""
        robot = _Writer(self, self.check() if self.strict else self.resolve()).robot
        if self.strict:
            model = robot.load()
            robot.excluded = _exclude_hull_overlaps(robot, model)
            _Poses(robot, model).write()
        return robot


# --- the model ----------------------------------------------------------------------------------------


class _Writer:
    """Writes the MJCF of a resolved graph."""

    def __init__(self, graph, layout):
        self.graph, self.layout = graph, layout
        self.root = ET.Element("mujoco", model="robot")
        self.robot = CompiledRobot(self.root, {}, graph, layout, losses=list(graph.losses),
                                   portable=not any(c.table for c in graph.couplings))
        add = ET.SubElement
        add(self.root, "compiler", angle="radian")
        fine = any(p.collide == "sdf" for p in graph.parts.values())
        option = dict(timestep=str(SDF_STEP_S if fine else STEP_S), integrator="implicitfast")
        add(self.root, "option", **{**option, **graph.option})
        asset, self.world = add(self.root, "asset"), add(self.root, "worldbody")
        for light in LIGHTS:
            add(self.world, "light", directional="true", **light)
        if graph.floor is not None:
            add(self.world, "geom", **{**dict(name="floor", type="plane", size="0 0 1"), **graph.floor})
        self.bodies = {}
        for link in layout.links:
            self._link(link)
        # In declaration order, whatever tree was chosen.
        for part in graph.parts.values():
            if part.mesh is not None:
                file = f"meshes/{part.id}.stl"
                self.robot.assets[file] = part.mesh.export(file_type="stl")
                mesh = add(asset, "mesh", name="m_" + part.id, file=file, scale="0.001 0.001 0.001")
                if part.exact:
                    mesh.set("inertia", "exact")
        if graph.strict:
            self._contacts()
        self._equalities()
        for joint in self.robot.motors:
            self._actuator(joint, joint.motor)
        for sensor in graph.sensors:
            self._sensor(sensor)

    def _link(self, link):
        add = ET.SubElement
        if link.name == "world":
            body = self.world
        else:
            above = link.parent.origin if link.parent else self.layout.links[0].origin
            body = add(self.bodies.get(link.parent and link.parent.name, self.world), "body", name=link.name,
                       pos=spaced((link.origin - above) / 1000))
            kg, center, inertia = link.inertial
            if kg:
                # Not `fullinertia`: MuJoCo refuses parts below 0.8 mm there and takes them from 0.5 mm here.
                moments, quat = _principal(inertia * 1e-6)
                add(body, "inertial", pos=spaced((center - link.origin) / 1000), mass=str(kg), quat=spaced(quat),
                    diaginertia=spaced(moments))
            if link.free:
                add(body, "freejoint", name="j_" + (link.name[2:] if link.name.startswith("b_") else link.name))
        self.bodies[link.name] = body
        for joint, axis in link.joints:
            element = add(body, "joint", name=joint.name, type=joint.kind)
            if joint.kind != "ball":
                element.set("axis", spaced(axis))
            for key in ("damping", "frictionloss", "armature", "stiffness", "springref"):
                if getattr(joint, key):
                    element.set(key, str(float(getattr(joint, key))))
            if joint.limits:
                element.attrib.update(limited="true", range=spaced(joint.limits), **STIFF_LIMIT)
        for key in link.parts:
            part = self.graph.parts[key]
            attrs = {"name": "g_" + key, **part.geom}
            if part.mesh is not None:
                attrs.update(type=part.collide if part.collide in ("sdf", "box", "capsule") else "mesh",
                             mesh="m_" + key, pos=spaced(-link.origin / 1000))
                if part.collide == "none":
                    attrs.update(contype="0", conaffinity="0")
            elif attrs.get("type"):
                attrs["pos"] = spaced((part.inertial[1] - link.origin) / 1000)
            else:
                continue
            add(body, "geom", **attrs)

    def _contacts(self):
        for a, b in self.graph.joined(self.layout):
            self.robot.exclude(a.name, b.name)

    def _equalities(self):
        for edge in self.layout.cut:
            joint, (a, b) = edge.joints[0], (self.layout.of[edge.parent], self.layout.of[edge.child])
            if a.name == "world":
                a, b = b, a
            for i, point in enumerate(self.robot.loop_points(edge)):
                ET.SubElement(self.robot.section("equality"), "connect", name=f"loop_{joint.name}_{i}", body1=a.name,
                              body2=b.name, anchor=spaced((point - a.origin) / 1000), **STIFF)
            dropped = [key for key in ("limits", "damping", "frictionloss", "armature", "stiffness") if getattr(joint, key)]
            if dropped:
                names = ", ".join(dropped)
                reason = Say(f"{joint.name} closes a loop, so the solver has no coordinate for it. Its {names} have no effect. "
                             "Put them on another joint of the loop.",
                             f"{joint.name} は輪を閉じる関節なので、計算では座標を持ちません。{names} は効きません。輪の中の別の関節に付けてください。")
                self.robot.warnings.append(reason)
                self.robot.losses.append(dict(format="mjcf", item=joint.name, reason=reason))
        for c in self.graph.couplings:
            ET.SubElement(self.robot.section("equality"), "joint", name="eq_" + c.child, joint1=c.child, joint2=c.parent,
                          polycoef=f"0 {float(c.ratio)} 0 0 0", **STIFF)
            if c.table:
                self.robot.losses.append(dict(format="mjcf", item=c.child, reason=(
                    f"{c.child} follows {c.parent} along a table of poses, which T3 Build applies at every step. MJCF joint "
                    "couplings are polynomials. Describe the real joints of the mechanism to export it.")))

    def _actuator(self, joint, m):
        common = dict(name=joint.name, joint=joint.name)
        if self.graph.target == "mjx-jax":
            ET.SubElement(self.robot.section("actuator"), "position", **common, kp=str(m["kp"]), kv=str(m["kd"]),
                          forcerange=spaced((-m["force"], m["force"])))
        else:
            ET.SubElement(self.robot.section("actuator"), "dcmotor", **common, nominal=spaced((m["volts"], m["stall"], m["speed"])),
                          input="pos vel ff", controller=spaced((m["kp"], 0, m["kd"], 0, 0, m["volts"])),
                          **({} if m["limit"] is None else dict(saturation=str(m["limit"]))))

    def _sensor(self, sensor):
        name, kind, link, signals = sensor["name"], sensor["kind"], self.layout.of[sensor["part"]], []
        where, unit = dict(site=name), ""
        if kind == "encoder":
            # As declared, whichever way the tree crosses the joint: that is the sign of its angle.
            moved = [e.joints[0] for e in self.graph.edges if self.layout.of[e.child] is link and e not in self.layout.cut
                     and len(e.joints) == 1 and e.joints[0].kind != "ball"]
            if len(moved) == 1:
                where, unit = dict(joint=moved[0].name), "m" if moved[0].kind == "slide" else "rad"
            else:
                self.robot.losses.append(dict(format="mjcf", item=name, reason=(
                    f"{sensor['part']} is not the child of exactly one hinge or slide with a coordinate, so MuJoCo has no "
                    "signal for this encoder.")))
                where = None
        else:
            at, volume = sensor["at"], {}
            if kind == "touch" and self.graph.parts[sensor["part"]].mesh is not None:
                # MuJoCo adds up the contacts inside the site, so it has to enclose the part.
                low, high = self.graph.parts[sensor["part"]].mesh.bounds
                at, volume = (low + high) / 2, dict(type="box", size=spaced(((high - low) / 2 + 1) / 1000))
            ET.SubElement(self.bodies[link.name], "site", name=name, group=SENSOR_GROUP,
                          pos=spaced((at - link.origin) / 1000), **volume)
        for tag, signal, per, size in SENSORS[kind] if where else ():
            ends = dict(objtype="site", objname=name) if tag == "framequat" else where
            ET.SubElement(self.robot.section("sensor"), tag, name=f"{name}_{signal}", **ends)
            signals.append(dict(name=f"{name}_{signal}", unit=unit + per, size=size))
        self.robot.sensors.append(dict(name=name, kind=kind, part=sensor["part"], signals=signals))


class _Poses:
    """Turns the named poses into keyframes, with the solver's own kinematics."""

    def __init__(self, robot, model):
        import mujoco

        self.robot, self.graph, self.model, self.data = robot, robot.graph, model, mujoco.MjData(model)
        self.kinematics = lambda: mujoco.mj_kinematics(model, self.data)
        self.adr = {joint.name: int(model.joint(joint.name).qposadr[0]) for link in robot.layout.links for joint, _ in link.joints
                    if joint.kind != "ball"}
        self.bids = {link.name: int(model.body(link.name).id) for link in robot.layout.links}
        self.cut = {edge.joints[0].name: edge for edge in robot.layout.cut}
        self.leader = {c.child: c for c in self.graph.couplings}

    def write(self):
        for name, values in self.graph.poses.items():
            full = self._solve(name, {key: value * self.graph.joints[key].si for key, value in values.items()})
            self._place(full)
            self._stand()
            ctrl = [v for j in self.robot.motors for v in (full.get(j.name, 0.), 0, 0)[:self.robot.inputs]]
            key = ET.SubElement(self.robot.section("keyframe"), "key", name=name, qpos=spaced(self.data.qpos))
            if ctrl:
                key.set("ctrl", spaced(ctrl))

    def _place(self, values):
        self.data.qpos[:] = self.model.qpos0
        for key, value in values.items():
            if key in self.adr:
                self.data.qpos[self.adr[key]] = value
        self.kinematics()

    def _world(self, link, points):
        """Assembly points of a link in mm, where they are now."""
        bid = self.bids[link.name]
        return (np.asarray(points) - link.origin) @ self.data.xmat[bid].reshape(3, 3).T + self.data.xpos[bid] * 1000

    def _stand(self):
        """Raise or lower a free robot so that its lowest point is where it was."""
        free = [link for link in self.robot.layout.links if link.free]
        if self.graph.floor is None or not free:
            return
        solid = [(link, self.graph.parts[key].mesh) for link in self.robot.layout.links for key in link.parts
                 if self.graph.parts[key].mesh is not None]
        before = min(mesh.bounds[0, 2] for _, mesh in solid) + self.graph.shift[2]
        after = min(float(self._world(link, mesh.vertices)[:, 2].min()) for link, mesh in solid)
        for link in free:
            self.data.qpos[self.model.jnt_qposadr[self.model.body_jntadr[self.bids[link.name]]] + 2] += (before - after) / 1000

    def _complete(self, known):
        """Add the joints that follow others."""
        known, waiting = dict(known), [c for c in self.graph.couplings if c.child not in known]
        while waiting:
            ready = [c for c in waiting if c.parent not in self.leader or c.parent in known]
            if not ready:
                raise ValueError(f"The couplings of {', '.join(c.child for c in waiting)} follow each other in a circle")
            known.update({c.child: c.ratio * known.get(c.parent, 0.) for c in ready})
            waiting = [c for c in waiting if c not in ready]
        return known

    def _solve(self, name, given):
        """SI values of every joint: the given ones, those that follow, and those that close the loops."""
        for c in self.leader.values():
            if c.child in given and abs(given[c.child] - c.ratio * given.get(c.parent, 0.)) > 1e-6:
                raise ValueError(f"Pose {name}: {c.child} follows {c.parent}. Set {c.parent} instead.")
        known = {key: value for key, value in given.items() if key not in self.cut}
        if not self.cut:
            return self._complete(known)
        unknown = [key for key in self.adr if key not in given and key not in self.leader]
        scale = np.array([1. if self.graph.joints[key].kind == "hinge" else .1 for key in unknown])
        solved = lambda x: self._complete({**known, **dict(zip(unknown, x * scale))})

        def errors(x):
            self._place(solved(x))
            out = []
            for key, edge in self.cut.items():
                a, b = self.robot.layout.of[edge.parent], self.robot.layout.of[edge.child]
                points = self.robot.loop_points(edge)
                out.append((self._world(a, points) - self._world(b, points)).ravel())
                if key in given:
                    turn = self.data.xmat[self.bids[a.name]].reshape(3, 3).T @ self.data.xmat[self.bids[b.name]].reshape(3, 3)
                    sine = np.array([turn[2, 1] - turn[1, 2], turn[0, 2] - turn[2, 0], turn[1, 0] - turn[0, 1]]) / 2
                    angle = math.atan2(float(sine @ edge.joints[0].axis), float(np.trace(turn) - 1) / 2)
                    out.append([100 * math.remainder(angle - given[key], math.tau)])
            return np.concatenate(out)

        x = np.zeros(len(unknown))
        if unknown:
            from scipy.optimize import least_squares

            x = least_squares(errors, x, xtol=1e-14, ftol=1e-14, gtol=1e-14).x
        worst = float(np.abs(errors(x)).max())
        if worst > .01:
            raise ValueError(f"Pose {name} would pull a closed loop apart by {worst:.3g} mm. Give fewer joint values of the "
                             "loop, or values that its links can reach.")
        return solved(x)


def load_model(xml, robot):
    """Compile an MJCF element with the meshes of a robot. Explains parts that are too small."""
    import mujoco

    try:
        return mujoco.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"), robot.assets)
    except ValueError as exc:
        message = str(exc)
        if "mjMINVAL" in message or "inertia of moving bodies" in message:
            for pid, part in robot.graph.parts.items():
                if part.mesh is not None and (f"'b_{pid}'" in message or f"'m_{pid}'" in message):
                    size = " × ".join(f"{v:.6g}" for v in part.mesh.extents)
                    raise ValueError(
                        f"Part {pid} ({size} mm) has too little mass or inertia for MuJoCo. "
                        "Check the units. If the STL was exported in meters, re-import with --scale 1000."
                    ) from exc
        raise


@dataclass
class CompiledRobot:
    """One MJCF model with the tables that lead back to parts, joints and ports."""

    tree: ET.Element
    assets: dict  # mesh file -> bytes, the second argument of MjModel.from_xml_string
    graph: AssemblyGraph
    layout: Layout
    sensors: list = field(default_factory=list)  # with the signals that the model has
    excluded: list = field(default_factory=list)  # pairs and reasons, as in scope.contacts.excluded
    warnings: list = field(default_factory=list)
    losses: list = field(default_factory=list)
    portable: bool = True  # whether the XML alone moves as T3 Build shows it
    shapes: dict = field(default_factory=dict)  # part id -> collision shape in use, set by load()

    @property
    def xml(self) -> str:
        return ET.tostring(self.tree, encoding="unicode")

    @property
    def footing(self) -> str:
        """What its base rests on: "fixed" in space, on the "floor", or "floating" where no gravity pulls it down."""
        return "fixed" if not self.graph.bases else "floating" if self.graph.floor is None else "floor"

    @property
    def motors(self):
        return [joint for joint in self.graph.joints.values() if joint.motor]

    @property
    def inputs(self) -> int:
        """Controls per motor. The first one is always the target position."""
        return 1 if self.graph.target == "mjx-jax" else 3

    def section(self, tag):
        found = self.tree.find(tag)
        return ET.SubElement(self.tree, tag) if found is None else found

    def exclude(self, a, b):
        """Bodies that never touch. MuJoCo knows this already for the world."""
        a, b = sorted((a, b))
        if a != b and "world" not in (a, b) and not any((e.get("body1"), e.get("body2")) == (a, b) for e in self.section("contact")):
            ET.SubElement(self.section("contact"), "exclude", body1=a, body2=b)

    def loop_points(self, edge):
        """Points of a cut joint that must stay together: one for a ball, two on the axis of a hinge."""
        joint = edge.joints[0]
        if joint.kind == "ball":
            return [edge.at]
        ends = [[self.graph.parts[k].mesh for k in self.layout.of[end].parts if self.graph.parts[k].mesh is not None]
                for end in (edge.parent, edge.child)]
        sizes = [np.linalg.norm(np.ptp([mesh.bounds for mesh in meshes], axis=(0, 1))) for meshes in ends if meshes]
        # Wide enough to resist twisting on the scale of the smaller link.
        arm = max(1., .25 * min(sizes, default=0.))
        return [edge.at - arm * joint.axis, edge.at + arm * joint.axis]

    def load(self, compile_model=load_model):
        """Compile, and give up the exact mesh frame or the SDF of a part that MuJoCo refuses, never silently.

        A fallback changes the XML too, so that it stays the model that runs.
        """
        xml = self.tree
        geoms = {geom.get("mesh"): geom for geom in xml.iter("geom") if geom.get("mesh")}
        while True:
            sdf = [geom for geom in geoms.values() if geom.get("type") == "sdf"]
            for key, value in SDF_OPTIONS.items():
                if sdf:
                    xml.find("option").set(key, value)
                else:
                    xml.find("option").attrib.pop(key, None)
            try:
                model = compile_model(xml, self)
            except ValueError as exc:
                message = str(exc)
                reason = message.splitlines()[0]
                named = [name for name, geom in geoms.items() if any(
                    re.search(rf"(?<!\w){re.escape(key)}(?!\w)", message) for key in (name, geom.get("name")))]
                exact = [mesh for mesh in xml.findall("./asset/mesh[@inertia]") if mesh.get("name") in named]
                refused = [geom for geom in sdf if geom.get("mesh") in named]
                if exact and (not refused or re.search("inertia|volume|orient", message)):
                    del exact[0].attrib["inertia"]
                    name = exact[0].get("name")
                    self.warnings.append(Say(
                        f"{name}: exact inertia rejected by MuJoCo, using the values that T3 Build computed from the mesh ({reason})",
                        f"{name}: 正確な慣性を MuJoCo が受け付けないため、T3 Build がメッシュから計算した値を使います（{reason}）"))
                    continue
                if named and not refused or not sdf:
                    raise
                # An error without a name can come from any SDF. If it does not, the next round raises it.
                for geom in refused[:1] or sdf:
                    geom.set("type", "mesh")
                    name = geom.get("mesh").removeprefix("m_")
                    self.warnings.append(Say(
                        f"{name}: SDF collision rejected, using its convex hull, which fills holes and pockets ({reason})",
                        f"{name}: SDF の衝突を MuJoCo が受け付けないため、穴やくぼみが埋まる凸包を使います（{reason}）"))
                continue
            for name, geom in geoms.items():
                key = name.removeprefix("m_")
                self.shapes[key] = ("none" if self.graph.parts[key].collide == "none" else
                                    "hull" if geom.get("type") == "mesh" else geom.get("type"))
            return model

    @property
    def base(self) -> str:
        """The part that carries the rest."""
        return next(p for link in self.layout.links for p in link.parts if self.graph.parts[p].mesh is not None)

    def place(self, model, data, pose=None, height_mm=0.):
        """Put the robot at rest into a named pose, or as assembled, with its motors holding it there."""
        import mujoco

        if pose in (None, ASSEMBLED):
            mujoco.mj_resetData(model, data)
        else:
            mujoco.mj_resetDataKeyframe(model, data, model.key(pose).id)
        for i, kind in enumerate(model.jnt_type):
            if kind == mujoco.mjtJoint.mjJNT_FREE:
                data.qpos[model.jnt_qposadr[i] + 2] += height_mm / 1000
        mujoco.mj_forward(model, data)

    def frames(self, model) -> dict:
        """Part id -> body id and link origin in mm, for `part_pose`."""
        return {key: (int(model.body(link.name).id), link.origin) for key, link in self.layout.of.items() if key[0] != "@"}


def part_pose(data, frame) -> dict:
    """Where the CAD frame of a part lies in the world, in mm. Zero and unrotated means as designed."""
    bid, origin = frame
    return dict(origin=(data.xpos[bid] * 1000 - data.xmat[bid].reshape(3, 3) @ origin).tolist(),
                quat=data.xquat[bid].tolist())


def _exclude_hull_overlaps(robot, model):
    """Exclude pairs whose convex hulls overlap at the start although the parts do not. Real overlaps are errors."""
    import mujoco

    from .geometry import Interference, as_manifold

    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    mujoco.mj_collision(model, data)
    parts, pairs = robot.graph.parts, set()
    for contact in data.contact:
        names = [model.geom(int(g)).name for g in contact.geom]
        ids = sorted(name[2:] for name in names if name.startswith("g_"))
        if len(ids) == 2 and contact.dist * 1000 < -HULL_OVERLAP_MM:
            pairs.add(tuple(ids))
    excluded = []
    for a, b in sorted(pairs):
        reason = Say("Only their collision shapes overlap in the assembled pose. The parts themselves do not.",
                     "組み立てた姿勢で重なるのは衝突用の形だけで、部品そのものは重なっていません。")
        try:
            common = as_manifold(parts[a].mesh.vertices, parts[a].mesh.faces) ^ as_manifold(
                parts[b].mesh.vertices, parts[b].mesh.faces)
            if common.volume() > COMMON_VOLUME_MM3:
                raise Interference(a, b, 0., common.volume(), common)
        except Interference:
            raise
        except ValueError:
            reason = Say("Their collision shapes overlap in the assembled pose, and an open mesh hides whether the parts do.",
                         "組み立てた姿勢で衝突用の形が重なっています。メッシュが閉じていないため、部品そのものの重なりは確かめられません。")
            robot.warnings.append(Say(f"{a} <-> {b}: {reason}", f"{a} × {b}: {reason.ja}"))
        excluded.append(dict(pair=Say(f"{a} <-> {b}", f"{a} × {b}"), reason=reason))
        robot.exclude(robot.layout.of[a].name, robot.layout.of[b].name)
    return excluded


def pose_overlaps(graph) -> list:
    """Parts that share volume in a named pose, as the solver places them. Links that a joint connects do not count."""
    import mujoco

    from .geometry import as_manifold

    robot = graph.compile()
    model = robot.load()
    data, frames = mujoco.MjData(model), robot.frames(model)
    joined = {frozenset((a.name, b.name)) for a, b in graph.joined(robot.layout)}
    solids = {key: as_manifold(p.mesh.vertices, p.mesh.faces) for key, p in graph.parts.items()
              if p.mesh is not None and p.collide != "none"}
    links = {key: robot.layout.of[key].name for key in solids}
    pairs = [(a, b) for a, b in itertools.combinations(solids, 2)
             if links[a] != links[b] and frozenset((links[a], links[b])) not in joined]
    found = []
    for pose in graph.poses:
        robot.place(model, data, pose)
        placed, box = {}, {}
        for key, solid in solids.items():
            bid, origin = frames[key]
            turn = data.xmat[bid].reshape(3, 3)
            placed[key] = solid.transform(np.column_stack((turn, data.xpos[bid] * 1000 - turn @ origin)))
            box[key] = np.reshape(placed[key].bounding_box(), (2, 3))
        for a, b in pairs:
            if (np.minimum(box[a][1], box[b][1]) > np.maximum(box[a][0], box[b][0])).all():
                volume = (placed[a] ^ placed[b]).volume()
                if volume > POSE_OVERLAP_MM3:
                    found.append(dict(pose=pose, a=a, b=b, volumeMm3=round(volume, 3)))
    return found


# --- exports ----------------------------------------------------------------------------------------


def urdf_losses(robot) -> list:
    """What the MJCF model holds and URDF cannot say."""
    graph, found = robot.graph, []

    def lose(item, reason):
        found.append(dict(format="urdf", item=item, reason=reason))

    if any(link.free for link in robot.layout.links):
        lose("base", "URDF has no free base. Let the importer float the root link.")
    if "gravity" in graph.option:
        lose("world", "URDF does not state gravity. Set it in the simulator.")
    for edge in robot.layout.cut:
        lose(edge.joints[0].name, "URDF is a tree. This joint closes a loop and is left out.")
    for joint in robot.motors:
        lose(joint.name, "URDF only holds the force and speed limit, not voltage, back-EMF and controller gains.")
    for joint in graph.joints.values():
        if joint.armature:
            lose(joint.name, "URDF has no armature.")
        if joint.stiffness:
            lose(joint.name, "URDF has no springs in joints.")
    for part in graph.parts.values():
        if part.collide in ("sdf", "box", "capsule"):
            lose(part.id, f"The {part.collide} collision shape is written as the mesh.")
    for sensor in graph.sensors:
        lose(sensor["name"], "URDF has no sensors.")
    if robot.tree.find("contact") is not None:
        lose("contacts", "URDF cannot exclude contact pairs.")
    if graph.poses:
        lose("poses", "URDF has no named poses. They are in contract.json.")
    return found


def export_urdf(robot, *, name="robot") -> str:
    """URDF from the same link and joint tables as the MJCF model."""
    if not robot.portable:
        raise ValueError("This design cannot be exported. " +
                         " ".join(x["reason"] for x in robot.losses if x["format"] == "mjcf"))
    links = [link for link in robot.layout.links if link.parent or link.free or link.parts or
             any(other.parent is link for other in robot.layout.links)]
    if sum(link.parent is None for link in links) != 1:
        raise ValueError("URDF describes one robot with one root, but this design has several separate bodies")
    for link in links:
        for joint, _ in link.joints:
            if joint.kind == "ball" or len(link.joints) > 1:
                raise ValueError(f"URDF joints have one axis, but {joint.name} is part of a joint with several. "
                                 "Use separate hinges with small parts between them.")
    add, xyz = ET.SubElement, lambda offset: dict(xyz=spaced(offset / 1000), rpy="0 0 0")
    root = ET.Element("robot", name=name)
    # Read by MuJoCo only: keep every link and the folder of the meshes, so that both files can be compared.
    add(add(root, "mujoco"), "compiler", strippath="false", fusestatic="false", discardvisual="false")
    followers = {c.child: c for c in robot.graph.couplings}
    for link in links:
        element = add(root, "link", name=link.name)
        kg, center, inertia = link.inertial
        if kg:
            inertial = add(element, "inertial")
            add(inertial, "origin", **xyz(center - link.origin))
            add(inertial, "mass", value=str(kg))
            add(inertial, "inertia", **{f"i{'xyz'[i]}{'xyz'[j]}": str(float(inertia[i, j]) * 1e-6)
                                        for i, j in itertools.combinations_with_replacement(range(3), 2)})
        for part in (robot.graph.parts[key] for key in link.parts):
            for tag in () if part.mesh is None else ("visual",) if part.collide == "none" else ("visual", "collision"):
                shape = add(element, tag, name=f"{part.id}_{tag}")
                add(shape, "origin", **xyz(-link.origin))
                add(add(shape, "geometry"), "mesh", filename=f"meshes/{part.id}.stl", scale="0.001 0.001 0.001")
                if tag == "visual" and "rgba" in part.geom:
                    add(add(shape, "material", name=f"{part.id}_color"), "color", rgba=part.geom["rgba"])
    for link in links:
        if not link.parent:
            continue
        (joint, axis), = link.joints
        kind = "prismatic" if joint.kind == "slide" else "revolute" if joint.limits else "continuous"
        element = add(root, "joint", name=joint.name, type=kind)
        add(element, "origin", **xyz(link.origin - link.parent.origin))
        add(element, "parent", link=link.parent.name)
        add(element, "child", link=link.name)
        add(element, "axis", xyz=spaced(axis))
        motor = joint.motor or dict(force=0., speed=1000.)  # nothing drives it, and nothing bounds its speed
        limit = add(element, "limit", effort=str(motor["force"]), velocity=str(motor["speed"]))
        if joint.limits or joint.kind == "slide":
            low, high = joint.limits or (-1000., 1000.)
            limit.attrib.update(lower=str(low), upper=str(high))
        if joint.damping or joint.frictionloss:
            add(element, "dynamics", damping=str(joint.damping), friction=str(joint.frictionloss))
        if joint.name in followers:
            c = followers[joint.name]
            add(element, "mimic", joint=c.parent, multiplier=str(float(c.ratio)), offset="0")
    return ET.tostring(root, encoding="unicode")


def _sha256(*chunks):
    digest = hashlib.sha256()
    for chunk in chunks:
        # The length keeps two different splits of the same bytes apart.
        digest.update(len(chunk).to_bytes(8, "big") + chunk)
    return digest.hexdigest()


def build_contract(robot, *, control_hz=50) -> dict:
    """What users of the model must agree on and MJCF does not state.

    A controller fits any robot with the same interfaceHash. Another bodyHash only means that the body
    has changed since.
    """
    motors = [dict(name=j.name, kind="motor", type=j.kind, signal="position", unit=j.unit, inputs=["pos", "vel", "ff"][:robot.inputs])
              for j in robot.motors]
    interface = dict(controlHz=control_hz, sensors=robot.sensors, motors=motors)
    details = [dict(limits=j.range, volts=j.motor["volts"], voltsAssumed=j.motor["voltsAssumed"], preset=j.motor["preset"],
                    rotorInertia=j.armature, rotorInertiaEstimated=j.motor["estimated"], **({"coil": j.motor["coil"]} if j.motor["coil"] else {}))
               for j in robot.motors]
    return dict(
        format=FORMAT, target=robot.graph.target, bodyHash=_sha256(robot.xml.encode(), *itertools.chain.from_iterable(
            (key.encode(), robot.assets[key]) for key in sorted(robot.assets))),
        interfaceHash=_sha256(json.dumps(interface, sort_keys=True, ensure_ascii=False).encode()),
        controlHz=control_hz, portable=robot.portable, massKg=sum(link.inertial[0] for link in robot.layout.links),
        ports=dict(motors=[{**m, **more} for m, more in zip(motors, details)], sensors=robot.sensors),
        poses={name: dict(values) for name, values in robot.graph.poses.items()},
        links=[dict(name=link.name, parts=[k for k in link.parts if k[0] != "@"], originMm=[float(v) for v in link.origin])
               for link in robot.layout.links if link.parts],
        contacts=dict(excluded=list(robot.excluded)), losses=[*robot.losses, *urdf_losses(robot)],
    )


def verify_mjcf_urdf_parity(mjcf_xml, urdf_xml, assets, *, samples=200, seed=0, fk_tolerance_m=1e-9,
                            mass_tolerance=1e-12) -> dict:
    """Compare the two exports in the same solver over random poses within the joint limits.

    Positions are relative to the root link, since URDF does not say where the robot stands. Its missing
    armature is left out of the mass matrix, as `urdf_losses` says.
    """
    import mujoco

    models = [mujoco.MjModel.from_xml_string(xml, assets) for xml in (mjcf_xml, urdf_xml)]
    datas = [mujoco.MjData(model) for model in models]
    tree = ET.fromstring(urdf_xml)
    links = [link.get("name") for link in tree.findall("link")]
    root, = set(links) - {joint.find("child").get("link") for joint in tree.findall("joint")}
    names = [joint.get("name") for joint in tree.findall("joint")]
    hinge, slide = int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)
    known = {models[0].joint(i).name for i in range(models[0].njnt) if models[0].jnt_type[i] in (hinge, slide)}
    if known != set(names):
        raise ValueError(f"The exports have different joints: {', '.join(sorted(known ^ set(names)))}")
    adr = [([int(m.joint(n).qposadr[0]) for n in names], [int(m.joint(n).dofadr[0]) for n in names]) for m in models]
    joints = [models[0].joint(n) for n in names]
    ranges = np.array([j.range if j.limited[0] else (-math.pi, math.pi) if j.type[0] == hinge else (-.1, .1)
                       for j in joints]).reshape(-1, 2)
    rng, fk, matrix = np.random.default_rng(seed), 0., 0.
    for _ in range(samples):
        values, seen = rng.uniform(ranges[:, 0], ranges[:, 1]), []
        for model, data, (qpos, dofs) in zip(models, datas, adr):
            data.qpos[qpos] = values
            mujoco.mj_forward(model, data)
            full = np.empty((model.nv, model.nv))
            mujoco.mj_fullM(model, data, full)
            full -= np.diag(model.dof_armature)
            base, rot = data.body(root).xpos, data.body(root).xmat.reshape(3, 3)
            seen.append((np.array([rot.T @ (data.body(n).xpos - base) for n in links]),
                         np.array([rot.T @ data.body(n).xmat.reshape(3, 3) for n in links]), full[np.ix_(dofs, dofs)]))
        (x1, r1, m1), (x2, r2, m2) = seen
        fk = max(fk, float(np.abs(x1 - x2).max()), float(np.abs(r1 - r2).max()))
        matrix = max(matrix, float(np.abs(m1 - m2).max(initial=0.)))
    masses = [np.array([m.body(name).mass[0] if name != "world" else 0. for name in links]) for m in models]
    mass = float(np.abs(masses[0] - masses[1]).max())
    return dict(ok=bool(fk < fk_tolerance_m and matrix < mass_tolerance and mass < mass_tolerance), samples=samples,
                joints=len(names), links=len(links), massKg=float(masses[1].sum()), massDeltaKg=mass, maxFkDeltaM=fk,
                maxMassMatrixDelta=matrix)


def export_robot(project, out_dir=None, *, target="warp") -> dict:
    """Write robot.xml, meshes/, robot.urdf and contract.json of the newest version, by default to <project>/robot.

    target "warp" is the model as T3 Build runs it. "mjx-jax" replaces what MJX-JAX cannot do; `losses` names
    every replacement. The two files are compared in MuJoCo before anything is written.
    """
    from . import physics, pipeline

    one_of(target, TARGETS, "target")
    project = Path(project).resolve()
    revision, scene = pipeline.revision(project), physics.load_scene(project)
    unbuilt = warnings = physics.unbuilt_warnings(project)
    robot = physics.compile_robot(scene, target=target)
    if not robot.portable:
        raise ValueError("d.track() cannot be exported. " + " ".join(x["reason"] for x in robot.losses))
    contract, parity = build_contract(robot), None
    try:
        urdf = export_urdf(robot)
    except ValueError as exc:
        urdf = None
        contract["losses"].append(dict(format="urdf", item="robot.urdf", reason=f"Not written. {exc}"))
    else:
        parity = verify_mjcf_urdf_parity(robot.xml, urdf, robot.assets)
        if not parity["ok"]:
            raise ValueError(f"robot.xml and robot.urdf do not agree, so nothing was written: {parity}")
    contract.update(title=scene["title"], revision=revision, parity=parity)

    out, stale = Path(out_dir).resolve() if out_dir else project / "robot", {}
    files = {**robot.assets, "robot.xml": robot.xml.encode(), "contract.json": (
        json.dumps(contract, ensure_ascii=False, indent=2, allow_nan=False) + "\n").encode()}
    if urdf:
        files["robot.urdf"] = urdf.encode()
    elif (out / "robot.urdf").is_file():
        (out / "robot.urdf").unlink()  # it would not belong to this robot.xml
        stale = dict(removedStaleUrdf=True)
        reason = contract["losses"][-1]["reason"].removeprefix("Not written. ")
        warnings = [*warnings, f"Removed robot.urdf of an earlier export, because URDF cannot describe this robot. {reason}"]
    (out / "meshes").mkdir(parents=True, exist_ok=True)
    for name, raw in files.items():
        (out / name).write_bytes(raw)
    told = {key: contract[key] for key in ("target", "bodyHash", "interfaceHash", "massKg", "poses", "losses", "parity")}
    return dict(ok=True, output=str(out), files=sorted(files), revision=revision, **told, motors=[j.name for j in robot.motors],
                sensors=[s["name"] for s in robot.sensors], warnings=[*warnings, *robot.warnings], unbuiltEdits=bool(unbuilt), **stale)


# --- graphs of scenes ---------------------------------------------------------------------------------


def surface(friction):
    return f"{friction} 0.005 0.0001"


def world_option(scene) -> dict:
    """The MJCF option of a world whose gravity is not that of the earth."""
    gravity = scene.get("gravity", GRAVITY)
    return {} if tuple(gravity) == GRAVITY else dict(gravity=spaced(gravity))


def robot_graph(scene, *, friction, shapes=None, target="warp") -> AssemblyGraph:
    """The graph that design.py declared with d.base, d.joint and the other words, over the parts of its scene.

    A free robot stands on a floor, if gravity pulls it down. A fixed one hangs in space like any other mechanism.
    Reference parts that the graph names ride along without weight, the others stay where they are.
    """
    spec = scene["robot"]
    named = {site.body for r in spec["relations"] for site in (r.a, r.b) if site != GROUND}
    solid = [p for p in scene["parts"] if p["process"] != "reference"]
    stands = scene.get("gravity", GRAVITY)[2] < 0 and any(r.value["kind"] == "free" for r in spec["relations"])
    graph = AssemblyGraph(target=target, shift=(0, 0, -min(float(p["mesh"].bounds[0, 2]) for p in solid)),
                          floor=dict(friction=surface(friction)) if stands else None, option=world_option(scene))
    for p in scene["parts"]:
        if p["process"] != "reference":
            graph.part(p["id"], p["mesh"], density=p["density"], mass=p.get("mass_g"), weighed=p.get("weighed", True),
                       collide=(shapes or {}).get(p["id"]) or p.get("collide", "hull"),
                       geom=dict(friction=surface(friction), **rgba(p.get("color"))))
        elif p["id"] in named:
            graph._add(Part(p["id"], p["mesh"], collide="none", exact=False, geom=rgba(p.get("color")),
                            _inertial=(0., np.zeros(3), np.zeros((3, 3)))))
    followers = []
    for r in spec["relations"]:
        value, parent = dict(r.value), GROUND if r.b == GROUND else r.b.body
        if value["kind"] == "free":
            graph.base(r.a.body, free=True)
        elif value["kind"] == "fixed":
            graph.fix(r.a.body, parent)
        else:
            if leader := value.pop("follows", None):
                followers.append((value["name"], leader))
            graph.joint(parent=parent, child=r.a.body, at=r.a.at, axis=r.a.normal, **value)
    for _, child, leader in sorted(((leader.get("order", i), child, leader) for i, (child, leader) in enumerate(followers)), key=lambda item: item[0]):
        graph.couple(child, leader["joint"], ratio=leader["ratio"])
    for sensor in spec["sensors"]:
        graph.sensor(**sensor)
    for state in spec["states"]:
        graph.pose(state.name, **state.q)
    return graph


SIDES = {"l": "left", "r": "right", "left": "left", "right": "right"}


def robot_tree_summary(scene) -> dict | None:
    """Links and joints as a tree for people, in degrees and mm. None if the design declares no robot.

    `tree` holds the links from the root, each with the names of the joints that move it. `joints` describes
    them in declared order. `symmetry` pairs joints that only differ in _l and _r (or _left and _right).
    """
    if not scene.get("robot"):
        return None
    graph = robot_graph(scene, friction=0)
    layout = graph.resolve()
    leaders = {c.child: c for c in graph.couplings}

    def node(link):
        return dict(link=link.name, parts=list(link.parts), free=link.free, joints=[joint.name for joint, _ in link.joints],
                    children=[node(other) for other in layout.links if other.parent is link])

    cut = {edge.joints[0].name for edge in layout.cut}
    pairs, joints = {}, []
    for edge in graph.edges:
        joint, = edge.joints
        stem, _, side = joint.name.rpartition("_")
        side = SIDES.get(side) if stem else None
        if side:
            pairs.setdefault(stem, {})[side] = joint.name
        c, m = leaders.get(joint.name), joint.motor
        joints.append(dict(
            name=joint.name, kind=joint.kind, unit=joint.unit, limits=joint.range, parent=edge.parent, child=edge.child,
            axis=joint.axis.tolist(), atMm=edge.at.tolist(), closesLoop=joint.name in cut, side=side,
            follows=c and dict(joint=c.parent, ratio=c.ratio / joint.si * graph.joints[c.parent].si),
            motor=m and dict(preset=m["preset"], volts=m["volts"], force=m["force"], forceUnit="N" if joint.kind == "slide" else "N·m",
                             speed=round(m["speed"] / (.001 if joint.kind == "slide" else math.tau / 60), 9),
                             speedUnit="mm/s" if joint.kind == "slide" else "rpm")))
    symmetry = [dict(name=stem, **pair) for stem, pair in pairs.items() if len(pair) == 2]
    base = next((dict(part=r.a.body, free=r.value["kind"] == "free") for r in scene["robot"]["relations"]
                 if r.b == GROUND and "name" not in r.value), None)
    return dict(base=base, tree=[node(link) for link in layout.links if link.parent is None and (
        link.parts or any(other.parent is link for other in layout.links))],
        joints=joints, symmetry=symmetry, poses={name: dict(values) for name, values in graph.poses.items()},
        sensors=[dict(name=s["name"], kind=s["kind"], part=s["part"], atMm=s["at"].tolist()) for s in graph.sensors])


def mechanism_graph(parts, links, joints, driver, *, loop, lift_mm=0., carrier=None, shapes=None, geom=None,
                    **options) -> AssemblyGraph:
    """The graph of d.drive, d.move and d.track: one joint per direction of motion, coupled to the driver.

    `carrier` is None for a base that stands still, "free", or a Joint that moves the whole assembly.
    """
    graph = AssemblyGraph(strict=False, shift=(0, 0, lift_mm), **options)
    moving = {pid for link in links for pid in link["dynamic"]}
    base = GROUND
    if carrier:
        # A free parent must have positive mass even without any base parts.
        bare = dict(kg=1e-6, inertia=(1e-9,) * 3) if moving.issuperset(p["id"] for p in parts) else {}
        base = graph.frame("@base", body="base", **bare).id
        if carrier == "free":
            graph.base(base, free=True, at=(0, 0, 0))
        else:
            graph.compound(GROUND, [base], (0, 0, 0), [carrier])
    for p in parts:
        graph.part(p["id"], p["mesh"], density=p["density"], mass=p.get("mass_g"), collide=(shapes or {}).get(p["id"], "hull"),
                   geom={**(geom or {}), **rgba(p.get("color"))}, exact=True)
        if p["id"] not in moving:
            graph.fix(p["id"], base)

    def made(j):
        limits = tuple(sorted((0., j["Q"]))) if j is driver and not loop else None
        return Joint(j["name"], j["type"], np.array(j["axis"], float), limits)

    for link in links:
        turns = any(j["type"] == "hinge" for j in link["joints"])
        graph.compound(base, link["dynamic"], link["pivot"] if turns else (0, 0, 0), [made(j) for j in link["joints"]])
    if driver and driver["part"] is None:
        graph.frame("@driver", body="b__driver", kg=.001, inertia=(1e-6,) * 3)
        graph.compound(base, ["@driver"], (0, 0, 0), [made(driver)])
    graph.couplings += [Coupling(j["name"], driver["name"], j["ratio"], "track" in j) for j in joints if j is not driver]
    return graph


def loose_graph(parts, groups, *, lift_mm=0., shapes=None, geom=None, static=(), static_geom=None,
                **options) -> AssemblyGraph:
    """The graph of free bodies: a free base per group of part ids, no joints, and obstacles that stand still."""
    graph = AssemblyGraph(strict=False, shift=(0, 0, lift_mm), **options)
    for p in parts:
        still = p["id"] in static
        graph.part(p["id"], p["mesh"], density=p["density"], mass=p.get("mass_g"), collide=(shapes or {}).get(p["id"], "hull"),
                   geom={**(dict(name="ref_" + p["id"], **(static_geom or {})) if still else geom or {}), **rgba(p.get("color"))})
        if still:
            graph.fix(p["id"], GROUND)
    for group in groups:
        graph.base(group[0], free=True, body="assembly" if len(group) > 1 else None)
        for key in group[1:]:
            graph.fix(key, group[0])
    return graph
