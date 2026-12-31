"""MuJoCo free-body and jointed CAD simulations shared by batch and live Try it."""

from __future__ import annotations

import json
import math
import os
import re
import tempfile
import threading
import xml.etree.ElementTree as ET
from bisect import bisect_right
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np


# MuJoCo's log configuration is process-wide. Overlapping live and batch
# simulations must restore the original file setting only after the last exit.
_log_lock = threading.Lock()
_log_users = 0
_log_to_file = False


@contextmanager
def _no_log_file():
    import mujoco

    global _log_users, _log_to_file
    if not hasattr(mujoco, "MjLogConfig"):
        yield
        return
    with _log_lock:
        if not _log_users:
            config = mujoco.MjLogConfig.get()
            _log_to_file = config.logto_file
            config.logto_file = False
            config.set()  # Keep stderr and data.warning diagnostics.
        _log_users += 1
    try:
        yield
    finally:
        with _log_lock:
            _log_users -= 1
            if not _log_users:
                config = mujoco.MjLogConfig.get()
                config.logto_file = _log_to_file
                config.set()


def write_atomic(path, contents):
    tmp = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                      prefix=f".{path.stem}-", delete=False)
    try:
        with tmp:
            tmp.write(contents)
        os.replace(tmp.name, path)
    except BaseException:
        Path(tmp.name).unlink(missing_ok=True)
        raise


def write_json(path, payload):
    write_atomic(path, json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


_write_replay = write_json


PAYLOAD_REF_RE = re.compile(r"^(pcb$|comp_|port_|cut_)")


def load_scene(project: Path) -> dict:
    """Read a single revision, including motions in assembly coordinates."""
    from . import scene

    loaded = scene.load(project)
    fields = ("id", "label", "color", "process", "density", "explode", "motion", "mesh")
    parts = [{key: part[key] for key in fields} for part in loaded["parts"]]
    return dict(title=loaded["title"], parts=parts, driver=loaded["driver"],
                steps=loaded["steps"], version=loaded["version"])


def _load_parts(project):
    scene = load_scene(project)
    return scene["title"], scene["parts"]


def has_mechanism(scene: dict) -> bool:
    return bool(scene.get("driver") and any(
        p.get("motion") and p["process"] != "reference" for p in scene["parts"]
    ))


@dataclass
class MechanismModel:
    model: object
    data: object
    links: list[dict]
    joints: list[dict]
    driver: dict | None  # None only in a contact trial of an assembly without a mechanism
    z_shift_mm: float
    warnings: list[str]
    base: bool = False  # the assembly hangs on the body "base" instead of the world
    travel: tuple | None = None  # qpos address, dof and speed in m/s of the kinematic base
    probes: dict | None = None  # geom ids, qpos addresses and dofs, one row per probe
    shapes: dict = field(default_factory=dict)  # part id -> "sdf" or "hull"


def _links(scene):
    """Bodies of the mechanism. Parts with the same motion are rigidly coupled into one."""
    links = []
    for p in scene["parts"]:
        motion = p.get("motion")
        if not motion or p["process"] == "reference":
            continue
        link = next((l for l in links if l["motion"] == motion), None)
        if link is None:
            link = dict(id=p["id"], motion=motion, dynamic=[], joints=[])
            links.append(link)
        link["dynamic"].append(p["id"])
    for link in links:
        # Include visual markers in the link description, never in its inertia.
        link["reference"] = [p["id"] for p in scene["parts"]
                             if p["process"] == "reference" and p.get("motion") == link["motion"]]
        link["parts"] = link["dynamic"] + link["reference"]
        motion = link["motion"]
        frames = motion.get("frames")
        if frames:
            f = np.array(frames, float)
            components = [(key, np.eye(3)[i], f[:, i+2] / 1000) for i, key in enumerate("xyz")]
            components.append(("rot", motion["axis"], np.radians(f[:, 1])))
        else:
            slide = np.array(motion["slide"], float)
            length = float(np.linalg.norm(slide))
            components = [("slide", slide / (length or 1), [length / 1000]),
                          ("rot", motion["axis"], [math.radians(motion["degrees"])])]
        for key, axis, values in components:
            if not any(values):
                continue
            hinge = key == "rot"
            j = dict(name=f'j_{link["id"]}_{key}', part=link["id"], axis=axis, parts=link["dynamic"],
                     referenceParts=link["reference"], pivot=motion["pivot"],
                     type="hinge" if hinge else "slide", Q=float(values[-1]),
                     unit="deg" if hinge else "mm", scale=180/math.pi if hinge else 1000.)
            if frames:
                slopes = np.diff(values) / np.diff(f[:, 0])
                j["track"] = (f[:, 0], slopes, values[:-1] - slopes * f[:-1, 0])
            link["joints"].append(j)
    return [link for link in links if link["joints"]]


def _choose_driver(links, spec):
    candidates = [l for l in links if "frames" not in l["motion"]]
    if not candidates:
        return dict(name="j__driver", part=None, type="hinge", Q=math.tau, unit="deg",
                    scale=180/math.pi, axis=(0, 0, 1), pivot=(0, 0, 0), parts=[], referenceParts=[])
    span = spec["span"]

    def priority(link):
        m = link["motion"]
        angle, length = abs(m["degrees"]), np.linalg.norm(m["slide"])
        if spec["unit"] == "°" and math.isclose(angle, span):
            return (0, 0)
        if spec["unit"] == "mm" and length:
            return (1, abs(length - span))
        return (2, -angle) if angle else (3, -length)

    return min(candidates, key=priority)["joints"][-1]


def _drive_joints(links, spec):
    """All joints with their ratio to the driver. A mechanism of tracks only gets a virtual driver."""
    driver = _choose_driver(links, spec)
    joints = [j for link in links for j in link["joints"]]
    if driver["part"] is None:
        joints.append(driver)
    for j in joints:
        j.update(driver=j is driver, ratio=j["Q"] / driver["Q"])
    return joints, driver


def _inertia_unit(joint):
    return "kg·m²" if joint["type"] == "hinge" else "kg"


def _rounded(values, digits):
    return [round(float(v), digits) + 0. for v in values]  # + 0. turns -0.0 into 0.0


def _joint_layout(j):
    return dict(parts=list(j["parts"]), referenceParts=list(j["referenceParts"]), axis=_rounded(j["axis"], 6),
                pivotMm=_rounded(j["pivot"], 3) if j["type"] == "hinge" else None, inertiaUnit=_inertia_unit(j))


def describe_mechanism_links(scene: dict) -> dict:
    """Which parts move together on which joint. Needs no solver, only a loaded scene."""
    links = _links(scene) if has_mechanism(scene) else []
    joints = _drive_joints(links, scene["driver"])[0] if links else []
    moving = {pid for link in links for pid in link["dynamic"]}
    return dict(
        driver=scene.get("driver"),
        fixedParts=[p["id"] for p in scene["parts"] if p["process"] != "reference" and p["id"] not in moving],
        referenceParts=[p["id"] for p in scene["parts"] if p["process"] == "reference"],
        joints=[dict(name=j["name"], part=j["part"], type=j["type"], unit=j["unit"], driver=j["driver"],
                     ratio=j["ratio"], **_joint_layout(j)) for j in joints],
    )


def _part_contribution(part, joint):
    """Mass and share of one part in the inertia at its joint."""
    # Mirrored meshes have a negative volume and inertia.
    props, sign = part["mesh"].mass_properties, math.copysign(1, part["mesh"].volume)
    kg_per_mm3 = sign * part["density"] * 1e-6
    mass = inertia = kg_per_mm3 * float(props.volume)
    if joint["type"] == "hinge":
        axis = np.asarray(joint["axis"], float)
        arm = np.cross(axis, np.asarray(props.center_mass) - joint["pivot"])
        # Rotation about the centre of mass plus the parallel-axis term, from mm² to m².
        inertia = kg_per_mm3 * float(axis @ props.inertia @ axis + props.volume * (arm @ arm)) * 1e-6
    return dict(id=part["id"], massG=round(mass * 1000, 3), inertia=inertia, inertiaUnit=_inertia_unit(joint)), mass


MAX_SWEEP_PHASES = 48
PROBE_DENSITY = 1.1  # g/cm³, a typical plastic
MIN_PROBE_G = .005  # keeps the default probe of a millimetre well above the smallest mass MuJoCo takes
MIN_PROBE_INERTIA = 1e-14  # kg·m². MuJoCo refuses anything below 1e-15
MAX_SCATTER = 64
SCATTER_TRIES = 31  # the first draw and 30 more
# A ball at rest on an SDF surface buzzes at up to 10 mm/s without going anywhere. Over 50 ms that
# averages out, while a probe that is still under way keeps its speed.
SPEED_WINDOW_S = .05

COLLISION_MODES = ("auto", "sdf", "hull")
CONVEX_FILL = .96  # share of its convex hull that a part fills. Below it, the hull hides a real cavity
SDF_OPTIONS = dict(sdf_iterations="12", sdf_initpoints="40")


@dataclass
class _ContactTrial:
    """Loose rigid probes around the assembly. Lengths in CAD mm."""

    shape: str
    size: float | list[float]
    half: list[float]  # MuJoCo half sizes
    mass_g: float
    inertia: list[float]  # diagonal, kg·m²
    friction: float
    positions: list | None
    zone: np.ndarray | None  # lower and upper corner
    phases: int
    speed: float
    direction: np.ndarray
    settle: float
    zone_part: str | None = None  # the zone moves with this part instead of standing in the world
    scatter: dict | None = None  # count, region (lower and upper corner) and seed

    @property
    def height(self):
        """Centre above the floor for a probe that lies on it."""
        return self.half[2] if self.shape == "box" else self.half[0]

    @property
    def smallest(self):
        return 2 * min(self.half) if self.shape == "box" else 2 * self.half[0]

    @property
    def radius(self):
        """Of the sphere around the probe."""
        return float(np.linalg.norm(self.half)) if self.shape == "box" else sum(self.half)


def _numbers(value, count, field):
    values = np.asarray(value, float)
    if values.shape != (count,) or not np.isfinite(values).all():
        raise ValueError(f"{field} must be {count} finite numbers")
    return values


def _integer(value, low, high, name):
    if isinstance(value, bool) or not math.isfinite(value) or value != int(value) or not low <= value <= high:
        raise ValueError(f"{name} must be an integer from {low} to {high}")
    return int(value)


def _scatter_spec(count, region, seed, positions):
    if count is not None:
        count = _integer(count, 1, MAX_SCATTER, "probe_count")
    if region is None:
        if count is not None and count > 1 and positions is None:
            raise ValueError("probe_count > 1 requires probe_region_mm or explicit probe_positions_mm")
        return None
    region = np.sort(_numbers(region, 6, "probe_region_mm").reshape(2, 3), axis=0)
    return dict(count=count or 8, region=region, seed=_integer(seed, 0, 2**63 - 1, "probe_seed"))


def _contact_trial(shape, size, positions, mass_g, friction, zone, phases, speed, direction, settle,
                   zone_part=None, count=None, region=None, seed=0):
    size = np.atleast_1d(np.asarray(size, float))
    if not np.isfinite(size).all() or (size <= 0).any():
        raise ValueError("probe_size_mm must be finite and positive")
    if shape == "sphere" and size.shape == (1,):
        half = [size[0] / 2]
        volume = 4 / 3 * math.pi * half[0]**3
        inertia = [.4 * half[0]**2] * 3  # per unit of mass, in mm²
        size = float(size[0])
    elif shape == "box" and size.shape in ((1,), (3,)):
        size = [float(v) for v in np.broadcast_to(size, 3)]
        half = [v / 2 for v in size]
        volume = math.prod(size)
        inertia = [(sum(v * v for v in size) - v * v) / 12 for v in size]
    elif shape == "capsule" and size.shape in ((1,), (2,)):
        diameter, length = float(size[0]), float(size[-1] if len(size) == 2 else 2 * size[0])
        if length <= diameter:
            raise ValueError("A capsule needs a length above its diameter. Use a sphere instead")
        size, r, h = [diameter, length], diameter / 2, length - diameter
        half = [r, h / 2]
        tube, caps = math.pi * r * r * h, 4 / 3 * math.pi * r**3
        volume = tube + caps
        across = (tube * (h * h / 12 + r * r / 4) + caps * (.4 * r * r + h * h / 4 + 3 * h * r / 8)) / volume
        inertia = [(tube * r * r / 2 + caps * .4 * r * r) / volume, across, across]
    else:
        raise ValueError("Expected probe_shape sphere (diameter), box (edge or [x, y, z]) or "
                         "capsule (diameter or [diameter, length]) with a matching probe_size_mm")
    if mass_g is None:
        mass_g = max(volume / 1000 * PROBE_DENSITY, MIN_PROBE_G)
    if not math.isfinite(mass_g) or mass_g < 1e-6:
        raise ValueError("probe_mass_g must be finite and at least 0.000001")
    for name, value in (("probe_friction", friction), ("settle_speed_mm_s", settle)):
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"{name} must be finite and non-negative")
    if not math.isfinite(speed):
        raise ValueError("travel_speed_mm_s must be finite")
    direction = _numbers(direction, 3, "travel_dir")
    length = float(np.linalg.norm(direction))
    if not length:
        raise ValueError("travel_dir must not be zero")
    phases = _integer(phases, 1, MAX_SWEEP_PHASES, "sweep_phases")
    if positions is not None:
        positions = [_numbers(p, 3, "Each probe position") for p in positions]
        if not positions:
            raise ValueError("probe_positions_mm must hold at least one position")
    if zone is not None:
        zone = np.sort(_numbers(zone, 6, "target_zone_mm").reshape(2, 3), axis=0)
    elif zone_part is not None:
        raise ValueError("target_zone_part requires target_zone_mm")
    scatter = _scatter_spec(count, region, seed, positions)
    if scatter:
        # Parked in a row far above, until the finished model tells which places are free.
        positions = [*(positions or []),
                     *(np.array([4 * sum(half) * i, 0, 1e4]) for i in range(scatter["count"]))]
    return _ContactTrial(shape, size, half, float(mass_g),
                         [max(v * mass_g * 1e-9, MIN_PROBE_INERTIA) for v in inertia], float(friction),
                         positions, zone, phases, float(speed), direction / length, float(settle), zone_part, scatter)


def _is_concave(mesh):
    """Whether the convex hull is clearly larger than the real shape."""
    from scipy.spatial import QhullError

    try:
        return abs(float(mesh.volume)) / max(abs(float(mesh.convex_hull.volume)), 1e-12) < CONVEX_FILL
    except QhullError:
        return False


def _part_collision_type(mesh, collision_mode) -> str:
    """The MuJoCo geom type: "sdf" follows the real surface, "mesh" its convex hull."""
    if collision_mode == "hull" or not mesh.is_volume:
        return "mesh"
    return "sdf" if collision_mode == "sdf" or _is_concave(mesh) else "mesh"


def _collision_types(parts, collision_mode, warnings, *, meet=False):
    """Geom type per part id. `meet` tells that these parts can touch each other."""
    types = {p["id"]: _part_collision_type(p["mesh"], collision_mode) for p in parts}
    if meet and "sdf" in types.values():
        # Against an SDF, MuJoCo tests only the vertices of a mesh: a plain box sinks through a flat floor.
        types = {p["id"]: _part_collision_type(p["mesh"], "sdf") for p in parts}
    if collision_mode != "hull":
        warnings += [f"{p['id']} is not a watertight solid, so it collides as its convex hull, which fills holes and "
                     "pockets. Repair its mesh for exact SDF collision." for p in parts if not p["mesh"].is_volume]
    return types


def _inside_mesh(mesh, points):
    """Whether each point lies inside, by winding number. Works without a ray engine and for either orientation."""
    turns = []
    for point in points:
        a, b, c = np.moveaxis(mesh.triangles - point, 1, 0)
        la, lb, lc = (np.linalg.norm(v, axis=1) for v in (a, b, c))
        volume = np.einsum("ij,ij->i", a, np.cross(b, c))
        below = (la * lb * lc + np.einsum("ij,ij->i", a, b) * lc + np.einsum("ij,ij->i", b, c) * la +
                 np.einsum("ij,ij->i", c, a) * lb)
        turns.append(2 * np.arctan2(volume, below).sum() / (4 * math.pi))
    return np.abs(turns) > .5


def _blocked_zone_warnings(trial, parts, shapes):
    """Say so when a convex hull closes the cavity in which the target zone lies."""
    if trial.zone is None:
        return []
    low, high = trial.zone
    shares = np.array([(.5, .5, .5), *np.ndindex(2, 2, 2)], float)
    shares[1:] = .1 + .8 * shares[1:]  # corners, moved inward by a tenth
    points = low + shares * (high - low)
    blocked = {True: [], False: []}
    for p in parts:
        if shapes[p["id"]] == "hull" and _is_concave(p["mesh"]):
            hollow = _inside_mesh(p["mesh"].convex_hull, points) & ~_inside_mesh(p["mesh"], points)
            if hollow[0] or hollow.mean() >= .5:
                blocked[bool(p["mesh"].is_volume)].append(p["id"])
    start = "Target zone lies inside the convex hull cavity of {}; probes cannot enter under hull collision. "
    return [start.format(", ".join(blocked[solid])) + advice for solid, advice in (
        (True, "Re-run with --collision auto or --collision sdf."),
        (False, "Repair the mesh so that it is watertight and re-run with --collision auto.")) if blocked[solid]]


def simulation_scope(scene: dict, mode: str, source: dict, *, free_base=False, assembled=False,
                     trial: _ContactTrial | None = None, probe_count=0, shapes: dict | None = None) -> dict:
    """What a run evaluates and what it leaves out. The only place that states this.

    `source` is the input as kind, value, unit and summary. `shapes` tells per part id whether it
    collides as "sdf" or "hull". Parts that are not named collide as their hull.
    """
    import mujoco

    layout = describe_mechanism_links(scene)
    dynamic = [p for p in scene["parts"] if p["process"] != "reference"]
    reference = layout["referenceParts"]
    fixed = layout["fixedParts"]
    moving = [p["id"] for p in dynamic if p["id"] not in fixed]
    driver = next((j for j in layout["joints"] if j["driver"]), None)
    pairs, excluded, skipped, limits = [], [], {}, ["Rigid bodies only: parts never bend, compress, wear or break."]

    def exclude(pair, reason):
        excluded.append(dict(pair=pair, reason=reason))

    motion = ["max_displacement_mm", "settled", "stable"]
    tilt = ["tipped", "max_tilt_deg", "final_tilt_deg"]
    joints = ["inertiaEff", "maxCouplingError"]
    spin = ["peakRpm", "finalRpm", "turns"]
    if mode in ("mechanism", "contact-trial") and driver:
        if driver["type"] == "hinge":
            joints += spin
        else:
            skipped.update(dict.fromkeys(spin, "The driver slides and has no speed of rotation."))
        limits.append("Joints follow their designed ratios exactly: no backlash, bearing friction or motor limits.")
    contacts = True
    if mode == "mechanism":
        exclude("mechanism parts <-> mechanism parts",
                "Joint ratios only. Teeth, surfaces and stops made of geometry do not touch.")
        skipped["partToPartContact"] = "Parts of a mechanism move through each other. Only joint ratios couple them."
        if free_base:
            pairs.append("base <-> floor")
            limits.append("Floor contact covers the whole assembly on its free base, moving parts included.")
            metrics = joints + motion + ["max_contact_force_N"] + tilt
        else:
            contacts = False
            exclude("parts <-> floor", "The base is fixed in space and there is no floor.")
            skipped["max_contact_force_N"] = ("Collisions are off with a fixed base. "
                                              "The reported 0 is not a measurement.")
            skipped.update(dict.fromkeys(tilt, "The base is fixed in space and cannot tip."))
            metrics = joints + motion
    elif mode == "contact-trial":
        pairs += ["moving parts <-> probes"] * bool(moving) + ["fixed parts <-> probes"] * bool(fixed)
        pairs += ["probes <-> floor"] + ["probe <-> probe"] * (probe_count > 1)
        exclude("CAD parts <-> CAD parts",
                "Joint ratios only, so that hubs and shafts that overlap do not eject each other.")
        exclude("CAD parts <-> floor", "The assembly is held at its height in the design.")
        skipped["partToPartContact"] = "Only probes collide. CAD parts pass through each other."
        skipped.update(dict.fromkeys(tilt, "The assembly is held upright and cannot tip."))
        metrics = (joints if driver else []) + motion + [
            "max_contact_force_N", "maxContactForceN", "maxPartContactForceN", "maxFloorContactForceN", "touchedByPart",
            "touchedProbes", "finalSpeedMmS", "trajectoryMm"]
        capture = ["capturedProbes", "captureRate"]
        if trial and trial.zone is not None:
            metrics += capture
        else:
            skipped.update(dict.fromkeys(capture, "No target_zone_mm was given."))
        drive = source["value"]["drive"]
        if drive and drive["kind"] == "rpm":
            limits.append("The drive for a set rpm gives at most 400 × inertiaEff. A heavy probe slows or stalls it, "
                          "see finalRpm. Give a torque to model a motor.")
        limits.append("Probes are rigid stand-ins with a small rolling resistance. No soft or foam compression, no "
                      "adhesion and no elastic deformation of several bodies.")
        limits.append("Contact forces are the largest at a single contact point. A flat face shares its load over "
                      "several. max_contact_force_N and maxContactForceN include the floor and other probes, "
                      "maxPartContactForceN only counts CAD parts.")
        limits.append(f"Final speeds are the mean over the last {SPEED_WINDOW_S * 1000:g} ms.")
        if trial and trial.zone_part:
            metrics += ["zoneRelativeEndMm", "zoneRelativeSpeedMmS"]
            limits.append(f"The target zone moves with {trial.zone_part}, and a probe settles relative to that part.")
        elif trial and trial.speed and trial.zone is not None:
            limits.append("The target zone stays in place while the assembly travels.")
    else:
        moving, fixed = [p["id"] for p in dynamic], []
        pairs.append("dynamic parts <-> floor")
        if any(not PAYLOAD_REF_RE.match(pid) for pid in reference):
            pairs.append("dynamic parts <-> reference parts")
        if assembled or len(dynamic) < 2:
            if len(dynamic) > 1:
                exclude("part <-> part", "The assembled parts form one rigid group.")
            skipped["partToPartContact"] = ("The assembled parts form one rigid group." if len(dynamic) > 1 else
                                            "There is only one physical part.")
        else:
            pairs.append("part <-> part")
        if driver:
            skipped["jointMotion"] = "Joints are ignored here. Use mode mechanism to move them."
        metrics = motion + ["max_contact_force_N"] + tilt
    if reference and "dynamic parts <-> reference parts" not in pairs:
        exclude("reference parts <-> everything", "Reference parts are only shown. They have no mass and no contact.")
    if source["kind"] == "interactive":
        # The same quantities under their names in the live stream.
        metrics += ["phase", "rpm", "torqueNm", "grabN"]
        live = dict(contactN="max_contact_force_N", tilt="max_tilt_deg")
        metrics += [key for key, name in live.items() if name in metrics]
        skipped.update({key: skipped[name] for key, name in live.items() if name in skipped})
    skipped["elasticDeformation"] = "The solver is rigid-body only. Use d.stress() for the load on a single part."
    used = dict(sdf=[], hull=[])
    if contacts:
        shapes = shapes or {}
        for p in dynamic:
            used[shapes.get(p["id"], "hull")].append(p["id"])
        concave = dict(sdf=[], hull=[])
        for p in scene["parts"]:
            if (p["process"] != "reference" or p["id"] in shapes) and _is_concave(p["mesh"]):
                concave[shapes.get(p["id"], "hull")].append(p["id"])
        if used["hull"]:
            limits.append("Convex parts collide as their convex hull, which is their real shape.")
        if concave["sdf"]:
            limits.append("Exact rigid-body SDF collision keeps the holes, pockets and gaps open in: "
                          + ", ".join(concave["sdf"]) + ".")
        if concave["hull"]:
            limits.append("Convex hull collision fills the holes, pockets and gaps of: "
                          + ", ".join(concave["hull"]) + ".")
    return dict(
        mode=mode, solver=f"MuJoCo {mujoco.__version__}", bodyModel="rigid", input=source,
        parts=dict(moving=moving, fixed=fixed, reference=reference),
        contacts=dict(evaluated=contacts, pairs=pairs, excluded=excluded, collisionShapes=used),
        evaluatedMetrics=metrics, notEvaluated=skipped, limitations=limits,
    )


def _run_input(mode, drive, driver, *, height_mm, tilt_deg, force, target_part, trial, probe_count):
    """The input of a batch run for its scope. `drive` is flick, rpm or torque with its value."""
    kind, value = drive
    unit, notes = None, []
    if driver:
        if kind == "flick":
            text = "One flick of the driver"
        elif kind == "rpm":
            unit, text = "rpm", f"Driver held at {value:g} rpm"
        else:
            unit = "N·m" if driver["type"] == "hinge" else "N"
            text = f"Constant {value:g} {unit} on the driver"
    if mode == "contact-trial":
        value = dict(drive=dict(kind=kind, value=value, unit=unit) if driver else None, probeCount=probe_count,
                     sweepPhases=trial.phases, travelSpeedMmS=trial.speed)
        kind, unit = mode, None
        notes = [text] if driver else []
        if trial.speed:
            notes.append(f"assembly travels at {trial.speed:g} mm/s")
        notes.append(f"{probe_count} {trial.shape} probe{'s' * (probe_count > 1)}")
        if trial.phases > 1:
            notes.append(f"{trial.phases} start phases")
        if trial.zone_part:
            notes.append(f"target zone moves with {trial.zone_part}")
        text = notes.pop(0)
    elif mode == "drop":
        kind, value, unit, text = "drop", height_mm, "mm", f"Dropped from {height_mm:g} mm"
    elif mode == "stability":
        kind, value, unit, text = "tilt", tilt_deg, "deg", f"Standing on a floor tilted by {tilt_deg:g}°"
    elif mode == "push":
        kind, value, unit = "push", list(force), "N"
        text = f"Pushed with {', '.join(f'{v:g}' for v in force)} N on {target_part or 'all parts'}"
    if tilt_deg and mode != "stability":
        notes.append(f"gravity tilted by {tilt_deg:g}°")
    if any(force) and mode != "push":
        notes.append(f"pushed with {', '.join(f'{v:g}' for v in force)} N")
    follows = dict(targetZonePart=trial.zone_part) if trial and trial.zone_part else {}
    return dict(kind=kind, value=value, unit=unit, summary=", ".join([text, *notes]), **follows)


def _vec(v):
    return " ".join(str(float(x)) for x in v)


def _compile_model(xml, parts):
    import mujoco

    try:
        return mujoco.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    except ValueError as exc:
        message = str(exc)
        if "mjMINVAL" in message or "inertia of moving bodies" in message:
            for part in parts:
                pid = part["id"]
                if f"'b_{pid}'" in message or f"'m_{pid}'" in message:
                    size = " × ".join(f"{v:.6g}" for v in part["mesh"].extents)
                    raise ValueError(
                        f"Part {pid} ({size} mm) has too little mass or inertia for MuJoCo. "
                        "Check the units. If the STL was exported in meters, re-import with --scale 1000."
                    ) from exc
        raise


def _compile_scene(xml, parts, warnings):
    """Compile, and give up the exact inertia or SDF of a part that MuJoCo refuses, never silently.

    Returns the model and the collision shape per part id.
    """
    geoms = {geom.get("mesh"): geom for geom in xml.iter("geom") if geom.get("mesh")}
    while True:
        sdf = [geom for geom in geoms.values() if geom.get("type") == "sdf"]
        for key, value in SDF_OPTIONS.items():
            if sdf:
                xml.find("option").set(key, value)
            else:
                xml.find("option").attrib.pop(key, None)
        try:
            model = _compile_model(xml, parts)
        except ValueError as exc:
            message = str(exc)
            reason = message.splitlines()[0]
            named = [name for name, geom in geoms.items() if any(
                re.search(rf"(?<!\w){re.escape(key)}(?!\w)", message) for key in (name, geom.get("name")))]
            exact = [mesh for mesh in xml.findall("./asset/mesh[@inertia]") if mesh.get("name") in named]
            refused = [geom for geom in sdf if geom.get("mesh") in named]
            if exact and (not refused or re.search("inertia|volume|orient", message)):
                del exact[0].attrib["inertia"]
                warnings.append(f"{exact[0].get('name')}: exact inertia rejected, using default ({reason})")
                continue
            if named and not refused or not sdf:
                raise
            # An error without a name can come from any SDF. If it does not, the next round raises it.
            for geom in refused[:1] or sdf:
                geom.set("type", "mesh")
                warnings.append(f"{geom.get('mesh').removeprefix('m_')}: SDF collision rejected, using its convex hull, "
                                f"which fills holes and pockets ({reason})")
            continue
        return model, {name.removeprefix("m_"): "sdf" if geom.get("type") == "sdf" else "hull"
                       for name, geom in geoms.items()}


def _add_probes(world, trial, parts, links, z):
    """Loose bodies of their own collision group, so that they meet the parts, the floor and each other."""
    if trial.positions is None:
        moving = {pid for link in links for pid in link["dynamic"]}
        below = [p for p in parts if p["id"] in moving] or parts[:1]
        centers, masses = zip(*map(_mass_properties, below))
        x, y, _ = np.average(centers, axis=0, weights=masses)
        trial.positions = [np.array([x, y, trial.height - z])]
    add = ET.SubElement
    # Resistance to twist and roll grows with the size. A perfect sphere would else roll for ever.
    friction = _vec((trial.friction, .1 * trial.height / 1000, .02 * trial.height / 1000))
    for i, position in enumerate(trial.positions):
        name = f"probe_{i}"
        body = add(world, "body", name=name, pos=_vec((position + [0, 0, z]) / 1000))
        add(body, "freejoint", name="j_" + name)
        add(body, "inertial", pos="0 0 0", mass=str(trial.mass_g / 1000), diaginertia=_vec(trial.inertia))
        # MuJoCo uses the larger friction of two geoms unless one has priority.
        geom = add(body, "geom", name=name, type=trial.shape, size=_vec(np.array(trial.half) / 1000),
                   contype="4", conaffinity="7", priority="1", condim="6", friction=friction, solref="0.002 1")
        if trial.shape == "capsule":
            geom.set("zaxis", "1 0 0")  # lies on the floor along X


def build_mechanism(scene: dict, tmp_dir: Path, *, friction=0.6, free_base=False,
                    trial: _ContactTrial | None = None, collision="hull") -> MechanismModel:
    """The jointed model. A contact trial adds a floor and probes, and also takes a rigid assembly."""
    import mujoco

    links = _links(scene) if scene.get("driver") else []
    if not links and not trial:
        raise ValueError("This project has no mechanism")
    parts = [p for p in scene["parts"] if p["process"] != "reference"]
    z = -min(float(p["mesh"].bounds[0, 2]) for p in parts)
    shift = _vec((0, 0, z / 1000))
    spec = scene["driver"]
    joints, driver = _drive_joints(links, spec) if links else ([], None)
    base = bool(free_base or trial and trial.speed)
    # Contact groups: 1 floor, 2 CAD parts, 4 probes. CAD parts never meet each other, only the free
    # base meets the floor, and probes meet everything.
    part_bits, floor_affinity = (("2", "4"), "4") if trial else (("2", "1"), "2") if free_base else (("0", "0"), None)
    xml = ET.Element("mujoco")
    add = ET.SubElement
    add(xml, "compiler", angle="radian")
    if trial:
        # Probes of a millimetre need short steps, and contact work far below the default tolerance.
        add(xml, "option", timestep="0.0005", integrator="implicitfast", tolerance="1e-12")
    else:
        add(xml, "option", timestep="0.002", integrator="implicitfast")
    asset = add(xml, "asset")
    world = add(xml, "worldbody")
    equality = add(xml, "equality")
    friction_vec = f"{friction} 0.005 0.0001"
    parent = world
    if floor_affinity:
        add(world, "geom", name="floor", type="plane", size="3 3 0.01",
            contype="1", conaffinity=floor_affinity, friction=friction_vec)
    if base:
        parent = add(world, "body", name="base", pos=shift)
        if free_base:
            add(parent, "freejoint", name="j_base")
        else:
            # The base follows its speed whatever it hits: 100 times the mass of the assembly.
            weight = sum(_mass_properties(p)[1] for p in parts) / 1000
            add(parent, "joint", name="j_travel", type="slide", axis=_vec(trial.direction), armature=str(100 * weight))
        if all(p.get("motion") for p in parts):
            # A free parent must have positive mass even without any base parts.
            add(parent, "inertial", pos="0 0 0", mass="1e-6", diaginertia="1e-9 1e-9 1e-9")
        shift = "0 0 0"

    bodies = {}
    for link in links:
        body = add(parent, "body", name="b_" + link["id"], pos=shift)
        for pid in link["parts"]:
            bodies[pid] = body
        for j in link["joints"]:
            j["element"] = add(body, "joint", name=j["name"], type=j["type"], axis=_vec(j["axis"]))
            if j["type"] == "hinge":
                j["element"].set("pos", _vec(np.array(link["motion"]["pivot"]) / 1000))
    if driver and driver["part"] is None:
        body = add(parent, "body", name="b__driver", pos=shift)
        add(body, "inertial", pos="0 0 0", mass="0.001", diaginertia="1e-6 1e-6 1e-6")
        driver["element"] = add(body, "joint", name="j__driver", type="hinge", axis="0 0 1")

    warnings = []
    # With a fixed base nothing collides, so the shape does not matter.
    types = _collision_types(parts, collision if floor_affinity else "hull", warnings)
    for i, p in enumerate(parts):
        path = Path(tmp_dir) / f"part_{i}.stl"
        p["mesh"].export(str(path))
        pid = p["id"]
        add(asset, "mesh", name="m_" + pid, file=str(path.resolve()), scale="0.001 0.001 0.001",
            inertia="exact")
        add(bodies.get(pid, parent), "geom", name="g_" + pid, type=types[pid], mesh="m_" + pid,
            pos="0 0 0" if pid in bodies else shift, density=str(p["density"] * 1000),
            contype=part_bits[0], conaffinity=part_bits[1], friction=friction_vec)
    if trial:
        _add_probes(world, trial, parts, links, z)

    for j in joints:
        element = j.pop("element")
        if j is driver:
            if not spec["loop"]:
                element.attrib.update(limited="true", range=_vec(sorted([0, j["Q"]])),
                                      solreflimit="0.004 1", solimplimit="0.99 0.9999 0.0001")
        else:
            add(equality, "joint", name="eq_" + j["name"], joint1=j["name"], joint2=driver["name"],
                polycoef=f'0 {j["ratio"]} 0 0 0', solref="0.004 1", solimp="0.99 0.9999 0.0001")

    model, shapes = _compile_scene(xml, parts, warnings)
    data = mujoco.MjData(model)
    m = MechanismModel(model, data, links, joints, driver, z, warnings, base, shapes=shapes)
    if trial:
        found = [model.joint(f"j_probe_{i}") for i in range(len(trial.positions))]
        m.probes = dict(geom=[model.geom(f"probe_{i}").id for i in range(len(found))],
                        qadr=np.array([j.qposadr[0] for j in found])[:, None] + np.arange(3),
                        dof=np.array([j.dofadr[0] for j in found])[:, None] + np.arange(3))
        if trial.speed:
            slide = model.joint("j_travel")
            m.travel = int(slide.qposadr[0]), int(slide.dofadr[0]), trial.speed / 1000
    if not driver:
        mujoco.mj_forward(model, data)
        return m
    by_id = {p["id"]: p for p in parts}
    for j in joints:
        shares = [_part_contribution(by_id[pid], j) for pid in j["parts"]]
        j.update(contributions=[share for share, _ in shares], massG=round(sum(kg for _, kg in shares) * 1000, 3))
        jid = model.joint(j["name"]).id
        j.update(qadr=int(model.jnt_qposadr[jid]), dof=int(model.jnt_dofadr[jid]))
        if j is not driver:
            j["eq"] = model.equality("eq_" + j["name"]).id
    update_couplings(m)
    mujoco.mj_forward(model, data)
    r = np.zeros(model.nv)
    for j in joints:
        r[j["dof"]] = 1 if j is driver else model.eq_data[j["eq"], 1]
    mr = np.empty_like(r)
    mujoco.mj_mulM(model, data, mr, r)
    inertia = float(r @ mr)
    spin = spec.get("spin")
    if spin:
        s = math.degrees(driver["Q"]) / spec["span"]
        damping, impulse = spin["damping"] / s**2, spin["impulse"] / s
    else:
        # A slide's nominal launch speed scales with its stroke (in metres).
        speed = 7.33 if driver["type"] == "hinge" else abs(driver["Q"]) / 0.6
        damping, impulse = inertia, inertia * speed
    driver.update(limited=not spec["loop"], inertiaEff=inertia, damping=damping, impulse=impulse,
                  speed=driver["Q"] / spec["seconds"])
    model.dof_damping[driver["dof"]] = damping
    return m


def _set_driver(m, q):
    """Put the driver at q and every coupled joint where its ratio wants it."""
    m.data.qpos[m.driver["qadr"]] = q
    update_couplings(m)
    for j in m.joints:
        if j is not m.driver:
            a0, a1 = m.model.eq_data[j["eq"], :2]
            m.data.qpos[j["qadr"]] = a0 + a1 * q


def update_couplings(m: MechanismModel) -> None:
    phase = float(m.data.qpos[m.driver["qadr"]]) / m.driver["Q"]
    turns = math.floor(phase)
    u = phase - turns
    for j in m.joints:
        if "track" in j:
            times, slopes, offsets = j["track"]
            i = bisect_right(times, u) - 1
            slope = slopes[i]
            m.model.eq_data[j["eq"], :2] = (
                offsets[i] + turns * (j["Q"] - slope), slope / m.driver["Q"]
            )


def _driver_bias(m):
    """Reflect gravity and velocity-dependent loads through the joint ratios."""
    return sum(float(m.data.qfrc_bias[k["dof"]]) *
               (1 if k is m.driver else float(m.model.eq_data[k["eq"], 1])) for k in m.joints)


def _gravity_loads(m, positions):
    """Static gravity load on the driver at each driver position, positive against +q."""
    import mujoco

    probe = replace(m, data=mujoco.MjData(m.model))
    probe.data.qpos[:] = m.data.qpos  # keeps the pose of a free base
    loads = []
    for q in positions:
        _set_driver(probe, q)
        mujoco.mj_forward(m.model, probe.data)
        loads.append(_driver_bias(probe))
    update_couplings(m)
    return np.array(loads)


FLICK_MARGIN = 1.05  # spare energy: 1.0 only just reaches the stop, much more slams into it
FLICK_SAMPLES = 32  # poses along the travel, exact enough for a lever over 180°


def _flick_impulse(m, direction=1):
    """Launch toward the farther stop and reach it. Looping drivers keep the requested direction."""
    j = m.driver
    if not j["limited"]:
        return direction * j["impulse"]
    lo, hi = m.model.joint(j["name"]).range
    q = float(m.data.qpos[j["qadr"]])
    if q - lo != hi - q:
        direction = -1 if q - lo > hi - q else 1
    travel = max(q - lo, hi - q)
    step = direction * travel / FLICK_SAMPLES
    loads = _gravity_loads(m, q + step * (np.arange(FLICK_SAMPLES) + .5))
    # A lever may have to pass a summit before its stop, so the highest point counts.
    work = max(0., float(np.cumsum(loads * step).max()))
    # The damper takes at most damping / inertia * travel from the speed on the way.
    speed = math.sqrt(2 * FLICK_MARGIN * work / j["inertiaEff"]) + j["damping"] / j["inertiaEff"] * travel
    # Faster than a fifth of the travel per step, the solver no longer resolves the motion.
    speed = min(speed, travel / (5 * m.model.opt.timestep))
    return direction * max(j["impulse"], j["inertiaEff"] * speed)


def _gravity_holds(m):
    """Whether gravity acts on the driver here, or right beside an equilibrium."""
    j = m.driver
    q, near = float(m.data.qpos[j["qadr"]]), .02 * abs(j["Q"])
    loads = _gravity_loads(m, (q - near, q, q + near))
    # Rounding in the inertia of a balanced part gives far smaller accelerations.
    return float(np.abs(loads).max()) / j["inertiaEff"] > (.5 if j["type"] == "hinge" else .05)


def _drive_force(m, rpm=None, speed=None):
    """Force that holds the load and follows `speed`, else `rpm`, else the speed of the design."""
    j = m.driver
    target = speed if speed is not None else j["speed"] if rpm is None else rpm * (math.tau / 60)
    error = target - float(m.data.qvel[j["dof"]])
    return _driver_bias(m) + j["inertiaEff"] * max(-400., min(400., 40 * error))


def _joint_state(m):
    return {j["name"]: dict(part=j["part"], type=j["type"], unit=j["unit"], driver=j["driver"],
                            q=float(m.data.qpos[j["qadr"]]) * j["scale"],
                            qd=float(m.data.qvel[j["dof"]]) * j["scale"]) for j in m.joints}


def _body_pose(data, bid):
    return dict(origin=(data.xpos[bid] * 1000).tolist(), quat=data.xquat[bid].tolist())


def mechanism_state(m: MechanismModel, scene: dict) -> dict:
    import mujoco
    from .geometry import at

    # mj_step integrates qpos after computing xpos. Refresh transforms at the new time.
    mujoco.mj_kinematics(m.model, m.data)
    phase = float(m.data.qpos[m.driver["qadr"]]) / m.driver["Q"] if m.driver else 0.
    poses = {}
    for link in m.links:
        pose = _body_pose(m.data, m.model.body("b_" + link["id"]).id)
        for pid in link["parts"]:
            poses[pid] = pose.copy()
    fixed = (_body_pose(m.data, m.model.body("base").id) if m.base else
             dict(origin=[0., 0., m.z_shift_mm], quat=[1., 0., 0., 0.]))
    carried = fixed["origin"] if m.travel else [0, 0, m.z_shift_mm]
    for p in scene["parts"]:
        if p["process"] == "reference":
            mat = at(p.get("motion"), phase % 1 if m.driver and not m.driver["limited"] else phase)
            quat = np.empty(4)
            mujoco.mju_mat2Quat(quat, mat[:3, :3].flatten())
            poses[p["id"]] = dict(origin=(mat[:3, 3] + carried).tolist(), quat=quat.tolist())
        elif p["id"] not in poses:
            poses[p["id"]] = fixed.copy()
    joints = _joint_state(m)
    rpm = joints[m.driver["name"]]["qd"] / 6 if m.driver and m.driver["type"] == "hinge" else 0.
    return dict(poses=poses, joints=joints, phase=phase, rpm=rpm)


def _quat_tilt_deg(q):
    """Angle in degrees between body +Z axis and world +Z axis for quaternion [w, x, y, z]."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    # Z-column of rotation matrix: [2(xz+wy), 2(yz-wx), 1-2(x^2+y^2)]
    zz = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    return math.degrees(math.acos(zz))


def _mass_properties(p):
    mesh = p["mesh"]
    volume = abs(float(mesh.volume)) if mesh.is_volume else float(np.prod(mesh.extents) * 0.5)
    try:
        com = np.asarray(mesh.center_mass if mesh.is_volume else mesh.centroid, float)
    except ValueError:
        com = mesh.bounds.mean(axis=0)
    return com, max(volume / 1000, 0.01) * p["density"]


@dataclass
class _FreeModel:
    model: object
    data: object
    z_shift_mm: float
    # Each free body rotates around its assembly or part COM in CAD coordinates.
    bodies: dict
    riders: dict
    warnings: list[str]
    shapes: dict  # part id -> "sdf" or "hull"


def _build_free(scene, tmp_dir, *, friction, assembled, height_mm, collision="hull"):
    import mujoco

    parts = scene["parts"]
    dynamic = [p for p in parts if p["process"] != "reference"]
    if not dynamic:
        raise ValueError("No physical parts found to simulate")
    z = height_mm - min(float(p["mesh"].bounds[0, 2]) for p in dynamic)
    xml = ET.Element("mujoco")
    add = ET.SubElement
    warnings = []
    solid = [p for p in parts if p["process"] != "reference" or not PAYLOAD_REF_RE.match(p["id"])]
    types = _collision_types(solid, collision, warnings,
                             meet=len(solid) > len(dynamic) or len(dynamic) > 1 and not assembled)
    # Two SDF surfaces sink into each other at the coarse step and with the soft contact of hulls.
    timestep, solref = ("0.0005", "0.004 1") if "sdf" in types.values() else ("0.002", "0.01 0.8")
    add(xml, "option", timestep=timestep, integrator="implicitfast")
    asset = add(xml, "asset")
    world = add(xml, "worldbody")
    friction_vec = f"{friction:.3f} 0.005 0.0001"
    add(world, "geom", name="floor", type="plane", size="2 2 0.01",
        friction=friction_vec, solref="0.01 0.8")
    props = {}
    payload = []
    for i, p in enumerate(parts):
        pid = p["id"]
        if p["process"] == "reference" and PAYLOAD_REF_RE.match(pid):
            payload.append(pid)
            continue
        props[pid] = _mass_properties(p)
        com = props[pid][0]
        path = tmp_dir / f"part_{i}.stl"
        p["mesh"].copy().apply_translation(-com).export(str(path))
        add(asset, "mesh", name="m_" + pid, file=str(path.resolve()), scale="0.001 0.001 0.001")
        if p["process"] == "reference":
            add(world, "geom", name="ref_" + pid, type=types[pid], mesh="m_" + pid,
                pos=_vec((com + [0, 0, z]) / 1000), friction=friction_vec)

    groups = [dynamic] if assembled and len(dynamic) > 1 else [[p] for p in dynamic]
    origins = {}
    for group in groups:
        key = group[0]["id"]
        name = "assembly" if len(group) > 1 else "b_" + key
        centers, masses = zip(*(props[p["id"]] for p in group))
        center = np.average(centers, axis=0, weights=np.maximum(masses, 0.1))
        pos = np.round((center + [0, 0, z]) / 1000, 6)
        body = add(world, "body", name=name, pos=_vec(pos))
        add(body, "freejoint", name="j_assembly" if len(group) > 1 else "j_" + key)
        for p in group:
            pid = p["id"]
            origins[pid] = (name, pos * 1000 - [0, 0, z] if len(group) > 1 else center)
            rel = np.round((props[pid][0] - center) / 1000, 6)
            add(body, "geom", name="g_" + pid, type=types[pid], mesh="m_" + pid, pos=_vec(rel),
                density=f'{p["density"] * 1000:.1f}', friction=friction_vec, solref=solref)
    model, shapes = _compile_scene(xml, dynamic, warnings)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    bodies = {pid: (model.body(name).id, center) for pid, (name, center) in origins.items()}
    carrier = dynamic[0]["id"] if assembled else "shell_bottom"
    riders = {pid: carrier for pid in payload if carrier in bodies}
    penetration = max((-float(c.dist) * 1000 for c in data.contact), default=0.)
    if penetration > 0.5:
        warnings.append(f"Initial contact penetration is {penetration:.2f} mm. Convex collision "
                        "shapes can eject nested parts. Use --assembled for joined assemblies.")
    return _FreeModel(model, data, z, bodies, riders, warnings, shapes)


def _free_poses(free, scene):
    poses = {}
    for pid, (bid, center) in free.bodies.items():
        pose = _body_pose(free.data, bid)
        pose["origin"] = (pose["origin"] - free.data.xmat[bid].reshape(3, 3) @ center).tolist()
        poses[pid] = pose
    for p in scene["parts"]:
        if p["process"] == "reference":
            poses[p["id"]] = poses.get(free.riders.get(p["id"]), dict(
                origin=[0., 0., free.z_shift_mm], quat=[1., 0., 0., 0.]))
    return poses


def _contact_force(model, data, log=None):
    """The largest force of a single contact. A trial log also keeps the peaks of each probe."""
    import mujoco

    peak = 0.
    force = np.zeros(6)
    for i in range(data.ncon):
        mujoco.mj_contactForce(model, data, i, force)
        size = float(np.linalg.norm(force[:3]))
        peak = max(peak, size)
        if log is not None:
            log.touch(*data.contact[i].geom, size)
    return peak


def _set_gravity(model, degrees):
    angle = math.radians(degrees)
    model.opt.gravity[:] = [9.81 * math.sin(angle), 0., -9.81 * math.cos(angle)]


def _step_mechanism(m, force):
    """Apply the generalized drive in addition to any grab force for this step."""
    import mujoco

    if m.travel:
        qadr, dof, speed = m.travel
        m.data.qpos[qadr], m.data.qvel[dof] = speed * m.data.time, speed
    j = m.driver
    if not j:
        mujoco.mj_step(m.model, m.data)
        return
    m.data.qfrc_applied[j["dof"]] += force
    update_couplings(m)
    mujoco.mj_step(m.model, m.data)
    # MuJoCo limits are compliant. At a hard end stop remove the small residual
    # penetration and only the outward component of velocity.
    if j["limited"]:
        q = m.data.qpos[j["qadr"]]
        lower, upper = sorted((0., j["Q"]))
        if q < lower or q > upper:
            m.data.qpos[j["qadr"]] = max(lower, min(upper, q))
            if (q - m.data.qpos[j["qadr"]]) * m.data.qvel[j["dof"]] > 0:
                m.data.qvel[j["dof"]] = 0.


def _coupling_error(m):
    if not m.driver:
        return 0.
    update_couplings(m)
    q = m.data.qpos[m.driver["qadr"]]
    error = 0.
    for j in m.joints:
        if j is not m.driver:
            a0, a1 = m.model.eq_data[j["eq"], :2]
            error = max(error, abs(float(m.data.qpos[j["qadr"]] - (a0 + a1*q))))
    return error


def _joint_report(m, state=None):
    if state is None:
        state = _joint_state(m)
    return [dict(name=j["name"], **state[j["name"]], ratio=j["ratio"],
                 follows=None if j is m.driver else m.driver["name"], **_joint_layout(j),
                 massG=j["massG"], partContributions=j["contributions"]) for j in m.joints]


def _significant(value):
    """Four decimals, or four digits for the forces of a millimetre probe, which start at 1e-5 N."""
    return round(value, 4) if value >= 1 else float(f"{value:.4g}")


def _swept_below_floor(m, scene):
    """Moving parts that dip through the floor somewhere on their way. The floor does not stop them."""
    from .geometry import at

    warnings = []
    for p in scene["parts"]:
        if p["process"] != "reference" and p.get("motion"):
            low = min(float((p["mesh"].vertices @ mat[2, :3] + mat[2, 3]).min())
                      for mat in (at(p["motion"], t) for t in np.linspace(0, 1, 25))) + m.z_shift_mm
            if low < -.1:
                warnings.append(f"{p['id']} passes {-low:.1f} mm below the floor on its way and can crush "
                                "probes against it. The floor lies at the lowest point of the assembled pose.")
    return warnings


def _scatter_probes(m, trial):
    """Draw a free place for each scattered probe. The same seed gives the same places."""
    import mujoco

    spec, first = trial.scatter, len(trial.positions) - trial.scatter["count"]
    low, high = spec["region"]
    rng = np.random.default_rng(spec["seed"])
    floor = trial.height - m.z_shift_mm
    # A place has to be free wherever the driver starts.
    starts = [replace(m, data=mujoco.MjData(m.model)) for _ in range(trial.phases if m.driver else 1)]
    for index, start in enumerate(starts):
        if m.driver:
            _set_driver(start, index / trial.phases * m.driver["Q"])
    cad = [g for g in range(m.model.ngeom) if m.model.geom(g).name.startswith("g_")]

    def free(i, position):
        if any(np.linalg.norm(position - other) < 2.1 * trial.radius for other in trial.positions[:i]):
            return False
        for start in starts:
            start.data.qpos[m.probes["qadr"][i]] = (position + [0, 0, m.z_shift_mm]) / 1000
            mujoco.mj_kinematics(m.model, start.data)
            mujoco.mj_collision(m.model, start.data)
            if any(c.dist * 1000 < -.1 * trial.smallest and m.probes["geom"][i] in c.geom and
                   np.isin(c.geom, cad).any() for c in start.data.contact):
                return False
        return True

    crowded = []
    for i in range(first, len(trial.positions)):
        for _ in range(SCATTER_TRIES):
            position = rng.uniform(low, high)
            position[2] = max(position[2], floor)
            if free(i, position):
                break
        else:
            crowded.append(f"probe_{i}")
        trial.positions[i] = position
        m.model.qpos0[m.probes["qadr"][i]] = (position + [0, 0, m.z_shift_mm]) / 1000
    if m.driver:
        update_couplings(m)
    if crowded:
        m.warnings.append(f"No free place found in probe_region_mm for {', '.join(crowded)}. They may overlap a part or "
                          "another probe. Enlarge the region or use fewer or smaller probes.")


FORCE_KEYS = ("maxPartContactForceN", "maxFloorContactForceN", "maxContactForceN")


class _TrialLog:
    """Starts one trial at its driver phase and follows the probes through it."""

    def __init__(self, m, trial, index, steps):
        import mujoco

        self.m, self.trial, self.index = m, trial, index
        self.phase = index / trial.phases
        mujoco.mj_resetData(m.model, m.data)
        if m.driver:
            _set_driver(m, self.phase * m.driver["Q"])
        mujoco.mj_forward(m.model, m.data)
        # Peak force of each probe against CAD parts, the floor and other probes.
        self.forces = {kind: np.zeros(len(trial.positions)) for kind in ("part", "floor", "probe")}
        self.touched = np.zeros(len(trial.positions), bool)
        self.probe_of = {geom: i for i, geom in enumerate(m.probes["geom"])}
        self.floor = m.model.geom("floor").id
        self.recent = deque(maxlen=round(SPEED_WINDOW_S / m.model.opt.timestep) + 1)
        self.zone_body = trial.zone_part and int(m.model.geom("g_" + trial.zone_part).bodyid[0])
        self.samples = set(np.linspace(0, steps, 31).round().astype(int).tolist())
        self.paths = [[] for _ in trial.positions]
        self.depth = 0.
        self.warnings = []
        for contact in m.data.contact:
            if contact.dist * 1000 < -.1 * trial.smallest:
                obstacle, probe = sorted(map(int, contact.geom), key=lambda g: g in self.probe_of)
                name = m.model.geom(obstacle).name.removeprefix("g_")
                hull = m.shapes.get(name) == "hull"
                self.warnings.append(
                    f"probe_{self.probe_of[probe]} starts inside {name}. It is pushed out, so its forces and path mean "
                    f"nothing. {'The convex collision shape also fills holes and pockets. ' * hull}Move the probe.")

    def touch(self, geom1, geom2, force):
        for geom, other in ((geom1, geom2), (geom2, geom1)):
            i = self.probe_of.get(int(geom))
            if i is None:
                continue
            kind = "probe" if int(other) in self.probe_of else "floor" if other == self.floor else "part"
            self.forces[kind][i] = max(self.forces[kind][i], force)
            self.touched[i] |= kind == "part"

    def _in_zone_part(self):
        """Probe centres in the CAD frame of the part that carries the zone, wherever it is now."""
        import mujoco

        data, shift = self.m.data, [0, 0, self.m.z_shift_mm]
        if not self.zone_body:  # a part of the world body
            return self.positions
        # mj_step leaves the body poses one step behind qpos.
        mujoco.mj_kinematics(self.m.model, data)
        # The frame of a body is the CAD frame of its parts. Row vectors, so this is the inverse rotation.
        return (self.positions + shift - data.xpos[self.zone_body] * 1000) @ data.xmat[self.zone_body].reshape(3, 3)

    def record(self, step, t):
        data, probes = self.m.data, self.m.probes
        self.t = round(t, 4)
        self.positions = data.qpos[probes["qadr"]] * 1000 - [0, 0, self.m.z_shift_mm]
        self.local = self._in_zone_part() if self.trial.zone_part else self.positions
        self.recent.append((t, self.positions, self.local))
        if data.ncon:
            self.depth = max(self.depth, -float(data.contact.dist.min()) * 1000)
        if step in self.samples:
            self._sample()

    def _sample(self):
        for path, position in zip(self.paths, self.positions):
            path.append([self.t, *_rounded(position, 3)])

    def result(self):
        if self.paths[0][-1][0] != self.t:
            self._sample()  # stopped early
        if not self.warnings and self.depth > .25 * self.trial.smallest:
            self.warnings = [f"Probes were pressed {self.depth:.2f} mm deep into a surface. They are too small for this "
                             "speed or pinched, so the forces are unreliable."]
        zone, probes, attached = self.trial.zone, [], self.trial.zone_part is not None
        (t0, *start), (t1, *end) = self.recent[0], self.recent[-1]
        # Displacement in the frame of the part, so a rotating part carries its probes at rest too.
        speeds, local_speeds = (np.linalg.norm(b - a, axis=1) / max(t1 - t0, 1e-9) for a, b in zip(start, end))
        for i, start in enumerate(self.trial.positions):
            end, local = self.positions[i], self.local[i]
            inside = None if zone is None else bool((zone[0] <= local).all() and (local <= zone[1]).all())
            relative = dict(zoneRelativeEndMm=_rounded(local, 3),
                            zoneRelativeSpeedMmS=round(float(local_speeds[i]), 3)) if attached else {}
            force = {kind: _significant(float(peak[i])) for kind, peak in self.forces.items()}
            probes.append(dict(
                id=f"probe_{i}", startMm=_rounded(start, 3), endMm=_rounded(end, 3),
                displacementMm=round(float(np.linalg.norm(end - start)), 3),
                finalSpeedMmS=round(float(speeds[i]), 3), **relative, maxContactForceN=max(force.values()),
                maxPartContactForceN=force["part"], maxFloorContactForceN=force["floor"],
                touchedByPart=bool(self.touched[i]), inZone=inside,
                captured=None if inside is None else inside and bool(local_speeds[i] <= self.trial.settle),
                trajectoryMm=self.paths[i]))
        return dict(index=self.index, startPhase=round(self.phase, 4),
                    **{key: max(p[key] for p in probes) for key in FORCE_KEYS},
                    touchedProbes=sum(p["touchedByPart"] for p in probes),
                    capturedCount=None if zone is None else sum(p["captured"] for p in probes),
                    probeCount=len(probes), probes=probes)


def _trial_report(trial, trials):
    zone, total = trial.zone, trial.phases * len(trial.positions)
    captured = None if zone is None else sum(t["capturedCount"] for t in trials)
    scatter = trial.scatter and dict(trial.scatter)
    if scatter:
        low, high = scatter.pop("region").tolist()
        scatter = dict(scatter=dict(scatter, regionMm=dict(min=low, max=high)))
    return dict(
        probeSpec=dict(shape=trial.shape, sizeMm=trial.size, massG=trial.mass_g, friction=trial.friction,
                       count=len(trial.positions), **scatter or {}),
        targetZoneMm=None if zone is None else dict(min=zone[0].tolist(), max=zone[1].tolist()),
        targetZonePart=trial.zone_part,
        travel=dict(speedMmS=trial.speed, dir=_rounded(trial.direction, 6)) if trial.speed else None,
        sweepPhases=trial.phases, trials=trials,
        summary=dict(totalTrials=trial.phases, totalProbes=total, capturedProbes=captured,
                     captureRate=None if zone is None else round(captured / total, 4),
                     touchedProbes=sum(t["touchedProbes"] for t in trials),
                     **{key: max(t[key] for t in trials) for key in FORCE_KEYS}),
    )


def simulate(project, *, mode="drop", height_mm=40.0, tilt_deg=0.0, force_n=(0, 0, 0),
             target_part=None, duration_s=None, friction=0.6, assembled=False, torque_nm=None,
             flick=False, rpm=None, free_base=False, probe_shape="sphere", probe_size_mm=2.0,
             probe_positions_mm=None, probe_mass_g=None, probe_friction=0.35, target_zone_mm=None,
             sweep_phases=1, travel_speed_mm_s=0.0, travel_dir=(1.0, 0.0, 0.0), settle_speed_mm_s=5.0,
             collision: str | None = None, target_zone_part: str | None = None, probe_count: int | None = None,
             probe_region_mm: tuple[float, float, float, float, float, float] | None = None,
             probe_seed: int = 0) -> dict:
    """Run and record a free-body simulation, a mechanism, or a contact trial.

    A contact trial puts loose rigid probes around the assembly and records what its parts do to
    them, once per start phase of the driver. Probe positions are centres in CAD mm. By default one
    probe lies on the floor below the moving parts. A probe is a sphere (diameter), a box (edge or
    [x, y, z]) or a capsule along X (diameter or [diameter, overall length]). target_zone_mm is a box
    (x1, y1, z1, x2, y2, z2) in CAD mm. A probe that ends in it below settle_speed_mm_s is captured.
    travel_speed_mm_s moves the whole assembly along travel_dir.

    target_zone_part attaches the zone to a part: given where the part stands in the model, it then
    moves with the part, and speeds count relative to it. probe_region_mm is a box in CAD mm in which
    probe_count probes (8 by default) get free places from probe_seed, after any explicit positions.

    collision "sdf" follows the real surface of the parts, "hull" fills their holes and pockets, and
    "auto" uses SDF for concave parts only. The default is auto in a contact trial, else hull.
    """
    from .pipeline import revision as project_revision

    try:
        import mujoco
    except ImportError as exc:
        raise ValueError("Physics simulation requires mujoco in the T3 Build engine venv.") from exc

    if mode not in ("drop", "stability", "push", "mechanism", "contact-trial"):
        raise ValueError("Unknown simulation mode")
    if collision not in (None, *COLLISION_MODES):
        raise ValueError(f"collision must be one of {', '.join(COLLISION_MODES)}")
    trial, notes = None, []
    mechanism = mode in ("mechanism", "contact-trial")
    if sum((torque_nm is not None, rpm is not None, bool(flick))) > 1:
        raise ValueError("Select at most one of torque_nm, rpm and flick")
    if duration_s is None:
        duration_s = 3. if mechanism else 1.5
    fx, fy, fz = map(float, force_n)
    for name, value in (("force", fx), ("force", fy), ("force", fz), ("height", height_mm),
                        ("tilt", tilt_deg), ("duration", duration_s), ("friction", friction),
                        ("torque", torque_nm), ("rpm", rpm)):
        if value is None and name in ("torque", "rpm"):
            continue
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
    if height_mm < 0 or friction < 0:
        raise ValueError("height and friction must be non-negative")
    if duration_s <= 0:
        raise ValueError("duration must be positive")
    if mode == "contact-trial":
        if free_base:
            raise ValueError("A contact trial holds the base. Use travel_speed_mm_s to move the assembly")
        trial = _contact_trial(probe_shape, probe_size_mm, probe_positions_mm, probe_mass_g, probe_friction,
                               target_zone_mm, sweep_phases, travel_speed_mm_s, travel_dir, settle_speed_mm_s,
                               target_zone_part, probe_count, probe_region_mm, probe_seed)
        if probe_count is not None and not trial.scatter and trial.positions and probe_count != len(trial.positions):
            notes.append("probe_count was ignored: without probe_region_mm, probe_positions_mm sets the "
                         f"{len(trial.positions)} probes.")
        friction = trial.friction  # every contact of a trial has a probe, whose friction has priority
    else:
        given = dict(
            probe_shape=probe_shape != "sphere", probe_size_mm=np.atleast_1d(probe_size_mm).tolist() not in ([2.], [None]),
            probe_positions_mm=probe_positions_mm is not None, probe_mass_g=probe_mass_g is not None,
            probe_friction=probe_friction not in (.35, None), probe_count=probe_count is not None,
            probe_region_mm=probe_region_mm is not None, probe_seed=bool(probe_seed),
            target_zone_mm=target_zone_mm is not None, target_zone_part=target_zone_part is not None,
            sweep_phases=sweep_phases not in (1, None), travel_speed_mm_s=bool(travel_speed_mm_s),
            travel_dir=travel_dir is not None and list(travel_dir) != [1, 0, 0],
            settle_speed_mm_s=settle_speed_mm_s not in (5, None))
        ignored = [name for name, value in given.items() if value]
        if ignored:
            notes.append(f"{', '.join(ignored)} only apply to mode contact-trial and were ignored in mode {mode}.")
    if mode == "mechanism" and not free_base and collision in ("auto", "sdf"):
        notes.append(f"collision {collision} was ignored: with a fixed base the parts of a mechanism touch nothing.")
    collision = collision or ("auto" if trial else "hull")
    project = Path(project).resolve()
    # Read before the scene, so that an edit during the run makes the result count as stale.
    revision = project_revision(project)
    scene = load_scene(project)
    title, parts = scene["title"], scene["parts"]
    dynamic = [p for p in parts if p["process"] != "reference"]
    if not dynamic:
        raise ValueError("No physical parts found to simulate")
    if target_part is not None and not any(p["id"] == target_part for p in dynamic):
        raise ValueError(f"Unknown part: {target_part}")
    if trial and trial.zone_part is not None and not any(p["id"] == trial.zone_part for p in dynamic):
        raise ValueError(f"Unknown target_zone_part: {trial.zone_part}")
    if not any((fx, fy, fz)):
        if mode == "push":
            fx = 2.
        if mode == "stability" and not tilt_deg:
            tilt_deg = 15.
    if mechanism:
        fx = fy = fz = 0.
    with _no_log_file(), tempfile.TemporaryDirectory(prefix="o3d_mujoco_") as tmp:
        drive = (("torque", torque_nm) if torque_nm is not None else
                 ("rpm", rpm) if rpm is not None else ("flick", None))
        input_kind = drive[0]
        driver = None
        if mechanism:
            sim = build_mechanism(scene, Path(tmp), friction=friction, free_base=free_base, trial=trial,
                                  collision=collision)
            driver = sim.driver
            if rpm is not None and driver and driver["type"] == "slide":
                raise ValueError("rpm requires a hinge driver")
            if not driver and (rpm is not None or torque_nm is not None or flick):
                raise ValueError("This project has no mechanism to drive")
            body_ids = {p["id"]: sim.model.geom("g_" + p["id"]).bodyid[0] for p in dynamic}
        else:
            sim = _build_free(scene, Path(tmp), friction=friction, assembled=assembled,
                              height_mm=height_mm if mode == "drop" else 0.5, collision=collision)
            body_ids = {pid: bid for pid, (bid, _) in sim.bodies.items()}
            targets = {body_ids[target_part]} if target_part is not None else set(body_ids.values())
            force_start = 0.25 if mode == "stability" else 0.10
            force_end = 0.65 if mode == "stability" else max(0.5, duration_s * 0.7)
        sim.warnings += notes
        if trial and trial.scatter:
            _scatter_probes(sim, trial)
        probe_count = len(trial.positions) if trial else 0
        source = _run_input(mode, drive, driver, height_mm=height_mm, tilt_deg=tilt_deg, force=(fx, fy, fz),
                            target_part=target_part, trial=trial, probe_count=probe_count)
        scope = simulation_scope(scene, mode, source, free_base=free_base, assembled=assembled, trial=trial,
                                 probe_count=probe_count, shapes=sim.shapes)
        model, data, z_shift_mm = sim.model, sim.data, sim.z_shift_mm
        _set_gravity(model, tilt_deg)
        mujoco.mj_forward(model, data)
        dt = model.opt.timestep
        steps = max(1 if mechanism else 10, round(duration_s / dt))
        dyn_meta, centers = [], {}
        for p in dynamic:
            pid = p["id"]
            centers[pid], mass = _mass_properties(p)
            dyn_meta.append(dict(id=pid, label=p["label"], mass_g=round(mass, 2),
                                 com_orig_mm=centers[pid]))
        reference_centers = {p["id"]: p["mesh"].center_mass for p in parts if p["process"] == "reference"}
        part_max_speed = dict.fromkeys(centers, 0.)
        max_disp = max_tilt = max_contact_f = peak_rpm = max_error = 0.
        instability, trials = [], []
        # Automatic resets can clear warning counts before the last frame.
        warning_counts = data.warning.number.copy()
        tilt_bodies = set(body_ids.values())
        if mechanism:
            tilt_bodies = {model.body("base").id if free_base else 0}
        if trial:
            sim.warnings += _swept_below_floor(sim, scene) + _blocked_zone_warnings(trial, dynamic, sim.shapes)

        for index in range(trial.phases if trial else 1):
            # The replay, the final poses and the summary per part show the last trial.
            frames, part_init_pos, torque = [], {}, 0.
            replay_s = duration_s
            log = _TrialLog(sim, trial, index, steps) if trial else None
            if driver:
                # Include the applied input at t=0, even for a 2 ms flick shorter
                # than the interval between two replay frames.
                if input_kind == "flick":
                    torque = _driver_bias(sim) + _flick_impulse(sim) / dt
                elif input_kind == "rpm":
                    torque = _drive_force(sim, rpm)
                else:
                    torque = torque_nm

            for step in range(steps + 1):
                t_now = step * dt
                if step and mechanism:
                    data.qfrc_applied[:] = 0
                    if input_kind == "flick" and step > 1:
                        torque = 0.
                    elif driver and input_kind == "rpm":
                        torque = _drive_force(sim, rpm)
                    _step_mechanism(sim, torque)
                elif step:
                    data.xfrc_applied[:] = 0
                    if force_start <= t_now <= force_end:
                        for bid in targets:
                            data.xfrc_applied[bid, :3] = np.array([fx, fy, fz]) / len(targets)
                    mujoco.mj_step(model, data)

                np.maximum(warning_counts, data.warning.number, out=warning_counts)
                arrays = (data.qpos, data.qvel, data.qacc, data.xpos, data.xquat, data.xmat, data.cvel)
                if not all(np.isfinite(a).all() for a in arrays):
                    if not frames:
                        raise ValueError("Non-finite initial MuJoCo state")
                    instability.append("Non-finite MuJoCo state. Replay stopped at the last valid frame.")
                    replay_s = frames[-1]["t"]
                    break
                if step and mechanism:
                    max_error = max(max_error, _coupling_error(sim))
                    if driver and driver["type"] == "hinge":
                        peak_rpm = max(peak_rpm, abs(float(data.qvel[driver["dof"]])) * 60 / math.tau)
                    max_contact_f = max(max_contact_f, _contact_force(model, data, log))
                if log:
                    log.record(step, t_now)

                # Keep legacy free-body replay cadence. Mechanism frames are spaced
                # unevenly by a step for a true 60 Hz average.
                if step and step != steps:
                    if mechanism and step != round(len(frames) / (60 * dt)):
                        continue
                    if not mechanism and step % round(.016 / dt):
                        continue
                state = mechanism_state(sim, scene) if mechanism else {}
                poses = state.pop("poses") if mechanism else _free_poses(sim, scene)
                if not mechanism:
                    poses = {pid: poses[pid].copy() for pid in (*centers, *sim.riders)}
                for pid, pose in poses.items():
                    bid = body_ids.get(pid)
                    if bid is not None:
                        rot = data.xmat[bid].reshape(3, 3)
                        com = pose["origin"] + rot @ centers[pid]
                        start = part_init_pos.setdefault(pid, com)
                        max_disp = max(max_disp, float(np.linalg.norm(com - start)))
                        speed = float(np.linalg.norm(data.cvel[bid, 3:6]) * 1000)
                        part_max_speed[pid] = max(part_max_speed[pid], speed)
                    else:
                        rot = np.empty(9)
                        mujoco.mju_quat2Mat(rot, np.asarray(pose["quat"]))
                        com = pose["origin"] + rot.reshape(3, 3) @ reference_centers[pid]
                    pose["com"] = com.tolist()
                    if not mechanism:
                        for key in pose:
                            pose[key] = [round(v, 4 if key == "quat" else 2) for v in pose[key]]
                tilt = max(_quat_tilt_deg(data.xquat[bid]) for bid in tilt_bodies)
                contact = _contact_force(model, data, log)
                max_contact_f = max(max_contact_f, contact)
                max_tilt = max(max_tilt, tilt)
                if mechanism:
                    state["torqueNm"] = torque
                frames.append(dict(t=round(t_now, 3), tilt=round(tilt, 1),
                                   contactN=_significant(contact) if trial else round(contact, 2),
                                   poses=poses, **state))
            if log:
                trials.append(log.result())
                sim.warnings += log.warnings

        # Final summary metrics
        for i, count in enumerate(warning_counts):
            if count:
                name = mujoco.mjtWarning(i).name.removeprefix("mjWARN_")
                instability.append(f"MuJoCo {name} ({count}): simulation may be unstable.")
        if peak_rpm > 50000:
            instability.append(f"Unrealistic peak speed {peak_rpm:,.0f} RPM exceeds 50,000 RPM.")
        if max_error > 0.05:
            instability.append(f"Maximum coupling error {max_error:.4g} exceeds 0.05.")
        warnings = list(dict.fromkeys(sim.warnings + instability))
        last_poses = frames[-1]["poses"]
        part_results = []
        total_mass_g = sum(pm["mass_g"] for pm in dyn_meta)
        weighted_com = np.zeros(3)
        for pm in dyn_meta:
            p0 = part_init_pos[pm["id"]]
            p1 = np.array(last_poses[pm["id"]]["com"])
            disp = float(np.linalg.norm(p1 - p0))
            weighted_com += np.array(pm["com_orig_mm"]) * pm["mass_g"]
            part_results.append(
                {
                    "id": pm["id"],
                    "label": pm["label"],
                    "mass_g": pm["mass_g"],
                    "initial_com_mm": [round(float(v), 2) for v in p0],
                    "final_com_mm": [round(float(v), 2) for v in p1],
                    "displacement_mm": round(disp, 2),
                    "final_tilt_deg": round(_quat_tilt_deg(last_poses[pm["id"]]["quat"]), 1),
                    "max_speed_mm_s": round(part_max_speed[pm["id"]], 1),
                }
            )

        com_total = (weighted_com / max(total_mass_g, 1e-6)).tolist()
        final_tilt = frames[-1]["tilt"] if mechanism else max(pr["final_tilt_deg"] for pr in part_results)
        tipped = bool(final_tilt > 35.0 or max_tilt > 45.0)
        final_speed = max(
            float(np.linalg.norm(data.cvel[body_ids[pm["id"]], 3:6]) * 1000.0) for pm in dyn_meta
        )
        settled = bool(not instability and final_speed < 15.0)
        if trial:
            key = "zoneRelativeSpeedMmS" if trial.zone_part else "finalSpeedMmS"
            speeds = [p[key] for t in trials for p in t["probes"]]
            settled = not instability and max(speeds) <= trial.settle
        elif mechanism:
            settled = settled and all(abs(data.qvel[j["dof"]]) < (0.05 if j["type"] == "hinge" else 0.015)
                                      for j in sim.joints)
        # A trial asks what happens to the probes, so there only the solver can be unstable.
        stable = not instability if trial else bool(settled and (mechanism or not tipped))

        payload = {
            "ok": True,
            "engine": f"MuJoCo {mujoco.__version__}",
            "title": title,
            "mode": mode,
            "revision": revision,
            "collision": collision,
            "scope": scope,
            "assembled": assembled,
            "duration_s": round(replay_s, 2),
            "gravity_m_s2": 9.81,
            "tilt_deg": round(float(tilt_deg), 1),
            "drop_height_mm": round(float(height_mm), 1) if mode == "drop" else 0.0,
            "applied_force_N": [round(fx, 2), round(fy, 2), round(fz, 2)],
            "friction": round(float(friction), 2),
            "z_shift_mm": round(float(z_shift_mm), 2),
            "total_mass_g": round(total_mass_g, 2),
            "center_of_mass_mm": [round(float(v), 2) for v in com_total],
            "stable": stable,
            "warnings": warnings,
            "settled": settled,
            "tipped": tipped,
            "max_tilt_deg": round(max_tilt, 1),
            "final_tilt_deg": round(final_tilt, 1),
            "max_displacement_mm": round(max_disp, 2),
            "max_contact_force_N": _significant(max_contact_f) if trial else round(max_contact_f, 2),
            "parts": part_results,
            "frames_count": len(frames),
            "frames": frames,
        }

        if driver:
            name, layout = driver["name"], describe_mechanism_links(scene)
            payload["mechanism"] = dict(
                driverJoint=name, driverPart=driver["part"], input=input_kind,
                inertiaEff=driver["inertiaEff"], inertiaEffUnit=_inertia_unit(driver), damping=driver["damping"],
                peakRpm=peak_rpm, finalRpm=frames[-1]["rpm"],
                turns=(frames[-1]["joints"][name]["q"] - frames[0]["joints"][name]["q"]) / 360
                if driver["type"] == "hinge" else 0., maxCouplingError=max_error,
                fixedParts=layout["fixedParts"], referenceParts=layout["referenceParts"],
                joints=_joint_report(sim, frames[-1]["joints"]), warnings=warnings,
            )
        if trial:
            payload["contactTrial"] = _trial_report(trial, trials)

    out_json = project / "try_physics.json"
    _write_replay(out_json, payload)

    # Also build/refresh the self-contained T3 Code interactive 3D preview HTML
    from .t3_preview import export_preview

    viewer_info = export_preview(project, output=project / "t3_preview.html")

    summary = {k: v for k, v in payload.items() if k != "frames"}
    summary["output"] = str(out_json)
    summary["viewer"] = viewer_info["html"]
    return summary
