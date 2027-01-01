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

from commands import BY_WORDS

from .answer import Say, japanese, join
from .robot import ASSEMBLED, CompiledRobot, Joint, loose_graph, mechanism_graph, part_pose, robot_graph, spaced, surface, world_option
from .robot import load_model as _compile_model
from .scene import GRAVITY, Body, is_keepout, is_physical, is_reference, load, swept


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


def unbuilt_warnings(project) -> list:
    """A warning if the source changed after the version that a run will show, else nothing."""
    from .pipeline import revision, unbuilt_source_edits

    if not unbuilt_source_edits(project):
        return []
    built = revision(project)
    return [Say(f"The source was edited after {built} was built, so this result shows the older shape. Run `t3build build` first.",
                f"{built} を作った後にソースが編集されています。この結果は編集前の形のものです。先に `t3build build` を実行してください。")]


def load_scene(project: Path) -> dict:
    """Read a single revision, including motions in assembly coordinates."""
    loaded = load(project)
    fields = ("id", "label", "color", "process", "density", "explode", "motion", "mesh")
    parts = [{key: part[key] for key in (*fields, "mass_g", "collide", "weighed", "locked", "keepout") if key in part} for part in loaded["parts"]]
    robot = dict(robot=loaded["robot"]) if loaded["robot"] else {}
    unhandled = sorted({r.kind for r in loaded["relations"] if r.study is None and r.kind in ("load", "seam", "contact")})
    extra = dict(unhandled_relations=unhandled) if unhandled else {}
    return dict(title=loaded["title"], parts=parts, driver=loaded["driver"],
                steps=loaded["steps"], version=loaded["version"], gravity=loaded["gravity"], **robot, **extra)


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
    robot: CompiledRobot | None = None
    frames: dict = field(default_factory=dict)  # part id -> body and link origin, for part_pose()


def _links(scene):
    """Bodies of the mechanism. Parts with the same motion are rigidly coupled into one."""
    links = []
    for p in scene["parts"]:
        motion = p.get("motion")
        if not motion or p["process"] == "reference":
            continue
        link = next((l for l in links if l["motion"] == motion), None)
        if link is None:
            link = dict(id=p["id"], motion=motion, axis=motion["axis"], pivot=motion["pivot"], dynamic=[], joints=[])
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
            components.append(("rot", link["axis"], np.radians(f[:, 1])))
        else:
            slide = np.array(motion["slide"], float)
            length = float(np.linalg.norm(slide))
            components = [("slide", slide / (length or 1), [length / 1000]),
                          ("rot", link["axis"], [math.radians(motion["degrees"])])]
        for key, axis, values in components:
            if not any(values):
                continue
            hinge = key == "rot"
            j = dict(name=f'j_{link["id"]}_{key}', part=link["id"], axis=axis, parts=link["dynamic"],
                     referenceParts=link["reference"], pivot=link["pivot"],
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
        fixedParts=[p["id"] for p in scene["parts"] if is_physical(p) and p["id"] not in moving],
        referenceParts=[p["id"] for p in scene["parts"] if is_reference(p) and not is_keepout(p)],
        joints=[dict(name=j["name"], part=j["part"], type=j["type"], unit=j["unit"], driver=j["driver"],
                     ratio=j["ratio"], **_joint_layout(j)) for j in joints],
    )


def _part_contribution(part, joint):
    """Mass and share of one part in the inertia at its joint."""
    body = Body.of(part)
    mass = inertia = body.mass / 1000
    if joint["type"] == "hinge":
        axis = np.asarray(joint["axis"], float)
        arm = np.cross(axis, body.com - joint["pivot"])
        # Rotation about the centre of mass plus the parallel-axis term, from g·mm² to kg·m².
        inertia = float(axis @ body.inertia @ axis + body.mass * (arm @ arm)) * 1e-9
    return dict(id=part["id"], massG=round(body.mass, 3), inertia=inertia, inertiaUnit=_inertia_unit(joint)), mass


MAX_SWEEP_PHASES = 48
PROBE_DENSITY = 1.1  # g/cm³, a typical plastic
MIN_PROBE_G = .005  # keeps the default probe of a millimetre well above the smallest mass MuJoCo takes
MIN_PROBE_INERTIA = 1e-14  # kg·m². MuJoCo refuses anything below 1e-15
MAX_SCATTER = 64
SCATTER_TRIES = 31  # the first draw and 30 more
FLOOR_WINDOW_S = .2  # averages out the rocking of a robot that stands. Longer would still see a landing
# A ball at rest on an SDF surface buzzes at up to 10 mm/s without going anywhere. Over 50 ms that
# averages out, while a probe that is still under way keeps its speed.
SPEED_WINDOW_S = .05

COLLISION_MODES = ("auto", "sdf", "hull")
CONVEX_FILL = .96  # share of its convex hull that a part fills. Below it, the hull hides a real cavity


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
    """Collision shape per part id. `meet` tells that these parts can touch each other."""
    types = {p["id"]: _part_collision_type(p["mesh"], collision_mode) for p in parts}
    if meet and "sdf" in types.values():
        # Against an SDF, MuJoCo tests only the vertices of a mesh: a plain box sinks through a flat floor.
        types = {p["id"]: _part_collision_type(p["mesh"], "sdf") for p in parts}
    if collision_mode != "hull":
        warnings += [Say(f"{p['id']} is not a watertight solid, so it collides as its convex hull, which fills holes and "
                         "pockets. Repair its mesh for exact SDF collision.",
                         f"{p['id']} は閉じた立体ではないため、穴やくぼみが埋まる凸包で衝突を計算します。正確な SDF で計算するにはメッシュを修復してください。")
                     for p in parts if not p["mesh"].is_volume]
    # What d.part(collide=) names wins over the choice for the whole run.
    stated = {p["id"]: p["collide"] for p in parts if p.get("collide", "hull") != "hull"}
    return {pid: "hull" if kind == "mesh" else kind for pid, kind in {**types, **stated}.items()}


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
    start_ja = "目標範囲が {} の凸包で埋まったくぼみの中にあります。凸包の衝突ではプローブが入れません。"
    return [Say(start.format(", ".join(blocked[solid])) + advice, start_ja.format(", ".join(blocked[solid])) + advice_ja)
            for solid, advice, advice_ja in (
                (True, "Re-run with --collision auto or --collision sdf.",
                 "--collision auto か --collision sdf で計算し直してください。"),
                (False, "Repair the mesh so that it is watertight and re-run with --collision auto.",
                 "メッシュを閉じた立体に修復し、--collision auto で計算し直してください。")) if blocked[solid]]


PAIRS = {pair: Say(pair, ja) for pair, ja in {
    "mechanism parts <-> mechanism parts": "機構の部品 × 機構の部品", "base <-> floor": "ベース × 床", "parts <-> floor": "部品 × 床",
    "moving parts <-> probes": "動く部品 × プローブ", "fixed parts <-> probes": "固定部品 × プローブ",
    "probes <-> floor": "プローブ × 床", "probe <-> probe": "プローブ × プローブ", "CAD parts <-> CAD parts": "CAD 部品 × CAD 部品",
    "CAD parts <-> floor": "CAD 部品 × 床", "dynamic parts <-> floor": "動く部品 × 床",
    "dynamic parts <-> reference parts": "動く部品 × 参照部品", "part <-> part": "部品 × 部品",
    "reference parts <-> everything": "参照部品 × すべて", "jointed parts <-> each other": "関節でつながる部品どうし"}.items()}


def simulation_scope(scene: dict, mode: str, source: dict, *, free_base=False, assembled=False,
                     trial: _ContactTrial | None = None, probe_count=0, shapes: dict | None = None,
                     robot: CompiledRobot | None = None) -> dict:
    """What a run evaluates and what it leaves out. The only place that states this.

    `source` is the input as kind, value, unit and summary. `shapes` names the collision shape per part
    id. Parts that are not named collide as their hull. `robot` is the model if its joints move.
    """
    import mujoco

    layout = describe_mechanism_links(scene)
    dynamic = [p for p in scene["parts"] if p["process"] != "reference"]
    reference = layout["referenceParts"]
    fixed = layout["fixedParts"]
    moving = [p["id"] for p in dynamic if p["id"] not in fixed]
    driver = next((j for j in layout["joints"] if j["driver"]), None)
    pairs, excluded, skipped, limits = [], [], {}, [
        Say("Rigid bodies only: parts never bend, compress, wear or break.",
            "剛体だけを計算します。部品は曲がらず、縮まず、摩耗も破損もしません。")]

    def exclude(pair, reason, ja):
        excluded.append(dict(pair=PAIRS[pair], reason=Say(reason, ja)))

    motion = ["max_displacement_mm", "settled", "stable"]
    tilt = ["tipped", "max_tilt_deg", "final_tilt_deg"]
    joints = ["inertiaEff", "maxCouplingError"]
    spin = ["peakRpm", "finalRpm", "turns"]
    if mode in ("mechanism", "contact-trial") and driver:
        if driver["type"] == "hinge":
            joints += spin
        else:
            skipped.update(dict.fromkeys(spin, Say("The driver slides and has no speed of rotation.",
                                                    "駆動は直動なので、回転数はありません。")))
        limits.append(Say("Joints follow their designed ratios exactly: no backlash, bearing friction or motor limits.",
                          "関節は設計どおりの比で正確に動きます。ガタ、軸受の摩擦、モーターの限界は含みません。"))
    contacts, on_floor = True, False
    if mode == "mechanism":
        exclude("mechanism parts <-> mechanism parts",
                "Joint ratios only. Teeth, surfaces and stops made of geometry do not touch.",
                "関節の比だけで動きます。歯、面、形状で作ったストッパーは接触しません。")
        skipped["partToPartContact"] = Say(
            "Parts of a mechanism move through each other. Only joint ratios couple them.",
            "機構の部品どうしはすり抜けます。関節の比だけで連動します。")
        if free_base:
            pairs.append("base <-> floor")
            limits.append(Say("Floor contact covers the whole assembly on its free base, moving parts included.",
                              "床との接触は、固定していないベースに載った全体（動く部品を含む）で計算します。"))
            metrics = joints + motion + ["max_contact_force_N"] + tilt
            on_floor = True
        else:
            contacts = False
            exclude("parts <-> floor", "The base is fixed in space and there is no floor.",
                    "ベースは空間に固定され、床はありません。")
            skipped["max_contact_force_N"] = Say(
                "Collisions are off with a fixed base. The reported 0 is not a measurement.",
                "ベース固定では衝突を計算しません。表示される 0 は測定値ではありません。")
            skipped.update(dict.fromkeys(tilt, Say("The base is fixed in space and cannot tip.",
                                                    "ベースは空間に固定され、倒れません。")))
            metrics = joints + motion
    elif mode == "contact-trial":
        pairs += ["moving parts <-> probes"] * bool(moving) + ["fixed parts <-> probes"] * bool(fixed)
        pairs += ["probes <-> floor"] + ["probe <-> probe"] * (probe_count > 1)
        exclude("CAD parts <-> CAD parts",
                "Joint ratios only, so that hubs and shafts that overlap do not eject each other.",
                "関節の比だけで動かします。重なったハブと軸が弾き合うのを防ぐためです。")
        exclude("CAD parts <-> floor", "The assembly is held at its height in the design.",
                "全体は設計した高さに保たれます。")
        skipped["partToPartContact"] = Say("Only probes collide. CAD parts pass through each other.",
                                           "衝突するのはプローブだけです。CAD 部品どうしはすり抜けます。")
        skipped.update(dict.fromkeys(tilt, Say("The assembly is held upright and cannot tip.",
                                                "全体は直立に保たれ、倒れません。")))
        metrics = (joints if driver else []) + motion + [
            "max_contact_force_N", "maxContactForceN", "maxPartContactForceN", "maxFloorContactForceN", "touchedByPart",
            "touchedProbes", "finalSpeedMmS", "trajectoryMm"]
        capture = ["capturedProbes", "captureRate"]
        if trial and trial.zone is not None:
            metrics += capture
        else:
            skipped.update(dict.fromkeys(capture, Say("No target_zone_mm was given.",
                                                       "目標範囲（target_zone_mm）が指定されていません。")))
        drive = source["value"]["drive"]
        if drive and drive["kind"] == "rpm":
            limits.append(Say("The drive for a set rpm gives at most 400 × inertiaEff. A heavy probe slows or stalls it, "
                              "see finalRpm. Give a torque to model a motor.",
                              "回転数を指定した駆動の力は最大で 400 × inertiaEff です。重いプローブでは遅くなるか止まります"
                              "（finalRpm を参照）。モーターを再現するにはトルクを指定してください。"))
        limits.append(Say("Probes are rigid stand-ins with a small rolling resistance. No soft or foam compression, no "
                          "adhesion and no elastic deformation of several bodies.",
                          "プローブは、わずかな転がり抵抗を持つ剛体の代用品です。柔らかい物や発泡材の圧縮、粘着、"
                          "複数の物体の弾性変形は計算しません。"))
        limits.append(Say("Contact forces are the largest at a single contact point. A flat face shares its load over "
                          "several. max_contact_force_N and maxContactForceN include the floor and other probes, "
                          "maxPartContactForceN only counts CAD parts.",
                          "接触力は 1 つの接触点での最大値です。平らな面では荷重が複数の点に分かれます。max_contact_force_N と "
                          "maxContactForceN は床や他のプローブとの接触も含み、maxPartContactForceN は CAD 部品との接触だけです。"))
        window = f"{SPEED_WINDOW_S * 1000:g} ms"
        limits.append(Say(f"Final speeds are the mean over the last {window}.", f"最後の速さは、終わりの {window} の平均です。"))
        if trial and trial.zone_part:
            metrics += ["zoneRelativeEndMm", "zoneRelativeSpeedMmS"]
            limits.append(Say(f"The target zone moves with {trial.zone_part}, and a probe settles relative to that part.",
                              f"目標範囲は {trial.zone_part} と一緒に動きます。プローブが静止したかどうかも、その部品を基準に見ます。"))
        elif trial and trial.speed and trial.zone is not None:
            limits.append(Say("The target zone stays in place while the assembly travels.",
                              "全体が移動しても、目標範囲は動きません。"))
    elif robot:
        root = robot.layout.links[0].parts
        moving, fixed = ([p["id"] for p in dynamic if (p["id"] in root) == still] for still in (False, True))
        pairs.append("part <-> part")
        exclude("jointed parts <-> each other", "They overlap around their joint by design, so their limits are d.joint(limits=) only.",
                "関節のまわりで重なる設計なので、可動範囲は d.joint(limits=) だけで決まります。")
        excluded += robot.excluded
        metrics = motion + ["max_contact_force_N", "maxJointError", "peakEffort"]
        if robot.footing != "floor":
            fixed_base = robot.footing == "fixed"
            exclude("parts <-> floor", *(
                ("The base is fixed in space and there is no floor.", "ベースは空間に固定され、床はありません。") if fixed_base else
                ("No gravity pulls the design down, so it floats and there is no floor.", "下向きの重力が無いため、宙に浮き、床はありません。")))
            skipped.update(dict.fromkeys(tilt, Say("The base is fixed in space and cannot tip.", "ベースは空間に固定され、倒れません。")
                                         if fixed_base else Say("Nothing tips over where no gravity pulls it down.",
                                                                "下向きの重力が無い所では、倒れることはありません。")))
            skipped["totalFloorForceN"] = excluded[-1]["reason"]
        else:
            pairs.append("parts <-> floor")
            metrics += tilt
            on_floor = True
        limits.append(Say("Each motor holds its joint with a PD controller inside a straight line from stall force to free speed. "
                          "No battery sag, gear backlash, bearing play or sensor noise, and no motor that gets weaker as it warms up.",
                          "各モーターは、停動の力から無負荷の速さまでの直線の範囲で、PD 制御により関節を保ちます。"
                          "電池の電圧低下、歯車のガタ、軸受の遊び、センサーのノイズ、熱くなったモーターが弱くなることは含みません。"))
        if source["kind"] == "interactive":
            skipped["motorHeat"] = Say("Only a run of `t3build physics` adds up the current of the motors.",
                                       "モーターの電流と発熱は、`t3build physics` の実行でだけ集計します。")
        else:
            wound = [j for j in robot.motors if j.motor["coil"]]
            metrics += ["motorHeat"] * bool(wound)
            for key, names, text, ja in (
                ("motorHeat", [j.name for j in robot.motors if not j.motor["coil"]],
                 "stall force and free speed do not tell the current. Describe the motor by volts, kt and r",
                 "停動の力と無負荷の速さだけでは電流が分かりません。モーターを volts・kt・r で指定してください"),
                ("thermalLoad", [j.name for j in wound if not j.motor["coil"]["iCont"]],
                 "the current that the motor bears for ever is not known. Set i_cont",
                 "モーターが流し続けられる電流が分かりません。i_cont を指定してください"),
            ):
                if names:
                    skipped[key] = Say(f"{', '.join(names)}: {text}.", f"{', '.join(names)}: {ja}。")
        guessed = [j.name for j in robot.motors if j.motor["estimated"]]
        if guessed:
            limits.append(Say(f"The rotor inertia is an estimate for: {', '.join(guessed)}. Set d.joint(armature=) to state it.",
                              f"回転子の慣性は推定値です: {', '.join(guessed)}。d.joint(armature=) で指定できます。"))
    else:
        moving, fixed, on_floor = [p["id"] for p in dynamic], [], True
        pairs.append("dynamic parts <-> floor")
        if any(not PAYLOAD_REF_RE.match(pid) for pid in reference):
            pairs.append("dynamic parts <-> reference parts")
        if assembled and len(dynamic) > 1:
            exclude("part <-> part", "The assembled parts form one rigid group.", "組み立てた部品を 1 つの剛体として扱います。")
            skipped["partToPartContact"] = excluded[-1]["reason"]
        elif len(dynamic) < 2:
            skipped["partToPartContact"] = Say("There is only one physical part.", "実体のある部品は 1 つだけです。")
        else:
            pairs.append("part <-> part")
        if driver:
            skipped["jointMotion"] = Say("Joints are ignored here. Use mode mechanism to move them.",
                                         "ここでは関節を無視します。動かすには mechanism モードを使ってください。")
        metrics = motion + ["max_contact_force_N"] + tilt
    if scene.get("robot") and not robot:
        skipped["jointMotion"] = Say("The joints of the robot are locked here. Use mode stability, push or drop without assembled.",
                                     "ここではロボットの関節を固定しています。動かすには stability・push・drop モードを assembled なしで使ってください。")
    if reference and "dynamic parts <-> reference parts" not in pairs:
        exclude("reference parts <-> everything", "Reference parts are only shown. They have no mass and no contact.",
                "参照部品は表示だけです。質量も接触もありません。")
    if on_floor and (robot or source["kind"] != "interactive"):  # the live stream only has it for a robot
        metrics.append("totalFloorForceN")
        limits.append(Say("max_contact_force_N is the largest force at a single contact point. totalFloorForceN adds up all "
                          f"contacts with the floor, in a run as the mean over its last {FLOOR_WINDOW_S * 1000:g} ms.",
                          "max_contact_force_N は 1 つの接触点での最大の力です。totalFloorForceN は床とのすべての接触の合計で、"
                          f"実行結果では最後の {FLOOR_WINDOW_S * 1000:g} ms の平均です。"))
    if source["kind"] == "interactive":
        # The same quantities under their names in the live stream.
        metrics += ["grabN"] if robot else ["phase", "rpm", "torqueNm", "grabN"]
        live = dict(contactN="max_contact_force_N", tilt="max_tilt_deg")
        metrics += [key for key, name in live.items() if name in metrics]
        skipped.update({key: skipped[name] for key, name in live.items() if name in skipped})
    unhandled = set(scene.get("unhandled_relations", ())) | {
        r.kind for r in scene.get("relations", ()) if r.study is None and r.kind in ("load", "seam", "contact")
    }
    for kind, en, ja in (
        ("load", "External load/pressure relations on the scene are not applied by the rigid-body solver yet.",
         "シーンに設定された外力・圧力の関係は、剛体ソルバーではまだ適用していません。"),
        ("seam", "Cloth/sheet seam relations are not solved by the rigid-body solver yet.",
         "布やシートの縫い目の関係は、剛体ソルバーではまだ計算していません。"),
        ("contact", "Custom contact relations are not applied by the rigid-body solver yet.",
         "個別の接触関係は、剛体ソルバーではまだ適用していません。"),
    ):
        if kind in unhandled:
            skipped[f"relation:{kind}"] = Say(en, ja)
    skipped["elasticDeformation"] = Say("The solver is rigid-body only. Use d.stress() for the load on a single part.",
                                        "この計算は剛体だけです。部品 1 つの荷重は d.stress() で計算してください。")
    used = dict(sdf=[], hull=[])
    if contacts:
        shapes = shapes or {}
        for p in dynamic:
            used.setdefault(shapes.get(p["id"], "hull"), []).append(p["id"])
        concave = {}
        for p in scene["parts"]:
            if (p["process"] != "reference" or p["id"] in shapes) and _is_concave(p["mesh"]):
                concave.setdefault(shapes.get(p["id"], "hull"), []).append(p["id"])
        if used["hull"]:
            limits.append(Say("Convex parts collide as their convex hull, which is their real shape.",
                              "くぼみの無い部品は凸包で衝突を計算します。実際の形と同じです。"))
        for kind, text, ja in (
            ("sdf", "Exact rigid-body SDF collision keeps the holes, pockets and gaps open in",
             "穴、くぼみ、すき間を残した正確な形（SDF）で衝突を計算する部品"),
            ("hull", "Convex hull collision fills the holes, pockets and gaps of", "穴、くぼみ、すき間が凸包で埋まる部品"),
        ):
            if kind in concave:
                names = ", ".join(concave[kind])
                limits.append(Say(f"{text}: {names}.", f"{ja}: {names}。"))
        for kind, text, ja in (("box", "collide as the box that fits them", "合う大きさの箱で衝突を計算する部品"),
                               ("capsule", "collide as the capsule that fits them", "合う大きさのカプセルで衝突を計算する部品"),
                               ("none", "touch nothing", "何にも触れない部品")):
            if used.get(kind):
                names = ", ".join(used[kind])
                limits.append(Say(f"Parts that {text}, as d.part(collide=) says: {names}.", f"d.part(collide=) の指定により、{ja}: {names}。"))
    scope = dict(
        mode=mode, solver=f"MuJoCo {mujoco.__version__}", bodyModel="rigid", input=source,
        parts=dict(moving=moving, fixed=fixed, reference=reference),
        contacts=dict(evaluated=contacts, pairs=[PAIRS[pair] for pair in pairs], excluded=excluded, collisionShapes=used),
        evaluatedMetrics=metrics, notEvaluated=skipped, limitations=limits,
    )
    return {**scope, "ja": japanese(scope)}


def _run_input(mode, drive, driver, *, height_mm, tilt_deg, force, target_part, trial, probe_count, held=None,
               gravity=GRAVITY):
    """The input of a batch run for its scope. `drive` is flick, rpm or torque with its value.

    `held` tells of a robot in which pose its motors hold it, and the `footing` of its base.
    """
    kind, value = drive
    unit, notes, newtons = None, [], ", ".join(f"{v:g}" for v in force)
    if driver:
        if kind == "flick":
            text = Say("One flick of the driver", "駆動を 1 回はじく")
        elif kind == "rpm":
            unit, text = "rpm", Say(f"Driver held at {value:g} rpm", f"駆動を {value:g} rpm に保つ")
        else:
            unit = "N·m" if driver["type"] == "hinge" else "N"
            text = Say(f"Constant {value:g} {unit} on the driver", f"駆動に一定の {value:g} {unit}")
    if mode == "contact-trial":
        value = dict(drive=dict(kind=kind, value=value, unit=unit) if driver else None, probeCount=probe_count,
                     sweepPhases=trial.phases, travelSpeedMmS=trial.speed)
        kind, unit = mode, None
        notes = [text] if driver else []
        if trial.speed:
            notes.append(Say(f"assembly travels at {trial.speed:g} mm/s", f"全体が {trial.speed:g} mm/s で移動"))
        shape = dict(sphere="球", box="箱", capsule="カプセル")[trial.shape]
        notes.append(Say(f"{probe_count} {trial.shape} probe{'s' * (probe_count > 1)}", f"{shape}のプローブ {probe_count} 個"))
        if trial.phases > 1:
            notes.append(Say(f"{trial.phases} start phases", f"開始角度 {trial.phases} 通り"))
        if trial.zone_part:
            notes.append(Say(f"target zone moves with {trial.zone_part}", f"目標範囲は {trial.zone_part} と一緒に動く"))
        text = notes.pop(0)
    elif mode == "drop":
        kind, value, unit = "drop", height_mm, "mm"
        text = Say(f"Dropped from {height_mm:g} mm", f"高さ {height_mm:g} mm から落下")
    elif mode == "stability":
        kind, value, unit = "tilt", tilt_deg, "deg"
        text = Say(f"Standing on a floor tilted by {tilt_deg:g}°", f"{tilt_deg:g}° 傾いた床に置く")
        if held and held["footing"] == "fixed":
            text = Say("Held by its fixed base", "固定したベースで支える")
        elif held and held["footing"] == "floating":
            text = Say("Floating freely", "宙に浮かせる")
        elif held and not tilt_deg:
            text = Say("Standing on a level floor", "水平な床に立つ")
    elif mode == "push":
        kind, value, unit = "push", list(force), "N"
        text = Say(f"Pushed with {newtons} N on {target_part or 'all parts'}", f"{target_part or 'すべての部品'} を {newtons} N で押す")
    if held:
        notes.append(Say(f"motors hold the pose {held['pose']}", f"モーターが姿勢 {held['pose']} を保つ"))
    if tuple(gravity) != GRAVITY:
        pull = ", ".join(f"{v:g}" for v in gravity)
        notes.append(Say(f"gravity ({pull}) m/s²", f"重力 ({pull}) m/s²"))
    if tilt_deg and mode != "stability":
        notes.append(Say(f"gravity tilted by {tilt_deg:g}°", f"重力を {tilt_deg:g}° 傾ける"))
    if any(force) and mode != "push":
        notes.append(Say(f"pushed with {newtons} N", f"{newtons} N で押す"))
    follows = dict(targetZonePart=trial.zone_part) if trial and trial.zone_part else {}
    return dict(kind=kind, value=value, unit=unit, summary=join([text, *notes]), **follows)


def _add_probes(world, trial, parts, links, z):
    """Loose bodies of their own collision group, so that they meet the parts, the floor and each other."""
    if trial.positions is None:
        moving = {pid for link in links for pid in link["dynamic"]}
        below = [p for p in parts if p["id"] in moving] or parts[:1]
        bodies = [Body.of(p) for p in below]
        x, y, _ = np.average([b.com for b in bodies], axis=0, weights=[b.mass for b in bodies])
        trial.positions = [np.array([x, y, trial.height - z])]
    add = ET.SubElement
    # Resistance to twist and roll grows with the size. A perfect sphere would else roll for ever.
    friction = spaced((trial.friction, .1 * trial.height / 1000, .02 * trial.height / 1000))
    for i, position in enumerate(trial.positions):
        name = f"probe_{i}"
        body = add(world, "body", name=name, pos=spaced((position + [0, 0, z]) / 1000))
        add(body, "freejoint", name="j_" + name)
        add(body, "inertial", pos="0 0 0", mass=str(trial.mass_g / 1000), diaginertia=spaced(trial.inertia))
        # MuJoCo uses the larger friction of two geoms unless one has priority.
        geom = add(body, "geom", name=name, type=trial.shape, size=spaced(np.array(trial.half) / 1000),
                   contype="4", conaffinity="7", priority="1", condim="6", friction=friction, solref="0.002 1")
        if trial.shape == "capsule":
            geom.set("zaxis", "1 0 0")  # lies on the floor along X


def build_mechanism(scene: dict, tmp_dir: Path | None = None, *, friction=0.6, free_base=False,
                    trial: _ContactTrial | None = None, collision="hull", target="warp") -> MechanismModel:
    """The jointed model. A contact trial adds a floor and probes, and also takes a rigid assembly.

    `tmp_dir` is unused: the meshes stay in memory.
    """
    import mujoco

    links = _links(scene) if scene.get("driver") else []
    if not links and not trial:
        raise ValueError("This project has no mechanism")
    parts = [p for p in scene["parts"] if p["process"] != "reference"]
    z = -min(float(p["mesh"].bounds[0, 2]) for p in parts)
    spec = scene["driver"]
    joints, driver = _drive_joints(links, spec) if links else ([], None)
    base = bool(free_base or trial and trial.speed)
    # Contact groups: 1 floor, 2 CAD parts, 4 probes. CAD parts never meet each other, only the free
    # base meets the floor, and probes meet everything.
    part_bits, floor_affinity = (("2", "4"), "4") if trial else (("2", "1"), "2") if free_base else (("0", "0"), None)
    carrier = "free" if free_base else None
    if trial and trial.speed:
        # The base follows its speed whatever it hits: 100 times the mass of the assembly.
        carrier = Joint("j_travel", "slide", trial.direction, armature=100 * sum(Body.of(p).mass for p in parts) / 1000)
    # Probes of a millimetre need short steps, and contact work far below the default tolerance.
    option = {**(dict(timestep="0.0005", tolerance="1e-12") if trial else dict(timestep="0.002")), **world_option(scene)}
    warnings = []
    # With a fixed base nothing collides, so the shape does not matter.
    types = _collision_types(parts, collision, warnings) if floor_affinity else {}
    graph = mechanism_graph(
        parts, links, joints, driver, loop=bool(spec and spec["loop"]), lift_mm=z, carrier=carrier, shapes=types, option=option,
        geom=dict(contype=part_bits[0], conaffinity=part_bits[1], friction=surface(friction)), target=target,
        floor=dict(size="3 3 0.01", contype="1", conaffinity=floor_affinity, friction=surface(friction)) if floor_affinity else None)
    robot = graph.compile()
    if driver:
        spin = spec.get("spin")
        rates = {j["name"]: 1. if j is driver else float(j["track"][1][0]) / driver["Q"] if "track" in j else j["ratio"]
                 for j in joints}
        inertia = robot.layout.effective_inertia(rates)
        if spin:
            s = math.degrees(driver["Q"]) / spec["span"]
            damping, impulse = spin["damping"] / s**2, spin["impulse"] / s
        else:
            # A slide's nominal launch speed scales with its stroke (in metres).
            damping, impulse = inertia, inertia * (7.33 if driver["type"] == "hinge" else abs(driver["Q"]) / 0.6)
        driver.update(limited=not spec["loop"], inertiaEff=inertia, damping=damping, impulse=impulse,
                      speed=driver["Q"] / spec["seconds"])
        robot.tree.find(f".//joint[@name='{driver['name']}']").set("damping", str(damping))
    if trial:
        _add_probes(robot.tree.find("worldbody"), trial, parts, links, z)
    model = robot.load(_compile_model)
    data = mujoco.MjData(model)
    m = MechanismModel(model, data, links, joints, driver, z, [*warnings, *robot.warnings], base, shapes=robot.shapes,
                       robot=robot, frames=robot.frames(model))
    if trial:
        found = [model.joint(f"j_probe_{i}") for i in range(len(trial.positions))]
        m.probes = dict(geom=[model.geom(f"probe_{i}").id for i in range(len(found))],
                        qadr=np.array([j.qposadr[0] for j in found])[:, None] + np.arange(3),
                        dof=np.array([j.dofadr[0] for j in found])[:, None] + np.arange(3))
        if trial.speed:
            slide = model.joint("j_travel")
            m.travel = int(slide.qposadr[0]), int(slide.dofadr[0]), trial.speed / 1000
    by_id = {p["id"]: p for p in parts}
    for j in joints:
        shares = [_part_contribution(by_id[pid], j) for pid in j["parts"]]
        joint = model.joint(j["name"])
        j.update(contributions=[share for share, _ in shares], massG=round(sum(kg for _, kg in shares) * 1000, 3),
                 qadr=int(joint.qposadr[0]), dof=int(joint.dofadr[0]))
        if j is not driver:
            j["eq"] = model.equality("eq_" + j["name"]).id
    if driver:
        update_couplings(m)
    mujoco.mj_forward(model, data)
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


def mechanism_state(m: MechanismModel, scene: dict) -> dict:
    import mujoco

    # mj_step integrates qpos after computing xpos. Refresh transforms at the new time.
    mujoco.mj_kinematics(m.model, m.data)
    phase = float(m.data.qpos[m.driver["qadr"]]) / m.driver["Q"] if m.driver else 0.
    poses = {}
    for link in m.links:
        pose = part_pose(m.data, m.frames[link["id"]])
        for pid in link["parts"]:
            poses[pid] = pose.copy()
    fixed = (part_pose(m.data, (m.model.body("base").id, np.zeros(3))) if m.base else
             dict(origin=[0., 0., m.z_shift_mm], quat=[1., 0., 0., 0.]))
    carried = fixed["origin"] if m.travel else [0, 0, m.z_shift_mm]
    shown = swept([p for p in scene["parts"] if p["process"] == "reference"],
                  phase % 1 if m.driver and not m.driver["limited"] else phase).place
    for p in scene["parts"]:
        if p["process"] == "reference":
            pose = shown.get(p["id"], dict(origin=[0., 0., 0.], quat=[1., 0., 0., 0.]))
            poses[p["id"]] = dict(pose, origin=np.add(pose["origin"], carried).tolist())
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


@dataclass
class _FreeModel:
    model: object
    data: object
    z_shift_mm: float
    bodies: dict  # part id -> body and link origin, for part_pose()
    riders: dict
    warnings: list[str]
    shapes: dict  # part id -> collision shape
    robot: CompiledRobot
    pose: str | None = None  # of an articulated robot


def _build_free(scene, tmp_dir=None, *, friction, assembled, height_mm, collision="hull"):
    """Every part as a loose body, or all of them as one. `tmp_dir` is unused: the meshes stay in memory."""
    import mujoco

    parts = scene["parts"]
    dynamic = [p for p in parts if is_physical(p)]
    if not dynamic:
        raise ValueError("No physical parts found to simulate")
    z = height_mm - min(float(p["mesh"].bounds[0, 2]) for p in dynamic)
    warnings = []
    payload = [p["id"] for p in parts if is_reference(p) and (is_keepout(p) or PAYLOAD_REF_RE.match(p["id"]))]
    solid = [p for p in parts if p["id"] not in payload]
    types = _collision_types(solid, collision, warnings,
                             meet=len(solid) > len(dynamic) or len(dynamic) > 1 and not assembled)
    # Two SDF surfaces sink into each other with the soft contact of hulls.
    solref, rough = "0.004 1" if "sdf" in types.values() else "0.01 0.8", dict(friction=surface(friction))
    groups = [dynamic] if assembled and len(dynamic) > 1 else [[p] for p in dynamic]
    robot = loose_graph(
        solid, [[p["id"] for p in group] for group in groups], lift_mm=z, shapes=types, geom=dict(rough, solref=solref),
        static=[p["id"] for p in solid if is_reference(p) and not is_keepout(p)], static_geom=rough, option=world_option(scene),
        floor=dict(rough, size="2 2 0.01", solref="0.01 0.8")).compile()
    model = robot.load(_compile_model)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    frames = robot.frames(model)
    bodies = {p["id"]: frames[p["id"]] for p in dynamic}
    carrier = dynamic[0]["id"] if assembled else "shell_bottom"
    riders = {pid: carrier for pid in payload if carrier in bodies}
    warnings += robot.warnings
    penetration = max((-float(c.dist) * 1000 for c in data.contact), default=0.)
    if penetration > 0.5:
        warnings.append(Say(f"Initial contact penetration is {penetration:.2f} mm. Convex collision "
                            "shapes can eject nested parts. Use --assembled for joined assemblies.",
                            f"開始時に部品が {penetration:.2f} mm 重なっています。凸包の衝突では、入れ子の部品が弾き出されることがあります。"
                            "つながった組立品には --assembled を使ってください。"))
    return _FreeModel(model, data, z, bodies, riders, warnings, robot.shapes, robot)


def compile_robot(scene, *, friction=0.6, collision=None, target="warp") -> CompiledRobot:
    """The one model of a design with joints, for exports and for robots that stand.

    `collision` replaces the hull of the parts. By default each part keeps the shape of its d.part(collide=).
    """
    if not scene.get("robot"):
        if not has_mechanism(scene):
            raise ValueError("Nothing moves in this design, so there is no robot. Connect its parts with d.base() and d.joint()")
        robot = build_mechanism(scene, friction=friction, target=target).robot
        robot.losses.append(dict(format="mjcf", item="contacts", reason=(
            "Parts of a design with d.drive() move through each other. d.joint() describes parts that touch.")))
        return robot
    parts, warnings = [p for p in scene["parts"] if p["process"] != "reference"], []
    shapes = _collision_types(parts, collision, warnings, meet=True) if collision else None
    robot = robot_graph(scene, friction=friction, shapes=shapes, target=target).compile()
    robot.warnings[:0] = warnings
    return robot


def _build_robot(scene, *, friction, collision=None, height_mm=0.):
    """The robot with its joints, held by its motors in the pose "stand", or else in the first one."""
    import mujoco

    robot = compile_robot(scene, friction=friction, collision=collision)
    model = robot.load(_compile_model)
    data, poses = mujoco.MjData(model), robot.graph.poses
    pose = "stand" if "stand" in poses else next(iter(poses), None)
    robot.place(model, data, pose, height_mm)
    frames, bodies, riders = robot.frames(model), {}, {}
    for p in scene["parts"]:
        pid = p["id"]
        if is_physical(p):
            bodies[pid] = frames[pid]
        elif not is_keepout(p) and (pid in frames or PAYLOAD_REF_RE.match(pid)):
            near = robot.layout.of[pid].parts if pid in frames else [robot.base]
            riders.update({pid: other for other in near[::-1] if robot.graph.parts[other].inertial[0]})
    return _FreeModel(model, data, float(robot.graph.shift[2]) + height_mm, bodies, riders, list(robot.warnings), robot.shapes,
                      robot, pose)


def robot_joints(sim) -> dict:
    """Angle in degrees or travel in mm of each joint that has one value, and where its motor wants it."""
    found = {}
    for link in sim.robot.layout.links:
        for joint, _ in link.joints:
            if joint.kind != "ball":
                at = sim.model.joint(joint.name)
                found[joint.name] = dict(type=joint.kind, unit=joint.unit, q=float(sim.data.qpos[at.qposadr[0]]) / joint.si,
                                         qd=float(sim.data.qvel[at.dofadr[0]]) / joint.si)
    for i, joint in enumerate(sim.robot.motors):
        found[joint.name].update(target=float(sim.data.ctrl[i * sim.robot.inputs]) / joint.si,
                                 effort=float(sim.data.actuator_force[i]) / joint.motor["force"])
    return found


FALLEN_DEG = 45.
SUNK = .6  # a base below this share of its height in the pose has collapsed. Motors give way by a few percent, kneeling halves it
CALM = dict(tilt=1., speed=15.)  # degrees from the final tilt and mm/s, below which a robot has recovered


class _StandLog:
    """How well the motors hold a robot in its pose, and how it takes a push."""

    def __init__(self, sim, force, window):
        self.sim, self.force, self.window, self.rows = sim, force, window, []
        self.base = sim.bodies[sim.robot.base][0]
        self.moving = sorted({bid for bid, _ in sim.bodies.values()})
        # The pose says how high the base stands. Where the run begins, such as in the air, says nothing about that.
        posed = type(sim.data)(sim.model)
        sim.robot.place(sim.model, posed, sim.pose)
        self.height = float(posed.xipos[self.base, 2])
        self.effort = self.error = 0.
        self.coils = {j.name: j.motor["coil"] for j in sim.robot.motors if j.motor["coil"]}
        self.wound = [i for i, j in enumerate(sim.robot.motors) if j.motor["coil"]]
        self.per_amp = np.array([coil["forcePerA"] for coil in self.coils.values()])
        self.peak, self.squares, self.steps = np.zeros(len(self.coils)), np.zeros(len(self.coils)), 0

    def step(self):
        """Follow the current of every step: a short peak between two frames heats the coil too."""
        if self.coils:
            amps = np.abs(self.sim.data.actuator_force[self.wound]) / self.per_amp
            self.peak, self.squares, self.steps = np.maximum(self.peak, amps), self.squares + amps**2, self.steps + 1

    def heat(self) -> dict:
        """Per joint the current and what the coil turns into heat. At a thermalLoad of 1 the motor is as hot as it may get."""
        return {name: dict(
            peakA=_significant(peak), rmsA=_significant(math.sqrt(mean)), copperLossW=_significant(mean * coil["ohm"]),
            peakCopperLossW=_significant(peak**2 * coil["ohm"]), thermalLoad=_significant(mean / coil["iCont"]**2) if coil["iCont"] else None)
            for (name, coil), peak, mean in zip(self.coils.items(), self.peak.tolist(), (self.squares / max(self.steps, 1)).tolist())}

    def record(self, t, tilt, joints):
        data = self.sim.data
        speed = float(np.linalg.norm(data.cvel[self.moving, 3:6], axis=1).max()) * 1000
        self.rows.append((t, tilt, speed, float(data.xipos[self.base, 2]), _carried(self.sim.model, data)))
        driven = [j for j in joints.values() if "target" in j]
        self.effort = max([self.effort, *(abs(j["effort"]) for j in driven)])
        self.last_errors = {j: abs(v["q"] - v["target"]) for j, v in joints.items() if "target" in v}
        self.error = max([self.error, *self.last_errors.values()])

    def report(self):
        robot, rows = self.sim.robot, np.array(self.rows)
        t, tilt, speed, height, carried = rows.T
        stands = robot.footing == "floor"
        # Kneeling down keeps the base upright, so its height relative to the pose counts too.
        fell = bool(stands and (tilt.max() > FALLEN_DEG or height[-1] < SUNK * self.height))
        end = self.window[1] if any(self.force) else 0.
        calm = (abs(tilt - tilt[-1]) < CALM["tilt"]) & (speed < CALM["speed"]) & ((carried > 0) | (not stands))
        restless = np.flatnonzero(~calm & (t >= end))
        rest = float(t[restless[-1] + 1] if len(restless) and restless[-1] + 1 < len(t) else end)
        recovered = bool(calm[-1] and not fell)
        push = dict(forceN=list(self.force), startS=round(self.window[0], 3), endS=round(self.window[1], 3), recovered=recovered,
                    recoveryS=round(rest - end, 3) if recovered else None) if any(self.force) else None
        return dict(pose=self.sim.pose, controller="hold", base=robot.base, freeBase=robot.footing != "fixed", dof=int(self.sim.model.nv),
                    motors=len(robot.motors), massKg=round(sum(link.inertial[0] for link in robot.layout.links), 6),
                    maxTiltDeg=round(float(tilt.max()), 3), finalTiltDeg=round(float(tilt[-1]), 3), fell=fell,
                    standing=bool(stands and recovered), push=push, maxJointError=round(self.error, 4),
                    finalJointError=round(max(self.last_errors.values(), default=0.), 4),
                    peakEffort=round(self.effort, 4), joints=robot_joints(self.sim), **({"motorHeat": self.heat()} if self.coils else {}))


def _free_poses(free, scene):
    poses = {pid: part_pose(free.data, frame) for pid, frame in free.bodies.items()}
    for p in scene["parts"]:
        if p["id"] not in poses:
            poses[p["id"]] = poses.get(free.riders.get(p["id"]), dict(
                origin=[0., 0., free.z_shift_mm], quat=[1., 0., 0., 0.]))
    return poses


def _undamped(sim) -> list:
    """A sentence for each spring that still swings because nothing in the design takes its energy away."""
    found = []
    for joint in sim.robot.graph.joints.values():
        if joint.stiffness and not (joint.damping or joint.frictionloss or joint.motor):
            dof = sim.model.joint(joint.name).dofadr[0]
            if abs(sim.data.qvel[dof]) > (.05 if joint.kind == "hinge" else .015):
                unit = "N·m·s/rad" if joint.kind == "hinge" else "N·s/m"
                enough = _significant(2 * math.sqrt(joint.stiffness / sim.model.dof_invweight0[dof]))
                found.append(Say(
                    f"{joint.name}: this spring has no damping, so it never comes to rest. If the real joint has some, state it with "
                    f"d.joint(damping=). {enough:g} {unit} would be critical here.",
                    f"{joint.name}: このばねには減衰が無いため、いつまでも止まりません。実物に減衰があれば d.joint(damping=) で指定してください。"
                    f"ここでの臨界減衰は {enough:g} {unit} です。"))
    return found


def _carried(model, data) -> bool:
    """Whether anything lies on the floor or on another thing that stands still. Without that, gravity has no rest to offer."""
    return bool((model.geom_bodyid[data.contact.geom] == 0).any())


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


def _floor_force(model, data):
    """What presses on the floor over all of its contacts, in newtons. A thing at rest shows its weight here."""
    import mujoco

    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    total, force = 0., np.zeros(6)
    for i in range(data.ncon if floor >= 0 else 0):
        if floor in data.contact[i].geom:
            mujoco.mj_contactForce(model, data, i, force)
            total += float(force[0])
    return total


def _set_gravity(model, degrees, gravity=GRAVITY):
    """Tilt the floor around Y, which turns the gravity of the world."""
    (x, y, z), sine, cosine = gravity, math.sin(math.radians(degrees)), math.cos(math.radians(degrees))
    model.opt.gravity[:] = [x * cosine - z * sine, y, x * sine + z * cosine]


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
                warnings.append(Say(f"{p['id']} passes {-low:.1f} mm below the floor on its way and can crush "
                                    "probes against it. The floor lies at the lowest point of the assembled pose.",
                                    f"{p['id']} は動く途中で床より {-low:.1f} mm 下を通り、プローブを床に押しつぶすことがあります。"
                                    "床は、組み立てた姿勢のいちばん低い点にあります。"))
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
        m.warnings.append(Say(f"No free place found in probe_region_mm for {', '.join(crowded)}. They may overlap a part or "
                              "another probe. Enlarge the region or use fewer or smaller probes.",
                              f"{', '.join(crowded)} を置く空きが probe_region_mm の中にありません。部品や他のプローブと重なることがあります。"
                              "範囲を広げるか、プローブを減らすか小さくしてください。"))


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
                self.warnings.append(Say(
                    f"probe_{self.probe_of[probe]} starts inside {name}. It is pushed out, so its forces and path mean "
                    f"nothing. {'The convex collision shape also fills holes and pockets. ' * hull}Move the probe.",
                    f"probe_{self.probe_of[probe]} は {name} の内側から始まり、押し出されます。その力と軌跡に意味はありません。"
                    f"{'凸包の衝突形状は穴やくぼみも埋めます。' * hull}プローブを動かしてください。"))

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
        # Row vectors, so this is the inverse rotation.
        turn, (_, origin) = data.xmat[self.zone_body].reshape(3, 3), self.m.frames[self.trial.zone_part]
        return (self.positions + shift - data.xpos[self.zone_body] * 1000) @ turn + origin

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
            self.warnings = [Say(f"Probes were pressed {self.depth:.2f} mm deep into a surface. They are too small for this "
                                 "speed or pinched, so the forces are unreliable.",
                                 f"プローブが面に {self.depth:.2f} mm 押し込まれました。この速さには小さすぎるか、挟まれています。"
                                 "力の値は信頼できません。")]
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
    given = dict(locals())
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
    fx, fy, fz = map(float, force_n)
    for name, value in (("force", fx), ("force", fy), ("force", fz), ("height", height_mm),
                        ("tilt", tilt_deg), ("duration", duration_s), ("friction", friction),
                        ("torque", torque_nm), ("rpm", rpm)):
        if value is None and name in ("duration", "torque", "rpm"):
            continue
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
    if height_mm < 0 or friction < 0:
        raise ValueError("height and friction must be non-negative")
    if duration_s is not None and duration_s <= 0:
        raise ValueError("duration must be positive")
    if mode == "contact-trial":
        if free_base:
            raise ValueError("A contact trial holds the base. Use travel_speed_mm_s to move the assembly")
        trial = _contact_trial(probe_shape, probe_size_mm, probe_positions_mm, probe_mass_g, probe_friction,
                               target_zone_mm, sweep_phases, travel_speed_mm_s, travel_dir, settle_speed_mm_s,
                               target_zone_part, probe_count, probe_region_mm, probe_seed)
        if probe_count is not None and not trial.scatter and trial.positions and probe_count != len(trial.positions):
            notes.append(Say("probe_count was ignored: without probe_region_mm, probe_positions_mm sets the "
                             f"{len(trial.positions)} probes.",
                             f"probe_count は無視しました。probe_region_mm が無い時は probe_positions_mm の {len(trial.positions)} 個を使います。"))
        friction = trial.friction  # every contact of a trial has a probe, whose friction has priority
    else:
        trial_only = [p for p in BY_WORDS["physics"].params if p.group == "contact-trial"]
        ignored = [p.arg for p in trial_only
                   if given[p.arg] is not None and np.asarray(given[p.arg]).tolist() not in (p.default, p.value(p.default))]
        if ignored:
            notes.append(Say(f"{', '.join(ignored)} only apply to mode contact-trial and were ignored in mode {mode}.",
                             f"{', '.join(ignored)} は contact-trial モード専用のため、{mode} モードでは無視しました。"))
    if mode == "mechanism" and not free_base and collision in ("auto", "sdf"):
        notes.append(Say(f"collision {collision} was ignored: with a fixed base the parts of a mechanism touch nothing.",
                         f"collision {collision} は無視しました。ベース固定では、機構の部品は何にも触れません。"))
    project = Path(project).resolve()
    # Read before the scene, so that an edit during the run makes the result count as stale.
    revision, unbuilt = project_revision(project), unbuilt_warnings(project)
    notes += unbuilt
    scene = load_scene(project)
    if mode == "mechanism" and scene.get("robot"):
        raise ValueError("This design is a robot whose joints have their own motors. Use mode stability, push or drop, "
                         "or move its joints in the live simulation")
    articulated = bool(scene.get("robot") and not mechanism and not assembled)
    if not articulated:
        collision = collision or ("auto" if trial else "hull")
    if duration_s is None:
        duration_s = 3. if mechanism else 5. if articulated else 1.5
    title, parts = scene["title"], scene["parts"]
    dynamic = [p for p in parts if p["process"] != "reference"]
    if not dynamic:
        raise ValueError("No physical parts found to simulate")
    if target_part is not None and not any(p["id"] == target_part for p in dynamic):
        raise ValueError(f"Unknown part: {target_part}")
    if trial and trial.zone_part is not None and not any(p["id"] == trial.zone_part for p in dynamic):
        raise ValueError(f"Unknown target_zone_part: {trial.zone_part}")
    if not any((fx, fy, fz)):
        if mode == "push" and not articulated:
            fx = 2.
        if mode == "stability" and not tilt_deg and not articulated:
            tilt_deg = 15.
    if scene["gravity"][2] >= 0:
        if mode == "drop":
            raise ValueError("Nothing falls in this world: d.world(gravity=) pulls nothing down. Use mode push or stability")
        if not articulated:
            if trial:
                raise ValueError("contact-trial requires downward gravity so probes settle onto the parts. Set d.world(gravity=) with a negative Z")
            if mode == "stability":
                raise ValueError("Non-robot stability tilts the floor under downward gravity; without downward gravity nothing can tip. Use mode push, or define a robot with d.base()/d.joint()")
            if mechanism and free_base:
                raise ValueError("mechanism --free-base tests whether a mechanism stands on the floor under downward gravity; omit --free-base without downward gravity")
    if mechanism:
        fx = fy = fz = 0.
    with _no_log_file():
        drive = (("torque", torque_nm) if torque_nm is not None else
                 ("rpm", rpm) if rpm is not None else ("flick", None))
        input_kind = drive[0]
        driver = None
        if mechanism:
            sim = build_mechanism(scene, friction=friction, free_base=free_base, trial=trial,
                                  collision=collision)
            driver = sim.driver
            if rpm is not None and driver and driver["type"] == "slide":
                raise ValueError("rpm requires a hinge driver")
            if not driver and (rpm is not None or torque_nm is not None or flick):
                raise ValueError("This project has no mechanism to drive")
            body_ids = {p["id"]: sim.model.geom("g_" + p["id"]).bodyid[0] for p in dynamic}
        else:
            if articulated:
                sim = _build_robot(scene, friction=friction, collision=collision, height_mm=height_mm if mode == "drop" else 0.)
                if sim.robot.footing == "fixed":
                    if mode == "drop":
                        raise ValueError(f'The base of this robot is fixed in space. Only d.base("{sim.robot.base}", free=True) can fall')
                elif target_part is None:
                    target_part = sim.robot.base
                if mode == "push" and not any((fx, fy, fz)):
                    # A nudge that a robot with a sound pose and motors should survive.
                    fx = round(.05 * -GRAVITY[2] * sum(link.inertial[0] for link in sim.robot.layout.links), 4)
                force_start, force_end = .2 * duration_s, .2 * duration_s + .2
            else:
                sim = _build_free(scene, friction=friction, assembled=assembled,
                                  height_mm=height_mm if mode == "drop" else 0.5, collision=collision)
                force_start = 0.25 if mode == "stability" else 0.10
                force_end = 0.65 if mode == "stability" else max(0.5, duration_s * 0.7)
            body_ids = {pid: bid for pid, (bid, _) in sim.bodies.items()}
            targets = {body_ids[target_part]} if target_part is not None else {bid for bid in body_ids.values() if bid}
        sim.warnings += notes
        if trial and trial.scatter:
            _scatter_probes(sim, trial)
        probe_count = len(trial.positions) if trial else 0
        source = _run_input(mode, drive, driver, height_mm=height_mm, tilt_deg=tilt_deg, force=(fx, fy, fz),
                            target_part=target_part, trial=trial, probe_count=probe_count,
                            held=articulated and dict(pose=sim.pose or ASSEMBLED, footing=sim.robot.footing), gravity=scene["gravity"])
        scope = simulation_scope(scene, mode, source, free_base=free_base, assembled=assembled, trial=trial,
                                 probe_count=probe_count, shapes=sim.shapes, robot=sim.robot if articulated else None)
        model, data, z_shift_mm = sim.model, sim.data, sim.z_shift_mm
        _set_gravity(model, tilt_deg, scene["gravity"])
        mujoco.mj_forward(model, data)
        dt = model.opt.timestep
        steps = max(1 if mechanism else 10, round(duration_s / dt))
        dyn_meta, centers = [], {}
        for p in dynamic:
            pid = p["id"]
            body = Body.of(p)
            centers[pid] = body.com
            dyn_meta.append(dict(id=pid, label=p["label"], mass_g=round(body.mass, 2),
                                 com_orig_mm=centers[pid]))
        reference_centers = {p["id"]: p["mesh"].center_mass for p in parts if p["process"] == "reference"}
        part_max_speed = dict.fromkeys(centers, 0.)
        max_disp = max_tilt = max_contact_f = peak_rpm = max_error = 0.
        instability, trials, floor_forces = [], [], []
        weighs = "totalFloorForceN" in scope["evaluatedMetrics"]
        # Automatic resets can clear warning counts before the last frame.
        warning_counts = data.warning.number.copy()
        tilt_bodies = set(body_ids.values())
        if mechanism:
            tilt_bodies = {model.body("base").id if free_base else 0}
        elif articulated:
            tilt_bodies = {body_ids[sim.robot.base]}
        stand = _StandLog(sim, (fx, fy, fz), (force_start, force_end)) if articulated else None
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
                    if stand:
                        stand.step()

                np.maximum(warning_counts, data.warning.number, out=warning_counts)
                arrays = (data.qpos, data.qvel, data.qacc, data.xpos, data.xquat, data.xmat, data.cvel)
                if not all(np.isfinite(a).all() for a in arrays):
                    if not frames:
                        raise ValueError("Non-finite initial MuJoCo state")
                    instability.append("Non-finite MuJoCo state. Replay stopped at the last valid frame.")
                    replay_s = frames[-1]["t"]
                    break
                if weighs and t_now > replay_s - FLOOR_WINDOW_S:
                    floor_forces.append(_floor_force(model, data))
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
                state = mechanism_state(sim, scene) if mechanism else dict(joints=robot_joints(sim)) if stand else {}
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
                if stand:
                    stand.record(t_now, tilt, state["joints"])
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
                instability.append(Say(f"MuJoCo {name} ({count}): simulation may be unstable.",
                                       f"MuJoCo {name}（{count} 回）: 計算が不安定かもしれません。"))
        if peak_rpm > 50000:
            instability.append(Say(f"Unrealistic peak speed {peak_rpm:,.0f} RPM exceeds 50,000 RPM.",
                                   f"最高回転数 {peak_rpm:,.0f} RPM は 50,000 RPM を超え、現実的ではありません。"))
        if max_error > 0.05:
            instability.append(Say(f"Maximum coupling error {max_error:.4g} exceeds 0.05.",
                                   f"連動の最大誤差 {max_error:.4g} が 0.05 を超えています。"))
        warnings = list(dict.fromkeys(sim.warnings + instability))
        scope["ja"].update(japanese(warnings))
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
        # The limbs of a robot may point anywhere, so its base decides.
        final_tilt = frames[-1]["tilt"] if mechanism or stand else max(pr["final_tilt_deg"] for pr in part_results)
        floating = stand and sim.robot.footing == "floating"
        tipped = bool(not floating and (final_tilt > 35.0 or max_tilt > 45.0))
        final_speed = max(
            float(np.linalg.norm(data.cvel[body_ids[pm["id"]], 3:6]) * 1000.0) for pm in dyn_meta
        )
        # In weak gravity a fall is slow too, so a slow thing is only at rest where something carries it.
        settled = bool(not instability and final_speed < 15.0 and (not weighs or _carried(model, data)))
        if trial:
            key = "zoneRelativeSpeedMmS" if trial.zone_part else "finalSpeedMmS"
            speeds = [p[key] for t in trials for p in t["probes"]]
            settled = not instability and max(speeds) <= trial.settle
        elif mechanism:
            settled = settled and all(abs(data.qvel[j["dof"]]) < (0.05 if j["type"] == "hinge" else 0.015)
                                      for j in sim.joints)
        # A trial asks what happens to the probes, so there only the solver can be unstable.
        stable = not instability if trial else bool(settled and (mechanism or not tipped))

        if stand and not settled:
            for hint in _undamped(sim):
                warnings.append(hint)
                scope["ja"][str(hint)] = hint.ja
        standing = stand and stand.report()
        if standing and standing.get("motorHeat"):
            for name, heat in standing["motorHeat"].items():
                load = heat.get("thermalLoad")
                if load is not None and load > 1.0:
                    warn = Say(
                        f"{name}: motor thermal load {load:.2g}× continuous rating (exceeds 1.0; coil overheats in continuous duty).",
                        f"{name}: モーターの熱負荷が連続定格の {load:.2g} 倍です（1.0 超のため連続運転で過熱します）。",
                    )
                    warnings.append(warn)
                    scope["ja"][str(warn)] = warn.ja
        payload = {
            "ok": True,
            "engine": f"MuJoCo {mujoco.__version__}",
            "title": title,
            "mode": mode,
            "revision": revision,
            "collision": collision or "per part",
            "scope": scope,
            "assembled": assembled,
            "duration_s": round(replay_s, 2),
            "gravity_m_s2": round(float(np.linalg.norm(scene["gravity"])), 4),
            "tilt_deg": round(float(tilt_deg), 1),
            "drop_height_mm": round(float(height_mm), 1) if mode == "drop" else 0.0,
            "applied_force_N": [round(fx, 2), round(fy, 2), round(fz, 2)],
            "friction": round(float(friction), 2),
            "z_shift_mm": round(float(z_shift_mm), 2),
            "total_mass_g": round(total_mass_g, 2),
            "center_of_mass_mm": [round(float(v), 2) for v in com_total],
            "stable": stable and not (standing and standing["fell"]),
            "warnings": warnings,
            "unbuiltEdits": bool(unbuilt),
            "settled": settled,
            "tipped": tipped,
            "max_tilt_deg": round(max_tilt, 1),
            "final_tilt_deg": round(final_tilt, 1),
            "max_displacement_mm": round(max_disp, 2),
            "max_contact_force_N": _significant(max_contact_f) if trial else round(max_contact_f, 2),
            **({"totalFloorForceN": round(float(np.mean(floor_forces or [0.])), 2)} if weighs else {}),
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
        if stand:
            payload["robot"] = standing

    out_json = project / "try_physics.json"
    _write_replay(out_json, payload)

    # Also build/refresh the self-contained T3 Code interactive 3D preview HTML
    from .t3_preview import export_preview

    viewer_info = export_preview(project, output=project / "t3_preview.html")

    summary = {k: v for k, v in payload.items() if k != "frames"}
    summary["output"] = str(out_json)
    summary["viewer"] = viewer_info["html"]
    return summary
