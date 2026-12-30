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
from contextlib import contextmanager
from dataclasses import dataclass, replace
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


def _write_replay(path, payload):
    contents = json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    tmp = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                      prefix=".try_physics-", delete=False)
    try:
        with tmp:
            tmp.write(contents)
        os.replace(tmp.name, path)
    except BaseException:
        Path(tmp.name).unlink(missing_ok=True)
        raise


def _latest_version(project: Path):
    from .pipeline import versions

    found = versions(project)
    return found[-1] if found else None


def _load_assembled_meshes_from_glb(glb_path: Path):
    """Load parts from model.glb and convert glTF (Y-up meters) back to CAD (Z-up mm)."""
    import trimesh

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


PAYLOAD_REF_RE = re.compile(r"^(pcb$|comp_|port_|cut_)")


def load_scene(project: Path) -> dict:
    """Read a single revision, including motions in assembly coordinates."""
    project = Path(project)
    ver = _latest_version(project)
    if ver:
        files = ver / "files"
        report = json.loads((files / "report.json").read_text(encoding="utf-8"))
        # Manufacturing GLBs omit references. Use their matching source snapshot.
        if (files / "model.glb").is_file():
            meshes = _load_assembled_meshes_from_glb(files / "model.glb")
            if report["parts"] and all(p["id"] in meshes for p in report["parts"]):
                parts = [dict(id=p["id"], label=p.get("label", p["id"]),
                              color=p.get("color", "#247572"), process=p.get("process", "print"),
                              density=float(p.get("density") or 1.24), explode=p.get("explode", [0]*3),
                              motion=p.get("motion") or {}, mesh=meshes[p["id"]])
                         for p in report["parts"]]
                return dict(title=report.get("title", project.name), parts=parts,
                            driver=report.get("driver") or None, steps=report.get("steps", []),
                            version=ver.name)
        if (files / "source/design.py").is_file():
            project = files / "source"

    import runpy
    from .design import Design
    from .geometry import prepare, spin_model
    from .pipeline import saved_settings

    src = project / "design.py"
    if not src.is_file():
        raise ValueError(f"No complete built version or design.py in {project}")
    d = Design(project, report["settings"] if ver and "settings" in report else saved_settings(project))
    runpy.run_path(str(src))["build"](d)
    d.finish()
    prepare(d)
    if d.driver:
        d.driver["spin"] = spin_model(d)
    parts = [dict(id=p.id, label=p.label, color=p.color, process=p.process,
                  density=float(p.density or 1.24), explode=list(p.explode),
                  mesh=p.mesh, motion=p.motion) for p in d.parts.values()]
    return dict(title=d.title, parts=parts, driver=d.driver or None, steps=d.steps,
                version=ver.name if ver else None)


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
    driver: dict
    z_shift_mm: float
    warnings: list[str]


def _links(scene):
    links = []
    for p in scene["parts"]:
        motion = p.get("motion")
        if not motion or p["process"] == "reference":
            continue
        link = next((l for l in links if l["motion"] == motion), None)
        if link is None:
            link = dict(id=p["id"], motion=motion, parts=[], joints=[])
            links.append(link)
        link["parts"].append(p["id"])
    for link in links:
        # Include visual markers in the link description, never in its inertia.
        link["parts"].extend(p["id"] for p in scene["parts"]
                             if p["process"] == "reference" and p.get("motion") == link["motion"])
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
            j = dict(name=f'j_{link["id"]}_{key}', part=link["id"], axis=axis,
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
                    scale=180/math.pi, axis=(0, 0, 1))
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


def _compile_mechanism(xml, parts, warnings):
    while True:
        try:
            return _compile_model(xml, parts)
        except ValueError as exc:
            # Only retry the named mesh. Never silently downgrade unrelated assets.
            message = str(exc)
            for mesh in xml.findall("./asset/mesh[@inertia]"):
                name = mesh.get("name")
                if re.search(rf"(?<!\w){re.escape(name)}(?!\w)", message):
                    del mesh.attrib["inertia"]
                    warnings.append(f"{name}: exact inertia rejected, using default ({message.splitlines()[0]})")
                    break
            else:
                raise


def build_mechanism(scene: dict, tmp_dir: Path, *, friction=0.6, free_base=False) -> MechanismModel:
    import mujoco

    links = _links(scene)
    if not scene.get("driver") or not links:
        raise ValueError("This project has no mechanism")
    parts = [p for p in scene["parts"] if p["process"] != "reference"]
    z = -min(float(p["mesh"].bounds[0, 2]) for p in parts)
    shift = _vec((0, 0, z / 1000))
    spec = scene["driver"]
    driver = _choose_driver(links, spec)
    joints = [j for link in links for j in link["joints"]]
    xml = ET.Element("mujoco")
    add = ET.SubElement
    add(xml, "compiler", angle="radian")
    add(xml, "option", timestep="0.002", integrator="implicitfast")
    asset = add(xml, "asset")
    world = add(xml, "worldbody")
    equality = add(xml, "equality")
    friction_vec = f"{friction} 0.005 0.0001"
    parent = world
    if free_base:
        add(world, "geom", name="floor", type="plane", size="3 3 0.01",
            contype="1", conaffinity="2", friction=friction_vec)
        parent = add(world, "body", name="base", pos=shift)
        add(parent, "freejoint", name="j_base")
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
    if driver["part"] is None:
        body = add(parent, "body", name="b__driver", pos=shift)
        add(body, "inertial", pos="0 0 0", mass="0.001", diaginertia="1e-6 1e-6 1e-6")
        driver["element"] = add(body, "joint", name="j__driver", type="hinge", axis="0 0 1")
        joints.append(driver)

    for i, p in enumerate(parts):
        path = Path(tmp_dir) / f"part_{i}.stl"
        p["mesh"].export(str(path))
        pid = p["id"]
        add(asset, "mesh", name="m_" + pid, file=str(path.resolve()), scale="0.001 0.001 0.001",
            inertia="exact")
        add(bodies.get(pid, parent), "geom", name="g_" + pid, type="mesh", mesh="m_" + pid,
            pos="0 0 0" if pid in bodies else shift, density=str(p["density"] * 1000),
            contype="2" if free_base else "0", conaffinity="1" if free_base else "0",
            friction=friction_vec)

    for j in joints:
        element = j.pop("element")
        j["driver"] = j is driver
        j["ratio"] = j["Q"] / driver["Q"]
        if j is driver:
            if not spec["loop"]:
                element.attrib.update(limited="true", range=_vec(sorted([0, j["Q"]])),
                                      solreflimit="0.004 1", solimplimit="0.99 0.9999 0.0001")
        else:
            add(equality, "joint", name="eq_" + j["name"], joint1=j["name"], joint2=driver["name"],
                polycoef=f'0 {j["ratio"]} 0 0 0', solref="0.004 1", solimp="0.99 0.9999 0.0001")

    warnings = []
    model = _compile_mechanism(xml, parts, warnings)
    data = mujoco.MjData(model)
    m = MechanismModel(model, data, links, joints, driver, z, warnings)
    for j in joints:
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
    driver.update(limited=not spec["loop"], free_base=free_base, inertiaEff=inertia, damping=damping, impulse=impulse,
                  speed=driver["Q"] / spec["seconds"])
    model.dof_damping[driver["dof"]] = damping
    return m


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
        probe.data.qpos[m.driver["qadr"]] = q
        update_couplings(probe)
        for j in m.joints:
            if j is not m.driver:
                a0, a1 = m.model.eq_data[j["eq"], :2]
                probe.data.qpos[j["qadr"]] = a0 + a1 * q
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
    phase = float(m.data.qpos[m.driver["qadr"]]) / m.driver["Q"]
    poses = {}
    for link in m.links:
        pose = _body_pose(m.data, m.model.body("b_" + link["id"]).id)
        for pid in link["parts"]:
            poses[pid] = pose.copy()
    fixed = (_body_pose(m.data, m.model.body("base").id) if m.driver["free_base"] else
             dict(origin=[0., 0., m.z_shift_mm], quat=[1., 0., 0., 0.]))
    for p in scene["parts"]:
        if p["process"] == "reference":
            mat = at(p.get("motion"), phase % 1 if scene["driver"]["loop"] else phase)
            quat = np.empty(4)
            mujoco.mju_mat2Quat(quat, mat[:3, :3].flatten())
            poses[p["id"]] = dict(origin=(mat[:3, 3] + [0, 0, m.z_shift_mm]).tolist(), quat=quat.tolist())
        elif p["id"] not in poses:
            poses[p["id"]] = fixed.copy()
    joints = _joint_state(m)
    rpm = joints[m.driver["name"]]["qd"] / 6 if m.driver["type"] == "hinge" else 0.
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


def _build_free(scene, tmp_dir, *, friction, assembled, height_mm):
    import mujoco

    parts = scene["parts"]
    dynamic = [p for p in parts if p["process"] != "reference"]
    if not dynamic:
        raise ValueError("No physical parts found to simulate")
    z = height_mm - min(float(p["mesh"].bounds[0, 2]) for p in dynamic)
    xml = ET.Element("mujoco")
    add = ET.SubElement
    add(xml, "option", timestep="0.002", integrator="implicitfast")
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
            add(world, "geom", name="ref_" + pid, type="mesh", mesh="m_" + pid,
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
            add(body, "geom", name="g_" + pid, type="mesh", mesh="m_" + pid, pos=_vec(rel),
                density=f'{p["density"] * 1000:.1f}', friction=friction_vec, solref="0.01 0.8")
    model = _compile_model(xml, dynamic)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    bodies = {pid: (model.body(name).id, center) for pid, (name, center) in origins.items()}
    carrier = dynamic[0]["id"] if assembled else "shell_bottom"
    riders = {pid: carrier for pid in payload if carrier in bodies}
    warnings = []
    penetration = max((-float(c.dist) * 1000 for c in data.contact), default=0.)
    if penetration > 0.5:
        warnings.append(f"Initial contact penetration is {penetration:.2f} mm. Convex collision "
                        "shapes can eject nested parts. Use --assembled for joined assemblies.")
    return _FreeModel(model, data, z, bodies, riders, warnings)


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


def _contact_force(model, data):
    import mujoco

    peak = 0.
    force = np.zeros(6)
    for i in range(data.ncon):
        mujoco.mj_contactForce(model, data, i, force)
        peak = max(peak, float(np.linalg.norm(force[:3])))
    return peak


def _set_gravity(model, degrees):
    angle = math.radians(degrees)
    model.opt.gravity[:] = [9.81 * math.sin(angle), 0., -9.81 * math.cos(angle)]


def _step_mechanism(m, force):
    """Apply the generalized drive in addition to any grab force for this step."""
    import mujoco

    j = m.driver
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
                 follows=None if j is m.driver else m.driver["name"]) for j in m.joints]


def simulate(project, *, mode="drop", height_mm=40.0, tilt_deg=0.0, force_n=(0, 0, 0),
             target_part=None, duration_s=None, friction=0.6, assembled=False, torque_nm=None,
             flick=False, rpm=None, free_base=False) -> dict:
    """Run and record either a free-body or a constrained CAD simulation."""
    try:
        import mujoco
    except ImportError as exc:
        raise ValueError("Physics simulation requires mujoco in the T3 Build engine venv.") from exc

    if mode not in ("drop", "stability", "push", "mechanism"):
        raise ValueError("Unknown simulation mode")
    mechanism = mode == "mechanism"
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
    project = Path(project).resolve()
    scene = load_scene(project)
    title, parts = scene["title"], scene["parts"]
    dynamic = [p for p in parts if p["process"] != "reference"]
    if not dynamic:
        raise ValueError("No physical parts found to simulate")
    if target_part is not None and not any(p["id"] == target_part for p in dynamic):
        raise ValueError(f"Unknown part: {target_part}")
    if not any((fx, fy, fz)):
        if mode == "push":
            fx = 2.
        if mode == "stability" and not tilt_deg:
            tilt_deg = 15.
    if mechanism:
        fx = fy = fz = 0.
    with _no_log_file(), tempfile.TemporaryDirectory(prefix="o3d_mujoco_") as tmp:
        if mechanism:
            sim = build_mechanism(scene, Path(tmp), friction=friction, free_base=free_base)
            driver = sim.driver
            if rpm is not None and driver["type"] == "slide":
                raise ValueError("rpm requires a hinge driver")
            body_ids = {p["id"]: sim.model.geom("g_" + p["id"]).bodyid[0] for p in dynamic}
            input_kind = "torque" if torque_nm is not None else "rpm" if rpm is not None else "flick"
        else:
            sim = _build_free(scene, Path(tmp), friction=friction, assembled=assembled,
                              height_mm=height_mm if mode == "drop" else 0.5)
            body_ids = {pid: bid for pid, (bid, _) in sim.bodies.items()}
            targets = {body_ids[target_part]} if target_part is not None else set(body_ids.values())
            force_start = 0.25 if mode == "stability" else 0.10
            force_end = 0.65 if mode == "stability" else max(0.5, duration_s * 0.7)
        model, data, z_shift_mm = sim.model, sim.data, sim.z_shift_mm
        _set_gravity(model, tilt_deg)
        mujoco.mj_forward(model, data)
        dt = model.opt.timestep
        steps = max(1 if mechanism else 10, round(duration_s / dt))
        frames = []
        dyn_meta, centers = [], {}
        for p in dynamic:
            pid = p["id"]
            centers[pid], mass = _mass_properties(p)
            dyn_meta.append(dict(id=pid, label=p["label"], mass_g=round(mass, 2),
                                 com_orig_mm=centers[pid]))
        reference_centers = {p["id"]: p["mesh"].center_mass for p in parts if p["process"] == "reference"}
        part_max_speed = dict.fromkeys(centers, 0.)
        part_init_pos = {}
        max_disp = max_tilt = max_contact_f = torque = peak_rpm = max_error = 0.
        instability = []
        # Automatic resets can clear warning counts before the last frame.
        warning_counts = data.warning.number.copy()
        tilt_bodies = set(body_ids.values())
        if mechanism:
            tilt_bodies = {model.body("base").id if free_base else 0}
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
                elif input_kind == "rpm":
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
                duration_s = frames[-1]["t"]
                break
            if step and mechanism:
                max_error = max(max_error, _coupling_error(sim))
                if driver["type"] == "hinge":
                    peak_rpm = max(peak_rpm, abs(float(data.qvel[driver["dof"]])) * 60 / math.tau)
                max_contact_f = max(max_contact_f, _contact_force(model, data))

            # Keep legacy free-body replay cadence. Mechanism frames alternate
            # eight and nine integration steps for a true 60 Hz average.
            if step and step != steps:
                if mechanism and step != round(len(frames) / (60 * dt)):
                    continue
                if not mechanism and step % 8:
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
            contact = _contact_force(model, data)
            max_contact_f = max(max_contact_f, contact)
            max_tilt = max(max_tilt, tilt)
            if mechanism:
                state["torqueNm"] = torque
            frames.append(dict(t=round(t_now, 3), tilt=round(tilt, 1), contactN=round(contact, 2),
                               poses=poses, **state))

        # Final summary metrics
        for i, count in enumerate(warning_counts):
            if count:
                name = mujoco.mjtWarning(i).name.removeprefix("mjWARN_")
                instability.append(f"MuJoCo {name} ({count}): simulation may be unstable.")
        if peak_rpm > 50000:
            instability.append(f"Unrealistic peak speed {peak_rpm:,.0f} RPM exceeds 50,000 RPM.")
        if max_error > 0.05:
            instability.append(f"Maximum coupling error {max_error:.4g} exceeds 0.05.")
        warnings = sim.warnings + instability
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
        if mechanism:
            settled = settled and all(abs(data.qvel[j["dof"]]) < (0.05 if j["type"] == "hinge" else 0.015)
                                      for j in sim.joints)
        stable = bool(settled and (mechanism or not tipped))

        payload = {
            "ok": True,
            "engine": f"MuJoCo {mujoco.__version__}",
            "title": title,
            "mode": mode,
            "assembled": assembled,
            "duration_s": round(duration_s, 2),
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
            "max_contact_force_N": round(max_contact_f, 2),
            "parts": part_results,
            "frames_count": len(frames),
            "frames": frames,
        }

        if mechanism:
            payload["mechanism"] = dict(
                driverJoint=driver["name"], driverPart=driver["part"], input=input_kind,
                inertiaEff=driver["inertiaEff"], damping=driver["damping"], peakRpm=peak_rpm,
                finalRpm=frames[-1]["rpm"], turns=frames[-1]["joints"][driver["name"]]["q"] / 360
                if driver["type"] == "hinge" else 0., maxCouplingError=max_error,
                joints=_joint_report(sim, frames[-1]["joints"]), warnings=warnings,
            )

    out_json = project / "try_physics.json"
    _write_replay(out_json, payload)

    # Also build/refresh the self-contained T3 Code interactive 3D preview HTML
    from .t3_preview import export_preview

    viewer_info = export_preview(project, output=project / "t3_preview.html")

    summary = {k: v for k, v in payload.items() if k != "frames"}
    summary["output"] = str(out_json)
    summary["viewer"] = viewer_info["html"]
    return summary
