"""Film a design in motion: an external trajectory, the last physics run, or a robot, mechanism or drop simulated here.

The picture comes from MuJoCo's renderer without a window, and ffmpeg packs the frames into an H.264 file that
browsers, phones and chats play. Every source ends up as the same list of part poses, so one stage films them all.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

from .robot import LIGHTS, SENSOR_GROUP, rgba

SIMULATED_S = 6.0  # long enough for a push and a few poses, short enough for a chat
MAX_S = 120.0
FOV = 35.0  # degrees. 30–45 looks natural; wider distorts what is near the camera
MARGIN = 1.12  # share of space around the model. 1.05–1.3
FAR = 3.0  # a part that flies off widens the picture to at most this many times the size of the design
# Direction in which the camera looks, in degrees: azimuth (90 looks along +Y) and elevation. A little from above shows the floor.
VIEWS = {"iso": (122.5, -28.0), "front": (90.0, -6.0), "side": (180.0, -6.0), "top": (90.0, -90.0), "orbit": (122.5, -24.0)}
FFMPEG_PLACES = ("/opt/homebrew/bin", "/usr/local/bin", "/usr/bin")  # apps start us with a short PATH
SHOWN = 40.0  # degrees or mm that a motor without limits moves for the camera
PROBE_COLOR = "#f59e0b"


def find_ffmpeg() -> str:
    found = shutil.which("ffmpeg") or shutil.which("ffmpeg", path=os.pathsep.join(FFMPEG_PLACES))
    if not found:
        way = {"darwin": "brew install ffmpeg", "win32": "winget install ffmpeg"}.get(sys.platform, "sudo apt install ffmpeg")
        raise ValueError(f"ffmpeg is needed to write a video and was not found. Install it with `{way}`, then run this again")
    return found


# Sources: (scene, times in s, {part: [origin in mm, quat] per time}, markers per time, facts for the answer) --------


def _from_trajectory(project):
    from .scene import load
    from .trajectory import load_trajectory

    data = load_trajectory(project)
    if not data:
        return None
    scene, frames, rest = load(project, physics=False), data["frames"], ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0])
    poses = {}
    for pid in {pid for frame in frames for pid in frame["parts"]}:
        last, poses[pid] = rest, []
        for frame in frames:  # a part that a frame leaves out stays where it was
            pose = frame["parts"].get(pid)
            last = (pose["origin"], pose["quat"]) if pose else last
            poses[pid].append(last)
    markers = [[(m["pos"], m["r"], m["c"]) for m in frame["markers"]] for frame in frames]
    old = data.get("revision") and data["revision"] != _shown(project)
    warnings = ["The trajectory was imported for an older version of the design"] if old else []
    return scene, [f["t"] for f in frames], poses, markers, dict(source="trajectory", solver=data.get("source"), warnings=warnings)


def _from_last_run(project):
    """What `t3build physics` recorded, if it still belongs to the design."""
    from .scene import load

    try:
        run = json.loads((project / "try_physics.json").read_text(encoding="utf-8"))
        frames = run["frames"]
        if run["revision"] != _shown(project) or len(frames) < 2:
            return None
    except (OSError, ValueError, KeyError, TypeError):
        return None
    scene = load(project, physics=False)
    poses = {pid: [(f["poses"][pid]["origin"], f["poses"][pid]["quat"]) for f in frames] for pid in frames[0]["poses"]}
    shift = ([0.0, 0.0, float(run.get("z_shift_mm") or 0)], [1.0, 0.0, 0.0, 0.0])
    poses.update({p["id"]: [shift] * len(frames) for p in scene["parts"] if p["id"] not in poses})
    times, markers = [f["t"] for f in frames], [[] for _ in frames]
    if run.get("contactTrial"):
        radius = float(np.max(run["contactTrial"]["probeSpec"]["sizeMm"])) / 2
        for probe in run["contactTrial"]["trials"][-1]["probes"]:
            path = np.array(probe["trajectoryMm"], float)
            for k, t in enumerate(times):
                markers[k].append(([float(np.interp(t, path[:, 0], path[:, i])) for i in (1, 2, 3)], radius, PROBE_COLOR))
    return scene, times, poses, markers, dict(source="physics", replayed="try_physics.json", mode=run.get("mode"), warnings=[])


def _script(engine, seconds):
    """What happens while the camera runs, as (time, command)."""
    if engine.mode == "mechanism":
        return [(0.0, dict(cmd="drive", value=True))]
    if engine.mode == "free":
        size = float(np.ptp([p["mesh"].bounds for p in engine.scene["parts"]], axis=(0, 1)).max())
        return [(0.0, dict(cmd="drop", height=min(max(size / 2, 20.0), 200.0)))]
    robot = engine.sim.robot
    first = engine._pose
    acts = [dict(cmd="set_pose", name=name) for name in robot.graph.poses if name != first]
    if engine.free_base:
        acts.insert(0, dict(cmd="flick"))
    elif not acts:  # nothing to push over and no other pose, so each motor shows its joint
        acts = [dict(cmd="set_joint_target", name=j.name, value=SHOWN if j.limits is None else j.range[0] + 0.75 * (j.range[1] - j.range[0]))
                for j in robot.motors]
    acts.append(dict(cmd="set_pose", name=first))
    return [(seconds * (k + 0.5) / (len(acts) + 0.5), act) for k, act in enumerate(acts)]


def _simulate(project, seconds, fps):
    from .live_physics import LivePhysicsEngine

    engine = LivePhysicsEngine(project)
    try:
        script, warnings = _script(engine, seconds), [str(w) for w in engine.sim.warnings]
        times, poses, tilt, steps = [], {}, 0.0, 0
        for k in range(max(2, round(seconds * fps))):
            while steps * engine.model.opt.timestep < k / fps:
                engine._step()
                steps += 1
            while script and script[0][0] <= k / fps:
                status, answer = engine.command(script.pop(0)[1])
                if status != 200:
                    warnings.append(answer["error"])
            state = engine._state()
            times.append(k / fps)
            tilt = max(tilt, state["tilt"])
            for pid, pose in state["poses"].items():
                poses.setdefault(pid, []).append((pose["origin"], pose["quat"]))
        facts = dict(source=engine.mode if engine.mode == "robot" else "physics", mode=engine.mode, maxTiltDeg=round(tilt, 1), warnings=warnings)
        return engine.scene, times, poses, [[] for _ in times], facts
    finally:
        engine.close()


def _shown(project):
    from .pipeline import revision

    return revision(project)


# The stage ------------------------------------------------------------------------------------------------------------


def _resample(times, poses, count, fps):
    """{part: (origins, unit quaternions)} at the times of the pictures."""
    times, at, out = np.array(times, float) - times[0], np.arange(count) / fps, {}
    for pid, rows in poses.items():
        origin, quat = np.array([r[0] for r in rows], float), np.array([r[1] for r in rows], float)
        for k in range(1, len(quat)):  # q and -q are the same turn, but the way between them is not
            if quat[k] @ quat[k - 1] < 0:
                quat[k] = -quat[k]
        origin, quat = (np.column_stack([np.interp(at, times, column) for column in v.T]) for v in (origin, quat))
        out[pid] = origin, quat / np.linalg.norm(quat, axis=1, keepdims=True)
    return out


def _turns(quats):
    w, x, y, z = quats.T
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]).transpose(2, 0, 1)  # fmt: skip


def _bounds(parts, moves):
    """Two corners in m of the box around the whole motion, and the height of the floor under it."""
    low, high, floor, home = [], [], math.inf, np.array([p["mesh"].bounds for p in parts])
    for p in parts:
        turn, origin = moves[p["id"]]
        solid = p["mesh"].convex_hull.vertices if len(p["mesh"].vertices) > 8 else p["mesh"].vertices
        for k in range(len(turn)):
            spots = solid @ turn[k].T + origin[k]
            low.append(spots.min(axis=0))
            high.append(spots.max(axis=0))
            floor = min(floor, low[-1][2])
    size = np.linalg.norm(home[:, 1].max(axis=0) - home[:, 0].min(axis=0)) / 2
    low, high = np.min(low, axis=0), np.max(high, axis=0)
    if np.linalg.norm(high - low) / 2 > FAR * size:
        start = np.mean([p["mesh"].bounds.mean(axis=0) @ moves[p["id"]][0][0].T + moves[p["id"]][1][0] for p in parts], axis=0)
        low, high = np.maximum(low, start - FAR * size), np.minimum(high, start + FAR * size)
    return low / 1000, high / 1000, floor / 1000


def _distance(half, azimuth, elevation, width, height):
    """How far the camera has to stand from the middle of a box with these half sides, so that no corner is cut off."""
    corners = np.array(np.meshgrid(*np.stack((-half, half), axis=1))).reshape(3, -1).T
    a, e, tall = math.radians(azimuth), math.radians(elevation), math.tan(math.radians(FOV) / 2)
    ahead = np.array([math.cos(a) * math.cos(e), math.sin(a) * math.cos(e), math.sin(e)])
    right = np.array([math.sin(a), -math.cos(a), 0.0])
    across, up = np.abs(corners @ right) / (tall * width / height), np.abs(corners @ np.cross(right, ahead)) / tall
    return float((np.maximum(across, up) - corners @ ahead).max())


def _stage(parts, center, radius, floor, width, height):
    """A model that only holds shapes, colors and light. Poses are written into its data, picture by picture."""
    import mujoco

    spec = mujoco.MjSpec()
    spec.stat.center, spec.stat.extent = center, radius
    look = spec.visual
    look.global_.fovy, look.global_.offwidth, look.global_.offheight = FOV, width, height
    look.quality.shadowsize, look.quality.offsamples = 4096, 8
    look.headlight.ambient, look.headlight.diffuse, look.headlight.specular = [0.32] * 3, [0.3] * 3, [0.05] * 3
    look.map.znear, look.map.zfar = 0.02, 60.0
    look.rgba.haze = [0.23, 0.25, 0.29, 1]  # the horizon, white by default
    built, two = mujoco.mjtBuiltin, mujoco.mjtTextureRole.mjTEXROLE_RGB
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=built.mjBUILTIN_GRADIENT,
                     rgb1=[0.32, 0.36, 0.43], rgb2=[0.09, 0.10, 0.12], width=256, height=1536)
    spec.add_texture(name="tiles", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=built.mjBUILTIN_CHECKER, width=512, height=512,
                     rgb1=[0.22, 0.24, 0.27], rgb2=[0.25, 0.27, 0.31])
    ground = spec.add_material(name="ground", texrepeat=[1 / radius, 1 / radius], texuniform=True, reflectance=0.08, specular=0.1)
    ground.textures[two] = "tiles"
    spec.add_material(name="part", specular=0.35, shininess=0.45)
    for light in LIGHTS:
        numbers = {key: [float(x) for x in light[key].split()] for key in ("dir", "diffuse", "specular")}
        spec.worldbody.add_light(name=light["name"], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, castshadow=light["castshadow"] == "true",
                                 pos=center - np.array(numbers["dir"]) * 2 * radius, **numbers)
    # A hair lower than the parts, which would flicker against it.
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 1], pos=[0, 0, floor - radius * 1e-3],
                            material="ground", contype=0, conaffinity=0)
    for i, p in enumerate(parts):
        spec.add_mesh(name=f"m{i}", uservert=(p["mesh"].vertices / 1000).ravel(), userface=p["mesh"].faces.ravel(),
                      inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
        color = rgba(p.get("color")).get("rgba", "0.6 0.6 0.62 1")
        spec.worldbody.add_geom(name=f"g{i}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"m{i}", material="part", contype=0, conaffinity=0,
                                rgba=[float(x) for x in color.split()], group=int(p["process"] == "reference"))
    return spec.compile()


def _pictures(parts, moves, markers, view, width, height):
    import mujoco

    low, high, floor = _bounds(parts, moves)
    center, radius = (low + high) / 2, max(np.linalg.norm(high - low) / 2, 1e-3)
    model = _stage(parts, center, radius, floor, width, height)
    data, camera, option = mujoco.MjData(model), mujoco.MjvCamera(), mujoco.MjvOption()
    mujoco.mj_forward(model, data)
    ids = [model.geom(f"g{i}").id for i in range(len(parts))]
    home = [(data.geom_xpos[g].copy(), data.geom_xmat[g].reshape(3, 3).copy()) for g in ids]  # MuJoCo centers each mesh
    option.sitegroup[int(SENSOR_GROUP)] = 0
    camera.lookat[:], (camera.azimuth, camera.elevation) = center, VIEWS[view]
    ways = np.arange(0, 360, 15) if view == "orbit" else (0,)
    camera.distance = MARGIN * max(_distance((high - low) / 2, camera.azimuth + way, camera.elevation, width, height) for way in ways)
    count = len(markers)
    with mujoco.Renderer(model, height, width, max_geom=len(parts) + max(map(len, markers), default=0) + 100) as renderer:
        for k in range(count):
            for g, p, (at, turned) in zip(ids, parts, home):
                turn, origin = moves[p["id"]]
                data.geom_xpos[g] = turn[k] @ at + origin[k] / 1000
                data.geom_xmat[g] = (turn[k] @ turned).ravel()
            if view == "orbit":
                camera.azimuth = VIEWS[view][0] + 360 * k / count
            renderer.update_scene(data, camera, option)
            for spot, r, color in markers[k]:
                scene = renderer.scene
                mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, r / 1000), np.array(spot) / 1000,
                                    np.eye(3).ravel(), np.array(rgba(color)["rgba"].split(), np.float32))
                scene.ngeom += 1
            yield renderer.render()


def _encode(ffmpeg, pictures, out, fps, width, height):
    """Written beside the target first, so that a run that stops leaves an older video alone."""
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".video-", dir=out.parent) as tmp, open(Path(tmp) / "log", "w+b") as log:
        draft = Path(tmp) / "video.mp4"
        coder = subprocess.Popen(
            [ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", f"{fps:g}", "-i", "-",
             "-an", "-c:v", "libx264", "-preset", "medium", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(draft)],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=log)  # fmt: skip
        try:
            for picture in pictures:
                coder.stdin.write(picture.tobytes())
            coder.stdin.close()
        except BrokenPipeError:
            pass  # its log says why
        except BaseException:
            coder.kill()
            raise
        finally:
            code = coder.wait()
        if code or not draft.is_file():
            log.seek(0)
            raise ValueError(f"ffmpeg could not write the video: {log.read().decode('utf-8', 'replace').strip()[-600:] or f'code {code}'}")
        os.replace(draft, out)


def export_video(project: Path, *, source="auto", out: Path | None = None, seconds: float | None = None, fps=30, width=960, height=640,
                 view="iso") -> dict:
    """Write an MP4 of the design in motion and say what it shows."""
    for name, value, low, high in (("seconds", seconds, 0.1, MAX_S), ("fps", fps, 1, 120), ("width", width, 64, 3840), ("height", height, 64, 2160)):
        if value is not None and not low <= value <= high:
            raise ValueError(f"{name} must be {low:g} to {high:g}")
    project = Path(project).resolve()
    out = Path(out).resolve() if out else project / "simulation.mp4"
    if out.suffix.lower() != ".mp4":
        raise ValueError(f"The video is an MP4 file, so --out must end in .mp4, not {out.name!r}")
    ffmpeg = find_ffmpeg()  # before minutes of simulation
    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
        os.environ.setdefault("MUJOCO_GL", "egl")
    found = _from_trajectory(project) if source in ("auto", "trajectory") else None
    if not found and source == "trajectory":
        raise ValueError("There is no external trajectory. Import one with `t3build trajectory` or choose --source physics")
    recorded = found = found or source in ("auto", "physics") and _from_last_run(project)
    found = found or _simulate(project, seconds or SIMULATED_S, fps)
    scene, times, poses, markers, facts = found
    if source == "robot" and facts["source"] != "robot":
        raise ValueError("This design has no robot. Declare it with d.base() and d.joint(), or choose --source physics")
    from .physics import unbuilt_warnings

    warnings = list(dict.fromkeys([*map(str, unbuilt_warnings(project)), *facts.pop("warnings")]))
    whole = times[-1] - times[0] + (0 if recorded else 1 / fps)
    length = min(seconds or MAX_S, max(whole, 1 / fps))
    if whole > length and not seconds:
        warnings.append(f"The video ends after {MAX_S:g} s of {whole:.1f} s")
    elif seconds and seconds > length + 1 / fps:
        warnings.append(f"The recording is only {whole:.2f} s long, so the video is shorter than {seconds:g} s")
    count, parts = max(1, round(length * fps)), [p for p in scene["parts"] if len(p["mesh"].faces)]
    still = [([0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0])] * len(times)
    moves = {pid: (_turns(quat), origin) for pid, (origin, quat) in
             _resample(times, {p["id"]: poses.get(p["id"], still) for p in parts}, count, fps).items()}
    nearest = np.clip(np.searchsorted(np.array(times) - times[0], np.arange(count) / fps + 1e-9, side="right") - 1, 0, None)
    width, height = width // 2 * 2, height // 2 * 2  # H.264 with yuv420p needs even sides
    _encode(ffmpeg, _pictures(parts, moves, [markers[k] for k in nearest], view, width, height), out, fps, width, height)
    return {"ok": True, "output": str(out), "bytes": out.stat().st_size, "durationS": round(count / fps, 3), "frames": count, "fps": fps,
            "size": [width, height], "view": view, **{k: v for k, v in facts.items() if v is not None}, "warnings": warnings,
            "show": f"![{scene['title']}]({out})", "nextAction": "Put `show` into the reply: T3 Code plays the video inline."}  # fmt: skip
