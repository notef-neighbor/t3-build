"""Real-time interactive MuJoCo 4.2.0 physics server ('Try it Live').

Runs actual `mujoco.mj_step` at 500 Hz (streamed at 60 Hz over SSE on a single HTTP port)
so users can grab, lift, tug, toss, and tilt CAD parts in real time inside T3 Code's Preview
pane (`preview_open`) or any browser, driven by MuJoCo's exact 6-DOF rigid-body contact solver.
"""

from __future__ import annotations

import copy
import json
import logging
import math
import os
import queue
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from . import physics
from .live import Live, read_json, remove, write_private


_MAX_COMMAND = 64 * 1024
# Shares of the travel of a driver with two stops, and simulated seconds.
_END_ZONE = .05  # Auto that starts this close to the far stop goes back first
_RAMP_S = .15  # from rest to full speed. Below about .05 a turn looks like a hit
_STALL_S = .3  # without motion, then Auto turns round or the joint counts as settled


def _number(value, field):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{field} must be a finite number")
    return float(value)


def _point(value, field, model):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{field} must be an array of three numbers")
    point = np.array([_number(x, field) for x in value]) / 1000
    # Coordinates are in metres here. Leave room around the initial assembly
    # for lifting and tossing, but reject distant anchors before the Jacobian.
    if math.dist(point, model.stat.center) > max(0.5, 5 * model.stat.extent):
        raise ValueError(f"{field} is too far from the model")
    return point


def _error(message, code="bad_request"):
    return (400 if code == "bad_request" else 409), dict(ok=False, code=code, error=message)


def _reply(handler, status, payload):
    raw = json.dumps(payload, allow_nan=False, separators=(",", ":")).encode()
    handler.send_response(status)
    handler.send_header("Content-Type", "application/json")
    handler.send_header("Content-Length", str(len(raw)))
    handler.end_headers()
    handler.wfile.write(raw)


def _enqueue(q, message):
    try:
        q.put_nowait(message)
    except queue.Full:
        try:
            q.get_nowait()
        except queue.Empty:
            pass  # The subscriber drained it between put and get.
        q.put_nowait(message)


class LivePhysicsEngine:
    """One shared simulation. All model/data access is serialized under _condition."""

    def __init__(self, project: Path, *, mode="auto", assembled=True, friction=0.65, free_base=False):
        import mujoco

        if mode not in ("auto", "mechanism", "free"):
            raise ValueError("Expected auto, mechanism or free")
        if _number(friction, "friction") < 0:
            raise ValueError("friction must be non-negative")
        self.scene = physics.load_scene(Path(project).resolve())
        if mode == "auto":
            mode = "mechanism" if physics.has_mechanism(self.scene) else "free"
        self.mode = mode
        self.free_base = bool(free_base and mode == "mechanism")
        self._mj = mujoco
        self._condition = threading.Condition()
        self._subscribers = set()
        self._closed = False
        self._thread = None
        self._stop_server = None
        self._paused = self._driving = False
        self._rpm = self._grab = None
        self._sweep = self._settled = None
        self._still = 0.
        self._gravity = self._torque = self._grab_n = self._impulse = 0.
        self._seq = 0
        self._last_time = None
        self._accumulator = 0.
        self._tmp = tempfile.TemporaryDirectory(prefix="o3d_live_mj_")
        try:
            path = Path(self._tmp.name)
            if mode == "mechanism":
                self.sim = physics.build_mechanism(self.scene, path, friction=friction,
                                                   free_base=self.free_base)
                self._movable = {}
                for p in self.scene["parts"]:
                    if p["process"] != "reference" and (p.get("motion") or self.free_base):
                        bid = int(self.sim.model.geom("g_" + p["id"]).bodyid[0])
                        if bid:
                            self._movable[p["id"]] = bid
            else:
                self.sim = physics._build_free(self.scene, path, friction=friction,
                                               assembled=assembled, height_mm=15.)
                self._movable = {pid: bid for pid, (bid, _) in self.sim.bodies.items()}
            self.model, self.data = self.sim.model, self.sim.data
            self._latest = self._state()
        except BaseException:
            self._tmp.cleanup()
            raise

    def info(self) -> dict:
        with self._condition:
            driver, joints = None, []
            if self.mode == "mechanism":
                j = self.sim.driver
                driver = dict(joint=j["name"], part=j["part"], type=j["type"],
                              strokeQ=j["Q"] * j["scale"])
                joints = physics._joint_report(self.sim)
            return dict(available=not self._closed, engine=f"MuJoCo {self._mj.__version__}",
                        mode=self.mode, freeBase=self.free_base, zShiftMm=self.sim.z_shift_mm,
                        driver=driver, joints=joints, movable=list(self._movable), warnings=list(self.sim.warnings),
                        settled=self._settled)

    def start(self) -> None:
        with self._condition:
            if self._closed or self._thread is not None:
                return
            self._thread = threading.Thread(target=self._run, name="MuJoCo live", daemon=True)
            self._thread.start()

    def close(self) -> None:
        with self._condition:
            if self._closed:
                return
            self._closed = True
            for q in self._subscribers:
                _enqueue(q, "")
            self._subscribers.clear()
            self._condition.notify_all()
        if self._thread is not None:
            self._thread.join()
        self._tmp.cleanup()

    def subscribe(self) -> "queue.Queue[str]":
        with self._condition:
            q = queue.Queue(maxsize=4)
            if self._closed:
                q.put_nowait("")
                return q
            if not self._subscribers:
                self._last_time = time.monotonic()
                self._accumulator = 0.
            self._subscribers.add(q)
            self._condition.notify_all()
            return q

    def unsubscribe(self, q) -> None:
        with self._condition:
            self._subscribers.discard(q)
            if not self._subscribers:
                self._last_time = None
                self._condition.notify_all()

    def latest(self) -> dict:
        with self._condition:
            self._expire_grab()
            return copy.deepcopy(self._latest)

    def _anchor(self):
        bid = self._grab["bid"]
        return self.data.xpos[bid] + self.data.xmat[bid].reshape(3, 3) @ self._grab["local"]

    def _state(self):
        if self.mode == "mechanism":
            state = physics.mechanism_state(self.sim, self.scene)
        else:
            self._mj.mj_kinematics(self.model, self.data)
            state = dict(poses=physics._free_poses(self.sim, self.scene), joints={}, phase=0., rpm=0.)
        tether = None
        if self._grab:
            tether = [(self._anchor() * 1000).tolist(), (self._grab["target"] * 1000).tolist()]
        if self.mode == "mechanism":
            tilt = physics._quat_tilt_deg(self.data.body("base").xquat) if self.free_base else 0.
        else:
            tilt = max(physics._quat_tilt_deg(q) for q in self.data.xquat)
        if self._settled:
            state["settled"] = self._settled
        return dict(v=3, seq=self._seq, t=round(self.data.time, 6), mode=self.mode,
                    paused=self._paused, driving=self._driving, **state, torqueNm=self._torque,
                    grabN=self._grab_n, contactN=physics._contact_force(self.model, self.data),
                    tilt=tilt, gravityTilt=self._gravity, tether=tether)

    def _expire_grab(self):
        if self._grab and time.monotonic() - self._grab["updated"] >= 2:
            self._grab, self._grab_n = None, 0.
            self._latest = self._state()

    def command(self, payload: dict) -> tuple[int, dict]:
        try:
            if not isinstance(payload, dict) or not isinstance(payload.get("cmd"), str):
                raise ValueError("Expected a JSON object with a command")
            if len(json.dumps(payload, ensure_ascii=False, allow_nan=False,
                              separators=(",", ":")).encode()) > _MAX_COMMAND:
                raise ValueError("Command exceeds 64 KB")
            with self._condition:
                if self._closed:
                    return _error("Simulation closed", "not_applicable")
                self._expire_grab()
                error = self._apply_command(payload)
                if error:
                    return error
                self._latest = self._state()
                self._condition.notify_all()
                return 200, dict(ok=True, mode=self.mode)
        except (ValueError, TypeError, OverflowError, RecursionError) as exc:
            return _error(str(exc))

    def _set_paused(self, paused: bool) -> None:
        self._paused = paused
        self._accumulator = 0.0
        if self._subscribers:
            self._last_time = time.monotonic()

    def _apply_command(self, p):
        cmd = p["cmd"]
        mechanism = self.mode == "mechanism"
        if cmd == "grab_start":
            point = _point(p.get("world_mm"), "world_mm", self.model)
            pid = p.get("part")
            if not isinstance(pid, str) or not pid:
                raise ValueError("Expected part id")
            if pid not in self._movable:
                return _error("Part cannot be grabbed", "not_movable")
            bid = self._movable[pid]
            local = self.data.xmat[bid].reshape(3, 3).T @ (point - self.data.xpos[bid])
            self._grab = dict(bid=bid, local=local, target=point, updated=time.monotonic())
            self._grab_n = 0.
        elif cmd == "grab_move":
            point = _point(p.get("target_mm"), "target_mm", self.model)
            if self._grab:
                self._grab.update(target=point, updated=time.monotonic())
        elif cmd == "grab_end":
            self._grab, self._grab_n = None, 0.
        elif cmd == "flick":
            direction = _number(p.get("dir", 1), "dir")
            scale = _number(p.get("scale", 1), "scale")
            if direction not in (-1, 1) or not 0.1 <= scale <= 5:
                raise ValueError("Expected dir ±1 and scale 0.1–5")
            if self._paused:
                self._set_paused(False)
            if mechanism:
                # Refresh bias for the current pose, including a just-changed tilt.
                physics.update_couplings(self.sim)
                self._mj.mj_forward(self.model, self.data)
                self._impulse += scale * physics._flick_impulse(self.sim, direction)
            else:
                for adr in self.model.jnt_dofadr:
                    self.data.qvel[adr:adr+6] += direction * scale * np.array([.38, 0, .25, 0, 5., 0])
        elif cmd in ("drive", "pause"):
            if type(p.get("value")) is not bool:
                raise ValueError("Expected boolean value")
            if cmd == "pause":
                self._set_paused(p["value"])
            else:
                rpm = _number(p["rpm"], "rpm") if "rpm" in p else None
                if not mechanism or (rpm is not None and self.sim.driver["type"] != "hinge"):
                    return _error("Drive or RPM unavailable for this model", "not_applicable")
                if p["value"] and rpm is None and self.sim.driver["limited"]:
                    if not self._sweep:
                        self._sweep = dict(dir=-1 if self._phase() >= 1 - _END_ZONE else 1, rate=0., stalled=0.)
                else:
                    self._sweep = None
                self._driving, self._rpm = p["value"], rpm
                if p["value"] and self._paused:
                    self._set_paused(False)
                self._moved()
        elif cmd == "tilt":
            degrees = _number(p.get("degrees"), "degrees")
            if not -90 <= degrees <= 90:
                raise ValueError("Expected degrees in [-90, 90]")
            self._gravity = degrees
            physics._set_gravity(self.model, degrees)
            self._moved()
        elif cmd in ("reset", "drop"):
            height = 0.
            if cmd == "drop":
                height = _number(p.get("height", 45), "height")
                if height < 0 or height / 1000 > self._mj.mjMAXVAL:
                    raise ValueError("Invalid drop height")
                if mechanism and not self.free_base:
                    return _error("Drop requires a free base", "not_applicable")
            else:
                self._gravity = 0.
                physics._set_gravity(self.model, 0.)
            self._grab = self._rpm = self._sweep = None
            self._driving = False
            self._moved()
            self._set_paused(False)
            self._impulse = self._torque = self._grab_n = 0.
            self._mj.mj_resetData(self.model, self.data)
            for i, kind in enumerate(self.model.jnt_type):
                if kind == self._mj.mjtJoint.mjJNT_FREE:
                    self.data.qpos[self.model.jnt_qposadr[i] + 2] += height / 1000
            if mechanism:
                physics.update_couplings(self.sim)
            self._mj.mj_forward(self.model, self.data)
        elif cmd == "stop" and self._stop_server is not None:
            self._stop_server.set()
        else:
            raise ValueError("Unknown command")

    def _spring(self):
        bid = self._grab["bid"]
        anchor = self._anchor()
        # MuJoCo cvel is based at the subtree COM. A point Jacobian also
        # handles hinges offset from the CAD origin and a moving parent.
        jac = np.empty((3, self.model.nv))
        self._mj.mj_jac(self.model, self.data, jac, None, anchor, bid)
        velocity = jac @ self.data.qvel
        mass = self.model.body_mass[bid]
        force = mass * (180 * (self._grab["target"] - anchor) - 22 * velocity)
        # Support the weight at the COM so an off-centre grab adds no spurious torque.
        support = np.array([0., 0., -mass * self.model.opt.gravity[2]])
        magnitude = math.hypot(*(force + support))
        self._grab_n = min(magnitude, float(mass) * 9.81 * 15)
        if magnitude > self._grab_n:
            force *= self._grab_n / magnitude
            support *= self._grab_n / magnitude
        self.data.qfrc_applied[:] = jac.T @ force
        self._mj.mj_applyFT(self.model, self.data, support, np.zeros(3), self.data.xipos[bid], bid,
                            self.data.qfrc_applied)

    def _phase(self):
        """0 at the start of the driver's travel, 1 at its far end."""
        j = self.sim.driver
        return float(self.data.qpos[j["qadr"]]) / j["Q"]

    def _sweep_speed(self):
        """Auto between two stops. Brake so that the joint comes to rest at the stop, then go back."""
        j, sweep, dt = self.sim.driver, self._sweep, self.model.opt.timestep
        cruise = j["speed"] / j["Q"]
        phase, rate = self._phase(), float(self.data.qvel[j["dof"]]) / j["Q"]
        ahead = 1 - phase if sweep["dir"] > 0 else phase
        toward = max(0., sweep["rate"] * sweep["dir"])
        # A hand that holds the part is no stall. The drive waits for it.
        stuck = not self._grab and rate * sweep["dir"] < .1 * cruise
        sweep["stalled"] = sweep["stalled"] + dt if stuck else 0.
        if ahead <= toward**2 * _RAMP_S / (2 * cruise) or sweep["stalled"] >= _RAMP_S + _STALL_S:
            sweep.update(dir=-sweep["dir"], stalled=0.)
        change = cruise * dt / _RAMP_S
        sweep["rate"] += max(-change, min(change, sweep["dir"] * cruise - sweep["rate"]))
        return sweep["rate"] * j["Q"]

    def _moved(self):
        self._still, self._settled = 0., None

    def _watch_rest(self):
        """Say where gravity holds a joint that did not stay at its start."""
        j = self.sim.driver
        if not j["limited"]:
            return
        if self._driving or self._grab or abs(self.data.qvel[j["dof"]]) > (.05 if j["type"] == "hinge" else .015):
            return self._moved()
        before, self._still = self._still, self._still + self.model.opt.timestep
        phase = self._phase()
        if before < _STALL_S <= self._still and phase > _END_ZONE and physics._gravity_holds(self.sim):
            spec = self.scene["driver"]
            value = round(phase * spec["span"], 0 if spec["unit"] == "°" else 1)
            at = f"{value:g}{'' if spec['unit'] == '°' else ' '}{spec['unit']}"
            self._settled = dict(at=at, text=f"Settled at {at} under gravity")

    def _step(self):
        self.data.qfrc_applied[:] = 0
        if self._grab:
            self._mj.mj_kinematics(self.model, self.data)
            self._mj.mj_comPos(self.model, self.data)
            self._spring()
        if self.mode == "mechanism":
            self._torque = 0.
            if self._driving:
                speed = self._sweep_speed() if self._sweep else None
                self._torque = physics._drive_force(self.sim, self._rpm, speed)
            if self._impulse:
                if not self._driving:
                    self._torque = physics._driver_bias(self.sim)
                self._torque += self._impulse / self.model.opt.timestep
            self._impulse = 0.
            physics._step_mechanism(self.sim, self._torque)
            self._watch_rest()
        else:
            self._mj.mj_step(self.model, self.data)

    def _advance(self, elapsed):
        """Consume whole steps only. Preserve the fractional step across frames."""
        dt = self.model.opt.timestep
        self._accumulator = min(.05, self._accumulator + elapsed)
        count = int((self._accumulator + 1e-12) / dt)
        self._accumulator -= count * dt
        # Keep a single-step flick visible for its publication interval.
        pulse = None
        for _ in range(count):
            flick = self._impulse != 0.
            self._step()
            if flick:
                pulse = self._torque
        if pulse is not None:
            self._torque = pulse

    @physics._no_log_file()
    def _run(self):
        while True:
            try:
                self._stream()
                return
            except Exception:
                # A bad integration step or unserializable frame must not
                # strand connected clients with a dead simulation thread.
                logging.exception("Live physics frame failed, resetting simulation")
                with self._condition:
                    if self._closed:
                        return
                    try:
                        self._apply_command({"cmd": "reset"})
                    except Exception:
                        logging.exception("Live physics reset failed")
                        self._paused = True
                    self._condition.wait(.05)

    def _stream(self):
        next_frame = 0.
        with self._condition:
            while not self._closed:
                self._expire_grab()
                if not self._subscribers:
                    next_frame = 0.
                    timeout = max(0., self._grab["updated"] + 2 - time.monotonic()) if self._grab else None
                    self._condition.wait(timeout)
                    continue
                now = time.monotonic()
                if now < next_frame:
                    self._condition.wait(next_frame - now)
                    continue
                if not self._paused:
                    self._advance(now - self._last_time)
                self._last_time = now
                self._seq += 1
                state = self._state()
                message = json.dumps(state, allow_nan=False, separators=(",", ":"))
                self._latest = state
                for q in self._subscribers:
                    _enqueue(q, message)
                next_frame = (next_frame or now) + 1 / 60
                # Release the lock even when a complex model overruns its frame.
                if next_frame <= time.monotonic():
                    next_frame = time.monotonic() + .001
                    self._condition.wait(.001)

    def serve_sse(self, handler: BaseHTTPRequestHandler) -> None:
        handler.send_response(200)
        handler.send_header("Content-Type", "text/event-stream")
        handler.send_header("Cache-Control", "no-cache")
        handler.send_header("X-Accel-Buffering", "no")
        handler.send_header("Connection", "close")
        handler.end_headers()
        handler.close_connection = True
        self.start()
        with self._condition:
            q = self.subscribe()
            initial = json.dumps(self.latest(), allow_nan=False, separators=(",", ":"))
        try:
            handler.wfile.write(f"data: {initial}\n\n".encode())
            handler.wfile.flush()
            while not self._closed:
                try:
                    message = q.get(timeout=.5)
                    if not message:
                        break
                    handler.wfile.write(f"data: {message}\n\n".encode())
                except queue.Empty:
                    handler.wfile.write(b": keepalive\n\n")
                handler.wfile.flush()
        except OSError:
            pass
        finally:
            self.unsubscribe(q)

    def serve_cmd(self, handler: BaseHTTPRequestHandler) -> None:
        try:
            size = int(handler.headers.get("Content-Length", "0"))
            if not 0 < size <= _MAX_COMMAND or handler.headers.get("Transfer-Encoding"):
                handler.close_connection = True
                raise ValueError("Expected JSON up to 64 KB")
            raw = handler.rfile.read(size)
            if len(raw) != size:
                raise ValueError("Incomplete command")
            payload = json.loads(raw.decode("utf-8"))
        except (ValueError, RecursionError) as exc:
            _reply(handler, *_error(str(exc)))
            return
        _reply(handler, *self.command(payload))


def _page(project: Path) -> bytes:
    """Serve the canonical dark T3 Build Studio opened directly to the Try it tab."""
    from .t3_preview import render_html

    html_doc, _ = render_html(project, full_viewport=True, live_server=True, default_tab="try")
    return html_doc.encode("utf-8")


def serve_live_physics(project, port=0, assembled=True, friction=0.65, mode="auto", free_base=False) -> None:
    project = Path(project).resolve()
    live = Live(project)
    live.root.mkdir(parents=True, exist_ok=True)
    info_path = live.root / "physics_server.json"
    stop_flag = live.root / "physics_stop"
    remove(stop_flag)
    engine = LivePhysicsEngine(project, mode=mode, assembled=assembled, friction=friction,
                               free_base=free_base)
    stop = engine._stop_server = threading.Event()
    inline_html = None
    try:
        from .t3_preview import export_preview

        inline_html = export_preview(project)["html"]
    except Exception:
        existing = project / "t3_preview.html"
        if existing.is_file():
            inline_html = str(existing)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def do_GET(self):
            path = self.path.partition("?")[0]
            if path == "/ping":
                _reply(self, 200, dict(app="open3dbuilds-live-physics", engine=engine._mj.__version__))
            elif path == "/physics/info":
                _reply(self, 200, engine.info())
            elif path == "/live-status":
                _reply(self, 200, dict(agent=dict(active=False), version=engine.scene.get("version") or "live"))
            elif path in ("/stream", "/physics/stream"):
                engine.serve_sse(self)
            elif path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path.partition("?")[0] not in ("/cmd", "/physics/cmd"):
                self.send_error(404)
                return
            origin = self.headers.get("Origin")
            if origin and origin != "http://" + self.headers.get("Host", ""):
                self.send_error(403)
                return
            engine.serve_cmd(self)

    try:
        page = _page(project)
        with ThreadingHTTPServer(("127.0.0.1", port), Handler) as httpd:
            actual_port = httpd.server_port
            write_private(info_path, dict(pid=os.getpid(), port=actual_port,
                                          url=f"http://127.0.0.1:{actual_port}/",
                                          engine=engine.info()["engine"],
                                          inlineHtml=inline_html))
            engine.start()
            httpd.timeout = .2
            while not stop.is_set() and not stop_flag.exists():
                httpd.handle_request()
    finally:
        engine.close()
        if (read_json(info_path) or {}).get("pid") == os.getpid():
            remove(info_path)
        remove(stop_flag)
