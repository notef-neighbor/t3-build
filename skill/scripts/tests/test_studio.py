"""Studio: HTTP routes, live status, physics proxy and the page itself.

Run with the engine Python:  python tests/test_studio.py

`PageTest` drives a headless Chromium through Node's Playwright and is skipped without them.
`RealEngineTest` needs MuJoCo and `LivePhysicsEngine`, `ScultaTest` the `sculta` program. The boards come from
`test_easyeda`. No test reaches a real EasyEDA bridge. Everything is written to temporary folders.
"""

import base64
import http.client
import json
import math
import os
import queue
import runpy
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
from pathlib import Path
from unittest import mock

import numpy as np
import trimesh

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SCRIPTS), str(SCRIPTS / "tests")]

import test_easyeda as boards  # noqa: E402

from open3dbuilds import __version__, easyeda, pipeline, sculta_bridge, step, studio_server, studio_tools  # noqa: E402
from open3dbuilds.live import Live  # noqa: E402
from open3dbuilds.scene import load as load_scene  # noqa: E402
from open3dbuilds.t3_preview import export_preview, render_html  # noqa: E402

EXAMPLES = SCRIPTS.parent / "assets" / "examples"
GEARS = EXAMPLES / "gears.py"


def box(size, at):
    mesh = trimesh.creation.box(size)
    mesh.apply_translation(at)
    return mesh


def part(key, process="print", **more):
    return {"id": key, "label": key.title(), "process": process, "material": "PLA", "color": "#247572",
            "explode": [0, 0, 30], **more}  # fmt: skip


PARTS = {
    "case": (box((60, 40, 4), (0, 0, 2)), part("case", bed=1)),
    "crank": (
        box((20, 6, 5), (15, 0, 6.5)),
        part("crank", bed=2, motion={"slide": [0, 0, 0], "axis": [0, 0, 1], "pivot": [15, 0, 0], "degrees": 720}),
    ),
    "wheel": (
        box((26, 8, 5), (-15, 0, 6.5)),
        part("wheel", bed=1, motion={"slide": [0, 0, 0], "axis": [0, 0, 1], "pivot": [-15, 0, 0], "degrees": -360}),
    ),
    "pcb": (box((30, 20, 1.6), (0, 0, 14)), part("pcb", "reference")),
    "comp_U1": (box((6, 6, 2), (0, 0, 16)), part("comp_U1", "reference")),
    "port_J1": (box((8, 8, 3), (14, 0, 16)), part("port_J1", "reference")),
    "cut_J1": (box((10, 10, 4), (24, 0, 16)), part("cut_J1", "reference")),
    "hand": (box((9, 9, 9), (0, 40, 5)), part("hand", "reference")),
}


def publish(project, name, parts=None, title="Mock crank", frames=None):
    """A complete version folder without the CAD kernel, moved into place like a real build."""
    parts = parts or PARTS
    staging = project / f"staging-{name}"
    files = staging / "files"
    (files / "parts").mkdir(parents=True)
    infos = []
    for key, (mesh, info) in parts.items():
        mesh.export(str(files / "parts" / f"{key}.stl"))
        x = 60.0 * (len(infos) % 3) + 60
        low = mesh.bounds[0]
        place = np.eye(4)
        place[:3, 3] = [x, 60, -low[2]]
        infos.append({**info, "volume": float(mesh.volume), "placement": place.tolist()})
    lid = parts["case"][0]
    studies = []
    for i, (label, peak) in enumerate((("Strong <b>load</b>", 6.0), ("Middle load", 40.0), ("Weak load", 90.0)), 1):
        faces = len(lid.faces)
        np.savez(files / f"study-{i:02d}.npz", vertices=lid.vertices, faces=lid.faces,
                 disp=np.zeros_like(lid.vertices), stress=np.linspace(0.1, peak, faces))  # fmt: skip
        studies.append({"id": "case", "label": label, "peak": peak, "p95": peak * 0.5, "force": [0, 0, -50],
                        "young": 2300, "poisson": 0.33, "elements": faces, "displacement": 0.1})  # fmt: skip
    driver = {"label": "Crank", "span": 720, "unit": "°", "seconds": 4, "loop": True}
    report = {
        "title": title, "size": [60, 40, 20], "parts": infos, "studies": studies, "driver": driver,
        "machine": {"name": "Test printer"}, "bed": [200, 200, 200],
        "steps": [{"text": "Take the case", "parts": ["case"]}, {"text": "Add the wheel", "parts": ["wheel"]},
                  {"text": "Add the crank", "parts": ["crank"]}, {"text": "Check everything", "parts": []}],
    }  # fmt: skip
    (files / "report.json").write_text(json.dumps(report), "utf-8")
    (files / "make.md").write_text(f"guide of {name}", "utf-8")
    (staging / "kit.zip").write_bytes(b"kit of " + name.encode())
    (project / "versions").mkdir(exist_ok=True)
    staging.rename(project / "versions" / name)


class FakeEngine:
    """Section 1.6 of the contract without MuJoCo: ideal gears, no forces."""

    made = []

    def __init__(self, project):
        self.version = sorted(p.name for p in (Path(project) / "versions").iterdir())[-1]
        self.lock = threading.Lock()
        self.clients, self.commands = set(), []
        self.phase, self.rate, self.seq = 0.0, 0.0, 0
        self.driving = self.paused = self.closed = self.mute = False
        self.tilt, self.grab = 0.0, None
        FakeEngine.made.append(self)

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def info(self):
        return {"available": True, "engine": "MuJoCo 4.2.0", "mode": "mechanism", "freeBase": False, "zShiftMm": 0.0,
                "driver": {"joint": "j_crank_rot", "part": "crank", "type": "hinge", "strokeQ": 720},
                "joints": [], "movable": ["crank", "wheel"], "warnings": [], "scope": SCOPE}  # fmt: skip

    def state(self):
        def turn(degrees, x):
            a = math.radians(degrees)
            pose = [x - x * math.cos(a), -x * math.sin(a), 0.0]
            return {"origin": pose, "quat": [math.cos(a / 2), 0, 0, math.sin(a / 2)]}

        still = {"origin": [0, 0, 0], "quat": [1, 0, 0, 0]}
        q, rate = 720 * self.phase, 720 * self.rate
        self.seq += 1
        return {
            "v": 3, "seq": self.seq, "t": self.seq / 60, "mode": "mechanism", "paused": self.paused,
            "driving": self.driving, "phase": self.phase, "rpm": rate / 6, "torqueNm": 0.00012, "grabN": 0.0,
            "contactN": 0.0, "tilt": 0.0, "gravityTilt": self.tilt,
            "tether": [[0, 0, 0], self.grab] if self.grab else None,
            "poses": {**{k: still for k in PARTS}, "crank": turn(q, 15), "wheel": turn(-q / 2, -15)},
            "joints": {
                "j_wheel_rot": {"part": "wheel", "type": "hinge", "q": -q / 2, "qd": -rate / 2, "unit": "deg", "driver": False},
                "j_crank_rot": {"part": "crank", "type": "hinge", "q": q, "qd": rate, "unit": "deg", "driver": True},
            },
        }  # fmt: skip

    def _run(self):
        while not self.closed:
            time.sleep(1 / 60)
            with self.lock:
                if not self.paused:
                    self.phase += self.rate / 60
                message = json.dumps(self.state())
                for q in () if self.mute else tuple(self.clients):
                    if q.full():
                        q.get_nowait()
                    q.put_nowait(message)

    def close(self):
        self.closed = True

    def command(self, payload):
        self.commands.append(payload)
        kind = payload.get("cmd")
        with self.lock:
            if kind == "flick":
                self.rate = 0.25 * payload.get("dir", 1)
            elif kind == "drive":
                self.driving = payload["value"]
                self.rate = 0.25 if self.driving else 0.0
            elif kind == "reset":
                self.phase = self.rate = 0.0
                self.driving = False
            elif kind == "pause":
                self.paused = payload["value"]
            elif kind == "tilt":
                self.tilt = payload["degrees"]
            elif kind == "grab_start":
                self.grab = payload["world_mm"]
            elif kind == "grab_move":
                self.grab = payload["target_mm"]
            elif kind == "grab_end":
                self.grab = None
            else:
                return 409, {"ok": False, "code": "not_applicable", "error": kind}
        return 200, {"ok": True, "mode": "mechanism"}

    def serve_sse(self, handler):
        handler.send_response(200)
        handler.send_header("Content-Type", "text/event-stream")
        handler.end_headers()
        q = queue.Queue(maxsize=4)
        self.clients.add(q)
        try:
            while not self.closed:
                try:
                    handler.wfile.write(f"data: {q.get(timeout=0.2)}\n\n".encode())
                except queue.Empty:
                    handler.wfile.write(b": keepalive\n\n")
                handler.wfile.flush()
        except OSError:
            pass
        finally:
            self.clients.discard(q)

    def serve_cmd(self, handler):
        raw = handler.rfile.read(int(handler.headers["Content-Length"]))
        code, reply = self.command(json.loads(raw))
        body = json.dumps(reply).encode()
        handler.send_response(code)
        handler.send_header("Content-Type", "application/json")
        handler.send_header("Content-Length", str(len(body)))
        handler.end_headers()
        handler.wfile.write(body)


SLEEVE = {
    **PARTS,
    # On the shaft of the crank, so both turn as one.
    "sleeve": (box((8, 8, 8), (15, 0, 13)), part("sleeve", bed=1, motion=dict(PARTS["crank"][1]["motion"]))),
}
NO_CONTACT = "The parts of a mechanism do not collide here"
SCOPE = {
    "mode": "mechanism", "solver": "MuJoCo 4.2.0", "bodyModel": "rigid",
    "input": {"kind": "rpm", "value": 191, "unit": "rpm", "summary": "Driver held at 191 rpm"},
    "parts": {"moving": ["crank", "sleeve", "wheel"], "fixed": ["case"], "reference": []},
    "contacts": {"evaluated": False, "pairs": [], "excluded": [{"pair": "part × part", "reason": NO_CONTACT}]},
    "evaluatedMetrics": ["peakRpm", "turns"],
    "notEvaluated": {"max_contact_force_N": NO_CONTACT, "contactN": NO_CONTACT, "elasticDeformation": "Bodies are rigid", "gearBacklash": "Ideal ratio"},
    "limitations": ["Rigid bodies only"],
}  # fmt: skip


def coupled(name, parts, ratio, driver):
    return {"name": name, "part": parts[0], "parts": parts, "referenceParts": [], "type": "hinge", "unit": "deg",
            "ratio": ratio, "axis": [0, 0, 1], "pivotMm": [15, 0, 0], "driver": driver, "massG": 4.2, "inertiaUnit": "kg·m²",
            "partContributions": [{"id": p, "massG": 2.1, "inertia": 2.5e-7, "inertiaUnit": "kg·m²"} for p in parts]}  # fmt: skip


COUPLED = {
    "joints": [coupled("j_crank_rot", ["crank", "sleeve"], 1.0, True), coupled("j_wheel_rot", ["wheel"], -0.5, False)],
    "fixedParts": ["case"], "referenceParts": [], "inertiaEff": 9.58e-7, "inertiaEffUnit": "kg·m²",
}  # fmt: skip


def trajectory(revision="v001", **more):
    """A result of another solver. The crank moves and turns, markers go along, everything else stands still."""
    def frame(t, x, degrees, height):
        a = math.radians(degrees) / 2
        return {"t": t, "parts": {"crank": {"origin": [x, 0, 0], "quat": [math.cos(a), 0, 0, math.sin(a)]}},
                "markers": [{"pos": [-20, y, height], "r": 2, "c": "#22d3ee"} for y in (-10, 0, 10)]}  # fmt: skip

    frames = [frame(0, 0, 0, 40), frame(0.5, 10, 90, 30), frame(2, 40, 180, 0)]
    return {"format": "t3build-trajectory-v1", "external": True, "source": "Planar C++ contact solver", "notes": "2D <planar> approximation",
            "units": "mm", "revision": revision, "durationS": 2, "frameCount": 3, "markerCount": 3, "animatedParts": ["crank"],
            "frames": frames, **more}  # fmt: skip


def write_json(project, name, data):
    (project / name).write_text(json.dumps(data), "utf-8")


class ScopeEngine(FakeEngine):
    def info(self):
        return {**super().info(), **COUPLED}


def make_fake(project, kind=FakeEngine):
    engine = kind(project)
    engine.start()
    return engine


def make_scoped(project):
    return make_fake(project, ScopeEngine)


def wait_for(probe, seconds=8.0, what="condition"):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        found = probe()
        if found:
            return found
        time.sleep(0.03)
    raise AssertionError(f"Timed out: {what}")


class StudioCase(unittest.TestCase):
    """A served project in a temporary folder."""

    engine = staticmethod(make_fake)

    def setUp(self):
        FakeEngine.made.clear()
        folder = tempfile.TemporaryDirectory(prefix="o3d_studio_")
        self.addCleanup(folder.cleanup)
        self.project = Path(folder.name).resolve() / "project"
        self.project.mkdir()
        self.prepare()
        self.live = Live(self.project)
        # Somebody may have EasyEDA open on this computer.
        bridge = mock.patch.object(easyeda, "find_bridge", return_value=None)
        bridge.start()
        self.addCleanup(bridge.stop)
        if self.engine:
            patch = mock.patch.object(studio_server, "create_engine", self.engine)
            patch.start()
            self.addCleanup(patch.stop)
        thread = threading.Thread(target=studio_server.serve_studio, args=(self.project,), daemon=True)
        thread.start()
        info = self.live.root / "studio_server.json"
        wait_for(info.exists, 60, "studio start")
        self.port = json.loads(info.read_text())["port"]
        self.url = f"http://127.0.0.1:{self.port}/"

        def stop():
            (self.live.root / "studio_stop").touch()
            thread.join(15)
            self.assertFalse(thread.is_alive(), "studio did not stop")
            self.assertFalse(info.exists(), "studio_server.json was left behind")

        self.addCleanup(stop)

    def prepare(self):
        publish(self.project, "v001")

    def ask(self, method, path, body=None, **headers):
        link = http.client.HTTPConnection("127.0.0.1", self.port, timeout=30)
        try:
            link.request(method, path, body, {k.replace("_", "-"): v for k, v in headers.items()})
            answer = link.getresponse()
            return answer.status, answer.read()
        finally:
            link.close()

    def json(self, method, path, body=None, **headers):
        code, raw = self.ask(method, path, body, **headers)
        return code, json.loads(raw)

    def post(self, path, expect=200, **body):
        code, answer = self.json("POST", path, json.dumps(body), Origin=self.url.rstrip("/"))
        self.assertEqual(code, expect, answer)
        self.assertEqual(answer["ok"], answer["ok"] and expect == 200)
        return answer

    def status(self):
        code, data = self.json("GET", "/live-status")
        self.assertEqual(code, 200)
        return data


class RoutesTest(StudioCase):
    def test_page_and_ping(self):
        code, page = self.ask("GET", "/?tab=try")
        self.assertEqual(code, 200)
        self.assertIn(b'"liveServer":true', page)
        self.assertEqual(self.json("GET", "/ping"), (200, {"app": "open3dbuilds-studio", "title": "Mock crank"}))
        self.assertEqual(self.ask("GET", "/nothing")[0], 404)
        self.assertEqual(self.ask("GET", "/physics/nothing")[0], 404)

    def test_only_local_hosts(self):
        for host in ("evil.example", "127.0.0.1.evil.example", f"evil.example:{self.port}", ""):
            for method, path in (("GET", "/"), ("GET", "/live-status"), ("GET", "/physics/info"), ("POST", "/note")):
                self.assertEqual(self.ask(method, path, "{}" if method == "POST" else None, Host=host)[0], 403, host)
        for host in ("127.0.0.1", f"localhost:{self.port}", f"[::1]:{self.port}"):
            self.assertEqual(self.ask("GET", "/ping", Host=host)[0], 200, host)
        self.assertEqual(FakeEngine.made, [])

    def test_foreign_origin_cannot_post(self):
        note = json.dumps({"part": "case", "text": "Bigger"})
        for origin in ("https://evil.example", "null", f"https://127.0.0.1:{self.port}", "http://127.0.0.1:1",
                       f"http://localhost:{self.port}"):  # fmt: skip
            self.assertEqual(self.ask("POST", "/note", note, Origin=origin)[0], 403, origin)
            self.assertEqual(self.ask("POST", "/physics/cmd", '{"cmd":"flick"}', Origin=origin)[0], 403, origin)
        self.assertEqual(self.live.inbox(), [])
        self.assertEqual(FakeEngine.made, [])
        self.assertEqual(self.ask("POST", "/note", note, Origin=self.url.rstrip("/"))[0], 200)
        self.assertEqual(self.ask("POST", "/note", note)[0], 200)
        self.assertEqual([n["text"] for n in self.live.inbox()], ["Bigger", "Bigger"])

    def test_bad_notes(self):
        for body in ("[1]", "{", "", "x" * (studio_server.MAX_BODY + 1)):
            self.assertEqual(self.ask("POST", "/note", body)[0], 400, body[:9])
        self.assertEqual(self.ask("POST", "/other", "{}")[0], 404)
        self.assertEqual(self.live.inbox(), [])

    def test_downloads_stay_inside_the_version(self):
        versions = self.project / "versions"
        # `startswith` would accept this neighbour of v001.
        (versions / "v0010").mkdir()
        (versions / "v0010" / "secret.txt").write_text("secret")
        (self.project / "private.txt").write_text("secret")
        (versions / "v001" / "link.txt").symlink_to(self.project / "private.txt")
        self.assertEqual(self.ask("GET", "/download/files/make.md"), (200, b"guide of v001"))
        self.assertEqual(self.ask("GET", "/download/kit.zip"), (200, b"kit of v001"))
        for path in ("../v0010/secret.txt", "..%2Fv0010%2Fsecret.txt", "../../private.txt", "/etc/passwd", "//etc/passwd",
                     "link.txt", "files", "", "missing.txt", "%00"):  # fmt: skip
            self.assertEqual(self.ask("GET", "/download/" + path)[0], 404, path)

    def test_newest_version_is_served(self):
        self.assertIn(b'"version":"v001"', self.ask("GET", "/")[1])
        self.assertEqual(self.status()["version"], "v001")
        publish(self.project, "v002", title="Second")
        page = self.ask("GET", "/")[1]
        self.assertIn(b'"version":"v002"', page)
        self.assertIn(b"<title>Second</title>", page)
        self.assertEqual(self.ask("GET", "/download/files/make.md")[1], b"guide of v002")
        self.assertEqual(self.status()["version"], "v002")


class StatusTest(StudioCase):
    IDLE = {"active": False, "kind": None, "label": None, "since": None}

    def test_run_start_and_end(self):
        self.assertEqual(self.status(), {"agent": self.IDLE, "listening": False, "version": "v001", "revision": "v001", "unreadNotes": 0, "replies": []})
        self.live.emit("say", text="Adding the lid")
        self.live.emit("run.start", run="a1", kind="step", by="agent", pid=os.getpid())
        agent = self.status()["agent"]
        self.assertEqual({k: agent[k] for k in ("active", "kind", "label")},
                         {"active": True, "kind": "step", "label": "Adding the lid"})  # fmt: skip
        self.assertAlmostEqual(agent["since"], time.time(), delta=5)
        self.live.emit("run.end", run="a1", ok=True)
        self.assertEqual(self.status()["agent"], self.IDLE)

    def test_label_falls_back_to_the_kind(self):
        self.live.emit("run.start", run="a1", kind="build", pid=os.getpid())
        self.assertEqual(self.status()["agent"]["label"], "build")

    def test_dead_process_is_not_active_although_the_log_is_unchanged(self):
        child = subprocess.Popen([sys.executable, "-c", "input()"], stdin=subprocess.PIPE)
        self.live.emit("run.start", run="a1", kind="step", pid=child.pid)
        self.assertTrue(self.status()["agent"]["active"])
        child.communicate(b"\n")
        self.assertEqual(self.status()["agent"], self.IDLE)

    def test_busy_file(self):
        with self.live.busy("physics"):
            agent = self.status()["agent"]
            self.assertEqual((agent["active"], agent["kind"], agent["label"]), (True, "physics", "physics"))
        self.assertEqual(self.status()["agent"], self.IDLE)

    def test_doing_expires(self):
        self.live.emit("doing", text="Thinking about ribs")
        agent = self.status()["agent"]
        self.assertEqual((agent["active"], agent["kind"], agent["label"]), (True, None, "Thinking about ribs"))
        with mock.patch.object(studio_server, "DOING_SECONDS", 0):
            self.assertEqual(self.status()["agent"], self.IDLE)
        self.live.emit("run.end", run="a1", ok=True)
        self.assertEqual(self.status()["agent"], self.IDLE)

    def test_notes_and_listening(self):
        self.ask("POST", "/note", json.dumps({"text": "Thicker"}))
        self.assertEqual(self.status()["unreadNotes"], 1)
        self.live.collect()
        self.assertEqual(self.status()["unreadNotes"], 0)
        (self.live.root / "listening.json").write_text(json.dumps({"pid": os.getpid(), "until": time.time() + 60}))
        self.assertTrue(self.status()["listening"])
        (self.live.root / "listening.json").write_text(json.dumps({"pid": os.getpid(), "until": time.time() - 1}))
        self.assertFalse(self.status()["listening"])

    def test_log_is_read_only_when_it_changed(self):
        self.status()
        with mock.patch.object(Live, "events", side_effect=AssertionError("log was parsed again")):
            self.status()
            self.status()


class PhysicsTest(StudioCase):
    def stream(self):
        link = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
        self.addCleanup(link.close)
        link.request("GET", "/physics/stream")
        answer = link.getresponse()
        self.assertEqual(answer.status, 200)
        self.assertEqual(answer.getheader("Content-Type"), "text/event-stream")
        return answer

    def message(self, stream):
        while line := stream.readline():
            if line.startswith(b"data: "):
                return json.loads(line[6:])
        return None

    def test_info_stream_and_commands(self):
        self.assertEqual(FakeEngine.made, [])
        code, info = self.json("GET", "/physics/info")
        self.assertEqual((code, info["available"], info["mode"]), (200, True, "mechanism"))
        stream = self.stream()
        self.assertEqual(self.message(stream)["phase"], 0)
        code, reply = self.json("POST", "/physics/cmd", '{"cmd":"flick","dir":1}', Origin=self.url.rstrip("/"))
        self.assertEqual((code, reply), (200, {"ok": True, "mode": "mechanism"}))
        wait_for(lambda: self.message(stream)["phase"] > 0.05, what="motion")
        self.assertEqual(self.json("POST", "/physics/cmd", '{"cmd":"drop"}')[0], 409)
        self.assertEqual(len(FakeEngine.made), 1)

    def test_one_engine_for_simultaneous_requests(self):
        def slow(project):
            time.sleep(0.3)
            return make_fake(project)

        with mock.patch.object(studio_server, "create_engine", slow):
            threads = [threading.Thread(target=self.ask, args=("GET", "/physics/info")) for _ in range(5)]
            for t in threads:
                t.start()
            self.assertEqual(self.ask("GET", "/ping")[0], 200)
            for t in threads:
                t.join()
        self.assertEqual(len(FakeEngine.made), 1)

    def test_new_version_replaces_the_engine(self):
        stream = self.stream()
        self.message(stream)
        old = FakeEngine.made[0]
        publish(self.project, "v002")
        wait_for(lambda: old.closed, what="old engine closed without a request")
        while self.message(stream):
            pass
        self.message(self.stream())
        self.assertEqual([e.version for e in FakeEngine.made], ["v001", "v002"])
        self.assertFalse(FakeEngine.made[1].closed)

    def test_failing_engine(self):
        with mock.patch.object(studio_server, "create_engine", side_effect=ImportError("No module named 'mujoco'")):
            code, info = self.json("GET", "/physics/info")
            self.assertEqual((code, info["available"]), (200, False))
            self.assertIn("mujoco", info["reason"])
            self.assertEqual(self.ask("GET", "/physics/stream")[0], 503)
            self.assertEqual(self.ask("POST", "/physics/cmd", '{"cmd":"flick"}')[0], 503)
            self.assertEqual(self.ask("GET", "/")[0], 200)
        self.assertTrue(self.json("GET", "/physics/info")[1]["available"])


LAMP = """
import cadquery as cq
ANGLE = 28
def build(d):
    def block(x, y, z, at):
        return cq.Workplane("XY", origin=at).box(x, y, z)
    d.title = "Lamp"
    d.part("base", block(40, 40, 10, (0, 0, 5)))
    d.part("arm", block(8, 8, 120, (0, 30, 72)))
    d.drive("Tilt", ANGLE, unit="°")
    d.move("arm", axis=(0, 1, 0), pivot=(0, 30, 12), degrees=ANGLE)
    d.step("Attach the arm", "base", "arm")
"""


class LampEngine(FakeEngine):
    """Reads the angle like the real engine: by running design.py, which fails while the file is broken."""

    def __init__(self, project):
        angle = runpy.run_path(str(project / "design.py"))["ANGLE"]
        (project / "versions").mkdir(exist_ok=True)
        (project / "versions" / "none").mkdir(exist_ok=True)
        super().__init__(project)
        self.angle = angle


def make_lamp(project):
    engine = LampEngine(project)
    engine.start()
    return engine


class RevisionTest(unittest.TestCase):
    def test_sources_name_the_revision_until_there_is_a_version(self):
        with tempfile.TemporaryDirectory() as folder:
            project = Path(folder)
            self.assertEqual(pipeline.revision(project), "live")
            (project / "design.py").write_text("ANGLE = 28")
            st0 = (project / "design.py").stat()
            first = pipeline.revision(project)
            self.assertEqual(first, "live-" + pipeline.fingerprint(project)[:12])
            # Same byte length and identical mtime_ns (coarse Linux filesystems) must still advance revision.
            (project / "design.py").write_text("ANGLE = 52")
            os.utime(project / "design.py", ns=(st0.st_atime_ns, st0.st_mtime_ns))
            second = pipeline.revision(project)
            self.assertNotEqual(second, first)
            (project / "inputs").mkdir()
            (project / "inputs" / "size.txt").write_text("4")
            self.assertEqual(len({first, second, pipeline.revision(project)}), 3)
            # Large inputs (>256 KB) still use the stat cache when untouched.
            (project / "inputs" / "big.step").write_bytes(b"0" * (300 * 1024))
            big_rev = pipeline.revision(project)
            with mock.patch.object(pipeline, "fingerprint", side_effect=AssertionError("read again")):
                self.assertEqual(pipeline.revision(project), big_rev)
            (project / "inputs" / "big.step").unlink()
            # Non-CAD drafts (SPICE netlist / firmware source) must NOT invalidate the CAD revision (R18 #43 P2-1).
            with_input = pipeline.revision(project)
            for draft in ("circuit.cir", "firmware.c", "firmware.rs"):
                (project / "inputs" / draft).write_text("// draft\n")
            self.assertEqual(pipeline.revision(project), with_input)
            # Parameter changes in settings.json MUST advance the CAD revision (R18 #43 P1-1).
            (project / "settings.json").write_text('{"params":{"tilt":52}}')
            with_settings = pipeline.revision(project)
            self.assertNotEqual(with_settings, with_input)
            (project / "settings.json").unlink()
            (project / "inputs" / "size.txt").unlink()
            (project / "design.py").write_text("ANGLE = 28")
            self.assertEqual(pipeline.revision(project), first)
            for name in ("v002", "v010", "v001"):
                publish(project, name)
            self.assertEqual(pipeline.revision(project), "v010")


class LampCase(StudioCase):
    """A project without a version, whose design.py somebody is editing."""

    engine = staticmethod(make_lamp)

    def prepare(self):
        self.edit()

    def edit(self, angle=28, end=""):
        fresh = self.project / "design.tmp"
        fresh.write_text(LAMP.replace("ANGLE = 28", f"ANGLE = {angle}") + end, "utf-8")
        fresh.replace(self.project / "design.py")
        return pipeline.revision(self.project)

    def info(self):
        code, info = self.json("GET", "/physics/info")
        self.assertEqual((code, info["available"]), (200, True), info)
        return info


class LivePhysicsRevisionTest(LampCase):
    def stream(self, query=""):
        link = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
        self.addCleanup(link.close)
        link.request("GET", "/physics/stream" + query)
        return link.getresponse()

    def event(self, stream):
        """The next `info` event, or None at the end of the stream."""
        while line := stream.readline():
            if line == b"event: info\n":
                return json.loads(stream.readline()[6:])
        return None

    def page_revision(self):
        html = self.ask("GET", "/")[1].decode()
        return json.loads(html.split('<script id="scene-data" type="application/json">')[1].split("</script>")[0])["revision"]

    def test_everybody_names_the_same_revision(self):
        seen = lambda: [self.page_revision(), self.status()["revision"], self.info()["revision"],
                        studio_server.Pages(self.project)._key()[0], studio_server.Physics(self.project)._version_key()]  # fmt: skip
        first = pipeline.revision(self.project)
        self.assertEqual(seen(), [first] * 5)
        self.assertEqual(self.status()["version"], "live")
        second = self.edit(52)
        self.assertNotEqual(first, second)
        self.assertEqual(seen(), [second] * 5)
        publish(self.project, "v001")
        self.assertEqual(seen(), ["v001"] * 5)
        self.assertEqual(self.status()["version"], "v001")

    def test_broken_edit_keeps_the_engine(self):
        first = self.info()
        self.assertEqual((first["stale"], first["staleReason"]), (False, None))
        stream = self.stream("?revision=" + first["revision"])
        old = FakeEngine.made[0]
        with mock.patch.object(studio_server, "create_engine", side_effect=make_lamp) as created:
            broken = self.edit(52, "def oops(:\n")
            told = self.event(stream)
            self.assertEqual((told["stale"], told["revision"]), (True, first["revision"]))
            self.assertIn("SyntaxError", told["staleReason"])
            for _ in range(5):
                info = self.info()
                self.assertEqual((info["stale"], info["revision"]), (True, first["revision"]))
                self.assertIn("SyntaxError", info["staleReason"])
                self.assertEqual(self.ask("POST", "/physics/cmd", '{"cmd":"flick","dir":1}')[0], 200)
                time.sleep(0.1)
            again = self.stream()
            self.assertEqual((again.status, self.event(again)["stale"]), (200, True))
            self.assertEqual(self.status()["revision"], broken)
            self.assertEqual(self.ask("GET", "/")[0], 200)
            self.assertEqual(created.call_count, 1, "a broken revision is tried once")
            self.assertFalse(old.closed)

            self.edit(52, "raise SystemExit(3)\n")
            self.assertIn("SystemExit", self.event(stream)["staleReason"])
            self.assertEqual(created.call_count, 2)

            fixed = self.edit(52)
            info = self.info()
            self.assertEqual((info["stale"], info["staleReason"], info["revision"]), (False, None, fixed))
        self.assertEqual([e.angle for e in FakeEngine.made], [28, 52])
        wait_for(lambda: old.closed, what="old engine closed")
        while stream.readline():
            pass
        self.assertEqual(self.stream("?revision=" + first["revision"]).status, 409)
        self.assertEqual(self.stream("?revision=" + fixed).status, 200)

    def test_edit_that_is_taken_back_needs_no_new_engine(self):
        first = self.info()
        stream = self.stream()
        self.edit(28, "def oops(:\n")
        self.assertTrue(self.event(stream)["stale"])
        self.edit(28)
        self.assertEqual(self.event(stream), {"revision": first["revision"], "stale": False, "staleReason": None})
        self.assertEqual(len(FakeEngine.made), 1)

    def test_engine_of_a_design_that_changed_meanwhile_is_not_used(self):
        def slow(project):
            engine = make_lamp(project)
            if len(FakeEngine.made) == 1:
                self.edit(52)
            return engine

        with mock.patch.object(studio_server, "create_engine", slow):
            info = self.info()
        self.assertEqual(info["revision"], pipeline.revision(self.project))
        self.assertEqual([(e.angle, e.closed) for e in FakeEngine.made], [(28, True), (52, False)])

    def test_running_engine_answers_while_the_next_one_is_built(self):
        self.info()
        watching = self.stream()
        go = threading.Event()
        self.addCleanup(go.set)
        with mock.patch.object(studio_server, "create_engine", side_effect=lambda project: go.wait(20) and make_lamp(project)) as created:
            self.edit(52)
            wait_for(lambda: created.called, what="new engine")
            began = time.monotonic()
            self.assertEqual(self.ask("POST", "/physics/cmd", '{"cmd":"flick","dir":1}')[0], 200)
            self.assertLess(time.monotonic() - began, 1)
            self.assertFalse(FakeEngine.made[0].closed)
            go.set()
            wait_for(lambda: FakeEngine.made[0].closed, what="swap")
        watching.close()


class MissingModuleTest(StudioCase):
    engine = None

    def test_studio_without_live_physics(self):
        with mock.patch.dict(sys.modules, {"open3dbuilds.live_physics": None}):
            code, info = self.json("GET", "/physics/info")
        self.assertEqual((code, info["available"]), (200, False))
        self.assertIn("live_physics", info["reason"])


def build(project):
    """A real version, with the CAD kernel."""
    subprocess.run([sys.executable, str(SCRIPTS / "engine.py"), "build", str(project)], check=True,
                   capture_output=True, timeout=300)  # fmt: skip


BOARD_CASE = """
import cadquery as cq
def build(d):
    def block(x, y, z, at):
        return cq.Workplane("XY", origin=at).box(x, y, z)
    d.part("shell_bottom", block(40, 30, 4, (0, 0, 2)))
    d.part("pcb", block(30, 20, 1.6, (0, 0, 9)), process="reference")
    d.part("cut_J1", block(4, 8, 4, (20, 0, 9)), process="reference")
"""


def uploaded(file, **more):
    return {"filename": file.name, "content_b64": base64.b64encode(file.read_bytes()).decode(), **more}


def names(project):
    """Every version that was published."""
    return sorted(p.name for p in (project / "versions").glob("v*"))


TOOL_POSTS = [
    "/easyeda/start-bridge", "/easyeda/pull", "/easyeda/import", "/easyeda/update-heights", "/easyeda/enclosure",
    "/easyeda/export-outline", "/sculta/eval", "/sculta/render", "/sculta/draw", "/sculta/convert",
    "/circuit/simulate", "/circuit/from-pcb", "/circuit/netlist", "/circuit/gadget", "/pcb/generate",
    "/firmware/flash", "/firmware/step", "/tool/build",
]  # fmt: skip


class ToolRoutesTest(StudioCase):
    """What holds for every route of the PCB and Sculta tabs. Nothing is built here."""

    def test_foreign_requests_change_nothing(self):
        self.assertEqual(sorted(TOOL_POSTS), sorted(studio_tools.Tools(self.project, self.live).actions))
        with mock.patch.object(studio_tools.Tools, "run", side_effect=AssertionError("a foreign request ran")):
            for path in TOOL_POSTS:
                for origin in ("https://evil.example", "null", "http://127.0.0.1:1", f"http://localhost:{self.port}"):
                    self.assertEqual(self.ask("POST", path, "{}", Origin=origin)[0], 403, (path, origin))
                self.assertEqual(self.ask("POST", path, "{}", Host="evil.example")[0], 403, path)
        for path in ("/easyeda/status", "/sculta/status", "/artifact/blueprint.svg"):
            self.assertEqual(self.ask("GET", path, Host="evil.example")[0], 403, path)

    def test_bad_requests(self):
        for path in TOOL_POSTS:
            for body in ("[1]", "{", ""):
                self.assertEqual(self.ask("POST", path, body)[0], 400, (path, body))
        for path, body in (
            ("/easyeda/import", {}),
            ("/easyeda/import", {"filename": "a.json", "content_b64": "%%%"}),
            ("/easyeda/import", {"filename": "a.json", "content_b64": ""}),
            ("/easyeda/update-heights", {"heights": []}),
            ("/easyeda/export-outline", {"push": "yes"}),
            ("/easyeda/pull", {"window": 5}),
            ("/sculta/eval", {"code": "  "}),
            ("/sculta/eval", {"code": "x", "scale": True}),
            ("/sculta/convert", {"formats": "obj"}),
        ):
            answer = self.post(path, 400, **body)
            self.assertTrue(answer["error"], path)
        self.assertEqual(self.ask("GET", "/sculta/eval")[0], 404)
        self.assertEqual(self.ask("POST", "/sculta/status", "{}")[0], 404)
        self.assertFalse((self.project / "inputs").exists())

    def test_upload_limit(self):
        def upload(size):
            content = base64.b64encode(bytes(size)).decode()
            return self.ask("POST", "/easyeda/import", json.dumps({"filename": "a.epro", "content_b64": content}))

        with mock.patch.object(easyeda, "import_pcb", side_effect=ValueError("read")) as read:
            self.assertEqual(upload(studio_tools.MAX_UPLOAD)[0], 422)
            self.assertEqual(read.call_count, 1)
            self.assertEqual(upload(studio_tools.MAX_UPLOAD + 1)[0], 413)
            self.assertEqual(upload(studio_tools.MAX_UPLOAD + 2**20)[0], 413)
            self.assertEqual(read.call_count, 1)

    def test_upload_name_is_only_a_name(self):
        seen = []

        def read(project, file, **_):
            seen.append(file)
            raise ValueError("enough")

        with mock.patch.object(easyeda, "import_pcb", read):
            for given in ("../../evil.json", "C:\\boards\\evil.json", "/etc/evil.json", "a\0/evil.json", "..", "", "x" * 400 + ".json"):
                self.post("/easyeda/import", 422, filename=given, content_b64="e30=")
        self.assertEqual([f.name for f in seen[:4]], ["evil.json"] * 4)
        self.assertEqual([f.name for f in seen[4:6]], ["board", "board"])
        self.assertTrue(seen[6].name.endswith("x.json") and len(seen[6].name) <= 80)
        self.assertEqual(len({f.parent for f in seen}), 7)
        self.assertFalse(any(f.exists() or f.is_relative_to(self.project) for f in seen))

    def test_artifacts_are_a_short_list(self):
        (self.project / "design.py").write_text("secret")
        (self.project / "exports" / "deep").mkdir(parents=True)
        (self.project / "easyeda").mkdir()
        (self.project / "exports" / "model a.obj").write_text("obj")
        (self.project / "exports" / "deep" / "part.bin").write_text("bin")
        (self.project / "exports" / ".hidden").write_text("secret")
        (self.project / "exports" / "link.txt").symlink_to(self.project / "design.py")
        (self.project / "easyeda" / "out").symlink_to(self.project / ".live")
        (self.project / "blueprint.svg").write_text("<svg/>")
        (self.project / "sculta_quad.png").symlink_to(self.project / "design.py")
        self.assertEqual(self.ask("GET", "/artifact/exports/model%20a.obj?t=1"), (200, b"obj"))
        self.assertEqual(self.ask("GET", "/artifact/exports/deep/part.bin")[0], 200)
        self.assertEqual(self.ask("GET", "/artifact/blueprint.svg"), (200, b"<svg/>"))
        for path in (
            "../design.py", "design.py", "exports/../design.py", "exports/..%2Fdesign.py", "exports%2F..%2Fdesign.py", "%2e%2e/design.py",
            ".live/events.jsonl", "exports/../.live/events.jsonl", "easyeda/../.live/studio_server.json", "easyeda/out/events.jsonl",
            "easyeda/%2e%2e/%2e%2e/etc/passwd", "/etc/passwd", "//etc/passwd", "exports//etc/passwd", "exports/link.txt", "exports/.hidden",
            "exports", "exports/", "exports/deep", "versions/v001/kit.zip", "sculta_quad.png", "pcb_spec.json", "", "exports/%00", "exports/a%5C..%5Cb",
        ):  # fmt: skip
            self.assertEqual(self.ask("GET", "/artifact/" + path)[0], 404, path)
        link = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
        self.addCleanup(link.close)
        link.request("GET", "/artifact/blueprint.svg")
        answer = link.getresponse()
        self.assertEqual(answer.getheader("Content-Type"), "image/svg+xml")
        self.assertTrue(answer.getheader("Content-Security-Policy").startswith("sandbox;"))

    def test_one_action_at_a_time(self):
        inside, go = threading.Event(), threading.Event()
        self.addCleanup(go.set)

        def slow(project, **_):
            inside.set()
            go.wait(10)
            return {"ok": True, "files": {}}

        with mock.patch.object(sculta_bridge, "convert_model", slow), mock.patch.object(studio_tools, "PATIENCE", 0.1):
            thread = threading.Thread(target=self.post, args=("/sculta/convert",), kwargs={"formats": ["obj"]})
            thread.start()
            self.assertTrue(inside.wait(5))
            self.assertEqual(self.post("/sculta/draw", 409)["code"], "busy")
            self.assertEqual(self.ask("GET", "/ping")[0], 200)
            go.set()
            thread.join()

    def test_bridge_and_pull(self):
        code, state = self.json("GET", "/easyeda/status")
        self.assertEqual((code, state["state"], state["spec"], state["outputs"]), (200, "offline", None, []))
        with mock.patch.object(easyeda, "start_bridge", return_value={"port": 1}) as start:
            self.assertEqual(self.post("/easyeda/start-bridge")["state"], "offline")
            start.assert_called_once_with()
        with mock.patch.object(easyeda, "start_bridge", side_effect=ValueError("The bridge needs Node.js")):
            self.assertIn("Node", self.post("/easyeda/start-bridge", 422)["error"])
        with mock.patch.object(easyeda, "start_bridge", side_effect=AssertionError("started unasked")):
            answer = self.post("/easyeda/pull", build=True, enclosure=True)
        self.assertEqual((answer["ok"], answer["state"], "built" in answer), (False, "offline", False))
        self.assertEqual(names(self.project), ["v001"])

    def test_missing_sculta(self):
        with mock.patch.object(sculta_bridge, "find_sculta", return_value=None):
            self.assertFalse(self.json("GET", "/sculta/status")[1]["available"])
            self.assertIn("not installed", self.post("/sculta/eval", 422, code="a")["error"])
            self.assertIn(b'"sculta":{"available":false', self.ask("GET", "/")[1])


class BoardTest(StudioCase):
    """A board from upload to published case, with the real CAD kernel."""

    def prepare(self):
        (self.project / "design.py").write_text(BOARD_CASE)
        self.boards = self.project.parent / "boards"
        self.boards.mkdir()

    def spec(self, folder=""):
        return json.loads((self.project / folder / "pcb_spec.json").read_text("utf-8"))

    def page_data(self):
        page = self.ask("GET", "/")[1].decode()
        return json.loads(page.split('<script id="scene-data" type="application/json">')[1].split("</script>")[0])

    def test_board_to_case(self):
        self.assertIsNone(self.page_data()["pcbSpec"])
        # A design of its own is not replaced without being asked.
        answer = self.post("/easyeda/import", **uploaded(boards.kicad(self.boards), enclosure=True, build=True))
        self.assertEqual((answer["needsForce"], answer["built"]), (True, None))
        self.assertEqual((self.project / "design.py").read_text(), BOARD_CASE)
        self.assertEqual(answer["counts"], {"holes": 2, "components": 2, "connectors": 1})
        summary = self.page_data()["pcbSpec"]
        self.assertEqual(summary, self.json("GET", "/easyeda/status")[1]["spec"])
        self.assertEqual((summary["size"], summary["holes"], summary["used"]), ([60, 40], 2, False))
        self.assertEqual(summary["connectors"], [{"ref": "J1", "kind": "usb_c", "side": "+x"}])
        self.assertEqual([c["ref"] for c in summary["components"]], ["J1", "R1"])
        self.assertNotIn("outline", json.dumps(summary))
        refused = self.post("/easyeda/enclosure", build=True)
        self.assertEqual((refused["ok"], refused["needsForce"]), (False, True))
        self.assertEqual(names(self.project), [])

        made = self.post("/easyeda/enclosure", lid="snap", force=True, build=True)
        self.assertEqual((made["built"], made["lid"]), ("v001", "snap"))
        self.assertEqual(Path(made["backup"]).read_text(), BOARD_CASE)
        data = self.page_data()
        ids = [p["id"] for p in data["parts"]]
        self.assertEqual(data["version"], "v001")
        self.assertLessEqual({"shell_bottom", "shell_top", "pcb", "port_J1", "comp_R1", "cut_J1"}, set(ids), ids)
        self.assertTrue(data["pcbSpec"]["used"])
        # The person did this, so nobody follows the agent.
        self.assertFalse(self.status()["agent"]["active"])
        runs = list(self.live.events("run.start", "run.end"))
        self.assertEqual([(r["type"], r.get("by"), r.get("ok")) for r in runs], [("run.start", "user", None), ("run.end", None, True)])

        self.assertTrue(self.json("GET", "/physics/info")[1]["available"])
        engine = FakeEngine.made[-1]
        plug = self.spec()["connectors"][0]
        tall = self.post("/easyeda/update-heights", heights={"J1": 7.5, "R1": 0.6}, rebuild=True)
        self.assertEqual((tall["built"], tall["updated"]), ("v002", ["J1", "R1"]))
        self.assertTrue(engine.closed, "the engine of v001 is gone when the answer arrives")
        self.assertEqual(self.spec(), self.spec("inputs"))
        parts = {p["ref"]: p for p in self.spec()["components"]}
        self.assertEqual([(parts[r]["height"], parts[r]["heightSource"]) for r in ("J1", "R1")], [(7.5, "user"), (0.6, "user")])
        # The opening of the plug follows the height, as it does in an import.
        self.assertGreater(self.spec()["connectors"][0]["zCenter"], plug["zCenter"] + 1)
        self.assertGreater(self.page_data()["size"][2], data["size"][2] + 2)

        # A new file changes the case that already reads the board, without replacing design.py.
        design = (self.project / "design.py").read_text() + "\n# mine\n"
        (self.project / "design.py").write_text(design)
        again = self.post("/easyeda/import", **uploaded(boards.std(self.boards), enclosure=True, build=True, thickness=1.0))
        self.assertEqual((again["built"], again["board"]["thickness"]), ("v003", 1.0))
        self.assertEqual((self.project / "design.py").read_text(), design)
        self.assertEqual({p["ref"]: p["height"] for p in self.spec()["components"]}["J1"], 7.5)

    def test_generated_design_is_replaced_unasked(self):
        (self.project / "design.py").write_text(sculta_bridge.DESIGN)
        answer = self.post("/easyeda/import", **uploaded(boards.kicad(self.boards), enclosure=True, build=True))
        self.assertEqual(answer["built"], "v001")
        self.assertEqual(self.post("/easyeda/enclosure", lid="snap")["lid"], "snap")

    def test_heights_are_checked_before_anything_is_written(self):
        self.post("/easyeda/update-heights", 422, heights={"J1": 3})
        self.post("/easyeda/import", **uploaded(boards.kicad(self.boards)))
        before = self.spec()
        for heights, code in (({"J1": 4, "X9": 3}, 422), ({"J1": -1}, 422), ({"J1": "4"}, 400), ({"J1": None}, 400), ({"J1": 9999}, 422)):
            self.post("/easyeda/update-heights", code, heights=heights)
        self.assertEqual(self.spec(), before)
        # Values that a person wrote into the file are not derived from the height any more.
        for folder in ("", "inputs"):
            changed = self.spec(folder)
            changed["connectors"][0]["zCenter"] = 9.0
            (self.project / folder / "pcb_spec.json").write_text(json.dumps(changed))
        answer = self.post("/easyeda/update-heights", heights={"J1": 4})
        self.assertNotIn("built", answer)
        self.assertEqual(self.spec()["connectors"][0]["zCenter"], 9.0)

    def test_failed_build_keeps_the_board(self):
        (self.project / "design.py").write_text("raise SystemExit('half edited')")
        answer = self.post("/easyeda/import", 422, **uploaded(boards.kicad(self.boards), build=True))
        self.assertEqual((answer["stage"], answer["built"]), ("build", None))
        self.assertIn("half edited", answer["error"])
        self.assertTrue((self.project / "pcb_spec.json").is_file())
        self.assertFalse(list(self.live.events("run.end"))[-1]["ok"])
        self.assertEqual(self.ask("GET", "/")[0], 200)

    def test_pull_builds_like_an_import(self):
        def pulled(project, *, window, scaffold):
            self.assertEqual((window, scaffold), ("w1", True))
            return easyeda._with_enclosure(project, easyeda.import_pcb(project, boards.kicad(self.boards)))

        (self.project / "design.py").unlink()
        with mock.patch.object(easyeda, "pull", pulled):
            answer = self.post("/easyeda/pull", window="w1", enclosure=True, build=True)
        self.assertEqual(answer["built"], "v001")

    def test_outline_export(self):
        self.post("/easyeda/export-outline", 422, part="nothing")
        (self.project / "design.py").unlink()
        self.post("/easyeda/import", **uploaded(boards.kicad(self.boards)))
        with mock.patch.object(easyeda, "_window", side_effect=AssertionError("asked for the open board")):
            answer = self.post("/easyeda/export-outline")
        self.assertEqual((answer["pushed"], answer["size"]), (False, [60, 40]))
        self.assertEqual(answer["urls"], {
            "dxf": "/artifact/easyeda/board_outline.dxf", "json": "/artifact/easyeda/easyeda_outline.json",
            "script": "/artifact/easyeda/easyeda_push.js"})  # fmt: skip
        for key, url in answer["urls"].items():
            self.assertEqual(self.ask("GET", url), (200, Path(answer["files"][key]).read_bytes()))
        self.assertEqual(json.loads(self.ask("GET", answer["urls"]["json"])[1])["unit"], "mil")
        self.assertEqual(len(self.json("GET", "/easyeda/status")[1]["outputs"]), 3)
        self.post("/easyeda/export-outline", 422, replace=True)
        asked = self.post("/easyeda/export-outline", push=True)
        self.assertEqual((asked["ok"], asked["pushed"], asked["state"]), (False, False, "offline"))


SCRIPT = """units("mm")
plate = box(40, 30, 4, z0=0) | cut(cyl(3, 10), at=[(12, 8, 2), (-12, -8, 2)])
post = cyl(4, 12, z0=0, at=(40, 0, 0))
"""


@unittest.skipUnless(sculta_bridge.find_sculta(), "sculta is not installed")
class ScultaTest(StudioCase):
    def prepare(self):
        (self.project / "design.py").write_text(BOARD_CASE)

    def test_script_to_files(self):
        inputs = self.project / "inputs"
        state = self.json("GET", "/sculta/status")[1]
        self.assertEqual((state["available"], state["version"], state["code"], state["outputs"]), (True, "0.6.0", None, []))
        self.assertIn("No built version", self.post("/sculta/render", 422)["error"])

        # A mistake does not lose the script and touches nothing else.
        self.assertIn("sculta eval failed", self.post("/sculta/eval", 422, code="plate = bx(1)")["error"])
        self.assertEqual((inputs / "sculta_source.sculta").read_text(), "plate = bx(1)")
        self.assertFalse((inputs / "sculta_model.json").exists())

        asked = self.post("/sculta/eval", code=SCRIPT)
        self.assertEqual((asked["needsForce"], asked["built"]), (True, None))
        self.assertEqual((self.project / "design.py").read_text(), BOARD_CASE)
        made = self.post("/sculta/eval", code=SCRIPT, title="Plate", scale=2, force=True)
        self.assertEqual((made["built"], made["sizeMm"]), ("v001", [128, 60, 24]))
        self.assertEqual(Path(made["backup"]).read_text(), BOARD_CASE)
        self.assertEqual((inputs / "sculta_source.sculta").read_text(), SCRIPT)
        page = self.ask("GET", "/")[1].decode()
        data = json.loads(page.split('<script id="scene-data" type="application/json">')[1].split("</script>")[0])
        self.assertEqual([p["id"] for p in data["parts"]], ["plate", "post"])
        self.assertEqual((data["title"], data["sculta"]), ("Plate", {"available": True, "code": SCRIPT, "scale": 2}))

        self.assertTrue(self.json("GET", "/physics/info")[1]["available"])
        engine = FakeEngine.made[-1]
        self.assertEqual(self.post("/sculta/eval", code=SCRIPT, build=False).get("built"), None)
        self.assertFalse(engine.closed)
        second = self.post("/sculta/eval", code=SCRIPT)
        self.assertEqual((second["built"], second["design"]), ("v002", "kept"))
        self.assertTrue(engine.closed)
        self.assertEqual(json.loads((inputs / "sculta_model.json").read_text())["title"], "Plate")

        shot = self.post("/sculta/render", size=256, view="quad")
        self.assertEqual((shot["url"], shot["version"]), ("/artifact/sculta_quad.png", "v002"))
        self.assertEqual(self.ask("GET", shot["url"])[1][:8], b"\x89PNG\r\n\x1a\n")
        for size, view in ((9, "quad"), (256, "under")):
            self.post("/sculta/render", 422, size=size, view=view)
        drawing = self.post("/sculta/draw", part="plate")
        self.assertEqual((drawing["url"], drawing["part"]), ("/artifact/blueprint.svg", "plate"))
        self.assertIn(b"<svg", self.ask("GET", drawing["url"])[1])
        self.assertIn("Unknown part", self.post("/sculta/draw", 422, part="nothing")["error"])

        formats = ["usdz", "obj", "stl", "3mf", "step", "dxf", "ply", "vox"]
        files = self.post("/sculta/convert", formats=formats)
        self.assertEqual(sorted(files["files"]), sorted(formats))
        for fmt in formats:
            self.assertEqual(files["files"][fmt]["url"], f"/artifact/exports/model.{fmt}")
            code, content = self.ask("GET", files["files"][fmt]["url"])
            self.assertEqual((code, len(content) > 100), (200, True), fmt)
        self.assertEqual(self.ask("GET", "/artifact/exports/model.usdz")[1][:4], b"PK\x03\x04")
        self.assertIn(b"\nv ", self.ask("GET", "/artifact/exports/model.obj")[1])
        self.assertLessEqual({f"exports/model.{f}" for f in formats}, {f["name"] for f in files["links"]})
        self.post("/sculta/convert", 422, formats=["exe"])

        found = {f["name"]: f["stale"] for f in self.json("GET", "/sculta/status")[1]["outputs"]}
        self.assertLessEqual({"sculta_quad.png", "blueprint.svg", "sculta_preview.png", "exports/model.usdz"}, set(found))
        self.assertFalse(any(found.values()), found)
        self.post("/sculta/eval", code=SCRIPT)
        found = {f["name"]: f["stale"] for f in self.json("GET", "/sculta/status")[1]["outputs"]}
        self.assertEqual((found["sculta_quad.png"], found["sculta_preview.png"]), (True, False))

    def test_newest_script_is_shown(self):
        self.post("/sculta/eval", code=SCRIPT, build=False)
        sculta_bridge.eval_to_project(self.project, code=SCRIPT + "# from the agent\n")
        self.assertTrue(self.json("GET", "/sculta/status")[1]["code"].endswith("# from the agent\n"))


class RenderTest(unittest.TestCase):
    def test_references_of_a_real_build(self):
        # A build leaves references out of model.glb and of parts/.
        with tempfile.TemporaryDirectory(prefix="o3d_studio_") as folder:
            project = Path(folder)
            (project / "design.py").write_text(BOARD_CASE)
            build(project)
            # The published version counts, not a design.py that somebody is working on.
            (project / "design.py").write_text("raise SystemExit('half edited')")
            _, data = render_html(project)
        found = {p["id"]: p for p in data["parts"]}
        self.assertEqual(list(found), ["shell_bottom", "pcb", "cut_J1"])
        np.testing.assert_allclose(found["pcb"]["bounds"], [[-15, -10, 8.2], [15, 10, 9.8]], atol=0.01)
        np.testing.assert_allclose(found["shell_bottom"]["bounds"], [[-20, -15, 0], [20, 15, 4]], atol=0.01)

    def test_page_carries_only_what_is_read_from_it(self):
        with tempfile.TemporaryDirectory(prefix="o3d_studio_") as folder:
            project = Path(folder)
            (project / "design.py").write_text(BOARD_CASE)
            build(project)
            raw = (project / "index.html").read_text("utf-8").split('<script id="project" type="application/json">')[1]
            data = json.loads(raw.split("</script>")[0])
            self.assertEqual(sorted(data), ["report"])
            self.assertEqual(pipeline.verify(project)["verified"], "v001")

    def test_build_errors_are_said_once(self):
        apart = BOARD_CASE.split("    d.part(\"pcb\"")[0]
        clash = apart + '    d.part("lid", block(10, 10, 4, (0, 0, 4)))\n'
        for code, message in (
            ("def make(d):\n    pass\n", "ValueError: design.py needs a function build(d)"),
            (clash, "ValueError: Interference: shell_bottom × lid, volume 200 mm³"),
        ):
            with self.subTest(message), tempfile.TemporaryDirectory(prefix="o3d_studio_") as folder:
                (Path(folder) / "design.py").write_text(code)
                with self.assertRaises(subprocess.CalledProcessError) as failed:
                    build(Path(folder))
                self.assertEqual(failed.exception.stderr.decode("utf-8").strip().splitlines()[-1], message)

    def test_inline_page(self):
        with tempfile.TemporaryDirectory(prefix="o3d_studio_") as folder:
            project = Path(folder)
            publish(project, "v001")
            physics = {"stable": True, "mode": "drop", "frames": [{"t": 0}] * 500}
            (project / "try_physics.json").write_text(json.dumps(physics))
            result = export_preview(project)
            page = Path(result["html"]).read_text("utf-8")
            _, data = render_html(project)
        self.assertEqual(data["physics"], {"stable": True, "mode": "drop"})
        self.assertEqual(data["t3BuildVersion"], __version__)
        self.assertTrue(result["hasPhysics"])
        self.assertIn('"liveServer":false', page)
        self.assertNotRegex(page, r"<(script|img|link|iframe)[^>]+(src|href)=(?!\"data:)")
        self.assertNotRegex(page, r"https?://|@import|url\(")

    def test_page_knows_scope_and_coupled_parts(self):
        with tempfile.TemporaryDirectory(prefix="o3d_studio_") as folder:
            project = Path(folder)
            publish(project, "v001", SLEEVE)
            trial = {"probes": 3}
            run = {"mode": "mechanism", "scope": SCOPE, "mechanism": COUPLED, "contactTrial": trial, "frames": [{"t": 0}]}
            (project / "try_physics.json").write_text(json.dumps(run))
            page, data = render_html(project)
        self.assertEqual(data["physics"], {k: v for k, v in run.items() if k != "frames"})
        embedded = page.split('<script id="scene-data" type="application/json">')[1].split("</script>")[0]
        links = json.loads(embedded)["mechanismLinks"]
        self.assertEqual({j["name"]: j["parts"] for j in links["joints"]},
                         {"j_crank_rot": ["crank", "sleeve"], "j_wheel_rot": ["wheel"]})  # fmt: skip
        self.assertEqual(links["fixedParts"], ["case"])

    def test_results_of_another_revision_are_marked(self):
        with tempfile.TemporaryDirectory(prefix="o3d_studio_") as folder:
            project = Path(folder)
            publish(project, "v001")
            _, data = render_html(project)
            self.assertEqual((data["externalTrajectory"], data["physicsStale"], data["externalTrajectoryStale"]), (None, False, False))
            # Results of older releases name no revision.
            for revision, stale in (("v001", False), ("v000", True), (None, False)):
                with self.subTest(revision):
                    write_json(project, "try_physics.json", {"mode": "mechanism", **({"revision": revision} if revision else {})})
                    write_json(project, "external_trajectory.json", trajectory(revision))
                    _, data = render_html(project)
                    self.assertEqual((data["physicsStale"], data["externalTrajectoryStale"]), (stale, stale))
                    self.assertEqual(data["externalTrajectory"]["frames"], trajectory()["frames"])

    def test_edit_after_a_build_makes_its_results_old(self):
        with tempfile.TemporaryDirectory(prefix="o3d_studio_") as folder:
            project = Path(folder)
            (project / "design.py").write_text(BOARD_CASE)
            build(project)
            write_json(project, "try_physics.json", {"mode": "drop", "revision": "v001"})
            self.assertFalse(render_html(project, force_source=True)[1]["physicsStale"])
            (project / "design.py").write_text(BOARD_CASE + "\n# edited\n")
            self.assertTrue(render_html(project, force_source=True)[1]["physicsStale"])
            self.assertFalse(render_html(project)[1]["physicsStale"], "the published version itself did not change")

    def test_page_opens_without_a_joint_list(self):
        with tempfile.TemporaryDirectory(prefix="o3d_studio_") as folder:
            project = Path(folder)
            old = {**PARTS, "crank": (PARTS["crank"][0], part("crank", bed=2, motion={"degrees": 720}))}
            publish(project, "v001", old)
            _, data = render_html(project)
        self.assertEqual(data["mechanismLinks"]["joints"], [])
        self.assertEqual(len(data["parts"]), len(PARTS))


# The page in a real browser --------------------------------------------------------------------

DRIVER = r"""
const { chromium } = require('playwright');
const lines = require('readline').createInterface({ input: process.stdin });
(async () => {
  const glArgs = process.platform === 'darwin'
    ? ['--use-gl=angle', '--use-angle=metal']
    : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'];
  const browser = await chromium.launch({ args: glArgs });
  const page = await browser.newPage({ viewport: { width: 1100, height: 720 } });
  let requests = [], errors = [], logged = [], finger = null;
  page.on('console', m => { if (m.type() === 'error') logged.push(m.text()); });
  page.on('request', r => requests.push(r.method() + ' ' + r.url()));
  page.on('pageerror', e => errors.push(String(e)));
  const act = {
    goto: a => page.goto(a.url, { waitUntil: 'load' }).then(() => null),
    eval: a => page.evaluate(a.js),
    wait: a => page.waitForFunction(a.js, null, { timeout: a.ms, polling: 50 }).then(() => true),
    mouse: async a => { await page.mouse[a.do](...a.args); },
    hover: a => page.hover(a.sel), click: a => page.click(a.sel), press: a => page.keyboard.press(a.key),
    focus: a => page.focus(a.sel), size: a => page.setViewportSize(a), media: a => page.emulateMedia(a.media),
    touch: async a => {
      finger ??= await page.context().newCDPSession(page);
      await finger.send('Input.dispatchTouchEvent', { type: a.type, touchPoints: a.points.map(([x, y], id) => ({ x, y, id })) });
    },
    shot: a => page.screenshot({ path: a.path }).then(() => null),
    files: a => page.setInputFiles(a.sel, a.paths), fill: a => page.fill(a.sel, a.text),
    requests: () => requests, errors: () => errors, logged: () => logged, clear: () => { requests = []; errors = []; logged = []; },
  };
  console.log(JSON.stringify({ ok: true }));
  for await (const line of lines) {
    const a = JSON.parse(line);
    try { console.log(JSON.stringify({ ok: true, value: (await act[a.act](a)) ?? null })); }
    catch (e) { console.log(JSON.stringify({ ok: false, error: String(e).slice(0, 600) })); }
  }
  await browser.close();
})().catch(e => { console.log(JSON.stringify({ ok: false, error: String(e).slice(0, 300) })); process.exit(1); });
"""


class Browser:
    def __init__(self):
        root = subprocess.run(["npm", "root", "-g"], capture_output=True, text=True, check=True).stdout.strip()
        self.folder = tempfile.TemporaryDirectory(prefix="o3d_browser_")
        script = Path(self.folder.name) / "driver.js"
        script.write_text(DRIVER)
        self.child = subprocess.Popen(["node", str(script)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                      env={**os.environ, "NODE_PATH": root})  # fmt: skip
        hello = json.loads(self.child.stdout.readline() or '{"ok":false,"error":"node ended"}')
        if not hello["ok"]:
            self.close()
            raise RuntimeError(hello["error"])

    def __call__(self, act, **data):
        self.child.stdin.write(json.dumps({"act": act, **data}) + "\n")
        self.child.stdin.flush()
        answer = json.loads(self.child.stdout.readline())
        if not answer["ok"]:
            raise AssertionError(f"{act} {data}: {answer['error']}")
        return answer["value"]

    def js(self, code):
        return self("eval", js=code)

    def wait(self, code, ms=8000):
        return self("wait", js=code, ms=ms)

    def close(self):
        self.child.stdin.close()
        self.child.wait(20)
        self.child.stdout.close()
        self.folder.cleanup()


class BrowserCase(StudioCase):
    @classmethod
    def setUpClass(cls):
        if not (shutil.which("node") and shutil.which("npm")):
            raise unittest.SkipTest("Node is not installed")
        try:
            cls.page = Browser()
        except (RuntimeError, subprocess.CalledProcessError) as exc:
            raise unittest.SkipTest(f"No Playwright browser: {exc}") from None
        cls.addClassCleanup(cls.page.close)

    def setUp(self):
        super().setUp()
        self.page("clear")
        self.addCleanup(lambda: self.assertEqual(self.page("errors"), []))
        self.addCleanup(lambda: self.page("goto", url="about:blank"))

    def open(self, tab):
        self.page("goto", url=f"{self.url}?tab={tab}")

    def screen(self, point):
        """Where a world point of the current tab is on the screen."""
        return self.page.js(f"""(() => {{
          const r = canvas.getBoundingClientRect();
          const vp = M4.mul(M4.persp(0.62, r.width / r.height, 0.5, 9999), M4.lookAt(getEye(), cam.target, [0,0,1]));
          const p = project2D(vp, {json.dumps(point)}, r.width, r.height);
          return [p[0] + r.left, p[1] + r.top]; }})()""")

    def sent(self, kind):
        return [c for c in FakeEngine.made[-1].commands if c["cmd"] == kind]


class PageTest(BrowserCase):
    def test_live_physics(self):
        page = self.page
        self.open("try")
        page.wait("mj.on")
        self.assertEqual(page.js("document.getElementById('try-engine').textContent"), "MuJoCo 4.2 Live")
        page("click", sel="#try-flick")
        page.wait("mj.state.phase > 0.2")
        page.wait("document.getElementById('try-rpm').textContent === '30 RPM'")
        self.assertEqual(page.js("document.getElementById('try-torque').textContent"), "0.12 mN·m")
        turns = page.js("[mj.state.phase, document.getElementById('try-c1').textContent, document.getElementById('try-c2').textContent]")
        self.assertAlmostEqual(float(turns[1]), 2 * turns[0], delta=0.15)
        self.assertAlmostEqual(float(turns[2]), -turns[0], delta=0.1)
        # Both engines place every part alike at the same phase.
        gap = page.js("""(() => {
          const names = DATA.parts.map(p => p.id), live = DATA.parts.map(partMatrix), phase = mj.state.phase;
          mj.on = false; mech.t = phase % 1;
          const js = DATA.parts.map(partMatrix); mj.on = true;
          return Math.max(...names.map((_, i) => Math.max(...DATA.parts[i].hull.length ? [0,1,2].map(k => {
            const at = (m, v) => m[k]*v[0] + m[4+k]*v[1] + m[8+k]*v[2] + m[12+k];
            return Math.abs(at(live[i], DATA.parts[i].bounds[1]) - at(js[i], DATA.parts[i].bounds[1]));
          }) : [0])));
        })()""")
        self.assertLess(gap, 0.1)
        page("click", sel="#try-pause")
        page.wait("mj.state.paused && document.getElementById('try-pause').textContent === 'Resume'")
        page("click", sel="#try-pause")
        page("click", sel="#try-auto")
        page.wait("mj.state.driving && document.getElementById('try-auto').textContent === 'Stop'")
        page.js("(() => { const s = document.getElementById('try-gravity'); s.value = 20; s.dispatchEvent(new Event('input')); })()")
        page.wait("mj.state.gravityTilt === 20")
        page("click", sel="#try-restart")
        page.wait("!mj.state.driving && mj.state.gravityTilt === 0 && mj.state.phase === 0")
        self.assertEqual(self.sent("flick"), [{"cmd": "flick", "dir": 1}])
        page("click", sel="[data-tab=editor]")
        wait_for(lambda: not FakeEngine.made[0].clients, what="stream closed when leaving Try it")

    def test_rest_under_gravity_is_explained(self):
        page = self.page
        self.open("try")
        page.wait("mj.on")
        self.assertIsNone(page.js("document.getElementById('try-rest')"))
        engine, state = FakeEngine.made[-1], FakeEngine.state
        engine.state = lambda: {**state(engine), "settled": {"at": "50°", "text": "Settled at 50° under gravity"}}
        page.wait("document.getElementById('try-rest')?.checkVisibility()")
        self.assertEqual(page.js("document.getElementById('try-rest').textContent"), "Settled at 50° under gravity")
        page.js("renderDock()")
        page.wait("document.getElementById('try-rest')?.checkVisibility()")
        del engine.state
        page.wait("!document.getElementById('try-rest').checkVisibility()")

    def test_grab(self):
        page = self.page
        self.open("try")
        page.wait("mj.on")
        x, y = self.screen([22, 0, 9])
        page("mouse", do="move", args=[x, y])
        page("mouse", do="down", args=[])
        page("mouse", do="move", args=[x + 40, y - 30])
        wait_for(lambda: len(self.sent("grab_move")) >= 5, 3, "grab_move repeated while the pointer rests")
        page.wait("mj.state.tether")
        page("mouse", do="up", args=[])
        wait_for(lambda: self.sent("grab_end"), what="grab_end")
        start = self.sent("grab_start")
        self.assertEqual([c["part"] for c in start], ["crank"])
        self.assertLess(abs(start[0]["world_mm"][2] - 9), 0.5)
        kinds = [c["cmd"] for c in FakeEngine.made[0].commands]
        self.assertEqual((kinds[0], kinds[-1]), ("grab_start", "grab_end"))
        # The target of a turning part stays in its plane of rotation.
        self.assertAlmostEqual(self.sent("grab_move")[-1]["target_mm"][2], start[0]["world_mm"][2], delta=0.01)

    def test_silent_engine_falls_back(self):
        page = self.page
        self.open("try")
        page.wait("mj.on")
        page("click", sel="#try-flick")
        page.wait("mj.state.phase > 0.1")
        FakeEngine.made[0].mute = True
        began = time.monotonic()
        page.wait("!mj.on", 4500)
        self.assertTrue(2.0 < time.monotonic() - began < 4.0)
        self.assertEqual(page.js("document.getElementById('try-engine').textContent"), "Local physics")
        self.assertEqual(page.js("document.getElementById('toast').style.display"), "block")
        self.assertGreater(page.js("mech.t"), 0.1)
        self.assertNotIn("try-pause", page.js("document.getElementById('dock-wrap').innerHTML"))
        FakeEngine.made[0].mute = False
        page("click", sel="#try-engine")
        page.wait("mj.on")
        page("click", sel="#try-engine")
        page.wait("!mj.on && !mj.es")
        page("click", sel="[data-tab=editor]")
        page("click", sel="[data-tab=try]")
        time.sleep(0.4)
        self.assertFalse(page.js("mj.on || mj.connecting"), "the choice of local physics is kept")

    def test_unavailable_engine_stays_offline(self):
        with mock.patch.object(studio_server, "create_engine", side_effect=ImportError("no mujoco")):
            self.open("try")
            self.page.wait("mj.info && !mj.connecting")
            self.assertEqual(self.page.js("document.getElementById('try-engine').textContent"), "Local physics")
            self.page("click", sel="#try-flick")
            self.page.wait("mech.t > 0.02")
        self.assertFalse([r for r in self.page("requests") if "/physics/stream" in r or "/physics/cmd" in r])

    def test_follow_banner_and_reload(self):
        page = self.page
        self.open("build")
        page.wait("follow.timer")
        self.assertTrue(page.js("!document.getElementById('follow-banner').checkVisibility()"))
        self.live.emit("doing", text="<img src=x onerror=alert(1)> lid")
        self.live.emit("run.start", run="a1", kind="step", pid=os.getpid())
        page.wait("document.getElementById('follow-banner').checkVisibility()", 4000)
        self.assertEqual(page.js("document.getElementById('follow-text').textContent"),
                         "Following Agent · <img src=x onerror=alert(1)> lid")  # fmt: skip
        self.assertEqual(page.js("document.getElementById('follow-banner').querySelectorAll('img').length"), 0)
        self.assertEqual(page.js("getComputedStyle(document.getElementById('follow-banner')).backgroundColor"),
                         "rgb(217, 119, 87)")  # fmt: skip
        border = "getComputedStyle(document.getElementById('stage'), '::after').animationName"
        self.assertEqual(page.js(border), "follow-pulse")
        page("media", media={"reducedMotion": "reduce"})
        self.assertEqual(page.js(border), "none")
        page("media", media={"reducedMotion": "no-preference"})
        self.live.emit("run.end", run="a1", ok=True)
        page.wait("!document.getElementById('follow-banner').checkVisibility()", 4000)
        page.js("window.sameDocument = true")
        self.assertTrue(page.js("!document.getElementById('btn-reload').checkVisibility()"))
        publish(self.project, "v002")
        page.wait("document.getElementById('btn-reload').checkVisibility()", 4000)
        time.sleep(1.8)
        self.assertTrue(page.js("window.sameDocument"), "the page must not reload by itself")
        page("click", sel="#btn-reload")
        page.wait("DATA.version === 'v002' && activeTab === 'build'")
        self.assertTrue(page.js("!document.getElementById('btn-reload').checkVisibility()"))

    def test_stress_tab_tip(self):
        page = self.page
        self.open("editor")
        opened = "document.getElementById('tab-tip').classList.contains('open')"
        text = "document.getElementById('tab-tip').innerText"
        page("hover", sel="[data-tab=study-1]")
        page.wait(f"{opened} && {text}", 1000)  # a tip that still fades in has no innerText
        for part_ in ("Safety factor", "Estimated pass", "Strong <b>load</b>", "6 MPa", "45 MPa"):
            self.assertIn(part_, page.js(text))
        self.assertEqual(page.js("document.querySelectorAll('#tab-tip .margin-bar .margin-mark').length"), 1)
        page("hover", sel="[data-tab=study-3]")
        page.wait(f"{text}.includes('Likely weak')", 1000)
        page("hover", sel="[data-tab=editor]")
        page.wait(f"!{opened}", 1000)
        page("focus", sel="[data-tab=study-2]")
        page("press", key="Shift+Tab")
        page("press", key="Tab")
        page.wait(f"{opened} && {text}.includes('Marginal')", 1000)
        page("press", key="Escape")
        self.assertFalse(page.js(opened))

    def test_strength_tab_picks_only_the_part_it_shows(self):
        # Wheel, crank and board lie above the case and are not drawn here.
        page = self.page
        self.open("study-1")
        look = """(() => { const r = canvas.getBoundingClientRect(), found = {}; let onMesh = 0;
          for (let x = 4; x < r.width; x += 12) for (let y = 4; y < r.height; y += 12) {
            const at = { clientX: r.left + x, clientY: r.top + y }, hit = pickSurface(at), ray = pointerRay(at), st = activeStudy();
            let drawn = false;
            for (let i = 0; i < st.f.length && !drawn; i += 3) {
              const p = [0,1,2].map(j => [0,1,2].map(k => st.v[st.f[i+j]*3+k] + st.d[st.f[i+j]*3+k] * 6));
              drawn = rayTri(ray.ro, ray.rd, ...p) !== null;
            }
            onMesh += drawn;
            const id = hit ? hit.part.id : 'nothing';
            if (drawn || hit) found[id] = (found[id] || 0) + 1;
          }
          return { onMesh, found }; })()"""
        seen = page.js(look)
        self.assertGreater(seen["onMesh"], 100)
        self.assertEqual(seen["found"], {"case": seen["onMesh"]})
        # The note names the place on the part as designed, also where the drawing exaggerates the bending.
        page.js("(() => { const st = activeStudy(); for (let i = 2; i < st.d.length; i += 3) st.d[i] = 0.05; stressCache.clear(); setView('top'); cam.target = [0, 0, 0]; })()")
        hit = page.js("""(() => { const r = canvas.getBoundingClientRect();
          const h = pickSurface({ clientX: r.left + r.width / 2, clientY: r.top + r.height / 2 }); return [h.hitWorld[2], h.hitCad[2]]; })()""")
        np.testing.assert_allclose(hit, [4.3, 4], atol=0.01)
        self.assertEqual(page.js(look)["found"].keys(), {"case"})
        self.assertIsNone(page.js("pickSurface({ clientX: 500, clientY: 300 }, true)"))

    def test_share_of_yield_is_never_zero(self):
        self.open("study-1")
        self.assertEqual(self.page.js("[0.004, 0.43, 9.96, 21.4].map(percent)"), ["< 0.1%", "0.4%", "10.0%", "21%"])
        self.page.js("(() => { const st = activeStudy(); st.p95 = 0.13; st.peak = 0.24; st.peakPctStrength = 0; renderDrawer(); renderDock(); })()")
        self.page.wait("document.body.innerText.includes('Peak 0.5% of strength')")
        text = self.page.js("document.body.innerText")
        self.assertNotRegex(text, r"(?<![\d.])0(\.0)?% of (yield|strength)")

    def test_pins_hide_on_the_print_bed(self):
        page = self.page
        self.open("editor")
        page.js("setPins([{ n: 1, id: null, part: 'case', label: 'Case', point: [0, 0, 4], text: 'a' }, { n: 2, id: null, part: 'wheel', label: 'Wheel', point: [-15, 0, 9], text: 'b' }])")
        shown = "[...document.querySelectorAll('#pins [data-pin]')].filter(b => b.style.display !== 'none').map(b => b.dataset.pin).join()"
        page.wait(f"{shown} === '1,2'")
        page("click", sel="[data-tab=build]")
        page.wait(f"{shown} === ''")
        page("click", sel="[data-build=assembly]")
        page.wait(f"{shown}.includes('1')")
        page("click", sel="[data-tab=study-1]")  # shows only the case
        page.wait(f"{shown} === '1'")

    def test_reset_view_finds_parts_that_moved(self):
        page = self.page
        in_view = """(() => { const { left, top, right, bottom } = freeArea(), w = canvas.clientWidth, h = canvas.clientHeight;
          const vp = M4.mul(M4.persp(FOV, w / h, 0.5, 9999), M4.lookAt(getEye(), cam.target, [0,0,1]));
          const at = DATA.parts.filter(p => partStyle(p)).flatMap(p => p.bounds.map(b => project2D(vp, matPt(partMatrix(p), b), w, h)));
          return at.every(p => p && p[0] >= left && p[0] <= right && p[1] >= top && p[1] <= bottom); })()"""
        self.open("editor")
        page.js("mj.want = false")
        page("click", sel="[data-tab=try]")
        page.js("cam.target = [999, 999, 999]; cam.goal = null;")
        page("click", sel="#btn-try-resetview")
        page.wait(in_view)
        self.assertLess(page.js("Math.hypot(cam.target[0] - center[0], cam.target[1] - center[1], cam.target[2] - center[2])"), 80)
        page.js("(() => { for (const p of DATA.parts) p.motion = { slide: [400, 250, 0] }; mech.t = 1; mech.vel = 0; mech.auto = false; })()")
        page("click", sel="#btn-try-resetview")
        page.wait(in_view)
        self.assertTrue(page.js(in_view))

    def test_reference_layers(self):
        page = self.page
        self.open("editor")
        shown = "DATA.parts.filter(partStyle).map(p => p.id)"
        self.assertEqual(page.js("[...document.querySelectorAll('[data-layer]')].map(b => [b.dataset.layer, b.classList.contains('on')])"),
                         [["pcb", True], ["comp", True], ["port", True], ["cut", False], ["other", True]])  # fmt: skip
        self.assertNotIn("cut_J1", page.js(shown))
        page("click", sel="[data-layer=cut]")
        page("click", sel="[data-layer=pcb]")
        self.assertIn("cut_J1", page.js(shown))
        self.assertNotIn("pcb", page.js(shown))
        self.assertEqual(page.js("DATA.parts.find(p => p.id === 'cut_J1').color"), "#d97757")
        pick = """(() => { const r = canvas.getBoundingClientRect(); layerOn.comp = layerOn.port = layerOn.cut = false;
          setView('top'); cam.target = [-10, 0, 0];
          const at = { clientX: r.left + r.width / 2, clientY: r.top + r.height / 2 };
          const hit = []; for (const on of [false, true]) { layerOn.pcb = on; hit.push(pickSurface(at).part.id); }
          layerOn.pcb = false; return hit; })()"""
        self.assertEqual(page.js(pick), ["wheel", "pcb"])
        page("click", sel="[data-tab=try]")
        self.assertNotIn("pcb", page.js(shown))
        page("click", sel="[data-tab=editor]")
        self.assertFalse(page.js("document.querySelector('[data-layer=pcb]').classList.contains('on')"))

    def test_build_views(self):
        page = self.page
        self.open("build")
        self.assertIn("Illustration", page.js("document.getElementById('dock-wrap').innerText"))
        self.assertEqual(page.js("[plateCount, clipHeight()]"), [2, 1e9])
        self.assertEqual(page.js("DATA.parts.filter(p => partStyle(p)?.terra).map(p => p.id)"), ["case"])
        took = page.js("""new Promise(done => {
          document.getElementById('b-play').click();
          const began = performance.now(), seen = [];
          const look = () => { seen.push(clipHeight() / printTop); bedRun.play ? requestAnimationFrame(look) : done([(performance.now() - began) / 1000, seen]); };
          look(); })""")
        self.assertAlmostEqual(took[0], 4.0, delta=0.5)
        self.assertEqual(took[1], sorted(took[1]), "the cut only rises")
        self.assertGreater(len([z for z in took[1] if 0 < z < 1]), 8)
        self.assertEqual(page.js("document.getElementById('b-pct').textContent"), "100%")
        page.js("(() => { const s = document.getElementById('b-slider'); s.value = 50; s.dispatchEvent(new Event('input')); })()")
        self.assertAlmostEqual(page.js("clipHeight() / printTop"), 0.5, places=3)

        page("click", sel="[data-build=assembly]")
        self.assertEqual(page.js("clipHeight()"), 1e9)
        looks = "Object.fromEntries(DATA.parts.map(p => [p.id, partStyle(p)?.alpha ?? null]))"
        page("click", sel="#b-next")
        alpha = page.js(looks)
        self.assertEqual([alpha[k] for k in ("case", "wheel", "crank", "pcb")], [0.35, 1, None, None])
        heights = page.js("""new Promise(done => { const wheel = DATA.parts.find(p => p.id === 'wheel'), seen = [];
          moveInStart = performance.now();
          const step = () => { seen.push(partMatrix(wheel)[14]); performance.now() - moveInStart < 1100 ? requestAnimationFrame(step) : done(seen); };
          step(); })""")
        self.assertGreater(heights[0], 25)
        self.assertEqual(heights[-1], 0)
        self.assertEqual(heights, sorted(heights, reverse=True))
        page("click", sel="[data-step='3']")
        self.assertEqual([page.js(looks)[k] for k in ("case", "wheel", "crank")], [1, 1, 1])

    def test_inline_page_makes_no_request(self):
        easyeda.import_pcb(self.project, boards.kicad(self.project))
        (self.project / "inputs" / "sculta_source.sculta").write_text("a = box(1, 1, 1) # </script>@@TITLE@@")
        target = Path(export_preview(self.project)["html"])
        self.page("goto", url=target.as_uri() + "?tab=try")
        self.page.wait("DATA && activeTab === 'try'")
        self.assertIsNone(self.page.js("document.getElementById('try-engine')"))
        self.page("click", sel="#try-flick")
        for tab in ("editor", "build", "study-1", "pcb", "sculta", "try"):
            self.page("click", sel=f"[data-tab={tab}]")
            if tab in ("pcb", "sculta"):
                live = "[...document.querySelectorAll('#drawer [data-live]')]"
                self.assertGreater(self.page.js(f"{live}.length"), 8)
                self.assertTrue(self.page.js(f"{live}.every(b => b.disabled && b.title.includes('Studio'))"))
                self.page.js(f"{live}.forEach(b => b.click())")
            if tab == "pcb":
                self.assertIn("60.0 × 40.0 mm", self.page.js("document.getElementById('drawer').innerText"))
            if tab == "sculta":
                self.assertTrue(self.page.js("document.getElementById('sc-code').value.endsWith('</script>@@TITLE@@')"))
            self.assertIsNone(self.page.js("document.getElementById('q-quad')"))
        time.sleep(1.8)
        self.assertEqual(self.page("logged"), [])
        self.assertEqual(self.page("requests"), [f"GET {target.as_uri()}?tab=try"])


    def test_offline_page_says_what_it_does(self):
        page = self.page
        for title, lang, button, keys, stem in (
            ("Mock / crank!", "en", "Copy note", "Enter copies", "Mock-crank"),
            ("折りたたみ スタンド", "ja", "メモをコピー", "Enter でコピー", "折りたたみ-スタンド"),
        ):
            with self.subTest(lang):
                publish(self.project, "v002" if lang == "en" else "v003", title=title)
                target = Path(export_preview(self.project)["html"])
                page("goto", url=target.as_uri())
                self.assertEqual(page.js("document.documentElement.lang"), lang)
                self.assertEqual(page.js("[document.getElementById('np-send').textContent, document.getElementById('np-keys').textContent]"), [button, keys])
                self.assertEqual(page.js("fileStem(DATA.title)"), stem)
        self.assertEqual(page.js("[fileStem('!?'), fileStem('')]"), ["t3-build", "t3-build"])
        self.assertLessEqual(page.js("new TextEncoder().encode(fileStem('𠮷'.repeat(200))).length"), 240)


class ScopeTest(BrowserCase):
    """What Try it says about its own numbers, and which parts a joint moves."""

    TEXT = "document.getElementById('drawer').innerText"
    LIT = "[...highlightedPartIds].sort()"
    STYLES = "Object.fromEntries(DATA.parts.map(p => [p.id, jointStyle(p, partStyle(p))]).filter(x => x[1]).map(([id, s]) => [id, [s.terra, s.ghost]]))"

    engine = staticmethod(make_scoped)

    def prepare(self):
        publish(self.project, "v001", SLEEVE)

    def test_live_scope_and_joint_highlight(self):
        page = self.page
        self.open("try")
        page.wait("mj.on")
        self.assertTrue(page.js("document.getElementById('drawer').classList.contains('hidden')"))
        self.assertNotIn("0.00 N", page.js("document.getElementById('try-contact-scope').textContent"))
        page("click", sel="#btn-try-scope")
        text = page.js(self.TEXT)
        for words in ("MuJoCo 4.2 · Rigid bodies", "Driver held at 191 rpm", "Not evaluated", NO_CONTACT, "Contact force",
                      "Elastic deformation", "Gear backlash", "9.58e-7 kg·m²", "2.50e-7 kg·m²", "sleeve", "case"):  # fmt: skip
            self.assertIn(words, text)
        self.assertNotRegex(text, r"\b0(\.0+)? N\b")
        self.assertEqual(text.count("Contact force"), 1)
        self.assertNotIn("Contact n", text)
        self.assertEqual(page.js("document.getElementById('btn-try-scope').getAttribute('aria-expanded')"), "true")

        page("click", sel="[data-joint=j_crank_rot]")
        self.assertEqual(page.js(self.LIT), ["crank", "sleeve"])
        self.assertEqual(page.js("[...document.querySelectorAll('.joint-item.active')].map(b => b.dataset.joint)"), ["j_crank_rot"])
        self.assertEqual(page.js("document.activeElement.dataset.joint"), "j_crank_rot")
        styles = page.js(self.STYLES)
        self.assertEqual([styles[k] for k in ("crank", "sleeve", "wheel", "case")], [[True, False]] * 2 + [[False, True]] * 2)
        page("click", sel="[data-joint=j_wheel_rot]")
        self.assertEqual(page.js(self.LIT), ["wheel"])
        page("press", key="Escape")
        self.assertEqual(page.js(f"[{self.LIT}, selectedJointName, document.querySelectorAll('.joint-item.active').length]"), [[], None, 0])
        page("click", sel="[data-joint=j_crank_rot]")
        page("click", sel="[data-joint=j_crank_rot]")
        self.assertIsNone(page.js("selectedJointName"))
        page("click", sel="[data-joint=j_crank_rot]")
        page("click", sel="[data-tab=editor]")
        self.assertIsNone(page.js("selectedJointName"))
        self.assertEqual(self.page("logged"), [])

    def test_contact_pill_opens_the_scope(self):
        page = self.page
        self.open("try")
        page.wait("mj.on")
        page("click", sel="#try-contact-scope")
        self.assertTrue(page.js("document.getElementById('calc-scope').checkVisibility()"))
        # The open panel follows the engine that runs.
        page("click", sel="#try-engine")
        page.wait("!mj.on")
        self.assertIn("Local physics (approx)", page.js(self.TEXT))
        self.assertIsNone(page.js("document.getElementById('try-contact-scope')"))
        page("click", sel="#btn-try-scope")
        self.assertTrue(page.js("document.getElementById('drawer').inert"))

    def test_editor_lists_every_joint(self):
        page = self.page
        self.open("editor")
        self.assertEqual(page.js("[...document.querySelectorAll('.joint-item')].map(b => [b.dataset.joint, [...b.querySelectorAll('.joint-parts .part-chip')].map(c => c.innerText)])"),
                         [["j_crank_rot", ["crank", "sleeve"]], ["j_wheel_rot", ["wheel"]]])  # fmt: skip
        page("click", sel="[data-joint=j_crank_rot]")
        self.assertEqual(page.js(self.LIT), ["crank", "sleeve"])
        page("click", sel=".part-item[data-pid=wheel] .part-row")
        self.assertTrue(page.js("document.querySelector('[data-joint=j_crank_rot]').classList.contains('active')"), "kept when the list is drawn anew")

    def test_offline_page_on_a_phone(self):
        page = self.page
        self.addCleanup(page, "size", width=1100, height=720)
        page("size", width=390, height=844)
        fits = """['stage-tr', 'drawer'].every(id => { const r = document.getElementById(id).getBoundingClientRect(); return r.left >= 0 && r.right <= innerWidth; })
          && document.documentElement.scrollWidth <= innerWidth"""
        for lang, title, words in (("en", "Mock crank", ("Not evaluated", "Local physics (approx)", "coupled parts")),
                                   ("ja", "歯車ハンドル", ("未評価", "計算範囲", "固定部品", "有効慣性"))):  # fmt: skip
            with self.subTest(lang):
                publish(self.project, f"v00{2 if lang == 'en' else 3}", SLEEVE, title=title)
                target = Path(export_preview(self.project)["html"]).as_uri() + "?tab=try"
                page("goto", url=target)
                page("click", sel="#btn-try-scope")
                text = page.js(self.TEXT)
                for word in words:
                    self.assertIn(word, text)
                page("click", sel="[data-joint=j_crank_rot]")
                self.assertEqual(page.js(self.LIT), ["crank", "sleeve"])
                self.assertTrue(page.js(fits))
                # The sheet does not cover the parts that the joint moves, and closing it brings the old view back.
                page.wait("""(() => { const { top, bottom } = freeArea(), h = canvas.clientHeight, w = canvas.clientWidth;
                  const vp = M4.mul(M4.persp(FOV, w / h, 0.5, 9999), M4.lookAt(getEye(), cam.target, [0,0,1]));
                  return DATA.parts.filter(p => highlightedPartIds.has(p.id)).every(p => p.bounds.every(b => {
                    const [, y] = project2D(vp, matPt(partMatrix(p), b), w, h); return y > top && y < bottom; })); })()""")
                page("click", sel="#btn-try-scope")
                self.assertIsNone(page.js("selectedJointName"))
                page.wait("(() => { const now = camKey(); setView(null); frameAroundPanel(); return now === camKey(); })()")

    def test_last_run_is_named_as_such(self):
        run = {"mode": "mechanism", "scope": SCOPE, "mechanism": COUPLED}
        (self.project / "try_physics.json").write_text(json.dumps(run))
        self.page("goto", url=Path(export_preview(self.project)["html"]).as_uri() + "?tab=try")
        self.page("click", sel="#btn-try-scope")
        text = self.page.js(self.TEXT)
        for words in ("Last run (mechanism)", "local physics approximation", "Driver held at 191 rpm", "9.58e-7 kg·m²"):
            self.assertIn(words, text)
        # The inertia of a design with other joints says nothing about this one.
        run["mechanism"] = {**COUPLED, "joints": [coupled("j_crank_rot", ["crank"], 1.0, True)]}
        (self.project / "try_physics.json").write_text(json.dumps(run))
        self.page("goto", url=Path(export_preview(self.project)["html"]).as_uri() + "?tab=try")
        self.page("click", sel="#btn-try-scope")
        self.assertNotIn("9.58e-7", self.page.js(self.TEXT))


class StalePhysicsTest(BrowserCase):
    """Numbers of an older design never appear as those of the design on the page."""

    TEXT = ScopeTest.TEXT
    engine = staticmethod(make_scoped)

    def prepare(self):
        publish(self.project, "v001", SLEEVE)
        publish(self.project, "v002", SLEEVE)

    def show(self, revision, tab, title=None):
        if title:
            publish(self.project, "v003", SLEEVE, title=title)
        force = {"maxContactForceN": 1.5, "maxPartContactForceN": 0.125, "maxFloorContactForceN": 1.5}
        write_json(self.project, "try_physics.json", {"mode": "contact-trial", "scope": SCOPE, "mechanism": COUPLED, "revision": revision,
                                                      "contactTrial": {"summary": force, "trials": []}, **force})
        self.page("goto", url=Path(export_preview(self.project)["html"]).as_uri() + f"?tab={tab}")
        if tab == "try":
            self.page("click", sel="#btn-try-scope")
        return self.page.js(self.TEXT)

    def test_old_run(self):
        text = self.show("v001", "editor")
        self.assertIn("sleeve", text)
        self.assertNotIn("e-7", text)
        text = self.show("v001", "try")
        for words in ("Last physics run is from an older revision. Re-run physics", "Local physics (approx)", "sleeve"):
            self.assertIn(words, text)
        for words in ("e-7", "191 rpm", "Last run", "0.125 N"):
            self.assertNotIn(words, text)
        text = self.show("v001", "try", "歯車ハンドル")
        self.assertIn("前回の物理結果は旧リビジョンです。", text)

    def test_current_run(self):
        self.assertIn("2.50e-7", self.show("v002", "editor"))
        text = self.show("v002", "try")
        for words in ("Last run (contact-trial)", "9.58e-7 kg·m²", "Peak force from parts", "0.125 N", "Peak force from floor", "1.5 N"):
            self.assertIn(words, text)
        self.assertNotIn("older revision", text)

    def test_live_engine_is_current(self):
        write_json(self.project, "try_physics.json", {"mode": "mechanism", "scope": SCOPE, "mechanism": {**COUPLED, "inertiaEff": 0.5}, "revision": "v001"})
        self.open("try")
        self.page.wait("mj.on")
        self.page("click", sel="#btn-try-scope")
        text = self.page.js(self.TEXT)
        self.assertIn("9.58e-7", text)
        self.assertNotIn("older revision", text)
        self.page("click", sel="#try-engine")
        self.page.wait("!mj.on")
        text = self.page.js(self.TEXT)
        self.assertIn("older revision", text)
        self.assertNotIn("9.58e-7", text)


class ScopeLanguageTest(BrowserCase):
    """A Japanese page says in Japanese what `physics.simulation_scope()` says in English."""

    def prepare(self):
        publish(self.project, "v001", SLEEVE, title="歯車ハンドル")

    def scopes(self):
        from open3dbuilds import live_physics, physics

        def given(mode, driver, **more):
            args = dict(height_mm=40, tilt_deg=0, force=(0, 0, 0), target_part=None, trial=None, probe_count=0)
            return physics._run_input(mode, more.pop("drive", ("flick", None)), driver, **{**args, **more})

        scene = load_scene(self.project, physics=False)
        driver = next(j for j in physics.describe_mechanism_links(scene)["joints"] if j["driver"])
        loose = {**scene, "driver": None, "parts": [{**p, "motion": {}} for p in scene["parts"]]}
        single = {**loose, "parts": loose["parts"][:1]}
        hand = [live_physics.by_hand(mode) for mode in ("mechanism", "free")]
        for drive in (("flick", None), ("rpm", 60.0), ("torque", 2e-5)):
            yield physics.simulation_scope(scene, "mechanism", given("mechanism", driver, drive=drive))
        yield physics.simulation_scope(scene, "mechanism", hand[0], free_base=True)
        for design in (loose, single):
            yield physics.simulation_scope(design, "drop", given("drop", None))
            yield physics.simulation_scope(design, "stability", given("stability", None, tilt_deg=15), assembled=True)
            yield physics.simulation_scope(design, "push", given("push", None, force=(2, 0, -0.5), tilt_deg=5))
        yield physics.simulation_scope(scene, "drop", hand[1])
        numbers = dict(size=(4.0,), positions=[(0, 0, 60), (0, 9, 60)], mass_g=None, friction=0.35, zone=None, phases=8,
                       speed=5.0, direction=(1, 0, 0), settle=5.0)  # fmt: skip
        two = trimesh.util.concatenate([box((4, 4, 4), (0, 0, 2)), box((4, 4, 4), (20, 0, 2))])  # hollow between both
        hollow = {**scene, "parts": [{**p, "mesh": two} if p["id"] in ("case", "wheel") else p for p in scene["parts"]]}
        for zone, follows in ((None, None), ((-9, -9, 0, 9, 9, 9), None), ((-9, -9, 0, 9, 9, 9), "wheel")):
            trial = physics._contact_trial("sphere", **{**numbers, "zone": zone, "zone_part": follows})
            source = given("contact-trial", driver, drive=("rpm", 60.0), trial=trial, probe_count=2, force=(0, 0, -1))
            yield physics.simulation_scope(hollow, "contact-trial", source, trial=trial, probe_count=2, shapes={"case": "sdf"})

    def test_every_sentence_of_the_engine(self):
        try:
            import mujoco  # noqa: F401
        except ImportError:
            self.skipTest("MuJoCo is not installed")
        found = {}
        for scope in self.scopes():
            contacts = scope["contacts"]
            sentences = {scope["input"]["summary"], *scope["notEvaluated"].values(), *scope["limitations"], *contacts["pairs"],
                         *(x[k] for x in contacts["excluded"] for k in ("reason", "pair"))}  # fmt: skip
            self.assertEqual(sentences, set(scope["ja"]))
            found.update(scope["ja"])
        for english, japanese in found.items():
            with self.subTest(english):
                self.assertRegex(japanese, "[ぁ-んァ-ヶ一-龠]")
                self.assertNotRegex(japanese, r"\b(the|parts?|and|is|are|of|with|floor|probes?|no)\b", japanese)
        self.open("editor")
        self.assertEqual(self.page.js("[said('One', {One: '一つ'}), said('Two', {One: '一つ'}), said('Own words', undefined)]"), ["一つ", "Two", "Own words"])

    def test_scope_drawer_of_a_fixed_base(self):
        from open3dbuilds import physics

        scene = load_scene(self.project, physics=False)
        source = physics._run_input("mechanism", ("rpm", 191.0), {"type": "hinge"}, height_mm=0, tilt_deg=0, force=(0, 0, 0),
                                    target_part=None, trial=None, probe_count=0)  # fmt: skip
        scope = physics.simulation_scope(scene, "mechanism", source)
        scope["contacts"]["collisionShapes"] = {"sdf": ["case", "crank"], "hull": ["wheel"]}
        write_json(self.project, "try_physics.json", {"mode": "mechanism", "scope": scope, "mechanism": COUPLED, "revision": "v001"})
        self.page("goto", url=Path(export_preview(self.project)["html"]).as_uri() + "?tab=try")
        self.page("click", sel="#btn-try-scope")
        self.page.js("document.querySelector('#calc-scope details').open = true")
        text = self.page.js(ScopeTest.TEXT)
        for words in ("駆動を 191 rpm に保つ", "ベースは空間に固定され、床はありません。", "機構の部品どうしはすり抜けます", "表示される 0 は測定値ではありません",
                      "剛体だけを計算します。部品は曲がらず", "凹形状 SDF: case, crank", "凸包: wheel"):
            self.assertIn(words, text)
        for words in ("Collisions", "Parts of a mechanism", "The base", "Joint ratios", "Rigid", "Driver held", " parts"):
            self.assertNotIn(words, text)


class ExternalReplayTest(BrowserCase):
    """The motion of another solver, never mistaken for the engine of the page."""

    BADGE = "document.getElementById('ext-badge').checkVisibility() && document.getElementById('ext-badge').textContent"
    CRANK = "Array.from(partMatrix(DATA.parts.find(p => p.id === 'crank')))"
    engine = staticmethod(make_scoped)

    def prepare(self):
        publish(self.project, "v001", SLEEVE)
        write_json(self.project, "external_trajectory.json", trajectory())

    def scrub(self, value):
        self.page.js(f"(() => {{ const s = document.getElementById('ext-scrub'); s.value = {value}; s.dispatchEvent(new Event('input')); }})()")

    def offline(self):
        self.page("goto", url=Path(export_preview(self.project)["html"]).as_uri() + "?tab=try")

    def test_playback(self):
        page = self.page
        self.offline()
        self.assertFalse(page.js(self.BADGE))
        self.assertEqual(page.js("document.getElementById('btn-ext-replay').textContent"), "External replay")
        page("click", sel="#btn-ext-replay")
        self.assertEqual(page.js(self.BADGE), "External calculation · Planar C++ contact solver")
        self.assertFalse(page.js("['try-offline', 'btn-try-hand', 'btn-try-rot'].some(id => document.getElementById(id).checkVisibility())"))
        page.wait("extReplay.t > 0.1")
        self.scrub(125)  # halfway between the first two frames, which are not evenly spaced
        self.assertEqual(page.js("[document.getElementById('ext-time').textContent, document.getElementById('ext-play').textContent]"), ["0.25 / 2.00 s", "Play"])
        half = math.sqrt(0.5)
        np.testing.assert_allclose(page.js(self.CRANK), [half, half, 0, 0, -half, half, 0, 0, 0, 0, 1, 0, 5, 0, 0, 1], atol=1e-5)
        np.testing.assert_allclose(page.js("Array.from(partMatrix(DATA.parts.find(p => p.id === 'wheel')))"), np.eye(4).ravel(), atol=1e-9)
        self.assertEqual(page.js("extMarkers().map(m => [m.pos, m.r, m.c])")[0], [[-20, -10, 35], 2, "#22d3ee"])
        self.scrub(1000)
        np.testing.assert_allclose(page.js(self.CRANK)[12:15], [40, 0, 0], atol=1e-6)
        speeds = []
        for _ in range(4):
            page("click", sel="#ext-speed")
            speeds.append(page.js("document.getElementById('ext-speed').textContent"))
        self.assertEqual(speeds, ["2×", "0.25×", "0.5×", "1×"])
        page("click", sel="#btn-try-scope")
        text = page.js(ScopeTest.TEXT)
        for words in ("External calculation", "Planar C++ contact solver", "2D <planar> approximation", "outside T3 Build", "2.00 s", "Frames"):
            self.assertIn(words, text)
        self.assertNotIn("Local physics", text)
        self.assertNotIn("older revision", text)
        page("click", sel="[data-tab=editor]")
        self.assertFalse(page.js(self.BADGE))
        self.assertFalse(page.js("extReplay.on"))
        self.assertEqual(page("logged"), [])

    def test_markers_with_an_id_follow_it(self):
        frames = [{"t": t, "markers": [{"id": name, "pos": [x, 0, 9]} for name, x in marks]}
                  for t, marks in ((0, [("a", 0), ("b", 10)]), (1, [("b", 20), ("a", 4), ("c", 50)]), (2, [("a", 6)]))]  # fmt: skip
        write_json(self.project, "external_trajectory.json", trajectory(frames=frames))
        self.offline()
        self.page("click", sel="#btn-ext-replay")
        for value, places in ((200, {"a": 1.6, "b": 14}), (300, {"a": 2.4, "b": 16, "c": 50}), (1000, {"a": 6})):
            with self.subTest(value):
                self.scrub(value)
                found = self.page.js("Object.fromEntries(extMarkers().map(m => [m.id, m.pos[0]]))")
                self.assertEqual({k: round(x, 6) for k, x in found.items()}, places)

    def test_markers_are_drawn(self):
        page = self.page
        self.offline()
        page("click", sel="#btn-ext-replay")
        self.scrub(0)
        page.js("cam.goal = null")
        x, y = self.screen([-20, 0, 40])
        color = page.js(f"""new Promise(done => requestAnimationFrame(() => {{
          const r = canvas.getBoundingClientRect(), k = canvas.width / r.width, px = new Uint8Array(4);
          gl.readPixels(({x} - r.left) * k, canvas.height - ({y} - r.top) * k, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, px); done([...px]); }}))""")
        self.assertGreater(min(color[1], color[2]), color[0] + 40, color)

    def test_live_engine_stops_and_returns(self):
        page = self.page
        self.open("try")
        page.wait("mj.on")
        page("click", sel="#btn-ext-replay")
        self.assertFalse(page.js("mj.on || mj.connecting"))
        wait_for(lambda: not FakeEngine.made[0].clients, what="stream closed by the replay")
        page.js("startPhysics(true)")
        self.assertFalse(page.js("mj.connecting"), "no engine starts during a replay")
        self.scrub(500)
        x, y = self.screen([15, 0, 9])
        page("mouse", do="move", args=[x, y])
        page("mouse", do="down", args=[])
        page("mouse", do="move", args=[x + 30, y])
        page("mouse", do="up", args=[])
        self.assertEqual(FakeEngine.made[0].commands, [])
        page("click", sel="#btn-ext-replay")
        page.wait("mj.on")
        self.assertFalse(page.js(self.BADGE))
        self.assertFalse(page.js("tryRotateMode"))

    def test_import_reaches_an_open_studio(self):
        (self.project / "external_trajectory.json").unlink()
        self.open("try")
        self.assertIsNone(self.page.js("document.getElementById('btn-ext-replay')"))
        write_json(self.project, "external_trajectory.json", trajectory())
        self.open("try")
        self.page("click", sel="#btn-ext-replay")
        self.assertIn("Planar C++", self.page.js(self.BADGE))

    def test_old_result_in_japanese_on_a_phone(self):
        page = self.page
        self.addCleanup(page, "size", width=1100, height=720)
        page("size", width=390, height=844)
        for name, title, words in (("v002", "Mock crank", ("External calculation · ", " · older revision")), ("v003", "歯車ハンドル", ("外部計算 · ", " · 旧リビジョン"))):
            with self.subTest(title):
                publish(self.project, name, SLEEVE, title=title)
                self.offline()
                # The model and its markers stay between the badge and the bar at the bottom, along the whole path.
                page.wait("""(() => { const w = canvas.clientWidth, h = canvas.clientHeight, bar = document.getElementById('live-bar');
                  const vp = M4.mul(M4.persp(FOV, w / h, 0.5, 9999), M4.lookAt(getEye(), cam.target, [0,0,1]));
                  return !cam.goal && extBodies().every(([v, m]) => { for (let i = 0; i < v.length; i += 3) {
                    const [x, y] = project2D(vp, matPt(m, v.slice(i, i + 3)), w, h);
                    if (x < 0 || x > w || y < bar.offsetTop + bar.offsetHeight || y > document.getElementById('dock-wrap').offsetTop) return false; } return true; }); })()""")
                fits = """['stage-tr', 'dock-wrap', 'ext-play', 'dock-change', 'live-bar', 'drawer'].every(id => { const r = document.getElementById(id).getBoundingClientRect(); return r.left >= 0 && r.right <= innerWidth; })
                  && document.getElementById('stage-tr').offsetHeight < 45 && document.querySelector('#dock-wrap .try-hud').offsetHeight < 60"""
                self.assertTrue(page.js("document.getElementById('stage-tr').getBoundingClientRect().left >= 0"))
                page("click", sel="#btn-ext-replay")
                self.assertEqual(page.js(self.BADGE), "Planar C++ contact solver".join(words))
                page("click", sel="#btn-try-scope")
                self.assertTrue(page.js(fits), page.js("['stage-tr', 'ext-play', 'dock-change', 'live-bar', 'drawer'].map(id => JSON.stringify(document.getElementById(id).getBoundingClientRect()))"))
                self.assertTrue(page.js("document.querySelector('#calc-external .calc-stale').checkVisibility()"))


class OrderPolicyTest(unittest.TestCase):
    """`pcb_gen.order_state` alone decides about ordering."""

    def test_page_does_not_decide(self):
        from open3dbuilds import t3_preview

        panels = (SCRIPTS.parent / "assets/studio/panels.js").read_text("utf-8")
        for name, code in (("panels.js", panels), ("t3_preview.py", t3_preview.HTML_TEMPLATE)):
            with self.subTest(name):
                self.assertNotIn("INSPECT_ONLY", code)
                self.assertNotIn("jlcpcb_order_pack.zip", code)
                self.assertNotRegex(code, r"""verdict\s*[!=]==?\s*['"`]fail""")
                self.assertNotRegex(code, r"circuitFailed|circuitShorted|orderWarning|ORDER_FILE|_WARNING\b|packReady")
        self.assertFalse(hasattr(t3_preview, "_order_download"))

    def test_percent_encoded_pcb_artifact_cannot_bypass_order_gate(self):
        with tempfile.TemporaryDirectory() as folder:
            project = Path(folder).resolve()
            publish(project, "v001")
            mfg = project / "pcb_mfg"
            mfg.mkdir()
            (mfg / "jlcpcb_order_pack.zip").write_bytes(b"PK\x05\x06" + b"\x00" * 18)
            blocked = {
                "state": "circuit_failed",
                "blocked": True,
                "shorted": True,
                "reasons": ["Power rail short"],
                "download": {
                    "jlcpcbOrderPack": "INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip",
                    "gerbersZip": "INSPECT_ONLY_DO_NOT_ORDER_gerbers.zip",
                    "bomCsv": "INSPECT_ONLY_DO_NOT_ORDER_bom_jlcpcb.csv",
                    "cplCsv": "INSPECT_ONLY_DO_NOT_ORDER_cpl_jlcpcb.csv",
                },
            }
            with mock.patch.object(studio_server.pcb_gen, "order_state", return_value=blocked):
                live = Live(project)
                pages = studio_server.Pages(project)
                physics = studio_server.Physics(project)
                status = studio_server.Status(live)
                tools = studio_server.Tools(project, live, built=physics.refresh)
                srv = studio_server.ThreadingHTTPServer(
                    ("127.0.0.1", 0), studio_server.make_handler(live, pages, physics, status, tools)
                )
                port = srv.server_address[1]
                t = threading.Thread(target=srv.serve_forever, daemon=True)
                t.start()
                try:
                    for req_path in (
                        "/artifact/pcb_mfg/jlcpcb_order_pack.zip",
                        "/artifact/pcb_mfg%2Fjlcpcb_order_pack.zip",
                        "/artifact/%70cb_mfg/jlcpcb_order_pack.zip",
                    ):
                        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                        conn.request("GET", req_path)
                        resp = conn.getresponse()
                        resp.read()
                        cd = resp.getheader("Content-Disposition") or ""
                        conn.close()
                        self.assertEqual(resp.status, 200, req_path)
                        self.assertIn("INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip", cd, (req_path, cd))
                finally:
                    srv.shutdown()
                    srv.server_close()
                    physics.close()


class CarrierTest(BrowserCase):
    """The PCB, Circuit and Build it tabs with the files of a generated board, without the board engine."""

    TEMPLATES = [
        {"id": "pwm_motor_controller", "label": "PWM Motor Controller (JLCPCB-ready)", "sizeMm": [46, 32]},
        {"id": "imu_servo_controller", "label": "IMU & Servo Controller", "sizeMm": [64, 44]},
        {"id": "from_the_engine", "label": "Only the engine knows this one", "sizeMm": [10, 10]},
    ]

    def setUp(self):
        super().setUp()
        self.made = []
        status = {"available": True, "engine": "t3-pcb", "binary": "t3-pcb", "version": "0", "templates": self.TEMPLATES}
        for target, name, new in ((studio_tools.pcb_gen, "status", lambda *_: status),
                                  (studio_tools.pcb_gen, "generate_pcb", self.generate)):  # fmt: skip
            patch = mock.patch.object(target, name, new)
            patch.start()
            self.addCleanup(patch.stop)

    def carrier(self, board="t3_imu_servo_controller", issues=()):
        """What `pcb generate` leaves in the project."""
        source = boards.kicad(self.project).rename(self.project / f"{board}.kicad_pcb")
        easyeda.import_pcb(self.project, source)
        spec_file = self.project / "inputs" / "pcb_spec.json"
        if not spec_file.is_file():
            spec_file = self.project / "pcb_spec.json"
        spec = json.loads(spec_file.read_text())
        spec["source"]["board"] = board
        spec_file.write_text(json.dumps(spec))
        kicad = self.project / "pcb_mfg" / "kicad"
        shutil.rmtree(kicad, ignore_errors=True)
        kicad.mkdir(parents=True)
        source.rename(kicad / source.name)
        svg = '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 64 44" width="640" height="440"><rect width="64" height="44" fill="#0a4"/></svg>'
        for name in ("pcb_layout.svg", "schematic.svg"):
            (self.project / name).write_text(svg)
        for name in ("jlcpcb_order_pack.zip", "gerbers.zip", "bom_jlcpcb.csv", "cpl_jlcpcb.csv"):
            (self.project / "pcb_mfg" / name).write_bytes(b"x")
        (self.project / "pcb_mfg" / "circuit.json").write_text(json.dumps([{"type": "pcb_trace"}] * 7 + [{"type": "pcb_via"}] * 3))
        patch = mock.patch.object(studio_tools.pcb_gen, "_read_preflight", lambda *_: (not issues, list(issues)))
        patch.start()
        self.addCleanup(patch.stop)

    def generate(self, project, template=None, **_):
        self.made.append(template)
        self.carrier(f"t3_{template}")
        return {"ok": True, "packReady": True, "board": f"t3_{template}", "components": 11, "routedTraces": 5, "vias": 2}

    def top(self, selector):
        return self.page.js(f"document.querySelector({json.dumps(selector)}).getBoundingClientRect().top")

    def test_board_comes_before_the_template_form(self):
        page = self.page
        self.carrier(issues=["one", "two", "three", "<b>four</b>"])
        for width, height in ((390, 844), (1280, 800)):
            with self.subTest(width):
                page("size", width=width, height=height)
                self.addCleanup(page, "size", width=1100, height=720)
                self.open("pcb")
                page.wait("document.querySelector('#pcb-svg-shot img')?.naturalWidth > 0")
                text = page.js("document.getElementById('pcb-card').innerText")
                for words in ("t3_imu_servo_controller", "60.0 × 40.0 mm", "7 traces", "3 vias", "Review DRC/BOM", "one", "three", "+1 more", "Tap diagram"):
                    self.assertIn(words, text)
                self.assertEqual(page.js("document.querySelectorAll('#pcb-issues li b').length"), 0)
                self.assertFalse(page.js("document.getElementById('pcb-regen').open"))
                self.assertFalse(page.js("document.getElementById('pcb-gen-btn').checkVisibility()"))
                order = [self.top(s) for s in ("#pcb-card h3", "#pcb-issues", "#pcb-svg-shot", "#pcb-mfg-links a", "#ee-start", "#pcb-import", "#pcb-enclose", "#pcb-outline", "#pcb-regen")]
                self.assertEqual(order, sorted(order))
                heads = page.js("[...document.querySelectorAll('#drawer .tool-sec > h3')].map(h => h.firstChild.textContent.trim())")
                self.assertEqual(heads[1:3], ["Board Summary", "EasyEDA Pro"])
                self.assertTrue(page.js("[...document.querySelectorAll('#drawer .tool-sec')].at(-1).contains(document.getElementById('pcb-regen'))"))
                self.assertEqual(page.js("document.querySelector('#pcb-mfg-links a').download"), "INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip")
        self.assertTrue(page.js("document.getElementById('pcb-svg-shot').href.includes('pcb_layout.svg')"))

    def test_order_pack_needs_no_scrolling_on_a_phone(self):
        self.carrier()
        self.page("size", width=390, height=844)
        self.addCleanup(self.page, "size", width=1100, height=720)
        self.open("pcb")
        self.page.wait("document.querySelector('#pcb-svg-shot img')?.naturalWidth > 0")
        time.sleep(0.4)  # the sheet slides in
        self.assertTrue(self.page.js("""(() => { const box = document.querySelector('#drawer .drawer-scroll').getBoundingClientRect();
          return ['#pcb-card h3', '#pcb-svg-shot img', '#pcb-mfg-links a'].every(s => { const r = document.querySelector(s).getBoundingClientRect(); return r.top >= box.top && r.bottom <= box.bottom; }); })()"""))

    def test_other_board_is_replaced_only_after_a_second_click(self):
        page = self.page
        self.carrier()
        self.open("pcb")
        page.wait("document.querySelector('#pcb-tpl [value=from_the_engine]')")
        self.assertEqual(page.js("document.getElementById('pcb-tpl').value"), "imu_servo_controller")
        page("click", sel="#pcb-regen summary")
        page.js("document.getElementById('pcb-gen-enc').click()")
        pick = "(() => { const s = document.getElementById('pcb-tpl'); s.value = %s; s.dispatchEvent(new Event('change')); })()"
        label = "document.getElementById('pcb-gen-btn').textContent"
        page.js(pick % "'pwm_motor_controller'")
        page("click", sel="#pcb-gen-btn")
        self.assertEqual(page.js(label), "Overwrite current PCB?")
        self.assertIn("t3_imu_servo_controller", page.js("document.getElementById('pcb-gen-note').textContent"))
        # The second half of a double click, and another choice, are no confirmation.
        page.js("document.getElementById('pcb-gen-btn').dispatchEvent(new MouseEvent('click', { detail: 2, bubbles: true }))")
        page.js(pick % "'from_the_engine'")
        self.assertIn("Generate", page.js(label))
        page("click", sel="#pcb-gen-btn")
        page.wait(f"{label}.startsWith('Generate')", 8000)  # it is taken back by itself
        self.assertEqual(self.made, [])
        page.js(pick % "'pwm_motor_controller'")
        page("click", sel="#pcb-gen-btn")
        page("click", sel="#pcb-gen-btn")
        page.wait("!tools.job && tools.say")
        self.assertEqual(self.made, ["pwm_motor_controller"])
        self.assertIn("t3_pwm_motor_controller", page.js("document.getElementById('pcb-card').innerText"))
        # The same template again replaces nothing of somebody else.
        page("click", sel="#pcb-gen-btn")
        page.wait("!tools.job && tools.say")
        self.assertEqual(self.made, ["pwm_motor_controller"] * 2)

    def test_board_of_another_origin_preselects_no_template(self):
        page = self.page
        self.carrier("my_own_board")
        self.open("pcb")
        page("click", sel="#pcb-regen summary")
        self.assertEqual(page.js("[document.getElementById('pcb-tpl').value, document.getElementById('pcb-tpl').selectedOptions[0].textContent]"), ["", "Choose a template…"])
        page("click", sel="#pcb-gen-btn")
        self.assertIn("Choose a template first", page.js("document.getElementById('pcb-gen-note').textContent"))
        self.assertFalse(page.js("Boolean(tools.job)"))
        self.assertEqual(self.made, [])

    def test_form_is_open_without_a_board(self):
        page = self.page
        self.open("pcb")
        self.assertTrue(page.js("PCB_TEMPLATES.some(t => t.id === 'imu_servo_controller')"))
        page.wait("document.querySelector('#pcb-tpl [value=from_the_engine]')")
        self.assertIsNone(page.js("document.getElementById('pcb-card')"))
        self.assertTrue(page.js("document.getElementById('pcb-gen-btn').checkVisibility()"))
        self.assertEqual(page.js("document.getElementById('pcb-tpl').value"), "pwm_motor_controller")

    def test_offline_page_shows_the_board_and_offers_the_kit_first(self):
        page = self.page
        self.carrier()
        target = Path(export_preview(self.project)["html"])
        # A build puts its kit into the page like this.
        mark = '<script id="scene-data"'
        kit = '<script id="archive" type="application/octet-stream">a2l0</script>'
        target.write_text(target.read_text("utf-8").replace(mark, f"{kit}\n{mark}", 1), "utf-8")
        page("goto", url=target.as_uri() + "?tab=pcb")
        page.wait("document.querySelector('#pcb-svg-shot img')?.naturalWidth > 0")
        self.assertTrue(page.js("document.getElementById('pcb-svg-shot').href.startsWith('blob:')"))
        self.assertLess(self.top("#pcb-svg-shot"), self.top("#pcb-regen"))
        page("click", sel="[data-tab=build]")
        page("click", sel="#btn-dl-menu")
        self.assertEqual(page.js("document.querySelector('#dl-menu > *').id"), "dl-offline-kit")
        self.assertGreater(page.js("document.querySelectorAll('#dl-menu .disabled').length"), 0)

    def simulated(self, verdict, board="t3_imu_servo_controller", kind="pcb_power",
                  label="Power rail short: R_J <b>(0)</b> bridges 5 V and 0 V", check="power_short"):  # fmt: skip
        checks = [{"id": check, "status": verdict, "label": label}]
        (self.project / "circuit_sim.json").write_text(json.dumps({
            "ok": True, "kind": kind, "engine": "ngspice", "board": board, "verdict": verdict, "checks": checks,
            "params": {"supplyV": 5, "loadDuty": 40}, "metrics": {}, "channels": [], "waveforms": {}}))  # fmt: skip

    def test_failed_circuit_takes_the_place_of_pack_ready(self):
        page = self.page
        self.carrier()
        pill = "document.getElementById('pcb-gen-state').textContent"
        alarm = "document.getElementById('pcb-circuit-alarm')"
        ready = "tools.pcbGen?.generated"
        self.addCleanup(page, "size", width=1100, height=720)
        for width in (1280, 390):
            with self.subTest(width):
                page("size", width=width, height=844)
                self.simulated("fail")
                self.open("pcb")
                page.wait(ready)
                self.assertEqual(page.js(pill), "Circuit Fail — Do not order")
                self.assertTrue(page.js("document.getElementById('pcb-gen-state').classList.contains('bad')"))
                self.assertNotIn("Pack Ready", page.js("document.getElementById('pcb-card').innerText"))
                text = page.js(f"{alarm}.innerText")
                for words in ("Electrical simulation failed", "R_J <b>(0)</b> bridges", "Review the Circuit tab before ordering JLCPCB fabrication"):
                    self.assertIn(words, text)
                self.assertEqual(page.js("document.querySelectorAll('#pcb-mfg-links a').length"), 5)
                self.assertTrue(page.js("(() => { const d = document.querySelector('#drawer .drawer-scroll'); return d.scrollWidth <= d.clientWidth; })()"))
        page("click", sel="#pcb-see-circuit")
        self.assertEqual(page.js("[activeTab, tools.cirMode, document.querySelector('.cir-head .state-pill').textContent]"), ["circuit", "pcb", "FAIL"])

    def test_shorted_supply_says_do_not_power_the_board(self):
        page = self.page
        label = "SHORT CIRCUIT — do not power this board. Power rail short: U1.4 (GND), U2.3 (5V)"
        alarm = "document.getElementById('pcb-circuit-alarm').innerText"
        self.addCleanup(page, "size", width=1100, height=720)
        for version, title, words, pill in (
            ("v002", "Shorted stand", ["SHORT CIRCUIT — do not power or order this board", label], "Circuit Fail — Do not order"),
            ("v003", "短絡したスタンド", ["電源が短絡しています。通電・発注しないでください", "短絡箇所: U1.4 (GND), U2.3 (5V)"], "回路エラー — 通電・発注禁止"),
        ):
            publish(self.project, version, title=title)
            self.carrier()
            self.simulated("fail", label=label)
            for width in (1280, 390):
                with self.subTest(title, width=width):
                    page("size", width=width, height=844)
                    self.open("pcb")
                    page.wait("tools.pcbGen?.generated")
                    text = page.js(alarm)
                    for w in words:
                        self.assertIn(w, text)
                    self.assertEqual(page.js("document.getElementById('pcb-gen-state').textContent"), pill)
                    self.assertTrue(page.js("(() => { const d = document.querySelector('#drawer .drawer-scroll'); return d.scrollWidth <= d.clientWidth; })()"))
        self.assertNotIn("SHORT CIRCUIT", page.js(alarm))
        page("click", sel="#pcb-see-circuit")
        self.assertIn("電源が短絡しています", page.js("document.getElementById('cir-out').innerText"))
        # A failure of another kind is no short.
        self.simulated("fail", label="Rail too low", check="rail_3v3")
        page("click", sel="[data-tab=pcb]")
        page.wait("DATA.order.shorted === false")
        self.assertNotIn("短絡", page.js(alarm))
        self.assertIn("Rail too low", page.js(alarm))

    def test_order_links_of_both_tabs_follow_the_circuit(self):
        page = self.page
        self.carrier()
        self.simulated("pass")
        build = "(() => { const a = [...document.querySelectorAll('#dl-menu a')].find(a => a.href.endsWith('jlcpcb_order_pack.zip')); return [a.className.split(' ').filter(Boolean).slice(1), a.querySelector('b').textContent]; })()"
        board = "(() => { const a = document.querySelector('#pcb-mfg-links a'); return [a.classList.contains('blocked'), a.textContent]; })()"
        good, bad = "JLCPCB Order Pack (ZIP)", "⚠️ Circuit Fail — Do not order (Inspect ZIP)"
        self.open("build")
        page.wait("tools.simAskedAt > 0")
        self.assertEqual(page.js(build), [["primary"], good])
        self.simulated("fail")  # by the agent, while this tab stays open
        page("click", sel="#btn-dl-menu")
        page.wait("DATA.order.state === 'circuit_failed'")
        self.assertEqual(page.js(build), [["blocked"], bad])
        self.assertIn("SHORT CIRCUIT", page.js("[...document.querySelectorAll('#dl-menu a')].find(a => a.href.endsWith('jlcpcb_order_pack.zip')).querySelector('span').textContent"))
        self.assertEqual(page.js("[...document.querySelectorAll('#dl-menu a')].find(a => a.href.endsWith('jlcpcb_order_pack.zip')).getAttribute('download')"), "INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip")
        page("click", sel="[data-tab=pcb]")
        page.wait("tools.pcbGen?.generated")
        self.assertEqual(page.js(board), [True, bad])
        self.assertEqual(page.js("[...document.querySelectorAll('#pcb-mfg-links a:not([href*=kicad])')].map(a => a.getAttribute('download').startsWith('INSPECT_ONLY_DO_NOT_ORDER_'))"), [True] * 4)
        self.assertEqual(page.js("document.querySelector('#pcb-mfg-links a').getAttribute('download')"), "INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip")
        res = urllib.request.urlopen(f"{self.url}artifact/pcb_mfg/jlcpcb_order_pack.zip")
        self.assertIn("INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip", res.headers.get("Content-Disposition", ""))
        res.close()
        self.simulated("pass")
        res = urllib.request.urlopen(f"{self.url}artifact/pcb_mfg/jlcpcb_order_pack.zip")
        self.assertIn("jlcpcb_order_pack.zip", res.headers.get("Content-Disposition", ""))
        self.assertNotIn("INSPECT_ONLY", res.headers.get("Content-Disposition", ""))
        res.close()
        # Somebody repairs the board and simulates it on this page.
        page.js("callTool('/circuit/status')")
        self.assertEqual(page.js(board), [False, good])
        self.assertEqual(page.js("document.querySelector('#pcb-mfg-links a').getAttribute('download')"), "jlcpcb_order_pack.zip")
        page("click", sel="[data-tab=build]")
        self.assertEqual(page.js(build), [["primary"], good])
        self.assertEqual(page.js("[...document.querySelectorAll('#dl-menu a')].find(a => a.href.endsWith('jlcpcb_order_pack.zip')).getAttribute('download')"), "jlcpcb_order_pack.zip")

    def test_labels_are_japanese_for_a_japanese_model(self):
        page = self.page
        publish(self.project, "v002", title="卓上スタンド")
        seen = "document.getElementById('drawer').innerText"
        self.open("pcb")
        page.wait("document.getElementById('pcb-gen-state').textContent === '準備OK'")
        for words in ("PCB と JLCPCB データを生成", "取り込んでビルド", "ケースを生成してビルド"):
            self.assertIn(words, page.js(seen))
        self.carrier()
        self.open("pcb")
        page.wait("document.getElementById('pcb-gen-state').textContent === '発注準備OK（回路は未検証）'")
        self.simulated("pass")
        self.open("pcb")
        page.wait("document.getElementById('pcb-gen-state').textContent === '発注準備OK'")
        self.carrier(issues=["bad"])
        page.js("callTool('/pcb/status')")
        self.assertEqual(page.js("document.getElementById('pcb-gen-state').textContent"), "DRC/BOM を確認")
        self.open("circuit")
        page("click", sel="[data-cmode=pcb]")
        self.assertIn("基板の電源系統をシミュレート", page.js(seen))
        self.open("firmware")
        self.assertIn("コンパイルして書き込み", page.js(seen))
        self.open("sculta")
        self.assertIn("実行してビルド", page.js(seen))
        self.open("build")
        self.assertIn("4 面図 PNG", page.js(seen))

    def test_pack_stays_ready_unless_its_own_circuit_failed(self):
        page = self.page
        self.carrier()
        pill = "document.getElementById('pcb-gen-state').textContent"
        unverified = "Pack Ready — circuit unverified"
        for case, words in ((None, unverified), (("pass",), "Pack Ready"), (("warn",), "Pack Ready"),
                            (("fail", "another_board"), unverified)):
            with self.subTest(case):
                if case:
                    self.simulated(*case)
                self.open("pcb")
                page.wait("tools.pcbGen?.generated")
                self.assertEqual(page.js(pill), words)
                self.assertFalse(page.js("DATA.order.blocked"))
                self.assertTrue(page.js("document.getElementById('pcb-circuit-alarm').hidden"))

    def test_circuit_result_that_arrives_later_reaches_the_pcb_tab(self):
        page = self.page
        self.carrier()
        self.simulated("pass")
        self.open("pcb")
        page.wait("tools.pcbGen?.generated")
        pill = "document.getElementById('pcb-gen-state').textContent"
        self.assertEqual(page.js(pill), "Pack Ready")
        self.simulated("fail")  # by the agent, while the page stays open
        page("click", sel="[data-tab=circuit]")
        page("click", sel="[data-tab=pcb]")
        page.wait(f"{pill}.startsWith('Circuit Fail')")
        # A motor that runs well says nothing about the board.
        page.js("circuitDone('motor', '', { kind: 'motor_driver', verdict: 'pass', netlist: '' })")
        self.assertTrue(page.js(f"{pill}.startsWith('Circuit Fail')"))
        page("click", sel="#pcb-see-circuit")
        self.assertEqual(page.js("[document.querySelector('.cir-head .state-pill').textContent, document.getElementById('cir-duty').value, document.getElementById('cir-stale').hidden]"), ["FAIL", "40", True])

    def test_failed_board_stays_blocked_after_a_motor_run_and_a_reload(self):
        page = self.page
        self.carrier()
        self.simulated("fail")
        motor = {"ok": True, "kind": "motor_driver", "verdict": "pass", "checks": [], "metrics": {}, "params": {},
                 "channels": [], "waveforms": {}, "netlist": ""}
        studio_tools.circuit._save_last(self.project, motor)
        self.open("pcb")
        page.wait("tools.pcbGen?.generated && tools.boardSim")
        self.assertEqual(page.js("document.getElementById('pcb-gen-state').textContent"), "Circuit Fail — Do not order")
        page("click", sel="#pcb-see-circuit")
        self.assertEqual(page.js("[tools.cirMode, document.querySelector('.cir-head .state-pill').textContent]"), ["pcb", "FAIL"])
        with urllib.request.urlopen(f"{self.url}artifact/pcb_mfg/gerbers.zip") as res:
            self.assertIn("INSPECT_ONLY_DO_NOT_ORDER_gerbers.zip", res.headers["Content-Disposition"])

    def test_supply_is_sent_only_after_somebody_typed_it(self):
        page = self.page
        self.carrier()
        self.simulated("pass")
        self.open("circuit")
        page("click", sel="[data-cmode=pcb]")
        page.js("(() => { window.sent = []; runTool = async (label, path, body) => { sent.push(body); return null; }; })()")
        field = "document.getElementById('cir-v')"
        self.assertEqual(page.js(f"[{field}.value, {field}.placeholder]"), ["", "Auto"])
        page("click", sel="#cir-pcb")
        for value in ("5", ""):
            page.js(f"(() => {{ {field}.value = '{value}'; for (const e of ['input', 'change']) {field}.dispatchEvent(new Event(e, {{ bubbles: true }})); }})()")
            page("click", sel="#cir-pcb")
        self.assertEqual(page.js("sent"), [{"loadDuty": 40}, {"supplyV": 5, "loadDuty": 40}, {"loadDuty": 40}])

    def test_waveform_legend_names_its_value(self):
        page = self.page
        page("size", width=390, height=844)
        self.addCleanup(page, "size", width=1100, height=720)
        self.open("circuit")
        found = page.js("""(() => { const out = document.getElementById('cir-out');
          out.innerHTML = circuitMetricsHtml({ kind: 'pcb_power', verdict: 'warn', params: {}, checks: [], metrics: { avgCurrentMa: 386.9, peakCurrentMa: 594 },
            channels: [['vBus', 'V_bus', 'V'], ['v3v3', 'V_3V3', 'V'], ['iBusMa', 'I_bus', 'mA']].map(([key, label, unit]) => ({ key, label, unit, color: '#fff' })),
            waveforms: { tMs: [0, 1, 2], vBus: [5, 5, 4.9], v3v3: [0, 3.3, 3.3], iBusMa: [594, 500, 1.2] } });
          const leg = out.querySelector('.scope-leg');
          return [[...leg.children].map(s => s.textContent.trim()), leg.scrollWidth <= leg.clientWidth, [...leg.children].every(s => s.offsetHeight < 20)]; })()""")
        self.assertEqual(found, [["V_bus end 4.9V", "V_3V3 end 3.3V", "I_bus end 1.2mA"], True, True])

    def test_circuit_shows_only_what_the_board_has(self):
        self.open("circuit")
        show = """(() => { const d = document.createElement('div'); d.innerHTML = circuitMetricsHtml({ kind: 'pcb_power', verdict: 'pass', params: {},
          detected: { ldo: %s, usb: false }, assumptions: %s, checks: [],
          metrics: { vBusAvgV: 5, v3v3AvgV: %s, v3v3MinV: %s, avgCurrentMa: 388.5, peakCurrentMa: 400, ldoLossMw: %s } }); return d.textContent; })()"""
        bare = self.page.js(show % ("false", '["U9 <b>is not modelled</b>"]', "'—'", "'—'", "0"))
        for words in ("— V", "3.3V", "LDO", "USB"):
            self.assertNotIn(words, bare)
        self.assertIn("388.5 / 400 mA", bare)
        self.assertIn("U9 <b>is not modelled</b>", bare)
        full = self.page.js(show % ("true", "[]", "3.3", "3.2", "120"))
        self.assertIn("3.3 V (min 3.2 V)", full)
        self.assertIn("120 mW", full)
        self.assertNotIn("Assumed", full)


class PhoneTest(BrowserCase):
    def setUp(self):
        super().setUp()
        self.page("size", width=390, height=844)
        self.addCleanup(self.page, "size", width=1100, height=720)

    def test_long_tab_names_are_cut_short(self):
        self.open("editor")
        self.page.js("(() => { DATA.studies[0].label = '50 N pressed on the rim of the lower half'; document.getElementById('tabstrip').replaceChildren(); buildTabs(); })()")
        width, title, text = self.page.js("(() => { const b = document.querySelector('[data-tab=study-1]'); return [b.querySelector('.nt-label').offsetWidth, b.title, b.textContent]; })()")
        self.assertLessEqual(width, 160)
        self.assertEqual((title, text), ("50 N pressed on the rim of the lower half",) * 2)

    def test_note_leaves_the_tapped_point_free(self):
        self.open("editor")
        for x, y in ((165, 330), (20, 60), (380, 700), (200, 20)):
            with self.subTest((x, y)):
                box = self.page.js(f"""(() => {{ const r = canvas.getBoundingClientRect(); openNotePop({{ clientX: r.left + {x}, clientY: r.top + {y} }}, null);
                  const p = document.getElementById('note-pop').getBoundingClientRect(); return [p.left - r.left, p.top - r.top, p.right - r.left, p.bottom - r.top, r.width, r.height]; }})()""")
                self.assertTrue(box[3] <= y - 12 or box[1] >= y + 12, box)
                self.assertTrue(box[0] >= 0 and box[1] >= 0 and box[2] <= box[4] and box[3] <= box[5], box)

    def test_step_strip_opens_the_steps(self):
        page = self.page
        self.open("build")
        page.js("(() => { DATA.steps[2].text = 'とても長い手順です。'.repeat(20); buildMode = 'assembly'; setBuildStep(2); })()")
        page("click", sel="#ms-next")
        page("click", sel="#ms-prev")
        self.assertFalse(page.js("drawerOpen"))
        page("click", sel="#mob-step-strip .ms-v")
        self.assertTrue(page.js("drawerOpen && !document.getElementById('drawer').classList.contains('hidden')"))
        gap = page.js("document.querySelector('.step-card.active').getBoundingClientRect().top - document.querySelector('#drawer .drawer-scroll').getBoundingClientRect().top")
        self.assertTrue(0 <= gap < 20, gap)

    def test_pin_banner_is_hidden_on_the_print_bed(self):
        page = self.page
        self.open("editor")
        page.js("setPins([{ n: 1, id: null, part: 'case', label: 'Case', point: [0, 0, 4], text: 'a' }])")
        hidden = "document.getElementById('pin-pill').hidden"
        self.assertFalse(page.js(hidden))
        page("click", sel="[data-tab=build]")
        self.assertTrue(page.js(hidden))
        page("click", sel="[data-build=assembly]")
        self.assertFalse(page.js(hidden))

    def test_advice_fits_the_step(self):
        self.open("build")
        advice = self.page.js("""[{ text: 'Print the five parts', parts: ['case', 'crank'] }, { text: '5 つの部品を印刷する', parts: ['crank'] },
          { text: 'Drop the pad into the cup', parts: ['case'] }, { text: 'Print the crank and slide it onto the axle', parts: ['crank'] }].map(stepAdvice)""")
        self.assertEqual(["rotation" in a for a in advice], [False, False, False, True])


class CutOnlyTest(BrowserCase):
    """Build it of the rack example: four sheet parts and nothing to print."""

    SIZES = ((390, 844), (720, 520), (1440, 900))

    def prepare(self):
        shutil.copyfile(EXAMPLES / "rack.py", self.project / "design.py")
        build(self.project)

    def view(self):
        """The camera, the free part of the stage, where the parts are on it, and how much of the stage is not background."""
        return self.page.js("""new Promise(done => requestAnimationFrame(() => requestAnimationFrame(() => {
          const w = canvas.clientWidth, h = canvas.clientHeight, { left, top, right, bottom } = freeArea();
          const vp = M4.mul(M4.persp(FOV, w / h, 0.5, 99999), M4.lookAt(getEye(), cam.target, [0,0,1]));
          const at = DATA.parts.flatMap(p => { const [a, b] = p.bounds; return [0,1,2,3,4,5,6,7].map(i => project2D(vp, [i & 1 ? a[0] : b[0], i & 2 ? a[1] : b[1], i & 4 ? a[2] : b[2]], w, h)); });
          const px = new Uint8Array(4 * canvas.width * canvas.height);
          gl.readPixels(0, 0, canvas.width, canvas.height, gl.RGBA, gl.UNSIGNED_BYTE, px);
          let wood = 0; // the boards are light brown, the mat and the background are dark
          for (let i = 0; i < px.length; i += 4) if (px[i] > 110 && px[i] > px[i + 2] + 30) wood++;
          done({ cam: [cam.dist, ...cam.target], area: [left, top, right, bottom], hidden: at.some(p => !p), wood: wood / (px.length / 4),
            box: [Math.min(...at.map(p => p?.[0])), Math.min(...at.map(p => p?.[1])), Math.max(...at.map(p => p?.[0])), Math.max(...at.map(p => p?.[1]))] });
        })))""")

    def assert_framed(self):
        seen = self.view()
        self.assertTrue(all(isinstance(x, (int, float)) and abs(x) < 2000 for x in seen["cam"]), seen)
        self.assertFalse(seen["hidden"], seen)
        (left, top, right, bottom), (x0, y0, x1, y1) = seen["area"], seen["box"]
        self.assertTrue(left - 2 <= x0 and top - 2 <= y0 and x1 <= right + 2 and y1 <= bottom + 2, seen)
        self.assertGreater(x1 - x0, 0.3 * (right - left), seen)
        self.assertGreater(seen["wood"], 0.02, seen)

    def test_parts_are_in_view(self):
        page = self.page
        self.addCleanup(page, "size", width=1100, height=720)
        for width, height in self.SIZES:
            with self.subTest(width):
                page("size", width=width, height=height)
                self.open("build")
                self.assertEqual(page.js("[printParts.length, cutParts.length, buildMode]"), [0, 4, "assembly"])
                self.assert_framed()
                for view in ("top", "front", "iso"):
                    page.js("(() => { cam.target = [900, -900, 700]; cam.dist = 6000; })()")
                    page("click", sel="#btn-reset-view")
                    page("click", sel=f"[data-view={view}]")
                    self.assert_framed()
                page("click", sel="#b-next")
                self.assert_framed()

    def test_empty_print_bed_keeps_a_finite_camera(self):
        self.addCleanup(self.page, "size", width=1100, height=720)
        for width, height in self.SIZES:
            with self.subTest(width):
                self.page("size", width=width, height=height)
                self.open("build")
                self.page.js("(() => { buildMode = 'bed'; setView('iso'); })()")
                seen = self.view()["cam"]
                self.assertTrue(all(isinstance(x, (int, float)) and abs(x) < 2000 for x in seen), seen)
                # The middle of the bed, not a point far beside it.
                self.assertTrue(self.page.js("cam.target[0] > 0 && cam.target[0] < bedW && cam.target[1] > 0 && cam.target[1] < bedD"), seen)

    def test_cut_files_instead_of_plates(self):
        page = self.page
        self.open("build")
        files = [d for d in page.js("DATA.downloads") if d["group"] == "cut"]
        self.assertEqual({(d["part"], d["format"]) for d in files},
                         {(p, f) for p in ("rail0", "rail1", "panel0", "panel1") for f in ("DXF", "SVG", "PDF")})  # fmt: skip
        self.assertIn("Cut Profile · Front long board (DXF)", [d["label"] for d in files])
        starts = {"DXF": b"  0\nSECTION", "SVG": b"<svg", "PDF": b"%PDF"}
        for d in files:
            code, body = self.ask("GET", d["url"])
            self.assertEqual(code, 200, d)
            self.assertTrue(body.replace(b"\r\n", b"\n").startswith(starts[d["format"]]), (d, body[:20]))
        kit = next(d for d in page.js("DATA.downloads") if d["path"] == "kit.zip")
        self.assertEqual(kit["desc"], "4 cut parts, STEP, BOM & guide")

        text = page.js("document.getElementById('drawer').textContent + document.getElementById('dock-wrap').textContent")
        self.assertIn("Laser / CNC cut", text)
        self.assertIn("4 cut parts", text)
        self.assertNotRegex(text, r"\bplates?\b|Print bed|0 parts")
        page("click", sel="#btn-dl-menu")
        self.assertEqual(page.js("[...document.querySelectorAll('#dl-menu .cut-files')].map(q => [...q.children].map(a => a.textContent).join())"), ["DXF,SVG,PDF"] * 4)
        page("click", sel="#btn-dl-menu")
        page("click", sel="[data-phase=cut]")
        self.assertEqual(page.js("document.querySelectorAll('#drawer [data-jump-step] .cut-files a').length"), 12)
        self.assertTrue(page.js("document.querySelector('[data-phase=cut]').classList.contains('active')"))
        page("click", sel="[data-phase=assembly]")
        self.assertEqual(page.js("document.querySelectorAll('.step-card').length"), 3)


class FakeFirmware:
    """The simulated chip without a compiler. A step takes a moment, as with the electrical check."""

    PNG = "data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg=="
    CRASHED = "The firmware crashed (signal 11)"

    def __init__(self):
        self.steps, self.crash_step, self.crash_flash, self.page = [], False, False, 0
        self.held = {}

    def status(self, project=None):
        return {"ok": True, "available": True, "language": "c", "languages": {"c": True, "rust": True}, "codes": {"c": "x"},
                "starters": {"c": "x"}, "code": "x", "source": "inputs/firmware.c", "compiled": True, "flashed": True,
                "lastState": None}  # fmt: skip

    def state(self, serial=()):
        gpio = {name: 0 if self.held.get(name) else 1 for name in ("btn_a", "btn_b", "btn_action")}
        return {"ok": True, "gpio": {**gpio, "led": [0, 0, 0], "backlightPct": 80}, "serial": list(serial), "screenPng": self.PNG}

    def flash(self, project, **_):
        if self.crash_flash:
            return {"ok": False, "compiled": True, "language": "c", "error": self.CRASHED, "diagnostics": self.CRASHED}
        return {"ok": True, "compiled": True, "language": "c", "compileMs": 3, "state": self.state(["[boot] #1"])}

    def step(self, project, *, buttons=None, touch=None, dt_ms=60, encoder_delta=0, **_):
        time.sleep(0.12)
        self.steps.append({"buttons": buttons, "touch": touch, "dt": dt_ms, "dial": encoder_delta, "at": time.monotonic()})
        if self.crash_step:
            return {"ok": False, "error": self.CRASHED}
        lines = []
        if buttons["btn_b"] and not self.held.get("btn_b"):
            self.page += 1
            lines = [f"page {self.page}"]
        self.held = dict(buttons)
        return self.state(lines)

    def close(self, project):
        pass


class FirmwareTest(BrowserCase):
    """The Firmware tab. Real programs are compiled in `test_firmware`."""

    def setUp(self):
        self.chip = FakeFirmware()
        for owner, name, value in (
            (studio_tools, "firmware_mod", self.chip),
            (studio_tools.Tools, "_elec_from_gpio", lambda *_: None),
        ):
            patch = mock.patch.object(owner, name, value)
            patch.start()
            self.addCleanup(patch.stop)
        super().setUp()

    def ready(self):
        self.open("firmware")
        self.page.wait("tools.fwState && !tools.job && !tools.fwBusy && !document.querySelector('[data-fwbtn=btn_b]').disabled")

    def idle(self):
        """Every input arrived. Ticks may still come."""
        self.page.wait("!fwQueue.length && !tools.fwBusy", 20000)

    def inputs(self, key):
        """The states of one button in order, without repetitions."""
        states = [step["buttons"][key] for step in self.chip.steps]
        return [b for a, b in zip([0, *states], states) if a != b]

    def test_rapid_clicks_never_lose_a_release(self):
        page = self.page
        self.ready()
        page.js("document.querySelector('[data-fwbtn=btn_b]').scrollIntoView({ block: 'center' })")
        x, y = page.js("(() => { const r = document.querySelector('[data-fwbtn=btn_b]').getBoundingClientRect(); return [r.left + r.width / 2, r.top + r.height / 2]; })()")
        page("mouse", do="move", args=[x, y])
        for _ in range(6):
            page("mouse", do="down", args=[])
            time.sleep(0.03)
            page("mouse", do="up", args=[])
            time.sleep(0.03)
        self.idle()
        self.assertEqual(self.inputs("btn_b"), [1, 0] * 6)
        self.assertEqual(self.chip.page, 6)
        self.assertEqual(page.js("Object.values(fwLive.pressedBtns)"), [0, 0, 0])
        page.wait("document.getElementById('fw-gpio').innerText.includes('BTN_B:HI')")
        # Every line of the program stays readable, not only those of the last step.
        self.assertIn("page 1\n", page.js("document.getElementById('fw-serial').textContent + '\\n'"))

    def test_release_after_the_button_is_gone(self):
        page = self.page
        self.ready()
        page("hover", sel="[data-fwbtn=btn_a]")
        page("mouse", do="down", args=[])
        page.js("renderDrawer()")
        page("mouse", do="up", args=[])
        self.idle()
        self.assertEqual(self.inputs("btn_a"), [1, 0])

    def test_touch_and_dial_keep_their_order(self):
        self.ready()
        self.idle()
        self.chip.steps.clear()
        self.page.js("""(() => {
          stepFirmwareLive({ touch: { x: 1, y: 1, down: 1 } });
          for (let x = 2; x < 60; x++) stepFirmwareLive({ touch: { x, y: 1, down: 1 }, checkElectrical: false });
          stepFirmwareLive({ touch: { x: 60, y: 1, down: 0 } });
          stepFirmwareLive({ encoderDelta: 1, checkElectrical: false });
          stepFirmwareLive({ encoderDelta: -1, checkElectrical: false });
        })()""")
        self.idle()
        steps = [s for s in self.chip.steps if s["dt"] == 60]
        touches = [(s["touch"]["x"], s["touch"]["down"]) for s in steps[:3]]
        self.assertEqual(touches, [(1, 1), (59, 1), (60, 0)])
        self.assertEqual([s["dial"] for s in steps], [0, 0, 0, 1, -1])

    def test_time_goes_on_only_while_somebody_looks(self):
        page = self.page
        self.ready()
        self.chip.steps.clear()
        wait_for(lambda: len(self.chip.steps) >= 5, 6, "ticks")
        gaps = np.diff([s["at"] for s in self.chip.steps])
        self.assertGreater(gaps.min(), 0.2)
        self.assertTrue(all(100 <= s["dt"] <= 500 and s["dial"] == 0 for s in self.chip.steps[1:]))

        def still():
            time.sleep(0.5)
            before = len(self.chip.steps)
            time.sleep(1.0)
            self.assertEqual(len(self.chip.steps), before)

        page("click", sel="[data-tab=editor]")
        still()
        page("click", sel="[data-tab=firmware]")
        wait_for(lambda n=len(self.chip.steps): len(self.chip.steps) > n + 1, 4, "ticks after coming back")
        hide = "(() => {{ Object.defineProperty(document, 'hidden', {{ configurable: true, get: () => {} }}); document.dispatchEvent(new Event('visibilitychange')); }})()"
        page.js(hide.format("true"))
        still()
        page.js(hide.format("false"))
        wait_for(lambda n=len(self.chip.steps): len(self.chip.steps) > n + 1, 4, "ticks after the page is visible again")

    def test_runtime_error_is_no_compile_error(self):
        page = self.page
        self.ready()
        say = "document.getElementById('tool-say').innerText"
        self.chip.crash_flash = True
        page("click", sel="#fw-flash")
        page.wait("tools.fwCrash && !tools.job")
        self.assertIn("Runtime error · C", page.js(say))
        self.assertIn(FakeFirmware.CRASHED, page.js(say))
        self.assertNotRegex(page.js(say), "compile error|keeps running")
        self.assertEqual(page.js("document.getElementById('fw-state').textContent"), "Runtime error · C")
        self.chip.steps.clear()
        time.sleep(1.0)
        self.assertEqual(self.chip.steps, [], "a chip that is off has no ticks")
        # A new start that works clears the message.
        self.chip.crash_flash = False
        page("click", sel="#fw-reset")
        page.wait("!tools.fwCrash && document.getElementById('tool-say').hidden")
        # A program may also crash later, on an input.
        self.chip.crash_step = True
        page("click", sel="#fw-enc-r")
        page.wait(f"{say}.includes('Runtime error · C')")
        self.assertIn(FakeFirmware.CRASHED, page.js(say))

    def test_pinch_is_no_tap_on_the_3d_screen(self):
        page = self.page
        publish(self.project, "v002", {**PARTS, "tft_screen": (box((44, 29, 2), (0, 0, 24)), part("tft_screen", bed=1))})
        self.ready()
        self.assertEqual(page.js("screenPart?.id"), "tft_screen")
        sent = lambda: [s["touch"]["down"] for s in self.chip.steps]  # noqa: E731

        def fingers(kind, *points):
            page("touch", type=kind, points=points)

        def quiet():
            time.sleep(0.4)  # longer than the page waits for a second finger
            self.idle()

        def middle():
            """Looks at the screen from above. The next frame still moves the model beside the panel."""
            page.js("new Promise(done => { setView('top'); requestAnimationFrame(() => requestAnimationFrame(() => done(null))); })")
            x, y = self.screen([0, 0, 25])
            for at in (x - 30, x, x + 30):
                self.assertEqual(page.js(f"pickSurface({{ clientX: {at}, clientY: {y} }})?.part.id"), "tft_screen")
            self.idle()
            self.chip.steps.clear()
            return x, y

        x, y = middle()
        before = page.js("cam.dist")
        fingers("touchStart", [x - 30, y])
        fingers("touchStart", [x - 30, y], [x + 30, y])
        for d in (40, 55, 70):
            fingers("touchMove", [x - d, y], [x + d, y])
        fingers("touchEnd", [x - 70, y])
        fingers("touchMove", [x - 60, y + 10])
        fingers("touchEnd")
        quiet()
        self.assertLess(page.js("cam.dist"), before * 0.7, "the pinch zooms in")
        self.assertNotIn(1, sent())

        # A finger that already pressed lets go when the second one arrives, and nothing jumps to the second one.
        x, y = middle()
        fingers("touchStart", [x - 30, y])
        page.wait("fwLive.touchDown")
        place = page.js("[fwLive.touchX, fwLive.touchY]")
        fingers("touchStart", [x - 30, y], [x + 30, y])
        fingers("touchEnd")
        quiet()
        self.assertEqual([b for a, b in zip([0, *sent()], sent()) if a != b], [1, 0])
        self.assertEqual({(s["touch"]["x"], s["touch"]["y"]) for s in self.chip.steps if s["touch"]["down"]}, {tuple(place)})

        # One short tap still counts.
        self.chip.steps.clear()
        fingers("touchStart", [x, y])
        fingers("touchEnd")
        quiet()
        self.assertEqual([b for a, b in zip([0, *sent()], sent()) if a != b], [1, 0])

    def test_only_a_display_is_a_touchscreen(self):
        self.ready()
        found = """(() => { const box = (w, h) => [[0, 0, 0], [w, h, 2]];
          return [['comp_J_TFT', 9.32, 1.7], ['comp_J_TFT', 30, 20], ['port_OLED', 30, 20], ['lcd_pin_header', 30, 12], ['tft_connector', 30, 12],
            ['oled', 6, 4], ['display_stand', 80, 60], ['tft_screen', 44, 29], ['comp_OLED1', 14, 8], ['lcd', 8, 30]]
            .filter(([id, w, h]) => isDisplay({ id, label: id, bounds: box(w, h) })).map(([id]) => id); })()"""
        self.assertEqual(self.page.js(found), ["tft_screen", "comp_OLED1", "lcd"])
        # This model has none, so nothing may send anybody to a 3D screen.
        self.assertIsNone(self.page.js("screenPart"))
        self.assertNotIn("3D", self.page.js("document.getElementById('drawer').innerText"))
        self.assertEqual(self.page.js("whereToTouch()"), "Use the screen and buttons in this panel.")


class ParameterTest(BrowserCase):
    """The sliders of the Editor with a real design, from the page to the next `step`."""

    DESIGN = """import cadquery as cq
def build(d):
    d.title = "Hook"
    width = d.param("width", 40, 20, 80, label="Width")
    holes = d.param("holes", 2, 1, 4, label="Number of the holes that take the screws", unit="", integer=True)
    d.part("base", cq.Workplane().box(width, 30, 6).faces(">Z").workplane().rarray(6, 1, holes, 1).hole(3))
"""

    def prepare(self):
        (self.project / "design.py").write_text(self.DESIGN, "utf-8")

    def settings(self):
        return json.loads((self.project / "settings.json").read_text())

    def slide(self, key, value):
        self.page.js(f"""(() => {{ const s = document.querySelector('[data-param={key}]'); s.value = {value};
          for (const kind of ['input', 'change']) s.dispatchEvent(new Event(kind, {{ bubbles: true }})); }})()""")

    def outputs(self):
        return self.page.js("[...document.querySelectorAll('.param-row output')].map(o => o.textContent)")

    def test_slider_reaches_the_next_step(self):
        page = self.page
        self.open("editor")
        self.assertEqual(self.outputs(), ["40 mm", "2"])
        self.slide("width", 55.5)
        self.assertEqual(self.outputs()[0], "55.5 mm")
        wait_for((self.project / "settings.json").is_file, what="saved value")
        self.slide("width", 60)
        self.slide("holes", 3)
        wait_for(lambda: self.settings() == {"params": {"width": 60, "holes": 3}, "pinned": ["holes", "width"]}, what="three moves")
        (width, holes) = self.live.inbox()
        self.assertEqual([width[k] for k in ("kind", "key", "label", "value", "was")], ["param", "width", "Width", 60, 40])
        self.assertEqual((holes["key"], holes["value"], holes["was"]), ("holes", 3, 2))
        # The model on the page is older now. After reloading it has the new size, and so does the next step.
        page.wait("!document.getElementById('btn-reload').hidden")
        self.open("editor")
        self.assertEqual((self.outputs(), page.js("Math.round(DATA.size[0])")), (["60 mm", "3"], 60))
        self.assertEqual(step.step(self.project)["pinned"], {"holes": 3, "width": 60})
        self.slide("width", 40)
        wait_for(lambda: self.settings()["params"]["width"] == 40, what="default again")
        self.assertEqual(step.step(self.project)["pinned"], {"holes": 3})

    def test_built_project_keeps_the_saved_value(self):
        pipeline.build(self.project)
        self.post("/param", key="width", value=70)
        self.open("editor")
        self.assertEqual((self.outputs()[0], self.page.js("Math.round(DATA.size[0])")), ("70 mm", 40))
        self.assertEqual(step.step(self.project)["pinned"], {"width": 70})
        self.assertEqual(pipeline.build(self.project)["size"][0], 70)

    def test_wrong_values(self):
        for body in ({}, {"key": "depth", "value": 1}, {"key": "width"}, {"key": "width", "value": 81}, {"key": "width", "value": True},
                     {"key": "width", "value": "50"}, {"key": "width", "value": float("nan")}):  # fmt: skip
            self.post("/param", 400, **body)
        self.assertEqual(self.ask("POST", "/param", '{"key":"width","value":50}', Origin="https://evil.example")[0], 403)
        self.assertFalse((self.project / "settings.json").exists())
        self.assertEqual(self.live.inbox(), [])
        self.open("editor")
        self.slide("width", 50)
        wait_for(lambda: self.live.inbox(), what="note")
        # The answer of a server that refuses puts the slider back.
        self.page.js("callTool = async () => ({ ok: false, error: 'No' })")
        self.slide("width", 60)
        self.page.wait("document.querySelector('[data-param=width]').value === '50'")
        self.assertEqual(self.outputs()[0], "50 mm")

    def test_run_that_is_still_going_does_not_undo_a_slider(self):
        with self.live.exclusive():
            self.open("editor")
            self.slide("width", 55)
            time.sleep(0.4)
            (self.project / "settings.json").write_text('{"params": {"width": 40, "holes": 4}, "pinned": ["holes"]}')
        wait_for(lambda: self.settings()["params"] == {"width": 55, "holes": 4}, what="slider after the run")
        self.assertEqual(self.settings()["pinned"], ["holes", "width"])

    def test_phone_and_page_without_a_server(self):
        page = self.page
        page("size", width=390, height=844)
        self.addCleanup(page, "size", width=1280, height=800)
        self.open("editor")
        page.js("document.getElementById('drawer').classList.contains('hidden') && document.getElementById('btn-drawer').click()")
        page.wait("document.querySelector('[data-param=width]').checkVisibility()")
        box = page.js("""[...document.querySelectorAll('.param-row, .param-row *')].map(x => x.getBoundingClientRect()).map(r => [r.left, r.right, r.height])""")
        self.assertTrue(all(left >= 0 and right <= 390 for left, right, _ in box), box)
        self.assertGreaterEqual(page.js("document.querySelector('[data-param=width]').offsetHeight"), 24)
        self.assertLessEqual(page.js("document.documentElement.scrollWidth"), 390)
        html = render_html(self.project)[0]
        self.assertNotRegex(html[: html.index("</style>")], r"\d(d|s|l)?vh\b")
        file = self.project / "inline.html"
        file.write_text(html, "utf-8")
        page("goto", url=file.as_uri())
        self.assertEqual(page.js("[...document.querySelectorAll('[data-param]')].map(s => s.disabled)"), [True, True])


class PanelTest(BrowserCase):
    """The PCB and Sculta tabs against the real CAD kernel and the real sculta."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        folder = tempfile.TemporaryDirectory(prefix="o3d_board_")
        cls.addClassCleanup(folder.cleanup)
        cls.files = Path(folder.name).resolve()
        cls.kicad, cls.std = boards.kicad(cls.files), boards.std(cls.files)
        cls.model = cls.files / "case"
        easyeda.import_pcb(cls.model, cls.kicad)
        easyeda.scaffold_enclosure(cls.model)
        build(cls.model)

    def prepare(self):
        shutil.copytree(self.model, self.project, dirs_exist_ok=True)

    def setUp(self):
        super().setUp()
        self.addCleanup(lambda: self.assertEqual(self.page("logged"), []))

    def text(self, selector):
        return self.page.js(f"document.querySelector({json.dumps(selector)}).innerText")

    def rebuilt(self, version, tab):
        self.page.wait(f"typeof DATA !== 'undefined' && DATA.version === '{version}' && activeTab === '{tab}' && tools.say", 60000)

    def test_board_panel(self):
        page = self.page
        self.open("pcb")
        page.wait("tools.bridge")
        self.assertEqual(self.text("#ee-state"), "Offline")
        ready = "Object.fromEntries([...document.querySelectorAll('#drawer button[data-live]')].map(b => [b.id, !b.disabled]))"
        self.assertEqual(page.js(ready), {
            "pcb-gen-btn": True, "ee-start": True, "ee-pull": False, "pcb-import": False, "pcb-save": False,
            "lid-auto": True, "lid-screw": True, "lid-snap": True, "pcb-enclose": True, "pcb-outline": True})  # fmt: skip
        self.assertEqual(page.js("document.getElementById('drawer').offsetWidth"), 280)
        for words in ("60.0 × 40.0 mm", "1.6 mm", "J1 usb-c +x"):
            self.assertIn(words, self.text("#drawer"))
        # Cutouts are lit here and stay off in the Editor.
        cut = "partStyle(DATA.parts.find(p => p.id === 'cut_J1'))"
        self.assertTrue(page.js(f"{cut}.terra && {cut}.alpha > 0.5"))
        page("click", sel="[data-tab=editor]")
        self.assertIsNone(page.js(cut))
        page("click", sel="[data-tab=pcb]")

        page("click", sel="#pcb-outline")
        page.wait("document.querySelectorAll('#pcb-links a').length === 3")
        self.assertIn("untouched", self.text("#tool-say"))
        self.assertEqual(self.ask("GET", page.js("document.querySelector('#pcb-links a').getAttribute('href')"))[0], 200)

        page("fill", sel="#pcb-heights [data-ref=J1]", text="8")
        page("click", sel="#pcb-save")
        self.rebuilt("v002", "pcb")
        self.assertIn("v002", self.text("#tool-say"))
        self.assertEqual(page.js("document.querySelector('#pcb-heights [data-ref=J1]').value"), "8")

        page("files", sel="#pcb-file", paths=[str(self.std)])
        page("click", sel="#pcb-import")
        self.rebuilt("v003", "pcb")
        self.assertIn("board.json", self.text("#tool-say"))
        page("click", sel="#lid-snap")
        page("click", sel="#pcb-enclose")
        self.rebuilt("v004", "pcb")
        self.assertIn("snap", self.text("#tool-say"))
        self.assertEqual(names(self.project), ["v001", "v002", "v003", "v004"])

    def test_own_design_is_replaced_only_after_a_click(self):
        page = self.page
        mine = (self.project / "design.py").read_text() + "\n# mine\n"
        (self.project / "design.py").write_text(mine)
        self.open("pcb")
        page("click", sel="#pcb-enclose")
        page.wait("document.getElementById('say-yes')")
        page("click", sel="#say-no")
        self.assertTrue(page.js("document.getElementById('tool-say').hidden"))
        self.assertEqual((self.project / "design.py").read_text(), mine)
        page("click", sel="#pcb-enclose")
        page.wait("document.getElementById('say-yes')")
        page("click", sel="#say-yes")
        self.rebuilt("v002", "pcb")
        self.assertEqual([p.read_text() for p in self.project.glob("design.py.bak-*")], [mine])

    @unittest.skipUnless(sculta_bridge.find_sculta(), "sculta is not installed")
    def test_sculta_panel(self):
        page = self.page
        self.open("sculta")
        page.wait("document.getElementById('sc-state').textContent === '0.6.0'")
        self.assertEqual(page.js("document.getElementById('drawer').offsetWidth"), 300)
        self.assertEqual(page.js("document.getElementById('sc-code').value"), "")
        self.assertTrue(page.js("document.getElementById('sc-eval').disabled"))
        page("click", sel="#sc-sample")
        self.assertIn('units("mm")', page.js("document.getElementById('sc-code').value"))
        page("click", sel="#sc-eval")
        self.rebuilt("v002", "sculta")
        self.assertIn("60 × 40 × 25.5 mm", self.text("#tool-say"))
        self.assertEqual(page.js("DATA.parts.map(p => p.id)"), ["bracket"])

        # Another tab and a reload keep a script that was not run yet.
        page("fill", sel="#sc-code", text="units('mm')\nnope = bx(1)")
        page("click", sel="[data-tab=editor]")
        page.js("location.reload()")
        page.wait("typeof tools !== 'undefined' && tools.draft")
        page("click", sel="[data-tab=sculta]")
        self.assertIn("nope", page.js("document.getElementById('sc-code').value"))

        page("click", sel="#sc-quad")
        page.wait("document.querySelector('#sc-shot img')?.naturalWidth === 1024", 30000)
        page("click", sel="#sc-draw")
        page.wait("[...document.querySelectorAll('#sc-drawn a')].some(a => a.download === 'blueprint.svg')", 30000)
        page("click", sel="[data-format='3mf']")
        self.assertTrue(page.js("document.getElementById('sc-convert').disabled"))
        for name in ("usdz", "obj"):
            page("click", sel=f"[data-format={name}]")
        page("click", sel="#sc-convert")
        page.wait("['model.usdz', 'model.obj'].every(n => [...document.querySelectorAll('#sc-files a')].some(a => a.download === n))", 30000)

        page("click", sel="[data-tab=build]")
        for button, name in (("q-quad", "sculta_quad.png"), ("q-draw", "blueprint.svg"), ("q-outline", "board_outline.dxf")):
            page("click", sel=f"#{button}")
            page.wait(f"!tools.job && [...document.querySelectorAll('#q-links a')].some(a => a.download === '{name}')", 30000)

    @unittest.skipUnless(sculta_bridge.find_sculta(), "sculta is not installed")
    def test_script_error_is_shown(self):
        self.open("sculta")
        self.page("fill", sel="#sc-code", text="<b>bx</b>")
        self.page("click", sel="#sc-eval")
        self.page.wait("tools.say?.bad", 20000)
        self.assertIn("sculta eval failed", self.text("#tool-say"))
        self.assertEqual(self.page.js("document.querySelectorAll('#tool-say b').length"), 0)
        self.assertEqual(names(self.project), ["v001"])
        # The browser itself logs an answer of 422.
        self.assertEqual([e for e in self.page("logged") if "422" not in e], [])
        self.page("clear")


class RealEngineTest(BrowserCase):
    """The page against LivePhysicsEngine with the gears example."""

    engine = None

    @classmethod
    def setUpClass(cls):
        try:
            import mujoco  # noqa: F401

            from open3dbuilds.live_physics import LivePhysicsEngine  # noqa: F401
        except ImportError as exc:
            raise unittest.SkipTest(f"No live physics: {exc}") from None
        super().setUpClass()

    def prepare(self):
        (self.project / "inputs").mkdir()
        shutil.copyfile(GEARS, self.project / "design.py")
        build(self.project)

    def test_gears(self):
        page = self.page
        self.open("try")
        page.wait("mj.on || (mj.info && !mj.info.available)", 30000)
        self.assertTrue(page.js("mj.on"), page.js("mj.info"))
        self.assertEqual(page.js("mj.state.mode"), "mechanism")
        page("click", sel="#try-auto")
        page.wait("mj.state.phase > 0.1", 15000)
        gap = page.js("""(() => {
          const live = DATA.parts.map(partMatrix), phase = mj.state.phase;
          mj.on = false; mech.t = phase % 1;
          const js = DATA.parts.map(partMatrix); mj.on = true;
          const at = (m, v) => [0,1,2].map(k => m[k]*v[0] + m[4+k]*v[1] + m[8+k]*v[2] + m[12+k]);
          return Math.max(...DATA.parts.flatMap((p, i) => p.bounds.map(b => V3.len(V3.sub(at(live[i], b), at(js[i], b))))));
        })()""")
        self.assertLess(gap, 0.1)
        self.assertGreater(page.js("Math.abs(mj.state.rpm)"), 1)
        # A paused engine is not a silent one.
        page("click", sel="#try-pause")
        page.wait("mj.state.paused")
        time.sleep(3.6)
        self.assertTrue(page.js("mj.on"))
        page("click", sel="#try-pause")
        page("click", sel="#try-restart")
        page.wait("!mj.state.driving && Math.abs(mj.state.phase) < 0.001 && Math.abs(mj.state.rpm) < 0.1")
        x, y = self.screen(page.js("(() => { const p = DATA.parts.find(p => p.id === 'handle'); return [p.com[0], p.com[1], p.bounds[1][2]]; })()"))
        page("mouse", do="move", args=[x, y])
        page("mouse", do="down", args=[])
        self.assertEqual(page.js("mj.grab?.part.id"), "handle")
        page("mouse", do="move", args=[x + 90, y - 60])
        page.wait("mj.state.grabN > 0 && Math.abs(mj.state.phase) > 0.01")
        page("mouse", do="up", args=[])
        page.wait("mj.state.grabN === 0 && !mj.state.tether")


class LampPageTest(LampCase, BrowserCase):
    """The page while design.py goes from 28° over a broken state to 52°, with the real engine."""

    engine = None
    RELOAD = "document.getElementById('btn-reload').checkVisibility()"
    TOAST = "document.getElementById('toast').textContent"

    @classmethod
    def setUpClass(cls):
        try:
            import mujoco  # noqa: F401
        except ImportError as exc:
            raise unittest.SkipTest(f"No live physics: {exc}") from None
        super().setUpClass()

    def test_repaired_design_never_moves_the_old_parts(self):
        page = self.page
        self.open("try")
        page.wait("mj.on", 60000)
        old = page.js("DATA.revision")
        # Every state that reaches the page, with the revision its stream belongs to.
        page.js("""(() => { window.live = []; let state = mj.state;
          Object.defineProperty(mj, 'state', { get: () => state, set: s => { state = s; if (s) live.push(mj.info.revision); } }); })()""")
        page.js("(() => { document.getElementById('np-input').value = 'thicker arm'; setPins([{ n: 1, id: null, part: 'arm', label: 'Arm', point: [0, 30, 60], text: 'a' }]); })()")
        self.assertFalse(page.js(self.RELOAD))

        self.edit(52, "def oops(:\n")
        page.wait("mj.info.stale", 15000)
        self.assertIn("SyntaxError", page.js(self.TOAST))
        self.assertIn("SyntaxError", page.js("document.getElementById('try-engine').title"))
        page.wait(self.RELOAD, 4000)
        time.sleep(3.5)  # longer than the page waits for a silent engine
        self.assertTrue(page.js("mj.on && mj.info.stale"))

        fixed = self.edit(52)
        page.wait("!mj.on && !mj.connecting && mj.info.revision !== PAGE_REVISION", 30000)
        self.assertTrue(page.js(self.RELOAD))
        self.assertIn("Reload", page.js(self.TOAST))
        page("click", sel="#try-engine")
        page.wait("mj.want && !mj.connecting")
        page("click", sel="#try-engine")
        time.sleep(1)
        self.assertFalse(page.js("mj.on"))
        self.assertTrue(page.js(self.RELOAD))
        self.assertEqual(page.js("[...new Set(live)]"), [old])
        self.assertEqual(page.js("DATA.parts.find(p => p.id === 'arm').motion.degrees"), 28)

        page("click", sel="#btn-reload")
        page.wait(f"DATA.revision === {json.dumps(fixed)} && mj.on", 30000)
        self.assertEqual(page.js("[DATA.parts.find(p => p.id === 'arm').motion.degrees, mj.info.stale, mj.info.revision]"), [52, False, fixed])
        self.assertEqual(page.js("[document.getElementById('np-input').value, pins.list.length]"), ["thicker arm", 1])
        self.assertFalse(page.js(self.RELOAD))

    def test_manual_switch_after_an_edit(self):
        page = self.page
        self.open("editor")
        page.js("mj.want = false")
        page("click", sel="[data-tab=try]")
        self.edit(52)
        page("click", sel="#try-engine")
        page.wait("mj.info && !mj.connecting", 60000)
        self.assertEqual(page.js("[mj.on, mj.es, mj.state]"), [False, None, None])
        self.assertTrue(page.js(self.RELOAD))
        self.assertIn("Design changed", page.js("document.getElementById('btn-reload').textContent"))
        self.assertFalse([r for r in self.page("requests") if "/physics/stream" in r])


class LampFrameTest(LampCase, BrowserCase):
    """An arm that leans far over to the side, on a narrow screen."""

    def prepare(self):
        self.edit(80)

    def setUp(self):
        super().setUp()
        self.addCleanup(self.page, "size", width=1100, height=720)
        self.file = Path(export_preview(self.project)["html"]).as_uri() + "?tab=try"

    def outside(self):
        """How far the arm leaves the free part of the stage on its way, in px."""
        return self.page.js("""(() => { const { left, top, right, bottom } = freeArea(), w = canvas.clientWidth, h = canvas.clientHeight;
          const vp = M4.mul(M4.persp(FOV, w / h, 0.5, 9999), M4.lookAt(getEye(), cam.target, [0,0,1])), p = DATA.parts.find(p => p.id === 'arm');
          let out = 0;
          for (const t of [0, 0.25, 0.5, 0.75, 1]) { mech.t = t; const m = partMatrix(p);
            for (let i = 0; i < p.v.length; i += 3) { const [x, y] = project2D(vp, matPt(m, [p.v[i], p.v[i+1], p.v[i+2]]), w, h);
              out = Math.max(out, left - x, x - right, top - y, y - bottom); } }
          mech.t = 0; return out; })()""")

    def test_whole_turn_is_in_view(self):
        page = self.page
        for width, height in ((390, 844), (360, 640), (720, 540)):
            with self.subTest(width):
                page("size", width=width, height=height)
                page("goto", url=self.file)
                self.assertLess(self.outside(), 1.5)
                page.js("(() => { mech.t = 0.5; cam.dist *= 0.4; })()")
                page("click", sel="#btn-try-resetview")
                self.assertLess(self.outside(), 1.5)

    def test_own_view_is_kept(self):
        page = self.page
        page("size", width=390, height=844)
        page("goto", url=self.file)
        view = "[cam.yaw, cam.pitch, cam.dist, ...cam.target]"
        page.js("(() => { cam.yaw = 1; cam.pitch = 0.3; cam.dist *= 0.7; })()")
        before = page.js(view)
        page.js("(() => { mech.t = 1; })()")
        page("size", width=370, height=844)
        time.sleep(0.3)
        self.assertEqual(page.js(view), before)

    def test_offline_physics_is_named(self):
        page = self.page
        page("size", width=390, height=844)
        page("goto", url=self.file)
        seen = "(() => { const e = document.getElementById('try-offline'), r = document.getElementById('stage-tr').getBoundingClientRect(); return [e.tagName, e.textContent, e.checkVisibility(), r.left >= 0 && r.right <= innerWidth]; })()"
        self.assertEqual(page.js(seen), ["SPAN", "Local physics · approx", True, True])
        self.live.emit("session.start", lang="ja")
        design = self.project / "design.py"
        design.write_text(design.read_text("utf-8").replace('"Lamp"', '"ランプ"'), "utf-8")
        page("goto", url=Path(export_preview(self.project)["html"]).as_uri() + "?tab=try")
        self.assertEqual(page.js(seen), ["SPAN", "ローカル計算（近似）", True, True])
        with mock.patch.object(studio_server, "create_engine", side_effect=ImportError("no mujoco")):
            self.open("try")
            self.assertTrue(page.js("Boolean(document.getElementById('try-engine')) && !document.getElementById('try-offline')"))


class DownloadMenuTest(BrowserCase):
    def test_list_ends_above_the_bar(self):
        page = self.page
        self.addCleanup(page, "size", width=1100, height=720)
        for name in ("plate-01.3mf", "plate-02.3mf", "assembly.step", "model.stl", "bom.csv"):
            (self.project / "versions/v001/files" / name).write_bytes(b"x")
        offline = Path(export_preview(self.project)["html"]).as_uri() + "?tab=build"
        for width, height in ((600, 540), (720, 540), (820, 540), (1000, 600), (1100, 720)):
            for url in (offline, f"{self.url}?tab=build"):
                with self.subTest((width, url[:4])):
                    page("size", width=width, height=height)
                    page("goto", url=url)
                    if not page.js("drawerOpen"):
                        page("click", sel="#btn-drawer")
                    page("click", sel="#btn-dl-menu")
                    time.sleep(0.25)  # the panel moves for 0.18 s
                    menu, dock, panel = page.js("['dl-menu', 'dock-wrap', 'drawer'].map(id => { const r = document.getElementById(id).getBoundingClientRect(); return [r.top, r.bottom]; })")
                    self.assertGreaterEqual(menu[0], panel[0])
                    self.assertLessEqual(menu[1], dock[0] - 6)
                    self.assertLessEqual(panel[1], dock[0] - 4)
                    on_top = "(q => { const r = q.getBoundingClientRect(); return q.contains(document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2)); })"
                    self.assertTrue(page.js(f"{on_top}(document.getElementById('btn-dl-menu'))"))
                    if url == offline:
                        self.assertTrue(page.js(f"{on_top}(document.querySelector('.dl-hint'))"))
                    page.js("document.getElementById('dl-menu').scrollTop = 9999")
                    last = "[...document.querySelectorAll('#dl-menu .dl-item')].at(-1)"
                    self.assertTrue(page.js(f"{on_top}({last})"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
