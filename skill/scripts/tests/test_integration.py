"""Wiring of cli.py, engine.py and mcp_server.py. Nothing here runs CAD or physics.

Run with the engine Python:  python tests/test_integration.py
"""

import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

import cli  # noqa: E402
import commands  # noqa: E402
import engine  # noqa: E402
import mcp_server  # noqa: E402
from open3dbuilds import easyeda, live  # noqa: E402

NEW = {
    "easyeda": {"status", "pull", "import", "enclosure", "export_outline"},
    "sculta": {"status", "eval", "render", "draw", "convert"},
}
SAMPLE = {"string": "-x y", "number": -1e-05, "integer": 512, "boolean": True}


def sample_list(spec):
    if spec["items"]["type"] == "string":
        return ["-x y", "lid"]
    if spec["items"]["type"] == "array":
        return [sample_list(spec["items"])] * 2
    return [-1e-05, 2.0, 3.0, 4.0, 5.0, 6.0][: spec.get("minItems", 3)]


def sample(tool, skip=()):
    """Every argument of a tool, with values that a careless command line would mistake for options."""
    given = {}
    for key, spec in tool["inputSchema"]["properties"].items():
        if key in skip:
            continue
        given[key] = spec["enum"][-1] if "enum" in spec else SAMPLE[spec["type"]] if spec["type"] in SAMPLE else sample_list(spec)
    if "project" in given:
        given["project"] = "/nowhere/demo"
    return given


class Tools(unittest.TestCase):
    def setUp(self):
        self.tools = {t["name"]: t for t in mcp_server.TOOLS}

    def argv(self, name, skip=()):
        with mock.patch.object(mcp_server, "_run_cli") as run:
            mcp_server._dispatch(name, sample(self.tools[name], skip))
        return run.call_args.args[0]

    def test_easyeda_tools_reach_their_functions(self):
        targets = {
            "status": "status",
            "pull": "pull",
            "import": "import_pcb",
            "enclosure": "scaffold_enclosure",
            "export_outline": "export_outline",
        }
        for key, target in targets.items():
            argv = self.argv("t3build_easyeda_" + key)
            with self.subTest(key), mock.patch.object(easyeda, target, return_value={"ok": True}) as called:
                with mock.patch.object(easyeda, "_with_enclosure", side_effect=lambda project, result: result):
                    self.assertEqual(engine.main(argv), {"ok": True})
                values = list(called.call_args.kwargs.values())
                if key == "pull":
                    self.assertEqual(values, ["-x y", True, True])
                if key == "import":
                    self.assertEqual(called.call_args.args[1], Path("-x y"))
                    self.assertEqual(values, ["-x y", -1e-05])
                if key == "export_outline":
                    self.assertEqual(values, ["-x y", Path("-x y"), True, True, "-x y"])

    def test_sculta_tools_are_understood(self):
        for key in NEW["sculta"]:
            argv = self.argv("t3build_sculta_" + key, skip=("script",))
            with self.subTest(key):
                self.assertEqual(commands.parse(argv).sub, key)
        self.assertEqual(commands.parse(self.argv("t3build_sculta_eval", ("script",))).code, "-x y")

    def test_physics_options(self):
        args = engine.parse(self.argv("t3build_physics"))
        self.assertEqual((args.mode, args.torque, args.rpm), ("contact-trial", -1e-05, -1e-05))
        self.assertTrue(args.flick and args.free_base)
        self.assertEqual((args.probe_shape, args.probe_size, args.probe_pos), ("capsule", [-1e-05], [[-1e-05, 2, 3]] * 2))
        self.assertEqual((args.probe_mass, args.probe_friction, args.sweep_phases), (-1e-05, -1e-05, 512))
        self.assertEqual((args.zone, args.travel_dir), ([-1e-05, 2, 3, 4, 5, 6], [-1e-05, 2, 3]))
        self.assertEqual((args.travel_speed, args.settle_speed), (-1e-05, -1e-05))
        self.assertEqual((args.collision, args.zone_part), ("hull", "-x y"))
        self.assertEqual((args.probe_count, args.probe_region, args.probe_seed), (512, [-1e-05, 2, 3, 4, 5, 6], 512))
        args = cli.parse(self.argv("t3build_live_physics", skip=("stop",)))
        self.assertEqual((args.mode, args.free_base), ("free", True))
        self.assertEqual(vars(cli.parse(self.argv("t3build_live_physics", skip=("stop",)))) | {"command": ""},
                         vars(cli.parse(self.argv("t3build_studio", skip=("stop",)) + ["--mode=free", "--free-base"]))
                         | {"command": "", "tab": "try"})  # fmt: skip
        self.assertIsNone(engine.parse(["physics", "x"]).duration)

    def test_look_options(self):
        args = engine.parse(self.argv("t3build_look"))
        self.assertEqual((args.command, args.view, args.part, args.plates, args.all), ("look", "bottom", "-x y", True, True))

    def test_contact_trial_reaches_the_simulation(self):
        from open3dbuilds import physics

        def called(*argv):
            with mock.patch.object(physics, "simulate", return_value={"ok": True}) as run:
                self.assertEqual(engine.main(["physics", "/nowhere/demo", *argv]), {"ok": True})
            return run.call_args.kwargs

        trial = ("--mode", "contact-trial")
        given = called(*trial)
        defaults = dict(probe_shape="sphere", probe_size_mm=2.0, probe_positions_mm=None, probe_mass_g=None, probe_friction=0.35,
                        target_zone_mm=None, sweep_phases=1, travel_speed_mm_s=0.0, travel_dir=[1.0, 0.0, 0.0], settle_speed_mm_s=5.0,
                        target_zone_part=None, probe_count=None, probe_region_mm=None, probe_seed=0)  # fmt: skip
        self.assertEqual({k: given.get(k) for k in defaults}, defaults)
        given = called(*trial, "--probe-shape", "box", "--probe-size", "2", "3", "4", "--probe-pos", "0", "-1", "5",
                       "--probe-pos", "1", "1", "5", "--zone", "0", "0", "0", "9", "9", "9", "--sweep-phases", "8")  # fmt: skip
        self.assertEqual((given["probe_shape"], given["probe_size_mm"], given["sweep_phases"]), ("box", (2, 3, 4), 8))
        self.assertEqual((given["probe_positions_mm"], given["target_zone_mm"]), ([[0, -1, 5], [1, 1, 5]], [0, 0, 0, 9, 9, 9]))
        given = called(*trial, "--collision", "sdf", "--zone-part", "body", "--probe-count", "12", "--probe-seed", "7",
                       "--probe-region", "-5", "-5", "0", "5", "5", "9")  # fmt: skip
        self.assertEqual((given["collision"], given["target_zone_part"], given["probe_count"], given["probe_seed"]), ("sdf", "body", 12, 7))
        self.assertEqual(given["probe_region_mm"], [-5, -5, 0, 5, 5, 9])
        self.assertEqual(called("--mode", "drop", "--collision", "auto")["collision"], "auto")
        self.assertIsNone(called("--mode", "drop")["collision"])
        path = {"id": "probe_0", "captured": True, "trajectoryMm": [[0, 0, 0, 0]] * 500}
        found = {"ok": True, "contactTrial": {"sweepPhases": 1, "trials": [{"index": 0, "probes": [path]}]}}
        with mock.patch.object(physics, "simulate", return_value=found):
            printed = engine.main(["physics", "/nowhere/demo", *trial])
        self.assertEqual(printed["contactTrial"]["trials"][0]["probes"], [{"id": "probe_0", "captured": True}])
        # The other modes are called as before.
        self.assertFalse(set(defaults) & set(called("--mode", "drop")))
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            called(*trial, "--probe-size", "1", "2", "3", "4")

    def test_section_reaches_its_function(self):
        argv = self.argv("t3build_section")
        with mock.patch.object(mcp_server, "_run_cli") as run:
            mcp_server._dispatch("open3dbuilds_section", sample(self.tools["t3build_section"]))
        self.assertEqual(run.call_args.args[0], argv)
        self.assertIn("section", cli.DIRECT)
        module = types.ModuleType("open3dbuilds.section")
        module.export_section = mock.Mock(return_value={"ok": True, "parts": []})
        with mock.patch.dict(sys.modules, {"open3dbuilds.section": module}):
            self.assertEqual(engine.main(argv), {"ok": True, "parts": []})
            module.export_section.assert_called_once_with(
                Path("/nowhere/demo").resolve(), plane="XZ", origin_mm=[-1e-05, 2, 3], normal=[-1e-05, 2, 3], offset_mm=-1e-05,
                part_ids=["-x y", "lid"], include_reference=True, output=Path("-x y"), svg_output=Path("-x y"),
            )
            module.export_section.return_value = {"ok": True, "output": "s.json", "parts": [
                {"id": "lid", "areaMm2": 4.0, "contours_2d_mm": [{"points": [[0, 0]] * 500}], "contours_3d_mm": []}]}  # fmt: skip
            self.assertEqual(engine.main(["section", "/nowhere/demo"]),
                             {"ok": True, "output": "s.json", "parts": [{"id": "lid", "areaMm2": 4.0, "contours": 1}]})  # fmt: skip
            module.export_section.assert_called_with(
                Path("/nowhere/demo").resolve(), plane="XY", origin_mm=None, normal=None, offset_mm=0.0, part_ids=None,
                include_reference=False, output=None, svg_output=None,
            )

    def test_trajectory_reaches_its_function(self):
        argv = self.argv("t3build_trajectory")
        with mock.patch.object(mcp_server, "_run_cli") as run:
            mcp_server._dispatch("open3dbuilds_trajectory", sample(self.tools["t3build_trajectory"]))
        self.assertEqual(run.call_args.args[0], argv)
        self.assertEqual(cli.parse(argv).command, "trajectory")
        module = types.ModuleType("open3dbuilds.trajectory")
        module.import_trajectory = mock.Mock(return_value={"ok": True, "frameCount": 2})
        with mock.patch.dict(sys.modules, {"open3dbuilds.trajectory": module}):
            self.assertEqual(engine.main(argv), {"ok": True, "frameCount": 2})
            project = Path("/nowhere/demo").resolve()
            module.import_trajectory.assert_called_once_with(project, file=Path("-x y"), source="-x y", notes="-x y")
            engine.main(["trajectory", "/nowhere/demo", "--file", "run.json"])
            module.import_trajectory.assert_called_with(project, file=Path("run.json"), source=None, notes=None)

    def test_report_is_a_draft_unless_submit_is_true(self):
        args = cli.parse(self.argv("t3build_report"))
        self.assertEqual((args.project, args.title, args.summary, args.repro), (Path("/nowhere/demo"), "-x y", "-x y", "-x y"))
        self.assertEqual((args.kind, args.label, args.output), ("feedback", ["-x y", "lid"], Path("-x y")))
        self.assertTrue(args.submit and args.include_design and args.include_board)
        given = {"title": "T", "summary": "S"}
        with mock.patch.object(mcp_server, "_run_cli") as run:
            for name, more in (("t3build_report", {}), ("open3dbuilds_report", {"submit": False}), ("t3build_report", {"submit": None})):
                mcp_server._dispatch(name, {**given, **more})
                self.assertEqual(run.call_args.args[0], ["report", "--title=T", "--summary=S"])
                self.assertFalse(cli.parse(run.call_args.args[0]).submit)
            run.reset_mock()
            for wrong in ({"submit": "false"}, {"submit": 1}, {"include_design": "no"}, {"labels": "bug"}):
                answer = mcp_server._dispatch("t3build_report", {**given, **wrong})
                self.assertTrue(answer["isError"])
                self.assertIn(next(iter(wrong)), answer["content"][0]["text"])
            run.assert_not_called()

    def test_unknown_argument_is_an_answer(self):
        for name, wrong, right in (
            ("t3build_section", "offset", "offset_mm"), ("open3dbuilds_section", "svg", "svg_output"),
            ("t3build_physics", "zone", "target_zone_mm"), ("t3build_trajectory", "path", "file"), ("t3build_status", "dir", "project"),
            ("t3build_report", "label", "labels"), ("open3dbuilds_report", "body", "summary"),
        ):  # fmt: skip
            with self.subTest(name), mock.patch.object(mcp_server, "_run_cli") as run:
                answer = mcp_server._dispatch(name, {"project": "x", "file": "f", wrong: 4} if right == "file" else {"project": "x", wrong: 4})
                text = answer["content"][0]["text"]
                self.assertTrue(answer["isError"])
                self.assertIn(f"Unknown argument for {name.replace('open3dbuilds_', 't3build_')}: {wrong}.", text)
                self.assertIn(right, text.split("Accepted: ")[1].split(", "))
                run.assert_not_called()
        self.assertIn("Unknown tool", mcp_server._dispatch("t3build_nothing", {"x": 1})["content"][0]["text"])

    def test_wrong_lists_are_an_answer(self):
        for name, wrong in (
            ("t3build_physics", {"probe_size_mm": [1, 2, 3, 4]}), ("t3build_physics", {"probe_positions_mm": [1, 2, 3]}),
            ("t3build_physics", {"target_zone_mm": [0, 0, 0]}), ("t3build_physics", {"travel_dir": ["x", 0, 0]}),
            ("t3build_physics", {"probe_region_mm": [0, 0, 0]}),
            ("t3build_section", {"normal": [0, 1]}), ("t3build_section", {"parts": "lid"}),
        ):  # fmt: skip
            with self.subTest(wrong), mock.patch.object(mcp_server, "_run_cli") as run:
                answer = mcp_server._dispatch(name, {"project": "x", **wrong})
                self.assertTrue(answer["isError"])
                self.assertIn(next(iter(wrong)), answer["content"][0]["text"])
                run.assert_not_called()

    def test_missing_argument_is_an_answer(self):
        for name, tool in self.tools.items():
            if tool["inputSchema"].get("required"):
                with self.subTest(name), mock.patch.object(mcp_server, "_run_cli") as run:
                    self.assertTrue(mcp_server._dispatch(name, {})["isError"])
                    run.assert_not_called()

    def test_protocol(self):
        lines = [
            {"id": 1, "method": "initialize", "params": {}},
            {"method": "notifications/initialized"},
            {"id": 2, "method": "tools/list"},
            {"id": 3, "method": "tools/call", "params": {"name": "t3build_status", "arguments": {}}},
            {"id": 4, "method": "tools/call", "params": {"name": "t3build_sculta_status"}},
            {"id": 5, "method": "tools/call", "params": {"name": "open3dbuilds_sculta_status"}},
            {"id": 6, "method": "ping"},
        ]
        done = subprocess.run(
            [sys.executable, str(SCRIPTS / "mcp_server.py")],
            input="".join(json.dumps({"jsonrpc": "2.0", **line}) + "\n" for line in lines),
            capture_output=True,
            text=True,
            timeout=60,
            check=True,
        )
        answers = [json.loads(line) for line in done.stdout.splitlines()]
        self.assertEqual([a["id"] for a in answers], [1, 2, 3, 4, 5, 6])
        self.assertEqual(answers[0]["result"]["serverInfo"]["name"], "t3-build")
        self.assertEqual(answers[4]["result"], answers[3]["result"])
        names = {t["name"] for t in answers[1]["result"]["tools"]}
        self.assertEqual(len(names), len(mcp_server.TOOLS))
        self.assertEqual(len(names), 37)
        self.assertLessEqual({"t3build_section", "t3build_trajectory", "t3build_report"}, names)
        self.assertEqual(answers[0]["result"]["serverInfo"]["version"], mcp_server.SERVER_INFO["version"])
        for group, keys in NEW.items():
            self.assertLessEqual({f"t3build_{group}_{key}" for key in keys}, names)

    def test_versions_stay_in_sync(self):
        import re
        from open3dbuilds import __version__

        skill_md = (SCRIPTS.parent / "SKILL.md").read_text(encoding="utf-8")
        m = re.search(r'(?m)^\s*version:\s*"([^"]+)"', skill_md)
        self.assertIsNotNone(m)
        self.assertEqual(mcp_server.SERVER_INFO["version"], __version__)
        self.assertEqual(m.group(1), __version__)
        self.assertEqual(__version__, "0.6.0")

    def test_skill_quickstart_builds_and_verifies(self):
        import re
        from open3dbuilds import pipeline, step as step_mod

        skill_md = (SCRIPTS.parent / "SKILL.md").read_text(encoding="utf-8")
        m = re.search(r"## 1-Screen Quickstart Cheat Sheet.*?```python\n(.*?)```", skill_md, re.S)
        self.assertIsNotNone(m, "Quickstart python block missing in SKILL.md")
        with tempfile.TemporaryDirectory() as folder:
            proj = Path(folder).resolve() / "qs"
            proj.mkdir()
            (proj / "design.py").write_text(m.group(1), encoding="utf-8")
            stepped = step_mod.step(proj)
            self.assertNotIn("error", stepped)
            self.assertEqual(stepped.get("overlaps", []), [])
            built = pipeline.build(proj)
            self.assertEqual(built["interference"].get("maxOverlap", 0.0), 0.0)
            self.assertEqual(built["interference"].get("maxVolume", 0.0), 0.0)
            verified = pipeline.verify(proj)
            self.assertEqual(verified["verified"], built["version"])


class Language(unittest.TestCase):
    def test_resolution_priority(self):
        for explicit, session, texts, expected in (
            (" JA ", "en", ["齿轮"], "ja"),
            ("zh", "ja", ["ふた"], "zh"),
            ("en", "zh", ["ギア"], "en"),
            ("invalid", " Zh ", ["ふた"], "zh"),
            (None, "JA", ["Box"], "ja"),
            (None, "en", ["歯車箱", "ギア"], "en"),
            (None, None, ["歯車箱", "ギア"], "ja"),
            ("fr", "unknown", [None, "ふた", "箱"], "ja"),
            (None, None, ["齿轮箱"], "zh"),
            (None, None, ["Gearbox", None], "en"),
            (None, None, [], "en"),
        ):
            with self.subTest(explicit=explicit, session=session, texts=texts):
                self.assertEqual(live.resolve_language(explicit, session, iter(texts)), expected)
        self.assertEqual(live.resolve_language(), "en")
        self.assertEqual(live.guess_language("歯車箱", "ふた"), "ja")


class CommandLine(unittest.TestCase):
    def call(self, *argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = cli.main(list(argv))
        return code, out.getvalue()

    def test_only_explicit_open_language_persists(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(cli.environment, "begin", return_value=None):
            session = live.Live(tmp)
            args = ("open", tmp, "--no-browser", "--title", "歯車箱")
            self.assertEqual(self.call(*args)[0], 0)
            self.assertIsNone(session.language())
            self.assertEqual(self.call("plan", tmp, "--title", "歯車箱", "--part", "lid=ふた")[0], 0)
            self.assertIsNone(session.session().get("lang"))
            plan = next(session.events("plan"))
            texts = [session.session()["title"], plan["parts"][0]["label"]]
            self.assertEqual(live.resolve_language(session=session.language(), texts=texts), "ja")

            self.assertEqual(self.call(*args, "--lang", "ZH")[0], 0)
            self.assertEqual(self.call(*args)[0], 0)
            self.assertEqual(session.language(), "zh")
            self.assertEqual(live.resolve_language(session=session.language(), texts=texts), "zh")
            self.assertEqual(self.call(*args, "--lang", "ja")[0], 0)
            self.assertEqual(session.language(), "ja")
            self.assertEqual(self.call(*args, "--fresh")[0], 0)
            self.assertIsNone(session.language())

    def test_sculta_needs_no_engine(self):
        with mock.patch.object(cli.environment, "wait", side_effect=AssertionError("asked for the engine")):
            code, text = self.call("sculta", "status")
            self.assertEqual((code, json.loads(text)["ok"]), (0, True))
            code, text = self.call("sculta", "render", "/nowhere/demo")
            self.assertEqual((code, json.loads(text)["ok"]), (1, False))

    def test_easyeda_project_position(self):
        done = subprocess.CompletedProcess([], 0, "{}", "")
        with tempfile.TemporaryDirectory() as tmp:
            for argv, project in (
                (["status"], None),
                (["status", tmp], Path(tmp).resolve()),
                (["pull", tmp, "--enclosure"], Path(tmp).resolve()),
                (["import", "--file", "x", tmp], Path(tmp).resolve()),
            ):
                with self.subTest(argv), mock.patch.object(cli, "engine", return_value=done) as run:
                    self.assertEqual(self.call("easyeda", *argv)[0], 0)
                    self.assertEqual(run.call_args.args[:2], (["easyeda", *argv], project))

    def test_help_lists_the_new_commands(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), self.assertRaises(SystemExit):
            cli.main(["--help"])
        self.assertRegex(out.getvalue(), r"(?s)\n    trajectory .*\n    easyeda .*\n    sculta ")

    def test_open_shows_an_existing_design_in_the_studio(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(cli.environment, "begin", return_value=None), \
                mock.patch.object(cli, "open_studio", return_value={"url": "http://127.0.0.1:1/"}) as opened:
            self.assertEqual(json.loads(self.call("open", tmp)[1])["studio"], "closed")
            opened.assert_not_called()
            (Path(tmp) / "design.py").write_text("", "utf-8")
            answer = json.loads(self.call("open", tmp)[1])
            self.assertEqual((answer["url"], answer["session"]), ("http://127.0.0.1:1/", "continued"))

    def test_live_physics_is_the_try_tab_of_the_studio(self):
        running, started = {}, []

        def start(args, live, port):
            started.append((port, args.mode, args.assembled, args.free_base))
            running.update(url="http://127.0.0.1:77/", port=77, pid=1, assembled=args.assembled,
                           mode="free" if args.mode == "auto" else args.mode)  # fmt: skip
            return running

        def close(live):
            running.clear()

        def info(server):
            return {"available": True, "engine": "MuJoCo", "mode": server["mode"], "freeBase": False}

        with tempfile.TemporaryDirectory() as tmp, mock.patch.multiple(
            cli, start_studio=start, close_studio=close, physics_info=info, studio_server=lambda live: {**running} or None
        ), mock.patch("open3dbuilds.doctor.check_update", return_value={}):
            url = json.loads(self.call("studio", tmp, "--no-browser")[1])["url"]
            self.assertEqual((url, started.pop()), ("http://127.0.0.1:77/", (0, "auto", True, False)))
            answer = json.loads(self.call("live-physics", tmp, "--no-browser")[1])
            self.assertEqual((answer["url"], answer["mode"]), ("http://127.0.0.1:77/?tab=try", "free"))
            self.assertEqual(started.pop(), (77, "auto", False, False), "loose parts, at the same address")
            self.call("live-physics", tmp, "--no-browser")
            self.call("studio", tmp, "--no-browser")
            self.assertEqual(started, [], "the running Studio is used again")
            self.call("live-physics", tmp, "--no-browser", "--mode", "mechanism")
            self.assertEqual(started.pop(), (77, "mechanism", False, False))
            with mock.patch.object(cli, "physics_info", return_value={"available": False, "reason": "no MuJoCo"}):
                with self.assertRaisesRegex(ValueError, "no MuJoCo"):
                    cli.main(["live-physics", tmp, "--no-browser"])

    def test_the_old_canvas_is_gone(self):
        words = [a + b for a, b in (("open3dbuilds.", "server"), ("import ", "server"), ("assets/", "canvas"), ("assets/", "viewer"),
                                    ("server", ".json"), ("viewers", ".json"), ("serve-", "physics"))]  # fmt: skip
        root, found = SCRIPTS.parent, []
        for folder in ("scripts", "assets", "docs", "references", "agents"):
            for file in (root / folder).rglob("*"):
                if file.suffix in (".py", ".js", ".css", ".html", ".md", ".yaml") and "target" not in file.parts:
                    text = file.read_text("utf-8").replace("studio_server", "")
                    found += [(file.name, word) for word in words if word in text]
        self.assertEqual(found, [])
        for gone in ("assets/" + "canvas", "assets/" + "viewer", "scripts/open3dbuilds/" + "server.py"):
            self.assertFalse((root / gone).exists(), gone)


class Look(unittest.TestCase):
    """`look` with the real CAD kernel and renderer, and neither a browser nor a server."""

    DESIGN = """import cadquery as cq
def build(d):
    d.part("base", cq.Workplane().box(40, 30, 6), color="#ff0000")
    d.part("wall", cq.Workplane().box(200, 4, 60).translate((0, 30, 0)), process="reference", color="#0000ff")
"""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.project = Path(folder.name).resolve() / "demo"
        self.project.mkdir()
        (self.project / "design.py").write_text(self.DESIGN, "utf-8")

    def look(self, *options):
        import numpy as np
        from PIL import Image

        answer = engine.main(["look", str(self.project), *options])
        self.assertEqual(Path(answer["image"]).read_bytes()[:8], b"\x89PNG\r\n\x1a\n")
        with Image.open(answer["image"]) as picture:
            self.assertEqual(picture.size, (1400, 1000))
            colors = np.asarray(picture.convert("RGB")).astype(int)
        red = (colors[..., 0] - colors[..., 2] > 60).mean()
        blue = (colors[..., 2] - colors[..., 0] > 20).mean()
        return answer, red, blue

    def test_picture_without_a_browser(self):
        from open3dbuilds import step

        self.assertTrue(step.step(self.project)["ok"])  # nobody opened a session, so nothing was remembered
        answer, red, blue = self.look()
        self.assertNotIn("stale", answer)
        self.assertGreater(red, 0.2)
        self.assertGreater(blue, 0.05)
        self.assertTrue(step.step(self.project)["ok"])
        with mock.patch("open3dbuilds.look.load_scene", side_effect=AssertionError("ran the design again")):
            self.assertGreater(self.look("--view", "top")[1], 0.5)
            self.assertLess(self.look("--all")[1], red, "the wall has to fit now")
            _, red, blue = self.look("--part", "base")
            self.assertGreater(red, 0.2)
            self.assertEqual(blue, 0)
        self.assertEqual([p.name for p in (self.project / ".live").glob("*server*")], [])
        design = self.project / "design.py"
        os.utime(design, (time.time() + 5,) * 2)
        self.assertIn("Run step first", self.look()[0]["stale"])

    def test_plates(self):
        from open3dbuilds import pipeline

        with self.assertRaisesRegex(SystemExit, "Run build first"):
            self.look("--plates")
        pipeline.build(self.project)
        _, red, blue = self.look("--plates", "--view", "top")
        self.assertGreater(red, 0.002)
        self.assertEqual(blue, 0, "a reference is not printed")

    def test_wrong_names(self):
        for option, value, problem in (("--view", "above", "choose from iso, front"), ("--part", "lid", "Known parts: base, wall")):
            with self.assertRaisesRegex(SystemExit, problem):
                self.look(option, value)


if __name__ == "__main__":
    unittest.main(verbosity=2)
