"""Wiring of cli.py, engine.py and mcp_server.py. Nothing here runs CAD or physics.

Run with the engine Python:  python tests/test_integration.py
"""

import contextlib
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

import cli  # noqa: E402
import engine  # noqa: E402
import mcp_server  # noqa: E402
from open3dbuilds import easyeda, live, sculta_bridge  # noqa: E402

NEW = {
    "easyeda": {"status", "pull", "import", "enclosure", "export_outline"},
    "sculta": {"status", "eval", "render", "draw", "convert"},
}
SAMPLE = {"string": "-x y", "number": -1e-05, "integer": 512, "boolean": True}


def sample(tool, skip=()):
    """Every argument of a tool, with values that a careless command line would mistake for options."""
    given = {}
    for key, spec in tool["inputSchema"]["properties"].items():
        if key in skip:
            continue
        given[key] = spec["enum"][-1] if "enum" in spec else SAMPLE.get(spec["type"], [1.0, 2.0, 3.0])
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
                args = sculta_bridge._parse(argv[1:])
                self.assertEqual(args.cmd, key)
        self.assertEqual(sculta_bridge._parse(self.argv("t3build_sculta_eval", ("script",))[1:]).code, "-x y")

    def test_physics_options(self):
        args = engine.parse(self.argv("t3build_physics"))
        self.assertEqual((args.mode, args.torque, args.rpm), ("mechanism", -1e-05, -1e-05))
        self.assertTrue(args.flick and args.free_base)
        args = cli.parse(self.argv("t3build_live_physics", skip=("stop",)))
        self.assertEqual((args.mode, args.free_base), ("free", True))
        self.assertIsNone(engine.parse(["physics", "x"]).duration)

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
        server = {"url": "http://127.0.0.1:1234/", "port": 1234, "pid": 1}
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(cli, "server", return_value=server), \
                mock.patch.object(cli.environment, "begin", return_value=False):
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
                (["import", "--file", "x"], None),
            ):
                with self.subTest(argv), mock.patch.object(cli, "engine", return_value=done) as run:
                    self.assertEqual(self.call("easyeda", *argv)[0], 0)
                    self.assertEqual(run.call_args.args[:2], (["easyeda", *argv], project))

    def test_help_lists_the_new_commands(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), self.assertRaises(SystemExit):
            cli.main(["--help"])
        self.assertRegex(out.getvalue(), r"(?s)\n    easyeda .*\n    sculta ")

    def test_replay_scrubs_paths_in_all_events(self):
        from open3dbuilds.live import Live

        home = str(Path.home().resolve())
        with tempfile.TemporaryDirectory() as tmp:
            proj = Path(tmp) / "proj"
            proj.mkdir()
            live = Live(proj)
            live.create()
            live.emit("run.start", run=1, t=1.0)
            live.emit(
                "run.end",
                run=1,
                ok=False,
                t=2.0,
                error={"message": f"missing {home}/secret/part.step", "file": f"{proj}/design.py", "source": "secret_code()"},
            )
            live.emit("note", id="n1", text=f"Publish failed: FileNotFoundError: '{home}/secret/part.step'")
            live.emit("run.start", run=2, t=3.0)
            out = Path(tmp) / "replay.html"
            cli.replay(live, out)
            html = out.read_text(encoding="utf-8")
            self.assertNotIn(home, html)
            self.assertNotIn(str(proj.resolve()), html)
            self.assertNotIn("secret_code()", html)
            blob = html.split('<script id="replay" type="application/json">', 1)[1].split("</script>", 1)[0]
            payload = json.loads(blob)
            events = payload["events"]
            err = next(e["error"] for e in events if e.get("type") == "run.end" and e.get("run") == 1)
            self.assertEqual(err["file"], "<project>/design.py")
            self.assertEqual(err["message"], "missing ~/secret/part.step")
            note = next(e["text"] for e in events if e.get("type") == "note")
            self.assertIn("~/secret/part.step", note)
            self.assertTrue(any(e.get("type") == "run.end" and e.get("run") == 2 and e.get("ok") is False for e in events))


if __name__ == "__main__":
    unittest.main(verbosity=2)
