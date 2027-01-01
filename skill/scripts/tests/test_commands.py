"""The one table of commands, the one file of geometry, and what a strength study may claim."""
from __future__ import annotations

import ast
import hashlib
import inspect
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import commands

RUNNING = [c for c in commands.COMMANDS if c.run]
PROJECT = "/tmp/a project"


class Table(unittest.TestCase):
    def test_mcp_contract(self):
        tools = [c.mcp() for c in commands.BY_TOOL.values()]
        self.assertEqual(len(tools), 40)
        digest = hashlib.sha256(json.dumps(tools, sort_keys=True).encode()).hexdigest()[:16]
        self.assertEqual(digest, "ff19df1aa5f99fff", "The MCP contract changed. If that is on purpose, put the new digest here")

    def test_options_are_defined_only_here(self):
        users = [f.name for f in sorted([*SCRIPTS.glob("*.py"), *SCRIPTS.glob("open3dbuilds/*.py")])
                 if re.search(r"\badd_argument\(|\bArgumentParser\(|\binputSchema\b", f.read_text("utf-8"))]
        self.assertEqual(users, ["commands.py"])

    def test_defaults_of_the_functions(self):
        from open3dbuilds import circuit, firmware, imports

        # These hand their options on to another function, which has the default.
        inner = {"inspect": imports.read_shapes, "circuit from-pcb": circuit.simulate_pcb_power_tree, "firmware flash": firmware.flash,
                 "firmware step": firmware.step}
        for command in RUNNING:
            if not command.help:  # cli.py starts it and always says everything
                continue
            taken = dict(inspect.signature(command.function()).parameters)
            if command.words in inner:
                self.assertEqual([p.kind for p in taken.values()][-1], inspect.Parameter.VAR_KEYWORD)
                taken = {**inspect.signature(inner[command.words]).parameters, **taken}
            for p in command.params:
                if not p.arg or p.dest in ("project", "path"):
                    continue
                with self.subTest(command.words, parameter=p.name):
                    self.assertIn(p.inverts or p.arg, taken)
                    has = taken[p.inverts or p.arg].default
                    if p.need or has is inspect.Parameter.empty:
                        continue
                    wants = p.value(p.default)
                    wants = not wants if p.inverts else wants
                    if wants in (None, False, "", []):
                        self.assertFalse(has)
                    else:
                        self.assertEqual(list(has) if isinstance(has, tuple) else has, wants)

    def test_choices_are_those_of_the_modules(self):
        from open3dbuilds import circuit, firmware, look, pcb_gen, render, sculta_bridge

        def choices(words, name):
            p = commands.BY_WORDS[words].offered[name]
            return set(p.among or p.kind)

        self.assertEqual(choices("circuit simulate", "preset"), set(circuit.MOTOR_PRESETS))
        self.assertEqual(choices("pcb generate", "template"), set(pcb_gen.BOARD_TEMPLATES))
        self.assertEqual(choices("firmware step", "btn"), set(firmware.BUTTONS))
        self.assertEqual(choices("look", "view"), set(look.VIEWS))
        self.assertEqual(choices("sculta render", "view"), set(sculta_bridge.VIEWS))
        self.assertEqual(choices("render", "shot"), set(render.SHOTS))
        self.assertEqual(choices("render", "backend"), set(render.BACKENDS))
        self.assertEqual(choices("render", "background"), set(render.BACKGROUNDS))

    def test_version_flag_and_switch_false_mcp_forwarding(self):
        from open3dbuilds import __version__

        for flag in ("--version", "-V"):
            done = subprocess.run([sys.executable, "-S", "-B", str(SCRIPTS / "cli.py"), flag],
                                  capture_output=True, text=True, timeout=15)
            self.assertEqual(done.returncode, 0, done.stderr)
            self.assertEqual(done.stdout.strip(), f"t3build {__version__}")

        # MCP switch with default=True MUST emit --no-<flag> when False is passed.
        sec = commands.BY_WORDS["section"]
        argv = sec.argv({"project": PROJECT, "include_keepouts": False})
        self.assertIn("--no-include-keepouts", argv)
        parsed = commands.parse(argv)
        self.assertFalse(parsed.include_keepouts)

        # verify --process, render, and promote parse cleanly via both CLI and MCP argv.
        ver = commands.BY_WORDS["verify"]
        v_args = commands.parse(ver.argv({"project": PROJECT, "process": "jlc3dp_8001_clear"}))
        self.assertEqual(v_args.process, "jlc3dp_8001_clear")
        ren = commands.BY_WORDS["render"]
        r_args = commands.parse(ren.argv({"project": PROJECT, "shot": "lineup", "fast": True}))
        self.assertEqual((r_args.shot, r_args.fast), ("lineup", True))
        pro = commands.BY_WORDS["promote"]
        p_args = commands.parse(pro.argv({"project": PROJECT, "source": "v001", "force": True}))
        self.assertEqual((p_args.from_, p_args.force) if hasattr(p_args, "from_") else (getattr(p_args, "from"), p_args.force), ("v001", True))

    def test_one_friction(self):
        from open3dbuilds import live_physics

        friction = commands.default("physics", "friction")
        self.assertEqual(friction, 0.6)
        self.assertIn('default("physics", "friction")', inspect.getsource(live_physics))
        page = (SCRIPTS.parent / "assets/studio/try.js").read_text("utf-8")
        self.assertEqual({float(x) for x in re.findall(r"(?i)\bfriction\w*\s*[:=]\s*([\d.]+)", page)}, {friction})

    def test_same_values_from_command_line_agent_and_studio(self):
        for command in RUNNING:
            needed = {"project": PROJECT, "title": "t", "summary": "s", "file": "/tmp/f", "to": "obj"}
            given = {n: needed[n] for n, p in command.offered.items() if p.need and n in needed}
            if not command.doc or len(given) < sum(p.need for p in command.offered.values()):
                continue
            with self.subTest(command.words):
                args = commands.parse(command.argv(given))
                self.assertIs(commands.of(args), command)
                by_line, by_page = command.values(args), command.read({k: v for k, v in given.items() if k != "to"})
                for key in by_page.keys() - {"formats", "probe_size_mm"}:
                    self.assertEqual(by_line[key] or None, by_page[key] or None, key)

    def test_studio_reads_strictly(self):
        simulate = commands.BY_WORDS["circuit simulate"]
        self.assertEqual(simulate.read({})["duration_ms"], 12.0)
        self.assertTrue(simulate.read({})["flyback_diode"])
        self.assertFalse(simulate.read({"flybackDiode": False})["flyback_diode"])
        for wrong in ({"pwmDuty": "75"}, {"pwmDuty": True}, {"pwmDuty": float("nan")}, {"flybackDiode": "false"}, {"preset": ["a"]}):
            with self.assertRaises(ValueError, msg=wrong):
                simulate.read(wrong)
        # A page must not be able to name files on this computer.
        for command in RUNNING:
            paths = {p.arg for p in command.params if p.kind == "path"}
            self.assertFalse(paths & set(command.read({p.arg: "/etc/passwd" for p in command.params if p.arg in paths})), command.words)

    def test_imported_board_is_kept_without_a_template(self):
        command = commands.BY_WORDS["pcb generate"]
        self.assertIsNone(command.values(commands.parse(["pcb", "generate", PROJECT]))["template"])
        self.assertIsNone(command.read({})["template"])

    def test_wrong_calls(self):
        for argv, problem in ((["physics"], "required: project"), (["physics", "p", "--mode", "fly"], "invalid choice"),
                              (["physics", "p", "--probe-size", "1", "2", "3", "4"], "expected 1 to 3 numbers"),
                              (["firmware", "step", "p", "--btn", "btn_x"], "choose from btn_a")):
            with self.assertRaisesRegex(SystemExit, problem):
                commands.parse(argv)
        for given, problem in (({"project": "p", "speed": 1}, "Unknown argument.*speed"), ({}, "Missing argument: project"),
                               ({"project": "p", "force": [1, 2]}, "Invalid force: expected 3 numbers"),
                               ({"project": "p", "flick": "false"}, "Invalid flick: expected true or false")):
            with self.assertRaisesRegex(ValueError, problem):
                commands.BY_WORDS["physics"].argv(given)

    def test_starts_with_the_standard_library_alone(self):
        """-S leaves site-packages out, so any package that is needed would fail here."""
        for file in ("commands.py", "cli.py", "mcp_server.py"):
            ast.parse((SCRIPTS / file).read_text("utf-8"), feature_version=(3, 9))
        for argv in (["commands.py"], ["cli.py", "--help"], ["cli.py", "physics", "--help"]):
            done = subprocess.run([sys.executable, "-S", "-B", str(SCRIPTS / argv[0]), *argv[1:]], capture_output=True, text=True, timeout=30)
            self.assertEqual(done.returncode, 0, done.stderr)
        asked = "".join(json.dumps({"jsonrpc": "2.0", "id": i, "method": m}) + "\n"
                        for i, m in enumerate(("initialize", "tools/list", "ping", "no/such")))
        done = subprocess.run([sys.executable, "-S", "-B", str(SCRIPTS / "mcp_server.py")], input=asked, capture_output=True, text=True,
                              timeout=30)
        first, tools, ping, unknown = map(json.loads, done.stdout.splitlines())
        self.assertIn("tools", first["result"]["capabilities"])
        self.assertEqual(len(tools["result"]["tools"]), 40)
        self.assertEqual(ping["result"], {})
        self.assertEqual(unknown["error"]["code"], -32601)


class Geometry(unittest.TestCase):
    BOARD = """import cadquery as cq
def build(d):
    board = cq.Workplane().box(60, 40, 1.6).faces(">Z").workplane()
    board = board.rarray(3, 3, 18, 12).circle(0.5).extrude(3).faces("<Z").workplane().rarray(3, 3, 18, 12).hole(0.4)
    d.part("case", cq.Workplane(origin=(0, 0, -6)).box(66, 46, 4), material="PLA")
    d.part("lid", cq.Workplane(origin=(0, 0, 14)).box(10, 10, 2), material="Unobtainium")
    d.part("pcb", board, process="reference", color="#0a7a3a")
    d.stress("lid", fixed="-x", loaded="+x", force=(0, 0, -5), young=2400, size=3)
"""

    @classmethod
    def setUpClass(cls):
        from open3dbuilds import pipeline

        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.project = Path(folder.name).resolve() / "board"
        cls.project.mkdir()
        (cls.project / "design.py").write_text(cls.BOARD, "utf-8")
        pipeline.build(cls.project)
        cls.files = cls.project / "versions/v001/files"

    def test_board_loads_in_a_tenth_of_a_second_without_the_design(self):
        from open3dbuilds import physics, scene

        with mock.patch("runpy.run_path", side_effect=AssertionError("design.py ran")):
            spent = []
            for _ in range(3):
                start = time.perf_counter()
                loaded = physics.load_scene(self.project)
                spent.append(time.perf_counter() - start)
            self.assertLess(min(spent), 0.1)
            result = physics.simulate(self.project, mode="drop", duration_s=0.05)
        self.assertEqual([p["id"] for p in loaded["parts"]], ["case", "lid", "pcb"])
        self.assertEqual(result["scope"]["parts"]["reference"], ["pcb"])
        self.assertEqual(set(scene.read(self.files)), {"case", "lid", "pcb"})

    def test_published_once(self):
        page = (self.files.parent / "index.html").read_text("utf-8")
        project = re.search(r'<script id="project" type="application/json">([^<]+)</script>', page)
        self.assertEqual(list(json.loads(project[1])), ["report"])
        import zipfile

        with zipfile.ZipFile(self.files.parent / "kit.zip") as kit:
            self.assertTrue(any(name.endswith("scene.npz") for name in kit.namelist()))

    def test_version_of_an_older_release(self):
        """It had references only in its page and solids only in the GLB."""
        import base64
        import shutil

        import numpy as np
        from open3dbuilds import scene

        old = self.project.parent / "old"
        self.addCleanup(shutil.rmtree, old, ignore_errors=True)
        shutil.copytree(self.project, old)
        version = old / "versions/v001"
        meshes = scene.read(version / "files")
        (version / "files/scene.npz").unlink()
        pcb = {k: base64.b64encode(np.asarray(getattr(meshes["pcb"], k), kind).tobytes()).decode()
               for k, kind in (("vertices", "<f4"), ("faces", "<u4"))}
        page = json.dumps({"report": {}, "meshes": {"pcb": pcb}})
        (version / "index.html").write_text(f'<script id="project" type="application/json">{page}</script>', "utf-8")
        with mock.patch("runpy.run_path", side_effect=AssertionError("design.py ran")):
            for part in scene.load(old)["parts"]:
                np.testing.assert_allclose(part["mesh"].bounds, meshes[part["id"]].bounds, atol=1e-4)
            (version / "index.html").unlink()
            with self.assertRaisesRegex(ValueError, "v001 has no geometry for pcb. Run build again"):
                scene.load(old)

    def test_page_does_not_judge_an_unknown_material(self):
        from open3dbuilds.t3_preview import render_html

        study = render_html(self.project)[1]["studies"][0]
        self.assertEqual((study["verdict"], study["yieldMpa"], study["safetyFactor"]), ("notEvaluated", None, None))
        self.assertGreater(study["peak"], 0)
        self.assertIn("Unobtainium", study["ja"][study["reason"]])
        report = json.loads((self.files / "report.json").read_text("utf-8"))
        self.assertEqual(report["studies"][0]["verdict"], "notEvaluated")


class Strength(unittest.TestCase):
    def test_verdicts(self):
        from open3dbuilds.materials import TABLE
        from open3dbuilds.stress import strength

        limit = TABLE["PLA"].yield_mpa
        for peak, p95, verdict in ((limit / 3, 1, "pass"), (limit / 1.9, 1, "review"), (limit / 1.2, limit / 1.2, "marginal"),
                                   (limit * 2, limit * 2, "weak")):
            result = strength("pla", peak, p95)
            self.assertEqual((result["verdict"], result["yieldMpa"]), (verdict, limit))
            self.assertAlmostEqual(result["safetyFactor"], limit / peak, 2)
            self.assertIn(result["verdictText"], result["ja"])

    def test_nothing_is_assumed_for_an_unknown_material(self):
        from open3dbuilds.stress import strength

        for material in ("Unobtainium", "", None):
            result = strength(material, 0.001, 0.001)
            self.assertEqual(result["verdict"], "notEvaluated")
            for key in ("yieldMpa", "safetyFactor", "filteredSafetyFactor", "peakPctStrength"):
                self.assertIsNone(result[key])
            self.assertIn("判定していません", result["ja"][result["reason"]])


COIL = """import cadquery as cq
import numpy as np

def coil():
    \"\"\"A closed bar of 7 x 7 mm with one long face per side, which the volume integral of the CAD kernel gets 2 % wrong.\"\"\"
    def center(t):
        r = 60 + 12 * np.cos(3 * t)
        return np.stack([r * np.cos(t), r * np.sin(t), 12 * np.sin(3 * t)], -1)
    t = np.linspace(0, 2 * np.pi, 41)
    along = center(t + 1e-4) - center(t - 1e-4)
    along /= np.linalg.norm(along, axis=1)[:, None]
    out = center(t) * (1, 1, 0)
    out -= (out * along).sum(1)[:, None] * along
    out /= np.linalg.norm(out, axis=1)[:, None]
    side = np.cross(along, out)
    rails = [(center(t) + 3.5 * (u * out + v * side))[:-1] for u, v in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    edges = [cq.Edge.makeSpline([cq.Vector(*map(float, p)) for p in rail], periodic=True) for rail in rails]
    faces = [cq.Face.makeRuledSurface(edges[k], edges[(k + 1) % 4]) for k in range(4)]
    solid = cq.Solid.makeSolid(cq.Shell.makeShell(faces))
    return solid if solid.Volume() > 0 else cq.Solid(solid.wrapped.Reversed())

def build(d):
"""


class Weight(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.project = Path(folder.name).resolve()

    def write(self, *lines):
        (self.project / "design.py").write_text(COIL + "".join(f"    {line}\n" for line in lines), encoding="utf-8")

    def test_a_converged_mesh_outweighs_a_wrong_integral(self):
        from open3dbuilds import pipeline, step

        self.write('d.part("coil", coil(), mass=100)')
        stepped = step.step(self.project)
        self.assertNotIn("build would stop", str(stepped))
        part, = pipeline.build(self.project)["parts"]
        area_times_length = 49 * 440.5  # the section stays at right angles to the centre line, so this is the volume
        self.assertAlmostEqual(part["volume"] / area_times_length, 1, 2)
        self.assertLess(part["meshVolumeError"], .002)
        self.assertAlmostEqual(part["solidGrams"], 100)
        self.assertIn(f"{part['volume'] / 1000:.3g} cm³", stepped["sizes"]["coil"])

    def test_a_coarse_mesh_stops_step_and_build_alike(self):
        from open3dbuilds import pipeline, step

        self.write("d.tolerance, d.angle = 1, 1", 'd.part("ball", cq.Workplane().sphere(3))')
        warning, = [w for w in step.step(self.project)["warnings"] if "build would stop here" in w]
        self.assertRegex(warning, "ball: mesh volume differs from B-rep by .*refine tessellation")
        with self.assertRaisesRegex(ValueError, "ball: mesh volume differs from B-rep"):
            pipeline.build(self.project)

    def test_a_material_without_its_density_is_named(self):
        from open3dbuilds import pipeline

        self.write("d.lang = 'en'", "box = lambda i: cq.Workplane().box(10, 10, 10).translate((20 * i, 0, 0))",
                   'd.part("rail", box(0), material="Aluminum 6061")', 'd.part("foot", box(1), material="Aluminum 6061", process="cut")',
                   'd.part("odd", box(2), material="Unobtainium")', 'd.part("plain", box(3))',
                   'd.part("petg", box(4), material="PETG-CF")', 'd.part("dense", box(5), material="steel", density=7.85)',
                   'd.part("weighed", box(6), material="steel", mass=8)', 'd.part("desk", box(7), material="steel", process="reference")',
                   'd.part("screw", box(8), material="steel", process="buy")')
        report = pipeline.build(self.project)
        found = [w for w in report["printWarnings"] if "density" in w]
        self.assertEqual(len(found), 1, found)
        self.assertRegex(found[0], r'^odd: .*"Unobtainium".*1\.24 g/cm³')
        grams = {p["id"]: p["solidGrams"] for p in report["parts"]}
        for key, weight in dict(rail=2.7, odd=1.24, plain=1.24, petg=1.27, dense=7.85, weighed=8).items():
            self.assertAlmostEqual(grams[key], weight, msg=key)
        self.assertIsNone(grams["screw"])


class Pins(unittest.TestCase):
    def test_the_engine_folder_depends_on_the_core_alone(self):
        from open3dbuilds import environment

        self.assertEqual(environment.folder().name, f"engine-{environment.digest(environment.CORE)}")
        locked = {name: environment.SCRIPTS.joinpath(name).read_text(encoding="utf-8") for name in
                  ("requirements.txt", "requirements-physics.txt", "requirements-studies.txt")}
        numpy = {re.search(r"^numpy==(\S+)", text, re.M)[1] for text in locked.values()}
        self.assertEqual(len(numpy), 1)  # installed one after the other, they must not replace each other's packages
        for name in ("mujoco", "websockets"):
            self.assertRegex(locked["requirements-physics.txt"], rf"(?m)^{name}==")

    def test_doctor_names_a_replaced_package(self):
        from open3dbuilds import doctor

        pins = doctor._pinned()
        self.assertEqual(doctor._drift(pins), [])
        self.assertEqual(doctor._drift({}), [])
        self.assertEqual(doctor._drift({**pins, "numpy": "9.9", "other": "1"}),
                         [{"package": "numpy", "installed": "9.9", "pinned": pins["numpy"]}])
        probe = {"ok": True, "packages": {}, "drift": doctor._drift({"numpy": "9.9"})}
        with mock.patch.object(doctor, "_engine_python", return_value=None), \
             mock.patch.object(doctor, "_probe_engine_packages", return_value=probe):
            health = doctor.doctor(offline=True)
        self.assertFalse(health["checks"]["pins"]["ok"])
        self.assertIn(f"numpy 9.9 is installed, but this release is locked to {pins['numpy']}", health["warnings"][0])
        self.assertIn("t3build update mujoco", health["installHint"])

    def test_an_update_keeps_to_the_locked_versions(self):
        from open3dbuilds import doctor

        with mock.patch.object(doctor.subprocess, "run") as run:
            run.return_value = mock.Mock(returncode=0, stdout="", stderr="")
            doctor._install_mujoco(Path("python"))
        command = run.call_args[0][0]
        self.assertIn("--require-hashes", command)
        self.assertNotIn("--upgrade", command)


class Core(unittest.TestCase):
    def test_body(self):
        import trimesh
        from open3dbuilds.scene import Body

        box = trimesh.creation.box([10, 20, 30])
        box.apply_translation([1, 2, 3])
        solid = Body.of(dict(id="a", mesh=box, density=1.5, material="PLA"))
        self.assertAlmostEqual(solid.mass, 9.0)
        self.assertLess(abs(solid.com - [1, 2, 3]).max(), 1e-9)
        wanted = [9 * (20**2 + 30**2) / 12, 9 * (10**2 + 30**2) / 12, 9 * (10**2 + 20**2) / 12]
        self.assertLess(abs(solid.inertia.diagonal() - wanted).max(), 1e-6)
        opened = Body.of(dict(id="b", mesh=trimesh.Trimesh(box.vertices, box.faces[1:]), density=1.5))
        self.assertAlmostEqual(opened.mass, 4.5)

    def test_studies_and_joints_speak_the_same_words(self):
        from open3dbuilds.scene import GROUND, relations_of

        study = dict(id="arm", fixed="-x", loaded=["+z", [0, 0, 0], [1, 1, 1]], force=(0, 0, -5))
        fix, load = relations_of(studies=[study])
        self.assertEqual((fix.kind, fix.value, fix.a.body, fix.a.normal, fix.a.patch, fix.b, fix.study),
                         ("joint", {"kind": "fixed"}, "arm", (-1, 0, 0), None, GROUND, 1))
        self.assertEqual((load.kind, load.value, load.a.patch), ("load", [0, 0, -5], ((0, 0, 0), (1, 1, 1))))
        turn = dict(slide=[0, 0, 0], axis=[0, 0, 1], pivot=[5, 0, 0], degrees=90)
        joint, = relations_of([dict(id="wheel", motion=turn), dict(id="base", motion={})])
        self.assertEqual((joint.kind, joint.a.body, joint.a.at, joint.motion), ("joint", "wheel", (5, 0, 0), turn))
        with self.assertRaisesRegex(ValueError, "faces must be"):
            relations_of(studies=[dict(study, fixed="left")])


if __name__ == "__main__":
    unittest.main(verbosity=2)
