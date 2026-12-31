"""Sculta bridge against the real sculta binary and the real CAD engine. Writes to temporary folders only.

Run with the engine Python: ~/.cache/open3dbuilds/engine-*/bin/python tests/test_sculta_bridge.py
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest import mock

sys.dont_write_bytecode = True
SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from PIL import Image  # noqa: E402

from open3dbuilds import pipeline, sculta_bridge as bridge  # noqa: E402

PLATE = """units("mm")
plate = box(40, 30, 4, z0=0) | cut(cyl(3, 10), at=[(12, 8, 2), (-12, -8, 2)])
  | mat("alu", color=(0.7, 0.72, 0.75), metallic=0.9, roughness=0.3)
"""

# A boss sunk into the plate, a post touching nothing and two instanced pins.
SCENE = (
    PLATE
    + """boss = cyl(6, 9, z0=3, at=(5, 3, 0)) | mat("red", color=(0.8, 0.1, 0.1))
post = cyl(3, 8, z0=0, at=(35, 0, 0))
_pin = cyl(1.5, 5, z0=0)
inst(_pin, at=[(-30, 0, 0), (-36, 0, 0)], name="pin")
"""
)

CAD_DESIGN = """import cadquery as cq


def build(d):
    d.title = "CAD"
    d.part("body", cq.Workplane("XY").box(20, 10, 5), process="print")
    d.part("sheet", cq.Workplane("XY").box(20, 10, 3).translate((0, 20, 0)), process="cut", material="Acrylic")
    d.part("screw", cq.Workplane("XY").circle(2).extrude(6).translate((30, 0, 0)), process="buy")
    d.part("pcb", cq.Workplane("XY").box(5, 5, 1).translate((0, -20, 0)), process="reference")
"""


def temporary(case):
    folder = tempfile.TemporaryDirectory(prefix="sculta-test-")
    case.addCleanup(folder.cleanup)
    return Path(folder.name).resolve()


def extents(path):
    return trimesh.load_scene(path).extents


def report_of(project):
    return json.loads((pipeline.versions(project)[-1] / "files/report.json").read_text())


class Status(unittest.TestCase):
    def test_reports_the_installed_version(self):
        answer = bridge.status()
        self.assertTrue(answer["available"])
        self.assertEqual(answer["version"], "0.6.0")
        self.assertEqual(answer["path"], bridge.find_sculta())

    def test_falls_back_to_path_lookup(self):
        with mock.patch.object(Path, "home", return_value=temporary(self)):
            with mock.patch("shutil.which", return_value="/somewhere/sculta"):
                self.assertEqual(bridge.find_sculta(), "/somewhere/sculta")

    def test_missing_binary_is_a_clear_error_and_writes_nothing(self):
        project = temporary(self) / "p"
        with mock.patch.object(bridge, "find_sculta", return_value=None):
            self.assertFalse(bridge.status()["available"])
            answer = bridge.main(["eval", str(project), "--code", PLATE])
        self.assertFalse(answer["ok"])
        self.assertIn("not installed", answer["error"])
        self.assertFalse(project.exists())


class Evaluate(unittest.TestCase):
    def test_single_part_builds_and_verifies(self):
        project = temporary(self) / "single"
        answer = bridge.eval_to_project(project, code=PLATE, title="Plate")
        self.assertEqual((answer["design"], answer["watertight"], answer["warnings"]), ("written", True, []))
        np.testing.assert_allclose(answer["sizeMm"], [40, 30, 4], atol=1e-3)
        self.assertEqual(answer["parts"][0]["file"], "sculta_model.stl")
        stl = trimesh.load_mesh(project / "inputs/sculta_model.stl")
        self.assertTrue(stl.is_volume)
        np.testing.assert_allclose(stl.extents, [40, 30, 4], atol=1e-3)
        np.testing.assert_allclose(extents(project / "inputs/sculta_model.glb"), [0.04, 0.004, 0.03], atol=1e-6)
        with Image.open(project / "sculta_preview.png") as picture:
            self.assertEqual(picture.size, (1024, 1024))

        report = pipeline.build(project)
        (part,) = report["parts"]
        self.assertEqual((part["id"], part["color"], part["metallic"] > 0.8), ("plate", "#b3b8bf", True))
        self.assertEqual(report["title"], "Plate")
        self.assertEqual(report["beds"], 1)
        self.assertIn("plate-01.3mf", report["files"])
        self.assertEqual(pipeline.verify(project)["parts"], 1)

    def test_scene_keeps_parts_fuses_overlaps_and_uses_the_largest_finish(self):
        project = temporary(self) / "scene"
        answer = bridge.eval_to_project(project, code=SCENE)
        self.assertEqual({p["id"] for p in answer["parts"]}, {"plate", "boss", "post", "pin_0", "pin_1"})
        for part in answer["parts"]:
            self.assertTrue(trimesh.load_mesh(project / "inputs" / part["file"]).is_volume, part["id"])

        report = pipeline.build(project)
        parts = {p["id"]: p for p in report["parts"]}
        self.assertEqual(set(parts), {"plate", "post", "pin_0", "pin_1"})
        self.assertEqual(parts["plate"]["color"], "#b3b8bf")
        np.testing.assert_allclose(parts["plate"]["size"], [40, 30, 12], atol=1e-3)
        self.assertEqual(report["interference"]["maxOverlap"], 0)
        self.assertEqual(pipeline.verify(project)["parts"], 4)

    def test_scale_and_new_geometry_reach_a_kept_design(self):
        project = temporary(self) / "rescale"
        bridge.eval_to_project(project, code=SCENE)
        first = (project / "design.py").read_text()
        own = project / "inputs/sculta_parts/mine.stl"
        own.write_bytes(b"not listed in the manifest")

        answer = bridge.eval_to_project(project, code=PLATE, scale=2)
        self.assertEqual(answer["design"], "kept")
        self.assertNotIn("hint", answer)
        self.assertEqual((project / "design.py").read_text(), first)
        self.assertEqual([p.name for p in (project / "inputs/sculta_parts").iterdir()], ["mine.stl"])
        np.testing.assert_allclose(answer["sizeMm"], [80, 60, 8], atol=1e-3)
        np.testing.assert_allclose(pipeline.build(project)["size"], [80, 60, 8], atol=1e-3)

    def test_a_foreign_design_is_kept_until_forced_and_then_backed_up(self):
        project = temporary(self)
        (project / "design.py").write_text("# mine\n")
        answer = bridge.eval_to_project(project, code=PLATE)
        self.assertEqual(answer["design"], "kept")
        self.assertIn("--force", answer["hint"])
        self.assertEqual((project / "design.py").read_text(), "# mine\n")
        self.assertTrue((project / "inputs/sculta_model.stl").is_file())

        answer = bridge.eval_to_project(project, code=PLATE, force=True)
        self.assertEqual(answer["design"], "written")
        self.assertEqual(Path(answer["backup"]).read_text(), "# mine\n")
        self.assertIn(bridge.MARKER, (project / "design.py").read_text())
        self.assertNotIn("backup", bridge.eval_to_project(project, code=PLATE, force=True))
        self.assertEqual(len(list(project.glob("design.py.bak-*"))), 1)

    def test_script_file_resolves_its_own_imports(self):
        root = temporary(self)
        source = root / "src"
        source.mkdir()
        (source / "part.sculta").write_text('units("mm")\nx = load("block.stl")\n')
        trimesh.creation.box((10, 20, 30)).export(source / "block.stl")
        answer = bridge.eval_to_project(root / "p", script=source / "part.sculta")
        np.testing.assert_allclose(answer["sizeMm"], [10, 20, 30], atol=1e-3)
        self.assertEqual(report_title(root / "p"), "part")

    def test_failures_leave_the_project_alone(self):
        root = temporary(self)
        project = root / "p"
        for code, said in (("a = nope(3)", "unknown function"), ("x = 1", "empty scene")):
            with self.assertRaisesRegex(ValueError, said):
                bridge.eval_to_project(project, code=code)
        for kwargs in ({}, {"code": PLATE, "script": root / "a"}, {"script": root / "absent.sculta"}):
            with self.assertRaises(ValueError):
                bridge.eval_to_project(project, **kwargs)
        for scale in (0, -1, float("nan"), float("inf")):
            with self.assertRaisesRegex(ValueError, "scale"):
                bridge.eval_to_project(project, code=PLATE, scale=scale)
        self.assertFalse(project.exists())

    def test_warns_about_metres_cavities_and_loose_bodies(self):
        root = temporary(self)

        def warnings(name, code):
            return " ".join(bridge.eval_to_project(root / name, code=code)["warnings"])

        self.assertIn('units("mm")', warnings("metres", "a = box(40, 30, 4)"))
        self.assertIn("Closed cavity in shell_", warnings("hollow", 'units("mm")\nshell_ = sphere(8) | cut(sphere(5))'))
        loose = warnings("loose", 'units("mm")\npins = box(3, 3, 3) | array(3, (6, 0, 0))')
        self.assertIn("pins (3)", loose)
        self.assertEqual([p["id"] for p in pipeline.build(root / "loose")["parts"]], ["pins", "pins_2", "pins_3"])


def report_title(project):
    return json.loads((project / "inputs/sculta_model.json").read_text())["title"]


class Built(unittest.TestCase):
    """One built Sculta project and one built CAD project, shared by the read-only commands."""

    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory(prefix="sculta-test-")
        cls.addClassCleanup(folder.cleanup)
        root = Path(folder.name).resolve()
        cls.sculta, cls.cad, cls.unbuilt = root / "sculta", root / "cad", root / "unbuilt"
        bridge.eval_to_project(cls.sculta, code=SCENE)
        pipeline.build(cls.sculta)
        cls.cad.mkdir()
        (cls.cad / "design.py").write_text(CAD_DESIGN)
        pipeline.build(cls.cad)
        bridge.eval_to_project(cls.unbuilt, code=PLATE)

    def test_render(self):
        answer = bridge.render_quad(self.sculta)
        self.assertEqual((answer["png"], answer["version"]), (str(self.sculta / "sculta_quad.png"), "v001"))
        with Image.open(answer["png"]) as picture:
            image = np.asarray(picture.convert("RGB")).astype(int)
        self.assertEqual(image.shape, (1024, 1024, 3))
        # The post has no material and takes the engine's default teal.
        teal = (image[..., 1] - image[..., 0] > 15).sum()
        self.assertGreater(teal, 1000)
        out = temporary(self) / "deep/top.png"
        bridge.render_quad(self.sculta, out=out, size=256, view="top")
        with Image.open(out) as picture:
            self.assertEqual(picture.size, (256, 256))

    def test_draw(self):
        answer = bridge.draw_blueprint(self.sculta)
        svg = Path(answer["svg"]).read_text()
        self.assertIn("SIZE: 75.500 x 30.000 x 12.000 mm", svg)
        one = bridge.draw_blueprint(self.sculta, part="post", out=temporary(self) / "post.svg")
        self.assertIn("SIZE: 6.000 x 6.000 x 8.000 mm", Path(one["svg"]).read_text())

    def test_collinear_and_valid_bolt_callouts(self):
        # A deterministic reproduction of Sculta's unstable fit, including the dashed guide.
        def group(points, diameter):
            marks = "".join(f'<line x1="{x-2}" x2="{x+2}" y1="{y}" y2="{y}"/>'
                            f'<line x1="{x}" x2="{x}" y1="{y-2}" y2="{y+2}"/>' for x, y in points)
            return (f'<circle r="{diameter}" stroke-dasharray="6,3,1.5,3"/>{marks}'
                    f'<text>4 × Ø1.6 on Ø{diameter} bolt circle</text>')

        line = [(10, 10), (30, 30), (20, 20), (40, 40)]
        square = [(10, 10), (10, 30), (30, 30), (30, 10)]
        fixture = ('<svg><g class="feature-callouts">' + group(line, 274216298.82)
                   + group(line, 9) + group(square, 12) + group(square, 300) + '</g></svg>')

        def draw(args, tmp, script):
            self.assertIn("--callouts", args)
            (tmp / "drawing.svg").write_text(fixture)

        with mock.patch.object(bridge, "_run", side_effect=draw):
            answer = bridge.draw_blueprint(self.sculta, out=temporary(self) / "plate.svg")
        svg = Path(answer["svg"]).read_text()
        self.assertNotIn("274216298", svg)
        self.assertEqual(svg.count("4 × Ø1.6 (in-line)"), 2)
        self.assertIn("4 × Ø1.6 on Ø12 bolt circle", svg)
        self.assertEqual(svg.count("bolt circle"), 1)
        self.assertEqual(svg.count("<circle "), 1)

    def test_four_holes_drawn_from_cad(self):
        for points, circular in (
            ([(-9, -2.08), (-3, 0.14), (3, 2.36), (9, 4.58)], False),
            ([(-9, -6), (-9, 6), (9, -6), (9, 6)], True),
        ):
            with self.subTest(points=points):
                root = temporary(self)
                (root / "design.py").write_text(f"""from __future__ import annotations
import cadquery as cq
def build(d):
    d.title = "Four holes"
    top = cq.Workplane("XY").box(30, 20, 4).faces(">Z").workplane()
    d.part("plate", top.pushPoints({points}).hole(1.6))
""")
                pipeline.build(root)
                svg = Path(bridge.draw_blueprint(root, part="plate")["svg"]).read_text()
                self.assertIn("4 × Ø1.6", svg)
                self.assertEqual("bolt circle" in svg, circular)
                if circular:
                    self.assertIn("on Ø21.633 bolt circle", svg)

    def test_bolt_circle_limits(self):
        label = "<text>4 × Ø1.6 on Ø80 bolt circle</text>"
        self.assertEqual(bridge._sanitize_callouts(label, [40, 30, 4]), label)
        self.assertEqual(bridge._sanitize_callouts(label, [30, 20, 4]), "<text>4 × Ø1.6</text>")
        huge = label.replace("Ø80", "⌀5001 mm")
        self.assertEqual(bridge._sanitize_callouts(huge, [5000, 5000, 30]), "<text>4 × Ø1.6</text>")

    def test_every_format(self):
        answer = bridge.convert_model(self.sculta, formats=list(bridge.EXPORTS))
        self.assertTrue(answer["ok"], answer.get("failed"))
        for fmt, item in answer["files"].items():
            self.assertGreater(Path(item["path"]).stat().st_size, 0, fmt)
        exports = self.sculta / "exports"
        for name in ("model.stl", "model.obj", "model.ply", "model.3mf"):
            np.testing.assert_allclose(extents(exports / name), [75.5, 30, 12], atol=1e-3, err_msg=name)
        np.testing.assert_allclose(extents(exports / "model.glb"), [0.0755, 0.012, 0.03], atol=1e-6)
        self.assertIn(".MILLI.", (exports / "model.step").read_text())
        self.assertTrue(zipfile.is_zipfile(exports / "model.usdz"))

    def test_part_colors_reach_the_exports(self):
        out = temporary(self)
        bridge.convert_model(self.sculta, formats=["usda", "glb"], out_dir=out)
        # Linear value of the plate's sRGB #b3b8bf, not the washed out 179/255 = 0.70.
        self.assertIn("diffuseColor = (0.450", (out / "model.usda").read_text())
        source = bridge._glb_json(pipeline.versions(self.sculta)[-1] / "files/model.glb")
        self.assertFalse(source.get("materials"), "the built GLB itself must stay untouched")

    def test_one_printed_part_comes_from_its_own_stl(self):
        out = temporary(self)
        answer = bridge.convert_model(self.sculta, formats=["STL", ".glb", "stl"], part="post", out_dir=out)
        self.assertEqual(list(answer["files"]), ["stl", "glb"])
        self.assertEqual(answer["files"]["stl"]["source"], "parts/post.stl")
        np.testing.assert_allclose(extents(out / "post.stl"), [6, 6, 8], atol=1e-3)
        np.testing.assert_allclose(extents(out / "post.glb"), [0.006, 0.008, 0.006], atol=1e-6)

    def test_exact_cad_files_win_over_triangles(self):
        out = temporary(self)
        whole = bridge.convert_model(self.cad, formats=["step"], out_dir=out)["files"]["step"]
        self.assertEqual(whole["source"], "assembly.step")
        one = bridge.convert_model(self.cad, formats=["step"], part="body", out_dir=out)["files"]["step"]
        self.assertEqual(one["source"], "parts/body.step")
        flat = bridge.convert_model(self.cad, formats=["dxf"], part="sheet", out_dir=out)["files"]["dxf"]
        self.assertEqual(flat["source"], "parts/sheet.dxf")

    def test_a_part_without_stl_is_picked_out_of_the_assembly(self):
        out = temporary(self)
        answer = bridge.convert_model(self.cad, formats=["obj"], part="screw", out_dir=out)
        self.assertEqual(answer["files"]["obj"]["source"], "model.glb")
        np.testing.assert_allclose(extents(out / "screw.obj"), [4, 4, 6], atol=0.05)

    def test_refusals(self):
        for call, said in (
            (lambda: bridge.render_quad(self.unbuilt), "No built version"),
            (lambda: bridge.render_quad(self.sculta, view="under"), "view"),
            (lambda: bridge.render_quad(self.sculta, size=10), "size"),
            (lambda: bridge.draw_blueprint(self.sculta, part="boss"), "Unknown part"),
            (lambda: bridge.draw_blueprint(self.cad, part="pcb"), "Unknown part"),
            (lambda: bridge.convert_model(self.sculta, formats=["pdf"]), "Unsupported"),
            (lambda: bridge.convert_model(self.sculta, formats=[]), "Unsupported"),
            (lambda: bridge.convert_model(self.sculta, formats=["stl"], part="../x"), "Unknown part"),
        ):
            with self.assertRaisesRegex(ValueError, said):
                call()

    def test_physics_and_studio_page_accept_the_model(self):
        from open3dbuilds.physics import simulate
        from open3dbuilds.t3_preview import render_html

        self.assertTrue(simulate(self.sculta, mode="drop")["ok"])
        page, _ = render_html(self.sculta)
        self.assertIn("pin_0", page)

    def test_command_line(self):
        out = temporary(self)
        self.assertEqual(bridge.main(["status"])["version"], "0.6.0")
        self.assertTrue(bridge.main(["eval", str(out / "p"), "--code", PLATE, "--title", "T"])["ok"])
        self.assertTrue(bridge.main(["render", str(self.sculta), "--out", str(out / "a.png"), "--size", "128"])["ok"])
        self.assertTrue(bridge.main(["draw", str(self.sculta), "--out", str(out / "a.svg")])["ok"])
        answer = bridge.main(["convert", str(self.sculta), "--to", "stl,obj", "--format", "ply", "--out", str(out)])
        self.assertEqual(list(answer["files"]), ["stl", "obj", "ply"])
        for argv in ([], ["nope"], ["convert", str(self.sculta)], ["eval", str(out)], ["render", str(self.unbuilt)]):
            answer = bridge.main(argv)
            self.assertFalse(answer["ok"], argv)
            json.dumps(answer)

    def test_runs_as_a_program_with_exit_codes(self):
        def run(*argv):
            done = subprocess.run(
                [sys.executable, "-B", str(Path(bridge.__file__).parents[1] / "cli.py"), "sculta", *argv], capture_output=True, text=True, check=False
            )
            return done.returncode, json.loads(done.stdout)

        code, answer = run("status")
        self.assertEqual((code, answer["ok"]), (0, True))
        code, answer = run("render", str(self.unbuilt))
        self.assertEqual((code, answer["ok"]), (1, False))


if __name__ == "__main__":
    unittest.main(verbosity=2)
