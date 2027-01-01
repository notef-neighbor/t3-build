"""One sentence per class: what has to stay true, whatever the mode, the height or the gravity."""
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(SCRIPTS / "tests"))
import commands  # noqa: E402, F401
import test_b2_foundation as b2  # noqa: E402
from open3dbuilds import materials, physics, pipeline, scene  # noqa: E402, F401
from open3dbuilds.exports import METHODS  # noqa: E402
from open3dbuilds.scene import Body, Site  # noqa: E402

HOPPER = '''
import cadquery as cq
def build(d):
    d.title, d.lang = "Hopper", "en"
    d.world(gravity=(0, 0, {g}))
    d.part("pad", cq.Workplane().circle(70).extrude(10), mass=300, collide="box")
    d.part("mast", cq.Workplane(origin=(0, 0, 10)).circle(6).extrude({top}), mass=100, collide="none")
    d.part("body", cq.Workplane(origin=(0, 0, {top} + 15)).rect(80, 80).extrude(80), mass=3600)
    d.base("body", free=True)
    d.fix("pad", "mast")
    d.joint("leg", "body", "pad", kind="slide", axis="z", at=(0, 0, 100), limits=(-5, 400), motor=dict(volts=24, stall_n={stall}, mm_s=800))
    d.pose("stand", leg={stand})
'''


class Project(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(prefix="o3d_71_")
        self.addCleanup(folder.cleanup)
        self.project = Path(folder.name).resolve()

    def write(self, text):
        (self.project / "design.py").write_text(text, encoding="utf-8")

    def body(self, *lines, build=True):
        self.write(
            "import cadquery as cq\ndef build(d):\n    d.lang = 'en'\n"
            "    box = lambda *s: cq.Workplane().box(*(s or (20, 20, 20)))\n"
            + "".join(f"    {l}\n" for l in lines)
        )
        return pipeline.build(self.project) if build else None


class Standing(Project):
    """A robot stands if its base is upright, as high as its pose holds it, and carried."""

    def run_(self, g=-9.81, top=160, stall=400, stand=0, **kw):
        self.write(HOPPER.format(g=g, top=top, stall=stall, stand=stand))
        told = physics.simulate(self.project, **{"duration_s": 5, **kw})
        return told, tuple(told["robot"][k] for k in ("fell", "standing")) + (told["settled"], told["stable"])

    def test_where_a_run_begins_does_not_matter(self):
        for g in (-1.62, -9.81):
            ends = []
            for kw in (
                dict(mode="stability"),
                dict(mode="push", force_n=(.3, 0, 0)),
                *(dict(mode="drop", height_mm=h) for h in (0, 20, 180, 600)),
            ):
                with self.subTest(g=g, **kw):
                    told, verdict = self.run_(g, **kw)
                    self.assertEqual(verdict, (False, True, True, True))
                    ends.append(next(p for p in told["parts"] if p["id"] == "body")["final_com_mm"][2])
            self.assertLess(max(ends) - min(ends), 1)

    def test_a_base_that_sinks_upright_has_fallen_from_any_height(self):
        for kw in (
            dict(mode="stability"),
            dict(mode="push", force_n=(.3, 0, 0)),
            *(dict(mode="drop", height_mm=h) for h in (0, 20, 180, 600)),
        ):
            with self.subTest(**kw):
                told, verdict = self.run_(stall=1, **kw)
                self.assertLess(told["robot"]["maxTiltDeg"], 5)
                self.assertEqual((verdict[0], verdict[1], verdict[3]), (True, False, False))

    def test_the_pose_says_how_high_not_the_assembly(self):
        # Assembled 355 mm high, it stands at 155 mm.
        for kw in (dict(mode="stability"), dict(mode="drop", height_mm=300)):
            with self.subTest(**kw):
                self.assertEqual(self.run_(top=300, stand=200, **kw)[1], (False, True, True, True))

    def test_nothing_rests_in_the_air(self):
        # On Phobos 100 mm take 6 s. After 2 s it is still up there, at 11 mm/s.
        told, verdict = self.run_(-.0057, mode="drop", height_mm=100, duration_s=2)
        self.assertEqual((told["totalFloorForceN"], verdict), (0, (False, False, False, False)))
        self.write(HOPPER.format(g=-.0057, top=160, stall=400, stand=0).split("    d.base")[0])
        told = physics.simulate(self.project, mode="drop", height_mm=100, duration_s=2, assembled=True)
        self.assertFalse(told["settled"] or told["stable"])


class Springs(Project):
    """Nothing is damped in secret, and a run that an undamped spring keeps awake says so."""

    def spring(self, more="", ref=45):
        self.write(b2.CUBESAT.replace("damping=6e-4,", more).replace("springref=120", f"springref={ref}"))
        return physics.simulate(self.project, mode="push", force_n=(0, 0, 1e-9), duration_s=10)

    def test_says_what_is_missing(self):
        told = self.spring()
        hints = [w for w in told["warnings"] if "damping=" in w]
        self.assertFalse(told["settled"])
        self.assertTrue(hints)
        self.assertTrue(all(told["scope"]["ja"].get(h) for h in hints))
        self.assertIn("damping", physics.Say and hints[0])
        enough = re.search(r"([\d.e-]+) N·m·s/rad", hints[0])[1]
        told = self.spring(f"damping={enough},")
        self.assertTrue(told["settled"])
        self.assertEqual(told["warnings"], [])

    def test_a_stop_ends_the_swing_too(self):
        told = self.spring(ref=120)
        self.assertTrue(told["settled"])
        self.assertEqual(told["warnings"], [])


class Making(Project):
    """`process` only says which files the maker gets. Weight, strength and motion do not ask for it."""

    POCKET = 'box(220, 60, 20).faces(">Z").workplane().rect(50, 30).cutBlind(-5)'

    def test_a_machined_part_bigger_than_the_printer(self):
        report = self.body(
            f'd.part("c", {self.POCKET}, material="Aluminum 6061", process="cnc")',
            'd.stress("c", fixed="-x", loaded="+x", force=(0, 0, -50), size=8)',
        )
        part, = report["parts"]
        files = self.project / "versions/v001/files"
        self.assertEqual((report["beds"], report["printWarnings"], part["process"]), (0, [], "cnc"))
        self.assertAlmostEqual(part["solidGrams"], (220 * 60 * 20 - 50 * 30 * 5) * 2.7e-3, places=3)
        self.assertEqual(sorted(p.name for p in (files / "parts").iterdir()), ["c.step"])
        self.assertIn("## Machining", (files / "make.md").read_text("utf-8"))
        self.assertIn("cnc", (files / "bom.csv").read_text("utf-8-sig"))
        pipeline.verify(self.project)
        from open3dbuilds.t3_preview import _downloads

        self.assertIn("files/parts/c.step", [d["path"] for d in _downloads(files.parent, report, "")])

    def test_unspecified_cnc_sla_sls_material_never_silently_passes_fea(self):
        for proc in ("cnc", "sla", "sls"):
            with self.subTest(process=proc):
                with self.assertRaisesRegex(ValueError, "no stiffness is known"):
                    self.body(
                        f'd.part("c", box(40, 12, 8), process="{proc}")',
                        'd.stress("c", fixed="-x", loaded="+x", force=(0, 0, -10), size=6)',
                    )

    def test_the_same_solid_is_as_strong_whoever_makes_it(self):
        peaks = {}
        for process in METHODS:
            report = self.body(
                f'd.part("c", box(60, 12, 8), material="Aluminum 6061", process="{process}")',
                'd.part("other", box(5, 5, 5).translate((0, 40, 0)))',
                'd.stress("c", fixed="-x", loaded="+x", force=(0, 0, -50), size=4)',
            )
            peaks[process] = (round(report["studies"][0]["peak"], 9), report["studies"][0]["verdict"])
        self.assertEqual(len(set(peaks.values())), 1, peaks)

    def test_what_is_made_weighs_by_its_material(self):
        for process, grams in dict(print=21.6, cut=21.6, cnc=21.6, buy=None).items():
            report = self.body(f'd.part("c", box(), material="Aluminum 6061", process="{process}")')
            self.assertEqual(report["parts"][0]["solidGrams"] and round(report["parts"][0]["solidGrams"], 6), grams, process)
        self.body(
            'd.part("a", box(), process="cut", material="steel")',
            'd.part("b", box().translate((0, 0, 30)), process="cnc", material="steel")',
            'd.base("a")',
            'd.joint("j", "a", "b", at=(0, 0, 15))',
        )

    def test_an_unknown_process_lists_the_known_ones(self):
        expected = f"c: process must be one of {', '.join(scene.VALID_PROCESSES)}, not 'mill'"
        with self.assertRaisesRegex(ValueError, re.escape(expected)):
            self.body('d.part("c", box(), process="mill")')

    def test_check_printers_accepts_fdm_process(self):
        from open3dbuilds import printers

        report = self.body('d.part("c", box(30, 30, 12), material="PLA", process="fdm")')
        self.assertEqual(report["beds"], 1)
        fit = printers.fit_report(report)
        self.assertGreater(fit["checked"], 0)
        self.assertEqual(fit["fit"], fit["checked"])


class Said(Project):
    """A wrong word is answered with what would be right."""

    def test_version(self):
        for flag in ("--version", "-V"):
            done = subprocess.run([sys.executable, str(SCRIPTS / "cli.py"), flag], capture_output=True, text=True)
            from open3dbuilds import __version__

            self.assertEqual((done.returncode, done.stdout.strip()), (0, f"t3build {__version__}"))

    def test_messages(self):
        study = 'd.stress("c", fixed="-z", loaded={}, force=(0, 0, -1), size=5)'
        for lines, message in (
            ((study.format('"+x"'),), r"no flat face at its \+x end.*near=.*touch="),
            ((study.format("dict(near=5)"),), "near="),
            ((study.format("dict(near=((0, 0, 10), 3), normal=(0, 0, 0))"),), "normal must not be zero"),
            ((study.format('["+z", [90, 90, 9], [99, 99, 11]]'),), r"misses the \+z face, which spans"),
            (("d.world(gravity=9.81)",), "gravity must be 3"),
            (('d.stress("c", fixed="-z", loaded="+z", force=5)',), "force must be 3"),
        ):
            with self.subTest(message), self.assertRaisesRegex(ValueError, message):
                self.body('d.part("c", cq.Workplane().cylinder(20, 10))', *lines)

    def test_a_measured_stiffness_keeps_the_poisson_of_the_material(self):
        for name, nu in (("TPU", .48), ("PETG", .38), ("Unobtainium", .33)):
            study, = self.body(
                f'd.part("c", box(), material="{name}", density=1)',
                'd.stress("c", fixed="-x", loaded="+x", force=(0, 0, -1), size=8, young=30)',
            )["studies"]
            self.assertEqual((study["young"], study["poisson"]), (30, nu))

    def test_a_body_has_a_mass(self):
        for mass in (-5, 0, float("nan"), "heavy", "12", True):
            with self.subTest(mass), self.assertRaisesRegex(ValueError, "a: mass"):
                Body("a", b2.box(1, 1, 1), mass=mass)
        with self.assertRaisesRegex(ValueError, "s: .*State its mass"):
            Body("s", b2.sheet((0, 0), (10, 0), (10, 10)))
        with self.assertRaisesRegex(ValueError, "normal must not be zero"):
            Site("a", normal=(0, 0, 0))

    def test_a_draped_cloth_is_not_half_its_box(self):
        import numpy as np
        import trimesh

        grid = [(x, y, 5 * np.sin(x)) for x in range(6) for y in range(6)]
        faces = [
            f
            for x in range(5)
            for y in range(5)
            for i in [6 * x + y]
            for f in ([i, i + 1, i + 6], [i + 1, i + 7, i + 6])
        ]
        with self.assertRaisesRegex(ValueError, "State its mass"):
            Body("s", trimesh.Trimesh(grid, faces, process=False))

    def test_a_part_rests_on_a_desk_too(self):
        self.body(
            'd.part("c", box(), collide="box")',
            'd.part("desk", box(200, 200, 10).translate((0, 0, -100)), process="reference")',
        )
        told = physics.simulate(self.project, mode="drop", height_mm=130, duration_s=2)
        self.assertTrue(told["settled"])

    def test_no_density_outside_the_table(self):
        source = (SCRIPTS.parent / "assets/imported.py").read_text("utf-8")
        self.assertNotIn("density=", source)


if __name__ == "__main__":
    unittest.main(verbosity=1)
