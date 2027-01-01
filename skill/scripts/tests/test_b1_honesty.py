"""Benchmark B1: nothing passes without evidence.

Four kinds of broken evidence go in: a SPICE run that stopped halfway, physics that diverged, a material of unknown
strength and a crushed mesh. None of them may come out as a pass.

Run with the engine Python:  python tests/test_b1_honesty.py
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

from open3dbuilds import circuit, pcb_gen, physics, pipeline, step, stress  # noqa: E402

# A boost converter of a real project. ngspice 47 gives up after about half of it and exits with 0.
GIVES_UP = """* MT3608 5V boost with a load step at 2 ms
Vbat vsysi 0 3.7
Rsh vsysi vsys 0.18
Cin vsys 0 8u ic=3.7
L1 vsys lx 22u ic=0
Rdcr lx sw 0.18
S1 sw 0 gate 0 swmod
.model swmod SW(Ron=0.08 Roff=1Meg Vt=0.5 Vh=0.1)
D1 sw out dsch
.model dsch D(Is=3u N=1.05 Rs=0.08 Cjo=110p)
Cout out oc 12u ic=3.4
Resr oc 0 4m
Rfb1 out fb 75k
Rfb2 fb 0 10k
Vref ref 0 PWL(0 0.40 0.8m 0.6)
Gea 0 comp ref fb 150u
Rc comp cc 20k
Cc cc 0 3.3n ic=0
Dcl comp clamp dcl
.model dcl D(Is=1n N=0.1)
Vcl clamp 0 2.6
Vramp ramp 0 PULSE(0 0.3 0 0.80u 0.01u 0.02u 0.8333u)
Bg gate 0 V = (V(ramp) + 1.0*(V(lx)-V(sw))/0.18 + 0.05 < V(comp)) && (V(ramp) < 0.27) ? 1 : 0
Iload out 0 PWL(0 0.05 2.0m 0.05 2.02m 0.40 3.2m 0.40 3.22m 0.05)
.tran 60n 4m 0 60n uic
.end
"""
RC = "* RC\nV1 in 0 1\nR1 in out 1k\nC1 out 0 1u\n.tran 10u {stop}\n.end\n"

# Writes what ngspice would, up to a share of the stop time, and exits with 0 like the real one.
FAKE = """#!{python}
import os, re
text = open("sim.cir").read()
name, signals = re.search(r"^wrdata (\\S+) (.*)$", text, re.M).groups()
stop = {stop}
with open(name, "w") as file:
    for i in range(101):
        value = "nan" if i == {bad} else "1.0"
        print(stop * {share} * i / 100, *[value] * len(signals.split()), file=file)
print("No. of Data Rows : 101")
print({log!r})
"""


class Project(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(prefix="t3build_b1_")
        self.addCleanup(folder.cleanup)
        self.project = Path(folder.name).resolve() / "proj"
        self.project.mkdir()

    def design(self, body, head="import cadquery as cq\nimport numpy as np\nimport trimesh\n"):
        text = head + "\ndef build(d):\n" + "".join(f"    {line}\n" for line in body.strip().splitlines())
        (self.project / "design.py").write_text(text, encoding="utf-8")


class StoppedCircuit(Project):
    """(a) ngspice ends halfway, with exit code 0 and plausible data."""

    def fake(self, stop, share=.514, bad=-1, log=""):
        binary = self.project.parent / "ngspice"
        binary.write_text(FAKE.format(python=sys.executable, stop=stop, share=share, bad=bad, log=log), encoding="utf-8")
        binary.chmod(0o755)
        for name, value in (("find_ngspice", str(binary)), ("ngspice_version", "fake")):
            patch = mock.patch.object(circuit, name, return_value=value)
            patch.start()
            self.addCleanup(patch.stop)

    def refused(self, pattern, run):
        with self.assertRaisesRegex(ValueError, pattern):
            run()
        self.assertIsNone(circuit.load_result(self.project))

    def netlist(self, text=RC.format(stop="4m")):
        return circuit.simulate_custom_netlist(self.project, text, ["v(out)"])

    @unittest.skipIf(os.name == "nt", "needs a shebang")
    def test_every_route_refuses_half_a_transient(self):
        pcb_gen.generate_pcb(self.project, template="pwm_motor_controller", enclosure=False, simulate=False)
        routes = {
            "netlist": (.004, self.netlist),
            "motor": (.012, lambda: circuit.simulate_motor_driver(self.project)),
            "gadget": (.008, lambda: circuit.simulate_gadget_electrical(self.project)),
            "board": (.01, lambda: circuit.simulate_pcb_power_tree(self.project)),
        }
        for name, (stop, run) in routes.items():
            with self.subTest(route=name):
                self.fake(stop)
                self.refused("incomplete transient", run)

    @unittest.skipIf(os.name == "nt", "needs a shebang")
    def test_the_fake_itself_can_pass(self):
        self.fake(.004, share=1)
        self.assertEqual(self.netlist()["verdict"], "pass")

    @unittest.skipIf(os.name == "nt", "needs a shebang")
    def test_other_signs_of_a_failed_run(self):
        for reason, case in {
            "stopped at 4 of 4 ms.*aborted": dict(stop=.004, share=1, log="run simulation(s) aborted"),
            "incomplete transient": dict(stop=1e6, share=1),  # the frequencies of another analysis, not times
            "not finite": dict(stop=.004, share=1, bad=50),
        }.items():
            with self.subTest(reason=reason):
                self.fake(**case)
                self.refused(reason, self.netlist)
        self.fake(.004, share=1)
        self.refused("stop time of the transient is unknown", lambda: self.netlist(RC.format(stop="{later}")))
        self.refused("expected 1 signal", lambda: circuit.simulate_custom_netlist(self.project, RC.format(stop="4m"), ["v(in) v(out)"]))

    def test_a_run_that_takes_too_long(self):
        with mock.patch.object(circuit, "find_ngspice", return_value="ngspice"), \
             mock.patch.object(circuit.subprocess, "run", side_effect=subprocess.TimeoutExpired("ngspice", 15)):
            self.refused("no result after 15 s", self.netlist)

    def test_stop_times(self):
        for text, stop in ((".tran 60n 4m 0 60n uic", .004), ("tran 5u 8ms", .008), (".TRAN 1u 1.5e-3s", .0015), ("tran 1 2meg", 2e6),
                           ("     7 : .tran 10u    4.000000000000000e-03     0 10u uic", .004), (".tran 1u {stop}", None),
                           ("* tran 1u 4m", None), ("", None)):
            with self.subTest(text=text):
                found = circuit._tran_stop(text)
                self.assertEqual(found, stop) if stop is None else self.assertAlmostEqual(found / stop, 1)

    @unittest.skipUnless(circuit.find_ngspice(), "ngspice is not installed")
    def test_the_real_one_that_gave_up_and_passed(self):
        file = self.project / "boost.cir"
        file.write_text(GIVES_UP, encoding="utf-8")
        try:
            result = circuit.simulate_netlist_file(self.project, file=file)
        except ValueError as exc:
            self.assertRegex(str(exc), r"incomplete transient, stopped at [0-3]\.\d+ of 4 ms.*Timestep too small")
        else:
            self.assertAlmostEqual(result["waveforms"]["tMs"][-1], 4, 2)
            self.skipTest("this version of ngspice solves the circuit to its end")
        self.assertIsNone(circuit.load_result(self.project))
        done = subprocess.run([sys.executable, str(SCRIPTS / "cli.py"), "circuit", "netlist", str(self.project), "--file", str(file)],
                              capture_output=True, text=True, encoding="utf-8", timeout=60)  # fmt: skip
        self.assertNotEqual(done.returncode, 0, done.stdout)
        self.assertIn("incomplete transient", done.stdout + done.stderr)
        self.assertNotIn('"pass"', done.stdout)

    @unittest.skipUnless(circuit.find_ngspice(), "ngspice is not installed")
    def test_a_stop_time_with_a_parameter_still_runs(self):
        result = self.netlist("* RC\n.param later=2m\nV1 in 0 1\nR1 in out 1k\nC1 out 0 1u\n.tran\t10u {2*later}\n.end\n")
        self.assertEqual(result["verdict"], "pass")
        self.assertIn("stop time of 4 ms", result["checks"][0]["label"])


class DivergedPhysics(Project):
    """(b) The solver loses the motion."""

    def simulate(self, **options):
        self.design('d.part("cube", cq.Workplane().box(20, 20, 20), label="Cube")')
        step.step(self.project)
        with mock.patch("open3dbuilds.t3_preview.export_preview", return_value={"html": ""}):
            return physics.simulate(self.project, **options)

    def refused(self, result):
        self.assertFalse(result["stable"])
        self.assertFalse(result["settled"])
        self.assertTrue(result["warnings"])
        self.assertNotIn("NaN", json.dumps(result))

    def test_a_calm_part_is_stable(self):
        self.assertTrue(self.simulate(mode="drop", height_mm=2, duration_s=2)["stable"])

    def test_force_beyond_the_solver(self):
        self.refused(self.simulate(mode="push", force_n=(1e12, 0, 0), duration_s=1))

    def test_state_that_is_no_number(self):
        import mujoco

        real, count = mujoco.mj_step, iter(range(10**9))

        def broken(model, data, *more):
            real(model, data, *more)
            if next(count) == 100:
                data.qvel[:] = math.nan

        with mock.patch.object(mujoco, "mj_step", broken):
            self.refused(self.simulate(mode="drop", height_mm=2, duration_s=1))

    def test_stress_without_balance(self):
        import numpy as np

        class Lost:
            def solve(self, loads):
                return np.full_like(loads, np.nan)

        self.design('d.part("beam", cq.Workplane().box(30, 8, 6), material="PLA")\n'
                    'd.stress("beam", fixed="-x", loaded="+x", force=(0, 0, -1), young=2400, size=4)')
        real = stress.Model.factorise

        def factorise(model, *values):
            real(model, *values)
            model.factors = Lost()

        with mock.patch.object(stress.Model, "factorise", factorise), self.assertRaisesRegex(ValueError, "Unbalanced reactions"):
            pipeline.build(self.project)
        self.assertEqual(pipeline.versions(self.project), [])


class UnknownStrength(Project):
    """(c) Stress is known, strength is not."""

    def test_build_and_moved_load_do_not_judge(self):
        self.design('d.part("beam", cq.Workplane().box(30, 8, 6), material="Unobtainium", density=3)\n'
                    'd.stress("beam", fixed="-x", loaded="+x", force=(0, 0, -0.001), young=2400, size=4)')
        study, = pipeline.build(self.project)["studies"]
        moved = stress.move_load_site(self.project, 1, [0, 0, 3])
        for result in (study, moved):
            self.assertEqual(result["verdict"], "notEvaluated")
            self.assertEqual([entry["what"] for entry in result["notEvaluated"]], ["yieldLoadKg"])
            self.assertIsNone(result["safetyFactor"])

    def test_no_stress_is_small_enough(self):
        for material in ("", None, "Steel?", "6061-T6", "Resin"):
            for peak in (0, 1e-9, 1):
                self.assertEqual(stress.strength(material, peak, peak)["verdict"], "notEvaluated")
        self.assertNotEqual(stress.strength("PLA", math.nan, math.nan)["verdict"], "pass")


class CrushedMesh(Project):
    """(d) A surface that encloses nothing, or not one thing."""

    SHAPES = {
        "flat": "m.vertices[:, 2] = 0",
        "collapsed corner": "m.vertices[0] = m.vertices[1]",
        "open": "m.update_faces(np.arange(len(m.faces)) > 0)",
        "inside out": "m.invert()",
        "not a number": "m.vertices[0, 0] = np.nan",
        "one face turned": "m.faces[0] = m.faces[0][::-1]",
        "two shells": "m = trimesh.util.concatenate([m, m.copy().apply_translation([50, 0, 0])])",
    }

    def test_neither_step_nor_build_accepts_it(self):
        for name, damage in self.SHAPES.items():
            with self.subTest(shape=name):
                self.design(f'm = trimesh.creation.box([20, 20, 20])\n{damage}\nd.part("scan", m, label="Scan")')
                tried = step.step(self.project)
                stops = [w for w in tried.get("warnings", ()) if w.startswith("build would stop here: scan")]
                self.assertTrue(not tried["ok"] or stops, tried)
                with self.assertRaises(ValueError):
                    pipeline.build(self.project)
                self.assertEqual(pipeline.versions(self.project), [])

    def test_the_undamaged_one_is_accepted(self):
        self.design('d.part("scan", trimesh.creation.box([20, 20, 20]), label="Scan")')
        tried = step.step(self.project)
        self.assertTrue(tried["ok"])
        self.assertNotIn("warnings", tried)
        self.assertEqual(pipeline.build(self.project)["parts"][0]["volume"], 8000)


if __name__ == "__main__":
    unittest.main()
