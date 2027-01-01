"""Batch replay integrity and live MuJoCo recovery. Run with the engine Python."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import mujoco
import trimesh

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
from open3dbuilds import imports, live_physics, physics


BENCH = """
import cadquery as cq

def build(d):
    d.title = "Bearing"
    # The pin clears the bore, but the convex collision hull fills it in.
    d.part("base", cq.Workplane("YZ").circle(15).circle(6).extrude(8))
    d.part("pin", cq.Workplane("YZ").circle(5).extrude(16))
    d.drive("Turn", 360, seconds=1, loop=True)
    d.move("pin", axis=(1, 0, 0), pivot=(0, 0, 0), degrees=360)
    d.step("Insert the pin.", "base", "pin")
"""


# Gravity turns the head to its far stop at 50° and holds the lid shut at 0°.
HEAD = """
import cadquery as cq

def build(d):
    d.title = "Tilting head"
    d.part("arm", cq.Workplane("XY").box(40, 12, 4))
    d.part("head", cq.Workplane("XY", origin=(0, 0, 30)).box(26, 22, 22).translate((0, -2, 3)))
    d.drive("Tilt", 50, unit="°", seconds=3)
    d.move("head", axis=(1, 0, 0), pivot=(0, 0, 30), degrees=50)
"""
LID = """
import cadquery as cq

def build(d):
    d.title = "Box with a hinged lid"
    d.part("box", cq.Workplane("XY", origin=(0, 0, 10)).box(60, 40, 20))
    d.part("lid", cq.Workplane("XY", origin=(0, 0, 21.2)).box(60, 40, 2))
    d.drive("Open", 100, unit="°", seconds=3)
    d.move("lid", axis=(1, 0, 0), pivot=(0, 20, 20.2), degrees=-100)
"""


class Physics(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / "design.py").write_text(BENCH, encoding="utf-8")
        self.path = self.root / "try_physics.json"

    def simulate(self, **kwargs):
        return physics.simulate(self.root, mode="mechanism", duration_s=.35, **kwargs)

    def test_invalid_numbers_leave_prior_replay_intact(self):
        self.path.write_bytes(b'{"original":true}')
        with patch.object(physics, "load_scene") as load:
            for x in (math.nan, math.inf, -math.inf):
                for name in ("height_mm", "tilt_deg", "duration_s", "friction", "torque_nm", "rpm"):
                    with self.subTest(name=name, value=x), self.assertRaisesRegex(ValueError, "finite"):
                        physics.simulate(self.root, **{name: x})
                for vector in ((x, 0, 0), (0, x, 0), (0, 0, x)):
                    with self.assertRaisesRegex(ValueError, "force"):
                        physics.simulate(self.root, mode="push", force_n=vector)
            for args in (dict(height_mm=-1), dict(friction=-.1), dict(duration_s=0), dict(duration_s=-1)):
                with self.assertRaises(ValueError):
                    physics.simulate(self.root, **args)
            load.assert_not_called()
        self.assertEqual(self.path.read_bytes(), b'{"original":true}')

    def test_flick_opens_equivalent_hinges_in_both_axis_conventions(self):
        def flick(axis, degrees):
            design = BENCH.replace("360, seconds=1, loop=True", "110, seconds=1, loop=False")
            design = design.replace("axis=(1, 0, 0)", f"axis={axis}").replace("degrees=360", f"degrees={degrees}")
            (self.root / "design.py").write_text(design, encoding="utf-8")
            result = self.simulate(flick=True)
            frames = json.loads(self.path.read_text())["frames"]
            rotations = [frame["poses"]["pin"]["quat"] for frame in frames]
            self.assertGreater(max(abs(q[1]) for q in rotations), .01)
            self.assertGreater(result["mechanism"]["peakRpm"], 0)
            return rotations, result["mechanism"]["peakRpm"]

        negative, rpm = flick((1, 0, 0), -110)
        positive, flipped_rpm = flick((-1, 0, 0), 110)
        self.assertAlmostEqual(rpm, flipped_rpm)
        self.assertEqual(len(negative), len(positive))
        for a, b in zip(negative, positive):
            # q and -q encode the same orientation.
            self.assertAlmostEqual(abs(sum(x * y for x, y in zip(a, b))), 1.)

    def live_example(self, name):
        example = SCRIPTS.parent / "assets" / "examples" / (name + ".py")
        (self.root / "design.py").write_bytes(example.read_bytes())
        engine = live_physics.LivePhysicsEngine(self.root)
        self.addCleanup(engine.close)
        return engine

    def flick_positions(self, engine, steps=600):
        self.assertEqual(engine.command(dict(cmd="flick", dir=1))[0], 200)
        joint = engine.sim.driver
        positions = []
        for _ in range(steps):
            engine._step()
            positions.append(float(engine.data.qpos[joint["qadr"]]) * joint["scale"])
        return positions

    def test_live_negative_hinge_and_second_slide_flick(self):
        design = BENCH.replace("360, seconds=1, loop=True", "110, seconds=1, loop=False")
        design = design.replace("pivot=(0, 0, 0), degrees=360", "pivot=(0, 24, 0), degrees=-110")
        (self.root / "design.py").write_text(design)
        lid = live_physics.LivePhysicsEngine(self.root)
        self.addCleanup(lid.close)
        self.assertLess(min(self.flick_positions(lid)), -30)
        slide = self.live_example("slide")
        self.assertAlmostEqual(self.flick_positions(slide)[-1], 89.28)
        self.assertAlmostEqual(self.flick_positions(slide)[-1], 0.)

    def loaded(self, design):
        (self.root / "design.py").write_text(design, encoding="utf-8")
        engine = live_physics.LivePhysicsEngine(self.root)
        self.addCleanup(engine.close)
        return engine

    def phases(self, engine, seconds):
        found = []
        for _ in range(round(seconds / engine.model.opt.timestep)):
            engine._step()
            found.append(engine._phase())
        return found

    def test_flick_lifts_a_loaded_joint_to_its_other_stop(self):
        for name, design, rest in (("head", HEAD, 1), ("lid", LID, 0)):
            with self.subTest(name):
                engine = self.loaded(design)
                self.assertAlmostEqual(self.phases(engine, 2)[-1], rest, places=3)
                self.assertEqual(engine.command(dict(cmd="flick"))[0], 200)
                speed = abs(engine._impulse) / engine.sim.driver["inertiaEff"]
                self.assertLess(speed, 60, "a lever of some centimetres needs no more")
                found = self.phases(engine, 2)
                self.assertAlmostEqual(max(found) if rest == 0 else min(found), 1 - rest, places=2)

    def test_flick_speed_is_capped(self):
        engine = self.loaded(HEAD)
        self.phases(engine, 2)
        engine.model.opt.gravity[2] = -1e7
        joint = engine.sim.driver
        speed = abs(physics._flick_impulse(engine.sim)) / joint["inertiaEff"]
        self.assertAlmostEqual(speed, abs(joint["Q"]) / (5 * engine.model.opt.timestep), places=2)

    def test_auto_sweeps_between_both_stops_against_gravity(self):
        for name, design in (("head", HEAD), ("lid", LID)):
            with self.subTest(name):
                engine = self.loaded(design)
                rest = self.phases(engine, 2)[-1]
                self.assertEqual(engine.command(dict(cmd="drive", value=True))[0], 200)
                start = self.phases(engine, 1)
                self.assertGreater(abs(start[-1] - rest), .2, "it must leave its stop at once")
                found = start + self.phases(engine, 13)
                ends = [end for end in (round(p) for p in found if p < .01 or p > .99)]
                turns = [a for a, b in zip(ends, ends[1:] + [None]) if a != b]
                self.assertGreaterEqual(len(turns), 4)
                self.assertTrue(all(a != b for a, b in zip(turns, turns[1:])), turns)
                # 60 steps are 0.12 s: a stop may only be touched.
                self.assertLess(max(abs(b - a) for a, b in zip(found, found[1:])), .002)
                held = max(sum(abs(p - end) < 1e-6 for p in found) for end in (0, 1))
                self.assertLess(held * .002, 1.)

    def test_auto_starts_away_from_the_far_stop_and_restarts(self):
        engine = self.loaded(LID)
        engine.data.qpos[engine.sim.driver["qadr"]] = .96 * engine.sim.driver["Q"]
        engine.command(dict(cmd="drive", value=True))
        self.assertEqual(engine._sweep["dir"], -1)
        engine.command(dict(cmd="reset"))
        self.assertIsNone(engine._sweep)
        engine.command(dict(cmd="drive", value=True))
        self.assertEqual(engine._sweep["dir"], 1)
        # A given speed is a motor. It keeps its direction, also at the stop.
        engine.command(dict(cmd="drive", value=True, rpm=-10))
        self.assertIsNone(engine._sweep)

    def test_blocked_auto_turns_round(self):
        engine = self.loaded(LID)
        engine.command(dict(cmd="drive", value=True))
        self.phases(engine, 1)
        for _ in range(300):
            engine.data.qvel[engine.sim.driver["dof"]] = 0.
            engine._sweep_speed()
        self.assertEqual(engine._sweep["dir"], -1)

    def test_rest_under_gravity_is_explained(self):
        engine = self.loaded(HEAD)
        self.assertNotIn("settled", engine.latest())
        self.phases(engine, 2)
        self.assertEqual(engine._state()["settled"], dict(at="50°", text="Settled at 50° under gravity"))
        self.assertEqual(engine.info()["settled"]["at"], "50°")
        engine.command(dict(cmd="drive", value=True))
        self.assertNotIn("settled", engine.latest())
        lid = self.loaded(LID)
        self.phases(lid, 2)
        self.assertNotIn("settled", lid._state(), "a joint at its start needs no explanation")
        # Nothing pulls at a level drawer, so gravity is not why it stays open.
        slide = self.live_example("slide")
        self.assertAlmostEqual(self.flick_positions(slide, 1000)[-1], 89.28)
        self.assertNotIn("settled", slide._state())

    def test_vertical_flick_and_replay_peak(self):
        rack = self.live_example("rack")
        live = self.flick_positions(rack)
        self.assertGreater(max(live), 15.)
        self.assertLessEqual(max(live), 68.)
        self.assertAlmostEqual(live[-1], 0.)
        result = self.simulate(flick=True)
        frames = json.loads(self.path.read_text())["frames"]
        start = frames[0]["poses"]["panel0"]["com"]
        peak = max(math.dist(start, f["poses"]["panel0"]["com"]) for f in frames)
        self.assertGreater(peak, 15.)
        self.assertAlmostEqual(peak, max(live), delta=.5)
        self.assertEqual(result["max_displacement_mm"], round(peak, 2))
        self.assertEqual(max(p["displacement_mm"] for p in result["parts"]), 0.)

    def test_short_grab_lifts_rack_and_free_part(self):
        for name, part, point in (("rack", "panel0", [-50, 0, 40]), ("flexure", "spring", [0, 0, 5])):
            with self.subTest(name=name):
                engine = self.live_example(name)
                for _ in range(600):
                    engine._step()
                origin = engine._state()["poses"][part]["origin"]
                start = [x + y for x, y in zip(origin, point)]
                self.assertEqual(engine.command(dict(cmd="grab_start", part=part, world_mm=start))[0], 200)
                target = [start[0], start[1], start[2] + 10]
                self.assertEqual(engine.command(dict(cmd="grab_move", target_mm=target))[0], 200)
                for _ in range(400):
                    engine._step()
                state = engine._state()
                self.assertGreater(state["poses"][part]["origin"][2] - origin[2], 5.)
                self.assertAlmostEqual(state["tether"][0][2], target[2], delta=.5)

    def test_tiny_stl_identifies_part_and_unit_fix(self):
        path = self.root / "metres.stl"
        trimesh.creation.box([.04, .03, .02]).export(path)
        imports.init_file(self.root, path)
        for run in (physics.simulate, live_physics.LivePhysicsEngine):
            with self.subTest(run=run), self.assertRaisesRegex(
                    ValueError, r"part001.*0\.04 × 0\.03 × 0\.02 mm.*--scale 1000"):
                run(self.root)

    def test_svg_inset_physical_size_and_width_override(self):
        path = self.root / "inset.svg"
        for w, h, override, size in (("60mm", "40mm", None, (40., 20.)),
                                     ("6cm", "4cm", 80, (80., 40.)),
                                     ("3in", "2in", None, (50.8, 25.4)),
                                     ("6cm", "2cm", None, (40., 10.))):
            with self.subTest(w=w, h=h, override=override):
                path.write_text(f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
                                'viewBox="0 0 120 80"><path d="M20 20H100V60H20Z"/></svg>')
                part = imports.init_file(self.root, path, thickness=4, width=override)["parts"][0]
                self.assertAlmostEqual(part["volume"], size[0] * size[1] * 4)
                rebuilt = physics.load_scene(self.root)["parts"][0]["mesh"]
                for actual in (part["size"], rebuilt.extents):
                    for a, b in zip(actual, (*size, 4.)):
                        self.assertAlmostEqual(a, b, places=4)

    def test_svg_without_viewbox_and_tiny_dimensions(self):
        path = self.root / "shape.svg"
        path.write_text('<svg width="2in" height="1in"><rect x="20" width="96" height="48"/></svg>')
        part = imports.inspect_file(path, thickness=1)[0]
        self.assertAlmostEqual(part["size"][0], 25.4)
        with self.assertRaisesRegex(ValueError, r"1e-08 mm.*--thickness"):
            imports.read_shapes(path, thickness=1e-8)
        path.write_text('<svg width="0.000001mm" height="0.000001mm" viewBox="0 0 120 80">'
                        '<path d="M0 0H120V80H0Z"/></svg>')
        with self.assertRaisesRegex(ValueError, r"1e-06.*mm.*--width"):
            imports.read_shapes(path, thickness=3)
        path.write_text('<svg width="6cm" height="4cm" viewBox="-10 -20 120 80">'
                        '<path d="M0 0H80V40H0Z M10 10h0.001v0.001h-0.001Z"/></svg>')
        with self.assertRaisesRegex(ValueError, "area .*mm².*--width"):
            imports.read_shapes(path, thickness=3)
        path.write_text('<svg><path d="M0 0L50 50H0L50 0Z"/></svg>')
        with self.assertRaisesRegex(ValueError, "self-intersection"):
            imports.read_shapes(path, thickness=3, width=50)

    def test_bad_step_does_not_pollute_native_stdout(self):
        path = self.root / "bad.step"
        path.write_bytes(b"not a STEP file\n")
        code = ("import sys\nfrom open3dbuilds.imports import read_shapes\n"
                "try: read_shapes(sys.argv[1])\n"
                "except ValueError: print('{}')\n")
        proc = subprocess.run([sys.executable, "-c", code, path], cwd=SCRIPTS, capture_output=True)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertEqual(proc.stdout.strip(), b"{}")

    def test_unknown_target(self):
        with self.assertRaisesRegex(ValueError, "Unknown part: missing"):
            physics.simulate(self.root, mode="push", target_part="missing")
        self.assertFalse(self.path.exists())

    def test_replay_atomic_replace_and_cleanup(self):
        physics._write_replay(self.path, {"old": True})
        original = self.path.read_bytes()
        with self.assertRaises(ValueError):
            physics._write_replay(self.path, {"frames": [{"rpm": math.nan}]})
        with patch.object(physics.os, "replace", side_effect=OSError("disk error")):
            with self.assertRaises(OSError):
                physics._write_replay(self.path, {"new": True})
        self.assertEqual(self.path.read_bytes(), original)
        self.assertFalse(list(self.root.glob(".try_physics-*")))

    def test_solver_reset_is_unstable(self):
        before = mujoco.MjLogConfig.get().logto_file
        result = self.simulate(torque_nm=1e30)
        self.assertEqual(before, mujoco.MjLogConfig.get().logto_file)
        self.assertFalse(result["stable"])
        self.assertIn("BADQACC", " ".join(result["warnings"]))
        self.assertEqual(result["mechanism"]["warnings"], result["warnings"])

    def test_peak_speed_warning(self):
        result = self.simulate(torque_nm=.01)
        self.assertGreater(result["mechanism"]["peakRpm"], 50000)
        self.assertIn("RPM", " ".join(result["warnings"]))
        self.assertFalse(result["stable"])

    def test_coupling_error_alone_marks_unstable(self):
        with patch.object(physics, "_coupling_error", return_value=.051):
            result = self.simulate(torque_nm=0)
        self.assertIn("coupling error", " ".join(result["warnings"]))
        self.assertFalse(result["stable"])

    def test_nonfinite_state_keeps_only_valid_frames(self):
        def corrupt(sim, torque):
            sim.data.qpos[0] = math.nan

        with patch.object(physics, "_step_mechanism", corrupt):
            result = self.simulate(rpm=60)
        self.assertFalse(result["stable"])
        self.assertIn("Non-finite", " ".join(result["warnings"]))
        self.assertEqual(result["frames_count"], 1)
        json.dumps(json.loads(self.path.read_text()), allow_nan=False)

    def test_rotating_pin_does_not_tip_base(self):
        result = self.simulate(rpm=60)
        self.assertFalse(result["warnings"])
        self.assertFalse(result["tipped"])
        self.assertEqual(result["max_tilt_deg"], 0)
        self.assertGreater(max(p["final_tilt_deg"] for p in result["parts"]), 45)

    def test_initial_penetration_only_for_loose_parts(self):
        for assembled in (False, True):
            result = physics.simulate(self.root, mode="drop", assembled=assembled, duration_s=.05,
                                      friction=0, height_mm=0)
            self.assertEqual("--assembled" in " ".join(result["warnings"]), not assembled)

    def engine(self):
        engine = live_physics.LivePhysicsEngine(self.root)
        self.addCleanup(engine.close)
        engine.start()
        return engine, engine.subscribe()

    def test_extreme_grabs_preserve_valid_tether_and_stream(self):
        engine, queue = self.engine()
        self.assertEqual(engine.command(dict(cmd="grab_start", part="pin", world_mm=[5, 0, 15]))[0], 200)
        for x in (1e300, -1e300, math.nan, math.inf, -math.inf):
            for cmd in (dict(cmd="grab_start", part="pin", world_mm=[x, 0, 0]),
                        dict(cmd="grab_move", target_mm=[0, x, 0])):
                status, result = engine.command(cmd)
                self.assertEqual((status, result["code"]), (400, "bad_request"))
        self.assertEqual(engine.latest()["tether"][1], [5, 0, 15])
        self.assertEqual(engine.command(dict(cmd="grab_move", target_mm=[5, 10, 15]))[0], 200)
        first = json.loads(queue.get(timeout=2))
        self.assertGreater(json.loads(queue.get(timeout=2))["t"], first["t"])
        self.assertTrue(engine._thread.is_alive())

    def test_step_failure_resets_and_resumes(self):
        step = live_physics.LivePhysicsEngine._step
        failed = []

        def fail_once(engine):
            if not failed:
                failed.append(True)
                raise ArithmeticError("bad step")
            step(engine)

        with self.assertLogs(level="ERROR"), patch.object(live_physics.LivePhysicsEngine, "_step", fail_once):
            engine, queue = self.engine()
            for _ in range(10):
                if json.loads(queue.get(timeout=2))["t"] > 0:
                    break
            else:
                self.fail("Simulation did not resume")
            self.assertTrue(failed)
            self.assertTrue(engine._thread.is_alive())
            self.assertEqual(engine.command(dict(cmd="reset"))[0], 200)


class StandingHeightDropInvariantTest(unittest.TestCase):
    """Floor-relative standing-height invariant: upright high drops pass; collapsed drops fail."""

    def _run_robot_drop(self, *, motor_spec, height_mm=150.0, with_keepout=False):
        keepout_line = (
            '    d.keepout_cone("fov", origin=(0, 0, 120), axis=(0, 0, 1), fov_deg=90, range_mm=40)\n'
            if with_keepout
            else ""
        )
        design_py = f"""
import cadquery as cq

def build(d):
    d.title, d.lang = "DropWalker", "en"
    # Wide flat table-like 4-legged robot standing 80 mm tall (base center z=70 mm)
    d.part("torso", cq.Workplane(origin=(0, 0, 70)).box(90, 90, 20), material="PLA", mass=120)
    d.base("torso", free=True)
    for i, (sx, sy) in enumerate(((-38, -38), (38, -38), (-38, 38), (38, 38))):
        d.part(f"leg_{{i}}", cq.Workplane(origin=(sx, sy, 30)).box(12, 12, 60), material="PLA", mass=25)
        d.joint(f"hip_{{i}}", "torso", f"leg_{{i}}", axis="y", at=(sx, sy, 60), limits=(-90, 90),
                damping=0.05, motor={motor_spec!r})
    d.pose("stand")
{keepout_line}"""
        from open3dbuilds import pipeline

        with tempfile.TemporaryDirectory(prefix="t3build_drop_inv_") as tmp:
            proj = Path(tmp)
            (proj / "design.py").write_text(design_py, encoding="utf-8")
            pipeline.build(proj)
            return physics.simulate(proj, mode="drop", height_mm=height_mm, duration_s=1.8)

    def test_upright_high_drop_passes_standing_invariant(self):
        # Drop from 150 mm (> 2× standing base height 70 mm) with keepout cone ignored by MuJoCo.
        res = self._run_robot_drop(
            motor_spec=dict(volts=12, stall_nm=3.0, rpm=120),
            height_mm=150.0,
            with_keepout=True,
        )
        rob = res["robot"]
        self.assertFalse(rob["fell"], rob)
        self.assertTrue(rob["standing"], rob)
        self.assertTrue(res["stable"], res)


if __name__ == "__main__":
    unittest.main(verbosity=2)
