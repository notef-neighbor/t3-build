"""A robot from design.py to its files: the words, build, report, export by command line and MCP, physics and live control."""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import mcp_server
from open3dbuilds import live_physics, physics, pipeline, robot
from open3dbuilds.circuit import MOTOR_PRESETS
from open3dbuilds.design import Design
from open3dbuilds.scene import Body

HUMANOID = '''
import cadquery as cq

STRONG = dict(volts=24, stall_nm=60, rpm=190)
SMALL = dict(volts=24, stall_nm=20, rpm=190)
CROUCH = {f"{key}_{side}": value for side in "lr" for key, value in (("hip_pitch", -30), ("knee", 60), ("ankle", -30))}


def build(d):
    """21 hinges, described only by where things are in the assembly."""

    def part(key, center, size, mass):
        d.part(key, cq.Workplane("XY", origin=center).box(*size), mass=mass)

    def joint(name, parent, child, axis, at, limits, motor):
        d.joint(name, parent, child, axis=axis, at=at, limits=limits, motor=motor)

    d.title = "Humanoid"
    d.bed = (400, 400, 400)
    part("pelvis", (0, 0, 900), (160, 220, 60), 6000)
    part("battery", (-70, 0, 960), (20, 160, 60), 2500)
    d.base("pelvis", free=True)
    d.fix("battery", "pelvis")
    part("waist", (0, 0, 965), (60, 60, 60), 1500)
    joint("waist_yaw", "pelvis", "waist", "z", (0, 0, 930), (-90, 90), STRONG)
    part("torso", (0, 0, 1230), (180, 300, 360), 9000)
    joint("waist_pitch", "waist", "torso", "y", (0, 0, 1010), (-30, 60), STRONG)
    part("head", (0, 0, 1510), (160, 140, 180), 2000)
    joint("neck", "torso", "head", "z", (0, 0, 1410), (-80, 80), SMALL)
    for side, sign in (("l", 1), ("r", -1)):
        y, arm = 90 * sign, 260 * sign
        part(f"hip_{side}", (0, y, 845), (70, 70, 40), 900)
        part(f"yoke_{side}", (0, y, 800), (70, 70, 40), 900)
        part(f"thigh_{side}", (0, y, 620), (100, 90, 300), 4000)
        part(f"shin_{side}", (0, y, 270), (80, 80, 340), 2400)
        part(f"shin_cover_{side}", (45, y, 270), (6, 60, 200), 100)
        part(f"foot_{side}", (40, y, 25), (240, 100, 50), 900)
        part(f"shoulder_{side}", (0, 190 * sign, 1360), (70, 60, 70), 800)
        part(f"arm_{side}", (0, arm, 1220), (70, 60, 240), 1500)
        part(f"forearm_{side}", (0, arm, 970), (60, 55, 220), 1200)
        part(f"hand_{side}", (0, arm, 810), (70, 40, 90), 400)
        out = (-20, 120) if sign > 0 else (-120, 20)
        for name, parent, child, axis, at, limits, motor in (
            ("hip_yaw", "pelvis", "hip", "z", (0, y, 865), (-45, 45), STRONG),
            ("hip_roll", "hip", "yoke", "x", (0, y, 822), (-25, 25), STRONG),
            ("hip_pitch", "yoke", "thigh", "y", (0, y, 775), (-110, 40), STRONG),
            ("knee", "thigh", ["shin", "shin_cover"], "y", (0, y, 455), (0, 140), STRONG),
            ("ankle", "shin", "foot", "y", (0, y, 75), (-50, 30), STRONG),
            ("shoulder_pitch", "torso", "shoulder", "y", (0, 190 * sign, 1360), (-180, 60), SMALL),
            ("shoulder_roll", "shoulder", "arm", "x", (0, arm, 1350), out, SMALL),
            ("elbow", "arm", "forearm", "y", (0, arm, 1090), (-140, 0), SMALL),
            ("wrist", "forearm", "hand", "z", (0, arm, 855), (-90, 90), SMALL),
        ):
            parent = parent if parent in d.parts else f"{parent}_{side}"
            child = f"{child}_{side}" if isinstance(child, str) else [f"{key}_{side}" for key in child]
            joint(f"{name}_{side}", parent, child, axis, at, limits, motor)
    d.sensor("imu", "torso", at=(0, 0, 1200))
    d.sensor("sole_l", "foot_l", kind="touch")
    d.sensor("knee_angle", "shin_l", kind="encoder")
    d.pose("stand")
    d.pose("crouch", **CROUCH)
'''

FOUR_BAR = '''
import math
import cadquery as cq

def bar(a, b, y):
    (ax, az), (bx, bz) = a, b
    turn = -math.degrees(math.atan2(bz - az, bx - ax))
    rod = cq.Workplane("XY").box(math.dist(a, b), 6, 8).rotate((0, 0, 0), (0, 1, 0), turn)
    return rod.translate(((ax + bx) / 2, y, (az + bz) / 2))

def build(d):
    d.title = "Four-bar"
    a, b, c, e = (0, 0), (0, 40), (110, 80), (100, 0)
    d.part("ground", cq.Workplane("XY", origin=(50, -10, 0)).box(120, 6, 8))
    for key, ends, y in (("link_1", (a, b), 0), ("link_2", (b, c), 10), ("link_3", (e, c), 20)):
        d.part(key, bar(*ends, y))
    d.base("ground")
    for name, parent, child, (x, z), more in (
        ("crank", "ground", "link_1", a, dict(motor=dict(stall_nm=2, rpm=95))), ("knee", "link_1", "link_2", b, {}),
        ("tip", "link_2", "link_3", c, {}), ("rocker", "ground", "link_3", e, {})):
        d.joint(name, parent, child, axis="y", at=(x, 0, z), **more)
    d.pose("up", crank=60)
'''
# A fixed base, a motor from the catalogue, a cup that needs its real shape, a coupled joint and every kind of sensor.
ARM = '''
import cadquery as cq

def build(d):
    d.title = "Arm"
    d.part("stand", cq.Workplane("XY", origin=(0, 0, 5)).box(60, 60, 10))
    d.part("arm", cq.Workplane("XY", origin=(40, 0, 20)).box(100, 10, 10))
    d.part("cup", cq.Workplane("XY", origin=(110, 0, 15)).circle(15).circle(12).extrude(20), collide="sdf")
    d.part("tool", cq.Workplane("XY", origin=(110, 0, 5)).box(8, 8, 10), process="buy", mass=20, collide="box")
    d.part("mark", cq.Workplane("XY", origin=(40, 0, 27)).box(4, 4, 4), process="reference")
    d.base("stand")
    d.joint("turn", "stand", "arm", at=(0, 0, 15), motor="n20_6v")
    d.joint("tilt", "arm", "cup", axis="y", at=(95, 0, 20), limits=(-30, 30))
    d.joint("lift", "cup", "tool", kind="slide", axis="z", limits=(-5, 5))
    d.couple("tilt", "turn", ratio=0.5)
    d.fix("mark", "arm")
    for kind in ("imu", "force", "torque", "touch", "encoder"):
        d.sensor("cup_" + kind, "cup", kind=kind, at=(110, 0, 20))
    d.sensor("stand_encoder", "stand", kind="encoder")
    d.pose("reach", turn=40)
'''
# In the last pose the cart stands 30 mm deep in a wall of 100 x 10 mm.
CLASH = '''
import cadquery as cq

def build(d):
    d.title = "Cart"
    d.bed = (500, 500, 500)
    d.part("rail", cq.Workplane("XY", origin=(0, 0, 5)).box(400, 100, 10))
    d.part("cart", cq.Workplane("XY", origin=(-100, 0, 60)).box(100, 100, 100))
    d.part("wall", cq.Workplane("XY", origin=(145, 0, 15)).box(90, 100, 10))
    d.base("rail")
    d.joint("door", "rail", "wall", axis="y", at=(190, 0, 10))
    travel = dict(kind="slide", axis="x", at=(0, 0, 10))
    d.joint("travel", "rail", "cart", **travel, limits=(0, 200))
    d.pose("home")
    d.pose("near", travel=149)
    d.pose("into_the_wall", travel=180)
'''
FLOATING = '''
import cadquery as cq

def build(d):
    d.title = "Floating"
    d.part("base", cq.Workplane("XY").box(40, 40, 10))
    for key, x, y in (("left", -60, 0), ("right", 60, 0), ("far", 0, 90)):
        d.part(key, cq.Workplane("XY", origin=(x, y, 0)).box(10, 10, 10))
    d.part("arm", cq.Workplane("XY", origin=(0, 0, 20)).box(10, 10, 20))
    d.base("base")
    d.joint("turn", "base", "arm", at=(0, 0, 10))
'''
TRACK = '''
import cadquery as cq

def build(d):
    d.title = "Track"
    d.part("base", cq.Workplane("XY").box(30, 30, 4))
    d.part("slider", cq.Workplane("XY", origin=(0, 0, 6)).box(8, 8, 4))
    d.drive("Move", 100, unit="%")
    d.track("slider", [(0, 0, 0, 0, 0), (0.5, 0, 4, 0, 0), (1, 0, 5, 0, 0)])
'''


class Project(unittest.TestCase):
    """One built project for all tests of a class."""

    DESIGN = None

    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory(prefix="o3d_test_")
        cls.addClassCleanup(cls._tmp.cleanup)
        cls.project = Path(cls._tmp.name).resolve() / "project"
        cls.project.mkdir()
        if cls.DESIGN:
            (cls.project / "design.py").write_text(cls.DESIGN, encoding="utf-8")
            cls.report = pipeline.build(cls.project)

    def read(self, folder):
        contract = json.loads((folder / "contract.json").read_text("utf-8"))
        assets = {f"meshes/{file.name}": file.read_bytes() for file in (folder / "meshes").iterdir()}
        return contract, mujoco.MjModel.from_xml_string((folder / "robot.xml").read_text("utf-8"), assets), assets


class Humanoid(Project):
    DESIGN = HUMANOID

    def check_export(self, told, folder):
        self.assertTrue(told["ok"])
        self.assertEqual(told["output"], str(folder))
        for name in told["files"]:
            self.assertTrue((folder / name).is_file(), name)
        contract, model, assets = self.read(folder)
        self.assertEqual((contract["format"], contract["revision"], contract["title"]), ("t3build-robot-v1", "v001", "Humanoid"))
        self.assertEqual(contract["parity"], told["parity"])
        self.assertTrue(told["parity"]["ok"])
        self.assertLess(told["parity"]["maxFkDeltaM"], 1e-9)
        self.assertLess(told["parity"]["maxMassMatrixDelta"], 1e-12)
        self.assertLess(told["parity"]["massDeltaKg"], 1e-12)
        self.assertEqual((model.nv, model.nkey), (27, 2))
        self.assertAlmostEqual(model.body_mass.sum(), 47.2, places=9)
        # The files agree with each other when somebody else reads them, not only inside the exporter.
        again = robot.verify_mjcf_urdf_parity((folder / "robot.xml").read_text("utf-8"),
                                              (folder / "robot.urdf").read_text("utf-8"), assets, samples=20, seed=7)
        self.assertTrue(again["ok"], again)
        # As stored on disk, without the help of this process.
        self.assertEqual(mujoco.MjModel.from_xml_path(str(folder / "robot.xml")).nv, 27)
        return contract

    def test_report_holds_the_graph(self):
        report = json.loads((self.project / "versions/v001/files/report.json").read_text("utf-8"))
        for key in ("schema", "relations", "states", "sensors", "partMeta"):
            self.assertEqual(report[key], json.loads(json.dumps(self.report[key])), key)
        self.assertEqual((report["schema"], report["relations"][0]),
                         (2, dict(kind="joint", a=dict(body="pelvis"), b="@world", value=dict(kind="free"))))
        self.assertEqual(sum(r["value"]["kind"] not in ("free", "fixed") for r in report["relations"]), 21)
        self.assertEqual(report["partMeta"]["torso"], dict(mass_g=9000.0))
        scene = physics.load_scene(self.project)
        self.assertEqual({p["id"]: p["mass_g"] for p in scene["parts"]}["head"], 2000)
        self.assertTrue(pipeline.verify(self.project)["verified"])

    def test_source_and_version_give_the_same_robot(self):
        with tempfile.TemporaryDirectory(prefix="o3d_test_") as tmp:
            (Path(tmp) / "design.py").write_text(HUMANOID, encoding="utf-8")
            unbuilt = physics.load_scene(Path(tmp))
        built = physics.load_scene(self.project)
        self.assertEqual(unbuilt["robot"], built["robot"])
        masses = [sorted(Body.of(p).mass for p in scene["parts"]) for scene in (unbuilt, built)]
        np.testing.assert_allclose(*masses, rtol=1e-12)

    def test_command_line_and_agent(self):
        done = subprocess.run([sys.executable, str(SCRIPTS / "cli.py"), "robot", "export", str(self.project)],
                              capture_output=True, text=True, timeout=300)
        self.assertEqual(done.returncode, 0, done.stderr)
        contract = self.check_export(json.loads(done.stdout), self.project / "robot")
        out = self.project.parent / "agent"
        answer = mcp_server._dispatch("t3build_robot_export", dict(project=str(self.project), out=str(out)))
        self.assertFalse(answer["isError"], answer)
        self.assertEqual(self.check_export(json.loads(answer["content"][0]["text"]), out), contract)
        refused = mcp_server._dispatch("t3build_robot_export", dict(project=str(self.project), format="urdf"))
        self.assertTrue(refused["isError"])
        self.assertIn("Unknown argument for t3build_robot_export: format. Accepted: project, out, target",
                      refused["content"][0]["text"])
        wrong = subprocess.run([sys.executable, str(SCRIPTS / "cli.py"), "robot", "export", str(self.project), "--format", "x"],
                               capture_output=True, text=True, timeout=60)
        self.assertNotEqual(wrong.returncode, 0)
        self.assertIn("--format", wrong.stderr)

    def test_the_command_line_needs_no_packages_of_its_own(self):
        done = subprocess.run([sys.executable, "-S", str(SCRIPTS / "cli.py"), "robot", "export", str(self.project / "nothing")],
                              capture_output=True, text=True, timeout=300)
        self.assertEqual(done.returncode, 1, done.stderr)
        self.assertIn("No complete built version or design.py", json.loads(done.stdout)["error"])

    def test_ports_and_poses(self):
        contract = robot.build_contract(physics.compile_robot(physics.load_scene(self.project)))
        self.assertEqual(len(contract["ports"]["motors"]), 21)
        self.assertEqual([s["name"] for s in contract["ports"]["sensors"]], ["imu", "sole_l", "knee_angle"])
        self.assertEqual(contract["poses"]["crouch"]["knee_r"], 60)
        self.assertEqual(contract["losses"], robot.urdf_losses(physics.compile_robot(physics.load_scene(self.project))))

    def test_stands_and_takes_a_push(self):
        for mode, more in (("stability", {}), ("push", dict(force_n=(30, 0, 0))), ("drop", dict(height_mm=20))):
            with self.subTest(mode):
                told = physics.simulate(self.project, mode=mode, duration_s=10, **more)
                stand = told["robot"]
                print(f"humanoid {mode}: largest tilt={stand['maxTiltDeg']} deg, final={stand['finalTiltDeg']} deg, "
                      f"joint error={stand['maxJointError']} deg, effort={stand['peakEffort']}, push={stand['push']}")
                self.assertTrue(told["stable"] and told["settled"] and stand["standing"])
                self.assertFalse(stand["fell"])
                self.assertLess(stand["maxTiltDeg"], 15)
                self.assertEqual((stand["pose"], stand["base"], stand["motors"], stand["dof"]), ("stand", "pelvis", 21, 27))
                self.assertEqual(told["warnings"], [])
                self.assertNotIn("jointMotion", told["scope"]["notEvaluated"])
                # All contacts together carry the robot. A single one carries a part of it.
                self.assertAlmostEqual(told["totalFloorForceN"], 47.2 * 9.81, delta=5)
                self.assertIn("totalFloorForceN", told["scope"]["evaluatedMetrics"])
                if mode == "stability":
                    self.assertLess(told["max_contact_force_N"], told["totalFloorForceN"])
                if mode == "push":
                    self.assertTrue(stand["push"]["recovered"])
                    self.assertLess(stand["push"]["recoveryS"], 5)

    def test_falls_when_it_must(self):
        told = physics.simulate(self.project, mode="stability", tilt_deg=30)
        self.assertTrue(told["robot"]["fell"])
        self.assertFalse(told["stable"] or told["robot"]["standing"])
        told = physics.simulate(self.project, mode="push", force_n=(1500, 0, 0))
        self.assertFalse(told["robot"]["push"]["recovered"])
        self.assertIsNone(told["robot"]["push"]["recoveryS"])

    def test_locked_joints_are_reported(self):
        told = physics.simulate(self.project, mode="stability", assembled=True, duration_s=.2)
        self.assertNotIn("robot", told)
        self.assertIn("locked", told["scope"]["notEvaluated"]["jointMotion"])
        with self.assertRaisesRegex(ValueError, "whose joints have their own motors"):
            physics.simulate(self.project, mode="mechanism")

    def test_tree_for_people(self):
        tree = robot.robot_tree_summary(physics.load_scene(self.project))
        json.dumps(tree, allow_nan=False)
        root, = tree["tree"]
        self.assertEqual((root["parts"], root["free"], root["joints"]), (["pelvis", "battery"], True, []))
        self.assertEqual({child["joints"][0] for child in root["children"]}, {"waist_yaw", "hip_yaw_l", "hip_yaw_r"})
        self.assertEqual(len(tree["joints"]), 21)
        knee = next(j for j in tree["joints"] if j["name"] == "knee_l")
        self.assertEqual((knee["unit"], knee["limits"], knee["side"], knee["parent"], knee["child"]),
                         ("deg", [0, 140], "left", "thigh_l", "shin_l"))
        self.assertAlmostEqual(knee["motor"]["speed"], 190)
        self.assertEqual(len(tree["symmetry"]), 9)
        self.assertIn(dict(name="knee", left="knee_l", right="knee_r"), tree["symmetry"])
        self.assertEqual(set(tree["poses"]), {"stand", "crouch"})


class Live(Project):
    DESIGN = HUMANOID

    def setUp(self):
        self.engine = live_physics.LivePhysicsEngine(self.project)
        self.addCleanup(self.engine.close)

    def run_for(self, seconds):
        for _ in range(round(seconds / self.engine.model.opt.timestep)):
            self.engine._step()
        return self.engine._state()

    def test_info_and_state(self):
        info = self.engine.info()
        self.assertEqual((info["mode"], info["freeBase"], info["warnings"]), ("robot", True, []))
        self.assertEqual(info["robotTree"], robot.robot_tree_summary(self.engine.scene))
        self.assertEqual(info["scope"]["input"]["kind"], "interactive")
        state = self.engine.latest()
        json.dumps([info, state], allow_nan=False)
        self.assertEqual((state["controller"], state["pose"], len(state["joints"])), ("hold", "stand", 21))
        self.assertAlmostEqual(self.run_for(2)["totalFloorForceN"], 47.2 * 9.81, delta=5)
        self.assertAlmostEqual(self.engine.info()["totalFloorForceN"], 47.2 * 9.81, delta=5)

    def test_poses_and_targets(self):
        self.engine.set_pose("crouch")
        state = self.run_for(4)
        self.assertAlmostEqual(state["joints"]["knee_l"]["target"], 60)
        self.assertAlmostEqual(state["joints"]["knee_l"]["q"], 60, delta=5)
        self.assertLess(state["tilt"], 10)
        self.assertLess(state["poses"]["pelvis"]["origin"][2], -80)
        self.engine.set_joint_target("elbow_l", -70)
        state = self.run_for(2)
        self.assertEqual((state["controller"], state["pose"]), ("manual", None))
        self.assertAlmostEqual(state["joints"]["elbow_l"]["q"], -70, delta=3)
        self.assertAlmostEqual(state["joints"]["knee_l"]["target"], 60)  # the others keep their targets
        self.engine.set_pose("assembled")
        self.assertAlmostEqual(self.run_for(4)["joints"]["elbow_l"]["q"], 0, delta=3)
        self.engine.command(dict(cmd="reset"))
        self.assertEqual((self.engine.latest()["pose"], self.engine.latest()["controller"], self.engine.data.time), ("stand", "hold", 0))

    def test_limp_falls_and_hold_keeps_it_there(self):
        self.engine.set_controller("limp")
        state = self.run_for(4)
        self.assertGreater(state["tilt"], 45)
        self.assertEqual(max(abs(j["effort"]) for j in state["joints"].values()), 0)
        lying = {name: j["q"] for name, j in state["joints"].items()}
        self.engine.set_controller("hold")
        state = self.run_for(.5)
        self.assertGreater(state["tilt"], 45)
        for name, q in lying.items():  # waking up does not throw it back into the old pose
            self.assertAlmostEqual(state["joints"][name]["q"], q, delta=8, msg=name)

    def test_flick_is_a_push_that_it_survives(self):
        self.assertEqual(self.engine.command(dict(cmd="flick"))[0], 200)
        self.assertGreater(self.run_for(.3)["tilt"], .5)
        self.assertLess(self.run_for(4)["tilt"], 1.5)

    def test_wrong_requests(self):
        for call, text in ((lambda: self.engine.set_pose("sit"), "Unknown pose 'sit'. This robot has stand, crouch, assembled"),
                           (lambda: self.engine.set_joint_target("elbow_l", 20), "outside its limits"),
                           (lambda: self.engine.set_joint_target("elbow", 20), "Unknown joint 'elbow'"),
                           (lambda: self.engine.set_joint_target("elbow_l", float("nan")), ""),
                           (lambda: self.engine.set_controller("off"), "Expected mode hold, limp, manual")):
            with self.assertRaisesRegex(ValueError, text):
                call()
        self.assertEqual(self.engine.command(dict(cmd="drive", value=True))[0], 409)

    def grab(self, part, move):
        point = self.engine.data.body("b_" + part).xpos * 1000
        self.engine.command(dict(cmd="grab_start", part=part, world_mm=point.tolist()))
        self.engine.command(dict(cmd="grab_move", target_mm=(point + move).tolist()))
        return point

    def test_a_hand_feels_the_operational_space_mass(self):
        e = self.engine
        self.grab("forearm_l", [60, 0, 0])
        jac = np.empty((3, e.model.nv))
        mujoco.mj_jac(e.model, e.data, jac, None, e._anchor(), e._grab["bid"])
        full = np.empty((e.model.nv, e.model.nv))
        mujoco.mj_fullM(e.model, e.data, full)
        mass, reach = e._effective_mass(jac, e._grab["bid"])
        np.testing.assert_allclose(reach, jac @ np.linalg.inv(full), atol=1e-8, rtol=1e-8)
        exact = np.linalg.inv(jac @ np.linalg.inv(full) @ jac.T)
        np.testing.assert_allclose(mass, exact, rtol=1e-6, atol=1e-9)
        # Along the straight arm the whole upper body hangs on the hand, across it only the forearm and what is geared to it.
        self.assertGreater(mass[2, 2], 2 * mass[0, 0])
        self.assertGreater(mass[0, 0], 1.2)
        state = self.run_for(1)
        self.assertGreater(state["grabN"], 1)
        self.assertLess(state["tilt"], 10)
        e.command(dict(cmd="grab_end"))
        self.assertEqual(self.run_for(.1)["grabN"], 0)

    def test_a_point_that_cannot_move_has_a_finite_mass(self):
        e = self.engine
        mass, _ = e._effective_mass(np.zeros((3, e.model.nv)), 1)
        np.testing.assert_allclose(mass, e.model.body_mass[1] * np.eye(3))
        one = np.zeros((3, e.model.nv))
        one[0, 0] = 1
        mass, _ = e._effective_mass(one, 1)
        self.assertLessEqual(np.linalg.eigvalsh(mass)[-1], 47.2 * (1 + 1e-9))

    def test_a_limp_robot_hangs_on_the_hand(self):
        height = lambda: float(self.engine.data.body("b_torso").xpos[2])
        self.engine.set_controller("limp")
        self.run_for(3)
        self.assertLess(height(), .5)
        self.engine.command(dict(cmd="reset"))
        self.engine.set_controller("limp")
        self.grab("torso", [0, 0, 100])
        for _ in range(3):
            state = self.run_for(1)
            self.engine._grab["updated"] = time.monotonic()
        self.assertGreater(height(), .9)
        self.assertGreater(state["grabN"], .5 * 47.2 * 9.81)


class FourBar(Project):
    DESIGN = FOUR_BAR

    def test_exports_the_loop_and_says_what_urdf_loses(self):
        told = robot.export_robot(self.project)
        contract, model, _ = self.read(self.project / "robot")
        self.assertEqual((model.nv, model.neq), (3, 2))
        self.assertTrue(told["parity"]["ok"], told["parity"])
        self.assertIn(dict(format="urdf", item="rocker", reason="URDF is a tree. This joint closes a loop and is left out."),
                      contract["losses"])
        motor, = contract["ports"]["motors"]
        self.assertEqual((motor["volts"], motor["voltsAssumed"]), (12, True))
        tree = robot.robot_tree_summary(physics.load_scene(self.project))
        self.assertEqual([j["name"] for j in tree["joints"] if j["closesLoop"]], ["rocker"])

    def test_the_loop_stays_closed_in_a_pose_and_under_a_push(self):
        told = physics.simulate(self.project, mode="stability")
        self.assertEqual((told["robot"]["pose"], told["robot"]["freeBase"], told["robot"]["standing"]), ("up", False, False))
        self.assertTrue(told["stable"])
        self.assertIn("max_tilt_deg", told["scope"]["notEvaluated"])
        told = physics.simulate(self.project, mode="push", force_n=(0, 0, 3), target_part="link_3")
        self.assertTrue(told["robot"]["push"]["recovered"])
        with self.assertRaisesRegex(ValueError, r'Only d.base\("ground", free=True\) can fall'):
            physics.simulate(self.project, mode="drop")

    def test_live_with_a_fixed_base(self):
        engine = live_physics.LivePhysicsEngine(self.project)
        self.addCleanup(engine.close)
        info = engine.info()
        self.assertEqual((info["freeBase"], sorted(info["movable"])), (False, ["link_1", "link_2", "link_3"]))
        for command in ("flick", "drop"):
            self.assertEqual(engine.command(dict(cmd=command))[0], 409)
        with self.assertRaisesRegex(ValueError, "Joint knee has no motor"):
            engine.set_joint_target("knee", 5)
        engine.set_joint_target("crank", 90)
        for _ in range(1500):
            engine._step()
        self.assertAlmostEqual(engine._state()["joints"]["crank"]["q"], 90, delta=2)
        self.assertLess(np.abs(engine.data.efc_pos[:engine.data.ne]).max(), 5e-5)


class Arm(Project):
    DESIGN = ARM

    def test_every_downgrade_for_mjx_is_a_loss(self):
        warp = robot.export_robot(self.project, self.project / "warp")
        contract, model, _ = self.read(self.project / "warp")
        self.assertEqual(model.geom("g_cup").type[0], mujoco.mjtGeom.mjGEOM_SDF)
        self.assertEqual((model.nu, contract["ports"]["motors"][0]["inputs"]), (3, ["pos", "vel", "ff"]))
        self.assertFalse([x for x in contract["losses"] if "MJX" in x["reason"]])
        jax = robot.export_robot(self.project, self.project / "jax", target="mjx-jax")
        contract, model, _ = self.read(self.project / "jax")
        self.assertEqual(contract["target"], "mjx-jax")
        self.assertEqual(model.geom("g_cup").type[0], mujoco.mjtGeom.mjGEOM_MESH)
        self.assertEqual((model.nu, contract["ports"]["motors"][0]["inputs"]), (1, ["pos"]))
        self.assertEqual({x["item"] for x in contract["losses"] if "MJX-JAX" in x["reason"]}, {"cup", "turn"})
        stall = MOTOR_PRESETS["n20_6v"]["ktNmPerA"] * MOTOR_PRESETS["n20_6v"].get("gearEfficiency", 1) * MOTOR_PRESETS["n20_6v"]["stallA"]
        np.testing.assert_allclose(model.actuator_forcerange[0], [-stall, stall])
        self.assertNotIn("dcmotor", (self.project / "jax/robot.xml").read_text("utf-8"))
        self.assertAlmostEqual(math.degrees(model.key("reach").ctrl[0]), 40)
        self.assertTrue(warp["parity"]["ok"] and jax["parity"]["ok"])
        with self.assertRaisesRegex(ValueError, "target must be one of warp, mjx-jax"):
            robot.export_robot(self.project, target="urdf")

    def test_sensors_have_signals_or_a_reason(self):
        compiled = physics.compile_robot(physics.load_scene(self.project))
        contract = robot.build_contract(compiled)
        ports = {s["name"]: s for s in contract["ports"]["sensors"]}
        self.assertEqual({key.split("_")[1]: len(s["signals"]) for key, s in ports.items() if key.startswith("cup_")},
                         dict(imu=3, force=1, torque=1, touch=1, encoder=2))
        self.assertEqual(ports["cup_encoder"]["signals"][0]["unit"], "rad")
        self.assertEqual(ports["stand_encoder"]["signals"], [])
        self.assertEqual([x["item"] for x in contract["losses"] if x["format"] == "mjcf"], ["stand_encoder"])
        model = compiled.load()
        names = {model.sensor(i).name for i in range(model.nsensor)}
        self.assertEqual(names, {signal["name"] for s in ports.values() for signal in s["signals"]})

    def test_reference_parts_ride_without_weight(self):
        scene = physics.load_scene(self.project)
        sim = physics._build_robot(scene, friction=.6)
        self.assertAlmostEqual(sim.robot.layout.of["arm"].inertial[0], 100 * 10 * 10 * 1.24e-6)
        poses = physics._free_poses(sim, scene)
        self.assertEqual(poses["mark"], poses["arm"])
        self.assertAlmostEqual(poses["arm"]["quat"][3], math.sin(math.radians(20)), places=6)
        shapes = physics.simulate(self.project, mode="stability", duration_s=.2)["scope"]["contacts"]["collisionShapes"]
        self.assertEqual(shapes, dict(sdf=["cup"], hull=["stand", "arm"], box=["tool"]))

    def test_followers_cannot_be_set(self):
        engine = live_physics.LivePhysicsEngine(self.project)
        self.addCleanup(engine.close)
        with self.assertRaisesRegex(ValueError, "Joint tilt follows turn. Set turn instead"):
            engine.set_joint_target("tilt", 5)


class OtherDesigns(Project):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="o3d_test_")
        self.addCleanup(tmp.cleanup)
        self.project = Path(tmp.name).resolve()

    def write(self, text):
        (self.project / "design.py").write_text(text, encoding="utf-8")

    def test_a_track_is_refused_with_its_reason(self):
        self.write(TRACK)
        with self.assertRaisesRegex(ValueError, "d.track.. cannot be exported.*j_slider_x follows j__driver along a table of poses"):
            robot.export_robot(self.project)
        self.assertFalse((self.project / "robot").exists())
        done = subprocess.run([sys.executable, str(SCRIPTS / "cli.py"), "robot", "export", str(self.project)],
                              capture_output=True, text=True, timeout=300)
        self.assertEqual(done.returncode, 1)
        self.assertIn("cannot be exported", json.loads(done.stdout)["error"] if done.stdout else done.stderr)

    def test_drive_and_move_export_too(self):
        self.write((SCRIPTS.parent / "assets/examples/gears.py").read_text("utf-8"))
        told = robot.export_robot(self.project)
        self.assertTrue(told["parity"]["ok"], told["parity"])
        self.assertIn("contacts", [x["item"] for x in told["losses"] if x["format"] == "mjcf"])
        self.assertNotIn("robot", physics.load_scene(self.project))

    def test_nothing_that_moves(self):
        self.write('import cadquery as cq\ndef build(d):\n    d.part("a", cq.Workplane().box(9, 9, 9))\n')
        with self.assertRaisesRegex(ValueError, r"Nothing moves in this design.*d.base\(\) and d.joint\(\)"):
            robot.export_robot(self.project)

    def test_a_ball_joint_exports_without_urdf(self):
        self.write('''import cadquery as cq
def build(d):
    d.part("socket", cq.Workplane("XY").box(10, 10, 10))
    d.part("stick", cq.Workplane("XY", origin=(0, 0, 30)).box(4, 4, 40))
    d.base("socket")
    d.joint("ball", "socket", "stick", kind="ball", at=(0, 0, 8))
''')
        (self.project / "robot").mkdir()
        (self.project / "robot/robot.urdf").write_text("from an earlier design")
        told = robot.export_robot(self.project)
        self.assertIsNone(told["parity"])
        self.assertFalse((self.project / "robot/robot.urdf").exists())
        self.assertIn("one axis", told["losses"][-1]["reason"])
        self.assertIs(told["removedStaleUrdf"], True)
        self.assertRegex(told["warnings"][-1], "Removed robot.urdf of an earlier export.*one axis")
        self.assertIs(told["unbuiltEdits"], False)
        again = robot.export_robot(self.project)
        self.assertNotIn("removedStaleUrdf", again)
        self.assertEqual(again["warnings"], [])

    def test_colors_lights_and_the_group_of_sensors(self):
        """What a viewer shows of the files, read from the files."""
        self.write(ARM.replace('box(60, 60, 10))', 'box(60, 60, 10), color="#ff8000")').replace('box(4, 4, 4), ', 'box(4, 4, 4), color="#0033ff", '))
        robot.export_robot(self.project)
        mjcf = ET.parse(self.project / "robot/robot.xml").getroot()
        urdf = ET.parse(self.project / "robot/robot.urdf").getroot()
        geoms = {g.get("name"): g.get("rgba") for g in mjcf.iter("geom")}
        self.assertEqual((geoms["g_stand"], geoms["g_mark"]), ("1 0.502 0 1", "0 0.2 1 1"))
        sites = [s for s in mjcf.iter("site") if s.get("name").startswith("cup_")]
        self.assertGreater(len(sites), 0)
        self.assertEqual({s.get("group") for s in sites}, {"5"})
        self.assertIn('group="5"', (self.project / "robot/robot.xml").read_text("utf-8"))
        self.assertGreater(len(mjcf.findall("worldbody/light")), 0)
        colors = {m.get("name"): m.find("color").get("rgba") for m in urdf.iterfind("link/visual/material")}
        self.assertEqual((colors["stand_color"], colors["mark_color"]), ("1 0.502 0 1", "0 0.2 1 1"))
        self.assertEqual(len(colors), len(list(urdf.iterfind("link/visual"))))
        self.assertIsNone(urdf.find("link/collision/material"))
        model = mujoco.MjModel.from_xml_path(str(self.project / "robot/robot.xml"))
        np.testing.assert_allclose(model.geom("g_stand").rgba, (1, 128 / 255, 0, 1), atol=1e-4)

    def test_build_checks_every_pose_for_interference(self):
        self.write(CLASH)
        report = pipeline.build(self.project)
        poses = report["interference"]["poses"]
        self.assertEqual((poses["checked"], poses["names"]), (3, ["home", "near", "into_the_wall"]))
        clash, = poses["overlaps"]
        self.assertEqual((clash["pose"], {clash["a"], clash["b"]}), ("into_the_wall", {"cart", "wall"}))
        self.assertAlmostEqual(clash["volumeMm3"], 30000, delta=1)
        warning, = [w for w in report["printWarnings"] if "into_the_wall" in w]
        self.assertRegex(warning, r"(cart and wall|wall and cart) overlap by 30000(\.\d+)? mm³")
        # On the rail itself the wall is a neighbour of the cart. Neighbours overlap around their joint by design, as in the simulation.
        self.write(CLASH.replace('d.joint("door", "rail", "wall", axis="y", at=(190, 0, 10))', 'd.fix("wall", "rail")'))
        self.assertEqual(pipeline.build(self.project)["interference"]["poses"]["overlaps"], [])

    def test_build_names_every_floating_part_at_once(self):
        self.write(FLOATING)
        with self.assertRaises(ValueError) as caught:
            pipeline.build(self.project)
        done = subprocess.run([sys.executable, str(SCRIPTS / "cli.py"), "plan", str(self.project), "--title", "x"], capture_output=True, timeout=60)
        self.assertEqual(done.returncode, 0)
        done = subprocess.run([sys.executable, str(SCRIPTS / "cli.py"), "build", str(self.project)], capture_output=True, text=True, timeout=300)
        self.assertEqual(done.returncode, 1)
        for text in (str(caught.exception), done.stderr):
            for part in ("left", "right", "far"):
                self.assertRegex(text, rf'{part} is not connected to the base.*Add d\.fix\("{part}", "base"\)')

    def test_build_stops_at_an_incomplete_robot(self):
        lost = ARM.replace('    d.base("stand")', '    d.part("lid", cq.Workplane("XY", origin=(0, 0, 13)).box(20, 20, 2))\n    d.base("stand")')
        self.write(lost)
        with self.assertRaisesRegex(ValueError, r'lid is not connected to the base.*Add d.fix\("lid", "(stand|arm)"\)'):
            pipeline.build(self.project)
        self.write(ARM.replace("mass=20, ", ""))
        with self.assertRaisesRegex(ValueError, r'tool is a bought part of unknown weight.*mass=<grams> to d.part\("tool"'):
            pipeline.build(self.project)
        self.assertEqual(pipeline.versions(self.project), [])

    def test_physics_says_that_the_source_was_edited(self):
        """Without the warning, a run right after an edit looks like a test of the edit."""
        self.write(ARM)
        told = physics.simulate(self.project, mode="stability", duration_s=.2)
        self.assertFalse(told["unbuiltEdits"])  # no version yet, so this is the source itself
        pipeline.build(self.project)
        self.assertFalse(pipeline.unbuilt_source_edits(self.project))
        self.assertFalse(physics.simulate(self.project, mode="stability", duration_s=.2)["unbuiltEdits"])
        os.utime(self.project / "design.py")  # touched, but the same
        self.assertFalse(pipeline.unbuilt_source_edits(self.project))

        self.write(ARM.replace("box(100, 10, 10)", "box(100, 12, 10)"))
        self.assertTrue(pipeline.unbuilt_source_edits(self.project))
        told = physics.simulate(self.project, mode="stability", duration_s=.2)
        self.assertIs(told["unbuiltEdits"], True)
        warning = next(w for w in told["warnings"] if "t3build build" in w)
        self.assertIn("after v001 was built", warning)
        self.assertIn("先に `t3build build`", told["scope"]["ja"][warning])
        saved = json.loads((self.project / "try_physics.json").read_text("utf-8"))
        self.assertIs(saved["unbuiltEdits"], True)
        self.assertIs(robot.export_robot(self.project)["unbuiltEdits"], True)
        pipeline.build(self.project)
        self.assertFalse(pipeline.unbuilt_source_edits(self.project))
        (self.project / "inputs").mkdir()
        (self.project / "inputs/profile.csv").write_text("1,2")
        self.assertTrue(pipeline.unbuilt_source_edits(self.project))
        pipeline.build(self.project)
        settings = json.loads((self.project / "settings.json").read_text("utf-8"))
        for change, edited in ((dict(colors=dict(arm="#ff0000")), False), (dict(params=dict(length=5)), True)):
            (self.project / "settings.json").write_text(json.dumps({**settings, **change}))
            self.assertEqual(pipeline.unbuilt_source_edits(self.project), edited)


class Words(unittest.TestCase):
    def setUp(self):
        import cadquery as cq

        tmp = tempfile.TemporaryDirectory(prefix="o3d_test_")
        self.addCleanup(tmp.cleanup)
        self.d = Design(Path(tmp.name), {})
        self.box = lambda x: cq.Workplane("XY", origin=(x, 0, 0)).box(10, 10, 10)
        for i, key in enumerate(("a", "b", "c", "e")):
            self.d.part(key, self.box(20 * i))

    def test_entries_are_plain_data(self):
        d = self.d
        d.base("a", free=True)
        d.joint("turn", "a", ["b", "c"], axis=(0, 3, 4), at=(1, 2, 3), limits=(-10, 20), motor=dict(volts=5, stall_nm=1, rpm=60))
        d.joint("lift", "b", "e", kind="slide", axis="-x", armature=.1, motor=dict(stall_n=5, mm_s=20))
        d.couple("lift", "turn", ratio=2)
        d.pose("up", turn=15)
        d.sensor("head", "e", at=(1, 0, 0))
        spec = d.robot_spec()
        self.assertEqual(spec, json.loads(json.dumps(spec, allow_nan=False)))
        turn, lift = spec["joints"]
        self.assertEqual((turn["child"], turn["limits"], turn["armature"], lift["armature"]), (["b", "c"], [-10, 20], None, .1))
        np.testing.assert_allclose(turn["axis"], [0, .6, .8])
        self.assertEqual(spec["couples"], [dict(child="lift", parent="turn", ratio=2)])
        spec["joints"].clear()
        self.assertEqual(len(d.robot_spec()["joints"]), 2)

    def test_wrong_words(self):
        d = self.d
        d.joint("turn", "a", "b", limits=(-10, 20))
        d.joint("ball", "b", "c", kind="ball")
        d.base("a")
        for call, text in (
            (lambda: d.base("b"), "The base is already a"),
            (lambda: d.fix("a", "a"), "cannot be fixed to itself"),
            (lambda: d.fix("a", "bb"), "unknown part 'bb'. Did you mean 'b'"),
            (lambda: d.joint("turn", "a", "c"), "Duplicate joint turn"),
            (lambda: d.joint("j", "a", ["a", "c"]), "both parent and child"),
            (lambda: d.joint("j", "a", "c", kind="screw"), "kind must be one of"),
            (lambda: d.joint("j", "a", "c", axis="up"), "axis must be one of"),
            (lambda: d.joint("j", "a", "c", limits=(5, 10)), "include 0"),
            (lambda: d.joint("j", "a", "c", motor="big_one"), "unknown motor 'big_one'. Presets: n20_6v"),
            (lambda: d.joint("j", "a", "c", kind="slide", motor="n20_6v"), "rotary motor. A slide needs stall_n and mm_s"),
            (lambda: d.joint("j", "a", "c", motor=dict(volts=5)), "needs stall_nm and rpm"),
            (lambda: d.joint("j", "a", "c", damping=-1), "damping must not be negative"),
            (lambda: d.couple("turn", "turn"), "follow itself"),
            (lambda: d.couple("ball", "turn"), "Only a hinge or a slide"),
            (lambda: d.pose("p", turn=30), "outside its limits"),
            (lambda: d.pose("p", spin=3), "unknown joint 'spin'"),
            (lambda: d.sensor("s", "a", kind="sonar"), "kind must be one of imu"),
            (lambda: d.part("f", self.box(90), mass=0), "mass must be positive"),
            (lambda: d.part("f", self.box(90), collide="exact"), "collide must be one of"),
        ):
            with self.subTest(text), self.assertRaisesRegex(ValueError, text):
                call()
        self.assertEqual(list(d.robot["joints"]), ["turn", "ball"])
        d.drive("Turn", 90)
        d.move("b", degrees=90)
        with self.assertRaisesRegex(ValueError, "Use one of them"):
            d.finish()

    def test_labels_of_a_strength_study(self):
        same = dict(fixed="-x", loaded="+x", force=(0, 0, -5), young=2300)
        self.d.stress("a", **same)
        self.d.study("a", **same, fix_label=" Wall ", load_label="Motor")
        plain, named = self.d.studies
        self.assertEqual({k: v for k, v in named.items() if k not in plain}, dict(fix_label="Wall", load_label="Motor"))
        self.assertEqual({k: named[k] for k in plain}, plain)
        for wrong in (None, 3, ["Wall"]):
            with self.assertRaisesRegex(ValueError, "fix_label and load_label must be text"):
                self.d.stress("a", **same, fix_label=wrong)

    def test_a_design_without_these_words_reports_nothing_new(self):
        self.assertFalse(self.d.has_robot_graph())
        self.assertEqual(self.d.declared(), {})
        self.d.part("heavy", self.box(100), mass=250)
        self.assertEqual(self.d.declared(), dict(partMeta=dict(heavy=dict(mass_g=250))))
        self.assertAlmostEqual(self.d.parts["heavy"].density, 250)


if __name__ == "__main__":
    unittest.main()
