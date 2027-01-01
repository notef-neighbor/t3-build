"""The assembly graph, its compiler to MJCF and URDF, and the older scenes on top of it."""

import json
import math
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import trimesh

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
from open3dbuilds import live_physics, physics, robot
from open3dbuilds.geometry import Interference
from open3dbuilds.robot import AssemblyGraph, joint_spec
from open3dbuilds.scene import Body

EXAMPLES = SCRIPTS.parent / "assets/examples"
# Inertia at the driver as the solver measured it before mechanisms were built from the graph.
INERTIA = dict(gears=4.27142244519815e-06, slide=0.025387539369004678, spindle=5.941142642173176e-05,
               rack=0.032108257622621275, yoke=6.372980183647517e-06)
STRONG = dict(volts=24, stall_nm=60, rpm=190)
SMALL = dict(volts=24, stall_nm=20, rpm=190)


def box(center, size):
    mesh = trimesh.creation.box(size)
    mesh.apply_translation(center)
    return mesh


def bar(a, b, y):
    """A rod between two points of the XZ plane, moved to a layer of its own along Y."""
    a, b = np.array(a, float), np.array(b, float)
    mesh = trimesh.creation.box((np.linalg.norm(b - a), 6, 8))
    mesh.apply_transform(trimesh.geometry.align_vectors([1, 0, 0], (b - a) / np.linalg.norm(b - a)))
    mesh.apply_translation((a + b) / 2 + [0, y, 0])
    return mesh


def humanoid():
    """21 hinges, described only by where things are in the assembly."""
    g = AssemblyGraph(floor=dict(friction="0.9 0.005 0.0001"))

    def part(key, center, size, mass):
        g.part(key, box(center, size), mass=mass)

    part("pelvis", (0, 0, 900), (160, 220, 60), 6000)
    part("battery", (-70, 0, 960), (20, 160, 60), 2500)
    g.base("pelvis", free=True)
    g.fix("battery", "pelvis")
    part("waist", (0, 0, 965), (60, 60, 60), 1500)
    g.joint("waist_yaw", "pelvis", "waist", axis="z", at=(0, 0, 930), limits=(-90, 90), motor=STRONG)
    part("torso", (0, 0, 1230), (180, 300, 360), 9000)
    g.joint("waist_pitch", "waist", "torso", axis="y", at=(0, 0, 1010), limits=(-30, 60), motor=STRONG)
    part("head", (0, 0, 1510), (160, 140, 180), 2000)
    g.joint("neck", "torso", "head", axis="z", at=(0, 0, 1410), limits=(-80, 80), motor=SMALL)
    for side, sign in (("l", 1), ("r", -1)):
        y = 90 * sign
        part(f"hip_{side}", (0, y, 845), (70, 70, 40), 900)
        g.joint(f"hip_yaw_{side}", "pelvis", f"hip_{side}", axis="z", at=(0, y, 865), limits=(-45, 45), motor=STRONG)
        part(f"yoke_{side}", (0, y, 800), (70, 70, 40), 900)
        g.joint(f"hip_roll_{side}", f"hip_{side}", f"yoke_{side}", axis="x", at=(0, y, 822), limits=(-25, 25), motor=STRONG)
        part(f"thigh_{side}", (0, y, 620), (100, 90, 300), 4000)
        g.joint(f"hip_pitch_{side}", f"yoke_{side}", f"thigh_{side}", axis="y", at=(0, y, 775), limits=(-110, 40), motor=STRONG)
        part(f"shin_{side}", (0, y, 270), (80, 80, 340), 2500)
        g.joint(f"knee_{side}", f"thigh_{side}", f"shin_{side}", axis="y", at=(0, y, 455), limits=(0, 140), motor=STRONG)
        part(f"foot_{side}", (40, y, 25), (240, 100, 50), 900)
        g.joint(f"ankle_{side}", f"shin_{side}", f"foot_{side}", axis="y", at=(0, y, 75), limits=(-50, 30), motor=STRONG)
        part(f"shoulder_{side}", (0, 190 * sign, 1360), (70, 60, 70), 800)
        g.joint(f"shoulder_pitch_{side}", "torso", f"shoulder_{side}", axis="y", at=(0, 190 * sign, 1360),
                limits=(-180, 60), motor=SMALL)
        y = 260 * sign
        part(f"arm_{side}", (0, y, 1220), (70, 60, 240), 1500)
        g.joint(f"shoulder_roll_{side}", f"shoulder_{side}", f"arm_{side}", axis="x", at=(0, y, 1350),
                limits=(-20, 120) if sign > 0 else (-120, 20), motor=SMALL)
        part(f"forearm_{side}", (0, y, 970), (60, 55, 220), 1200)
        g.joint(f"elbow_{side}", f"arm_{side}", f"forearm_{side}", axis="y", at=(0, y, 1090), limits=(-140, 0), motor=SMALL)
        part(f"hand_{side}", (0, y, 810), (70, 40, 90), 400)
        g.joint(f"wrist_{side}", f"forearm_{side}", f"hand_{side}", axis="z", at=(0, y, 855), limits=(-90, 90), motor=SMALL)
    g.sensor("imu", "torso", at=(0, 0, 1200))
    g.pose("stand")
    g.pose("crouch", hip_pitch_l=-30, knee_l=60, ankle_l=-30, hip_pitch_r=-30, knee_r=60, ankle_r=-30)
    return g


PINS = dict(a=(0, 0, 0), b=(0, 0, 40), c=(110, 0, 80), d=(100, 0, 0))


def four_bar(motors=("crank",), **more):
    """Four links on four ordinary hinges."""
    g = AssemblyGraph(option=dict(gravity="0 0 0"))
    a, b, c, d = PINS.values()
    g.part("ground", box((50, -10, 0), (120, 6, 8)))
    for key, ends, y in (("link_1", (a, b), 0), ("link_2", (b, c), 10), ("link_3", (d, c), 20)):
        g.part(key, bar(*ends, y))
    g.base("ground")
    motor = dict(volts=6, stall_nm=2, rpm=95, kp=0, kd=.5)
    for name, (parent, child), at in (("crank", ("ground", "link_1"), a), ("knee", ("link_1", "link_2"), b),
                                      ("tip", ("link_2", "link_3"), c), ("rocker", ("ground", "link_3"), d)):
        g.joint(name, parent, child, axis="y", at=at, motor=motor if name in motors else None, **more.get(name, {}))
    return g


def weight(mesh, **more):
    return robot.Part("p", mesh, **more).inertial


def load(compiled):
    model = compiled.load()
    return model, mujoco.MjData(model)


def pins(compiled, model, data, *points):
    """World positions in mm of (part, assembly point) pairs."""
    mujoco.mj_kinematics(model, data)
    frames, found = compiled.frames(model), []
    for part, point in points:
        pose = robot.part_pose(data, frames[part])
        found.append(np.array(pose["origin"]) + trimesh.transformations.quaternion_matrix(pose["quat"])[:3, :3] @ point)
    return found


class TemporaryProject(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="o3d_test_")
        self.addCleanup(tmp.cleanup)
        self.project = Path(tmp.name)

    def scene(self, source):
        (self.project / "design.py").write_text(source, encoding="utf-8")
        return physics.load_scene(self.project)

    def example(self, key):
        return self.scene((EXAMPLES / f"{key}.py").read_text(encoding="utf-8"))


class OlderScenes(TemporaryProject):
    def test_examples_keep_their_inertia(self):
        for key, expected in INERTIA.items():
            with self.subTest(key):
                m = physics.build_mechanism(self.example(key))
                delta = abs(m.driver["inertiaEff"] / expected - 1)
                print(f"{key} inertia={m.driver['inertiaEff']:.15g}, relative delta={delta:.2e}")
                # Allow minor cross-platform OCCT tessellation variance (~2.5e-6 on Linux x86_64 vs macOS ARM64).
                self.assertLess(delta, 1e-4)
                # The solver itself measures the same on the compiled model.
                rates = np.zeros(m.model.nv)
                for j in m.joints:
                    rates[j["dof"]] = 1 if j is m.driver else m.model.eq_data[j["eq"], 1]
                moved = np.empty_like(rates)
                mujoco.mj_mulM(m.model, m.data, moved, rates)
                self.assertLess(abs(rates @ moved / expected - 1), 1e-9)

    def test_the_xml_alone_is_the_model_that_runs(self):
        for key in ("gears", "rack"):
            with self.subTest(key):
                m = physics.build_mechanism(self.example(key))
                alone = mujoco.MjModel.from_xml_string(m.robot.xml, m.robot.assets)
                joint = ET.fromstring(m.robot.xml).find(f".//joint[@name='{m.driver['name']}']")
                self.assertEqual(float(joint.get("damping")), m.driver["damping"])
                np.testing.assert_array_equal(alone.dof_damping, m.model.dof_damping)
                data = mujoco.MjData(alone)
                for d in (data, m.data):
                    d.qvel[m.driver["dof"]] = .1
                for _ in range(200):
                    mujoco.mj_step(alone, data)
                    mujoco.mj_step(m.model, m.data)
                np.testing.assert_array_equal(data.qpos, m.data.qpos)
                self.assertTrue(m.robot.portable)
                self.assertEqual(m.robot.losses, [])

    def test_live_and_batch_share_the_model(self):
        self.example("gears")
        engine = live_physics.LivePhysicsEngine(self.project)
        self.addCleanup(engine.close)
        self.assertEqual(engine.sim.robot.xml, physics.build_mechanism(engine.scene, friction=.6).robot.xml)

    def test_hinged_links_start_at_their_pivot(self):
        m = physics.build_mechanism(self.example("gears"))
        for link in m.links:
            bid, origin = m.frames[link["id"]]
            np.testing.assert_allclose(origin, link["motion"]["pivot"])
            np.testing.assert_allclose(m.model.body_pos[bid] * 1000, origin + [0, 0, m.z_shift_mm])
            np.testing.assert_allclose(robot.part_pose(m.data, m.frames[link["id"]])["origin"], [0, 0, m.z_shift_mm], atol=1e-12)

    def test_free_bodies_weigh_what_the_report_says(self):
        for key in ("slide", "gears"):
            for assembled in (True, False):
                with self.subTest(key, assembled=assembled):
                    scene = self.example(key)
                    free = physics._build_free(scene, friction=.6, assembled=assembled, height_mm=1)
                    grams = sum(Body.of(p).mass for p in scene["parts"] if p["process"] != "reference")
                    self.assertAlmostEqual(free.model.body_mass.sum() * 1000 / grams, 1, places=9)
                    for pid, frame in free.bodies.items():
                        np.testing.assert_allclose(robot.part_pose(free.data, frame)["origin"], [0, 0, free.z_shift_mm],
                                                   atol=1e-9, err_msg=pid)

    def test_sub_millimetre_parts_still_run(self):
        for size, runs in ((.52, True), (.45, False)):
            mesh = trimesh.creation.box((size, .75 * size, .5 * size))
            scene = dict(parts=[dict(id="chip", process="print", density=1.24, mesh=mesh, motion={})], driver=None)
            build = lambda: physics._build_free(scene, friction=.6, assembled=False, height_mm=1)
            if runs:
                self.assertEqual(build().model.nv, 6)
            else:
                with self.assertRaisesRegex(ValueError, "Part chip .* too little mass or inertia.*--scale 1000"):
                    build()

    def test_a_track_runs_but_is_not_portable(self):
        m = physics.build_mechanism(self.example("yoke"))
        self.assertFalse(m.robot.portable)
        loss, = m.robot.losses
        self.assertEqual((loss["format"], loss["item"]), ("mjcf", "j_bar_x"))
        with self.assertRaisesRegex(ValueError, "j_bar_x follows j_cam_rot along a table"):
            robot.export_urdf(m.robot)
        contract = robot.build_contract(m.robot)
        self.assertFalse(contract["portable"])
        self.assertIn(loss, contract["losses"])

    def test_a_gear_train_exports(self):
        m = physics.build_mechanism(self.example("gears"))
        urdf = robot.export_urdf(m.robot)
        found = robot.verify_mjcf_urdf_parity(m.robot.xml, urdf, m.robot.assets, samples=20)
        self.assertTrue(found["ok"], found)
        mimic = ET.fromstring(urdf).find("./joint[@name='j_output_rot']/mimic")
        self.assertEqual((mimic.get("joint"), float(mimic.get("multiplier"))), ("j_input_rot", -.5))

    def test_a_part_may_be_called_world(self):
        scene = self.scene("""
import cadquery as cq
def build(d):
    d.title = "Names"
    d.part("base", cq.Workplane("XY").box(30, 30, 4))
    d.part("world", cq.Workplane("XY", origin=(5, 0, 6)).box(10, 8, 4))
    d.drive("Turn", 360, seconds=2, loop=True)
    d.move("world", pivot=(5, 0, 0), degrees=360)
""")
        for free_base in (False, True):
            m = physics.build_mechanism(scene, free_base=free_base)
            self.assertTrue(m.frames["world"][0])
            self.assertEqual(bool(m.frames["base"][0]), free_base)


class Humanoid(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = humanoid().compile()
        cls.model, cls.data = load(cls.robot)

    def setUp(self):
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)

    def test_parts_start_where_the_cad_has_them(self):
        self.assertEqual((self.model.nv, self.model.nu), (6 + 21, 3 * 21))
        self.assertEqual(self.robot.warnings, [])
        self.assertEqual(self.robot.losses, [])
        self.assertAlmostEqual(self.model.body_mass.sum(), 47.2)
        frames, worst = self.robot.frames(self.model), 0.
        self.assertEqual(set(frames), set(self.robot.graph.parts))
        for frame in frames.values():
            pose = robot.part_pose(self.data, frame)
            worst = max(worst, np.abs(pose["origin"]).max(), np.abs(np.subtract(pose["quat"], (1, 0, 0, 0))).max())
        print(f"humanoid rest pose error={worst:.2e} mm")
        self.assertLess(worst, 1e-6)

    def test_urdf_moves_and_weighs_the_same(self):
        found = robot.verify_mjcf_urdf_parity(self.robot.xml, robot.export_urdf(self.robot), self.robot.assets)
        print(f"humanoid MJCF/URDF: {found}")
        self.assertEqual((found["samples"], found["joints"], found["links"]), (200, 21, 22))
        self.assertAlmostEqual(found["massKg"], 47.2)
        self.assertLess(found["maxFkDeltaM"], 1e-9)
        self.assertLess(found["maxMassMatrixDelta"], 1e-12)
        self.assertLess(found["massDeltaKg"], 1e-12)
        self.assertTrue(found["ok"])

    def test_parity_notices_a_wrong_urdf(self):
        urdf = ET.fromstring(robot.export_urdf(self.robot))
        urdf.find("./joint[@name='knee_l']/axis").set("xyz", "0 -1 0")
        self.assertFalse(robot.verify_mjcf_urdf_parity(self.robot.xml, ET.tostring(urdf, encoding="unicode"),
                                                       self.robot.assets, samples=3)["ok"])

    def stand(self, pose, push=0.):
        """Hold a pose for ten seconds. Returns the largest tilt of the torso and the final speed."""
        key = self.model.key(pose).id
        mujoco.mj_resetDataKeyframe(self.model, self.data, key)
        self.assertEqual(self.data.ctrl.shape, (63,))
        torso, tilt = self.model.body("b_torso").id, 0.
        for step in range(round(10 / self.model.opt.timestep)):
            self.data.xfrc_applied[torso, 0] = push if 1000 <= step < 1100 else 0
            mujoco.mj_step(self.model, self.data)
            tilt = max(tilt, physics._quat_tilt_deg(self.data.xquat[torso]))
        return tilt, float(np.abs(self.data.qvel).max())

    def test_stands_and_recovers_from_a_push(self):
        for pose, push in (("stand", 0), ("stand", 30), ("crouch", 0)):
            with self.subTest(pose, push=push):
                tilt, speed = self.stand(pose, push)
                print(f"humanoid {pose}, push {push} N: largest tilt={tilt:.2f} deg, final speed={speed:.1e}")
                self.assertLess(tilt, 15)
                self.assertLess(speed, .05)
                self.assertGreater(self.data.body("b_torso").xpos[2], .9)
                self.assertEqual(self.data.warning.number.sum(), 0)

    def test_a_crouch_keeps_its_feet_on_the_ground(self):
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("crouch").id)
        mujoco.mj_forward(self.model, self.data)
        low = min(self.data.geom_xpos[g][2] - abs(self.data.geom_xmat[g].reshape(3, 3)[2]) @ self.model.geom_size[g]
                  for g in (self.model.geom("g_foot_l").id, self.model.geom("g_foot_r").id))
        self.assertAlmostEqual(low, 0, delta=1e-5)
        self.assertLess(self.data.body("b_pelvis").xpos[2], .85)

    def test_only_joined_links_pass_through_each_other(self):
        excluded = {frozenset((e.get("body1"), e.get("body2"))) for e in self.robot.tree.find("contact")}
        self.assertEqual(len(excluded), 21)
        self.assertIn(frozenset(("b_thigh_l", "b_shin_l")), excluded)
        self.assertNotIn(frozenset(("b_thigh_l", "b_thigh_r")), excluded)
        self.assertEqual(self.robot.excluded, [])
        for side, turn in (("l", -20), ("r", 20)):
            self.data.joint(f"hip_roll_{side}").qpos = math.radians(turn)
        mujoco.mj_forward(self.model, self.data)
        touching = {frozenset(self.model.geom(int(g)).name for g in c.geom) for c in self.data.contact}
        self.assertIn(frozenset(("g_thigh_l", "g_thigh_r")), touching)

    def test_contract(self):
        contract = robot.build_contract(self.robot)
        json.dumps(contract, allow_nan=False)
        self.assertEqual(contract["format"], "t3build-robot-v1")
        self.assertEqual(len(contract["ports"]["motors"]), 21)
        self.assertEqual(contract["ports"]["motors"][3]["name"], "hip_yaw_l")
        self.assertEqual(contract["ports"]["motors"][3]["limits"], [-45, 45])
        self.assertEqual(contract["ports"]["sensors"][0]["name"], "imu")
        self.assertEqual(set(contract["poses"]), {"stand", "crouch"})
        self.assertTrue(contract["portable"])
        self.assertEqual({x["format"] for x in contract["losses"]}, {"urdf"})
        self.assertIn(dict(format="urdf", item="knee_l", reason="URDF has no armature."), contract["losses"])
        self.assertAlmostEqual(contract["ports"]["motors"][0]["rotorInertia"], .02 * 60 / (190 * math.tau / 60))
        self.assertIs(contract["ports"]["motors"][0]["rotorInertiaEstimated"], True)
        self.assertEqual({self.model.actuator(i).name for i in range(self.model.nu // 3)},
                         {m["name"] for m in contract["ports"]["motors"]})
        heavier = humanoid()
        heavier.parts["head"] = robot.Part("head", heavier.parts["head"].mesh, mass_g=2100)
        changed = robot.build_contract(heavier.compile())
        self.assertNotEqual(changed["bodyHash"], contract["bodyHash"])
        self.assertEqual(changed["interfaceHash"], contract["interfaceHash"])
        self.assertEqual(robot.build_contract(humanoid().compile()), contract)
        reordered = humanoid()
        names = list(reordered.joints)
        reordered.joints = {name: reordered.joints[name] for name in [*names[1:], names[0]]}
        self.assertNotEqual(robot.build_contract(reordered.compile())["interfaceHash"], contract["interfaceHash"])


class ClosedLoops(unittest.TestCase):
    def test_four_hinges_close_by_themselves(self):
        compiled = four_bar().compile()
        cut, = compiled.layout.cut
        self.assertEqual(cut.joints[0].name, "rocker")
        self.assertEqual([e.tag for e in compiled.tree.find("equality")], ["connect", "connect"])
        model, data = load(compiled)
        a, b, c, d = (np.array(p, float) for p in PINS.values())
        lengths = [np.linalg.norm(p - q) for p, q in ((b, a), (c, b), (c, d))]
        worst, swing = 0., []
        for step in range(8000):
            data.ctrl[1] = min(5., 20 * data.time)
            mujoco.mj_step(model, data)
            if step % 5:
                continue
            crank = float(data.joint("crank").qpos[0])
            # Where theory puts the tip: on two circles, on the side of the assembled pose.
            hip = 40 * np.array([math.sin(crank), 0, math.cos(crank)])
            span = d - hip
            r = np.linalg.norm(span)
            along = (lengths[1]**2 - lengths[2]**2 + r * r) / (2 * r)
            up = math.sqrt(lengths[1]**2 - along**2)
            tip = hip + along * span / r + up * np.array([-span[2], 0, span[0]]) / r
            points = pins(compiled, model, data, ("link_1", b), ("link_2", b), ("link_2", c), ("link_3", c), ("link_3", d))
            for seen, wanted in zip(points, (hip, hip, tip, tip, d)):
                worst = max(worst, float(np.linalg.norm(seen - wanted)))
            swing.append(crank)
        print(f"four-bar error={worst:.5f} mm over {swing[-1] / math.tau:.1f} turns")
        self.assertGreater(swing[-1], 3 * math.tau)
        self.assertLess(worst, .05)

    def test_a_motor_is_never_cut(self):
        # Whatever the order, a passive joint gives way.
        for motor in ("crank", "knee", "tip", "rocker"):
            cut, = four_bar(motors=(motor,)).compile().layout.cut
            self.assertNotEqual(cut.joints[0].name, motor)
        cut, = four_bar(motors=("crank", "tip", "rocker")).compile().layout.cut
        self.assertEqual(cut.joints[0].name, "knee")
        with self.assertRaisesRegex(ValueError, "rocker has a motor, but it closes a loop.*crank, knee, tip.*passive hinge"):
            four_bar(motors=("crank", "knee", "tip", "rocker")).compile()

    def test_limits_choose_the_tree_and_lost_ones_are_reported(self):
        limits = dict(limits=(-80, 80))
        cut, = four_bar(rocker=limits).compile().layout.cut
        self.assertEqual(cut.joints[0].name, "tip")
        compiled = four_bar(knee=limits, tip=limits, rocker=limits).compile()
        self.assertIn("rocker closes a loop", compiled.warnings[0])
        self.assertEqual(compiled.losses[0]["item"], "rocker")
        self.assertTrue(any("closes a loop and is left out" in x["reason"] for x in robot.urdf_losses(compiled)))

    def test_a_pose_closes_the_loop(self):
        g = four_bar()
        g.pose("up", crank=60)
        g.pose("back", rocker=-10)  # the joint that the tree leaves out
        compiled = g.compile()
        model, data = load(compiled)
        for name, joint, turn in (("up", "link_1", 60), ("back", "link_3", -10)):
            mujoco.mj_resetDataKeyframe(model, data, model.key(name).id)
            mujoco.mj_forward(model, data)
            self.assertLess(np.abs(data.efc_pos[:data.ne]).max(), 1e-5)
            quat = data.xquat[compiled.frames(model)[joint][0]]
            self.assertAlmostEqual(math.degrees(2 * math.atan2(quat[2], quat[0])), turn, places=3)
        g.pose("torn", crank=60, knee=100)
        with self.assertRaisesRegex(ValueError, "Pose torn would pull a closed loop apart"):
            g.compile()

    def test_slider_crank(self):
        g = AssemblyGraph(option=dict(gravity="0 0 0"))
        a, b, c = (0, 0, 0), (0, 0, 20), (60, 0, 0)
        g.part("rail", box((60, -12, 0), (140, 6, 8)))
        g.part("crank", bar(a, b, 0))
        g.part("rod", bar(b, c, 10))
        g.part("piston", box((66, 0, 0), (12, 8, 8)))
        g.joint("turn", "rail", "crank", axis="y", at=a, motor=dict(volts=6, stall_nm=1, rpm=95, kp=0, kd=.2))
        g.joint("big_end", "crank", "rod", axis="y", at=b)
        g.joint("small_end", "rod", "piston", axis="y", at=c, limits=(-60, 60))
        g.joint("stroke", "rail", "piston", "slide", axis="x")
        compiled = g.compile()
        self.assertEqual(compiled.layout.cut[0].joints[0].name, "big_end")
        model, data = load(compiled)
        worst = 0.
        for _ in range(1500):
            data.ctrl[1] = min(5., 20 * data.time)
            mujoco.mj_step(model, data)
            t = float(data.joint("turn").qpos[0])
            expected = 20 * math.sin(t) + math.sqrt(60**2 + 20**2 - (20 * math.cos(t))**2) - 60
            worst = max(worst, abs(float(data.joint("stroke").qpos[0]) * 1000 - expected))
        self.assertGreater(t, math.tau)
        self.assertLess(worst, .05)


class Mistakes(unittest.TestCase):
    def arm(self, **battery):
        g = AssemblyGraph()
        g.part("base", box((0, 0, 5), (60, 60, 10)))
        g.part("arm", box((40, 0, 30), (100, 10, 10)))
        g.part("battery", box((40, 0, 47), (30, 10, 20)), **battery)
        g.base("base")
        g.joint("turn", "base", "arm", at=(0, 0, 20), axis="z")
        return g

    def test_a_floating_part_names_its_neighbour(self):
        g = self.arm()
        with self.assertRaises(ValueError) as caught:
            g.compile()
        self.assertEqual(str(caught.exception), 'battery is not connected to the base and would float. The nearest connected '
                                                'part is arm, 2 mm away. Add d.fix("battery", "arm").')
        g.fix("battery", "arm")
        self.assertEqual(g.compile().layout.of["battery"].name, "b_arm")

    def test_a_floating_group_is_one_problem(self):
        g = self.arm()
        g.part("lid", box((40, 0, 62), (30, 10, 10)))
        g.joint("flip", "battery", "lid", at=(25, 0, 57), axis="y")
        with self.assertRaises(ValueError) as caught:
            g.compile()
        self.assertEqual(str(caught.exception).count("\n"), 0)
        self.assertIn('battery, lid are not connected', str(caught.exception))
        self.assertIn('d.fix("battery", "arm")', str(caught.exception))

    def test_distance_uses_the_real_surface(self):
        """A ring around a post is closer to a plate than its bounding box to the post suggests."""
        g = AssemblyGraph()
        ring = trimesh.creation.annulus(r_min=30, r_max=32, height=4)
        g.part("ring", ring)
        g.part("post", trimesh.creation.cylinder(radius=5, height=4))
        plate = box((0, 0, 7), (100, 100, 4))
        g.part("plate", plate)
        g.fix("ring", "plate")
        with self.assertRaisesRegex(ValueError, r'nearest connected part is plate, 3 mm away. Add d.fix\("post", "plate"\)'):
            g.compile()

    def test_an_unweighed_part_asks_for_its_mass(self):
        g = self.arm(weighed=False)
        g.fix("battery", "arm")
        with self.assertRaisesRegex(ValueError, r'battery is a bought part of unknown weight.*mass=<grams> to d.part\("battery"'):
            g.compile()
        g = self.arm(weighed=False, mass=50)
        g.fix("battery", "arm")
        self.assertAlmostEqual(g.compile().layout.of["battery"].inertial[0], .05 + 100 * 10 * 10 * 1.24e-6)
        # What stands still may weigh anything.
        g = self.arm(weighed=False)
        g.fix("battery", "base")
        g.compile()

    def test_messages(self):
        g = self.arm()
        for call, text in (
                (lambda: g.fix("batery", "arm"), "Did you mean 'battery'"),
                (lambda: g.joint("turn", "base", "battery", at=(0, 0, 0)), "Duplicate joint turn"),
                (lambda: g.joint("j", "base", "battery", at=(0, 0, 0), axis=(0, 0, 0)), "axis must not be zero"),
                (lambda: g.joint("j", "base", "battery", at=(0, 0, 0), axis="up"), "axis must be one of"),
                (lambda: g.joint("j", "base", "battery", at=(0, 0, 0), limits=(10, 20)), "include 0"),
                (lambda: g.joint("j", "base", "battery", at=(0, 0, 0), motor=dict(volts=5)), "stall_nm and rpm"),
                (lambda: g.joint("j", "base", "battery", "slide", motor=dict(volts=5, stall_nm=1, rpm=2)), "stall_n and mm_s"),
                (lambda: g.part("x", box((0, 0, 0), (1, 1, 1)), collide="exact"), "collide must be one of"),
                (lambda: g.part("x", box((0, 0, 0), (1, 1, 1)), mass=0), "mass must be positive"),
                (lambda: g.couple("turn", "nothing", ratio=2), "Unknown hinge or slide 'nothing'"),
                (lambda: g.pose("p", nothing=2), "unknown hinge or slide 'nothing'")):
            with self.subTest(text), self.assertRaisesRegex(ValueError, text):
                call()
        self.assertEqual(list(g.joints), ["turn"])
        g.fix("battery", "arm")
        g.fix("arm", "base")
        with self.assertRaisesRegex(ValueError, "turn connects base and arm, which are fixed to each other"):
            g.compile()

    def test_a_real_overlap_is_an_error_and_a_hull_overlap_is_not(self):
        def cup(center, key="ball"):
            g = AssemblyGraph()
            outer = trimesh.creation.annulus(r_min=20, r_max=24, height=20)
            g.part("cup", outer)
            g.part("arm", box((60, 0, 0), (10, 10, 10)))
            g.part(key, box(center, (10, 10, 10)))
            g.base("cup")
            g.joint("a", "cup", "arm", at=(60, 0, 0))
            g.joint("b", "arm", key, at=center)
            return g

        compiled = cup((0, 0, 0)).compile()
        excluded, = compiled.excluded
        self.assertEqual(excluded["pair"], "ball <-> cup")
        self.assertIn("Only their collision shapes overlap", excluded["reason"])
        model, data = load(compiled)
        mujoco.mj_forward(model, data)
        self.assertEqual(data.ncon, 0)
        with self.assertRaisesRegex(Interference, "ball × cup"):
            cup((22, 0, 0)).compile()


class Compiler(unittest.TestCase):
    def chain(self, root):
        """Three links whose joints are declared against the direction in which they are walked."""
        g = AssemblyGraph(option=dict(gravity="0 0 0"))
        g.part("a", box((0, 0, 0), (20, 6, 6)))
        g.part("b", box((40, 0, 0), (40, 6, 6)))
        g.part("c", box((90, 0, 0), (40, 6, 6)))
        g.base(root)
        g.joint("ab", "a", "b", axis="z", at=(15, 0, 0), limits=(-20, 100))
        g.joint("bc", "b", "c", "slide", axis="x", limits=(-2, 30), armature=.02)
        return g

    def test_the_base_does_not_change_what_an_angle_means(self):
        relative = []
        for root in ("a", "b", "c"):
            compiled = self.chain(root).compile()
            model, data = load(compiled)
            data.joint("ab").qpos, data.joint("bc").qpos = math.radians(70), .012
            mujoco.mj_kinematics(model, data)
            frames = compiled.frames(model)
            mats = []
            for key in "abc":
                pose = robot.part_pose(data, frames[key])
                mat = trimesh.transformations.quaternion_matrix(pose["quat"])
                mat[:3, 3] = pose["origin"]
                mats.append(mat)
            relative.append([np.linalg.inv(mats[0]) @ mats[1], np.linalg.inv(mats[1]) @ mats[2]])
            np.testing.assert_allclose(model.joint("ab").range, np.radians([-20, 100]))
            self.assertTrue(robot.verify_mjcf_urdf_parity(compiled.xml, robot.export_urdf(compiled), compiled.assets,
                                                          samples=10)["ok"])
        for other in relative[1:]:
            np.testing.assert_allclose(other, relative[0], atol=1e-9)
        np.testing.assert_allclose(relative[0][1][:3, 3], [12, 0, 0], atol=1e-9)
        np.testing.assert_allclose(relative[0][0][:2, 0], [math.cos(math.radians(70)), math.sin(math.radians(70))])

    def test_a_rotor_of_zero_is_not_an_unknown_rotor(self):
        """A reaction wheel is its own rotor, so an estimate on top of it would be inertia that does not exist."""
        motor = dict(volts=12, stall_nm=.1, rpm=3000)
        estimate = .02 * .1 / (3000 * math.tau / 60)
        for given, rotor, estimated in ((None, estimate, True), (0, 0, False), (0., 0, False), (1e-5, 1e-5, False)):
            with self.subTest(armature=given):
                g = AssemblyGraph()
                g.part("bus", box((0, 0, 0), (100, 100, 100)))
                g.part("wheel", box((0, 0, 60), (40, 40, 10)), density=8)
                g.base("bus")
                joint = g.joint("spin", "bus", "wheel", axis="z", motor=motor, armature=given)
                self.assertAlmostEqual(joint.armature, rotor, 12)
                self.assertIs(joint.motor["estimated"], estimated)
                model, _ = load(g.compile())
                self.assertAlmostEqual(model.dof_armature[model.joint("spin").dofadr[0]], rotor, 12)
        self.assertEqual(joint_spec("free")["armature"], 0)  # without a motor there is no rotor to estimate
        with self.assertRaisesRegex(ValueError, "armature"):
            joint_spec("spin", motor=motor, armature=-1)

    def test_fixed_parts_weigh_as_one(self):
        """Fused parts have the mass, centre and inertia of the single solid."""
        g = AssemblyGraph()
        for key, x in (("a", 5), ("b", 15), ("c", 25)):
            g.part(key, box((x, 7, 3), (10, 14, 6)))
        g.base("b", free=True)
        g.fix("a", "b")
        g.fix("c", "a")
        compiled = g.compile()
        link, = [link for link in compiled.layout.links if link.parts]
        self.assertEqual(link.parts, ["a", "b", "c"])
        for seen, wanted in zip(link.inertial, weight(box((15, 7, 3), (30, 14, 6)))):
            np.testing.assert_allclose(seen, wanted, rtol=1e-12, atol=1e-15)
        model, _ = load(compiled)
        self.assertAlmostEqual(model.body_mass[1], link.inertial[0], places=15)
        np.testing.assert_allclose(np.sort(model.body_inertia[1]), np.sort(np.linalg.eigvalsh(link.inertial[2])) * 1e-6, rtol=1e-10)

    def test_mesh_inertial_of_inverted_and_open_meshes(self):
        solid = box((3, 4, 5), (10, 20, 30))
        expected = weight(solid)
        inverted = solid.copy()
        inverted.invert()
        opened = solid.copy()
        opened.update_faces(np.arange(len(opened.faces)) > 0)
        for mesh, close in ((inverted, 1e-12), (opened, .3)):
            for seen, wanted in zip(weight(mesh), expected):
                np.testing.assert_allclose(seen, wanted, rtol=close, atol=1e-6 + 3 * (close > .1))
        self.assertAlmostEqual(weight(solid, mass_g=50)[0], .05)

    def test_coupled_joints_follow(self):
        g = self.chain("a")
        g.joints["bc"].motor = None
        g.couple("bc", "ab", ratio=.2)  # 0.2 mm per degree
        g.pose("bent", ab=50)
        compiled = g.compile()
        self.assertEqual(len(compiled.tree.find("contact")), 2)
        model, data = load(compiled)
        mujoco.mj_resetDataKeyframe(model, data, 0)
        self.assertAlmostEqual(float(data.joint("bc").qpos[0]), .010)
        data.qfrc_applied[model.joint("ab").dofadr[0]] = 1e-4
        for _ in range(200):
            mujoco.mj_step(model, data)
        ab, bc = float(data.joint("ab").qpos[0]), float(data.joint("bc").qpos[0])
        self.assertGreater(math.degrees(ab), 51)
        self.assertAlmostEqual(bc * 1000 / math.degrees(ab), .2, places=3)
        g.poses["odd"] = dict(bc=5)
        with self.assertRaisesRegex(ValueError, "bc follows ab. Set ab instead"):
            g.compile()

    def test_collision_shapes(self):
        g = AssemblyGraph(floor={}, shift=(0, 0, 50))
        kinds = dict(hull=mujoco.mjtGeom.mjGEOM_MESH, sdf=mujoco.mjtGeom.mjGEOM_SDF, box=mujoco.mjtGeom.mjGEOM_BOX,
                     capsule=mujoco.mjtGeom.mjGEOM_CAPSULE, none=mujoco.mjtGeom.mjGEOM_MESH)
        for i, shape in enumerate(kinds):
            g.part(shape, box((40 * i, 0, 5), (10, 20, 10)), collide=shape)
            g.base(shape, free=True)
        compiled = g.compile()
        model, data = load(compiled)
        mujoco.mj_forward(model, data)
        self.assertEqual(model.opt.timestep, .0005)
        for i, (shape, kind) in enumerate(kinds.items()):
            geom = model.geom("g_" + shape)
            self.assertEqual(geom.type[0], kind)
            self.assertEqual(geom.contype[0], shape != "none")
            np.testing.assert_allclose(data.geom("g_" + shape).xpos, [.04 * i, 0, .055], atol=1e-9)
        self.assertEqual(compiled.shapes, {shape: shape for shape in kinds})
        with self.assertRaisesRegex(ValueError, "several separate bodies"):
            robot.export_urdf(compiled)

    def test_a_ball_joint(self):
        g = AssemblyGraph(option=dict(gravity="0 0 0"))
        g.part("socket", box((0, 0, 0), (10, 10, 10)))
        g.part("stick", box((0, 0, 30), (4, 4, 40)))
        g.joint("ball", "socket", "stick", "ball", at=(0, 0, 8))
        compiled = g.compile()
        model, data = load(compiled)
        self.assertEqual((model.nq, model.nv), (4, 3))
        quat = np.array([.5, .5, .5, .5])
        data.qpos[:] = quat
        mujoco.mj_kinematics(model, data)
        # The ball stays in its socket, and the stick, which stood along z, now lies along x.
        centre, end = pins(compiled, model, data, ("stick", (0, 0, 8)), ("stick", (0, 0, 28)))
        np.testing.assert_allclose(centre, (0, 0, 8), atol=1e-9)
        np.testing.assert_allclose(end, (20, 0, 8), atol=1e-9)
        with self.assertRaisesRegex(ValueError, "URDF joints have one axis"):
            robot.export_urdf(compiled)

    def test_the_first_part_stands_still_without_a_base(self):
        g = AssemblyGraph()
        g.part("bench", box((0, 0, 0), (50, 50, 10)))
        g.part("arm", box((0, 0, 20), (40, 6, 6)))
        g.joint("turn", "bench", "arm", at=(0, 0, 10))
        model, _ = load(g.compile())
        self.assertEqual(model.nv, 1)
        g.bases.append(("bench", None))
        self.assertEqual(load(g.compile())[0].nv, 7)
        g.fix("arm", robot.GROUND)
        with self.assertRaisesRegex(ValueError, "bench cannot be a free base"):
            g.compile()


if __name__ == "__main__":
    unittest.main()
