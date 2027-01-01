"""Gate B2: the foundation of 0.7. Five very different designs fit into the same four words, and nothing older has changed."""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import re
import sys
import tempfile
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
SCRIPTS = HERE.parent
sys.path[:0] = [str(SCRIPTS), str(HERE)]
from open3dbuilds import materials, physics, pipeline, robot, scene  # noqa: E402
from open3dbuilds.scene import GROUND, KINDS, Body, Relation, Scene, Site, State  # noqa: E402

V062 = HERE / "v062"
EXAMPLES = ("gears", "slide", "spindle", "rack", "yoke")


def box(*size, at=(0, 0, 0)):
    import trimesh

    mesh = trimesh.creation.box(size)
    mesh.apply_translation(at)
    return mesh


def sheet(*outline):
    """A flat cut of cloth: an open surface in the plane z = 0."""
    import trimesh

    points = np.column_stack([np.array(outline, float), np.zeros(len(outline))])
    return trimesh.Trimesh(points, [[0, i, i + 1] for i in range(1, len(outline) - 1)], process=False)


def put(at=(0, 0, 0), turn=0., axis=(0, 0, 1)):
    from trimesh.transformations import rotation_matrix

    place = rotation_matrix(math.radians(turn), axis)
    place[:3, 3] = at
    return place


def on(body, *points):
    """Points of a flat cut, where they are in the assembly."""
    points = np.column_stack([np.array(points, float), np.zeros(len(points))])
    return (points if body.place is None else points @ body.place[:3, :3].T + body.place[:3, 3]).tolist()


FIXED, FREE = {"kind": "fixed"}, {"kind": "free"}


# The five designs, each with the least that it needs -----------------------------------------------------


def plushie():
    """Two cuts of plush, sewn together and blown up by their filling."""
    cloth = sheet((-40, 0), (40, 0), (50, 60), (0, 90), (-50, 60))
    grams = cloth.area * 1e-6 * 320  # 320 g/m²
    front, back = (Body(key, cloth, put((0, 0, z)), "", grams) for key, z in (("front", 6), ("back", -6)))
    rim = [(-40, 0), (40, 0), (50, 60), (0, 90)]
    return Scene([front, back, Body("eye", box(8, 8, 3, at=(0, 60, 8)), material="ABS")], [
        Relation("seam", Site("front"), Site("back"), [list(pair) for pair in zip(on(front, *rim), on(back, *rim))]),
        Relation("load", Site("front"), value={"pressure": 2e-4}), Relation("load", Site("back"), value={"pressure": 2e-4}),
        Relation("joint", Site("eye"), Site("front", near=((0, 60, 6), 6)), FIXED),
    ], [State(name="filled", place={"front": dict(origin=[0., 0., 20.], quat=[1., 0., 0., 0.])})])


def garment():
    """A skirt of two equal panels around a body that does not move."""
    panel = sheet((-120, 0), (120, 0), (180, 400), (-180, 400))
    grams = panel.area * 1e-6 * 260  # twill
    front, back = Body("front", panel, put((0, 90, 0), 90, (1, 0, 0)), "", grams), Body("back", panel, put((0, -90, 0), 90, (1, 0, 0)), "", grams)
    sides = [[*on(front, a), *on(back, a)] for a in ((-120, 0), (-180, 400), (120, 0), (180, 400))]
    return Scene([front, back, Body("person", box(200, 150, 800, at=(0, 0, 200)), mass=6e4)], [
        Relation("joint", Site("person"), value=FIXED), Relation("seam", Site("front"), Site("back"), sides),
        Relation("contact", Site("front"), Site("person")), Relation("contact", Site("back"), Site("person")),
    ], [State(name="worn"), State(t=.5, name="stride", place={"person": dict(origin=[0., 20., 0.], quat=[1., 0., 0., 0.])})])


def arcade():
    """A cabinet whose screen says how it sits, with a stick on a spring and a button that closes a net of the board."""
    return Scene([Body("cabinet", box(300, 250, 400, at=(0, 0, 200)), material="Birch plywood"),
                  Body("screen", box(220, 4, 140, at=(0, -120, 320)), material="Glass"),
                  Body("stick", box(10, 10, 60, at=(-80, -100, 230)), material="Steel"),
                  Body("button", box(24, 24, 10, at=(60, -100, 205)), material="ABS"),
                  Body("switch", box(8, 8, 6, at=(60, -100, 190)), mass=2)], [
        Relation("joint", Site("cabinet"), value=FREE),
        Relation("joint", Site("screen", (0, -118, 250), (1, 0, 0), net="LCD_CS"), Site("cabinet", (0, -118, 250), (1, 0, 0)),
                 {"kind": "hinge", "name": "screen_tilt", "limits": [0, 58], "frictionloss": .3}),
        Relation("joint", Site("stick", (-80, -100, 200), (0, 1, 0)), Site("cabinet", (-80, -100, 200), (0, 1, 0)),
                 {"kind": "hinge", "name": "stick_x", "limits": [-10, 10], "stiffness": .2, "springref": 0.}),
        Relation("contact", Site("button", (60, -100, 200), (0, 0, -1)), Site("switch", touch="button", net="BTN_A")),
        Relation("contact", Site("screen", (0, -122, 320), (0, -1, 0), (1, 0, 0)), Site("cabinet")),
    ], [State(name="stand"), State(name="service", q={"screen_tilt": 45.}), State(name="left", q={"stick_x": -8.})])


def stellarator():
    """Eighteen turned copies of one coil in a ring that carries their magnetic force."""
    coil = box(12, 40, 60)
    coils = [Body(f"coil_{i:02d}", coil, put((200 * math.cos(a), 200 * math.sin(a), 0), math.degrees(a)), "Copper")
             for i, a in enumerate(np.linspace(0, math.tau, 18, endpoint=False))]
    return Scene([Body("ring", box(460, 460, 10, at=(0, 0, -35)), material="PLA"), *coils], [
        *(Relation("joint", Site(c.id), Site("ring"), FIXED) for c in coils),
        Relation("joint", Site("ring", normal=(0, 0, -1)), value=FIXED, study=1),
        *(Relation("load", Site("ring", near=(tuple(c.place[:3, 3] - (0, 0, 30)), 15)), value=[*(40 * c.place[:3, 0]), 0][:3], study=1)
          for c in coils),
        Relation("load", Site("ring", touch="coil_00"), value=[0, 0, -5], study=2),
    ])


CUBESAT = '''
import cadquery as cq

def build(d):
    d.title, d.lang = "CubeSat", "en"
    d.world(gravity=(0, 0, 0))
    d.part("frame", cq.Workplane().box(100, 100, 100), material="Aluminum 6061", mass=900)
    d.part("wheel", cq.Workplane(origin=(0, 0, 56)).circle(20).extrude(8), process="buy", mass=79)
    d.base("frame", free=True)
    d.joint("spin", "frame", "wheel", at=(0, 0, 60), motor=dict(volts=5, kt=.0057, r=14, rotor=0, i_cont=.2))
    panel = cq.Workplane().box(2, 98, 98)
    for i, (x, y, side) in enumerate(((51.5, 0, 0), (0, 51.5, 90), (-51.5, 0, 180), (0, -51.5, 270))):
        d.part(f"panel_{i}", panel, place=cq.Location((x, y, 0), (0, 0, 1), side), material="FR4")
        axis = ((0, 1, 0), (-1, 0, 0), (0, -1, 0), (1, 0, 0))[i]
        d.joint(f"hinge_{i}", "frame", f"panel_{i}", axis=axis, at=(x, y, -49), limits=(0, 90), damping=6e-4,
                stiffness=4e-4, springref=120)
    d.pose("stand")
    d.pose("deployed", **{f"hinge_{i}": 90 for i in range(4)})
    d.sensor("gyro", "frame")
'''


class Project(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(prefix="o3d_b2_")
        self.addCleanup(folder.cleanup)
        self.project = Path(folder.name).resolve()

    def write(self, text):
        (self.project / "design.py").write_text(text, encoding="utf-8")

    def build(self, text):
        self.write(text)
        return pipeline.build(self.project)


class FiveDesigns(Project):
    def same(self, found, wanted):
        self.assertEqual(json.dumps(found.data()), json.dumps(wanted.data()))
        self.assertEqual((found.relations, found.states), (wanted.relations, wanted.states))
        self.assertEqual([b.id for b in found.bodies], [b.id for b in wanted.bodies])
        for a, b in zip(found.bodies, wanted.bodies):
            self.assertEqual((a.material, a.place is None), (b.material, b.place is None), a.id)
            self.assertAlmostEqual(a.mass, b.mass, msg=a.id)
            np.testing.assert_allclose(a.shape.vertices, b.shape.vertices, atol=1e-4)
            np.testing.assert_array_equal(a.rest.faces, b.rest.faces)
            np.testing.assert_allclose(a.com, b.com, atol=1e-4)

    def test_drawn_by_hand(self):
        seen = set()
        for make in (plushie, garment, arcade, stellarator):
            with self.subTest(make.__name__):
                files = self.project / make.__name__
                files.mkdir()
                made = make()
                made.save(files)
                self.same(Scene.read(files), made)
                seen |= {r.kind for r in made.relations}
        self.assertEqual((seen, len(KINDS)), (set(KINDS), 4))

    def test_cubesat_by_design(self):
        self.build(CUBESAT)
        found = Scene.read(self.project / "versions/v001/files")
        self.assertLessEqual({r.kind for r in found.relations}, set(KINDS))
        self.assertEqual((found.gravity, [s.name for s in found.states], [s["name"] for s in found.sensors]),
                         ((0, 0, 0), ["stand", "deployed"], ["gyro"]))
        self.assertEqual([r.value["kind"] for r in found.relations], ["free"] + ["hinge"] * 5)
        found.save(self.project)
        self.same(Scene.read(self.project), found)
        # The published version and the source say the same about the robot.
        built = physics.load_scene(self.project)
        (self.project / "versions").rename(self.project / "elsewhere")
        self.assertEqual(physics.load_scene(self.project)["robot"], built["robot"])

    def test_no_fifth_kind(self):
        for kind in ("fix", "couple", "weld"):
            with self.subTest(kind), self.assertRaisesRegex(ValueError, "must be one of joint, seam, load, contact"):
                Relation(kind, Site("a"))

    def test_a_shared_shape_is_stored_once(self):
        whole = stellarator()
        whole.save(self.project)
        with np.load(self.project / scene.GEOMETRY) as data:
            self.assertEqual(sorted(k for k in data.files if k.endswith(".faces")), ["coil_00.faces", "ring.faces"])
            self.assertEqual(sum(k.endswith(".rest") for k in data.files), 17)
            # A body that stands where it was made has no more arrays than before.
            self.assertEqual([k for k in data.files if k.startswith("ring")], ["ring.vertices", "ring.faces"])

    def test_a_place_moves_like_the_cad_kernel(self):
        shape = 'cq.Workplane().box(30, 10, 4).faces(">Z").workplane().center(8, 0).hole(3)'
        placed = self.build(f'''
import cadquery as cq
def build(d):
    shape = {shape}
    for i in range(3):
        d.part(f"p{{i}}", shape, place=cq.Location((40 * i, 5, 0), (0, 0, 1), 30 * i), density=2)
''')
        with np.load(self.project / "versions/v001/files" / scene.GEOMETRY) as data:
            self.assertEqual([k for k in data.files if k.endswith(".faces")], ["p0.faces"])
        kept = scene.read(self.project / "versions/v001/files")
        moved = self.build(f'''
import cadquery as cq
def build(d):
    for i in range(3):
        d.part(f"p{{i}}", {shape}.val().moved(cq.Location((40 * i, 5, 0), (0, 0, 1), 30 * i)), density=2)
''')
        again = scene.read(self.project / "versions/v002/files")
        for a, b in zip(placed["parts"], moved["parts"]):
            np.testing.assert_allclose(a["center"], b["center"], atol=1e-6)
            self.assertAlmostEqual(a["solidGrams"], b["solidGrams"])
            np.testing.assert_allclose(kept[a["id"]].bounds, again[a["id"]].bounds, atol=1e-3)

    def test_a_place_only_turns_and_moves(self):
        for place in (np.diag([2., 2, 2, 1]), np.diag([-1., 1, 1, 1]), np.eye(3), "left"):
            with self.subTest(str(place)[:20]), self.assertRaisesRegex(ValueError, "only turns and moves"):
                Body("a", box(1, 1, 1), place)
        self.assertIsNone(Body("a", box(1, 1, 1), np.eye(4)).place)


class Unchanged(unittest.TestCase):
    """What v0.6.2 published and what it made of it. See v062/README.md."""

    def frozen(self, name):
        return scene.load(V062 / name, version_dir=V062 / name)

    def test_models_of_published_versions(self):
        names = sorted(p.name for p in V062.iterdir() if p.is_dir())
        self.assertLess(set(EXAMPLES), set(names))
        for name in names:
            with self.subTest(name):
                made = physics.compile_robot(self.frozen(name)).xml.encode()
                self.assertEqual(made, (V062 / name / "robot.xml").read_bytes())

    # The first digits of the SHA-256 of the MJCF that v0.6.2 made of these sources. The triangles of the gears differ from
    # run to run in the eighth digit, in v0.6.2 too, so only their published version can be compared byte for byte.
    SOURCES = dict(slide="723300196bdd3f45", spindle="e4589d91a6e1f3ce", rack="5833266c7f32b278", yoke="9425194639d3ae13",
                   humanoid="2339d668bff8dcca", fourbar="d59d1f76b9babca6", arm="0a155dcdb70486f8",
                   arm_dc130_5v="8cf4ba3d0e85fccb", arm_ga370_12v="10c153a6a4525042")

    def source(self, name):
        import test_robot_e2e as e2e

        if name in EXAMPLES:
            return (SCRIPTS.parent / f"assets/examples/{name}.py").read_text("utf-8")
        text = dict(humanoid=e2e.HUMANOID, fourbar=e2e.FOUR_BAR).get(name, e2e.ARM)
        return text.replace("n20_6v", name.removeprefix("arm_")) if name.startswith("arm_") else text

    def load(self, name):
        with tempfile.TemporaryDirectory(prefix="o3d_b2_") as tmp:
            (Path(tmp) / "design.py").write_text(self.source(name), encoding="utf-8")
            return physics.load_scene(Path(tmp))

    def test_models_of_sources(self):
        for name, digest in self.SOURCES.items():
            with self.subTest(name):
                xml = physics.compile_robot(self.load(name)).xml
                self.assertEqual(hashlib.sha256(xml.encode()).hexdigest()[:16], digest)

    def test_gears_from_source(self):
        made, wanted = physics.compile_robot(self.load("gears")).xml, (V062 / "gears/robot.xml").read_text("utf-8")
        number = re.compile(r"-?\d+\.?\d*(?:e-?\d+)?")
        self.assertEqual(number.sub("#", made), number.sub("#", wanted))
        found, old = (np.array(number.findall(text), float) for text in (made, wanted))
        np.testing.assert_allclose(found, old, rtol=1e-5, atol=1e-7)

    def test_old_reports_say_the_same(self):
        for name in ("arm", "humanoid", "fourbar"):
            with self.subTest(name):
                self.assertEqual(json.loads((V062 / name / "files/report.json").read_text("utf-8"))["schema"], 1)
                old, new = self.frozen(name)["robot"], self.load(name)["robot"]
                self.assertEqual(old, new)
                self.assertEqual(robot.robot_tree_summary(self.frozen(name)), robot.robot_tree_summary(self.load(name)))


QDD = dict(volts=24, kt=.09, r=.10, gear=9, eff=1.0, i_peak=30, i_cont=10)
# 1 kg, 80 mm beside the axis of a horizontal hinge: 0.7848 N·m as long as it stays level.
LEVER = '''
import cadquery as cq

def build(d):
    d.title, d.lang = "Lever", "en"
    d.part("stand", cq.Workplane(origin=(0, 20, 0)).box(20, 20, 20))
    d.part("arm", cq.Workplane(origin=(80, 0, 0)).box(20, 10, 10), mass=1000, collide="none")
    d.base("stand")
    d.joint("lift", "stand", "arm", axis="-y", at=(0, 0, 0), damping=.02, motor={motor!r})
'''


class Motors(Project):
    def lever(self, motor):
        self.write(LEVER.format(motor=motor))
        return physics.compile_robot(physics.load_scene(self.project))

    def torque(self, made, speed=0., toward=1.):
        """What MuJoCo lets the motor give at a speed while its controller wants all it has."""
        import mujoco

        model = made.load()
        data = mujoco.MjData(model)
        data.qvel[0], data.ctrl[0] = speed, toward * 1000
        mujoco.mj_forward(model, data)
        return float(data.actuator_force[0])

    def test_qdd_stops_at_its_peak_current(self):
        made = self.lever(QDD)
        self.assertAlmostEqual(self.torque(made), 24.3, places=6)
        self.assertAlmostEqual(self.torque(self.lever({k: v for k, v in QDD.items() if k != "i_peak"})), 194.4, places=6)
        # In between it follows the data sheet: V = I·r + gear·kt·ω.
        for speed in (-20., 0., 10., 26., 28., 29.6):
            amps = (24 - 9 * .09 * speed) / .10
            self.assertAlmostEqual(self.torque(made, speed), 9 * .09 * min(amps, 30), places=6, msg=speed)
        self.assertAlmostEqual(self.torque(made, toward=-1), -24.3, places=6)
        coil = robot.build_contract(made)["ports"]["motors"][0]["coil"]
        self.assertEqual({k: round(v, 9) for k, v in coil.items()}, dict(forcePerA=.81, ohm=.1, eff=1, iPeak=30, iCont=10))

    def test_losses_in_the_gears_cost_torque_and_no_speed(self):
        made = self.lever(dict(volts=12, kt=.02, r=2, gear=50, eff=.7))
        self.assertAlmostEqual(self.torque(made), .7 * 50 * .02 * 6)
        self.assertAlmostEqual(self.torque(made, 12 / (50 * .02)), 0)

    def test_rotor(self):
        for rotor, wanted in ((0, 0.), (3e-6, 81 * 3e-6)):
            motor, = self.lever(dict(QDD, rotor=rotor)).motors
            self.assertAlmostEqual(motor.armature, wanted, places=12)
            self.assertFalse(motor.motor["estimated"])
        motor, = self.lever(dict(QDD, rotor=None)).motors
        self.assertTrue(motor.motor["estimated"] and motor.armature > 0)
        self.assertNotIn("armature", self.lever(dict(QDD, rotor=0)).xml)

    def test_stalled_dc130(self):
        made = self.lever("dc130_5v")
        coil = made.motors[0].motor["coil"]
        amps = self.torque(made) / coil["forcePerA"]
        loss = amps**2 * coil["ohm"]
        print(f"dc130_5v at standstill: {amps:.3f} A, {loss:.3f} W")
        self.assertLess(abs(loss / 5.95 - 1), .01)
        self.assertAlmostEqual(coil["eff"], .271, places=3)

    def test_heat_of_a_held_load(self):
        self.build(LEVER.format(motor=QDD))
        found = physics.simulate(self.project, mode="stability", duration_s=2)
        heat = found["robot"]["motorHeat"]["lift"]
        amps = 1 * 9.81 * .08 / (9 * .09)
        print(f"QDD holding 1 kg at 80 mm: {heat}")
        self.assertLess(abs(heat["rmsA"] / amps - 1), .03)
        self.assertLess(abs(heat["copperLossW"] / (amps**2 * .1) - 1), .06)
        self.assertLess(abs(heat["thermalLoad"] / (amps / 10)**2 - 1), .06)
        self.assertLessEqual(heat["peakA"], 30)
        self.assertIn("motorHeat", found["scope"]["evaluatedMetrics"])
        self.assertNotIn("thermalLoad", found["scope"]["notEvaluated"])

    def test_what_nobody_knows_is_not_evaluated(self):
        self.build(LEVER.format(motor="ga370_12v"))
        found = physics.simulate(self.project, mode="stability", duration_s=.1)
        self.assertIsNone(found["robot"]["motorHeat"]["lift"]["thermalLoad"])
        self.assertIn("i_cont", found["scope"]["notEvaluated"]["thermalLoad"])
        self.build(LEVER.format(motor=dict(volts=12, stall_nm=3, rpm=60)))
        found = physics.simulate(self.project, mode="stability", duration_s=.1)
        self.assertNotIn("motorHeat", found["robot"])
        self.assertIn("kt and r", found["scope"]["notEvaluated"]["motorHeat"])

    def test_wrong_numbers(self):
        for motor, message in ((dict(QDD, eff=1.2), "eff must not exceed 1"), (dict(QDD, kt=0), "kt must be positive"),
                               (dict(QDD, stall_nm=3), "Unknown: stall_nm"), (dict(volts=5, kt=.01), "needs volts, kt and r")):
            with self.subTest(message), self.assertRaisesRegex(ValueError, message):
                robot.motor_spec("j", "hinge", motor)
        with self.assertRaisesRegex(ValueError, "both state the rotor"):
            robot.joint_spec("j", motor=dict(QDD, rotor=0), armature=0)


class CubeSat(Project):
    def test_floats_turns_and_unfolds(self):
        import mujoco

        self.build(CUBESAT)
        out = Path(robot.export_robot(self.project)["output"])
        model = mujoco.MjModel.from_xml_path(str(out / "robot.xml"))
        self.assertEqual((model.opt.gravity.tolist(), model.nv, float(model.dof_armature.max())), ([0, 0, 0], 11, 0.))
        data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, data, model.key("stand").id)
        wheel, frame = model.joint("spin").dofadr[0], model.body("b_frame").id
        data.ctrl[1] = 200.  # rad/s as its target speed
        turning = biggest = 0.
        for _ in range(round(6 / model.opt.timestep)):
            data.ctrl[0] = data.qpos[model.joint("spin").qposadr[0]]
            mujoco.mj_step(model, data)
            mujoco.mj_subtreeVel(model, data)
            biggest = max(biggest, float(np.abs(data.subtree_angmom[frame]).max()))
            turning = max(turning, abs(float(data.qvel[wheel])))
        inside = float(model.body("b_wheel").inertia.max()) * turning
        angles = [math.degrees(data.qpos[model.joint(f"hinge_{i}").qposadr[0]]) for i in range(4)]
        print(f"CubeSat: wheel up to {turning:.1f} rad/s = {inside:.3g} N·m·s, total at most {biggest:.2g}, panels at {np.round(angles, 2)}°")
        self.assertGreater(turning, 100)
        self.assertLess(biggest, .001 * inside)
        for angle in angles:
            self.assertLess(abs(angle - 90), 1)
        self.assertLess(float(data.qvel[5]), 0)  # the frame turns against the wheel
        self.assertLess(float(np.abs(data.body("b_frame").xpos - model.body("b_frame").pos).max()), .02)

    def test_scope_without_gravity(self):
        self.build(CUBESAT)
        found = physics.simulate(self.project, mode="stability", duration_s=1)
        self.assertEqual((found["gravity_m_s2"], found["tipped"], found["robot"]["freeBase"]), (0, False, True))
        self.assertIn("Floating freely", found["scope"]["input"]["summary"])
        self.assertTrue({"tipped", "totalFloorForceN"} <= set(found["scope"]["notEvaluated"]))
        with self.assertRaisesRegex(ValueError, "Nothing falls"):
            physics.simulate(self.project, mode="drop")

    def test_gravity_of_the_moon(self):
        self.build(CUBESAT.replace("(0, 0, 0))\n    d.part(\"frame\"", "(0, 0, -1.62))\n    d.part(\"frame\""))
        found = physics.simulate(self.project, mode="stability", duration_s=1)
        weight = found["total_mass_g"] / 1000 * 1.62
        self.assertLess(abs(found["totalFloorForceN"] / weight - 1), .05)
        self.assertEqual(found["gravity_m_s2"], 1.62)

    def test_springs(self):
        for words, message in ((dict(kind="ball", stiffness=1), "needs a hinge or a slide"), (dict(springref=3), "needs a stiffness"),
                               (dict(stiffness=-1), "stiffness")):
            with self.subTest(message), self.assertRaisesRegex(ValueError, message):
                robot.joint_spec("j", **words)
        self.assertNotIn("stiffness", robot.joint_spec("j"))


BEAM = '''
import cadquery as cq

def build(d):
    d.title, d.lang = "Beam", "en"
    beam = cq.Workplane().box(60, 12, 8, centered=(False, True, False))
    d.part("beam", beam, material="Aluminum 6061")
    d.part("plain", beam.translate((0, 40, 0)))
    d.part("pad", cq.Workplane(origin=(50, 0, 8)).circle(5).extrude(6), material="steel")
    d.part("odd", beam.translate((0, 80, 0)), material="Aluminum 7075")
'''


class OneTable(Project):
    def test_weight_and_strength_come_from_one_line(self):
        alu = materials.find("Aluminum 6061")
        self.assertEqual((alu.name, alu.density, alu.young, alu.poisson, alu.yield_mpa), ("ALUMINUM", 2.7, 69000, .33, 240))
        load = 'fixed="-x", loaded="+x", force=(0, 0, -50), size=4'
        report = self.build(BEAM + f'''
    d.stress("beam", {load})
    d.stress("beam", {load}, material="steel")
    d.stress("beam", {load}, young=1000, poisson=.2)
    d.stress("plain", {load})
''')
        own, steel, given, plain = report["studies"]
        grams = {p["id"]: p["solidGrams"] for p in report["parts"]}
        self.assertAlmostEqual(grams["beam"], 60 * 12 * 8 * 2.7 / 1000, places=6)
        self.assertAlmostEqual(grams["plain"], 60 * 12 * 8 * 1.24 / 1000, places=6)
        self.assertEqual([(s["young"], s["poisson"], s["yieldMpa"]) for s in report["studies"]],
                         [(69000, .33, 240), (200000, .30, 250), (1000, .2, 240), (2400, .35, 45)])
        self.assertLess(abs(own["displacement"] / steel["displacement"] / (200000 / 69000) - 1), .02)
        self.assertAlmostEqual(own["safetyFactor"] / steel["safetyFactor"], 240 / 250, places=1)
        # The page judges by the material of the study.
        from open3dbuilds.t3_preview import render_html

        shown = render_html(self.project)[1]["studies"]
        self.assertEqual([(s["material"], s["yieldMpa"]) for s in shown],
                         [("Aluminum 6061", 240), ("steel", 250), ("Aluminum 6061", 240), ("PLA", 45)])

    def test_an_unknown_stiffness_is_an_error(self):
        for words in ('"odd"', '"beam", material="Unobtainium"'):
            self.write(BEAM + f'    d.stress({words}, fixed="-x", loaded="+x", force=(0, 0, -5))\n')
            with self.subTest(words), self.assertRaisesRegex(ValueError, "no stiffness is known for the material .*PLA.*STEEL"):
                pipeline.build(self.project)

    def test_thermal_properties_single_table_and_b1_honesty(self):
        steel = materials.find("steel")
        self.assertEqual((steel.thermal_conductivity_w_mk, steel.thermal_expansion_1e6_k, steel.specific_heat_j_kgk), (51.0, 12.0, 486.0))
        alu = materials.find("Aluminum 6061")
        self.assertEqual((alu.thermal_conductivity_w_mk, alu.thermal_expansion_1e6_k, alu.specific_heat_j_kgk), (167.0, 23.6, 896.0))
        # B1 honesty: modified/filled grades and generic/anisotropic materials must clear thermal traits to None
        for unknown in ("Aluminum 7075", "PETG-CF", "Resin", "FR4", "Wood"):
            m = materials.find(unknown)
            self.assertIsNotNone(m, unknown)
            self.assertIsNone(m.thermal_conductivity_w_mk, unknown)
            self.assertIsNone(m.thermal_expansion_1e6_k, unknown)
            self.assertIsNone(m.specific_heat_j_kgk, unknown)
        # Titanium conductivity varies 3x across grades (CP vs Ti-6Al-4V), so k stays None while CTE & cp are known
        ti = materials.find("Titanium")
        self.assertIsNone(ti.thermal_conductivity_w_mk)
        self.assertAlmostEqual(ti.thermal_expansion_1e6_k, 8.6)
        self.assertAlmostEqual(ti.specific_heat_j_kgk, 523.0)

    def test_places_near_a_point_and_under_a_part(self):
        report = self.build(BEAM + '''
    d.stress("beam", fixed="-x", loaded=dict(touch="pad"), force=(0, 0, -50), size=3)
    d.stress("beam", fixed=dict(near=((0, 0, 4), 20), normal="-x"), loaded=dict(near=((50, 0, 8), 5)), force=(0, 0, -50), size=3)
''')
        under, near = report["studies"]
        for study in (under, near):
            self.assertLess(abs(study["loadAreaMm2"] / (math.pi * 25) - 1), .35)
            self.assertLess(np.abs(np.subtract(study["loadOriginMm"], (50, 0, 8))).max(), .8)
        self.assertAlmostEqual(near["fixOriginMm"][0], 0)
        self.assertLess(abs(under["displacement"] / near["displacement"] - 1), .05)
        # The load can move on from a place that another part gave.
        from open3dbuilds.stress import move_load_site

        moved = move_load_site(self.project, 1, [30, 0, 8])
        self.assertLess(moved["displacement"], under["displacement"])
        ties = [Relation.of(r) for r in report["relations"]]
        self.assertEqual([(r.kind, r.study) for r in ties], [("joint", 1), ("load", 1), ("joint", 2), ("load", 2)])
        self.assertEqual((ties[1].a.touch, ties[3].a.near), ("pad", ((50, 0, 8), 5)))

    def test_places_that_are_not_there(self):
        for place, message in ((dict(near=((50, 0, 30), 5)), "no surface lies within 5 mm"), (dict(touch="plain"), "no surface lies against plain"),
                               (dict(touch="nobody"), "unknown part 'nobody'"), (dict(near=(1, 2)), "near"), (dict(beside="pad"), "faces must be")):
            self.write(BEAM + f'    d.stress("beam", fixed="-x", loaded={place!r}, force=(0, 0, -5), size=4)\n')
            with self.subTest(message), self.assertRaisesRegex(ValueError, message):
                pipeline.build(self.project)

    def test_no_second_table(self):
        """The density of PLA, and the words that were folded into this table, appear nowhere else."""
        found = {p.name for p in (SCRIPTS / "open3dbuilds").glob("*.py")
                 if re.search(r"(?<![\d.])1\.24(?!\d)|TYPICAL_DENSITY|YIELD_MPA|def (study|joint|robot)_relations", p.read_text("utf-8"))}
        self.assertEqual(found - {"selftest.py"}, {"materials.py"})


class States(unittest.TestCase):
    def test_every_source_becomes_a_state(self):
        pose = dict(origin=[1., 2., 3.], quat=[1., 0., 0., 0.])
        wanted = State(.5, {"arm": pose})
        self.assertEqual(State.of(dict(t=.5, parts=dict(arm=pose), markers=[])), wanted)  # t3build-trajectory-v1
        self.assertEqual(State.of(dict(t=.5, tilt=0., contactN=0., poses=dict(arm=pose))), wanted)  # try_physics.json
        live = dict(v=3, t=.5, poses=dict(arm=pose), joints=dict(lift=dict(q=30., qd=0.), socket=dict(type="ball")))
        self.assertEqual(State.of(live), State(.5, {"arm": pose}, {"lift": 30.}))
        named = State(name="up", q={"lift": 40.})
        self.assertEqual((State.of(named.data()), State.of(wanted.data())), (named, wanted))

    def test_a_motion_is_a_row_of_states(self):
        turn = dict(slide=[0, 0, 0], axis=[0, 0, 1], pivot=[10, 0, 0], degrees=180)
        half = scene.swept([dict(id="wheel", motion=turn), dict(id="base", motion={})], .5)
        self.assertEqual((half.t, set(half.place)), (.5, {"wheel"}))
        np.testing.assert_allclose(half.place["wheel"]["origin"], [10, -10, 0], atol=1e-9)
        np.testing.assert_allclose(half.place["wheel"]["quat"], [math.sqrt(.5), 0, 0, math.sqrt(.5)], atol=1e-9)

    def test_a_scene_keeps_no_empty_words(self):
        self.assertEqual(Scene([Body("a", box(1, 1, 1))]).data(), {})
        self.assertEqual(Relation("joint", Site("a"), value=FIXED).data(), dict(kind="joint", a=dict(body="a"), b=GROUND, value=FIXED))


class AuditRegressions(Project):
    def test_zero_gravity_non_robot_modes_refuse_false_pass(self):
        self.build('''
import cadquery as cq
def build(d):
    d.title, d.lang = "Tower", "en"
    d.world(gravity=(0, 0, 0))
    d.part("tower", cq.Workplane().box(10, 10, 160), material="PLA")
''')
        with self.assertRaisesRegex(ValueError, "downward gravity"):
            physics.simulate(self.project, mode="stability", duration_s=0.5)
        with self.assertRaisesRegex(ValueError, "downward gravity"):
            physics.simulate(self.project, mode="contact-trial", duration_s=0.5)
        from open3dbuilds.t3_preview import render_html

        data = render_html(self.project)[1]
        self.assertEqual(data["world"], {"gravity": [0.0, 0.0, 0.0]})

    def test_coarse_near_and_touch_refuse_overinflated_load_area(self):
        self.write('''
import cadquery as cq
def build(d):
    d.title, d.lang = "Plate", "en"
    d.part("plate", cq.Workplane().box(40, 40, 3), material="PLA")
    d.part("pin", cq.Workplane(origin=(3, 2, 2.5)).box(1.5, 1.5, 2), material="Steel")
    d.stress("plate", fixed="-z", loaded=dict(near=((3, 2, 1.5), 0.6)), force=(0, 0, -60), size=4)
''')
        with self.assertRaisesRegex(ValueError, "too coarse for near="):
            pipeline.build(self.project)

        self.write('''
import cadquery as cq
def build(d):
    d.title, d.lang = "Plate", "en"
    d.part("plate", cq.Workplane().box(40, 40, 3), material="PLA")
    d.part("pin", cq.Workplane(origin=(0, 0, 2.5)).box(1.5, 1.5, 2), material="Steel")
    d.stress("plate", fixed="-z", loaded=dict(touch="pin"), force=(0, 0, -60), size=6)
''')
        with self.assertRaisesRegex(ValueError, "too coarse for touch=|smaller size="):
            pipeline.build(self.project)

    def test_overheating_motor_emits_warning(self):
        self.build('''
import cadquery as cq
def build(d):
    d.title, d.lang = "HotLever", "en"
    d.part("base", cq.Workplane().box(40, 40, 10), material="PLA")
    d.part("arm", cq.Workplane(origin=(40, 0, 10)).box(80, 10, 10), material="Steel", mass=200)
    d.base("base")
    d.joint("lift", "base", "arm", at=(0, 0, 10), axis=(0, 1, 0),
            motor=dict(volts=24, kt=0.09, r=0.10, gear=9, eff=0.95, i_peak=30, i_cont=0.05))
''')
        res = physics.simulate(self.project, mode="stability", duration_s=0.4)
        self.assertGreater(res["robot"]["motorHeat"]["lift"]["thermalLoad"], 1.0)
        self.assertTrue(any("thermal load" in str(w) for w in res["warnings"]), res["warnings"])

    def test_fea_model_reads_schema2_relations_and_unhandled_scene_relations_are_not_evaluated(self):
        self.build(BEAM + '    d.stress("beam", fixed="-x", loaded="+x", force=(0, 0, -50), size=4)\n')
        ver = pipeline.versions(self.project)[-1]
        rep_path = ver / "files/report.json"
        rep = json.loads(rep_path.read_text("utf-8"))
        # Change load force ONLY in relations; studies[0]["force"] stays -50.
        for r in rep["relations"]:
            if r["kind"] == "load" and r.get("study") == 1:
                r["value"] = [0, 0, -100]
        rep_path.write_text(json.dumps(rep), encoding="utf-8")
        from open3dbuilds import stress

        stress._models.clear()
        moved = stress.move_load_site(self.project, 1, [50, 0, 8])
        self.assertAlmostEqual(moved["appliedLoadN"], 100.0, places=2)

        # Unhandled non-study scene relations must show up in notEvaluated.
        s = Scene([Body("a", box(20, 20, 20), material="PLA")], [Relation("load", Site("a"), value=[500, 0, 0])])
        tmp = self.project / "raw_scene"
        (tmp / "versions/v001/files").mkdir(parents=True)
        s.save(tmp / "versions/v001/files")
        res = physics.simulate(tmp, mode="push", duration_s=0.2)
        self.assertIn("relation:load", res["scope"]["notEvaluated"])

    def test_out_of_order_couples_preserve_mjcf_hash(self):
        code = '''
import cadquery as cq
def build(d):
    d.title, d.lang = "Couples", "en"
    d.part("base", cq.Workplane().box(60, 20, 10), material="PLA")
    d.part("a", cq.Workplane(origin=(-20, 0, 15)).box(10, 10, 10), material="PLA")
    d.part("b", cq.Workplane(origin=(0, 0, 15)).box(10, 10, 10), material="PLA")
    d.part("c", cq.Workplane(origin=(20, 0, 15)).box(10, 10, 10), material="PLA")
    d.base("base")
    d.joint("ja", "base", "a", at=(-20, 0, 10), axis=(0, 0, 1))
    d.joint("jb", "base", "b", at=(0, 0, 10), axis=(0, 0, 1))
    d.joint("jc", "base", "c", at=(20, 0, 10), axis=(0, 0, 1))
    d.couple("jc", "ja", ratio=2.0)
    d.couple("jb", "ja", ratio=-1.0)
'''
        self.build(code)
        ver = pipeline.versions(self.project)[-1]
        from_built = robot.export_robot(self.project, out_dir=self.project / "out_built")
        # Legacy v0.6.2-order robot graph: couple("jc", "ja") then couple("jb", "ja")
        loaded = scene.load(self.project, version_dir=ver)
        graph = robot.robot_graph(loaded, friction=0.6)
        self.assertEqual([c.child for c in graph.couplings], ["jc", "jb"])
        self.assertTrue(from_built["ok"])


if __name__ == "__main__":
    unittest.main()
