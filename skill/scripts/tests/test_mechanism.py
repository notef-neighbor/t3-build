"""Track A acceptance and HTTP integration. Run directly with the engine Python."""

import http.client
import json
import math
import shutil
import sys
import tempfile
import threading
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np
import trimesh

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
from open3dbuilds import geometry, live, live_physics, physics, pipeline, scene as scene_loader, section, trajectory
from open3dbuilds.design import Design
from open3dbuilds.recorder import Recorder

EXAMPLES = SCRIPTS.parent / "assets/examples"
STATE_KEYS = set("v seq t mode paused driving poses joints phase rpm torqueNm grabN contactN "
                 "tilt gravityTilt tether".split())
SMALL = """
import cadquery as cq
def build(d):
    d.title = "Bench"
    d.part("base", cq.Workplane("XY").box(30, 30, 4))
    d.part("wheel", cq.Workplane("XY", origin=(5, 0, 6)).box(10, 8, 4))
    d.drive("Turn", 360, seconds=2, loop=True)
    d.move("wheel", pivot=(5, 0, 0), degrees=360)
    d.step("Fit the wheel.", "wheel")
"""
PAYLOAD = """
import cadquery as cq
def build(d):
    d.title = "Shell"
    d.part("shell_bottom", cq.Workplane("XY").box(36, 30, 4))
    d.part("lid", cq.Workplane("XY", origin=(0, 0, 10)).box(36, 30, 3))
    for i, key in enumerate(("pcb", "comp_cpu", "cut_usb", "port_usb", "bench")):
        x = 100 if key == "bench" else i
        d.part(key, cq.Workplane("XY", origin=(x, 0, 6)).box(5, 4, 2), process="reference")
    d.step("Place the lid.", "lid")
"""
# Two parts on one shaft. The sleeve is the heavier half of what the driver turns.
COAXIAL = """
import cadquery as cq
def build(d):
    d.title = "Coaxial rotor"
    d.part("base", cq.Workplane("XY", origin=(10, 0, -14)).box(30, 30, 4))
    d.part("core", cq.Workplane("YZ").circle(5).extrude(20))
    d.part("sleeve", cq.Workplane("YZ").circle(8).circle(5).extrude(20))
    d.part("mark", cq.Workplane("XY", origin=(10, 0, 9)).box(2, 2, 2), process="reference")
    d.part("bench", cq.Workplane("XY", origin=(10, 60, -14)).box(9, 9, 4), process="reference")
    d.drive("Turn", 360, seconds=2, loop=True)
    for key in ("core", "sleeve", "mark"):
        d.move(key, axis=(1, 0, 0), pivot=(0, 0, 0), degrees=360)
"""
# An arm sweeps over the floor around a fixed post.
ARM = """
import cadquery as cq
def build(d):
    d.title = "Arm"
    d.part("post", cq.Workplane("XY").circle(3).extrude(20))
    d.part("arm", cq.Workplane("XY", origin=(20, 0, 5)).box(34, 4, 10))
    d.drive("Turn", 360, seconds=2, loop=True)
    d.move("arm", pivot=(0, 0, 0), degrees=360)
"""
BLOCK = """
import cadquery as cq
def build(d):
    d.title = "Block"
    d.part("block", cq.Workplane("XY", origin=(0, 0, 5)).box(10, 30, 10))
"""
# A trough that is open at the top: 40 x 40 mm, 20 mm high, with walls and a floor of 2 mm.
TROUGH = """
import cadquery as cq
def build(d):
    d.title = "Trough"
    d.part("trough", cq.Workplane("XY", origin=(0, 0, 10)).box(40, 40, 20).faces(">Z").shell(-2))
"""
# Three walls under a roof, open at the floor and toward +X.
SCOOP = """
import cadquery as cq
def build(d):
    d.title = "Scoop"
    solid = cq.Workplane("XY", origin=(0, 0, 10)).box(40, 40, 20)
    d.part("scoop", solid.cut(cq.Workplane("XY", origin=(4, 0, 8)).box(40, 32, 18)))
"""
# A square frame on the end of an arm carries a ball around the pivot, in one of its corners.
CARRIER = """
import cadquery as cq
def build(d):
    d.title = "Carrier"
    d.part("post", cq.Workplane("XY").circle(3).extrude(12))
    frame = cq.Workplane("XY", origin=(30, 0, 0)).rect(16, 16).rect(12, 12).extrude(8)
    d.part("frame", frame.union(cq.Workplane("XY", origin=(14, 0, 6)).box(16, 4, 4)))
    d.drive("Turn", 360, seconds=2, loop=True)
    d.move("frame", pivot=(0, 0, 0), degrees=360)
"""
SCOPE_KEYS = set("mode solver bodyModel input parts contacts evaluatedMetrics notEvaluated limitations".split())


class TemporaryProject(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="o3d_test_")
        self.addCleanup(tmp.cleanup)
        self.project = Path(tmp.name)

    def design(self, src):
        (self.project / "design.py").write_text(src, encoding="utf-8")

    def engine(self, **options):
        e = live_physics.LivePhysicsEngine(self.project, **options)
        self.addCleanup(e.close)
        return e

    def result(self, **options):
        result = physics.simulate(self.project, **options)
        self.assertTrue(Path(result["viewer"]).is_file())
        payload = json.loads(Path(result["output"]).read_text())
        self.assertEqual(result["frames_count"], len(payload["frames"]))
        self.assertNotIn("frames", result)
        return payload

    def assert_physics_parity(self, loaded):
        result = physics.load_scene(self.project)
        self.assertEqual(set(result), {"title", "parts", "driver", "steps", "version"})
        for key in ("title", "driver", "steps", "version"):
            self.assertEqual(result[key], loaded[key])
        self.assertEqual(len(result["parts"]), len(loaded["parts"]))
        for part, expected in zip(result["parts"], loaded["parts"]):
            self.assertEqual(set(part), {"id", "label", "color", "process", "density", "explode", "motion", "mesh"})
            for key in part.keys() - {"mesh"}:
                self.assertEqual(part[key], expected[key])
            np.testing.assert_allclose(part["mesh"].vertices, expected["mesh"].vertices)
            np.testing.assert_array_equal(part["mesh"].faces, expected["mesh"].faces)



class Scenes(TemporaryProject):
    def test_live_settings_and_driver(self):
        self.design(SMALL + '    d.spin(impulse=0.001, damping=0.002)\n')
        (self.project / "settings.json").write_text('{"colors":{"wheel":"#abcdef"}}')
        loaded = scene_loader.load(self.project)
        self.assertIsNone(loaded["version"])
        self.assertIsNone(loaded["version_dir"])
        self.assertEqual(loaded["parts"][1]["color"], "#abcdef")
        self.assertGreater(loaded["driver"]["spin"]["inertia"], 0)
        self.assertEqual(loaded["report"]["size"], [30, 30, 10])
        self.assert_physics_parity(loaded)
        preview = scene_loader.load(self.project, include_reference_from_source=False)
        self.assertNotIn("spin", preview["driver"])
        self.assertEqual(preview["parts"][1]["motion"], loaded["parts"][1]["motion"])

    def test_built_reference_snapshot_and_preview(self):
        self.design("""
import cadquery as cq
def build(d):
    d.title = "Case"
    width = d.param("width", 8, 5, 16)
    d.part("base", cq.Workplane("XY").box(30, 20, 4))
    d.part("pcb", cq.Workplane("XY", origin=(0, 0, 8)).box(width, 6, 1), process="reference")
""")
        pipeline.build(self.project, {"params": {"width": 12}})
        ver = self.project / "versions/v001"
        files = ver / "files"
        self.design("raise AssertionError('working copy must not run')")
        (files / "source/settings.json").write_text('{"params":{"width":5}}')
        # Keep the published page at 12 mm while the snapshot is rebuilt at 14 mm.
        report_path = files / "report.json"
        report = json.loads(report_path.read_text())
        report["settings"]["params"]["width"] = 14
        report_path.write_text(json.dumps(report))
        loaded = scene_loader.load(self.project)
        self.assertEqual(loaded["version"], "v001")
        self.assertEqual(loaded["report"], report)
        self.assertEqual([p["id"] for p in loaded["parts"]], ["base", "pcb"])
        np.testing.assert_allclose(loaded["parts"][1]["mesh"].extents, [14, 6, 1])
        self.assert_physics_parity(loaded)

        (files / "source/design.py").write_text("raise AssertionError('preview must not run source')")
        preview = scene_loader.load(self.project, include_reference_from_source=False)
        self.assertEqual(preview["version_dir"], ver)
        self.assertEqual([p["id"] for p in preview["parts"]], ["base", "pcb"])
        self.assertEqual(preview["report"]["size"], [30, 20, 4])
        np.testing.assert_allclose(preview["parts"][0]["mesh"].bounds, loaded["parts"][0]["mesh"].bounds, atol=1e-5)
        np.testing.assert_allclose(preview["parts"][1]["mesh"].extents, [12, 6, 1])

        extra = trimesh.creation.box([2, 3, 4])
        staged = scene_loader.load(self.project, version_dir=ver, version_name="v099",
                            extra_meshes={"base": extra, "pcb": extra}, include_reference_from_source=False)
        self.assertEqual(staged["version"], "v099")
        self.assertIs(staged["parts"][1]["mesh"], extra)
        np.testing.assert_allclose(staged["parts"][0]["mesh"].extents, [30, 20, 4], atol=1e-5)

    def test_preview_stl_and_missing_parts(self):
        ver = self.project / "staging"
        parts = ver / "files/parts"
        parts.mkdir(parents=True)
        report = {"parts": [{"id": "a"}, {"id": "b", "process": "reference"}]}
        (ver / "files/report.json").write_text(json.dumps(report))
        trimesh.creation.box([4, 6, 8]).export(str(parts / "a.stl"))
        loaded = scene_loader.load(self.project, version_dir=ver, include_reference_from_source=False)
        self.assertEqual([p["id"] for p in loaded["parts"]], ["a"])
        self.assertEqual(loaded["parts"][0]["density"], 1.24)
        np.testing.assert_allclose(loaded["parts"][0]["mesh"].extents, [4, 6, 8])

    def test_board_without_design(self):
        for folder in (self.project, self.project / "inputs"):
            folder.mkdir(exist_ok=True)
            spec = folder / "pcb_spec.json"
            spec.write_text("{}")
            with self.subTest(folder=folder), self.assertRaisesRegex(ValueError, "t3build easyeda enclosure"):
                scene_loader.load(self.project)
            spec.unlink()

    def test_design_translation(self):
        d = Design(self.project, {})
        for lang, two, three in (("ja", "gear", "ギア"), ("zh", "齿轮", "齿轮"), ("en", "gear", "gear")):
            with self.subTest(lang=lang):
                d.lang = lang
                self.assertEqual(d.t("齿轮", "gear"), two)
                self.assertEqual(d.t("齿轮", "gear", "ギア"), three)
        d.lang = " JA "
        self.assertEqual(d.t("齿轮", "gear", ja=""), "")

    def test_design_language_as_parts_arrive(self):
        d = Design(self.project, {})
        d.title = "歯車箱"
        self.assertEqual(d.language, "zh")
        d.part("gear", trimesh.creation.box(), label="ギア")
        self.assertEqual(d.language, "ja")
        session = live.Live(self.project)
        session.create(lang="en")
        d = Design(self.project, {})
        d.title = "ギア"
        self.assertEqual(d.language, "en")
        d.lang = "zh"
        self.assertEqual(d.language, "zh")
        snapshot = Design(self.project / "versions/staging/files/source", {}, Recorder(session))
        snapshot.title = "ギア"
        self.assertEqual(snapshot.language, "en")


class Mechanisms(TemporaryProject):
    scenes = {}

    def example(self, key, **kwargs):
        if key not in self.scenes:
            shutil.copy(EXAMPLES / (key + ".py"), self.project / "design.py")
            self.scenes[key] = physics.load_scene(self.project)
        scene = self.scenes[key]
        self.assertTrue(physics.has_mechanism(scene))
        return scene, physics.build_mechanism(scene, self.project, **kwargs)

    def test_gears_flick(self):
        scene, m = self.example("gears")
        self.assertEqual(m.driver["name"], "j_input_rot")
        self.assertEqual(m.model.opt.timestep, .002)
        self.assertEqual(m.model.opt.integrator, mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        self.assertFalse(m.warnings)
        self.assertFalse(m.model.geom_contype.any() or m.model.geom_conaffinity.any())
        path = self.project / "compiled.xml"
        mujoco.mj_saveLastXML(str(path), m.model)
        meshes = ET.parse(path).findall("./asset/mesh")
        self.assertEqual(len(meshes), len(scene["parts"]))
        self.assertTrue(all(mesh.get("inertia") == "exact" for mesh in meshes))
        eq = m.model.equality("eq_j_output_rot").id
        self.assertEqual(m.model.eq_obj1id[eq], m.model.joint("j_output_rot").id)
        self.assertEqual(m.model.eq_obj2id[eq], m.model.joint("j_input_rot").id)
        np.testing.assert_allclose(m.model.eq_data[eq, :5], [0, -.5, 0, 0, 0])
        np.testing.assert_allclose(m.model.eq_solref[eq], [.004, 1])
        np.testing.assert_allclose(m.model.eq_solimp[eq, :3], [.99, .9999, .0001])
        self.assertAlmostEqual(m.driver["inertiaEff"], scene["driver"]["spin"]["inertia"], delta=1e-9)
        errors = []
        for i in range(500):
            m.data.qfrc_applied[:] = 0
            if i == 0:
                m.data.qfrc_applied[m.driver["dof"]] = m.driver["impulse"] / m.model.opt.timestep
            physics.update_couplings(m)
            mujoco.mj_step(m.model, m.data)
            errors.append(abs(m.data.joint("j_output_rot").qpos[0] +
                              .5 * m.data.joint("j_input_rot").qpos[0]))
            if i == 177:
                self.assertAlmostEqual(m.data.time, .356)
                omega = m.data.joint("j_input_rot").qvel[0]
                self.assertAlmostEqual(omega, 8.18, delta=8.18 * .03)
        self.assertLess(max(errors), .005)
        self.assertAlmostEqual(m.data.joint("j_output_rot").qvel[0] /
                               m.data.joint("j_input_rot").qvel[0], -.5, delta=.001)
        print(f"gears omega@0.356s={omega:.9f} rad/s, max error={max(errors):.9f} rad")

    def pose_error(self, scene, m):
        state = physics.mechanism_state(m, scene)
        self.assertEqual(set(state["poses"]), {p["id"] for p in scene["parts"]})
        maximum = 0.
        for p in scene["parts"]:
            pose = state["poses"][p["id"]]
            mat = trimesh.transformations.quaternion_matrix(pose["quat"])
            mat[:3, 3] = pose["origin"]
            expected = geometry.at(p["motion"], state["phase"] % 1 if scene["driver"]["loop"]
                                   else state["phase"])
            expected[2, 3] += m.z_shift_mm
            points = np.vstack((np.zeros(3), trimesh.bounds.corners(p["mesh"].bounds)))
            delta = points @ (mat - expected)[:3, :3].T + (mat - expected)[:3, 3]
            maximum = max(maximum, float(np.linalg.norm(delta, axis=1).max()))
        return maximum

    def test_drive_poses_and_limits(self):
        for key in ("gears", "yoke", "slide", "rack", "spindle"):
            with self.subTest(key):
                scene, m = self.example(key)
                j = m.driver
                if key in ("slide", "rack"):
                    self.assertEqual(j["type"], "slide")
                    np.testing.assert_allclose(m.model.joint(j["name"]).range, [0, j["Q"]])
                if key == "spindle":
                    self.assertEqual([l["parts"] for l in m.links], [["roll", "mark"]])
                    self.assertEqual(m.model.ngeom, 3)
                maximum = track_error = 0.
                low = high = 0.
                if key == "yoke":
                    f = np.array(next(p["motion"]["frames"] for p in scene["parts"] if p["id"] == "bar"))
                for i in range(round(1.15 * scene["driver"]["seconds"] / .002)):
                    m.data.qfrc_applied[:] = 0.
                    physics._step_mechanism(m, physics._drive_force(m))
                    q = m.data.qpos[j["qadr"]]
                    low, high = min(low, q), max(high, q)
                    if key == "yoke":
                        expected = np.interp((q / j["Q"]) % 1, f[:, 0], f[:, 2])
                        actual = m.data.joint("j_bar_x").qpos[0] * 1000
                        track_error = max(track_error, abs(expected - actual))
                    if i % 8 == 0:
                        maximum = max(maximum, self.pose_error(scene, m))
                print(f"{key} max pose error={maximum:.9f} mm, track error={track_error:.9f} mm, "
                      f"range=[{low*j['scale']:.6f}, {high*j['scale']:.6f}] {j['unit']}")
                self.assertLess(maximum, .05)
                self.assertLess(track_error, .05)
                if key in ("slide", "rack"):
                    self.assertGreaterEqual(low, 0.)
                    self.assertLessEqual(high, j["Q"])
                    self.assertAlmostEqual(high, j["Q"], delta=.0005, msg="the drive did not reach its end")
                    # Exercise both stops under an imposed load, including the vertical rack.
                    for sign, end in ((1, j["Q"]), (-1, 0.)):
                        for _ in range(150):
                            m.data.qfrc_applied[:] = 0.
                            physics._step_mechanism(m, sign * 25 * j["inertiaEff"])
                            self.assertTrue(0 <= m.data.qpos[j["qadr"]] <= j["Q"])
                        self.assertAlmostEqual(m.data.qpos[j["qadr"]], end, delta=.00005)
                else:
                    self.assertGreater(high, j["Q"])

    def test_track_only_and_multiple_turns(self):
        self.design(SMALL.replace('d.move("wheel", pivot=(5, 0, 0), degrees=360)',
                                  'd.track("wheel", [(0,0,0,0,0),(.5,100,4,-2,3),(1,360,0,0,0)])'))
        scene = physics.load_scene(self.project)
        m = physics.build_mechanism(scene, self.project)
        self.assertEqual(m.driver["name"], "j__driver")
        self.assertEqual(m.driver["Q"], math.tau)
        np.testing.assert_allclose(m.model.body("b__driver").inertia, [1e-6] * 3)
        self.assertEqual([j["name"] for j in m.joints[:-1]],
                         ["j_wheel_x", "j_wheel_y", "j_wheel_z", "j_wheel_rot"])
        for phase in (-1.25, -.5, 0., .5, .99, 1., 2.75):
            q = m.data.qpos[m.driver["qadr"]] = phase * math.tau
            physics.update_couplings(m)
            for j in m.joints[:-1]:
                a, b = m.model.eq_data[j["eq"], :2]
                m.data.qpos[j["qadr"]] = a + b * q
            self.assertLess(self.pose_error(scene, m), 1e-8)

    def test_combined_slide_hinge(self):
        self.design(SMALL.replace('360, seconds=2, loop=True', '90, seconds=2, loop=False')
                    .replace('degrees=360', 'degrees=-90, slide=(4, 3, 0)'))
        scene = physics.load_scene(self.project)
        m = physics.build_mechanism(scene, self.project)
        self.assertEqual([j["type"] for j in m.joints], ["slide", "hinge"])
        self.assertEqual(m.driver["type"], "hinge")
        self.assertAlmostEqual(m.joints[0]["ratio"], .005 / (-math.pi/2))
        np.testing.assert_allclose(m.model.joint("j_wheel_rot").range, [-math.pi/2, 0])
        m.data.qpos[:] = [.0025, -math.pi/4]
        self.assertLess(self.pose_error(scene, m), 1e-8)

    def test_built_glb(self):
        self.design(SMALL)
        scene = physics.load_scene(self.project)
        files = self.project / "versions/v010/files"
        files.mkdir(parents=True)
        report = dict(scene, parts=[], version="v010")
        glb = trimesh.Scene()
        for p in scene["parts"]:
            report["parts"].append({k: v for k, v in p.items() if k != "mesh"})
            mesh = p["mesh"].copy().apply_transform(geometry.matrix((-90, 0, 0))).apply_scale(.001)
            glb.add_geometry(mesh, geom_name=p["id"], node_name=p["id"])
        glb.export(str(files / "model.glb"))
        (files / "report.json").write_text(json.dumps(report))
        self.design("raise AssertionError('must use built version')")
        self.assert_physics_parity(scene_loader.load(self.project))
        built = physics.load_scene(self.project)
        self.assertEqual(built["version"], "v010")
        self.assertEqual(built["driver"], scene["driver"])
        self.assertEqual(built["steps"], scene["steps"])
        for p, original in zip(built["parts"], scene["parts"]):
            self.assertEqual(p["motion"], original["motion"])
            np.testing.assert_allclose(p["mesh"].bounds, original["mesh"].bounds, atol=.0001)
        self.assertEqual(physics._load_parts(self.project)[0], "Bench")

    def test_batch_inputs(self):
        self.design(SMALL)
        for args in (dict(flick=True, rpm=0), dict(rpm=1, torque_nm=0), dict(flick=True, torque_nm=1)):
            with self.assertRaises(ValueError):
                physics.simulate(self.project, mode="mechanism", **args)
        for kind, args in (("flick", {}), ("rpm", dict(rpm=-20, duration_s=.4)),
                           ("torque", dict(torque_nm=1e-7, duration_s=.4, free_base=True))):
            data = self.result(mode="mechanism", **args)
            self.assertEqual(data["stable"], data["settled"])
            self.assertEqual(data["duration_s"], args.get("duration_s", 3.))
            self.assertEqual(len(data["frames"]), 1 + round(60 * data["duration_s"]))
            mech = data["mechanism"]
            self.assertEqual(mech["input"], kind)
            self.assertEqual(set(mech), set("driverJoint driverPart input inertiaEff inertiaEffUnit damping "
                                            "peakRpm finalRpm turns maxCouplingError fixedParts referenceParts "
                                            "joints warnings".split()))
            frame = data["frames"][-1]
            self.assertEqual(set(frame), set("t tilt contactN poses joints phase torqueNm rpm".split()))
            self.assertEqual(set(frame["poses"]["wheel"]), {"origin", "quat", "com"})
            if kind == "rpm":
                self.assertLess(mech["finalRpm"], -18)
            if kind == "torque":
                self.assertEqual(frame["torqueNm"], 1e-7)
            if kind == "flick":
                self.assertGreater(mech["peakRpm"], 60)
                self.assertGreater(data["frames"][0]["torqueNm"], 0.)
                self.assertEqual(data["frames"][1]["torqueNm"], 0.)

    def test_free_modes(self):
        self.design(PAYLOAD)
        with self.assertRaises(ValueError):
            physics.simulate(self.project, mode="mechanism")
        for mode in ("drop", "push", "stability"):
            data = self.result(mode=mode, assembled=mode != "drop")
            self.assertEqual(data["duration_s"], 1.5)
            self.assertNotIn("mechanism", data)
            self.assertEqual(len(data["parts"]), 2)
            for frame in data["frames"]:
                for pid in ("pcb", "comp_cpu", "cut_usb", "port_usb"):
                    for key in ("origin", "quat"):
                        self.assertEqual(frame["poses"][pid][key], frame["poses"]["shell_bottom"][key])
            if mode == "push":
                self.assertEqual(data["applied_force_N"], [2., 0., 0.])
            if mode == "stability":
                self.assertEqual(data["tilt_deg"], 15.)

    def test_exact_retry_is_per_mesh(self):
        self.design(SMALL)
        scene = physics.load_scene(self.project)
        scene["parts"][1]["mesh"].invert()
        m = physics.build_mechanism(scene, self.project)
        self.assertEqual(len(m.warnings), 1)
        self.assertIn("m_wheel", m.warnings[0])
        path = self.project / "compiled.xml"
        mujoco.mj_saveLastXML(str(path), m.model)
        assets = {e.get("name"): e.get("inertia") for e in ET.parse(path).findall("./asset/mesh")}
        self.assertEqual(assets["m_base"], "exact")
        self.assertNotEqual(assets["m_wheel"], "exact")


class CoupledParts(TemporaryProject):
    def test_coaxial_parts_share_one_joint(self):
        self.design(COAXIAL)
        mech = self.result(mode="mechanism", rpm=60, duration_s=.1)["mechanism"]
        self.assertEqual(mech["inertiaEffUnit"], "kg·m²")
        self.assertEqual(mech["fixedParts"], ["base"])
        self.assertEqual(mech["referenceParts"], ["mark", "bench"])
        joint, = mech["joints"]
        self.assertEqual((joint["part"], joint["parts"]), ("core", ["core", "sleeve"]))
        self.assertEqual(joint["referenceParts"], ["mark"])
        self.assertEqual((joint["axis"], joint["pivotMm"], joint["inertiaUnit"]), ([1, 0, 0], [0, 0, 0], "kg·m²"))
        shares = {share["id"]: share for share in joint["partContributions"]}
        self.assertEqual(list(shares), ["core", "sleeve"])
        self.assertAlmostEqual(sum(x["inertia"] for x in shares.values()) / mech["inertiaEff"], 1, places=5)
        self.assertAlmostEqual(sum(x["massG"] for x in shares.values()), joint["massG"], delta=.0011)
        # Solid and hollow cylinder of PLA, 20 mm long.
        for key, ro, ri in (("core", .005, 0), ("sleeve", .008, .005)):
            mass = 1240 * math.pi * (ro**2 - ri**2) * .02
            self.assertAlmostEqual(shares[key]["massG"] / 1000 / mass, 1, delta=.002)
            self.assertAlmostEqual(shares[key]["inertia"] / (mass * (ro**2 + ri**2) / 2), 1, delta=.004)

        self.design(COAXIAL.replace('("core", "sleeve", "mark")', '("core",)'))
        alone = self.result(mode="mechanism", rpm=60, duration_s=.1)["mechanism"]
        self.assertEqual(alone["joints"][0]["parts"], ["core"])
        self.assertEqual(alone["fixedParts"], ["base", "sleeve"])
        self.assertAlmostEqual(alone["inertiaEff"] / shares["core"]["inertia"], 1, places=5)
        self.assertGreater(mech["inertiaEff"], 6 * alone["inertiaEff"])

    def test_links_without_the_solver_match_the_solver(self):
        track = SMALL.replace('d.move("wheel", pivot=(5, 0, 0), degrees=360)',
                              'd.track("wheel", [(0,0,0,0,0),(.5,100,4,-2,3),(1,360,0,0,0)])')
        both = SMALL.replace("360, seconds=2, loop=True", "90, seconds=2").replace(
            "degrees=360", "degrees=-90, slide=(4, 3, 0)")
        for name, design in (("coaxial", COAXIAL), ("track", track), ("slide and hinge", both)):
            with self.subTest(name):
                self.design(design)
                scene = physics.load_scene(self.project)
                described = physics.describe_mechanism_links(scene)
                self.assertEqual(described["driver"], scene["driver"])
                m = physics.build_mechanism(scene, self.project)
                report = physics._joint_report(m)
                self.assertEqual(len(report), len(described["joints"]))
                for joint, expected in zip(report, described["joints"]):
                    self.assertEqual({key: joint[key] for key in expected}, expected)
                self.assertEqual(sum(j["driver"] for j in described["joints"]), 1)
                # Each share is taken at its own joint. The ratios bring them together at the driver.
                total = sum(share["inertia"] * j["ratio"]**2 for j in report for share in j["partContributions"])
                if name != "track":
                    self.assertAlmostEqual(total / m.driver["inertiaEff"], 1, places=5)
        self.assertEqual([(j["type"], j["inertiaUnit"], j["pivotMm"]) for j in report],
                         [("slide", "kg", None), ("hinge", "kg·m²", [5, 0, 0])])
        self.design(PAYLOAD)
        described = physics.describe_mechanism_links(physics.load_scene(self.project))
        self.assertEqual((described["driver"], described["joints"]), (None, []))
        self.assertEqual(described["fixedParts"], ["shell_bottom", "lid"])

    def test_slide_reports_mass(self):
        self.design(SMALL.replace('360, seconds=2, loop=True', '25, unit="mm", seconds=2')
                    .replace('degrees=360', 'slide=(25,0,0)'))
        data = self.result(mode="mechanism", torque_nm=.001, duration_s=.05)
        mech = data["mechanism"]
        self.assertEqual(mech["inertiaEffUnit"], "kg")
        share, = mech["joints"][0]["partContributions"]
        self.assertAlmostEqual(share["inertia"], 10 * 8 * 4 * 1.24e-6)
        self.assertAlmostEqual(share["inertia"], mech["inertiaEff"])
        self.assertEqual(data["scope"]["input"]["unit"], "N")
        self.assertIn("peakRpm", data["scope"]["notEvaluated"])


class Scope(TemporaryProject):
    def scope(self, data, mode, evaluated):
        scope = data["scope"]
        self.assertEqual(set(scope), SCOPE_KEYS)
        self.assertEqual((scope["mode"], scope["bodyModel"], scope["solver"]), (mode, "rigid", "MuJoCo 4.2.0"))
        self.assertEqual(set(scope["input"]), {"kind", "value", "unit", "summary"})
        self.assertTrue(scope["input"]["summary"])
        self.assertIs(scope["contacts"]["evaluated"], evaluated)
        self.assertEqual(bool(scope["contacts"]["pairs"]), evaluated)
        self.assertFalse(set(scope["evaluatedMetrics"]) & set(scope["notEvaluated"]))
        self.assertEqual(len(scope["evaluatedMetrics"]), len(set(scope["evaluatedMetrics"])))
        self.assertIn("elasticDeformation", scope["notEvaluated"])
        self.assertTrue(all(scope["notEvaluated"].values()))
        self.assertTrue(all(set(e) == {"pair", "reason"} for e in scope["contacts"]["excluded"]))
        json.dumps(scope, allow_nan=False)
        return scope

    def test_mechanism(self):
        self.design(COAXIAL)
        contact = {"max_contact_force_N", "tipped", "max_tilt_deg"}
        data = self.result(mode="mechanism", rpm=30, duration_s=.1)
        scope = self.scope(data, "mechanism", False)
        self.assertIs(type(data["max_contact_force_N"]), float)
        self.assertLessEqual(contact, set(scope["notEvaluated"]))
        self.assertEqual(scope["parts"], dict(moving=["core", "sleeve"], fixed=["base"], reference=["mark", "bench"]))
        self.assertEqual((scope["input"]["kind"], scope["input"]["value"], scope["input"]["unit"]), ("rpm", 30, "rpm"))
        free = self.scope(self.result(mode="mechanism", duration_s=.1, free_base=True), "mechanism", True)
        self.assertEqual(free["contacts"]["pairs"], ["base <-> floor"])
        self.assertIn("mechanism parts <-> mechanism parts", [e["pair"] for e in free["contacts"]["excluded"]])
        self.assertLessEqual(contact, set(free["evaluatedMetrics"]))
        self.assertIn("partToPartContact", free["notEvaluated"])
        self.assertEqual(free["input"]["kind"], "flick")

    def test_free_bodies(self):
        self.design(PAYLOAD)
        for mode, kind, value, unit in (("drop", "drop", 40, "mm"), ("stability", "tilt", 15, "deg"),
                                        ("push", "push", [2, 0, 0], "N")):
            for assembled in (False, True):
                with self.subTest(mode=mode, assembled=assembled):
                    data = self.result(mode=mode, assembled=assembled, duration_s=.05)
                    scope = self.scope(data, mode, True)
                    self.assertIn("dynamic parts <-> floor", scope["contacts"]["pairs"])
                    # `bench` stands in the world as an obstacle. The other references ride along.
                    self.assertIn("dynamic parts <-> reference parts", scope["contacts"]["pairs"])
                    self.assertEqual("part <-> part" in scope["contacts"]["pairs"], not assembled)
                    self.assertEqual("part <-> part" in [e["pair"] for e in scope["contacts"]["excluded"]], assembled)
                    self.assertIn("max_contact_force_N", scope["evaluatedMetrics"])
                    self.assertEqual(scope["parts"]["moving"], ["shell_bottom", "lid"])
                    self.assertEqual([scope["input"][k] for k in ("kind", "value", "unit")], [kind, value, unit])

    def test_live(self):
        self.design(COAXIAL)
        e = self.engine()
        info = e.info()
        batch = self.result(mode="mechanism", duration_s=.05)
        live_scope, scope = self.scope(info, "mechanism", False), batch["scope"]
        self.assertEqual(live_scope["input"]["kind"], "interactive")
        for key in ("parts", "contacts", "limitations"):
            self.assertEqual(live_scope[key], scope[key])
        self.assertLessEqual({"contactN", "tilt", *scope["notEvaluated"]}, set(live_scope["notEvaluated"]))
        for key in ("inertiaEff", "inertiaEffUnit", "fixedParts", "referenceParts"):
            self.assertEqual(info[key], batch["mechanism"][key])
        for key in ("parts", "inertiaUnit", "partContributions", "massG", "axis", "pivotMm"):
            self.assertEqual(info["joints"][0][key], batch["mechanism"]["joints"][0][key])
        self.assertEqual(set(e.latest()), STATE_KEYS)
        json.dumps(info, allow_nan=False)
        free = self.scope(self.engine(free_base=True).info(), "mechanism", True)
        self.assertIn("contactN", free["evaluatedMetrics"])
        self.design(PAYLOAD)
        for assembled in (False, True):
            info = self.engine(assembled=assembled).info()
            scope = self.scope(info, "free", True)
            self.assertEqual("part <-> part" in scope["contacts"]["pairs"], not assembled)
            self.assertEqual(info["fixedParts"], [])
            self.assertNotIn("inertiaEff", info)

    def test_concave_parts_are_named(self):
        self.design(BLOCK.replace('.box(10, 30, 10)', '.box(10, 30, 10).faces(">Z").shell(-1)'))
        scope = self.scope(self.result(mode="drop", duration_s=.05), "drop", True)
        self.assertIn("block", scope["limitations"][-1])
        self.design(BLOCK)
        scope = self.scope(self.result(mode="drop", duration_s=.05), "drop", True)
        self.assertNotIn("block", " ".join(scope["limitations"]))


class ContactTrials(TemporaryProject):
    def trial(self, design, **options):
        self.design(design)
        data = self.result(mode="contact-trial", **options)
        self.assertFalse(data["warnings"])
        return data, data["contactTrial"]

    def test_arm_sweeps_probe_into_zone(self):
        spec = dict(rpm=30, probe_shape="box", probe_size_mm=5, probe_positions_mm=[(25, 10, 2.5)])
        # A probe that is still pushed through the zone is in it, but not captured.
        _, trial = self.trial(ARM, **spec, duration_s=.6, target_zone_mm=(-20, 0, 0, 20, 60, 10))
        probe = trial["trials"][0]["probes"][0]
        self.assertEqual((probe["inZone"], probe["captured"], trial["summary"]["captureRate"]), (True, False, 0))
        self.assertGreater(probe["finalSpeedMmS"], 50)
        # An arm that stops at 90° leaves it there. The corners are given in mixed order.
        stops = ARM.replace("360, seconds=2, loop=True", "90, seconds=1").replace("degrees=360", "degrees=90")
        data, trial = self.trial(stops, **spec, duration_s=1, target_zone_mm=(20, 60, 10, -20, 0, 0))
        self.assertEqual(trial["targetZoneMm"], dict(min=[-20, 0, 0], max=[20, 60, 10]))
        self.assertEqual(trial["summary"], dict(
            totalTrials=1, totalProbes=1, capturedProbes=1, captureRate=1., touchedProbes=1,
            **{key: trial["trials"][0][key] for key in physics.FORCE_KEYS}))
        self.assertEqual(data["max_contact_force_N"], trial["summary"]["maxContactForceN"])
        probe, = trial["trials"][0]["probes"]
        self.assertTrue(probe["inZone"] and probe["captured"])
        weight = trial["probeSpec"]["massG"] / 1000 * 9.81
        self.assertAlmostEqual(trial["probeSpec"]["massG"], 125 * 1.1e-3)
        self.assertGreater(probe["maxContactForceN"], 2 * weight)
        self.assertLess(probe["finalSpeedMmS"], 5)
        path = np.array(probe["trajectoryMm"])
        self.assertTrue(20 <= len(path) <= 40)
        self.assertEqual((path[0].tolist(), path[-1, 0]), ([0, 25, 10, 2.5], 1))
        self.assertEqual(path[-1, 1:].tolist(), probe["endMm"])
        self.assertTrue((np.diff(path[:, 0]) > 0).all())
        np.testing.assert_allclose(path[:, 3], 2.5, atol=.3)  # it stays on the floor
        self.assertAlmostEqual(probe["displacementMm"], math.dist(probe["startMm"], probe["endMm"]), places=2)
        self.assertTrue(data["stable"] and data["settled"])
        self.assertEqual(data["frames_count"], 61)
        self.assertEqual(set(data["frames"][-1]), set("t tilt contactN poses joints phase torqueNm rpm".split()))
        self.assertEqual(set(data["frames"][-1]["poses"]), {"post", "arm"})
        # The speed controller gives way a little to its damping and to the load of the probe.
        self.assertTrue(25 < data["mechanism"]["peakRpm"] < 30.5)

        scope = data["scope"]
        self.assertTrue(scope["contacts"]["evaluated"])
        self.assertEqual(scope["contacts"]["pairs"],
                         ["moving parts <-> probes", "fixed parts <-> probes", "probes <-> floor"])
        self.assertIn("elasticDeformation", scope["notEvaluated"])
        self.assertIn("captureRate", scope["evaluatedMetrics"])
        self.assertIn("convex hull", " ".join(scope["limitations"]))
        self.assertIn("stalls", " ".join(scope["limitations"]))
        self.assertEqual(scope["input"]["kind"], "contact-trial")

    def test_phase_sweep(self):
        data, trial = self.trial(ARM, rpm=30, duration_s=.6, sweep_phases=3, probe_size_mm=5,
                                 probe_positions_mm=[(25, 10, 2.5), (25, -10, 2.5)])
        self.assertEqual([t["startPhase"] for t in trial["trials"]], [0, .3333, .6667])
        self.assertEqual((trial["summary"]["totalTrials"], trial["summary"]["totalProbes"]), (3, 6))
        self.assertIsNone(trial["targetZoneMm"])
        self.assertIsNone(trial["summary"]["captureRate"])
        self.assertIsNone(trial["trials"][0]["capturedCount"])
        self.assertIsNone(trial["trials"][0]["probes"][0]["captured"])
        self.assertIn("captureRate", data["scope"]["notEvaluated"])
        self.assertIn("probe <-> probe", data["scope"]["contacts"]["pairs"])
        # Only the arm that starts in front of a probe reaches it within 0.3 turns.
        moved = [[p["displacementMm"] > 1 for p in t["probes"]] for t in trial["trials"]]
        self.assertEqual(moved, [[True, False], [False, False], [False, True]])
        self.assertTrue(all(p["trajectoryMm"][0][1:] == p["startMm"] for t in trial["trials"] for p in t["probes"]))
        # The replay is the last trial.
        self.assertAlmostEqual(data["frames"][0]["phase"], 2 / 3)
        self.assertAlmostEqual(data["mechanism"]["turns"], .29, delta=.02)

    def test_travel_and_rest(self):
        spec = dict(probe_shape="box", probe_size_mm=4, probe_positions_mm=[(20, 0, 2)], duration_s=1)
        data, trial = self.trial(BLOCK, **spec, travel_speed_mm_s=-40, travel_dir=(-2, 0, 0))
        self.assertEqual(trial["travel"], dict(speedMmS=-40, dir=[-1, 0, 0]))
        self.assertAlmostEqual(data["frames"][-1]["poses"]["block"]["origin"][0], 40, delta=.01)
        probe = trial["trials"][0]["probes"][0]
        self.assertAlmostEqual(probe["endMm"][0], 5 + 40 + 2, delta=1)  # in front of the leading face
        self.assertNotIn("mechanism", data)
        self.assertEqual(data["scope"]["parts"]["fixed"], ["block"])
        self.assertNotIn("moving parts <-> probes", data["scope"]["contacts"]["pairs"])
        # Without travel a ball rests on one point with its weight.
        data, trial = self.trial(BLOCK, **{**spec, "probe_shape": "sphere"})
        self.assertLess(trial["trials"][0]["probes"][0]["displacementMm"], .01)
        weight = trial["probeSpec"]["massG"] / 1000 * 9.81
        self.assertAlmostEqual(data["frames"][-1]["contactN"] / weight, 1, delta=.01)
        # The base also carries a mechanism and its references.
        design = ARM.replace('    d.drive(', '    d.part("tag", cq.Workplane("XY", origin=(0, 0, 25)).box(2, 2, 2), '
                                             'process="reference")\n    d.drive(')
        data, _ = self.trial(design, rpm=30, duration_s=.5, travel_speed_mm_s=40, travel_dir=(0, 1, 0),
                             probe_positions_mm=[(-30, 0, 1)])
        for pid in ("post", "arm", "tag"):
            self.assertAlmostEqual(data["frames"][-1]["poses"][pid]["origin"][1], 20, delta=.01)
        self.assertAlmostEqual(data["mechanism"]["finalRpm"], 30, delta=1)

    def test_shapes_and_default_position(self):
        # The arm hangs above the floor, the fixed post stands beside its middle.
        design = ARM.replace("origin=(20, 0, 5)", "origin=(20, 0, 15)")
        for shape, size, real, height in (("sphere", 2, 2, 1), ("box", [2, 3, 4], [2, 3, 4], 2),
                                          ("capsule", 2, [2, 4], 1), ("capsule", [1, 6], [1, 6], .5)):
            with self.subTest(shape=shape, size=size):
                _, trial = self.trial(design, duration_s=.1, probe_shape=shape, probe_size_mm=size, probe_mass_g=.5)
                self.assertEqual(trial["probeSpec"], dict(shape=shape, sizeMm=real, massG=.5, friction=.35, count=1))
                np.testing.assert_allclose(trial["trials"][0]["probes"][0]["startMm"], [20, 0, height])
                self.assertLess(trial["trials"][0]["probes"][0]["displacementMm"], .05)
        _, trial = self.trial(design, duration_s=.02, probe_size_mm=.2)
        self.assertEqual(trial["probeSpec"]["massG"], .005)

    def test_contact_groups_and_mass(self):
        self.design(ARM)
        scene = physics.load_scene(self.project)
        for shape, size in (("sphere", 4), ("box", [2, 4, 6]), ("capsule", [3, 9])):
            trial = physics._contact_trial(shape, size, [(0, 0, 0), (1, 0, 0)], None, .35, None, 1, 0, (1, 0, 0), 5)
            m = physics.build_mechanism(scene, self.project, trial=trial)
            pairs = {frozenset(m.model.geom(g).name for g in c.geom) for c in m.data.contact}
            self.assertEqual(pairs, {frozenset(p) for p in (("probe_0", "g_post"), ("probe_1", "g_post"),
                             ("probe_0", "floor"), ("probe_1", "floor"), ("probe_0", "probe_1"))} |
                             ({frozenset((p, "g_arm")) for p in ("probe_0", "probe_1")} & pairs))
            self.assertAlmostEqual(m.model.body("probe_0").mass[0] * 1000, trial.mass_g)
            mesh = dict(sphere=trimesh.creation.icosphere(subdivisions=4, radius=2),
                        box=trimesh.creation.box([2, 4, 6]),
                        capsule=trimesh.creation.capsule(height=6, radius=1.5, count=[64, 64]))[shape]
            expected = np.sort(mesh.principal_inertia_components / mesh.volume * trial.mass_g * 1e-9)
            np.testing.assert_allclose(np.sort(m.model.body("probe_0").inertia), expected, rtol=.01)

    def test_warnings(self):
        self.design(ARM)
        data = self.result(mode="contact-trial", duration_s=.02, probe_positions_mm=[(20, 0, 5)])
        self.assertIn("probe_0 starts inside arm", data["warnings"][0])
        self.design(ARM.replace("pivot=(0, 0, 0)", "axis=(1, 0, 0), pivot=(0, 0, 1)"))
        data = self.result(mode="contact-trial", duration_s=.02, probe_positions_mm=[(60, 0, 1)])
        self.assertIn("below the floor", " ".join(data["warnings"]))

    def test_validation(self):
        self.design(BLOCK)
        for bad in (dict(probe_shape="cone"), dict(probe_size_mm=0), dict(probe_size_mm=[1, 2]),
                    dict(probe_size_mm=math.nan), dict(probe_shape="capsule", probe_size_mm=[4, 4]),
                    dict(probe_positions_mm=[]), dict(probe_positions_mm=[(1, 2)]), dict(probe_mass_g=0),
                    dict(probe_friction=-1), dict(target_zone_mm=(1, 2, 3)), dict(sweep_phases=0),
                    dict(sweep_phases=49), dict(sweep_phases=1.5), dict(travel_speed_mm_s=math.inf),
                    dict(travel_dir=(0, 0, 0)), dict(settle_speed_mm_s=-1), dict(free_base=True), dict(rpm=10)):
            with self.subTest(bad), self.assertRaises(ValueError):
                physics.simulate(self.project, mode="contact-trial", **bad)
        self.assertFalse((self.project / "try_physics.json").exists())


    def test_untouched_probe_only_feels_the_floor(self):
        _, trial = self.trial(ARM, rpm=30, duration_s=.3, probe_mass_g=100, probe_size_mm=10,
                              probe_positions_mm=[(-60, 0, 5), (25, 6.5, 5)])
        still, pushed = trial["trials"][0]["probes"]
        self.assertEqual(still["maxPartContactForceN"], 0.)
        self.assertIs(still["touchedByPart"], False)
        self.assertGreater(still["maxFloorContactForceN"], .5)
        self.assertLess(still["maxFloorContactForceN"], 2)  # its weight of 0.98 N, and settling at the start
        self.assertEqual(still["maxContactForceN"], still["maxFloorContactForceN"])
        self.assertIs(pushed["touchedByPart"], True)
        self.assertGreater(pushed["maxPartContactForceN"], 0)
        self.assertEqual(trial["summary"]["touchedProbes"], 1)
        self.assertEqual(trial["summary"]["maxPartContactForceN"], pushed["maxPartContactForceN"])
        _, trial = self.trial(ARM, rpm=30, duration_s=.1, probe_mass_g=100, probe_positions_mm=[(-60, 0, 1)])
        self.assertEqual((trial["summary"]["touchedProbes"], trial["summary"]["maxPartContactForceN"]), (0, 0.))
        # Two probes that press on each other do not count as touched by a part.
        _, trial = self.trial(ARM, duration_s=.1, probe_size_mm=4, probe_positions_mm=[(-60, 0, 2), (-60, 1, 5.8)])
        for probe in trial["trials"][0]["probes"]:
            self.assertGreater(probe["maxContactForceN"], 0)
            self.assertFalse(probe["touchedByPart"] or probe["maxPartContactForceN"])


class ConcaveCollision(TemporaryProject):
    DROP = dict(mode="contact-trial", duration_s=.6, probe_size_mm=6, probe_positions_mm=[(3, 4, 26)],
                target_zone_mm=(-18, -18, 2, 18, 18, 18))

    def test_probe_falls_into_a_trough_unless_its_hull_closes_it(self):
        self.design(TROUGH)
        for collision in (None, "auto", "sdf"):
            with self.subTest(collision=collision):
                data = self.result(**self.DROP, collision=collision)
                self.assertEqual(data["warnings"], [])
                self.assertEqual(data["collision"], collision or "auto")
                self.assertEqual(data["contactTrial"]["summary"]["captureRate"], 1.)
                self.assertAlmostEqual(data["contactTrial"]["trials"][0]["probes"][0]["endMm"][2], 5, delta=.1)
                self.assertEqual(data["scope"]["contacts"]["collisionShapes"], dict(sdf=["trough"], hull=[]))
                limits = " ".join(data["scope"]["limitations"])
                self.assertIn("SDF collision keeps the holes, pockets and gaps open in: trough", limits)
                self.assertNotIn("fills", limits)
        mass = data["total_mass_g"]
        data = self.result(**self.DROP, collision="hull")
        self.assertEqual(data["contactTrial"]["summary"]["captureRate"], 0.)
        self.assertGreater(data["contactTrial"]["trials"][0]["probes"][0]["endMm"][2], 22)
        self.assertEqual(data["warnings"], [
            "Target zone lies inside the convex hull cavity of trough; probes cannot enter under hull collision. "
            "Re-run with --collision auto or --collision sdf."])
        self.assertEqual(data["scope"]["contacts"]["collisionShapes"], dict(sdf=[], hull=["trough"]))
        self.assertIn("fills the holes, pockets and gaps of: trough", " ".join(data["scope"]["limitations"]))
        self.assertEqual(data["total_mass_g"], mass)
        # A zone beside the part, or inside its solid floor, is not a closed cavity.
        for zone in ((30, -5, 0, 40, 5, 10), (-5, -5, .2, 5, 5, 1.8)):
            self.assertEqual(self.result(**{**self.DROP, "target_zone_mm": zone}, collision="hull")["warnings"], [])

    def test_auto_keeps_the_hull_of_convex_parts(self):
        self.design(ARM)
        shapes = {}
        for collision in ("auto", "sdf"):
            data = self.result(mode="contact-trial", duration_s=.02, collision=collision)
            shapes[collision] = data["scope"]["contacts"]["collisionShapes"]
        self.assertEqual(shapes, dict(auto=dict(sdf=[], hull=["post", "arm"]), sdf=dict(sdf=["post", "arm"], hull=[])))

    def test_only_sdf_models_set_its_options(self):
        self.design(TROUGH)
        scene = physics.load_scene(self.project)
        mass, inertia = [], []
        for collision, kind, option in (("auto", mujoco.mjtGeom.mjGEOM_SDF, (12, 40)),
                                        ("hull", mujoco.mjtGeom.mjGEOM_MESH, (10, 40))):
            trial = physics._contact_trial("sphere", 2, [(0, 0, 40)], None, .35, None, 1, 0, (1, 0, 0), 5)
            m = physics.build_mechanism(scene, self.project, trial=trial, collision=collision)
            self.assertEqual(m.model.geom("g_trough").type[0], kind)
            self.assertEqual((m.model.opt.sdf_iterations, m.model.opt.sdf_initpoints), option)
            free = physics._build_free(scene, self.project, friction=.6, assembled=False, height_mm=5, collision=collision)
            mass.append(free.model.body("b_trough").mass[0])
            inertia.append(free.model.body("b_trough").inertia.copy())
        self.assertAlmostEqual(mass[0] / mass[1], 1, places=6)
        np.testing.assert_allclose(inertia[0], inertia[1], rtol=1e-6)

    def test_loose_part_lands_in_a_trough(self):
        self.design(TROUGH + '''    d.part("cube", cq.Workplane("XY", origin=(3, 2, 14)).box(8, 8, 8))\n''')
        # The cube starts inside the trough, so the hull throws it out.
        data = self.result(mode="drop", height_mm=5, collision="auto")
        self.assertEqual(data["scope"]["contacts"]["collisionShapes"], dict(sdf=["trough", "cube"], hull=[]))
        self.assertEqual(data["warnings"], [])
        poses = data["frames"][-1]["poses"]
        self.assertAlmostEqual(poses["cube"]["com"][2] - poses["trough"]["origin"][2], 6, delta=.3)
        self.assertTrue(data["settled"])
        self.assertAlmostEqual(data["frames"][1]["t"], .016)
        data = self.result(mode="drop", height_mm=5)
        self.assertEqual(data["scope"]["contacts"]["collisionShapes"]["hull"], ["trough", "cube"])
        self.assertIn("Initial contact penetration", " ".join(data["warnings"]))

    def test_open_mesh_and_refused_sdf_fall_back_with_a_warning(self):
        self.design(TROUGH)
        scene = physics.load_scene(self.project)
        whole = scene["parts"][0]["mesh"]
        self.assertEqual(physics._part_collision_type(whole, "auto"), "sdf")
        trial = lambda: physics._contact_trial("sphere", 2, [(0, 0, 40)], None, .35, (-9, -9, 4, 9, 9, 16), 1, 0,
                                               (1, 0, 0), 5)
        compile_model = physics._compile_model
        for refusal in ("Error: SDF of mesh 'm_trough' failed", "SDF failed"):
            def refuse(xml, parts):
                if xml.find(".//geom[@type='sdf']") is not None:
                    raise ValueError(refusal)
                return compile_model(xml, parts)

            with self.subTest(refusal), patch.object(physics, "_compile_model", refuse):
                m = physics.build_mechanism(scene, self.project, trial=trial(), collision="auto")
                self.assertEqual(m.shapes, dict(trough="hull"))
                self.assertIn("trough: SDF collision rejected", m.warnings[0])
                self.assertEqual(len(m.warnings), 1)
                self.assertIn("fills the holes", " ".join(physics.simulation_scope(
                    scene, "contact-trial", dict(kind="contact-trial", value=dict(drive=None), unit=None, summary="x"),
                    trial=trial(), probe_count=1, shapes=m.shapes)["limitations"]))
        with patch.object(physics, "_compile_model", side_effect=ValueError("something else")):
            with self.assertRaisesRegex(ValueError, "something else"):
                physics.build_mechanism(scene, self.project, trial=trial(), collision="auto")
        whole.update_faces(np.arange(len(whole.faces)) > 0)
        self.assertEqual(physics._part_collision_type(whole, "sdf"), "mesh")
        for collision, count in (("auto", 1), ("sdf", 1), ("hull", 0)):
            m = physics.build_mechanism(scene, self.project, trial=trial(), collision=collision)
            self.assertEqual(sum("trough is not a watertight solid" in w for w in m.warnings), count)

    def test_collision_option(self):
        self.design(SMALL)
        with self.assertRaises(ValueError):
            physics.simulate(self.project, collision="exact")
        data = self.result(mode="mechanism", duration_s=.02, collision="sdf")
        self.assertIn("collision sdf was ignored", data["warnings"][0])
        self.assertEqual(data["scope"]["contacts"]["collisionShapes"], dict(sdf=[], hull=[]))
        data = self.result(mode="mechanism", duration_s=.02, collision="sdf", free_base=True)
        self.assertEqual(data["scope"]["contacts"]["collisionShapes"], dict(sdf=["base", "wheel"], hull=[]))

    def test_zone_travels_with_a_part(self):
        self.design(SCOOP)
        spec = dict(mode="contact-trial", duration_s=.9, travel_speed_mm_s=80, probe_size_mm=6,
                    probe_positions_mm=[(35, 3, 3)], target_zone_mm=(-16, -16, 0, 20, 16, 17))
        data = self.result(**spec, target_zone_part="scoop")
        self.assertEqual(data["warnings"], [])
        self.assertGreater(data["frames"][-1]["poses"]["scoop"]["origin"][0], 60)
        trial = data["contactTrial"]
        self.assertEqual((trial["targetZonePart"], data["scope"]["input"]["targetZonePart"]), ("scoop", "scoop"))
        probe, = trial["trials"][0]["probes"]
        self.assertIs(probe["captured"], True)
        self.assertLess(probe["zoneRelativeSpeedMmS"], 5)
        self.assertGreater(probe["finalSpeedMmS"], 60)
        self.assertGreater(probe["displacementMm"], 20)
        self.assertAlmostEqual(probe["zoneRelativeEndMm"][0], -16 + 3, delta=.3)  # against the rear wall
        self.assertAlmostEqual(probe["endMm"][0] - probe["zoneRelativeEndMm"][0], 72, delta=.1)
        self.assertTrue(data["settled"])
        self.assertIn("zoneRelativeSpeedMmS", data["scope"]["evaluatedMetrics"])
        # The same zone in the world is left behind.
        data = self.result(**spec)
        probe, = data["contactTrial"]["trials"][0]["probes"]
        self.assertIs(probe["captured"], False)
        self.assertNotIn("zoneRelativeEndMm", probe)
        self.assertIsNone(data["contactTrial"]["targetZonePart"])
        self.assertNotIn("targetZonePart", data["scope"]["input"])

    def test_zone_turns_with_a_part(self):
        self.design(CARRIER)
        # At the second start phase the frame stands on the other side, and so does its zone.
        for phases, start in ((1, (30, 0, 2.5)), (2, (-30, 0, 2.5))):
            data = self.result(mode="contact-trial", rpm=30, duration_s=1, probe_size_mm=5, sweep_phases=phases,
                               probe_positions_mm=[start], target_zone_mm=(23, -7, 0, 37, 7, 8), target_zone_part="frame")
            self.assertEqual(data["warnings"], [])
            probe, = data["contactTrial"]["trials"][-1]["probes"]
            turned = np.radians(data["frames"][-1]["phase"] * 360)
            self.assertGreater(data["mechanism"]["turns"], .4)
            x, y, _ = probe["endMm"]
            local = [x * math.cos(turned) + y * math.sin(turned), y * math.cos(turned) - x * math.sin(turned)]
            np.testing.assert_allclose(probe["zoneRelativeEndMm"][:2], local, atol=.01)
            np.testing.assert_allclose(local, (33.5, -3.5), atol=.3)
            self.assertGreater(probe["finalSpeedMmS"], 60)
            self.assertLess(probe["zoneRelativeSpeedMmS"], 5)
            self.assertIs(probe["captured"], True)

    def test_zone_part_validation(self):
        self.design(CARRIER)
        zone = dict(target_zone_mm=(0, 0, 0, 1, 1, 1))
        with self.assertRaisesRegex(ValueError, "Unknown target_zone_part: lid"):
            physics.simulate(self.project, mode="contact-trial", target_zone_part="lid", **zone)
        with self.assertRaisesRegex(ValueError, "requires target_zone_mm"):
            physics.simulate(self.project, mode="contact-trial", target_zone_part="frame")
        # A fixed part leaves the zone where it is.
        data = self.result(mode="contact-trial", duration_s=.05, target_zone_part="post", probe_size_mm=5,
                           probe_positions_mm=[(-60, 0, 2.5)], target_zone_mm=(-61, -1, 0, -59, 1, 5))
        probe, = data["contactTrial"]["trials"][0]["probes"]
        self.assertEqual(probe["endMm"], probe["zoneRelativeEndMm"])
        self.assertTrue(probe["captured"])


class ScatteredProbes(TemporaryProject):
    def starts(self, **options):
        data = self.result(mode="contact-trial", duration_s=.02, **options)
        return data, np.array([p["startMm"] for p in data["contactTrial"]["trials"][0]["probes"]])

    def test_seed_and_clearance(self):
        self.design(ARM)
        spec = dict(probe_size_mm=4, probe_count=6, probe_region_mm=(40, 20, 6, -10, -20, -30))
        data, first = self.starts(**spec, probe_seed=42)
        self.assertEqual(data["warnings"], [])
        _, again = self.starts(**spec, probe_seed=42)
        np.testing.assert_array_equal(first, again)
        _, other = self.starts(**spec, probe_seed=43)
        self.assertGreater(np.abs(first - other).max(), 1)
        for points in (first, other):
            self.assertEqual(len(points), 6)
            self.assertTrue((points[:, 2] >= 2 - 1e-9).all())  # on the floor or above it
            self.assertTrue(((points[:, :2] >= (-10, -20)) & (points[:, :2] <= (40, 20))).all())
            gaps = np.linalg.norm(points[:, None] - points[None], axis=2)[~np.eye(6, dtype=bool)]
            self.assertGreaterEqual(gaps.min(), 4.2 - .002)
            for part in physics.load_scene(self.project)["parts"]:
                self.assertFalse(physics._inside_mesh(part["mesh"], points).any())
        spec = data["contactTrial"]["probeSpec"]
        self.assertEqual(spec["count"], 6)
        self.assertEqual(spec["scatter"], dict(count=6, regionMm=dict(min=[-10, -20, -30], max=[40, 20, 6]), seed=42))

    def test_explicit_probes_come_first(self):
        self.design(ARM)
        data, points = self.starts(probe_positions_mm=[(60, 0, 1)], probe_region_mm=(50, -30, 0, 90, 30, 0))
        self.assertEqual(points[0].tolist(), [60, 0, 1])
        self.assertEqual((len(points), data["contactTrial"]["probeSpec"]["scatter"]["count"]), (9, 8))
        self.assertEqual(data["scope"]["input"]["value"]["probeCount"], 9)
        data, _ = self.starts(probe_positions_mm=[(60, 0, 1)], probe_count=3)
        self.assertIn("probe_count was ignored", data["warnings"][0])
        self.assertNotIn("scatter", data["contactTrial"]["probeSpec"])

    def test_places_are_free_at_every_start_phase(self):
        self.design(ARM)
        data, _ = self.starts(probe_size_mm=4, probe_count=12, probe_region_mm=(-40, -40, 2, 40, 40, 2), sweep_phases=4)
        self.assertEqual(data["warnings"], [])

    def test_real_cavity_is_free(self):
        self.design(TROUGH)
        region = dict(probe_size_mm=3, probe_count=5, probe_region_mm=(-15, -15, 4, 15, 15, 16))
        for collision, blocked in (("auto", False), ("hull", True)):
            data, _ = self.starts(**region, collision=collision)
            self.assertEqual(any("No free place" in w for w in data["warnings"]), blocked)

    def test_crowded_region_and_validation(self):
        self.design(ARM)
        data, points = self.starts(probe_size_mm=4, probe_count=5, probe_region_mm=(60, 0, 2, 61, 1, 2))
        self.assertEqual(len(points), 5)
        self.assertIn("No free place found in probe_region_mm for probe_1", data["warnings"][0])
        region = dict(probe_region_mm=(0, 0, 0, 1, 1, 1))
        for bad in (dict(probe_count=4), dict(probe_count=0, **region), dict(probe_count=65, **region),
                    dict(probe_count=1.5, **region), dict(probe_seed=-1, **region),
                    dict(probe_region_mm=(0, 0, 0, 1, 1)), dict(probe_region_mm=(0, 0, 0, 1, 1, math.inf))):
            with self.subTest(bad), self.assertRaises(ValueError):
                physics.simulate(self.project, mode="contact-trial", **bad)


class Results(TemporaryProject):
    def test_revision_of_the_simulated_design(self):
        self.design(SMALL)
        summary = physics.simulate(self.project, mode="mechanism", duration_s=.02)
        saved = json.loads((self.project / "try_physics.json").read_text())
        before = pipeline.revision(self.project.resolve())
        self.assertEqual((saved["revision"], summary["revision"]), (before, before))
        self.design(SMALL.replace(".box(10, 8, 4))", ".box(10, 8, 4), density=2.7)"))
        self.assertNotEqual(pipeline.revision(self.project.resolve()), saved["revision"])
        self.assertEqual(physics.simulate(self.project, mode="drop", duration_s=.02)["revision"],
                         pipeline.revision(self.project.resolve()))

    def test_options_of_another_mode_are_named(self):
        self.design(SMALL)
        for options in (dict(probe_positions_mm=[(0, 0, 1)]), dict(target_zone_mm=(0, 0, 0, 1, 1, 1)),
                        dict(target_zone_part="wheel"), dict(probe_region_mm=(0, 0, 0, 1, 1, 1)), dict(probe_count=1),
                        dict(sweep_phases=2), dict(travel_speed_mm_s=5.), dict(probe_mass_g=1.)):
            with self.subTest(options):
                data = self.result(mode="mechanism", duration_s=.02, **options)
                self.assertTrue(any(next(iter(options)) in w and "contact-trial" in w and "ignored" in w
                                    for w in data["warnings"]))
        for mode in ("mechanism", "drop"):
            data = self.result(mode=mode, assembled=True, duration_s=.02, probe_size_mm=[2.], travel_dir=[1., 0., 0.])
            self.assertEqual(data["warnings"], [])


class Trajectories(TemporaryProject):
    def setUp(self):
        super().setUp()
        self.design(SMALL)
        self.file = self.project / "solver.json"
        self.output = self.project / trajectory.OUTPUT

    def load(self, data, **options):
        self.file.write_text(json.dumps(data))
        return trajectory.import_trajectory(self.project, self.file, **options)

    def test_import(self):
        result = self.load(dict(source="Particle solver", notes="planar", units="m", dt_s=.1, frames=[
            dict(parts=dict(wheel=dict(translation=[.001, 0, 0], quat=[2, 0, 0, 0])), markers=[[.01, -.02, .003]]),
            dict(parts=dict(wheel=dict(origin=[.002, 0, 0])),
                 probes=[dict(id="a", pos=[.011, -.02, .003], radius=.0005, color="#FF0000")])]))
        page = str((self.project / "t3_preview.html").resolve())
        self.assertEqual(result, dict(
            ok=True, external=True, source="Particle solver", notes="planar", units="mm",
            revision=pipeline.revision(self.project.resolve()), durationS=.1, frameCount=2, markerCount=1,
            animatedParts=["wheel"], output=str(self.output.resolve()), inlineHtml=page, show=[
                dict(tool="preview_open", via=f"t3build studio {self.project.resolve()} --no-browser", keepOpen=True),
                dict(tool="html_render", file=page)]))
        saved = json.loads(self.output.read_text())
        self.assertEqual(saved["format"], "t3build-trajectory-v1")
        self.assertEqual(saved["frames"], [
            dict(t=0, parts=dict(wheel=dict(origin=[1, 0, 0], quat=[1, 0, 0, 0])),
                 markers=[dict(pos=[10, -20, 3], r=1, c="#f59e0b")]),
            dict(t=.1, parts=dict(wheel=dict(origin=[2, 0, 0], quat=[1, 0, 0, 0])),
                 markers=[dict(pos=[11, -20, 3], r=.5, c="#ff0000", id="a")])])
        self.assertEqual(trajectory.load_trajectory(self.project), saved)
        self.assertIn("Particle solver", Path(page).read_text(encoding="utf-8"))
        result = self.load(dict(source="File", notes="old", frames=[dict(t=2, markers=[[0, 0, 0]])]), source="Mine", notes="new")
        self.assertEqual((result["source"], result["notes"], result["durationS"]), ("Mine", "new", 0))
        self.assertEqual(self.load(dict(frames=[{}]))["source"], "External solver")

    def test_long_unordered_and_unknown(self):
        frames = [dict(markers=[dict(id=k, pos=[ord(k), i, 0]) for k in ("ab" if i % 2 else "ba")]) for i in range(1500)]
        result = self.load(dict(frames=frames))
        self.assertEqual((result["frameCount"], result["sourceFrameCount"]), (600, 1500))
        self.assertIn("600 of 1500", result["warnings"][0])
        saved = trajectory.load_trajectory(self.project)["frames"]
        self.assertEqual([saved[0]["markers"][0]["pos"][1], saved[-1]["markers"][0]["pos"][1]], [0, 1499])
        self.assertEqual({tuple(m["id"] for m in f["markers"]) for f in saved}, {("b", "a")})
        result = self.load(dict(frames=[dict(parts=dict(gate=dict(origin=[0, 0, 0])))]))
        self.assertIn("no part gate", result["warnings"][0])

    def test_refusals_keep_the_last_import(self):
        self.load(dict(frames=[dict(markers=[[1, 2, 3]])]))
        before = self.output.read_bytes()
        pose = lambda **p: [dict(parts=dict(wheel=p))]
        for name, bad in dict(
                nan=dict(frames=[dict(markers=[[math.nan, 0, 0]])]), inf=dict(frames=pose(origin=[0, math.inf, 0])),
                quat=dict(frames=pose(origin=[0, 0, 0], quat=[0, 0, 0, 0])), pose=dict(frames=pose(quat=[1, 0, 0, 0])),
                empty=dict(frames=[]), missing={}, units=dict(units="inch", frames=[{}]), time=dict(frames=[dict(t=-1)]),
                order=dict(frames=[dict(t=1), dict(t=1)]), many=dict(frames=[{}] * 2001), text=dict(frames=[dict(t="1")]),
                radius=dict(frames=[dict(markers=[dict(pos=[0, 0, 0], radius=0)])]), dt=dict(dt_s=0, frames=[{}]),
                color=dict(frames=[dict(markers=[dict(pos=[0, 0, 0], color="red")])]), short=dict(frames=[dict(markers=[[1, 2]])]),
                format=dict(format="other", frames=[{}]), array=[1]).items():
            with self.subTest(name), self.assertRaises(ValueError):
                self.load(bad)
        for raw in ("{", '{"frames":[{"t":1e999}]}'):
            self.file.write_text(raw)
            with self.subTest(raw), self.assertRaises(ValueError):
                trajectory.import_trajectory(self.project, self.file)
        with patch.object(trajectory, "MAX_BYTES", 10), self.assertRaisesRegex(ValueError, "at most"):
            self.load(dict(frames=[{}]))
        with self.assertRaisesRegex(ValueError, "No trajectory file"):
            trajectory.import_trajectory(self.project, self.project / "none.json")
        with patch.object(physics.os, "replace", side_effect=OSError("disk full")), self.assertRaises(OSError):
            self.load(dict(frames=[dict(markers=[[9, 9, 9]])]))
        self.assertEqual(self.output.read_bytes(), before)
        self.assertEqual(list(self.project.glob(".external_trajectory-*")), [])

    def test_unreadable_store_is_ignored(self):
        self.assertIsNone(trajectory.load_trajectory(self.project))
        good = dict(format=trajectory.FORMAT, units="mm", frames=[dict(t=0)])
        self.output.write_text(json.dumps(good))
        self.assertEqual(trajectory.load_trajectory(self.project)["frameCount"], 1)
        for raw in ("{", "[]", json.dumps({**good, "format": "x"}), json.dumps({**good, "frames": []}),
                    json.dumps({**good, "frames": [dict(t=math.nan)]})):
            self.output.write_text(raw)
            with self.subTest(raw):
                self.assertIsNone(trajectory.load_trajectory(self.project))


class Sections(TemporaryProject):
    def test_coaxial_contours(self):
        self.design(COAXIAL)
        svg = self.project / "out/section.svg"
        result = section.export_section(self.project, plane="yz", offset_mm=7, svg_output=svg)
        saved = json.loads((self.project / "section.json").read_text())
        self.assertEqual(saved, {k: v for k, v in result.items() if k not in ("output", "svg")})
        self.assertEqual(Path(result["output"]), (self.project / "section.json").resolve())
        self.assertEqual((saved["units"], saved["coordinateSystem"]), ("mm", "right-handed assembly mm"))
        self.assertEqual(saved["plane"], dict(name="YZ", originMm=[7, 0, 0], normal=[1, 0, 0], u=[0, 1, 0],
                                              v=[0, 0, 1], offsetMm=7))
        self.assertEqual((saved["partCount"], saved["contourCount"], saved["warnings"]), (3, 4, []))
        self.assertEqual(saved["joints"][0]["parts"], ["core", "sleeve"])
        self.assertEqual(saved["driver"]["span"], 360)
        parts = {p["id"]: p for p in saved["parts"]}
        for pid, radii in (("core", [5]), ("sleeve", [8, 5])):
            contours = sorted(parts[pid]["contours_2d_mm"], key=lambda c: -c["areaMm2"])
            self.assertEqual([c["hole"] for c in contours], [False, True][:len(radii)])
            for contour, r in zip(contours, radii):
                self.assertTrue(contour["closed"])
                self.assertAlmostEqual(contour["areaMm2"] / (math.pi * r**2), 1, delta=.002)
                self.assertAlmostEqual(contour["lengthMm"] / (math.tau * r), 1, delta=.001)
                self.assertLess(np.ptp(np.linalg.norm(contour["points"], axis=1)), .06)
                self.assertNotEqual(contour["points"][0], contour["points"][-1])
        self.assertAlmostEqual(parts["sleeve"]["areaMm2"] / (math.pi * (8**2 - 5**2)), 1, delta=.002)
        self.assertAlmostEqual(parts["base"]["areaMm2"], 120)
        for flat, space in zip(parts["sleeve"]["contours_2d_mm"], parts["sleeve"]["contours_3d_mm"]):
            np.testing.assert_allclose(np.array(space["points"])[:, 1:], flat["points"], atol=1e-9)
            np.testing.assert_allclose(np.array(space["points"])[:, 0], 7, atol=1e-6)
        sleeve = parts["sleeve"]
        self.assertEqual(sleeve["transform4x4"], np.eye(4).tolist())
        self.assertEqual(sleeve["motion"], dict(axis=[1, 0, 0], pivotMm=[0, 0, 0], degrees=360, slideMm=[0, 0, 0]))
        self.assertIsNone(parts["base"]["motion"])
        self.assertEqual((sleeve["process"], sleeve["densityGCm3"]), ("print", 1.24))
        np.testing.assert_allclose(sleeve["boundsMm"], [[0, -8, -8], [20, 8, 8]], atol=.05)
        root = ET.parse(svg).getroot()
        ns = "{http://www.w3.org/2000/svg}"
        self.assertEqual([p.get("id") for p in root.iter(ns + "path")], ["base", "core", "sleeve"])
        self.assertIn("10 mm", [t.text for t in root.iter(ns + "text")])

    def test_planes_and_selection(self):
        self.design(COAXIAL)
        out = self.project / "cut.json"
        result = section.export_section(self.project, part_ids=["sleeve"], output=out)
        self.assertTrue(out.is_file())
        self.assertFalse((self.project / "section.json").exists())
        self.assertNotIn("svg", result)
        self.assertEqual([p["id"] for p in result["parts"]], ["sleeve"])
        self.assertEqual(result["contourCount"], 2)  # both walls of the tube
        self.assertAlmostEqual(result["parts"][0]["areaMm2"], 2 * 3 * 20, delta=.2)
        self.assertEqual(section.export_section(self.project, include_reference=True)["partCount"], 5)
        self.assertEqual(section.export_section(self.project, part_ids=["mark"])["partCount"], 1)
        for normal in ((0, 0, 5), (1, 0, 0), (0, 1, 0), (1, 1, 1), (-1, 2, .3)):
            plane = section.export_section(self.project, normal=normal, origin_mm=(10, 0, 0))["plane"]
            basis = np.array([plane["u"], plane["v"], plane["normal"]])
            np.testing.assert_allclose(basis @ basis.T, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(basis), 1)
            np.testing.assert_allclose(plane["normal"], np.array(normal) / np.linalg.norm(normal))
        # A cut at 45° through the core is an ellipse with sqrt(2) times the area.
        tilted = section.export_section(self.project, normal=(1, 0, 1), origin_mm=(10, 0, 0), part_ids=["core"])
        self.assertAlmostEqual(tilted["parts"][0]["areaMm2"] / (25 * math.pi * math.sqrt(2)), 1, delta=.002)
        with self.assertRaisesRegex(ValueError, "Unknown part: missing"):
            section.export_section(self.project, part_ids=["core", "missing"])
        for bad in (dict(plane="AB"), dict(normal=(0, 0, 0)), dict(offset_mm=math.nan), dict(origin_mm=(1, 2))):
            with self.subTest(bad), self.assertRaises(ValueError):
                section.export_section(self.project, **bad)

    def test_misses_are_explained(self):
        self.design(COAXIAL)
        svg = self.project / "empty.svg"
        result = section.export_section(self.project, offset_mm=500, svg_output=svg)
        self.assertEqual(result["contourCount"], 0)
        self.assertIn("does not cut", result["warnings"][0])
        ET.parse(svg)
        result = section.export_section(self.project, plane="YZ", offset_mm=20, part_ids=["core"])
        self.assertIn("core only touches the plane", result["warnings"][0])


class Live(TemporaryProject):
    def test_mesh_budget(self):
        import base64
        from open3dbuilds import t3_preview

        mesh = trimesh.creation.icosphere(subdivisions=5)
        self.assertGreater(len(mesh.faces), 3500)
        packed = t3_preview._pack_mesh_b64(mesh.vertices, mesh.faces, max_faces=3500)
        verts = np.frombuffer(base64.b64decode(packed["vb"]), dtype="<f4").reshape(-1, 3)
        idx_dtype = "<u2" if packed["fi"] == 2 else "<u4"
        faces = np.frombuffer(base64.b64decode(packed["fb"]), dtype=idx_dtype).reshape(-1, 3)
        self.assertGreater(len(faces), 0)
        self.assertLessEqual(len(faces), 3500)
        self.assertLess(int(faces.max()), len(verts))

    def test_free_auto_and_payload(self):
        self.design(PAYLOAD)
        for assembled in (False, True):
            e = self.engine(assembled=assembled)
            self.assertEqual(e.mode, "free")
            self.assertIsNone(e.info()["driver"])
            self.assertEqual(e.model.ngeom, 4)  # floor, bench, shell, lid
            self.assertEqual(e.latest()["joints"], {})
            self.assertEqual(e.command(dict(cmd="drive", value=True))[0], 409)
            self.assertEqual(e.command(dict(cmd="drop", height=20))[0], 200)
            self.assertEqual(e.command(dict(cmd="flick"))[0], 200)
            e.start()
            q = e.subscribe()
            for _ in range(4):
                state = json.loads(q.get(timeout=2))
            e.unsubscribe(q)
            self.assertEqual(set(state), STATE_KEYS)
            self.assertEqual(len(state["poses"]), 7)
            self.assertNotEqual(state["poses"]["bench"], state["poses"]["pcb"])
            for pid in ("pcb", "port_usb", "comp_cpu", "cut_usb"):
                self.assertEqual(state["poses"][pid], state["poses"]["shell_bottom"])
            self.assertEqual(e.command(dict(cmd="grab_start", part="lid", world_mm=[0, 0, 10]))[0], 200)
            e.close()

    def test_free_base(self):
        self.design(SMALL)
        e = self.engine(free_base=True)
        self.assertTrue(e.info()["freeBase"])
        for i in range(e.model.ngeom):
            geom = e.model.geom(i)
            self.assertEqual((geom.contype[0], geom.conaffinity[0]),
                             (1, 2) if geom.name == "floor" else (2, 1))
        self.assertEqual(set(e.info()["movable"]), {"base", "wheel"})
        initial = e.latest()["poses"]
        self.assertEqual(e.command(dict(cmd="drop"))[0], 200)
        for pid, pose in e.latest()["poses"].items():
            self.assertAlmostEqual(pose["origin"][2], initial[pid]["origin"][2] + 45)
        e.start()
        q = e.subscribe()
        for _ in range(5):
            state = json.loads(q.get(timeout=2))
        self.assertLess(state["poses"]["base"]["origin"][2], initial["base"]["origin"][2] + 45)

    def test_slide_drive(self):
        self.design(SMALL.replace('360, seconds=2, loop=True', '25, unit="mm", seconds=2')
                    .replace('degrees=360', 'slide=(25,0,0)'))
        e = self.engine()
        self.assertEqual(e.info()["driver"]["strokeQ"], 25)
        self.assertEqual(e.command(dict(cmd="drive", value=True, rpm=0))[0], 409)
        self.assertEqual(e.command(dict(cmd="drive", value=True))[0], 200)
        e.start()
        q = e.subscribe()
        for _ in range(4):
            state = json.loads(q.get(timeout=2))
        self.assertEqual(state["rpm"], 0.)
        self.assertGreater(state["joints"]["j_wheel_slide"]["q"], 0.)
        self.assertEqual(state["joints"]["j_wheel_slide"]["unit"], "mm")

    def test_accumulator(self):
        self.design(SMALL)
        e = self.engine()
        q = e.subscribe()
        e.command(dict(cmd="flick"))
        for i in range(60):
            e._advance(1 / 60)
            if i == 0:
                self.assertGreater(e._torque, 0.)
            else:
                self.assertEqual(e._torque, 0.)
            self.assertAlmostEqual(e.data.time, math.floor((i+1) * 500 / 60) * .002)
        self.assertAlmostEqual(e.data.time, 1.)
        e._advance(.75)
        self.assertAlmostEqual(e.data.time, 1.05)
        e.unsubscribe(q)

    def test_validation_grab_and_pause(self):
        self.design(SMALL)
        e = self.engine()
        self.assertFalse((self.project / ".live").exists())
        self.assertEqual(e.info()["engine"], "MuJoCo 4.2.0")
        self.assertEqual(e.info()["driver"], dict(joint="j_wheel_rot", part="wheel",
                                                  type="hinge", strokeQ=360.))
        for bad in ([], {}, {"cmd": "stop"}, {"cmd": "unknown"}, {"cmd": "drive"},
                    dict(cmd="pause", value=1), dict(cmd="drive", value=True, rpm=True),
                    dict(cmd="tilt", degrees=91), dict(cmd="tilt", degrees=-91),
                    dict(cmd="tilt", degrees=float("nan")), dict(cmd="flick", scale=5.1),
                    dict(cmd="flick", dir=0), dict(cmd="flick", scale=.09),
                    dict(cmd="drop", height=float("inf")), dict(cmd="grab_move", target_mm=[1, 2]),
                    dict(cmd="grab_start", part="wheel", world_mm=[1, 2, None]),
                    dict(cmd="reset", padding="x"*65536)):
            status, result = e.command(bad)
            self.assertEqual((status, result["code"]), (400, "bad_request"))
            self.assertFalse(result["ok"])
            self.assertTrue(result["error"])
        for cmd, code in ((dict(cmd="drop"), "not_applicable"),
                          (dict(cmd="grab_start", part="base", world_mm=[0]*3), "not_movable")):
            status, result = e.command(cmd)
            self.assertEqual((status, result["code"]), (409, code))
        e.start()
        e.start()
        self.assertTrue(e._thread.daemon)
        time.sleep(.04)
        self.assertEqual(e.latest()["t"], 0.)
        q = e.subscribe()
        self.assertEqual(q.maxsize, 4)
        self.assertEqual(e.command(dict(cmd="drive", value=True, rpm=-15)),
                         (200, dict(ok=True, mode="mechanism")))
        time.sleep(.2)
        self.assertEqual(q.qsize(), 4)
        self.assertLess(e.latest()["rpm"], -10)
        self.assertLessEqual(e.latest()["seq"] - json.loads(q.get())["seq"], 4)
        e.command(dict(cmd="pause", value=True))
        t = e.latest()["t"]
        time.sleep(.05)
        self.assertEqual(e.latest()["t"], t)
        e.command(dict(cmd="tilt", degrees=-90))
        self.assertEqual(e.latest()["gravityTilt"], -90)
        for x in (6, 9):
            self.assertEqual(e.command(dict(cmd="grab_start", part="wheel", world_mm=[x, 0, 6]))[0], 200)
        e.command(dict(cmd="grab_move", target_mm=[7, 8, 9]))
        np.testing.assert_allclose(e.latest()["tether"], [[9, 0, 6], [7, 8, 9]], atol=1e-9)
        e.command(dict(cmd="pause", value=False))
        time.sleep(.05)
        self.assertGreater(e.latest()["grabN"], 0)
        e.unsubscribe(q)
        t = e.latest()["t"]
        time.sleep(2.05)
        self.assertIsNone(e.latest()["tether"])
        self.assertEqual(e.latest()["t"], t)
        e.command(dict(cmd="reset"))
        self.assertEqual(e.latest()["phase"], 0)
        self.assertFalse(e.latest()["driving"])
        self.assertEqual(e.latest()["gravityTilt"], 0)
        e.command(dict(cmd="flick", dir=-1, scale=.5))
        q = e.subscribe()
        for _ in range(3):
            state = json.loads(q.get(timeout=2))
        self.assertLess(state["rpm"], 0)
        self.assertLess(state["t"], .1)
        e.command(dict(cmd="grab_end"))
        temp = Path(e._tmp.name)
        self.assertTrue(temp.is_dir())
        e.close()
        e.close()
        self.assertFalse(e._thread.is_alive())
        self.assertFalse(temp.exists())

    def test_http(self):
        self.design(SMALL)
        path = self.project / ".live/physics_server.json"
        stop = self.project / ".live/physics_stop"
        thread = threading.Thread(target=live_physics.serve_live_physics, args=(self.project,), daemon=True)
        thread.start()
        try:
            deadline = time.monotonic() + 15
            while not path.is_file() and time.monotonic() < deadline and thread.is_alive():
                time.sleep(.02)
            port = json.loads(path.read_text())["port"]

            def request(method, url, body=None, status=200):
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3)
                try:
                    conn.request(method, url, body, {"Content-Type": "application/json"})
                    response = conn.getresponse()
                    self.assertEqual(response.status, status)
                    raw = response.read()
                    return raw if url == "/" else json.loads(raw)
                finally:
                    conn.close()

            page = request("GET", "/")
            self.assertIn(b"T3 Build", page)
            self.assertIn(b'"defaultTab":"try"', page)
            self.assertEqual(request("GET", "/live-status")["agent"]["active"], False)
            self.assertEqual(request("GET", "/ping")["engine"], "4.2.0")
            self.assertEqual(request("GET", "/physics/info")["mode"], "mechanism")
            for raw in (b"{", b"null", b'{"cmd":"tilt","degrees":1e309}', b" "*65537):
                self.assertEqual(request("POST", "/physics/cmd", raw, 400)["code"], "bad_request")
            self.assertEqual(request("POST", "/cmd", b'{"cmd":"drop"}', 409)["code"], "not_applicable")
            for url in ("/stream", "/physics/stream"):
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3)
                try:
                    conn.request("GET", url)
                    response = conn.getresponse()
                    self.assertEqual(response.getheader("Content-Type"), "text/event-stream")

                    def read():
                        line = response.readline()
                        self.assertTrue(line.startswith(b"data: "))
                        self.assertEqual(response.readline(), b"\n")
                        return json.loads(line[6:])

                    state = read()
                    self.assertEqual(set(state), STATE_KEYS)
                    self.assertEqual(state["v"], 3)
                    self.assertEqual(set(state["poses"]), {"base", "wheel"})
                    self.assertEqual(set(state["poses"]["base"]), {"origin", "quat"})
                    self.assertEqual(set(state["joints"]["j_wheel_rot"]),
                                     {"part", "type", "q", "qd", "unit", "driver"})
                    result = request("POST", "/physics/cmd", b'{"cmd":"drive","value":true,"rpm":10}')
                    self.assertEqual(result, {"ok": True, "mode": "mechanism"})
                    for _ in range(5):
                        current = read()
                    self.assertTrue(current["driving"])
                    self.assertGreater(current["rpm"], 0.)
                    self.assertGreater(current["seq"], state["seq"])
                    self.assertGreater(current["t"], state["t"])
                finally:
                    response.close()
                    conn.close()
            self.assertTrue(request("POST", "/cmd", b'{"cmd":"stop"}')["ok"])
            thread.join(3)
            self.assertFalse(thread.is_alive())
            self.assertFalse(path.exists())
        finally:
            if thread.is_alive():
                stop.touch()
                thread.join(3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
