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

import mujoco
import numpy as np
import trimesh

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
from open3dbuilds import geometry, live, live_physics, physics, pipeline, scene as scene_loader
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
            self.assertEqual(set(mech), set("driverJoint driverPart input inertiaEff damping peakRpm "
                                            "finalRpm turns maxCouplingError joints warnings".split()))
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
