"""The joint tree and the robot controls of the Studio page, offline and with the running engine, and the triangle budget.

Poses of the page are compared with the forward kinematics of MuJoCo, never with the page itself.
"""

from __future__ import annotations

import gzip
import json
from pathlib import Path
import re
import shutil
import sys
import tempfile
import time
import unittest

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
from open3dbuilds import live_physics, pipeline, t3_preview  # noqa: E402
from test_robot_e2e import ARM, FOUR_BAR, HUMANOID  # noqa: E402
from test_studio import BrowserCase, part, publish, write_json  # noqa: E402

DESKTOP, PHONE = (1100, 720), (390, 780)
UNBUILT = "Design edited — run build first"
# Matrices of the page as rows, for every part, in the tab that is open.
MATRICES = "Object.fromEntries(DATA.parts.map(p => [p.id, [0,1,2,3].map(r => [0,1,2,3].map(c => partMatrix(p)[c*4+r]))]))"


def pose_matrix(pose):
    w, x, y, z = pose["quat"]
    out = np.eye(4)
    out[:3, :3] = trimesh.transformations.quaternion_matrix([w, x, y, z])[:3, :3]
    out[:3, 3] = pose["origin"]
    return out


class BudgetTest(unittest.TestCase):
    def test_small_scenes_keep_every_triangle(self):
        self.assertEqual(t3_preview._display_budgets([]), [])
        self.assertEqual(t3_preview._display_budgets([12, 900, 7000]), [12, 900, 7000])
        self.assertEqual(t3_preview._display_budgets([90_000] * 6), [8000] * 6)

    def test_large_scenes_share_the_budget(self):
        for counts in ([20_000] * 23, [20_000] * 60, [12] * 40 + [50_000] * 10, [700] * 60 + [300_000, 40_000], [5000] * 79,
                       [9000] * 200, [700, 1, 12] * 90):
            with self.subTest(len(counts)):
                shown = t3_preview._display_budgets(counts)
                self.assertLessEqual(sum(shown), 48_000)
                floor = min(600, 48_000 // len(counts))
                for n, most in zip(counts, shown):
                    self.assertLessEqual(most, min(n, 8000))
                    self.assertGreaterEqual(most, min(n, floor))
                if sum(min(n, 8000) for n in counts) > 48_000:
                    self.assertGreater(sum(shown), 47_000, "the budget is not used")
        few, many = t3_preview._display_budgets([4000, 12_000] * 10)[:2]
        self.assertAlmostEqual(many / few, 3, delta=0.4)

    def test_a_detailed_scene_stays_light(self):
        ball = trimesh.creation.icosphere(subdivisions=4, radius=8)
        with tempfile.TemporaryDirectory(prefix="o3d_test_") as tmp:
            parts = {}
            for i in range(30):
                mesh = ball.copy()
                mesh.apply_translation((20 * (i % 6), 20 * (i // 6), 8))
                key = f"ball_{i}" if i else "case"  # `publish` needs one of this name
                parts[key] = (mesh, part(key, bed=1))
            publish(Path(tmp), "v001", parts)
            page, data = t3_preview.render_html(Path(tmp))
        faces = [len(t3_preview.base64.b64decode(p["fb"])) // (3 * p["fi"]) for p in data["parts"]]
        self.assertGreater(len(ball.faces) * 30, 150_000)
        self.assertLessEqual(sum(faces), 48_000)
        self.assertGreater(min(faces), 599)
        self.assertLess(len(gzip.compress(page.encode())), 1_300_000)


class RobotPage(BrowserCase):
    """The design is built once. Every test gets its own copy."""

    DESIGN = None

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        folder = tempfile.TemporaryDirectory(prefix="o3d_robot_")
        cls.addClassCleanup(folder.cleanup)
        cls.built = Path(folder.name) / "built"
        cls.built.mkdir()
        (cls.built / "design.py").write_text(cls.DESIGN, encoding="utf-8")
        pipeline.build(cls.built)

    def setUp(self):
        super().setUp()
        self.addCleanup(lambda: self.assertEqual(self.page("logged"), []))

    def prepare(self):
        shutil.copytree(self.built, self.project, dirs_exist_ok=True)

    def resize(self, size):
        self.page("size", width=size[0], height=size[1])
        self.addCleanup(lambda: self.page("size", width=DESKTOP[0], height=DESKTOP[1]))

    def offline(self, tab="editor", size=DESKTOP):
        self.resize(size)
        file = Path(t3_preview.export_preview(self.project)["html"])
        self.page("goto", url=file.as_uri() + f"?tab={tab}")
        if not self.page.js("drawerOpen"):
            self.page("click", sel="#btn-drawer" if tab == "editor" else "#try-joints")
        return self.page

    def slide(self, joint, value):
        self.page.js(f"""(() => {{ const s = document.querySelector('[data-set-joint="{joint}"]'); s.value = {value};
          s.dispatchEvent(new Event('input', {{ bubbles: true }})); }})()""")

    def engine_poses(self, pose=None, **joints):
        """Where MuJoCo places every part, relative to the first link."""
        engine = live_physics.LivePhysicsEngine(self.project)
        try:
            engine.sim.robot.place(engine.model, engine.data, pose)
            for name, value in joints.items():
                engine.data.joint(name).qpos[0] = value * engine.sim.robot.graph.joints[name].si
            engine._mj.mj_forward(engine.model, engine.data)
            return self.relative({key: pose_matrix(p) for key, p in engine._state()["poses"].items()})
        finally:
            engine.close()

    def relative(self, matrices):
        base = np.linalg.inv(np.array(matrices[self.BASE]))
        return {key: base @ np.array(m) for key, m in matrices.items()}

    def assert_same_poses(self, expected, mm=0.05):
        shown = self.relative(self.page.js(MATRICES))
        for key, m in expected.items():
            np.testing.assert_allclose(shown[key][:3, 3], m[:3, 3], atol=mm, err_msg=key)
            np.testing.assert_allclose(shown[key][:3, :3], m[:3, :3], atol=2e-3, err_msg=key)


class HumanoidOfflineTest(RobotPage):
    DESIGN, BASE = HUMANOID, "pelvis"

    def test_page_is_small_and_has_no_viewport_units(self):
        page, data = t3_preview.render_html(self.project)
        markup = re.sub(r'<script[^>]*type="application/octet-stream"[^>]*>.*?</script>', "", page, flags=re.S)
        self.assertEqual(re.findall(r"[\d.]+\s*vh\b", markup), [])
        self.assertEqual(re.findall(r"[\d.]+\s*vh\b", json.dumps(t3_preview._studio_scripts())), [])
        faces = sum(len(t3_preview.base64.b64decode(p["fb"])) // (3 * p["fi"]) for p in data["parts"])
        self.assertLessEqual(faces, 48_000)
        size, packed = len(page.encode()), len(gzip.compress(page.encode(), 9))
        print(f"humanoid page: {size / 1024:.1f} KB, gzip {packed / 1024:.1f} KB, {faces} triangles")
        self.assertLess(packed, 400_000)
        self.assertEqual((len(data["robotTree"]["joints"]), len(data["robotTree"]["symmetry"]), data["unbuiltEdits"]), (21, 9, False))

    def test_tree_groups_both_sides(self):
        for size in (DESKTOP, PHONE):
            with self.subTest(size):
                page = self.offline(size=size)
                rows = page.js("[...document.querySelectorAll('.rj-row')].map(r => [r.querySelector('.rj-name').textContent, r.querySelectorAll('input').length])")
                self.assertEqual(sorted(rows), sorted([[n, 1] for n in (
                    "waist_yaw", "waist_pitch", "neck", "hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle",
                    "shoulder_pitch", "shoulder_roll", "elbow", "wrist")]))
                order = [name for name, _ in rows]
                self.assertLess(order.index("knee"), order.index("ankle"))
                # Nothing runs out of the panel at the side, and the page does not scroll.
                self.assertEqual(page.js("""(() => { const box = document.getElementById('robot-box').getBoundingClientRect();
                  return [...document.querySelectorAll('#robot-box *')].filter(e => { const r = e.getBoundingClientRect(); return r.right > box.right + 1 || r.left < box.left - 1; }).map(e => e.className); })()"""), [])
                self.assertLessEqual(page.js("document.documentElement.scrollWidth - innerWidth"), 0)
                self.assertGreater(page.js("Math.min(...[...document.querySelectorAll('.rj-line input')].map(e => e.offsetWidth))"), 90)
                self.assertEqual(page.js("[...document.querySelectorAll('.rj-name')].filter(e => e.scrollWidth > e.clientWidth + 1).map(e => e.textContent)"), [])
                self.assertEqual(self.page("logged"), [])

    def test_folding(self):
        page = self.offline()
        page("click", sel='[data-fold="waist_yaw"]')
        self.assertEqual(page.js("document.querySelectorAll('.rj-row').length"), 6)
        self.assertEqual(page.js("[document.activeElement.dataset.fold, document.activeElement.getAttribute('aria-expanded')]"), ["waist_yaw", "false"])
        page("click", sel='[data-fold="waist_yaw"]')
        self.assertEqual(page.js("document.querySelectorAll('.rj-row').length"), 12)

    def test_a_joint_shows_all_that_hangs_on_it(self):
        page = self.offline()
        chosen = "[...highlightedPartIds].sort()"
        page("click", sel='[data-joint="hip_pitch_l"]')
        leg = ["foot_l", "shin_cover_l", "shin_l", "thigh_l"]
        self.assertEqual(page.js(chosen), leg)
        self.assertEqual(page.js("DATA.parts.filter(p => jointStyle(p, partStyle(p)).terra).map(p => p.id).sort()"), leg)
        page("click", sel='[data-joint="pair:hip_pitch"]')
        self.assertEqual(page.js(chosen), sorted(leg + [n[:-1] + "r" for n in leg]))
        self.assertEqual(page.js("[...document.querySelectorAll('.rj-tree .active')].map(b => b.dataset.joint)"), ["pair:hip_pitch"])
        page("click", sel='[data-joint="waist_yaw"]')
        self.assertEqual(page.js("highlightedPartIds.has('hand_r') && highlightedPartIds.has('head') && !highlightedPartIds.has('pelvis') && !highlightedPartIds.has('foot_l')"), True)
        page("click", sel='[data-joint="waist_yaw"]')
        self.assertEqual(page.js(chosen), [])

    def test_poses_match_the_engine(self):
        page = self.offline()
        page("click", sel='#robot-box [data-pose="crouch"]')
        self.assertEqual(page.js("[robot.pose, robot.q.knee_l, document.querySelector('[data-joint-value=\"knee_l\"]').textContent]"), ["crouch", 60, "60°"])
        self.assert_same_poses(self.engine_poses("crouch"))
        # It stands on the floor instead of hanging from the pelvis.
        lowest = "Math.min(...DATA.parts.flatMap(p => { const m = partMatrix(p); return Array.from({length: p.v.length / 3}, (_, i) => matPt(m, p.v.slice(3*i, 3*i+3))[2]); }))"
        self.assertAlmostEqual(page.js(lowest), 0, delta=0.05)
        self.assertLess(page.js("partMatrix(DATA.parts.find(p => p.id === 'pelvis'))[14]"), -80)
        page("click", sel='#robot-box [data-pose="stand"]')
        self.assertEqual(page.js("[robot.pose, document.querySelector('#robot-box [data-pose=\"stand\"]').getAttribute('aria-pressed')]"), ["stand", "true"])
        self.assert_same_poses(self.engine_poses("stand"))

    def test_sliders_move_both_sides_as_mirror_images(self):
        page = self.offline()
        self.slide("knee_l", 70)
        self.slide("shoulder_roll_l", 90)
        self.assertEqual(page.js("[robot.q.knee_l, robot.q.knee_r, robot.q.shoulder_roll_l, robot.q.shoulder_roll_r, robot.pose]"), [70, 70, 90, -90, None])
        self.assert_same_poses(self.engine_poses(knee_l=70, knee_r=70, shoulder_roll_l=90, shoulder_roll_r=-90))
        hands = self.relative(page.js(MATRICES))
        com = {p["id"]: p["com"] for p in t3_preview.render_html(self.project)[1]["parts"]}
        left, right = ((hands[k] @ [*com[k], 1])[:3] for k in ("hand_l", "hand_r"))
        np.testing.assert_allclose(left * [1, -1, 1], right, atol=0.1)
        page("click", sel='[data-link="knee"]')
        self.assertEqual(page.js("[document.querySelectorAll('[data-set-joint^=\"knee\"]').length, document.querySelector('[data-link=\"knee\"]').getAttribute('aria-pressed')]"), [2, "false"])
        self.slide("knee_r", 20)
        self.assertEqual(page.js("[robot.q.knee_l, robot.q.knee_r]"), [70, 20])
        self.assertEqual(page.js("[...document.querySelectorAll('[data-joint-value^=\"knee\"]')].map(o => o.textContent)"), ["70°", "20°"])

    def test_try_it_shows_poses_and_no_invented_physics(self):
        for size in (DESKTOP, PHONE):
            with self.subTest(size):
                page = self.offline("try", size)
                self.assertEqual(page.js("[sim.body, mj.on, Boolean(document.getElementById('try-gravity')), Boolean(document.getElementById('try-flick')), Boolean(document.getElementById('try-stats'))]"),
                                 [None, False, False, False, False])
                self.assertIn("t3build studio", page.js("document.getElementById('try-pose-only').textContent"))
                self.assertIn("No physics is computed here", page.js("document.getElementById('calc-scope').textContent"))
                self.assertNotIn("Local physics", page.js("document.body.innerText"))
                before = page.js(MATRICES)
                time.sleep(0.3)
                self.assertEqual(page.js(MATRICES), before)
                page("click", sel='#dock-wrap [data-pose="crouch"]')
                self.assert_same_poses(self.engine_poses("crouch"))
                self.assertLessEqual(page.js("document.getElementById('dock-wrap').getBoundingClientRect().right - innerWidth"), 0)
                self.assertEqual(self.page("logged"), [])

    # Height of the eye, and how many of the parts have their middle on the free stage.
    SEEN = """(() => { const { left, top, right, bottom } = freeArea(), w = canvas.clientWidth, h = canvas.clientHeight, vp = cameraVp(w, h);
      const at = DATA.parts.map(p => project2D(vp, matPt(partMatrix(p), p.com), w, h));
      return [getEye()[2], at.filter(p => p && p[0] > left && p[0] < right && p[1] > top && p[1] < bottom).length / at.length]; })()"""

    def stroke(self, kind, start, by, steps=10):
        """One stroke of the mouse, its right button, or of one or two fingers. Gives what is seen after every step."""
        page, seen = self.page, []
        fingers = [[start[0] + 50 * i, start[1]] for i in range(2 if kind == "two fingers" else 1)]
        mouse, button = kind in ("left", "right"), {"button": kind}
        if mouse:
            page("mouse", do="move", args=start)
            page("mouse", do="down", args=[button])
        else:
            page("touch", type="touchStart", points=fingers)
        for k in range(1, steps + 1):
            at = [[x + by[0] * k / steps, y + by[1] * k / steps] for x, y in fingers]
            if mouse:
                page("mouse", do="move", args=at[0])
            else:
                page("touch", type="touchMove", points=at)
            seen.append(page.js(self.SEEN))
        if mouse:
            page("mouse", do="up", args=[button])
        else:
            page("touch", type="touchEnd", points=[])
        return seen

    def test_the_eye_never_goes_below_the_desk(self):
        for size, orbit, pan in (((1280, 800), "left", "right"), ((390, 844), "one finger", "two fingers")):
            for kind, least in ((orbit, 0.9), (pan, 0.3)):
                with self.subTest(size=size, kind=kind):
                    page = self.offline("try", size)
                    page("click", sel="#try-joints")  # closes the panel again
                    page("click", sel="#btn-try-resetview")
                    time.sleep(0.4)
                    first = page.js(self.SEEN)
                    self.assertGreater(first[1], 0.9)
                    low = size[1] * 0.45
                    for by in (-180, -260):  # each stroke alone is longer than the 120 px that hid the robot
                        seen = self.stroke(kind, [30, low], (0, by))
                        self.assertGreater(min(eye for eye, _ in seen), 0)
                        self.assertGreater(min(share for _, share in seen), least)
                        self.assertLess(seen[-1][0], first[0])
                    # Nor by going away while the view is as low as it gets, and the next stroke still works.
                    page.js("canvas.dispatchEvent(new WheelEvent('wheel', { deltaY: 900 }))")
                    self.assertGreater(page.js(self.SEEN)[0], 0)
                    self.stroke(orbit, [30, 120], (0, 150))
                    self.assertGreater(page.js(self.SEEN)[0], first[0] / 2)
                    self.assertEqual(self.page("logged"), [])

    def test_the_desk_lifts_any_camera(self):
        """Also one that no pointer moved there, and one that looks at a place below the desk or zooms in close."""
        page = self.offline("try")
        frames = "new Promise(done => requestAnimationFrame(() => requestAnimationFrame(done)))"
        for pitch, z, dist in ((-1.5, 50, 900), (-0.3, -200, 900), (0.2, -900, 300), (1.4, -900, 300), (0.2, 900, 100), (0.0, 400, 20)):
            page.js(f"cam.pitch = {pitch}; cam.target[2] = {z}; cam.dist = {dist}; {frames}")
            eye_z, finite = page.js("[getEye()[2], Number.isFinite(cam.pitch) && Number.isFinite(cam.target[2])]")
            self.assertTrue(finite, (pitch, z, dist))
            self.assertGreater(eye_z, 0, (pitch, z, dist))
        # Zooming in hard and panning down must never produce NaN camera state.
        page("click", sel="#btn-try-resetview")
        for _ in range(15):
            page.js("canvas.dispatchEvent(new WheelEvent('wheel', { deltaY: -120 }))")
        self.stroke("right", [640, 200], (0, 400))
        self.assertTrue(page.js("Number.isFinite(cam.pitch) && Number.isFinite(cam.target[2]) && getEye()[2] > 0"))
        # The Editor has no desk, so there one may look from below.
        page.js(f"switchTab('editor'); cam.pitch = -1.2; {frames}")
        self.assertEqual(page.js("cam.pitch"), -1.2)

    def test_unbuilt_edit_notice(self):
        for size in (DESKTOP, PHONE):
            with self.subTest(size):
                page = self.offline(size=size)
                self.assertTrue(page.js("[...document.querySelectorAll('.build-note')].every(e => e.hidden)"))
        source = self.project / "design.py"
        source.write_text(source.read_text("utf-8") + "\n# taller\n", encoding="utf-8")
        for size in (DESKTOP, PHONE):
            for tab, box in (("editor", "#drawer"), ("try", "#dock-wrap")):
                with self.subTest(tab, size=size):
                    page = self.offline(tab, size)
                    self.assertEqual(page.js(f"document.querySelector('{box} .build-note').innerText"), UNBUILT)
                    self.assertTrue(page.js(f"document.querySelector('{box} .build-note').checkVisibility()"))
                    self.assertFalse(page.js("Boolean(document.querySelector('.rebuild-btn'))"), "nothing could build it here")
        # A page of design.py as it is now is not behind.
        self.assertFalse(t3_preview.render_html(self.project, force_source=True)[1]["unbuiltEdits"])
        pipeline.build(self.project)
        self.assertFalse(t3_preview.render_html(self.project)[1]["unbuiltEdits"])

    def test_physics_of_an_older_version_asks_for_another_run(self):
        for revision, words in (("v000", "Design edited — run physics again"), ("v001", "")):
            write_json(self.project, "try_physics.json", {"mode": "stability", "revision": revision})
            page = self.offline("try")
            self.assertEqual(page.js("document.querySelector('#dock-wrap .build-note').textContent"), words)
            self.assertFalse(page.js("Boolean(document.querySelector('.rebuild-btn'))"))

    def test_an_unfinished_robot_still_has_a_page(self):
        with tempfile.TemporaryDirectory(prefix="o3d_test_") as tmp:
            draft = HUMANOID.replace('joint("neck", "torso", "head", "z", (0, 0, 1410), (-80, 80), SMALL)', "pass")
            (Path(tmp) / "design.py").write_text(draft, encoding="utf-8")
            data = t3_preview.render_html(Path(tmp))[1]
        self.assertEqual((len(data["parts"]), data["robotTree"]), (25, None))


class HumanoidLiveTest(RobotPage):
    DESIGN, BASE, engine = HUMANOID, "pelvis", None  # None: the real engine

    def start(self, size=DESKTOP):
        self.resize(size)
        self.open("try")
        self.page.wait("mj.on", 60000)
        return self.page

    def text(self, selector):
        return self.page.js(f"document.querySelector({json.dumps(selector)}).textContent")

    def test_robot_controls(self):
        for size in (DESKTOP, PHONE):
            with self.subTest(size):
                page = self.start(size)
                self.assertEqual(page.js("[mj.info.mode, mj.state.mode, mj.state.controller, mj.state.pose]"), ["robot", "robot", "hold", "stand"])
                self.assertEqual(page.js("[...document.querySelectorAll('[data-controller]')].map(b => b.textContent)"), ["Hold pose", "Limp", "Manual"])
                self.assertEqual(page.js("document.querySelector('[data-controller].on').dataset.controller"), "hold")
                page("click", sel='#dock-wrap [data-pose="crouch"]')
                page.wait("mj.state.pose === 'crouch' && mj.state.joints.knee_l.q > 50")
                self.assertTrue(page.js("document.querySelector('#dock-wrap [data-pose=\"crouch\"]').classList.contains('on')"))
                page("click", sel='#dock-wrap [data-pose="stand"]')
                page.wait("mj.state.pose === 'stand' && Math.abs(mj.state.joints.knee_l.q) < 8")
                page("click", sel="#try-joints")
                self.slide("elbow_l", -60)
                page.wait("mj.state.controller === 'manual' && mj.state.joints.elbow_l.q < -50 && mj.state.joints.elbow_r.q < -50")
                page.wait("document.querySelector('[data-controller].on').dataset.controller === 'manual'")
                page.wait("Math.abs(document.querySelector('[data-set-joint=\"elbow_l\"]').value - -60) < 1.01")
                self.assertRegex(self.text('[data-joint-value="elbow_l"]'), r"^-(5|6)\d°$")
                for mode in ("limp", "hold", "manual"):
                    page("click", sel=f'[data-controller="{mode}"]')
                    page.wait(f"mj.state.controller === '{mode}'")
                    if mode == "limp":
                        page.wait("mj.state.tilt > 30", 15000)
                        self.assertRegex(self.text("#try-tilt"), r"^\d+\.\d°$")
                        page.wait("document.getElementById('try-effort').textContent === '0%'")
                page("click", sel="#try-restart")
                page.wait("mj.state.controller === 'hold' && mj.state.pose === 'stand' && mj.state.tilt < 5")
                page("click", sel="#try-flick")
                page.wait("mj.state.tilt > 0.5")
                self.assertNotEqual(page.js("document.getElementById('toast').style.display"), "block")
                bars = page.js("(() => { const r = document.getElementById('dock-wrap').getBoundingClientRect(); return [r.left, innerWidth - r.right]; })()")
                self.assertGreaterEqual(min(bars), 0)
                self.assertEqual(self.page("logged"), [])

    def test_a_robot_on_tilted_gravity_stays_in_sight(self):
        """Limp on the steepest slope it slides, and is still there at the end, with the gravity level before it leaves the desk."""
        page = self.start()
        self.assertEqual(page.js("(({ min, max }) => [min, max])(document.getElementById('try-gravity'))"), ["-25", "25"])
        page.js("setTilt(90)")
        page.wait("mj.state.gravityTilt === 25")
        self.assertEqual(self.text("#try-gravity-val"), "25°")
        page("click", sel='[data-controller="limp"]')
        for _ in range(25):
            time.sleep(0.4)
            place, away = page.js("(() => { const at = strayed(); return [matPt(partMatrix(looseParts[0]), looseParts[0].com), V3.len(at.off) / radius]; })()")
            x, y = self.screen(place)
            self.assertTrue(0 < x < DESKTOP[0] and 0 < y < DESKTOP[1], (x, y))
            self.assertLess(away, 6)
            self.assertGreater(place[2], -50)

    def test_parts_follow_the_joints_of_the_engine(self):
        page = self.start()
        page("click", sel='#dock-wrap [data-pose="crouch"]')
        page.wait("mj.state.joints.knee_l.q > 50")
        page("click", sel="#try-pause")
        page.wait("mj.state.paused")
        joints, live = page.js(f"[Object.fromEntries(Object.entries(mj.state.joints).map(([k, j]) => [k, j.q])), {MATRICES}]")
        page.js(f"Object.assign(robot.q, {json.dumps(joints)}); robot.moved = true; stopPhysics();")
        self.assert_same_poses(self.relative(live), mm=0.5)

    def test_switching_the_engine_off_leaves_a_pose(self):
        page = self.start()
        page("click", sel="#try-engine")
        page.wait("!mj.on")
        self.assertEqual([self.text("#try-engine"), page.js("sim.body")], ["Pose view", None])
        self.assertIn("Shows poses only", self.text("#try-pose-only"))

    def test_an_edit_shows_up_while_the_page_is_open(self):
        page = self.page
        self.open("editor")
        self.assertTrue(page.js("document.querySelector('.build-note').hidden"))
        source = self.project / "design.py"
        old = source.read_text("utf-8")
        source.write_text(old + "\n# taller\n", encoding="utf-8")
        page.wait("!document.querySelector('.build-note').hidden")
        self.assertEqual(self.text(".build-note"), UNBUILT)
        self.assertTrue(self.status()["unbuiltEdits"])
        source.write_text(old, encoding="utf-8")
        page.wait("document.querySelector('.build-note').hidden")
        self.assertNotIn("unbuiltEdits", self.status())


class WorkbenchTest(RobotPage):
    """Sliders, the parts list and the button that builds, in the Studio with a real design."""

    DESIGN = """import cadquery as cq
def build(d):
    d.title = "Tray"
    width = d.param("width", 40, 20, 80, label="Width")
    for i in range(9):
        d.param(f"spare_{i}", 10 + i, 1, 40, label=f"Spare {i}")
    if width > 75:
        raise ValueError("Wider than the drawer")
    for i in range(14):
        d.part(f"tile_{i:02d}", cq.Workplane().box(width / 4, 8, 4).translate((0, 11 * i, 2)), label=f"Tile {i}")
"""
    VALUES = "[...document.querySelectorAll('#drawer [data-param]')].map(s => [s.dataset.param, Number(s.value)])"
    SCROLL = "document.querySelector('#drawer .drawer-scroll').scrollTop"

    def start(self, size=DESKTOP):
        self.resize(size)
        self.open("editor")
        if not self.page.js("drawerOpen"):
            self.page("click", sel="#btn-drawer")
            self.settled()
            self.page.js(f"{self.SCROLL} = 0")
        time.sleep(0.4)
        return self.page

    def settled(self):
        """Waits until a smooth scroll has ended."""
        self.page.js(f"new Promise(done => {{ let last = null, same = 0; const look = () => {{ const at = {self.SCROLL}; same = at === last ? same + 1 : 0; last = at; if (same > 15) done(); else requestAnimationFrame(look); }}; look(); }})")

    def middle(self, selector):
        return self.page.js(f"(() => {{ const r = document.querySelector({json.dumps(selector)}).getBoundingClientRect(); return [r.left + r.width / 2, r.top + r.height / 2]; }})()")

    def finger(self, start, by, steps=12, end=True):
        page = self.page
        page("touch", type="touchStart", points=[start])
        for k in range(1, steps + 1):
            page("touch", type="touchMove", points=[[start[0] + by[0] * k / steps, start[1] + by[1] * k / steps]])
        if end:
            page("touch", type="touchEnd", points=[])
            time.sleep(0.35)

    def saved(self):
        file = self.project / "settings.json"
        return json.loads(file.read_text()).get("params", {}) if file.is_file() else {}

    def test_a_finger_scrolls_past_the_sliders(self):
        page = self.start((390, 844))
        first, kept = page.js(self.VALUES), self.saved()
        page.js("globalThis.events = []; for (const t of ['input', 'change']) document.getElementById('drawer').addEventListener(t, e => events.push(t)); void 0")
        travelled = 0
        for share in (0.1, 0.35, 0.6, 0.9):
            for drift in (0, 14, -14):
                page.js(f"document.querySelector('#drawer .drawer-scroll').scrollTop = 0")
                box = page.js("(() => { const r = document.querySelector('[data-param=spare_1]').getBoundingClientRect(); return [r.left, r.width, r.top + r.height / 2]; })()")
                self.finger([box[0] + box[1] * share, box[2]], (drift, -110))
                travelled += page.js(self.SCROLL) > 40
        self.assertEqual(travelled, 12, "every stroke scrolls")
        for share in (0.05, 0.5, 0.95):
            page.js(f"document.querySelector('#drawer .drawer-scroll').scrollTop = 0")
            box = page.js("(() => { const r = document.querySelector('[data-param=spare_0]').getBoundingClientRect(); return [r.left, r.width, r.top + r.height / 2]; })()")
            self.finger([box[0] + box[1] * share, box[2]], (0, 0), steps=1)
        time.sleep(0.8)
        self.assertEqual((page.js(self.VALUES), page.js("events"), self.saved()), (first, [], kept))
        self.assertFalse([r for r in page("requests") if r.startswith("POST")])

    def test_a_finger_moves_a_slider_sideways(self):
        page = self.start((390, 844))
        box = page.js("(() => { const r = document.querySelector('[data-param=width]').getBoundingClientRect(); return [r.left, r.width, r.top + r.height / 2]; })()")
        # From the far end of the track: the value goes on from 40 and does not jump to the finger.
        self.finger([box[0] + box[1] * 0.6, box[2]], (box[1] / 4 + 9, 2), end=False)
        value = page.js("Number(document.querySelector('[data-param=width]').value)")
        self.assertAlmostEqual(value, 55, delta=2.5)
        page("touch", type="touchEnd", points=[])
        page.wait("!document.querySelector('.build-box').hidden")
        self.assertEqual(self.saved()["width"], value)
        self.assertAlmostEqual(page.js("Number(document.querySelector('[data-param=width]').value)"), value)

    def test_reset_of_one_parameter(self):
        page = self.start()
        button = "document.querySelector('[data-reset=\"width\"]')"
        self.assertEqual(page.js("[...document.querySelectorAll('.param-reset')].filter(b => !b.hidden).length"), 0)
        page.js("(() => { const s = document.querySelector('[data-param=width]'); s.value = 62; for (const t of ['input', 'change']) s.dispatchEvent(new Event(t, { bubbles: true })); })()")
        self.assertTrue(page.js(f"{button}.checkVisibility()"))
        self.assertEqual(page.js(f"{button}.title"), "Reset Width to 40 mm")
        page.wait("!document.querySelector('.build-box').hidden")
        page("click", sel='[data-reset="width"]')
        self.assertEqual(page.js(self.VALUES)[0], ["width", 40])
        self.assertTrue(page.js(f"{button}.hidden"))
        page.wait("document.querySelector('.build-box').hidden")

    def test_one_click_builds_the_new_design(self):
        page = self.start()
        self.assertFalse(page.js("Boolean(document.querySelector('.rebuild-btn'))"))
        page.js("(() => { const s = document.querySelector('[data-param=width]'); s.value = 60; s.dispatchEvent(new Event('change', { bubbles: true })); })()")
        page.wait("document.querySelector('#drawer .rebuild-btn')?.checkVisibility()", 3000)
        self.assertEqual((self.text(".build-note"), self.text(".rebuild-btn")), (UNBUILT, "Rebuild"))
        page.js(f"{self.SCROLL} = 90")
        self.assertTrue(page.js("(() => { const r = document.querySelector('.rebuild-btn').getBoundingClientRect(); return document.elementFromPoint(r.left + 9, r.top + 9)?.className === 'rebuild-btn'; })()"), "in reach while scrolled")
        page("click", sel=".rebuild-btn")
        self.assertRegex(self.text(".rebuild-btn"), r"^Building… \d+ s$")
        self.assertTrue(page.js("document.querySelector('.rebuild-btn').disabled"))
        page.wait("typeof DATA !== 'undefined' && DATA.version === 'v002'", 60000)
        page.wait("document.getElementById('toast').textContent === 'Rebuilt as v002'")
        bounds = page.js("DATA.parts[0].bounds")
        self.assertAlmostEqual(bounds[1][0] - bounds[0][0], 15, places=1)
        self.assertEqual(page.js("[document.querySelector('.build-box').hidden, activeTab, Boolean(document.querySelector('.rebuild-btn'))]"), [True, "editor", False])
        # The banner grew and went, and the rows held their place on the screen meanwhile.
        self.assertAlmostEqual(page.js(self.SCROLL), 90, delta=30)

    def test_a_build_that_fails_says_why(self):
        page = self.start()
        page.js("(() => { const s = document.querySelector('[data-param=width]'); s.value = 78; s.dispatchEvent(new Event('change', { bubbles: true })); })()")
        page.wait("document.querySelector('#drawer .rebuild-btn')?.checkVisibility()", 3000)
        page("click", sel=".rebuild-btn")
        page.wait("document.querySelector('.rebuild-error')", 60000)
        self.assertIn("Wider than the drawer", self.text(".rebuild-error"))
        self.assertEqual(page.js("[DATA.version, document.querySelector('.rebuild-btn').disabled, document.querySelector('.rebuild-btn').textContent]"), ["v001", False, "Rebuild"])
        page("clear")  # Chromium logs the answer with 422

    STYLES = "DATA.parts.map(p => [p.id, jointStyle(p, partStyle(p))]).map(([id, s]) => [id, s.terra === true, s.ghost, s.boost, s.alpha])"

    def test_a_chosen_part_stands_out_and_the_list_stays(self):
        for size in (DESKTOP, (390, 844)):
            with self.subTest(size):
                page = self.start(size)
                self.assertFalse(any(lit for _, lit, *_ in page.js(self.STYLES)))
                row = '.part-item[data-pid="tile_09"] .part-row'
                page.js(f"document.querySelector({json.dumps(row)}).scrollIntoView({{ block: 'center' }}); document.querySelector({json.dumps(row)}).mark = 1; void 0")
                at = page.js(self.SCROLL)
                self.assertGreater(at, 50)
                page("click", sel=row)
                self.assertEqual(page.js(self.SCROLL), at)
                self.assertEqual(page.js(f"document.querySelector({json.dumps(row)}).mark"), 1, "not drawn anew")
                self.assertEqual(page.js("[...document.querySelectorAll('.part-row.selected')].map(r => r.closest('.part-item').dataset.pid)"), ["tile_09"])
                for key, lit, ghost, boost, alpha in page.js(self.STYLES):
                    self.assertEqual((lit, ghost), (key == "tile_09", key != "tile_09"), key)
                    self.assertTrue(boost > 0.15 and alpha > 0.85 if lit else alpha < 0.5, key)
                page.js("renderDrawer()")
                self.assertEqual(page.js(self.SCROLL), at, "also when the whole list is drawn anew")
                page("press", key="Escape")
                self.assertEqual(page.js("[litPartId, document.querySelectorAll('.part-row.selected').length]"), [None, 0])
                self.assertFalse(any(lit for _, lit, *_ in page.js(self.STYLES)))

    def test_a_black_part_shines_when_it_is_chosen(self):
        """Measured on the picture: the middle of the part, and its rim against what is around it."""
        page = self.start()
        page.wait("partMeshes[0].gpu.count > 0")
        page.js("DATA.parts.forEach(p => { p.color = '#16191d'; }); packParts(); setView('top')")
        bright = """new Promise(done => requestAnimationFrame(() => requestAnimationFrame(() => {
          const w = canvas.clientWidth, h = canvas.clientHeight, k = canvas.width / w, p = DATA.parts[9], px = new Uint8Array(4), seen = [];
          for (const x of [0, 1]) { const at = project2D(cameraVp(w, h), [x ? p.bounds[1][0] : p.com[0], p.com[1], p.bounds[1][2]], w, h);
            gl.readPixels(Math.round((at[0] + x * 1.5) * k), Math.round((h - at[1]) * k), 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, px); seen.push((px[0] + px[1] + px[2]) / 765); }
          done(seen); })))"""
        plain = page.js(bright)
        self.assertLess(max(plain), 0.35)
        page.js("lightPart('tile_09')")
        middle, rim = page.js(bright)
        self.assertGreater(middle, 0.5)
        self.assertGreater(rim, 0.75)
        dark, white = page.js("['#16191d', '#ffffff'].map(color => glowOf({ color })[3])")
        self.assertGreater(dark, white + 0.3)
        self.assertEqual(page.js("gl.getError()"), 0)

    def test_the_parts_button_goes_to_the_list(self):
        top = """(() => { const e = document.querySelector('.part-item').getBoundingClientRect(), box = document.querySelector('#drawer .drawer-scroll').getBoundingClientRect(); return e.top - box.top; })()"""
        for size in ((1280, 800), (390, 844)):
            with self.subTest(size):
                page = self.start(size)  # open, with the sliders at the top
                page.js("document.getElementById('drawer').style.maxHeight = '300px'")
                time.sleep(0.4)  # it shrinks slowly
                self.assertGreater(page.js(top), 200)
                page("click", sel="#btn-drawer")
                self.settled()
                self.assertAlmostEqual(page.js(top), 6, delta=2)
                self.assertTrue(page.js("drawerOpen"))
                page("click", sel="#btn-drawer")  # the list is there, so now it closes
                self.assertFalse(page.js("drawerOpen"))
                page.js(f"{self.SCROLL} = 0")
                page("click", sel="#btn-drawer")
                self.settled()
                self.assertAlmostEqual(page.js(top), 6, delta=2)
                if size[0] < 560:
                    page("click", sel=".sheet-handle")
                    page("click", sel="#btn-drawer")
                    self.settled()
                    self.assertEqual(page.js("[drawerOpen, sheetCollapsed]"), [True, False])
                    self.assertAlmostEqual(page.js(top), 6, delta=2)

    def test_a_part_chosen_on_the_model_shows_its_row(self):
        page = self.start()
        page.js(f"{self.SCROLL} = 0")
        page.wait("T3Kernel.bvhBuild() === 0")
        x, y = self.screen(page.js("(p => matPt(partMatrix(p), [p.com[0], p.com[1], p.bounds[1][2]]))(DATA.parts[13])"))
        page("mouse", do="click", args=[x, y])
        self.assertEqual(page.js("litPartId"), "tile_13")
        self.assertTrue(page.js("""(() => { const r = document.querySelector('.part-row.selected').getBoundingClientRect(), box = document.querySelector('.drawer-scroll').getBoundingClientRect();
          return r.top >= box.top - 1 && r.bottom <= box.bottom + 1; })()"""))
        page("mouse", do="click", args=[60, 640])
        self.assertIsNone(page.js("litPartId"))

    def text(self, selector):
        return self.page.js(f"document.querySelector({json.dumps(selector)}).textContent")


class RollingTest(RobotPage):
    """Nothing holds a ball on a slope."""

    DESIGN = """import cadquery as cq
def build(d):
    d.title = "Ball"
    d.part("ball", cq.Workplane().sphere(12).translate((0, 0, 12)), label="Ball")
"""

    def test_a_ball_never_leaves_the_screen(self):
        page = self.offline("editor")
        page.js("switchTab('try')")
        page.wait("sim.body && sim.body.origin[2] - deskShift < 0.6")
        page.js("(() => { const s = document.getElementById('try-gravity'); s.value = 25; s.dispatchEvent(new Event('input')); })()")
        self.assertEqual(page.js("sim.tiltDeg"), 25)
        most = 0
        for _ in range(60):
            time.sleep(0.15)
            # All read between the same two frames: it moves several times its size in one call.
            x, y, away, back = page.js("""(() => { const r = canvas.getBoundingClientRect();
              const vp = M4.mul(M4.persp(0.62, r.width / r.height, 0.5, 9999), M4.lookAt(getEye(), cam.target, [0, 0, 1]));
              const p = project2D(vp, matPt(partMatrix(looseParts[0]), looseParts[0].com), r.width, r.height);
              return [p[0] + r.left, p[1] + r.top, V3.len(strayed().off) / radius, sim.tiltDeg]; })()""")
            self.assertTrue(0 < x < DESKTOP[0] and 45 < y < DESKTOP[1], (x, y, away))
            most = max(most, away)
        self.assertGreater(most, 1, "it did roll")
        self.assertLess(most, 6)
        self.assertEqual((back, page.js("document.getElementById('try-gravity-val').textContent")), (0, "0°"))


class FourBarTest(RobotPage):
    DESIGN, BASE = FOUR_BAR, "ground"

    def test_the_loop_stays_closed(self):
        page = self.offline()
        page("click", sel='#robot-box [data-pose="up"]')
        self.assertAlmostEqual(page.js("robot.q.crank"), 60)
        self.assert_same_poses(self.engine_poses("up"), mm=0.3)
        self.assertTrue(page.js("document.querySelector('[data-set-joint=\"rocker\"]').disabled"))
        gap = """(() => { const at = linkMatrices(robot.q); return Math.max(...loops.map(l => V3.len(V3.sub(
          matPt(at.get(l.a) || M4.ident(), l.joint.atMm), matPt(at.get(l.b) || M4.ident(), l.joint.atMm))))); })()"""
        for angle in range(60, -61, -15):
            self.slide("crank", angle)
            self.assertLess(page.js(gap), 0.06, angle)


class ArmTest(RobotPage):
    DESIGN, BASE = ARM, "stand"

    def test_coupled_joints_and_a_fixed_base(self):
        page = self.offline()
        page("click", sel='#robot-box [data-pose="reach"]')
        self.assertEqual(page.js("[robot.q.turn, robot.q.tilt]"), [40, 20])
        self.assertEqual(page.js("['turn', 'tilt', 'lift'].map(n => document.querySelector(`[data-set-joint=\"${n}\"]`).disabled)"), [False, True, False])
        self.assertIn("follows turn", page.js("document.getElementById('robot-box').textContent"))
        self.slide("lift", 3)
        self.assertEqual(page.js("document.querySelector('[data-joint-value=\"lift\"]').textContent"), "3.0 mm")
        self.assert_same_poses(self.engine_poses(turn=40, tilt=20, lift=3))
        self.assertEqual(page.js("partMatrix(DATA.parts.find(p => p.id === 'stand'))[14]"), 0)


if __name__ == "__main__":
    unittest.main()
