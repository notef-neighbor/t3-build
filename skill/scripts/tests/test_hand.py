"""The hand of `Try it`: its generated mesh, and how it holds a model in the page.

Run with the engine Python:  python tests/test_hand.py

`HoldTest` and `LiveTest` drive a headless Chromium through Node's Playwright and are skipped without them. They read
the hand and the parts as they are drawn and measure the exact overlap of both.
"""

import base64
import gzip
import json
import re
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

import manifold3d
import numpy as np
import trimesh

import test_studio as studio

from open3dbuilds import t3_preview

ASSET, WASM = t3_preview.PANELS / "hand_mesh.json", t3_preview.PANELS / "t3_kernel.wasm"
INDEX, THUMB = 7, 4  # bones at the ends of the two fingers that hold


def with_kernel():
    """A patch that gives every page the 3D kernel, or None once `t3_preview.py` does that itself."""
    if "t3-kernel-wasm" in t3_preview.HTML_SHELL:
        return None
    packed = base64.b64encode(gzip.compress(WASM.read_bytes(), 9, mtime=0)).decode()
    tag = f'<script id="t3-kernel-wasm" type="application/octet-stream">{packed}</script>\n@@EXTRA_SCRIPTS@@'
    return mock.patch.multiple(t3_preview, HAND_JS=("kernel.js", *t3_preview.HAND_JS),
                               HTML_SHELL=t3_preview.HTML_SHELL.replace("@@EXTRA_SCRIPTS@@", tag))  # fmt: skip


def setUpModule():
    if patch := with_kernel():
        patch.start()
        unittest.addModuleCleanup(patch.stop)


def numbers(text, dtype):
    return np.frombuffer(base64.b64decode(text), dtype)


class AssetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.asset = a = json.loads(ASSET.read_text("utf-8"))
        cls.rig, n = a["rig"], a["n"]
        cls.points = numbers(a["vb"], "<i2").reshape(n, 3) * a["vs"]
        cls.normals = numbers(a["nb"], "<i2").reshape(n, 3) / 32767
        cls.mesh = trimesh.Trimesh(cls.points, numbers(a["fb"], "<u2").reshape(-1, 3), process=False)
        bones, share = np.split(numbers(a["wb"], "u1").reshape(n, 5).astype(int), [3], axis=1)
        cls.weights = np.zeros((n, 17))
        for column, w in zip(bones.T, (share[:, 0], share[:, 1], 255 - share.sum(1)), strict=True):
            np.add.at(cls.weights, (np.arange(n), column), w / 255)
        table = numbers(cls.rig["poses"], "<i2").reshape(len(cls.rig["curls"]), len(cls.rig["gaps"]), 17, 4, 3) / 32767
        cls.poses = np.swapaxes(table, -1, -2) * [1, 1, 1, cls.rig["reach"]]

    def test_small_and_closed(self):
        self.assertLessEqual(ASSET.stat().st_size, 140_000)
        self.assertTrue(2_500 <= len(self.mesh.faces) <= 5_500, len(self.mesh.faces))
        self.assertTrue(self.mesh.is_watertight and self.mesh.is_winding_consistent)
        self.assertEqual(self.mesh.euler_number, 2)
        self.assertGreater(self.mesh.volume, 0)

    def test_normals_are_smooth(self):
        def angle(a, b):
            return np.degrees(np.arccos(np.clip((a * b).sum(1), -1, 1)))

        np.testing.assert_allclose(np.linalg.norm(self.normals, axis=1), 1, atol=1e-3)
        self.assertLess(angle(self.normals, self.mesh.vertex_normals).max(), 25)
        a, b = self.mesh.edges_unique.T
        # Only the few edges in the creases between the fingers may turn more.
        self.assertLess(np.percentile(angle(self.normals[a], self.normals[b]), 99), 50)

    def test_origin_is_the_middle_of_the_pinch(self):
        across, owner = np.array(self.rig["across"]), self.weights.argmax(1)
        for c, curl in enumerate(self.rig["curls"]):
            for g, gap in enumerate(self.rig["gaps"]):
                p = np.einsum("nb,bij,nj->ni", self.weights, self.poses[c, g], np.c_[self.points, np.ones(len(self.points))])
                along = p @ across
                near = np.linalg.norm(p - along[:, None] * across, axis=1) < 3
                with self.subTest(curl=curl, gap=gap):
                    self.assertAlmostEqual(along[near & (owner == INDEX)].min(), gap / 2, delta=1.3)
                    self.assertAlmostEqual(along[near & (owner == THUMB)].max(), -gap / 2, delta=1.3)

    def test_joints_and_rest_fit_the_key_poses(self):
        """The kernel turns bones around these joints. It takes the pose in the file for the one with all bones at rest."""
        joints, rest = np.array(self.rig["joints"], float), np.array(self.rig["rest"], float)
        self.assertEqual((joints.shape, rest.shape), ((17, 3), (17, 4)))
        np.testing.assert_allclose(np.linalg.norm(rest, axis=1), 1, atol=1e-4)
        parent = [0, 0, 0, 2, 3, 0, 5, 6, 0, 8, 9, 0, 11, 12, 0, 14, 15]
        at = np.c_[joints, np.ones(17)]
        for bone in range(1, 17):
            own, held = (np.einsum("cgij,j->cgi", self.poses[:, :, b], at[bone]) for b in (bone, parent[bone]))
            self.assertLess(np.linalg.norm(own - held, axis=-1).max(), 0.05, f"bone {bone} comes off its joint, in mm")

    def test_sticks_fit_the_shader(self):
        sizes = {int(n) for n in re.findall(r"uStick[AB]\[(\d+)\]|i < (\d+); i\+\+\) \{\s+vec3 a = uStickA", t3_preview.HTML_TEMPLATE) for n in n if n}
        self.assertEqual(sizes, {len(self.rig["capsules"])})


def rod(radius, length, center, axis="z"):
    mesh = trimesh.creation.cylinder(radius, length, sections=64)
    if axis == "y":
        mesh.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    mesh.apply_translation(center)
    return mesh


def turning(degrees, axis, pivot):
    return {"slide": [0, 0, 0], "axis": axis, "pivot": pivot, "degrees": degrees}


# The knob sticks out to the front of a standing wheel, close to the desk at the lowest point ...
UP, HUB = [0, 1, 0], [0, 0, 50]
STANDING = {
    "case": (studio.box((90, 6, 100), (0, 3, 50)), studio.part("case", bed=1)),
    "foot": (studio.box((90, 40, 6), (0, -20, 3)), studio.part("foot", bed=1)),
    "wheel": (rod(26, 5, (0, -10, 50), "y"), studio.part("wheel", bed=1, motion=turning(720, UP, HUB))),
    "upper": (rod(20, 5, (0, -10, 97), "y"), studio.part("upper", bed=1, motion=turning(-360, UP, [0, 0, 97]))),
    "crank_knob": (rod(4, 13, (0, -19, 72), "y"), studio.part("crank_knob", bed=1, motion=turning(720, UP, HUB))),
}
# ... or up from a lying one, beside the head of a pin.
LYING = {
    "case": (studio.box((124, 88, 7), (0, 0, 3.5)), studio.part("case", bed=1)),
    "wheel": (rod(38, 6, (-18, 0, 11.4)), studio.part("wheel", bed=1, motion=turning(-360, [0, 0, 1], [-18, 0, 0]))),
    "input": (rod(18, 6, (36, 0, 11.4)), studio.part("input", bed=1, motion=turning(720, [0, 0, 1], [36, 0, 0]))),
    "pin": (rod(5.5, 3, (36, 0, 15.9)), studio.part("pin", bed=1)),
    "crank_knob": (rod(3.8, 12, (47.2, 0, 20.4)), studio.part("crank_knob", bed=1, motion=turning(720, [0, 0, 1], [36, 0, 0]))),
}

# ... or at the bottom of a shaft that lets no hand in.
SHAFT = {
    "case": (studio.box((40, 40, 4), (0, 0, 2)), studio.part("case", bed=1)),
    **{f"wall_{side}": (studio.box(size, at), studio.part(f"wall_{side}", bed=1)) for side, size, at in (
        ("left", (4, 40, 106), (-18, 0, 57)), ("right", (4, 40, 106), (18, 0, 57)),
        ("front", (32, 4, 106), (0, -18, 57)), ("back", (32, 4, 106), (0, 18, 57)))},
    "wheel": (rod(11, 5, (0, 0, 7)), studio.part("wheel", bed=1, motion=turning(50, [0, 0, 1], [0, 0, 0]))),
    "crank_knob": (rod(3.8, 12, (6, 0, 15.5)), studio.part("crank_knob", bed=1, motion=turning(50, [0, 0, 1], [0, 0, 0]))),
}

SKIN = "({ pos: handMesh.pos, index: handMesh.index, bones: handMesh.bones })"
FRAME = """({ at: handState.at, alpha: handState.alpha, side: handState.side, bones: [...handState.pose.bones], model: [...handState.pose.model],
  parts: DATA.parts.map(p => ({ id: p.id, v: [...p.v], f: [...p.f], place: [...partMatrix(p)] })) })"""
NEXT = "new Promise(done => requestAnimationFrame(() => requestAnimationFrame(() => done(null))))"
SETTLED = "handState.plan && handState.alpha === 1 && performance.now() - handState.t0 > handState.ms + 60"


def solid(points, faces):
    points, back = np.unique(np.round(points, 4), axis=0, return_inverse=True)
    faces = back.reshape(-1)[faces]
    faces = faces[(faces != np.roll(faces, 1, axis=1)).all(1)]
    body = manifold3d.Manifold(manifold3d.Mesh(points.astype(np.float32), faces.astype(np.uint32)))
    assert body.status() == manifold3d.Error.NoError, body.status()
    return body


class HoldCase(unittest.TestCase):
    """An exported page without a studio server."""

    setUpClass = classmethod(studio.BrowserCase.setUpClass.__func__)

    def show(self, parts):
        folder = tempfile.TemporaryDirectory(prefix="o3d_hand_")
        self.addCleanup(folder.cleanup)
        studio.publish(Path(folder.name), "v001", parts)
        self.page("clear")
        self.addCleanup(lambda: self.assertEqual([self.page("errors"), self.page("logged")], [[], []]))
        url = Path(t3_preview.export_preview(Path(folder.name))["html"]).as_uri() + "?tab=try"
        self.addCleanup(lambda: self.assertEqual(self.page("requests"), [f"GET {url}"]))
        self.page("goto", url=url)
        self.page.wait("activeTab === 'try'")

    def screen(self, point):
        return studio.BrowserCase.screen(self, point)

    def overlaps(self, frame):
        """Volume in mm³ that the drawn hand shares with each part, and the height of its lowest point over the desk."""
        if not hasattr(self, "skin"):
            self.skin = self.page.js(SKIN)
        points = np.array(self.skin["pos"]).reshape(-1, 3)
        weights = np.zeros((len(points), 17))
        for i, pairs in enumerate(self.skin["bones"]):
            for bone, w in pairs:
                weights[i, bone] += w
        weights /= weights.sum(1, keepdims=True)
        bones, model = np.array(frame["bones"]).reshape(17, 4, 3), np.array(frame["model"]).reshape(4, 4)
        world = np.einsum("nb,bki,nk->ni", weights, bones, np.c_[points, np.ones(len(points))]) @ model[:3, :3] + model[3, :3]
        faces = np.array(self.skin["index"]).reshape(-1, 3)
        hand = solid(world, faces if frame["side"] > 0 else faces[:, ::-1])
        shared = {}
        for p in frame["parts"]:
            place = np.array(p["place"]).reshape(4, 4)
            body = solid(np.array(p["v"]).reshape(-1, 3) @ place[:3, :3] + place[3, :3], np.array(p["f"]).reshape(-1, 3))
            shared[p["id"]] = (hand ^ body).volume()
        return shared, world[:, 2].min()


class HoldTest(HoldCase):
    def check_turn(self, parts):
        page = self.page
        self.show(parts)
        page("click", sel="#try-auto")
        page.wait(SETTLED)
        self.assertEqual(page.js("[handState.plan.part.id, handState.plan.knob, handState.key]"), ["crank_knob", True, "crank"])
        page.js("DATA.driver.seconds = 1e9")
        gaps = []
        for i in range(12):
            page.js(f"mech.t = {i / 24}")
            page.js(NEXT)
            frame = page.js(FRAME)
            shared, low = self.overlaps(frame)
            with self.subTest(degrees=i * 30):
                pressed = shared.pop("crank_knob")
                self.assertTrue(0 < pressed < 20, f"the fingertips lie on the knob, but share {pressed:.1f} mm3 with it")
                self.assertLess(max(shared.values()), 0.01, shared)
                self.assertGreater(low, 0, "above the desk")
            knob = page.js("matPt(partMatrix(handState.plan.part), handState.plan.local)")
            gaps.append(np.subtract(frame["at"], knob))
        # The hand goes round with the knob without turning itself.
        np.testing.assert_allclose(gaps, [gaps[0]] * 12, atol=1e-3)
        self.assertGreater(np.linalg.norm(gaps[0]), 1.5)

    def test_knob_on_a_standing_wheel(self):
        self.check_turn(STANDING)

    def test_knob_on_a_lying_wheel(self):
        self.check_turn(LYING)

    def test_from_any_side(self):
        self.show(STANDING)
        for yaw, pitch in ((0.8, 0.5), (2.4, 0.4), (-2.3, 0.35), (-0.78, 1.3)):
            self.page.js(f"(() => {{ cam.yaw = {yaw}; cam.pitch = {pitch}; resetHand(); mech.auto = true; DATA.driver.seconds = 1e9; mech.t = 0.25; }})()")
            self.page.wait(SETTLED)
            shared, low = self.overlaps(self.page.js(FRAME))
            shared.pop("crank_knob")
            with self.subTest(yaw=yaw):
                self.assertLess(max(shared.values()), 0.01, shared)
                self.assertGreater(low, 0)

    def test_hover_grab_and_let_go(self):
        page = self.page
        self.show(LYING)
        x, y = self.screen([-45, -10, 14.4])
        page("mouse", do="move", args=[x - 3, y])
        page("mouse", do="move", args=[x, y])
        page.wait("handState.key === 'hover' && handState.alpha === 0.5 && handState.plan.part.id === 'wheel'")
        page("mouse", do="down", args=[])
        page.wait(SETTLED)
        shared, _ = self.overlaps(page.js(FRAME))
        self.assertLess(shared.pop("wheel"), 30, "the fingertips only press a little")
        self.assertLess(max(shared.values()), 0.01, shared)
        page("mouse", do="up", args=[])
        page.wait("!handState.key && !handState.pose && handState.alpha === 0", 2000)

    def test_dragged_knob_stays_under_the_pointer(self):
        page = self.page
        self.show(STANDING)

        def place(degrees):  # of the free end of the knob
            a = np.radians(degrees)
            return self.screen([22 * np.sin(a), -25.5, 50 + 22 * np.cos(a)])

        page("mouse", do="move", args=place(0))
        page("mouse", do="down", args=[])
        for degrees in range(5, 95, 5):
            page("mouse", do="move", args=place(degrees))
        self.assertAlmostEqual(page.js("mech.t * 720"), 90, delta=2)
        page("mouse", do="up", args=[])

    def test_no_way_in_is_found_out_quickly(self):
        self.show(SHAFT)
        found = self.page.js("""(() => {
          const plan = planHand, ran = [];
          planHand = (...task) => {
            const t0 = performance.now(), best = plan(...task);
            ran.push({ best, asked: T3Kernel.asked, ms: performance.now() - t0 });
            return best;
          };
          const part = crankPart().part;
          for (let i = 0; i < 9; i++) { cam.yaw = i * 0.7; resetHand(); keptWays.clear(); takeGrip({ key: 'crank', part, lift: 0, alpha: 1, ms: 1 }, performance.now()); }
          planHand = plan;
          return { part: part.id, knobs: crankPart().ends.filter(e => e.knob).length, ran }; })()""")
        self.assertEqual((found["part"], len(found["ran"])), ("crank_knob", 9))
        self.assertGreater(found["knobs"], 0)
        self.assertEqual([r["best"] for r in found["ran"]], [None] * 9)
        # The clock depends on the computer, the number of places it looks at does not.
        self.assertLess(max(r["asked"] for r in found["ran"]), 150_000)
        self.assertLess(sorted(r["ms"] for r in found["ran"])[4], 60)

    def test_way_to_the_crank_is_ready_before_it_is_needed(self):
        page = self.page
        self.show(LYING)
        page.wait("keptWays.size === 1")
        page.js("(() => { window.plans = 0; const plan = planHand; planHand = (...a) => { plans++; return plan(...a); }; })()")
        for _ in range(3):
            page("click", sel="#try-flick")
            page.wait("handState.key === 'crank' && handState.alpha > 0.5")
            page.wait("!handState.pose", 3000)
        self.assertEqual(page.js("plans"), 0)
        self.assertLess(page.js("""(() => { const want = { key: 'crank', part: crankPart().part, lift: 0, alpha: 1, ms: 1 }, t0 = performance.now();
          for (let i = 0; i < 200; i++) { resetHand(); takeGrip(want, performance.now()); } resetHand(); return (performance.now() - t0) / 200; })()"""), 1)
        # Another view asks for another way, once.
        page.js("cam.yaw += 0.6")
        page.wait("keptWays.size === 2")
        self.assertEqual(page.js("plans"), 1)

    def test_flick_and_button(self):
        page = self.page
        self.show(LYING)
        page("click", sel="#try-flick")
        page.wait("handState.key === 'crank' && handState.alpha > 0.5")
        page.wait("!handState.pose && Math.abs(mech.vel) > 0", 3000)
        page("click", sel="#try-auto")
        page.wait(SETTLED)
        page("click", sel="#btn-try-hand")
        page.wait("!handState.pose && mech.auto", 2000)
        page("click", sel="#btn-try-hand")
        page.wait(SETTLED)
        page("click", sel="[data-tab=editor]")
        page.wait("handState.pose === null")
        page("click", sel="[data-tab=try]")
        page.wait(SETTLED)


class LiveTest(studio.BrowserCase):
    def test_follows_the_physics_engine(self):
        page = self.page
        self.open("try")
        page.wait("mj.on")
        page("click", sel="#try-auto")
        page.wait(f"mj.state.driving && {SETTLED}")
        self.assertEqual(page.js("handState.plan.part.id"), "crank")
        away = page.js(f"""(async () => {{ const seen = [], t0 = mj.state.phase;
          while (Math.abs(mj.state.phase - t0) < 0.4) {{
            await {NEXT};
            const p = handState.plan, base = handBase(p.part), goal = V3.add(matPt(partMatrix(p.part), p.local), rotOf(base)(p.offset));
            seen.push(V3.len(V3.sub(goal, handState.at)));
          }} return seen; }})()""")
        self.assertGreater(len(away), 5)
        self.assertLess(max(away), 3, "at most the way of one frame behind")

    def test_flick(self):
        self.open("try")
        self.page.wait("mj.on")
        self.page("click", sel="#try-flick")
        self.page.wait("handState.key === 'crank' && handState.alpha > 0.5")
        self.page.wait("!handState.pose", 3000)


class FlickEngine(studio.FakeEngine):
    """A knob that rests at 50 degrees. A flick throws it to 0 and it falls back, all within 0.2 s."""

    REST, SECONDS = 50, 0.204
    thrown = float("-inf")

    def command(self, payload):
        if payload.get("cmd") == "flick":
            self.commands.append(payload)
            self.thrown = time.monotonic()
            return 200, {"ok": True, "mode": "mechanism"}
        return super().command(payload)

    def state(self):
        u = (time.monotonic() - self.thrown) / self.SECONDS
        q = self.REST * (1 - np.sin(np.pi * u) if u < 1 else 1)
        half = np.radians(q) / 2
        still = {"origin": [0, 0, 0], "quat": [1, 0, 0, 0]}
        turned = {"origin": [0, 0, 0], "quat": [np.cos(half), 0, 0, np.sin(half)]}
        joint = {"part": "crank_knob", "type": "hinge", "q": q, "qd": 0, "unit": "deg", "driver": True}
        return {**super().state(), "poses": {k: turned if part[1].get("motion") else still for k, part in SHAFT.items()},
                "joints": {"j_crank_knob_rot": joint}}  # fmt: skip


def make_flick_engine(project):
    engine = FlickEngine(project)
    engine.start()
    return engine


class VisibleFlickTest(studio.BrowserCase):
    engine = staticmethod(make_flick_engine)

    def prepare(self):
        studio.publish(self.project, "v001", SHAFT)

    def test_frames_go_on_while_it_flies(self):
        page = self.page
        self.open("try")
        page.wait("mj.on && keptWays.size > 0")
        flicks = page.js("""(async () => {
          const knob = () => mj.state.joints.j_crank_knob_rot.q, out = [], rest = ms => new Promise(r => setTimeout(r, ms));
          for (let i = 0; i < 7; i++) {
            const shown = []; let on = true;
            const frame = () => { shown.push(knob()); if (on) requestAnimationFrame(frame); };
            requestAnimationFrame(frame);
            await rest(100);
            document.getElementById('try-flick').click();
            await rest(700);
            on = false;
            out.push([new Set(shown.filter(q => q > 1 && q < 49).map(q => q.toFixed(1))).size, Math.min(...shown)]);
          }
          return out; })()""")
        between, lowest = (sorted(column)[3] for column in zip(*flicks, strict=True))
        self.assertGreaterEqual(between, 7, flicks)
        self.assertLess(lowest, 10, flicks)


if __name__ == "__main__":
    unittest.main(verbosity=2)
