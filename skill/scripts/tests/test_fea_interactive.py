"""The strength tab as a person uses it: load slider, force arrow, weakest direction, section and a load that moves.

The reference is always `stress.von_mises` on the Q of the engine, never the page itself.
"""
from __future__ import annotations

import base64
import gzip
import json
import math
from pathlib import Path
import re
import sys
import time
import unittest

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
from open3dbuilds import stress, t3_preview  # noqa: E402
from test_fea_basis import HOOK, hook, solve  # noqa: E402
from test_hand import LYING  # noqa: E402
from test_studio import BrowserCase, part, publish, write_json  # noqa: E402

KGF = stress.KGF
CASE = "(({force, peak, peakPctStrength, safetyFactor, verdict, yieldLoadKg, p95}) => ({force, peak, peakPctStrength, safetyFactor, verdict, yieldLoadKg, p95}))(activeStudy())"
FRAME_MS = 16  # one picture at 60 Hz


def payload(page, key):
    return re.search(rf'<script id="{key}"[^>]*>([^<]*)</script>', page)[1]


def unzipped(page, key):
    return gzip.decompress(base64.b64decode(payload(page, key)))


class HookCase(BrowserCase):
    material, lang = "PLA", "en"

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.solved = solve(hook(), HOOK)
        cls.addClassCleanup(stress._models.clear)

    def prepare(self):
        result, data = self.solved
        mesh = trimesh.Trimesh(data["vertices"], data["faces"], process=False)
        publish(self.project, "v001", {"case": (mesh, part("case", material=self.material))}, title="Hook")
        files = self.project / "versions/v001/files"
        report = json.loads((files / "report.json").read_text("utf-8"))
        report.update(studies=[dict(result, id="case"), report["studies"][1]], lang=self.lang)
        write_json(files, "report.json", report)
        np.savez_compressed(files / "study-01.npz", **data)

    def offline(self, tab="study-1", size=(1100, 720)):
        self.page("size", width=size[0], height=size[1])
        self.addCleanup(lambda: self.page("size", width=1100, height=720))
        self.addCleanup(lambda: self.assertEqual(self.page("logged"), []))
        file = Path(t3_preview.export_preview(self.project)["html"])
        self.page("goto", url=file.as_uri())
        self.page.js(f"switchTab('{tab}')")
        return self.page

    def case(self):
        return self.page.js(CASE)

    def text(self, selector):
        return self.page.js(f"document.querySelector({json.dumps(selector)}).textContent")

    def peak(self, force):
        return float(stress.von_mises(self.solved[1]["q"], np.array(force)).max())

    def check_exact(self, now):
        peak = self.peak(now["force"])
        self.assertAlmostEqual(now["peak"], peak, delta=0.006 + 5e-4 * peak)
        self.assertAlmostEqual(now["peakPctStrength"], 100 * peak / 45, delta=0.06 + 5e-2 * peak / 45)
        self.assertEqual(self.page.js("gl.getError()"), 0)

    def slide(self, share):
        """Puts the load slider there and gives the milliseconds until numbers, colors and texts are new."""
        return self.page.js(f"""(() => {{ const s = document.getElementById('sl-load'), t = performance.now();
          s.value = {1000 * share}; s.dispatchEvent(new Event('input', {{ bubbles: true }})); return performance.now() - t; }})()""")

    def view(self, name):
        """A preset of the camera, after the page has moved it out from under the panel."""
        self.page.js(f"setView('{name}'); new Promise(done => requestAnimationFrame(() => requestAnimationFrame(done)))")

    def places(self):
        """Where the ball, the middle of the shaft and the point of the arrow are on the screen."""
        arrow = self.page.js("(({ at, tail, dir }) => ({ at, tail, dir }))(arrowNow(activeStudy()))")
        at, tail, dir_ = (np.array(arrow[k]) for k in ("at", "tail", "dir"))
        return [self.screen(p.tolist()) for p in (tail, at + (tail - at) * 0.7, at - dir_ * 0.5)]

    def drag(self, start, by, steps=8, release=True):
        page = self.page
        page("mouse", do="move", args=start)
        page("mouse", do="down", args=[])
        for k in range(1, steps + 1):
            page("mouse", do="move", args=[start[0] + by[0] * k / steps, start[1] + by[1] * k / steps])
        if release:
            page("mouse", do="up", args=[])


class OfflinePageTest(HookCase):
    def test_page_carries_kernel_and_basis(self):
        html, data = t3_preview.render_html(self.project)
        self.assertEqual(unzipped(html, "t3-kernel-wasm"), (t3_preview.PANELS / "t3_kernel.wasm").read_bytes())
        scripts = json.loads(unzipped(html, "studio-js"))
        self.assertEqual(scripts["kernel"], (t3_preview.PANELS / "kernel.js").read_text("utf-8"))
        self.assertIn("const forceArrow", scripts["studio"])
        scene = json.loads(payload(html, "scene-data"))
        study, old = scene["studies"]
        self.assertTrue({"mesh", "basis", "weakestDir", "fixOutlineMm"} <= study.keys())
        self.assertNotIn("basis", old)
        self.assertEqual(study["ja"][study["verdictText"]], stress.VERDICTS[study["verdict"]].ja)
        self.assertEqual(study["ja"][study["loadLabel"]], "荷重")
        plain = re.sub(r'(<script id="[^"]*" type="application/octet-stream">)[^<]*', r"\1", html) + scripts["studio"]
        self.assertIsNone(re.search(r"\d(d|s|l)?vh\b", plain))

        # The page of before: scripts and lists unpacked, without kernel and with one fixed load.
        surface = sum(len(p[k]) for p in data["parts"] for k in ("vb", "fb", "eb")) + 4 * (36 * 2 + 4) * len(self.solved[1]["faces"]) // 3
        before = len(html) - sum(len(payload(html, k)) for k in ("scene-lists", "hand-mesh", "studio-js", "t3-kernel-wasm"))
        before += surface + len(scripts["studio"]) + (t3_preview.PANELS / "hand_mesh.json").stat().st_size
        self.assertLess(len(html.encode()), before)

    def test_load_slider(self):
        for size in ((1100, 720), (390, 780)):
            with self.subTest(size=size):
                page = self.offline(size=size)
                self.assertTrue(page.js("KERNEL_UP"))
                first = self.case()
                self.check_exact(first)
                self.assertAlmostEqual(first["yieldLoadKg"], self.solved[0]["yieldLoadKg"])
                spent = [self.slide(share) for share in np.linspace(0.05, 1, 24)]
                self.assertLess(sorted(spent)[12], FRAME_MS)
                now = self.case()
                self.check_exact(now)
                self.assertGreater(now["peak"], 45)
                self.assertEqual((now["verdict"], self.text(".sf-weak, .sf-bad .sf-bad")), ("weak", "Likely weak"))
                self.assertEqual(now["yieldLoadKg"], first["yieldLoadKg"], "the size of a load does not change what the part holds")
                page.wait(f"document.querySelector('.callout.peak').textContent === 'Peak {now['peakPctStrength']}% of strength'")
                self.assertRegex(self.text(".callout.load"), r"^Load [\d.]+ kg$")
                self.assertEqual(self.text(".callout.fixed"), "Fixed")
                self.assertGreaterEqual(page.js("document.getElementById('sl-load').getBoundingClientRect().height"), 24)
                self.assertEqual(page("requests"), [f"GET {(self.project / 't3_preview.html').as_uri()}"])
                page("clear")

    def test_words(self):
        page = self.offline()
        kg = self.solved[0]["yieldLoadKg"]
        self.assertEqual(self.text(".yield-line"), f"Starts to yield ~{kg:g} kg (estimate)")
        self.assertEqual(self.text("#fea-disclaimer"), "This simulation is unverified and can be wrong.")
        everything = page.js("document.body.innerText + document.getElementById('drawer').textContent")
        for wrong in ("Breaking load", "breaking load", "Rough estimate"):
            self.assertNotIn(wrong, everything + "".join((t3_preview.PANELS / n).read_text("utf-8") for n in ("strength.js", "drawer.js", "frame.js")))
        self.assertIn("MPa", self.text("details"))
        self.assertFalse(page.js("document.querySelector('details').open"))

    def test_rates_like_the_engine(self):
        self.offline()
        for peak, p95 in ((0.004, 0.003), (6, 3), (22.49, 11), (22.6, 10), (25, 24), (31.24, 20), (44.9, 40), (45.1, 40), (900, 800)):
            want = stress.strength("PLA", peak, p95)
            got = self.page.js(f"""(() => {{ const st = {{ ...activeStudy() }}; judge(st, {peak}, {p95}); return st; }})()""")
            for key in ("verdict", "verdictText", "safetyFactor", "filteredSafetyFactor", "peakPctStrength", "filteredStress"):
                self.assertEqual(got[key] if isinstance(got[key], str) else round(got[key], 1), want[key] if isinstance(want[key], str) else round(want[key], 1), (peak, key))

    def test_arrow_turns_and_scales(self):
        page = self.offline()
        first = self.case()
        ball, shaft, _ = self.places()
        self.drag(ball, (60, 25))
        turned = self.case()
        self.check_exact(turned)
        self.assertAlmostEqual(np.linalg.norm(turned["force"]), 10, places=6)
        self.assertGreater(math.degrees(math.acos(-turned["force"][2] / 10)), 10)
        self.assertIsNone(turned["p95"], "no 95th percentile is known for this direction")
        self.assertIn("Not evaluated", self.text('[data-live="metrics"]'))
        # Pulling the shaft away from the part makes the load larger and keeps its direction.
        ball, shaft, tip = self.places()
        way = np.array(ball) - tip
        self.drag(shaft, (way / np.linalg.norm(way) * 40).tolist())
        larger = self.case()
        self.check_exact(larger)
        self.assertGreater(np.linalg.norm(larger["force"]), 13)
        np.testing.assert_allclose(np.array(larger["force"]) / np.linalg.norm(larger["force"]), np.array(turned["force"]) / 10, atol=1e-9)
        self.assertNotEqual(first["force"], larger["force"])
        spent = page.js("""(() => { const st = activeStudy(), all = []; for (let i = 0; i < 30; i++) { const t = performance.now(), a = i / 5;
          setLoad(st, [6 * Math.cos(a), 6 * Math.sin(a), -8]); all.push(performance.now() - t); } return all.sort((a, b) => a - b)[15]; })()""")
        self.assertLess(spent, FRAME_MS)

    def test_a_finger_turns_the_arrow(self):
        page = self.offline(size=(390, 780))
        (x, y), _, _ = self.places()
        page("touch", type="touchStart", points=[[x, y]])
        for k in range(1, 6):
            page("touch", type="touchMove", points=[[x - 6 * k, y + 3 * k]])
        page("touch", type="touchEnd", points=[])
        now = self.case()
        self.assertNotEqual(now["force"][:2], [0, 0])
        self.check_exact(now)

    def test_weakest_direction(self):
        page = self.offline()
        weak = np.array(self.solved[0]["weakestDir"])
        # From a harmless pull along the plate the other direction is far worse.
        page.js("setLoad(activeStudy(), [10, 0, 0])")
        ratio = self.solved[0]["weakestPeakMpaPerN"] * 10 / self.peak([10, 0, 0])
        self.assertAlmostEqual(float(re.fullmatch(r"Weaker direction: ([\d.]+)×", self.text("#btn-weak-dir"))[1]), ratio, delta=0.11)
        page("click", sel="#btn-weak-dir")
        now = self.case()
        self.check_exact(now)
        self.assertAlmostEqual(abs(weak @ now["force"]), 10, places=5)
        self.assertAlmostEqual(now["peak"], self.solved[0]["weakestPeakMpaPerN"] * 10, delta=0.02)
        self.assertFalse(page.js("Boolean(document.getElementById('btn-weak-dir'))"), "there is no weaker one any more")

    def test_edited_and_reset(self):
        page = self.offline()
        first = page.js("(({v, f, e, mesh, basis, ...st}) => JSON.stringify(st))(activeStudy())")
        badge = "Boolean(document.querySelector('[data-tab=\"study-1\"] .nt-edited'))"
        self.assertFalse(page.js(badge))
        self.slide(0.7)
        page.js("setLoad(activeStudy(), [3, 4, -5])")
        self.assertTrue(page.js(badge))
        self.assertEqual(self.text('[data-tab="study-1"] .nt-edited'), "(edited)")
        page.js("switchTab('editor')")
        page.js("switchTab('study-1')")
        self.assertTrue(page.js(badge), "the change belongs to the study, not to the visit")
        page("click", sel="#btn-load-reset")
        self.assertFalse(page.js(badge))
        again = json.loads(page.js("(({v, f, e, mesh, basis, saved, solved, moving, ...st}) => JSON.stringify(st))(activeStudy())"))
        self.assertEqual(again, json.loads(first))
        self.assertFalse(page.js("Boolean(document.getElementById('btn-load-reset'))"))

    def test_section(self):
        page = self.offline()
        page("click", sel="#st-section")
        cut = "(() => { const st = activeStudy(), m = getStressGpu(st); cutGpu(st, m); return T3Kernel.feaCutaway(m.h, section.normal, section.d, colorTop(st)); })()"
        shape = f"(() => {{ const c = {cut}; return {{ count: c.count, surface: c.surface, inside: [...c.col.slice(c.surface * 9)].filter((_, i) => i % 9 < 3) }}; }})()"
        half = page.js(shape)
        self.assertGreater(half["count"], half["surface"])
        self.assertGreater(len({round(x, 2) for x in half["inside"]}), 10, "the face of the cut shows the stress inside")
        page.js("(() => { const s = document.getElementById('sl-section'); s.value = 80; s.dispatchEvent(new Event('input', { bubbles: true })); })()")
        self.assertLess(page.js(shape)["surface"], half["surface"], "less of the part is left")
        for axis in range(3):
            page("click", sel=f'[data-axis="{axis}"]')
            self.assertEqual(page.js("section.normal.findIndex(x => x !== 0)"), axis)
            self.assertGreater(page.js(shape)["count"], 0)
        page.wait("getStressGpu(activeStudy()).cut.count > 0")
        self.assertEqual(page.js("gl.getError()"), 0)
        page("click", sel="#st-section")
        self.assertFalse(page.js("section.on"))

    def test_moving_the_place_needs_the_studio(self):
        page = self.offline()
        first = self.case()
        _, _, tip = self.places()
        page("clear")
        self.drag(tip, (-60, 20))
        self.assertIn("needs the live Studio", self.text("#toast"))
        self.assertEqual((self.case(), page("requests")), (first, []))

    def test_study_of_an_older_release(self):
        """One stress field without a basis: every size is exact, a direction or a place is not offered."""
        page = self.offline("study-2")
        page.js("setLoad(activeStudy(), [0, 0, -100])")
        self.assertAlmostEqual(self.case()["peak"], 80, places=1)
        self.assertEqual(page.js("['st-section', 'btn-weak-dir'].map(id => Boolean(document.getElementById(id)))"), [False, False])


class UnknownMaterialTest(HookCase):
    material = "Mystery"

    def test_no_strength_no_verdict(self):
        page = self.offline()
        self.assertEqual(self.text(".yield-line"), "Not evaluated")
        self.slide(1)
        self.assertEqual(self.case()["verdict"], "notEvaluated")
        self.assertRegex(page.js("document.getElementById('drawer').innerText"), r"Safety margin\s*Not evaluated")
        page.wait("/^Peak [\\d.]+ MPa \\(strength not evaluated\\)$/.test(document.querySelector('.callout.peak').textContent)")
        self.assertNotRegex(page.js("document.getElementById('drawer').innerText"), r"yield ~|\d kg \(estimate")


class JapaneseTest(HookCase):
    lang = "ja"

    def test_words(self):
        page = self.offline()
        self.assertEqual(self.text(".yield-line"), f"約 {self.solved[0]['yieldLoadKg']:g} kg で変形し始める（目安）")
        self.assertEqual(self.text("#fea-disclaimer"), "このシミュレーションは未検証であり、誤差を含みます。")
        page.js("setLoad(activeStudy(), [10, 0, 0])")
        self.assertRegex(self.text("#btn-weak-dir"), r"^弱い向き: [\d.]+×$")
        page.wait("document.querySelector('.callout.load').textContent.startsWith('荷重 ')")
        self.assertEqual(self.text(".callout.fixed"), "固定")


class MovedLoadTest(HookCase):
    def test_drag_to_another_place(self):
        page = self.page
        self.open("study-1")
        self.view("top")
        first = page.js("activeStudy().loadOriginMm")
        _, _, tip = self.places()
        goal = self.screen([20, -4, 4])
        page.js("globalThis.pills = new Set(); setInterval(() => pills.add(document.querySelector('.callout.load')?.textContent), 5); void 0")
        self.drag(tip, (goal[0] - tip[0], goal[1] - tip[1]), release=False)
        self.assertEqual(page.js("arrowNow(activeStudy()).color"), page.js("NEW_SITE"))
        page("mouse", do="up", args=[])
        page.wait("activeStudy().solved && !activeStudy().moving", 30000)
        self.assertIn("Recalculating...", page.js("[...pills]"))
        st = page.js("(({loadOriginMm, force, peak, warnings, weakestDir}) => ({loadOriginMm, force, peak, warnings, weakestDir}))(activeStudy())")
        self.assertGreater(np.linalg.norm(np.subtract(st["loadOriginMm"], first)), 10)
        self.assertLess(np.linalg.norm(np.subtract(st["loadOriginMm"], [20, -4, 4])), 5)
        want = stress.move_load_site(self.project, 1, st["loadOriginMm"], [0, 0, -1], 10)
        self.assertLess(abs(want["peak"] / st["peak"] - 1), 0.2, "the same region of the surface, give or take an element")
        # The new basis is exact for other loads too, without asking again.
        page("clear")
        page.js("setLoad(activeStudy(), [1, 2, -30])")
        self.assertFalse([r for r in page("requests") if "move-site" in r])
        page("click", sel="#btn-load-reset")
        self.assertEqual(page.js("activeStudy().loadOriginMm"), first)
        self.check_exact(self.case())
        self.assertEqual(page("logged"), [])

    def test_reset_while_it_calculates(self):
        page = self.page
        self.open("study-1")
        first = self.case()
        page.js("setLoad(activeStudy(), [0, 0, -20]); moveSite(activeStudy(), [20, -4, 4]); resetLoad(activeStudy())")
        time.sleep(3)
        self.assertEqual(self.case(), first)
        self.assertFalse(page.js("Boolean(activeStudy().saved || activeStudy().moving)"))

    def test_the_support_takes_no_load(self):
        page = self.page
        self.open("study-1")
        page.js("moveSite(activeStudy(), [0, 0, 2])")
        page.wait("document.getElementById('toast').style.display === 'block'", 30000)
        self.assertFalse(page.js("Boolean(activeStudy().saved || activeStudy().moving)"))
        page("clear")  # Chromium logs every answer with 400


class HandleTest(HookCase):
    """What a press on the 3D view takes hold of, for the handles that no other test covers."""

    def middle(self):
        return self.screen(self.page.js("[...center]"))

    def test_note_by_tap_and_by_stroke(self):
        page = self.offline("editor")
        at = self.middle()
        page.js("setAnnotateMode(true)")
        self.drag(at, (0, 0))
        page.wait("document.getElementById('note-pop').classList.contains('open')")
        self.assertEqual(page.js("[pendingNote.part, pendingNote.kind ?? null]"), ["case", None])
        page.js("closeNotePop(); setAnnotateMode(true)")
        self.drag(at, (70, 40))
        note = page.js("pendingNote")
        self.assertEqual((note["kind"], note["part"]), ("sketch", "case"))
        self.assertGreater(len(note["stroke"]), 3)
        self.assertTrue(page.js("Boolean(document.querySelector('#sketch-svg path'))"))

    def test_measure(self):
        page = self.offline("editor")
        page("click", sel="#dock-meas")
        self.view("top")
        for point in ([5, 5, 4], [25, 5, 4]):
            self.drag(self.screen(point), (0, 0))
        self.assertAlmostEqual(page.js("V3.len(V3.sub(...measurePts))"), 20, delta=0.3)
        self.assertRegex(self.text("#dock-gauge"), r"(19\.[789]|20\.[0-3])\d mm")
        page.wait("Boolean(document.querySelector('.callout.meas'))")

    def test_pan_and_orbit(self):
        page = self.offline("editor")
        camera = "[cam.yaw, cam.pitch, ...cam.target]"
        start = page.js(camera)
        self.drag([200, 400], (40, 30))
        turned = page.js(camera)
        self.assertNotEqual(turned[:2], start[:2])
        self.assertEqual(turned[2:], start[2:])
        for args in ([], ["right"]):
            page.js(f"setView('iso'); void ({len(args)})")
            before = page.js(camera)
            if args:
                page("mouse", do="move", args=[200, 400])
                page("mouse", do="down", args=[{"button": "right"}])
                page("mouse", do="move", args=[260, 430])
                page("mouse", do="up", args=[{"button": "right"}])
            else:
                page.js("""(() => { const go = (type, x, y) => canvas.dispatchEvent(new PointerEvent(type, { pointerId: 1, clientX: x, clientY: y, shiftKey: true, bubbles: true }));
                  const keep = canvas.setPointerCapture; canvas.setPointerCapture = () => {}; go('pointerdown', 200, 400); go('pointermove', 260, 430); go('pointerup', 260, 430); canvas.setPointerCapture = keep; })()""")
            after = page.js(camera)
            self.assertEqual(after[:2], before[:2])
            self.assertGreater(np.linalg.norm(np.subtract(after[2:], before[2:])), 1)

    def test_free_part_is_pulled_and_falls(self):
        page = self.offline("try")
        page.wait("sim.body.origin[2] - deskShift < 0.6 && sim.peakImpactN > 0")
        self.view("iso")
        page.js("cam.dist = 260")  # the spring lifts a part from about 45 mm on
        at = self.screen(page.js("matPt(partMatrix(DATA.parts[0]), [20, 0, 4])"))
        self.drag(at, (30, -240), release=False)
        page.wait("sim.body.origin[2] - deskShift > 8 || Q.tiltDeg(sim.body.quat) > 30")
        self.assertTrue(page.js("sim.grab.forceN > 0 && canvas.classList.contains('grabbing-part')"))
        page("mouse", do="up", args=[])
        self.assertFalse(page.js("Boolean(sim.grab) || canvas.classList.contains('grabbing-part')"))
        page("click", sel="#try-restart")
        page.wait("sim.body.origin[2] - deskShift < 0.6")
        x = page.js("sim.body.origin[0]")
        page("click", sel="#try-flick")
        page.wait(f"sim.body.origin[0] > {x + 10}")


class CrankHandTest(HookCase):
    def prepare(self):
        publish(self.project, "v001", LYING)

    def test_the_hand_turns_the_crank(self):
        for size in ((1100, 720), (390, 780)):
            with self.subTest(size=size):
                page = self.offline("try", size)
                page("click", sel="#try-auto")
                page.wait("handUp && handState.pose && handState.alpha > 0.9 && mech.t > 0.05")
                self.assertEqual((page.js("gl.getError()"), page("errors"), page("logged")), (0, [], []))

    def test_trees_grow_while_idle(self):
        page = self.offline("editor")
        page.wait("T3Kernel.bvhBuild() === 0")
        slowest = page.js("Math.max(...DATA.parts.map((_, i) => { const t = performance.now(); T3Kernel.bvhBuild(i); return performance.now() - t; }))")
        self.assertLess(slowest, FRAME_MS)


if __name__ == "__main__":
    unittest.main()
