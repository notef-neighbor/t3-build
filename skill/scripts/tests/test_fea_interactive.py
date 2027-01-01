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
from test_fea_basis import HOOK, directions, hook, solve  # noqa: E402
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
        report.update(studies=[dict(result, id="case", material=self.material), report["studies"][1]], lang=self.lang)
        write_json(files, "report.json", report)
        np.savez_compressed(files / "study-01.npz", **data)

    def offline(self, tab="study-1", size=(1100, 720)):
        self.page("size", width=size[0], height=size[1])
        self.addCleanup(lambda: self.page("size", width=1100, height=720))
        self.addCleanup(lambda: self.assertEqual(self.page("logged"), []))
        file = Path(t3_preview.export_preview(self.project)["html"])
        self.page("goto", url=file.as_uri())
        self.page.js(f"switchTab('{tab}')")
        self.page.wait("!cam.goal")
        return self.page

    def open(self, tab):
        super().open(tab)
        self.page.wait("!cam.goal")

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
        return [self.screen(p.tolist()) for p in (tail, (at + tail) / 2, at - dir_ * 0.5)]

    def grip(self, at, kind="mouse"):
        """What a press there would take hold of."""
        return self.page.js(f"arrowGrip({{ clientX: {at[0]}, clientY: {at[1]}, pointerType: '{kind}' }}, activeStudy())?.grip ?? null")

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
        self.assertEqual(page.js("DATA.weakerFrom"), stress.WEAKER)
        for ratio, offered in ((1.19, False), (1.2, True), (1.3, True)):
            page.js(f"activeStudy().weakestRatio = {ratio}; paintStrength(activeStudy())")
            self.assertEqual(page.js("Boolean(document.getElementById('btn-weak-dir')?.checkVisibility())"), offered, ratio)
        page.js("setLoad(activeStudy(), [10, 0, 0])")
        self.assertTrue(page.js("""(() => { const b = document.getElementById('btn-weak-dir').getBoundingClientRect(), box = document.querySelector('.drawer-scroll').getBoundingClientRect();
          return b.top >= box.top && b.bottom <= box.bottom; })()"""), "seen without scrolling")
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

    CUT = """(() => { const st = activeStudy(), m = getStressGpu(st), got = {};
      m.cut = null; m.cutKey = '';
      const read = (gpu, loc) => { gl.bindBuffer(gl.ARRAY_BUFFER, gpu.buffers[loc]); const out = new Float32Array(gpu.count * 3); gl.getBufferSubData(gl.ARRAY_BUFFER, 0, out); return [...out]; };
      const cut = cutGpu(st, m); return { d: section.d, normal: section.normal, pos: read(cut, 0), col: read(cut, 2) }; })()"""

    def test_section(self):
        """The face of a section is flat, whole and smooth: one place has one color, whichever tetrahedra meet there."""
        page = self.offline()
        page("click", sel="#st-section")
        self.assertGreater(page.js("getStressGpu(activeStudy()).cells.length"), 100)
        for axis in range(3):
            for share in (20, 50, 83):
                with self.subTest(axis=axis, share=share):
                    page("click", sel=f'[data-axis="{axis}"]')
                    page.js(f"(() => {{ const s = document.getElementById('sl-section'); s.value = {share}; s.dispatchEvent(new Event('input', {{ bubbles: true }})); }})()")
                    cut = page.js(self.CUT)
                    pos, col = np.reshape(cut["pos"], (-1, 3)), np.reshape(cut["col"], (-1, 3))
                    self.assertEqual(int(np.flatnonzero(cut["normal"])[0]), axis)
                    self.assertGreater(len(pos), 100)
                    self.assertLess(np.abs(pos @ cut["normal"] - cut["d"]).max(), 1e-3)
                    seen = {}
                    for place, color in zip(np.round(pos, 3).tolist(), col):
                        seen.setdefault(tuple(place), []).append(color)
                    self.assertGreater(sum(len(c) > 1 for c in seen.values()), 50)
                    # One step of the 256 colors at the edge of a rounding is no crack.
                    self.assertLess(max(np.ptp(c, axis=0).max() for c in seen.values()), 0.03)
        page.wait("getStressGpu(activeStudy()).cut.count > 0")
        self.assertEqual(page.js("gl.getError()"), 0)
        page("click", sel="#st-section")
        self.assertFalse(page.js("section.on"))

    def test_the_face_of_a_section_has_the_stress_inside(self):
        """Linear between the nodes, as the engine has it there."""
        page = self.offline()
        page.js("exaggerateBending = false")
        page("click", sel="#st-section")
        page("click", sel='[data-axis="0"]')
        cut = page.js(self.CUT)
        data = self.solved[1]
        pos, col = np.reshape(cut["pos"], (-1, 3))[::37], np.reshape(cut["col"], (-1, 3))[::37]
        sigma = np.einsum("nfk,f->nk", data["unitStress"], HOOK["force"])
        corners = data["vertices"][data["tets"]]
        square = np.concatenate([np.ones((len(corners), 4, 1)), corners], axis=2).transpose(0, 2, 1)
        jet = np.array(page.js("[...JET]")).reshape(-1, 3)
        for place, color in zip(pos, col):
            share = np.linalg.solve(square, np.tile([1, *place], (len(square), 1))[:, :, None])[:, :, 0]
            cell = int(share.min(axis=1).argmax())
            here = share[cell] @ sigma[data["tets"][cell]]
            von = math.sqrt(1.5 * (here**2 @ stress.TWICE))
            np.testing.assert_allclose(color, jet[min(255, round(255 * von / 45))], atol=0.05)

    def test_colors_stand_for_the_same_stress_under_every_load(self):
        page = self.offline()
        node = "(() => { const st = activeStudy(), m = getStressGpu(st), gpu = m.gpu, out = new Float32Array(gpu.count * 3); gl.bindBuffer(gl.ARRAY_BUFFER, gpu.buffers[2]); gl.getBufferSubData(gl.ARRAY_BUFFER, 0, out); return { top: colorTop(st), col: [...out] }; })()"
        jet = np.array(page.js("[...JET]")).reshape(-1, 3)
        def level(col):
            """Share of the scale behind each color."""
            return np.array([np.abs(jet - c).sum(axis=1).argmin() for c in np.reshape(col, (-1, 3))[::11]]) / 255
        legend, before = "0 → Yield 45 MPa (Red ≥ 100%)", None
        yields = self.solved[0]["peak"] / 45
        for times in (1, 2, 0.98 / yields, 1.25 / yields):
            page.js(f"setLoad(activeStudy(), [0, 0, {-10 * times}])")
            got = page.js(node)
            self.assertEqual((got["top"], self.text("#mpa-scale small")), (45, legend))
            now = level(got["col"])
            self.assertAlmostEqual(now.max(), min(1, times * yields), delta=0.03)
            if before is not None:
                both = np.minimum(1, before[1] * times / before[0])
                self.assertLess(np.abs(both - now)[both < 0.97].max(), 0.03, "twice the load is twice as far up the scale")
            before = times, now
            mark = page.js("parseFloat(document.querySelector('.mpa-now').style.left)")
            self.assertAlmostEqual(mark, min(100, 100 * times * yields), delta=0.2)

    def test_bending_is_proportional_to_the_load(self):
        page = self.offline()
        drawn = "(() => { const m = getStressGpu(activeStudy()); let most = 0; for (let i = 0; i < m.bent.length; i++) most = Math.max(most, Math.abs(m.bent[i] - m.rest[i])); return [most, m.times, V3.len(V3.sub(m.hi, m.lo))]; })()"
        page.js("resetLoad(activeStudy())")
        first, times, size = page.js(drawn)
        self.assertLessEqual(times, 6)
        self.assertEqual(self.text('[data-live="bend"]'), f"×{float(f'{times:.2g}'):g}")
        for more in (0.5, 2, 3.2):
            page.js(f"setLoad(activeStudy(), [0, 0, {-10 * more}])")
            now, factor, _ = page.js(drawn)
            self.assertAlmostEqual(now / first, more, delta=0.01 * more)
            self.assertEqual(factor, times)
        self.slide(1)
        self.assertLess(page.js(drawn)[0], 0.21 * size)
        # Far beyond the slider the part stays on the screen, and the factor in the panel says so.
        page.js("setLoad(activeStudy(), [0, 0, -5000])")
        now, factor, _ = page.js(drawn)
        self.assertLess(now, 0.26 * size)
        self.assertLess(factor, times)
        self.assertEqual(self.text('[data-live="bend"]'), f"×{float(f'{factor:.2g}'):g}")

    def test_the_page_matches_the_engine_in_200_directions(self):
        page = self.offline()
        forces = directions(200, 11) * np.random.default_rng(3).uniform(0.1, 60, 200)[:, None]
        got = page.js(f"{json.dumps(forces.tolist())}.map(f => T3Kernel.feaEval(getStressGpu(activeStudy()).h, f).peak)")
        want = np.array([self.peak(f) for f in forces])
        worst = np.abs(np.array(got) / want - 1).max()
        print(f"\npage and engine, 200 directions: at most {worst:.4%} apart")
        self.assertLess(worst, 0.001)

    def test_the_arrow_stays_on_the_screen_and_is_easy_to_hold(self):
        for size, kind in (((1100, 720), "mouse"), ((390, 844), "touch")):
            for times in (0.05, 1, 10):
                with self.subTest(size=size, times=times):
                    page = self.offline(size=size)
                    page.js(f"new Promise(done => setTimeout(done, 400)); setLoad(activeStudy(), [0, 0, {-10 * times}])")
                    share = page.js("arrowNow(activeStudy()).length / radius")
                    self.assertTrue(0.28 <= share <= 0.62, share)
                    ball, shaft, tip = map(np.array, self.places())
                    area, top = page.js("freeArea()"), page.js("canvas.getBoundingClientRect().top")
                    self.assertTrue(area["left"] < ball[0] < area["right"] and area["top"] < ball[1] - top < area["bottom"], (ball, area))
                    way = (tip - ball) / np.linalg.norm(tip - ball)
                    side = np.array([-way[1], way[0]])
                    for off in (0, 38, -38):
                        self.assertEqual([self.grip(p + side * off, kind) for p in (ball, shaft, tip)], ["tilt", "size", "site"], off)
                    self.assertEqual(self.grip(ball - way * 38, kind), "tilt")
                    self.assertIsNone(self.grip(shaft + side * 60, kind))

    def test_hover_and_the_ball_under_the_pointer(self):
        page = self.offline()
        ball, shaft, tip = self.places()
        cursors = []
        for at in (ball, shaft, tip):
            page("mouse", do="move", args=at)
            cursors.append(page.js("[canvas.style.cursor, hotGrip, canvas.title]"))
        self.assertEqual([c[:2] for c in cursors], [["grab", "tilt"], ["ns-resize", "size"], ["move", "site"]])
        self.assertEqual(len({c[2] for c in cursors}), 3)
        page("mouse", do="move", args=[20, 300])
        self.assertEqual(page.js("[canvas.style.cursor, hotGrip]"), ["", None])
        # Pulling the shaft: the arrow gets longer with the pointer until it has its full length.
        way = np.array(ball) - tip
        way /= np.linalg.norm(way)
        long = page.js("arrowNow(activeStudy()).length")
        self.drag(shaft, (way * 12).tolist())
        self.assertAlmostEqual(page.js("arrowNow(activeStudy()).length") / long, 1 + 12 / np.linalg.norm(np.subtract(tip, ball)), delta=0.06)
        self.drag(self.places()[1], (way * 400).tolist())
        self.assertAlmostEqual(page.js("arrowNow(activeStudy()).length / radius"), 0.62, places=2)
        self.assertLessEqual(page.js("kgOf(activeStudy())"), page.js("fullLoad(activeStudy())") * 1.0001)
        # A press beside the ball does not make it jump.
        ball = self.places()[0]
        before = page.js("activeStudy().force")
        self.drag([ball[0] + 25, ball[1] - 10], (1, 0), steps=1)
        self.assertGreater(np.dot(before, page.js("activeStudy().force")) / np.dot(before, before), 0.999)

    def test_moving_the_place_needs_the_studio(self):
        page = self.offline()
        first = self.case()
        _, _, tip = self.places()
        page("clear")
        self.drag(tip, (-60, 20))
        self.assertIn("needs the live Studio", self.text("#toast"))
        self.assertEqual((self.case(), page("requests")), (first, []))

    def test_study_of_version_0_6_0(self):
        """Its basis has the stress per tetrahedron. It still opens, turns and can be cut."""
        file = self.project / "versions/v001/files/study-01.npz"
        with np.load(file) as data:
            old = {k: data[k] for k in data.files if k != "unitStress"}
        rows = old["q"][old["tets"]].mean(axis=1)
        np.savez_compressed(file, **{**old, "q": rows})
        page = self.offline()
        page.js("setLoad(activeStudy(), [3, 4, -20])")
        self.assertAlmostEqual(self.case()["peak"], float(stress.von_mises(rows, [3, 4, -20]).max()), delta=0.02)
        page("click", sel="#st-section")
        page.wait("getStressGpu(activeStudy()).cut?.count > 0")
        self.assertEqual((page.js("gl.getError()"), page("errors")), (0, []))
        page.js("section.on = false")

    def test_study_of_an_older_release(self):
        """One stress field without a basis: every size is exact, a direction or a place is not offered."""
        page = self.offline("study-2")
        page.js("setLoad(activeStudy(), [0, 0, -100])")
        self.assertAlmostEqual(self.case()["peak"], 80, places=1)
        self.assertEqual(page.js("['st-section', 'btn-weak-dir'].map(id => Boolean(document.getElementById(id)))"), [False, False])


class SmallPartTest(HookCase):
    """The hook of 40 mm is one part of a model that is half a meter high."""

    # The box around the part on the screen, as shares of the free stage. `arrow`: both ends of it are there too.
    LOOK = """(() => { const st = activeStudy(), { left, top, right, bottom } = freeArea(), w = canvas.clientWidth, h = canvas.clientHeight, vp = cameraVp(w, h);
      const at = pts => pts.map(p => project2D(vp, p, w, h)), v = studyPart(st).v, all = at(Array.from({ length: v.length / 3 }, (_, i) => [...v.slice(3 * i, 3 * i + 3)]));
      const arrow = arrowNow(st), xs = all.map(p => p[0]), ys = all.map(p => p[1]);
      const inside = p => p[0] >= left - 1 && p[0] <= right + 1 && p[1] >= top - 1 && p[1] <= bottom + 1;
      return { share: Math.max((Math.max(...xs) - Math.min(...xs)) / (right - left), (Math.max(...ys) - Math.min(...ys)) / (bottom - top)),
        inside: all.every(inside), arrow: at([arrow.at, arrow.tail]).every(inside) }; })()"""

    def prepare(self):
        super().prepare()
        files = self.project / "versions/v001/files"
        box = trimesh.creation.box((120, 90, 500))
        box.apply_translation((0, 150, 250))
        box.export(str(files / "parts/tower.stl"))
        report = json.loads((files / "report.json").read_text("utf-8"))
        report["parts"].append({**report["parts"][0], "id": "tower", "label": "Tower"})
        write_json(files, "report.json", report)

    def test_the_view_goes_to_the_part(self):
        for size in ((1280, 800), (390, 844)):
            with self.subTest(size):
                page = self.offline("editor", size)
                whole = page.js("cam.dist")
                page.js("switchTab('study-1')")
                self.assertAlmostEqual(page.js("cam.goal ? cam.dist : 0") / whole, 1, delta=0.35, msg="it travels there from the old view")
                page.wait("!cam.goal")
                self.assertLess(page.js("cam.dist"), whole / 3)
                near = page.js("[cam.dist, ...cam.target]")
                seen = page.js(self.LOOK)
                self.assertTrue(seen["inside"] and seen["arrow"], seen)
                self.assertGreater(seen["share"], 0.4)
                time.sleep(0.3)
                np.testing.assert_allclose(page.js("[cam.dist, ...cam.target]"), near, atol=0.01, err_msg="and rests there")
                # The same from a strength tab to another one, and for the presets of the camera.
                page.js("switchTab('study-2')")
                page.wait("!cam.goal")
                page.js("switchTab('study-1')")
                page.wait("!cam.goal")
                np.testing.assert_allclose(page.js("[cam.dist, ...cam.target]"), near, atol=0.01)
                self.view("front")
                self.assertGreater(page.js(self.LOOK)["share"], 0.4)
                # And back: the whole model again.
                page.js("switchTab('editor')")
                self.assertAlmostEqual(page.js("cam.dist") / whole, 1, delta=0.05)

    def test_the_arrow_has_the_size_of_the_part(self):
        page = self.offline()
        self.assertLess(page.js("arrowNow(activeStudy()).length"), 30)
        ball, shaft, tip = self.places()
        self.assertEqual([self.grip(p) for p in (ball, shaft, tip)], ["tilt", "size", "site"])
        self.drag(ball, (40, 20))
        self.check_exact(self.case())
        # The wheel goes closer to a small part than to the whole model.
        page.js("canvas.dispatchEvent(new WheelEvent('wheel', { deltaY: -9000 }))")
        self.assertLess(page.js("cam.dist"), 15)

    def test_nothing_covers_the_peak(self):
        """The label stands off with a line to the peak, from every side, and is gone when a section cuts the peak away."""
        covers = """new Promise(done => requestAnimationFrame(() => requestAnimationFrame(() => {
          const r = canvas.getBoundingClientRect(), p = project2D(cameraVp(r.width, r.height), getStressGpu(activeStudy()).peakAt, r.width, r.height), at = [p[0] + r.left, p[1] + r.top];
          const gaps = [...document.querySelectorAll('#callouts [data-x]')].map(e => { const b = e.getBoundingClientRect(); return Math.hypot(Math.max(b.left - at[0], at[0] - b.right, 0), Math.max(b.top - at[1], at[1] - b.bottom, 0)); });
          const boxes = [...document.querySelectorAll('#callouts [data-x]')].map(e => e.getBoundingClientRect());
          const overlap = boxes.some((a, i) => boxes.some((b, j) => i < j && a.left < b.right && b.left < a.right && a.top < b.bottom && b.top < a.bottom));
          done({ gap: Math.min(...gaps), lines: document.querySelectorAll('#callouts .lead').length, labels: boxes.length, overlap }); })))"""
        for size in ((1280, 800), (390, 844)):
            page = self.offline(size=size)
            for yaw in (-2.6, -1.4, -0.78, 0.4, 1.9):
                with self.subTest(size=size, yaw=yaw):
                    page.js(f"cam.yaw = {yaw}")
                    seen = page.js(covers)
                    self.assertEqual((seen["labels"], seen["lines"], seen["overlap"]), (3, 1, False))
                    self.assertGreaterEqual(seen["gap"], 21)
        page("click", sel="#st-section")
        kept = set()
        for share in (2, 98):
            page.js(f"section.share = {share / 100}; new Promise(done => requestAnimationFrame(() => requestAnimationFrame(done)))")
            there = page.js("Boolean(document.querySelector('.callout.peak'))")
            self.assertEqual(there, page.js("V3.dot(section.normal, getStressGpu(activeStudy()).peakAt) <= section.d"))
            kept.add(there)
        self.assertEqual(kept, {True, False})
        page.js("section.on = false")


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
        self.assertEqual(self.text("#mpa-scale small"), "Relative scale (yield not evaluated)")
        self.assertAlmostEqual(page.js("colorTop(activeStudy())"), self.solved[0]["peak"], places=1, msg="the peak of the study as designed")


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
        self.assertEqual(self.text("#mpa-scale small"), "0 → 降伏強度 45 MPa (赤 = 100%以上)")

    def test_no_english_is_left_in_the_strength_tab(self):
        page = self.offline()
        page.js("document.querySelector('details').open = true")
        for force, verdict in (([0, 0, -5], "合格見込み"), ([0, 0, -10 * 45 / self.solved[0]["peak"] / 1.2], "余裕小"), ([0, 0, -300], "強度不足の恐れ")):
            page.js(f"setLoad(activeStudy(), {force})")
            shown = page.js("document.getElementById('drawer').innerText + document.getElementById('dock-wrap').innerText")
            for word in ("安全率", verdict, "荷重", "安全余裕", "最大応力点", "荷重を戻す", "たわみ強調", "結果の説明", "荷重条件", "断面", "目標"):
                self.assertIn(word, shown)
            page("click", sel="#st-explain")
            self.assertIn(verdict, self.text("#toast"))
            page.js("showTabTip(document.querySelector('[data-tab=\"study-1\"]'), activeStudy())")
            for text in (shown, self.text("#toast"), page.js("document.getElementById('tab-tip').innerText")):
                left = set(re.findall(r"[A-Za-z]{3,}", text)) - {"MPa", "PLA", "Case", "Hook"}
                self.assertEqual(left, set())
        page.js("setLoad(activeStudy(), [10, 0, 0])")
        self.assertIn("弱い向き", self.text("#btn-weak-dir"))


class JapaneseUnknownMaterialTest(HookCase):
    lang, material = "ja", "Mystery"

    def test_the_scale_is_relative(self):
        self.offline()
        self.assertEqual(self.text("#mpa-scale small"), "相対スケール（材料強度未評価）")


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
