"""A strength study for every force and place: the quadratic form, its 16 bit copy, the weakest direction and moved loads.

The reference is always a separate scikit-fem solve that shares no code with `stress.press`.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
from open3dbuilds import scene, stress  # noqa: E402
from open3dbuilds.materials import TABLE  # noqa: E402
from test_studio import StudioCase, publish, write_json  # noqa: E402

HOOK = dict(id="hook", label="Hook", young=2400.0, poisson=0.35, size=4.0, fixed="-x", loaded="+x",
            force=(0.0, 0.0, -10.0), material="PLA")  # fmt: skip


def hook():
    """A drilled plate with a rib on one side, so that no direction is a symmetric one."""
    import cadquery as cq

    return (cq.Workplane("XY").box(40, 14, 4, centered=(False, True, False))
            .union(cq.Workplane("XY").box(25, 3, 9, centered=(False, False, False)))
            .cut(cq.Workplane("XY").center(30, 0).circle(3).extrude(4)))  # fmt: skip


def case_shell():
    """The size and element count of a usual printed housing."""
    import cadquery as cq

    return cq.Workplane("XY").box(70, 45, 18).edges("|Z").fillet(5).faces(">Z").shell(-2.4)


def slanted_beam():
    """Much stiffer along (1, 1, 0) than across, and that is none of the axes."""
    import cadquery as cq

    return cq.Workplane("XY").polyline([(0, 0), (80, 80), (80, 85), (0, 5)]).close().extrude(4)


def cantilever():
    """100 × 10 × 10 mm. With 10 N at its free end the textbook gives M y / I = 1000 · 5 / 833.3 = 6.00 MPa at the clamp."""
    import cadquery as cq

    return cq.Workplane("XY").box(100, 10, 10, centered=(False, True, True))


def solve(shape, case):
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "part.step"
        shape.val().exportStep(str(path))
        return stress.solve(path, case, shape.val().Volume())


class Reference:
    """Plain scikit-fem: a new factorisation for each force."""

    def __init__(self, nodes, tets, case, loaded=None):
        import skfem
        from skfem.models.elasticity import lame_parameters, linear_elasticity, linear_stress

        self.skfem = skfem
        self.mesh = skfem.MeshTet(nodes.T.copy(), tets.T.astype(np.int64).copy())
        element = skfem.ElementVector(skfem.ElementTetP2())
        self.basis = skfem.Basis(self.mesh, element, intorder=2)
        fixed, face = (stress.patch(self.mesh, scene.face(case["id"], case[key])) for key in ("fixed", "loaded"))
        self.held = self.basis.get_dofs(facets=fixed).all()
        self.patch = skfem.FacetBasis(self.mesh, element, facets=face if loaded is None else loaded, intorder=2)
        lame = lame_parameters(case["young"], case["poisson"])
        self.stiffness, self.law = skfem.asm(linear_elasticity(*lame), self.basis), linear_stress(*lame)
        corners = np.array([[0.0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        self.corners = skfem.Basis(self.mesh, element, quadrature=(corners, np.full(4, 1 / 24)))

    def solve(self, force):
        """(von Mises of the averaged stress per node, displacement per node)"""
        from skfem.helpers import sym_grad

        area = self.patch.dx.sum()
        load = self.skfem.LinearForm(lambda v, w: sum(force[i] * v[i] for i in range(3)) / area)
        u = self.skfem.solve(*self.skfem.condense(self.stiffness, load.assemble(self.patch), D=self.held))
        # [axis, axis, tetrahedron, corner], then the mean around each node, weighted by volume.
        at_corners, nodes = np.asarray(self.law(sym_grad(self.corners.interpolate(u)))), self.mesh.p.shape[1]
        weight = np.repeat(self.corners.dx.sum(axis=1)[:, None], 4, axis=1).ravel()
        share = np.bincount(self.mesh.t.T.ravel(), weight, nodes)
        s = np.array([[np.bincount(self.mesh.t.T.ravel(), weight * at_corners[i, j].ravel(), nodes) / share for j in range(3)] for i in range(3)])
        von = np.sqrt(((s[0, 0] - s[1, 1]) ** 2 + (s[1, 1] - s[2, 2]) ** 2 + (s[2, 2] - s[0, 0]) ** 2) / 2
                      + 3 * (s[0, 1] ** 2 + s[0, 2] ** 2 + s[1, 2] ** 2))  # fmt: skip
        return von, u[self.basis.nodal_dofs].T


def directions(count, seed=0):
    found = np.random.default_rng(seed).normal(size=(count, 3))
    return found / np.linalg.norm(found, axis=1)[:, None]


class BasisTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result, cls.data = solve(hook(), HOOK)
        cls.reference = Reference(cls.data["vertices"], cls.data["tets"], HOOK)

    def test_200_directions_match_separate_solves(self):
        packed = stress.pack_basis(self.data["q"], self.data["unitDisp"], unit_stress=self.data["unitStress"])
        self.assertNotIn("q", packed["layout"], "the page makes Q from the stress")
        frame, q16, u16 = stress.unpack_basis(json.loads(json.dumps(packed)))
        sizes = np.random.default_rng(5).uniform(0.1, 80, 200)
        exact = small = field = moved = 0.0
        for force in directions(200) * sizes[:, None]:
            von, disp = self.reference.solve(force)
            peak, reach, turned = von.max(), np.abs(disp).max(), frame @ force
            packed = stress.von_mises(q16, turned)
            exact = max(exact, np.abs(stress.von_mises(self.data["q"], force) - von).max() / peak)
            small = max(small, abs(packed.max() / peak - 1))
            field = max(field, np.abs(packed - von).max() / peak)
            moved = max(moved, np.abs(np.einsum("nfa,f->na", self.data["unitDisp"], force) - disp).max() / reach,
                        np.abs(np.einsum("nfa,f->na", u16, turned) - disp).max() / reach)  # fmt: skip
        print(f"\n200 directions: float64 {exact:.1e}, 16 bit peak {small:.5%}, 16 bit any node {field:.3%} of the peak, "
              f"displacement {moved:.4%}")  # fmt: skip
        self.assertLess(exact, 1e-6)
        self.assertLess(small, 0.0005)
        self.assertLess(moved, 0.001)
        # Near zero stress the root magnifies one step of 16 bits. That is about one step of a colour scale.
        self.assertLess(field, 0.01)

    def test_a_slanted_beam_keeps_the_small_stress_along_it(self):
        case = dict(HOOK, id="beam", loaded="+x", size=3.0)
        _, data = solve(slanted_beam(), case)
        packed = stress.pack_basis(data["q"], data["unitDisp"], unit_stress=data["unitStress"])
        frame, q16, _ = stress.unpack_basis(packed)
        along = np.array([1, 1, 0]) / math.sqrt(2)
        _, weak_peak = stress.weakest(data["q"])
        self.assertGreater(weak_peak / stress.von_mises(data["q"], along).max(), 20)
        for force in (along, *directions(200, 2)):
            peak = stress.von_mises(data["q"], force).max()
            self.assertLess(abs(stress.von_mises(q16, frame @ force).max() / peak - 1), 0.0005, force)

    def test_page_mesh(self):
        packed = json.loads(json.dumps(stress.pack_mesh(self.data)))
        arrays = stress.unpack(packed)
        nodes = np.array(packed["low"]) + np.array(packed["step"]) * arrays["nodes"].reshape(-1, 3)
        self.assertLess(np.abs(nodes - self.data["vertices"]).max(), 0.001)
        tets, faces = arrays["tets"].reshape(-1, 4), arrays["faces"].reshape(-1, 3)
        np.testing.assert_array_equal(tets, self.data["tets"])
        np.testing.assert_array_equal(faces, self.data["faces"])
        for face, tet in zip(faces, arrays["faceTet"]):
            self.assertLessEqual(set(face), set(tets[tet]))
        shown = stress.von_mises(self.data["q"], HOOK["force"])[faces].max(axis=1)
        np.testing.assert_allclose(shown, self.data["stress"])

    def test_a_cantilever_has_the_stress_of_the_textbook(self):
        """The stress at the surface, not that of the centroids below it, which are up to a quarter too low."""
        for size in (6.0, 5.0, 4.0):
            with self.subTest(size=size):
                case = dict(HOOK, id="beam", size=size)
                r, data = solve(cantilever(), case)
                von, disp = Reference(data["vertices"], data["tets"], case).solve(np.array(case["force"]))
                print(f"\ncantilever, {size:g} mm: {r['peak']:.3f} MPa of 6.00 nominal, {r['displacement']:.3f} mm of 1.667")
                self.assertAlmostEqual(r["peak"], 6.0, delta=0.06)
                self.assertAlmostEqual(r["peak"], von.max(), 6)
                self.assertAlmostEqual(r["displacement"], 10 * 100**3 / (3 * 2400 * 10**4 / 12), delta=0.02)
                # Bending is linear through the height and has no stress in the middle.
                x, _, z = data["vertices"].T
                middle = (x > 30) & (x < 70)
                got = stress.von_mises(data["q"], case["force"])[middle]
                np.testing.assert_allclose(got, (6 * (1 - x / 100) * np.abs(z) / 5)[middle], atol=0.35)

    def test_any_force_takes_a_fraction_of_a_millisecond(self):
        times = []
        for force in directions(50):
            start = time.perf_counter()
            stress.von_mises(self.data["q"], force)
            times.append(time.perf_counter() - start)
        self.assertLess(np.median(times), 0.0005)

    def test_weakest_direction(self):
        r, q = self.result, self.data["q"]
        weak, peak = np.array(r["weakestDir"]), r["weakestPeakMpaPerN"]
        self.assertAlmostEqual(np.linalg.norm(weak), 1)
        self.assertAlmostEqual(stress.von_mises(q, weak).max(), peak, 9)
        tried = stress.von_mises(q, directions(2000, 7)).max(axis=1)
        self.assertGreaterEqual(peak, tried.max())
        self.assertGreater(tried.max(), 0.98 * peak)
        self.assertAlmostEqual(r["weakestRatio"], peak * 10 / r["peak"], 2)

    def test_a_weaker_direction_is_said_in_two_languages(self):
        r, _ = solve(hook(), dict(HOOK, force=(10.0, 0, 0)))
        self.assertEqual(stress.WEAKER, 1.2)
        self.assertGreater(r["weakestRatio"], 3)
        self.assertLess(r["weakestYieldLoadKg"], r["yieldLoadKg"])
        self.assertIn("weaker", r["weakestNotice"])
        self.assertIn("弱い向き", r["ja"][r["weakestNotice"]])
        warning = r["warnings"][0]
        self.assertEqual((warning["code"], warning["en"]), ("weaker_direction", r["weakestNotice"]))
        at_worst, _ = solve(hook(), dict(HOOK, force=tuple(10 * x for x in r["weakestDir"])))
        self.assertEqual((at_worst["weakestRatio"], at_worst["weakestNotice"], at_worst["warnings"]), (1.0, "", []))

    def test_verdict_words(self):
        self.assertEqual({k: v.ja for k, v in stress.VERDICTS.items() if k in ("pass", "marginal", "weak")},
                         {"pass": "合格見込み", "marginal": "余裕小", "weak": "強度不足の恐れ"})

    def test_estimated_yield_load(self):
        r = json.loads(json.dumps(self.result, allow_nan=False))
        kg = 10 * TABLE["PLA"].yield_mpa / r["peak"] / 9.80665
        self.assertEqual(r["yieldLoadKg"], float(f"{kg:.2g}"))
        self.assertAlmostEqual(r["peakPct"], 100 * r["peak"] / TABLE["PLA"].yield_mpa, 1)
        self.assertEqual((r["appliedLoadN"], r["appliedLoadKg"], r["loadDir"]), (10.0, 1.0197, [0, 0, -1]))
        self.assertRegex(r["yieldText"], r"^Starts to yield around ~[\d.,]+ kg \(estimate\)$")
        self.assertRegex(r["ja"][r["yieldText"]], r"^約 [\d.,]+ kg で変形し始める（目安）$")
        self.assertIn("mesh", r["disclaimer"])
        self.assertIn("目安", r["ja"][r["disclaimer"]])
        self.assertEqual(r["notEvaluated"], [])

    def test_unknown_material_has_no_yield_load(self):
        for material in ("Unobtainium", None):
            r, _ = solve(hook(), dict(HOOK, material=material, force=(10.0, 0, 0)))
            for key in ("yieldLoadKg", "weakestYieldLoadKg", "peakPct", "yieldMpa", "safetyFactor"):
                self.assertIsNone(r[key], key)
            self.assertEqual((r["verdict"], r["yieldText"]), ("notEvaluated", ""))
            (missing,) = r["notEvaluated"]
            self.assertEqual((missing["what"], missing["code"]), ("yieldLoadKg", "unknown_yield_strength"))
            self.assertIn("判定していません", missing["ja"])
            # The direction is known all the same, only its load is not.
            self.assertGreater(r["weakestRatio"], 3)
            self.assertNotRegex(json.dumps([r["weakestNotice"], r["warnings"]], ensure_ascii=False), "kg|None")

    def test_nothing_is_said_to_break(self):
        source = Path(stress.__file__).read_text("utf-8").lower()
        for word in ("breaking load", "breaks at", "壊れる", "破壊荷重"):
            self.assertNotIn(word, source)

    def test_places_for_the_page(self):
        r = self.result
        np.testing.assert_allclose(r["loadOriginMm"], [40, 0, 2], atol=1e-6)
        self.assertAlmostEqual(r["fixOriginMm"][0], 0)
        outline = np.array(r["fixOutlineMm"])
        self.assertEqual(outline.shape[1:], (2, 3))
        self.assertAlmostEqual(np.abs(outline[:, :, 0]).max(), 0)
        # The plate is 14 × 4, the rib stands 5 above it: the contour of both, without the triangles inside.
        self.assertAlmostEqual(np.linalg.norm(outline[:, 0] - outline[:, 1], axis=1).sum(), 2 * (14 + 9), 2)
        self.assertEqual([r["ja"][r[key]] for key in ("fixLabel", "loadLabel")], ["固定", "荷重"])
        named, _ = solve(hook(), dict(HOOK, fix_label="Screwed to the wall", load_label="Bag"))
        self.assertEqual((named["fixLabel"], named["loadLabel"]), ("Screwed to the wall", "Bag"))


def published(root, shape, case):
    """A project with one version that has this study."""
    result, data = solve(shape, case)
    files = root / "versions/v001/files"
    files.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(files / "study-01.npz", **data)
    (files / "report.json").write_text(json.dumps(dict(parts=[], studies=[result])), "utf-8")
    return result, data


class MoveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory(prefix="o3d_fea_")
        cls.addClassCleanup(folder.cleanup)
        cls.addClassCleanup(stress._models.clear)
        cls.project = Path(folder.name).resolve()
        cls.case = dict(HOOK, id="shell", size=3.2, fixed="-z", loaded="+z", force=(0.0, 0.0, -20.0))
        cls.result, cls.data = published(cls.project, case_shell(), cls.case)

    def move(self, *args, **more):
        return stress.move_load_site(self.project, "study-1", *args, **more)

    def test_moved_load_matches_a_new_solve_and_is_fast(self):
        places = ([35, 3, 2], [-12, 22.5, 4], [5, -22.5, 6.5])
        self.move(places[0])
        times = []
        for place, force in zip(places * 3, directions(9, 3) * 12):
            start = time.perf_counter()
            moved = self.move(place, force.tolist(), 12)
            times.append(time.perf_counter() - start)
        print(f"\nmoved load, {self.result['elements']} elements: median {np.median(times) * 1000:.0f} ms, "
              f"slowest {max(times) * 1000:.0f} ms")  # fmt: skip
        self.assertLess(np.median(times), 0.3)

        ((_, model),) = stress._models.values()
        frame, q16, u16 = stress.unpack_basis(moved["basis"])
        facets = model.footprint(np.array(places[2], float))
        von, disp = Reference(self.data["vertices"], self.data["tets"], self.case, facets).solve(force)
        self.assertAlmostEqual(moved["peak"] / von.max(), 1, 6)
        self.assertAlmostEqual(moved["p95"] / np.percentile(von, 95), 1, 6)
        self.assertLess(abs(stress.von_mises(q16, frame @ force).max() / von.max() - 1), 0.0005)
        self.assertLess(np.abs(np.einsum("nfa,f->na", u16, frame @ force) - disp).max() / np.abs(disp).max(), 0.001)
        np.testing.assert_allclose(moved["force"], force)

    def test_footprint(self):
        moved = self.move([35, 3, 2])
        np.testing.assert_allclose(moved["loadOriginMm"], [35, 3, 2], atol=self.case["size"])
        # On the outer side of the 2.4 mm wall only, and about 2 % of the surface.
        self.assertAlmostEqual(moved["loadOriginMm"][0], 35)
        ((_, model),) = stress._models.values()
        self.assertLess(moved["loadAreaMm2"], 0.04 * model.site(model.surface)["area"])
        self.assertEqual((moved["fixOriginMm"], moved["fixOutlineMm"]), (self.result["fixOriginMm"], self.result["fixOutlineMm"]))
        self.assertEqual(moved["warnings"][-1]["code"], "load_area")

    def test_the_force_of_the_study_is_the_default(self):
        self.assertEqual(self.move([35, 3, 2])["force"], [0, 0, -20])
        self.assertEqual(self.move([35, 3, 2], [0, 5, 0])["force"], [0, 20, 0])
        self.assertEqual(self.move([35, 3, 2], load_n=3)["force"], [0, 0, -3])
        np.testing.assert_allclose(self.move([35, 3, 2], [1e300, 0, 0], 3)["force"], [3, 0, 0])

    def test_refused_places(self):
        for place, reason in (([0, 0, 40], "not on the surface"), ([1e300, 0, 0], "not on the surface"),
                              ([0, 0, 1], "not on the surface"), ([0, 0, -9], "fixed face")):  # fmt: skip
            with self.assertRaisesRegex(ValueError, reason):
                self.move(place)

    def test_new_version_gets_a_new_model(self):
        first = self.move([35, 3, 2])
        with tempfile.TemporaryDirectory() as tmp:
            other = Path(tmp).resolve()
            published(other, case_shell(), dict(self.case, material="Unobtainium", young=4800.0))
            moved = stress.move_load_site(other, 1, [35, 3, 2])
        self.assertAlmostEqual(moved["displacement"] / first["displacement"], 0.5, 6)
        self.assertEqual((moved["yieldLoadKg"], moved["verdict"]), (None, "notEvaluated"))
        self.assertLessEqual(len(stress._models), stress.CACHED_MODELS)


class MoveRouteTest(StudioCase):
    PLACE = [30.0, 7.0, 2.0]

    @classmethod
    def setUpClass(cls):
        cls.solved = solve(hook(), HOOK)
        cls.addClassCleanup(stress._models.clear)

    def prepare(self):
        publish(self.project, "v001")
        files = self.project / "versions/v001/files"
        result, data = self.solved
        report = json.loads((files / "report.json").read_text("utf-8"))
        # The two other studies stay as an older release left them, without tetrahedra.
        report["studies"][0] = dict(result, id="case")
        write_json(files, "report.json", report)
        np.savez_compressed(files / "study-01.npz", **data)

    def test_moved_load(self):
        first = self.post("/fea/move-site", study="study-1", loadOriginMm=self.PLACE)
        for key in ("basis", "loadOriginMm", "loadDir", "weakestDir", "yieldLoadKg", "peak", "peakPct", "safetyFactor", "verdict",
                    "notEvaluated", "warnings"):  # fmt: skip
            self.assertIn(key, first)
        self.assertEqual((first["study"], first["version"], first["appliedLoadN"]), ("study-1", "v001", 10.0))
        again = self.post("/fea/move-site", study=1, loadOriginMm=self.PLACE, loadDir=[0, 0, -2], loadN=20, revision="v001")
        self.assertAlmostEqual(again["peak"] / first["peak"], 2)
        self.assertEqual(again["basis"], first["basis"])
        frame, q, _ = stress.unpack_basis(again["basis"])
        self.assertLess(abs(stress.von_mises(q, frame @ np.array(again["force"])).max() / again["peak"] - 1), 0.0005)

    def test_bad_requests(self):
        def send(body, code):
            got, raw = self.ask("POST", "/fea/move-site", body)
            self.assertEqual(got, code, (body, raw))
            self.assertFalse(json.loads(raw)["ok"])

        good = f'"loadOriginMm": {self.PLACE}'
        for body in (
            "", "[1]", "{", "{}", '{"study": 1}', "{" + good + "}",
            '{"study": 1, "loadOriginMm": [NaN, 0, 0]}', '{"study": 1, "loadOriginMm": [0, Infinity, 0]}',
            '{"study": 1, "loadOriginMm": [0, 0]}', '{"study": 1, "loadOriginMm": "abc"}', '{"study": 1, "loadOriginMm": [true, 0, 0]}',
            '{"study": 1, "loadOriginMm": [1' + "0" * 400 + ', 0, 0]}', '{"study": 1, "loadOriginMm": [900, 0, 0]}',
            '{"study": 1, ' + good + ', "loadDir": [0, 0, 0]}', '{"study": 1, ' + good + ', "loadDir": [0, 0, -Infinity]}',
            '{"study": 1, ' + good + ', "loadN": NaN}', '{"study": 1, ' + good + ', "loadN": 0}',
            '{"study": 1, ' + good + ', "loadN": -5}', '{"study": 1, ' + good + ', "loadN": "5"}',
            '{"study": true, ' + good + "}", '{"study": "../../study-1", ' + good + "}", '{"study": 1.5, ' + good + "}",
        ):  # fmt: skip
            send(body, 400)
        for study in ("0", "-1", "99", '"study-99"', "2"):
            send('{"study": ' + study + ", " + good + "}", 404)
        send('{"study": 1, "revision": "v000", ' + good + "}", 409)
        self.post("/fea/move-site", study=1, loadOriginMm=self.PLACE)

    def test_foreign_requests(self):
        body = json.dumps(dict(study=1, loadOriginMm=self.PLACE))
        self.assertEqual(self.ask("POST", "/fea/move-site", body, Host="evil.example")[0], 403)
        self.assertEqual(self.ask("POST", "/fea/move-site", body, Origin="https://evil.example")[0], 403)
        self.assertEqual(self.ask("GET", "/fea/move-site")[0], 404)


if __name__ == "__main__":
    unittest.main()
