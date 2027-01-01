"""Track C tests: declarative DFM guardrails, honest elastomer FEA (B1), CNC process taxonomy & B-Rep promotion.

Run with the engine Python:
  python tests/test_dfm_elastomer.py
"""

from __future__ import annotations

import ast
import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

from open3dbuilds import dfm, geometry, materials, scene, sculta_bridge, step, stress  # noqa: E402


def _tess(shape: cq.Shape | cq.Workplane) -> trimesh.Trimesh:
    if isinstance(shape, cq.Workplane):
        shape = shape.val()
    return geometry.tessellated(shape, 0.055, 0.13)


def _wearable_body() -> cq.Shape:
    return cq.Workplane("XY").box(68.0, 68.0, 29.0).edges("|Z").fillet(10.0).val()


def _sla_1pc_bad_bumper() -> cq.Shape:
    outer = cq.Workplane("XY").box(70.0, 70.0, 32.6).edges("|Z").fillet(10.9)
    cavity = cq.Workplane("XY").box(68.2, 68.2, 29.2).edges("|Z").fillet(10.1)
    window = cq.Workplane("XY").box(64.4, 64.4, 40.0).edges("|Z").fillet(8.0)
    shell = outer.cut(cavity).cut(window)
    boss = cq.Workplane("XY").center(0, 37.5).box(14.0, 6.0, 10.0)
    tunnel = cq.Workplane("YZ").workplane(offset=-10.0).center(37.5, 0.0).circle(1.05).extrude(20.0)
    return shell.union(boss).cut(tunnel).val()


def _sla_2pc_good_bumper() -> cq.Shape:
    outer = cq.Workplane("XY").workplane(offset=-14.5).box(72.9, 72.9, 31.45, centered=(True, True, False)).edges("|Z").fillet(12.0)
    cavity = cq.Workplane("XY").workplane(offset=-16.0).box(68.9, 68.9, 30.95, centered=(True, True, False)).edges("|Z").fillet(10.45)
    front_win = cq.Workplane("XY").workplane(offset=10.0).box(64.0, 64.0, 12.0, centered=(True, True, False)).edges("|Z").fillet(8.0)
    shell = outer.cut(cavity).cut(front_win)
    boss = cq.Workplane("XY").center(0, 39.0).box(16.0, 7.0, 10.0)
    tunnel = cq.Workplane("YZ").workplane(offset=-12.0).center(39.0, 0.0).circle(1.30).extrude(24.0)
    return shell.union(boss).cut(tunnel).val()


def _tpu_slender_loop_and_key() -> tuple[cq.Shape, cq.Shape]:
    base = cq.Workplane("XY").box(18.0, 8.0, 6.0, centered=(True, True, False))
    post = cq.Workplane("XY").workplane(offset=6.0).box(3.0, 2.0, 16.0, centered=(True, True, False))
    tunnel_block = cq.Workplane("XY").center(6.0, 0.0).box(6.0, 8.0, 6.0, centered=(True, True, False))
    tunnel = cq.Workplane("XZ").workplane(offset=-6.0).center(6.0, 3.0).circle(0.90).extrude(12.0)
    loop = base.union(post).union(tunnel_block).cut(tunnel).val()
    key = cq.Workplane("XY").center(-12.18, 0.0).box(6.0, 6.0, 4.0, centered=(True, True, False)).val()
    return loop, key


def _tpu_stout_loop_and_key() -> tuple[cq.Shape, cq.Shape]:
    body = cq.Workplane("XY").box(24.0, 10.0, 18.0, centered=(True, True, False))
    tunnel = cq.Workplane("XZ").workplane(offset=-8.0).center(0.0, 11.0).circle(1.50).extrude(16.0)
    loop = body.cut(tunnel).val()
    key = cq.Workplane("XY").center(-15.40, 0.0).box(6.0, 6.0, 4.0, centered=(True, True, False)).val()
    return loop, key


def _cnc_al6061_bracket() -> cq.Shape:
    web = cq.Workplane("XY").box(300.0, 20.0, 40.0, centered=(True, True, False))
    flange = cq.Workplane("XY").workplane(offset=28.0).center(0.0, 25.0).box(300.0, 30.0, 12.0, centered=(True, True, False))
    hole = cq.Workplane("XY").workplane(offset=-2.0).center(120.0, 28.0).circle(3.0).extrude(50.0)
    return web.union(flange).cut(hole).val()


class TestDfmElastomer(unittest.TestCase):
    def test_zero_vendor_branching_in_core(self):
        """AST guard: core modules contain zero hardcoded vendor profile conditionals."""
        pkg = SCRIPTS / "open3dbuilds"
        for name in ("dfm.py", "stress.py", "exports.py", "step.py", "geometry.py", "scene.py"):
            tree = ast.parse((pkg / name).read_text(encoding="utf-8"), filename=name)
            for node in ast.walk(tree):
                if isinstance(node, ast.Compare):
                    for sub in ast.walk(node):
                        if isinstance(sub, ast.Constant) and isinstance(sub.value, str):
                            val = sub.value.lower()
                            self.assertFalse(
                                val.startswith(("jlc3dp_", "jlc_")),
                                f"Vendor branching constant {sub.value!r} found in {name}:{node.lineno}",
                            )

    def test_b1_material_honesty(self):
        """Generic 'Resin' / 'Clear Resin' / '6061-T6' stay notEvaluated; explicit grades resolve."""
        for unknown in ("Resin", "Clear Resin", "6061-T6", "Aluminum 7075"):
            self.assertEqual(stress.strength(unknown, 1.0, 1.0)["verdict"], "notEvaluated", unknown)
        r8001 = materials.find("8001 Clear Resin")
        self.assertIsNotNone(r8001)
        self.assertEqual(r8001.name, "RESIN 8001")
        self.assertTrue(r8001.brittle)
        self.assertEqual(r8001.elongation_pct, 4.0)
        tpu = materials.find("TPU 95A")
        self.assertIsNotNone(tpu)
        self.assertEqual(tpu.name, "TPU")
        self.assertTrue(tpu.elastomer)
        self.assertEqual(tpu.linear_strain_limit_pct, 5.0)

    def test_brittle_sla_8001_and_order_manifest(self):
        """jlc3dp_8001_clear catches snap-fit undercut, thin wall, clearcoat tunnel/clearance, and passes 2-pc."""
        body, bad, good = _wearable_body(), _sla_1pc_bad_bumper(), _sla_2pc_good_bumper()
        body_m, bad_m, good_m = _tess(body), _tess(bad), _tess(good)

        bad_rep = dfm.audit_dfm(
            [
                dfm.AuditPart("body_ref", "Body", "reference", "ABS", body_m, body, locked=True),
                dfm.AuditPart("bumper_1pc", "1-Piece Wrap", "sla", "8001 Clear Resin", bad_m, bad),
            ],
            profile_name="jlc3dp_8001_clear",
        )
        codes = {f["code"] for f in bad_rep["findings"]}
        self.assertEqual(bad_rep["status"], "fail")
        self.assertTrue({"brittle_snap_undercut", "thin_wall", "tunnel_collapse", "finish_interference"} <= codes, codes)

        with tempfile.TemporaryDirectory(prefix="t3_dfm_sla_") as tmp:
            export_dir = Path(tmp) / "parts"
            # Include a keepout volume overlapping the shell to confirm DFM ignores keepout air volumes!
            keepout_mesh = trimesh.creation.box([80.0, 80.0, 40.0])
            good_rep = dfm.audit_dfm(
                [
                    dfm.AuditPart("body_ref", "Body", "reference", "ABS", body_m, body, locked=True),
                    dfm.AuditPart("cam_fov", "FOV", "reference", "", keepout_mesh, keepout={"kind": "cone"}),
                    dfm.AuditPart("bumper_2pc", "2-Piece Open-Back", "sla", "8001 Clear Resin", good_m, good),
                ],
                profile_name="jlc3dp_8001_clear",
                export_dir=export_dir,
            )
            self.assertEqual(good_rep["status"], "pass", good_rep["findings"])
            entry = good_rep["orderManifest"][0]
            self.assertEqual(entry["finishAdderMm"], 0.15)
            self.assertFalse(entry["bedLayoutEligible"])
            self.assertTrue(entry["feaEligible"])
            for rel, meta in entry["files"].items():
                self.assertRegex(meta["sha256"], r"^[0-9a-f]{64}$")
                self.assertEqual(meta["sha256"], hashlib.sha256((Path(tmp) / rel).read_bytes()).hexdigest())

            # Custom JSON profile file loading works with zero code changes
            custom_json = Path(tmp) / "custom_sla.json"
            custom_json.write_text(json.dumps({
                "id": "vendor_x_clear",
                "label": "Vendor X Clear SLA",
                "process": "sla",
                "default_material": "RESIN 8001",
                "tolerance_mm": 0.15,
                "min_wall_mm": 1.2,
                "min_tunnel_mm": 2.0,
                "min_clearance_mm": 0.30,
                "finish_adder_mm": 0.15,
                "check_brittle_snap": True,
            }), encoding="utf-8")
            custom_prof = dfm.resolve_profile(str(custom_json))
            self.assertEqual(custom_prof.id, "vendor_x_clear")

    def test_tpu95a_dfm_and_honest_30n_lanyard_fea(self):
        """TPU 95A: clearance/tunnel DFM + real 30 N Gmsh/skfem FEA honoring B1 large-strain gate."""
        bad_loop, bad_key = _tpu_slender_loop_and_key()
        good_loop, good_key = _tpu_stout_loop_and_key()

        bad_dfm = dfm.audit_dfm(
            [
                dfm.AuditPart("tpu_loop", "Slender Loop", "fdm", "TPU 95A", _tess(bad_loop), bad_loop),
                dfm.AuditPart("btn_key", "Key", "fdm", "PLA", _tess(bad_key), bad_key),
            ],
            profile_name="jlc3dp_tpu95a",
        )
        self.assertTrue({"tunnel_collapse", "tight_clearance"} <= {f["code"] for f in bad_dfm["findings"]})

        good_dfm = dfm.audit_dfm(
            [
                dfm.AuditPart("tpu_loop", "Stout Loop", "fdm", "TPU 95A", _tess(good_loop), good_loop),
                dfm.AuditPart("btn_key", "Key", "fdm", "TPU 95A", _tess(good_key), good_key),
            ],
            profile_name="jlc3dp_tpu95a",
        )
        self.assertEqual(good_dfm["status"], "pass", good_dfm["findings"])

        with tempfile.TemporaryDirectory(prefix="t3_tpu_fea_") as tmp:
            bad_step = Path(tmp) / "bad_loop.step"
            bad_loop.exportStep(str(bad_step))
            # Omit poisson= to also prove stress.solve preserves material table's poisson (0.48 for TPU)!
            bad_case = {
                "id": "tpu_loop", "material": "TPU 95A", "fixed": "-z", "loaded": "+z",
                "force": [0.0, 0.0, 30.0], "young": 26.0, "size": 2.0, "label": "Lanyard pull (30 N)",
            }
            bad_fea, _ = stress.solve(bad_step, bad_case, bad_loop.Volume())
            self.assertAlmostEqual(bad_fea["poisson"], 0.48, places=4)
            self.assertGreater(bad_fea["peakStrainPct"], 10.0)
            self.assertEqual(bad_fea["strainRegime"], "large_strain_nonlinear")
            self.assertEqual(bad_fea["verdict"], "notEvaluated")
            self.assertIsNone(bad_fea["safetyFactor"])
            self.assertTrue(any(e["code"] == "large_strain_hyperelastic" for e in bad_fea["notEvaluated"]))

            good_step = Path(tmp) / "good_loop.step"
            good_loop.exportStep(str(good_step))
            good_case = {
                "id": "tpu_loop", "material": "TPU 95A", "fixed": "-z", "loaded": "+z",
                "force": [0.0, 0.0, 30.0], "young": 26.0, "poisson": 0.48, "size": 3.0,
            }
            good_fea, _ = stress.solve(good_step, good_case, good_loop.Volume())
            self.assertLessEqual(good_fea["peakStrainPct"], 5.0)
            self.assertEqual(good_fea["strainRegime"], "small_strain_linear")
            self.assertEqual(good_fea["verdict"], "pass")
            self.assertGreater(good_fea["safetyFactor"], 2.0)
            self.assertGreater(good_fea["stiffnessNPerMm"], 0.0)

    def test_stress_error_hints_mention_near_touch_and_size(self):
        """Missing flat face guides callers toward near=/touch=; missed patch box reports span & size=."""
        with tempfile.TemporaryDirectory(prefix="t3_hints_") as tmp:
            p_box = Path(tmp) / "box.step"
            cq.Workplane("XY").box(10.0, 10.0, 10.0).val().exportStep(str(p_box))
            case_box = {
                "id": "box", "material": "PLA", "fixed": ["-z", [90, 90, -10], [100, 100, 10]],
                "loaded": "+z", "force": [0, 0, -5], "young": 2400.0, "poisson": 0.35, "size": 4.0,
            }
            with self.assertRaisesRegex(ValueError, r"misses the -z face.*size="):
                stress.solve(p_box, case_box, 1000.0)

            p_cyl = Path(tmp) / "cyl.step"
            cyl = cq.Workplane("XY").cylinder(20.0, 10.0).val()
            cyl.exportStep(str(p_cyl))
            case_cyl = {
                "id": "cyl", "material": "PLA", "fixed": "-z",
                "loaded": "+x", "force": [0, 0, -5], "young": 2400.0, "poisson": 0.35, "size": 5.0,
            }
            with self.assertRaisesRegex(ValueError, r"no flat face at its \+x end.*near=.*touch="):
                stress.solve(p_cyl, case_cyl, cyl.Volume())

    def test_cnc_al6061_skips_printer_checks_and_runs_fea(self):
        """300x50x40 mm CNC Al 6061 overhanging bracket skips FDM bed/overhang warnings & passes real FEA."""
        self.assertTrue(scene.is_manufactured("cnc"))
        self.assertFalse(scene.is_printable("cnc"))
        self.assertFalse(scene.needs_overhang_check("cnc"))
        self.assertFalse(scene.exports_stl("cnc"))

        bracket = _cnc_al6061_bracket()
        with tempfile.TemporaryDirectory(prefix="t3_cnc_") as tmp:
            proj = Path(tmp) / "cnc_proj"
            proj.mkdir()
            (proj / "design.py").write_text(
                'import cadquery as cq\n'
                'def build(d):\n'
                '    d.title = "CNC Bracket"\n'
                '    web = cq.Workplane("XY").box(300, 20, 40, centered=(True, True, False))\n'
                '    flange = cq.Workplane("XY").workplane(offset=28).center(0, 25).box(300, 30, 12, centered=(True, True, False))\n'
                '    d.part("bracket", web.union(flange), process="cnc", material="Aluminum 6061")\n',
                encoding="utf-8",
            )
            # step.step() must emit ZERO bed-fit / overhang warnings for process="cnc"!
            res = step.step(proj)
            self.assertTrue(res["ok"], res)
            self.assertEqual(res.get("warnings", []), [])

            export_dir = Path(tmp) / "parts"
            rep = dfm.audit_dfm(
                [dfm.AuditPart("bracket", "Al6061 Bracket", "cnc", "Aluminum 6061", _tess(bracket), bracket)],
                profile_name="cnc_al6061",
                export_dir=export_dir,
            )
            self.assertEqual(rep["status"], "pass", rep["findings"])
            entry = rep["orderManifest"][0]
            self.assertFalse(entry["bedLayoutEligible"])
            self.assertFalse(entry["overhangCheckEligible"])
            self.assertTrue(entry["feaEligible"])
            self.assertIn("parts/bracket.step", entry["files"])
            self.assertNotIn("parts/bracket.stl", entry["files"])

            fea, _ = stress.solve(
                export_dir / "bracket.step",
                {
                    "id": "bracket", "material": "Aluminum 6061", "fixed": "-z", "loaded": "+z",
                    "force": [0.0, 0.0, -200.0], "young": 69000.0, "poisson": 0.33, "size": 10.0,
                },
                bracket.Volume(),
            )
            self.assertEqual(fea["verdict"], "pass")
            self.assertEqual(fea["strainRegime"], "small_strain_linear")
            self.assertLess(fea["peakStrainPct"], 0.5)

    def test_sculta_sdf_promotion_roundtrip(self):
        """promote_to_cadquery archives STL with SHA-256, writes valid design.py in same project & checks fidelity."""
        proto_mesh = trimesh.creation.box([68.0, 68.0, 29.0])
        with tempfile.TemporaryDirectory(prefix="t3_promote_") as tmp:
            proj = Path(tmp)
            inputs = proj / "inputs"
            inputs.mkdir()
            proto_stl = inputs / "sculta_model.stl"
            proto_mesh.export(str(proto_stl))
            (inputs / "sculta_model.json").write_text(json.dumps({
                "schema": sculta_bridge.SCHEMA,
                "title": "Wave Bumper",
                "unit": "mm",
                "scale": 1.0,
                "parts": [{"id": "bumper", "label": "Bumper", "file": "sculta_model.stl", "volume": float(proto_mesh.volume)}],
            }), encoding="utf-8")
            (proj / "design.py").write_text(sculta_bridge.DESIGN, encoding="utf-8")

            out = sculta_bridge.promote_to_cadquery(proj)
            self.assertTrue(out["ok"])
            self.assertEqual(out["promotedPart"], "bumper")
            self.assertRegex(out["sourceSha256"], r"^[0-9a-f]{64}$")
            self.assertEqual(out["extractedBoundsMm"], [68.0, 68.0, 29.0])
            self.assertTrue((proj / out["sourceStl"]).is_file())
            self.assertTrue(Path(out["backup"]).is_file())

            # Promoted design.py must execute cleanly via step.step() in the SAME project!
            stepped = step.step(proj)
            self.assertTrue(stepped["ok"], stepped)

            brep_mesh = _tess(cq.Workplane("XY").box(68.0, 68.0, 29.0))
            fid = sculta_bridge.compare_promotion_fidelity(proto_mesh, brep_mesh)
            self.assertLess(fid["p95SurfaceDevMm"], 0.05)
            self.assertLess(fid["volumeDeltaPct"], 0.5)

    def test_08_pipeline_verify_with_dfm_process_profile(self):
        from open3dbuilds import pipeline

        with tempfile.TemporaryDirectory(prefix="t3_verify_dfm_") as tmp:
            proj = Path(tmp)
            (proj / "design.py").write_text(
                "import cadquery as cq\n"
                "def build(d):\n"
                "    d.title, d.lang = 'SLA Block', 'en'\n"
                "    d.part('shell', cq.Workplane('XY').box(30, 30, 12), process='sla', material='8001 Clear Resin')\n",
                encoding="utf-8",
            )
            rep = pipeline.build(proj)
            self.assertEqual(rep["beds"], 0)
            ver = pipeline.verify(proj, process="jlc3dp_8001_clear")
            self.assertTrue(ver["ok"], ver)
            self.assertEqual(ver["dfm"]["profile"], "jlc3dp_8001_clear")
            self.assertEqual(len(ver["orderManifest"]), 1)
            self.assertIn("parts/shell.step", ver["orderManifest"][0]["files"])
            self.assertIn("parts/shell.stl", ver["orderManifest"][0]["files"])

    def test_09_exact_undercut_sharp_filleted_and_pcb_snap_hooks(self):
        """P0-3: manifold3d sweep+project undercut is exact on sharp boxes, fillets, PCB snap hooks & unknown mats."""
        def _wrap(lip: float) -> cq.Shape:
            return (
                cq.Workplane("XY").box(42, 42, 20)
                .cut(cq.Workplane("XY").box(36, 36, 16))
                .cut(cq.Workplane("XY").box(35 - 2 * lip, 35 - 2 * lip, 30, centered=(True, True, False)))
                .val()
            )

        sharp_box = _tess(cq.Workplane("XY").box(35, 35, 15).val())
        fillet_box = _tess(cq.Workplane("XY").box(35, 35, 15).edges("|Z").fillet(6).edges().fillet(1).val())
        for lip, expected in ((1.0, 1.0), (2.5, 2.5), (5.0, 5.0), (8.0, 7.5)):
            wrap_m = _tess(_wrap(lip))
            for mate in (sharp_box, fillet_box):
                uc = dfm.measure_assembly_undercut(wrap_m, mate)
                self.assertAlmostEqual(uc["minUndercutMm"], expected, delta=0.15)

        # PCB under two localized snap hooks in the middle of its long edges
        pcb = cq.Workplane("XY").box(60, 40, 1.6).val().translate(cq.Vector(0, 0, -2.5))
        tray_wp = cq.Workplane("XY").box(66, 46, 14).cut(
            cq.Workplane("XY").workplane(offset=-4).box(60.8, 40.8, 14, centered=(True, True, False))
        )
        for s in (1, -1):
            tray_wp = tray_wp.union(cq.Workplane("XY").box(10, 3, 2).translate((0, s * 19.4, 2.6)))
        tray = tray_wp.val()
        tray = tray if isinstance(tray, cq.Solid) else tray.Solids()[0]
        tm, pm = _tess(tray), _tess(pcb)
        uc_pcb = dfm.measure_assembly_undercut(tm, pm)
        self.assertAlmostEqual(uc_pcb["axisUndercutsMm"]["+Z"], 2.1, delta=0.15)
        rep_pcb = dfm.audit_dfm(
            [dfm.AuditPart("tray", "Tray", "sla", "RESIN 8001", tm, tray), dfm.AuditPart("pcb", "PCB", "buy", "FR4", pm, pcb)],
            profile_name="sla_generic",
        )
        self.assertEqual(rep_pcb["status"], "fail")
        self.assertIn("brittle_snap_undercut", [f["code"] for f in rep_pcb["findings"]])

        # Unknown/empty material on captive sphere -> NEVER "pass", MUST be "notEvaluated"!
        outer = cq.Workplane("XY").sphere(20).cut(cq.Workplane("XY").sphere(15)).val()
        ball = cq.Workplane("XY").sphere(14).val()
        om, bm = _tess(outer), _tess(ball)
        for unk_mat in ("Formlabs Clear V4", "Acrylic", ""):
            rep_unk = dfm.audit_dfm(
                [dfm.AuditPart("shell", "Shell", "sla", unk_mat, om, outer), dfm.AuditPart("ball", "Ball", "buy", "", bm, ball)],
                profile_name="sla_generic",
            )
            self.assertEqual(rep_unk["status"], "notEvaluated", unk_mat)
            self.assertIn("brittle_snap_not_evaluated", [f["code"] for f in rep_unk["findings"]])

    def test_10_dfm_hygiene_bad_profiles_empty_mismatch_open_mesh(self):
        """P2 DFM hygiene: reject bad JSON profiles, empty/buy-only -> notEvaluated, material mismatch, open mesh."""
        with tempfile.TemporaryDirectory(prefix="t3_dfm_hygiene_") as tmp:
            f = Path(tmp) / "prof.json"
            for body in (
                '{"id":"x","label":"x","process":"sla","default_material":"RESIN 8001","tolerance_mm":0.1,"min_wall_mm":NaN,"min_tunnel_mm":1,"min_clearance_mm":0.1}',
                '{"id":"x","label":"x","process":"sla","default_material":"UnobtainResin","tolerance_mm":0.1,"min_wall_mm":1,"min_tunnel_mm":1,"min_clearance_mm":0.1}',
                '{"id":"x","label":"x","process":"buy","default_material":"PLA","tolerance_mm":0.1,"min_wall_mm":1,"min_tunnel_mm":1,"min_clearance_mm":0.1}',
                '{"id":"x","label":"x","process":"sla","default_material":"RESIN 8001","tolerance_mm":0.1,"min_wall_mm":-1,"min_tunnel_mm":1,"min_clearance_mm":0.1}',
                '{"id":"x","label":"x","process":"sla","default_material":"RESIN 8001","tolerance_mm":0.1,"min_wall_mm":1,"min_tunnel_mm":1,"min_clearance_mm":0.1,"check_brittle_snap":"false"}',
                "[]",
                "{",
            ):
                f.write_text(body, encoding="utf-8")
                with self.assertRaises(ValueError, msg=body):
                    dfm.resolve_profile(str(f))

        cube = cq.Workplane("XY").box(20, 20, 20).val()
        cm = _tess(cube)
        self.assertEqual(dfm.audit_dfm([], profile_name="sla_generic")["status"], "notEvaluated")
        self.assertEqual(dfm.audit_dfm([dfm.AuditPart("b", "b", "buy", "", cm, cube)], profile_name="sla_generic")["status"], "notEvaluated")

        # Material mismatch warnings on strict service/material profiles
        rep_pla = dfm.audit_dfm([dfm.AuditPart("c", "c", "sla", "PLA", cm, cube)], profile_name="jlc3dp_8001_clear")
        self.assertIn("material_profile_mismatch", [x["code"] for x in rep_pla["findings"]])
        rep_stl = dfm.audit_dfm([dfm.AuditPart("c", "c", "cnc", "Steel", cm, cube)], profile_name="cnc_al6061")
        self.assertIn("material_profile_mismatch", [x["code"] for x in rep_stl["findings"]])

        # Unspecified material must NOT fabricate "ALUMINUM" in orderManifest!
        rep_unspec = dfm.audit_dfm([dfm.AuditPart("c", "c", "cnc", "", cm, cube)], profile_name="cnc_al6061")
        self.assertEqual(rep_unspec["orderManifest"][0]["material"], "unspecified")
        self.assertIsNone(rep_unspec["orderManifest"][0]["estimatedMassG"])

        # Open mesh refused
        op = trimesh.creation.box([10, 10, 10])
        op.update_faces(np.arange(len(op.faces)) > 1)
        with self.assertRaisesRegex(ValueError, "watertight"):
            dfm.audit_dfm([dfm.AuditPart("o", "o", "sla", "RESIN 8001", op)], profile_name="sla_generic")

    def test_11_stress_strength_large_strain_no_yield_load_and_large_deflection(self):
        """P0-1 + P2 FEA: strength(young=) enforces large-strain B1 gate; no yieldLoadKg on notEvaluated/TPU; large_deflection."""
        from open3dbuilds import pipeline, t3_preview

        # Direct strength() gate with young=
        judged = stress.strength("TPU", 2.5, 2.0, young=26.0)
        self.assertEqual(judged["verdict"], "notEvaluated")
        self.assertIsNone(judged["safetyFactor"])
        self.assertEqual(judged["strainRegime"], "large_strain_nonlinear")
        self.assertGreater(judged["peakStrainPct"], 5.0)

        with tempfile.TemporaryDirectory(prefix="t3_tpu_p01_") as tmp:
            # 1) Large-strain TPU strap -> Engine & Studio both report notEvaluated with yieldLoadKg=None & yieldText=""
            p1 = Path(tmp) / "p1"
            p1.mkdir()
            (p1 / "design.py").write_text(
                "import cadquery as cq\n"
                "def build(d):\n"
                "    d.title = 'strap'\n"
                "    d.part('strap', cq.Workplane('XY').box(60, 10, 2, centered=(False, True, False)), material='TPU')\n"
                "    d.stress('strap', fixed='-x', loaded='+x', force=(40, 0, 0), size=3)\n"
                "    d.step('x', 'strap')\n",
                encoding="utf-8",
            )
            s1 = pipeline.build(p1)["studies"][0]
            q1 = t3_preview._collect_scene_data(p1)["studies"][0]
            for view in (s1, q1):
                self.assertEqual(view["verdict"], "notEvaluated")
                self.assertIsNone(view["safetyFactor"])
                self.assertIsNone(view["yieldLoadKg"])
                self.assertEqual(view.get("yieldText", ""), "")

            # 2) Slender TPU cantilever bending -> large_deflection warning emitted
            p2 = Path(tmp) / "p2"
            p2.mkdir()
            (p2 / "design.py").write_text(
                "import cadquery as cq\n"
                "def build(d):\n"
                "    d.title = 'bend'\n"
                "    d.part('strap', cq.Workplane('XY').box(100, 10, 2, centered=(False, True, False)), material='TPU')\n"
                "    d.stress('strap', fixed='-x', loaded='+x', force=(0, 0, -0.05), size=3)\n"
                "    d.step('x', 'strap')\n",
                encoding="utf-8",
            )
            s2 = pipeline.build(p2)["studies"][0]
            self.assertIn("large_deflection", [w["code"] for w in s2["warnings"]])

    def test_12_promote_preserves_assembly_pose_thin_part_and_quoted_material(self):
        """P1-8: promote --from v001 exports assembly-coord STL, centers scaffold, handles 0.8 mm & quoted materials."""
        from open3dbuilds import pipeline

        with tempfile.TemporaryDirectory(prefix="t3_promote_p18_") as tmp:
            p1 = Path(tmp) / "offset_rot"
            p1.mkdir()
            (p1 / "design.py").write_text(
                "import cadquery as cq\n"
                "def build(d):\n"
                "    d.title = 'off'\n"
                "    d.part('body', cq.Workplane('XY').box(40, 30, 20).translate((100, 0, 0)), material='PETG', print_rot=(90, 0, 0))\n"
                "    d.step('x', 'body')\n",
                encoding="utf-8",
            )
            pipeline.build(p1)
            out = sculta_bridge.promote_to_cadquery(p1, source="v001", force=True)
            self.assertEqual(out["extractedBoundsMm"], [40.0, 30.0, 20.0])
            self.assertEqual(out["extractedCenterMm"], [100.0, 0.0, 0.0])
            pipeline.build(p1)
            fid = pipeline.verify(p1)["promotionFidelity"]
            self.assertLess(fid["p95SurfaceDevMm"], 0.05)
            self.assertLess(fid["volumeDeltaPct"], 0.5)

            p2 = Path(tmp) / "thin_quoted"
            p2.mkdir()
            (p2 / "design.py").write_text(
                "import cadquery as cq\n"
                "def build(d):\n"
                "    d.title = 'thin'\n"
                "    d.part('sheet', cq.Workplane('XY').box(40, 30, 0.8), material='PETG \"CF\"')\n"
                "    d.step('x', 'sheet')\n",
                encoding="utf-8",
            )
            pipeline.build(p2)
            sculta_bridge.promote_to_cadquery(p2, source="v001", force=True)
            rep2 = pipeline.build(p2)
            self.assertEqual(rep2["version"], "v002")


if __name__ == "__main__":
    unittest.main(verbosity=2)
