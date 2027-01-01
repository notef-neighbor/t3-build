"""Tests for `t3build render` (Blender Cycles primary, honest Sculta fallback, single materials.py table, doctor)."""

from __future__ import annotations

import os
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

from open3dbuilds import doctor, materials, pipeline, render, sculta_bridge  # noqa: E402

PNG_MAGIC = b"\x89PNG\r\n\x1a\n"


def _make_bumper_project_with_ref_and_keepout(root: Path) -> Path:
    """Create & build a real project with 2 physical parts, 1 locked STEP ref, and 1 keepout cone."""
    import cadquery as cq

    ref_step = root / "frozen_core.step"
    core = cq.Workplane("XY").box(24, 24, 10).edges("|Z").fillet(4.0).translate((0, 0, 5))
    cq.exporters.export(core, str(ref_step))

    proj = root / "wearable_proj"
    proj.mkdir()
    (proj / "design.py").write_text(
        f"""import cadquery as cq

def build(d):
    d.title = "Render Ref+Keepout Test"
    d.ref_part("core_ref", {str(ref_step)!r}, locked=True, color="#272c36", material="al_6061")
    shell = (
        cq.Workplane("XY").box(30, 30, 10).edges("|Z").fillet(5.5)
        .cut(cq.Workplane("XY").box(24.6, 24.6, 12).edges("|Z").fillet(4.2))
        .translate((0, 0, 5))
    )
    d.part("bumper", shell, color="#eef7ff", material="jlc_8001_clear", process="print", explode=(0, 0, 18))
    btn = cq.Workplane("XY").box(3.0, 8.0, 5.0).translate((17.0, 0, 5))
    d.part("button", btn, color="#2563eb", material="jlc_tpu95a_matte", process="print", explode=(14, 0, 0))
    d.keepout_cone("cam_fov", origin=(0, 0, 12), axis=(0, 0, 1), fov_deg=90, range_mm=20)
""",
        encoding="utf-8",
    )
    pipeline.build(proj)
    return proj


class RenderUnitTests(unittest.TestCase):
    def test_optical_materials_single_table(self):
        clear = materials.find("jlc_8001_clear")
        self.assertIsNotNone(clear)
        self.assertEqual(clear.name, "RESIN 8001")
        self.assertAlmostEqual(clear.ior, 1.50)
        self.assertGreater(clear.transmission, 0.9)
        self.assertGreater(clear.clearcoat, 0.8)
        self.assertIsNotNone(clear.absorption)
        self.assertEqual(clear.finish, "glossy")

        tpu = materials.find("jlc_tpu95a_matte")
        self.assertEqual(tpu.name, "TPU")
        self.assertEqual(tpu.finish, "matte_grain")
        self.assertEqual(tpu.transmission, 0.0)

        frosted = materials.find("jlc_tpu_translucent")
        self.assertEqual(frosted.name, "TPU TRANSLUCENT")
        self.assertEqual(frosted.finish, "frosted")
        self.assertGreater(frosted.transmission, 0.5)

        pa12 = materials.find("jlc_pa12_sls")
        self.assertEqual(pa12.name, "PA12")
        self.assertEqual(pa12.finish, "sintered")

        al = materials.find("al_6061")
        self.assertEqual(al.name, "ALUMINUM")
        self.assertGreater(al.metallic, 0.85)
        self.assertEqual(al.finish, "anodized")

        # B1 honesty invariant: generic Resin has no yield strength
        generic_resin = materials.find("Resin")
        self.assertIsNotNone(generic_resin)
        self.assertIsNone(generic_resin.yield_mpa)

    def test_no_second_table_and_zero_host_bpy(self):
        src = (SCRIPTS / "open3dbuilds" / "render.py").read_text(encoding="utf-8")
        # Host code outside embedded _CYCLES_STAGE must not import bpy or define CLI parsers
        host_src = src.split("_CYCLES_STAGE = r'''")[0] + src.split("'''\n\n\n# Scene predicates")[1]
        self.assertNotRegex(host_src, r"\bimport\s+bpy\b|\bfrom\s+bpy\b")
        self.assertNotRegex(src, r"\badd_argument\(|\bArgumentParser\(|\binputSchema\b")
        self.assertNotRegex(src, r"\bTYPICAL_DENSITY\b|\bYIELD_MPA\b")

    def test_install_recommendations_per_os(self):
        mac = render.install_recommendation("Darwin")
        self.assertIn("brew install --cask blender", mac["command"])
        win = render.install_recommendation("Windows")
        self.assertIn("winget install", win["command"])
        lin = render.install_recommendation("Linux")
        self.assertIn("blender", lin["command"])

        b_mac = render.bob_install_recommendation("Darwin")
        self.assertIn("install.sh", b_mac["command"])
        b_win = render.bob_install_recommendation("Windows")
        self.assertIn("install.ps1", b_win["command"])
        b_lin = render.bob_install_recommendation("Linux")
        self.assertIn("install.sh", b_lin["command"])

    def test_parse_material_overrides(self):
        single, variants = render._parse_material_overrides(["bumper=jlc_8001_clear", "button=jlc_tpu95a_matte:#2563eb"])
        self.assertEqual(single, {"bumper": ("jlc_8001_clear", None), "button": ("jlc_tpu95a_matte", "#2563eb")})
        self.assertEqual(variants, [])

        single2, variants2 = render._parse_material_overrides(
            ["bumper=jlc_8001_clear,jlc_tpu_translucent:#dbeafe,jlc_tpu95a_matte:#1e293b"]
        )
        self.assertEqual(len(variants2), 3)
        self.assertEqual(variants2[1]["bumper"], ("jlc_tpu_translucent", "#dbeafe"))

        with self.assertRaises(ValueError):
            render._parse_material_overrides(["bad_format"])
        with self.assertRaises(ValueError):
            render._parse_material_overrides(["bumper=jlc_8001_clear:nothex"])

    def test_locked_ref_default_inherits_known_material_optical_properties(self):
        # d.ref_part defaults metallic=0.08, roughness=0.48; known material Aluminum must win
        spec = render._resolve_optical({
            "id": "core_ref", "process": "reference", "locked": True,
            "material": "Aluminum 6061", "color": "#272c36", "metallic": 0.08, "roughness": 0.48,
        })
        self.assertEqual(spec["material_canonical"], "ALUMINUM")
        self.assertAlmostEqual(spec["metallic"], 0.92)
        self.assertAlmostEqual(spec["roughness"], 0.28)
        # Explicit non-default metallic/roughness on a locked ref stays respected
        custom = render._resolve_optical({
            "id": "core_ref", "process": "reference", "locked": True,
            "material": "Aluminum 6061", "color": "#272c36", "metallic": 0.5, "roughness": 0.12,
        })
        self.assertAlmostEqual(custom["metallic"], 0.5)
        self.assertAlmostEqual(custom["roughness"], 0.12)
        # Unknown part material is honestly marked assumed rather than falsely labeled PLA
        unk = render._resolve_optical({"id": "x", "material": "Unobtainium", "color": "#111111"})
        self.assertIsNone(unk["material_canonical"])
        self.assertTrue(unk["material_assumed"])

    def test_status_and_doctor_without_raytracers(self):
        with mock.patch.object(render, "find_bob", return_value=None), \
             mock.patch.object(render, "find_blender", return_value=None):
            st = render.status()
            self.assertFalse(st["bob"]["available"])
            self.assertFalse(st["blender"]["available"])
            self.assertIn("installRecommendation", st)
            self.assertIn("blenderRecommendation", st)
            if sculta_bridge.find_sculta():
                self.assertTrue(st["ok"])
                self.assertEqual(st["primaryBackend"], "sculta")

            doc = doctor.doctor(offline=True)
            self.assertIn("render", doc["checks"])
            self.assertIsNone(doc["checks"]["render"]["bob"])
            self.assertIsNone(doc["checks"]["render"]["blender"])
            self.assertIn("installRecommendation", doc["checks"]["render"])
            if sculta_bridge.find_sculta():
                self.assertTrue(doc["checks"]["render"]["ok"])
                self.assertEqual(doc["checks"]["render"]["primaryBackend"], "sculta")
                self.assertIn(st["installRecommendation"]["command"], doc["installHint"])

        with mock.patch.object(render, "find_bob", return_value="/usr/local/bin/bob"), \
             mock.patch.object(render, "bob_version", return_value="2.0"), \
             mock.patch.object(render, "find_blender", return_value=None):
            st_bob = render.status()
            self.assertTrue(st_bob["ok"])
            self.assertEqual(st_bob["primaryBackend"], "bob")
            self.assertTrue(st_bob["bob"]["available"])
            self.assertNotIn("installRecommendation", st_bob)


class RenderIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._tmp = tempfile.TemporaryDirectory(prefix="t3build_render_")
        cls.root = Path(cls._tmp.name).resolve()
        cls.project = _make_bumper_project_with_ref_and_keepout(cls.root)

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def test_invalid_arguments_rejected(self):
        with self.assertRaises(ValueError):
            render.render(self.project, shot="invalid")
        with self.assertRaises(ValueError):
            render.render(self.project, backend="invalid")
        with self.assertRaises(ValueError):
            render.render(self.project, background="invalid")
        with self.assertRaisesRegex(ValueError, "Unknown --focus part"):
            render.render(self.project, focus="no_such_part")
        with self.assertRaisesRegex(ValueError, "Unknown part"):
            render.render(self.project, materials=["no_such_part=PETG"])
        with self.assertRaisesRegex(ValueError, "Unknown material"):
            render.render(self.project, materials=["bumper=Unobtainium"])

    @unittest.skipIf(os.name == "nt", "needs POSIX sh")
    def test_fake_blender_exit_zero_and_stale_png_rejected(self):
        fake = self.root / "fake_blender.sh"
        fake.write_text('#!/bin/sh\nif [ "$1" = "--version" ]; then echo "Blender 4.2.0"; exit 0; fi\n'
                        'echo "Traceback (most recent call last): RuntimeError" >&2\nexit 0\n', encoding="utf-8")
        fake.chmod(0o755)
        stale = self.root / "stale_iso.png"
        stale.write_bytes(b"\x89PNG old stale picture")
        with mock.patch.object(render, "find_bob", return_value=None), \
             mock.patch.object(render, "find_blender", return_value=str(fake)):
            with self.assertRaisesRegex(ValueError, "Blender Cycles render failed"):
                render.render(self.project, shot="iso", out=stale)
        # Stale PNG must never be silently overwritten or accepted as ok:true
        self.assertEqual(stale.read_bytes(), b"\x89PNG old stale picture")

    @unittest.skipIf(os.name == "nt", "needs POSIX sh")
    def test_fake_bob_failure_and_stale_png_rejected(self):
        fake = self.root / "fake_bob.sh"
        fake.write_text('#!/bin/sh\necho "error: boom" >&2\nexit 1\n', encoding="utf-8")
        fake.chmod(0o755)
        stale = self.root / "stale_bob.png"
        stale.write_bytes(b"\x89PNG old bob picture")
        with mock.patch.object(render, "find_bob", return_value=str(fake)):
            with self.assertRaisesRegex(ValueError, "Bob render failed"):
                render.render(self.project, backend="bob", shot="iso", out=stale)
        self.assertEqual(stale.read_bytes(), b"\x89PNG old bob picture")

    def test_bob_and_blender_timeouts_raise_value_error(self):
        with mock.patch.object(render, "find_blender", return_value="/usr/local/bin/blender"), \
             mock.patch.object(render.subprocess, "run", side_effect=subprocess.TimeoutExpired("blender", 300)):
            with self.assertRaisesRegex(ValueError, "timed out"):
                render.render(self.project, backend="blender", out=self.root / "timeout.png")
        with mock.patch.object(render, "find_bob", return_value="/usr/local/bin/bob"), \
             mock.patch.object(render.subprocess, "run", side_effect=subprocess.TimeoutExpired("bob", 300)):
            with self.assertRaisesRegex(ValueError, "timed out"):
                render.render(self.project, backend="bob", out=self.root / "timeout_bob.png")

    def test_explicit_backends_fail_honestly_when_missing(self):
        with mock.patch.object(render, "find_blender", return_value=None):
            with self.assertRaisesRegex(ValueError, re.escape(render.install_recommendation()["command"])):
                render.render(self.project, backend="blender")
        with mock.patch.object(render, "find_bob", return_value=None):
            with self.assertRaisesRegex(ValueError, re.escape(render.bob_install_recommendation()["command"])):
                render.render(self.project, backend="bob")

    @unittest.skipUnless(sculta_bridge.find_sculta(), "Sculta not installed")
    def test_sculta_auto_fallback_includes_locked_ref_and_excludes_keepout(self):
        out_png = self.root / "fallback_auto.png"
        with mock.patch.object(render, "find_bob", return_value=None), \
             mock.patch.object(render, "find_blender", return_value=None):
            res = render.render(self.project, shot="iso", backend="auto", width=256, height=256, out=out_png)
        self.assertTrue(res["ok"])
        self.assertEqual(res["backend"], "sculta")
        self.assertEqual(res["fallbackReason"], "raytracer_not_found")
        self.assertEqual(res["partsRendered"], 3)  # bumper + button + locked core_ref (cam_fov keepout excluded)
        self.assertTrue(res["limitations"])
        self.assertIn("command", res["installRecommendation"])
        self.assertTrue(out_png.is_file())
        self.assertTrue(out_png.read_bytes().startswith(PNG_MAGIC))

    @unittest.skipUnless(sculta_bridge.find_sculta(), "Sculta not installed")
    def test_fast_and_explicit_sculta_flags(self):
        out_fast = self.root / "fast.png"
        res_fast = render.render(self.project, shot="front", fast=True, width=256, height=256, out=out_fast)
        self.assertEqual(res_fast["backend"], "sculta")
        self.assertEqual(res_fast["fallbackReason"], "requested_fast")
        self.assertTrue(out_fast.read_bytes().startswith(PNG_MAGIC))

        out_sc = self.root / "sculta_explicit.png"
        res_sc = render.render(self.project, shot="rear", backend="sculta", width=256, height=256, out=out_sc)
        self.assertEqual(res_sc["backend"], "sculta")
        self.assertEqual(res_sc["fallbackReason"], "requested_sculta")
        self.assertEqual(res_sc["scultaView"], "back")
        self.assertEqual(res_sc["ignored"], [])
        self.assertTrue(out_sc.read_bytes().startswith(PNG_MAGIC))

    @unittest.skipUnless(sculta_bridge.find_sculta(), "Sculta not installed")
    def test_sculta_fallback_reports_ignored_flags_honestly(self):
        out_ign = self.root / "sculta_ignored.png"
        res = render.render(
            self.project, shot="exploded", backend="sculta", focus="bumper",
            transparent=True, background="dark", width=256, height=256,
            materials=["bumper=jlc_8001_clear,jlc_tpu95a_matte:#2563eb"], out=out_ign,
        )
        self.assertTrue(res["ok"])
        joined = " | ".join(res["ignored"])
        for needle in ("exploded", "--focus bumper", "lineup variants", "--transparent", "--background dark"):
            self.assertIn(needle, joined)
        self.assertTrue(any("Ignored in Sculta fallback" in line for line in res["limitations"]))
        self.assertTrue(out_ign.read_bytes().startswith(PNG_MAGIC))

    @unittest.skipUnless(render.find_bob(), "Bob not installed")
    def test_live_bob_iso_exploded_lineup_and_transparent(self):
        out_iso = self.root / "bob_iso.png"
        res = render.render(self.project, shot="iso", backend="auto", width=320, height=240, samples=16, out=out_iso)
        self.assertTrue(res["ok"])
        self.assertEqual(res["backend"], "bob")
        self.assertIsNotNone(res["bobVersion"])
        self.assertIn(res["bobBackend"], ("metal", "cpu", "cuda", "gpu"))
        self.assertEqual(res["partsRendered"], 3)
        self.assertEqual(res["materialsUsed"]["bumper"], "RESIN 8001")
        self.assertEqual(res["materialsUsed"]["button"], "TPU")
        self.assertEqual(res["materialsUsed"]["core_ref"], "ALUMINUM")
        self.assertNotIn("cam_fov", res["materialsUsed"])
        self.assertTrue(out_iso.read_bytes().startswith(PNG_MAGIC))

        out_exp = self.root / "bob_exploded.png"
        res_e = render.render(self.project, shot="exploded", backend="bob", width=320, height=240, samples=12, out=out_exp)
        self.assertTrue(res_e["ok"])
        self.assertEqual(res_e["partsRendered"], 3)
        self.assertTrue(out_exp.read_bytes().startswith(PNG_MAGIC))

        out_lineup = self.root / "bob_lineup.png"
        res_l = render.render(
            self.project, shot="lineup", backend="bob", width=400, height=240, samples=12,
            materials=["bumper=jlc_8001_clear,jlc_tpu95a_matte:#2563eb"], out=out_lineup,
        )
        self.assertTrue(res_l["ok"])
        self.assertEqual(res_l["partsRendered"], 6)
        self.assertTrue(out_lineup.read_bytes().startswith(PNG_MAGIC))

        out_trans = self.root / "bob_trans.png"
        res_t = render.render(
            self.project, shot="closeup", backend="bob", focus="button", transparent=True,
            width=240, height=180, samples=12, out=out_trans,
        )
        self.assertTrue(res_t["ok"])
        self.assertTrue(out_trans.read_bytes().startswith(PNG_MAGIC))

    @unittest.skipUnless(render.find_blender(), "Blender not installed")
    def test_live_blender_cycles_iso_and_lineup(self):
        out_iso = self.root / "cycles_iso.png"
        res = render.render(self.project, shot="iso", backend="blender", width=320, height=240, samples=16, out=out_iso)
        self.assertTrue(res["ok"])
        self.assertEqual(res["backend"], "blender")
        self.assertIsNotNone(res["blenderVersion"])
        self.assertIn(res["cyclesBackend"], ("METAL", "OPTIX", "CUDA", "HIP", "ONEAPI", "CPU"))
        self.assertEqual(res["partsRendered"], 3)  # locked ref rendered, keepout excluded
        self.assertEqual(res["materialsUsed"]["bumper"], "RESIN 8001")
        self.assertEqual(res["materialsUsed"]["button"], "TPU")
        self.assertEqual(res["materialsUsed"]["core_ref"], "ALUMINUM")
        self.assertNotIn("cam_fov", res["materialsUsed"])
        self.assertTrue(out_iso.is_file())
        self.assertTrue(out_iso.read_bytes().startswith(PNG_MAGIC))

        out_lineup = self.root / "cycles_lineup.png"
        res_l = render.render(
            self.project,
            shot="lineup",
            backend="blender",
            width=400,
            height=240,
            samples=12,
            materials=["bumper=jlc_8001_clear,jlc_tpu95a_matte:#2563eb"],
            out=out_lineup,
        )
        self.assertTrue(res_l["ok"])
        self.assertEqual(res_l["partsRendered"], 6)  # 3 parts x 2 variants
        self.assertTrue(out_lineup.read_bytes().startswith(PNG_MAGIC))


if __name__ == "__main__":
    unittest.main()
