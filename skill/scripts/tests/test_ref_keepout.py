"""Wave 2 Track B verification suite: locked external references (`d.ref_part`) & unified keepouts.

Covers:
- `Design.ref_part(..., locked=True)` read-only STEP import, SHA-256 pinning, sketch lock guard,
  multi-solid STEP support, and `0.0 mm³` vs clashing interference (skipping ref×ref seams).
- Unified `geometry.evaluate_keepouts()` across optical FOV cone (`offset_tol=0.35 mm` + exact
  analytical solid-angle vignetting %), Ø16 finger touch-edge sweep, and USB-C plug envelope.
- Independent `scene.npz` round-trip re-evaluation via `Scene.read()` (zero `rtree`, zero `design.py`).
- `recorder.py` live `step` clash detection against locked refs and keepouts.
- `section.py` automatic inclusion & dashed SVG styling for keepouts and locked refs (while still
  excluding plain legacy `process="reference"` parts by default), plus `include_keepouts=False`.
- `t3_preview.py` Studio payload (`locked`, `sourceSha256`, `keepout`, `keepoutChecks`, `violated`).
- `look.py` headless rendering & framing with locked refs and long FOV cones.
"""

from __future__ import annotations

import hashlib
import math
import sys
import tempfile
import unittest
from pathlib import Path

import cadquery as cq

SCRIPTS = Path(__file__).resolve().parents[1]
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from open3dbuilds import geometry, look, scene, section, t3_preview  # noqa: E402
from open3dbuilds.design import Design  # noqa: E402
from open3dbuilds.live import Live  # noqa: E402
from open3dbuilds.recorder import Recorder  # noqa: E402


def _make_frozen_body_steps(ref_dir: Path) -> tuple[Path, Path]:
    """Create realistic frozen Front.step & Back.step (68×68×29 mm body with 0.02 mm ref×ref seam)."""
    ref_dir.mkdir(parents=True, exist_ok=True)
    front = cq.Workplane("XY").rect(68.0, 68.0).extrude(14.5).edges("|Z").fillet(12.0).val()
    back = (
        cq.Workplane("XY")
        .workplane(offset=14.48)
        .rect(68.0, 68.0)
        .extrude(14.52)
        .edges("|Z")
        .fillet(12.0)
        .val()
    )
    front_path = ref_dir / "Front.step"
    back_path = ref_dir / "Back.step"
    front.exportStep(str(front_path))
    back.exportStep(str(back_path))
    return front_path, back_path


def _make_bumper(
    *,
    clearance: float = 0.25,
    wall: float = 2.6,
    z_front: float = 1.5,
    z_rear: float = 29.5,
    cam_cutout_r: float = 4.8,
    usbc_cut_w: float = 14.5,
    usbc_cut_h: float = 9.0,
) -> cq.Shape:
    inner_xy = 68.0 + 2.0 * clearance
    outer_xy = inner_xy + 2.0 * wall
    r_in = 12.0 + clearance
    r_out = r_in + wall

    outer = (
        cq.Workplane("XY")
        .workplane(offset=z_front)
        .rect(outer_xy, outer_xy)
        .extrude(z_rear - z_front)
        .edges("|Z")
        .fillet(r_out)
    )
    inner = (
        cq.Workplane("XY")
        .workplane(offset=z_front - 0.1)
        .rect(inner_xy, inner_xy)
        .extrude(max(0.1, 29.0 + clearance - z_front) + 0.1)
        .edges("|Z")
        .fillet(r_in)
    )
    bumper = outer.cut(inner)
    cam_hole = (
        cq.Workplane("XY")
        .workplane(offset=27.0)
        .center(0.0, 21.75)
        .circle(cam_cutout_r)
        .extrude(z_rear - 27.0 + 2.0)
    )
    bumper = bumper.cut(cam_hole)
    # Workplane("XZ") normal points along -Y
    usbc_cut = (
        cq.Workplane("XZ")
        .workplane(offset=inner_xy / 2.0 - 1.0)
        .center(0.0, 14.5)
        .rect(usbc_cut_w, usbc_cut_h)
        .extrude(wall + 4.0)
    )
    return bumper.cut(usbc_cut).val()


class RefPartAndKeepoutTests(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory(prefix="o3d_ref_keepout_")
        self.addCleanup(self._tmp.cleanup)
        self.root = Path(self._tmp.name).resolve()
        self.ref_dir = self.root / "wearable-body-v1" / "mechanical"
        self.front_step, self.back_step = _make_frozen_body_steps(self.ref_dir)
        self.project = self.root / "bumper-addon"
        self.project.mkdir()

    def _build_design(
        self,
        *,
        clearance: float = 0.25,
        z_front: float = 1.5,
        cam_cutout_r: float = 4.8,
        usbc_cut_w: float = 14.5,
        usbc_cut_h: float = 9.0,
        include_plain_ref: bool = False,
        source_root: Path | None = None,
        recorder=None,
    ) -> Design:
        d = Design(
            self.project,
            {},
            recorder=recorder,
            source_root=source_root or self.project,
        )
        d.title, d.lang = "Wearable Bumper", "en"
        d.ref_part("body_front", "../wearable-body-v1/mechanical/Front.step", locked=True, color="#cbd5e1")
        d.ref_part("body_back", "../wearable-body-v1/mechanical/Back.step", locked=True, color="#94a3b8")
        d.part(
            "bumper",
            _make_bumper(
                clearance=clearance,
                z_front=z_front,
                cam_cutout_r=cam_cutout_r,
                usbc_cut_w=usbc_cut_w,
                usbc_cut_h=usbc_cut_h,
            ),
            label="TPU 95A Bumper",
            color="#2563eb",
            material="TPU",
        )
        if include_plain_ref:
            d.part(
                "plain_ctx",
                cq.Workplane("XY").workplane(offset=-25.0).box(10, 10, 4),
                label="Plain Context",
                color="#64748b",
                process="reference",
            )
        d.keepout_cone(
            "cam_ov5640",
            origin=(0.0, 21.75, 27.5),
            axis=(0.0, 0.0, 1.0),
            fov_deg=120.0,
            range_mm=25.0,
            offset_tol=0.35,
            label="OV5640 120° FOV",
        )
        d.keepout_sweep(
            "touch_swipe",
            plane_z=0.0,
            normal=(0.0, 0.0, -1.0),
            radius=24.0,
            finger_d=16.0,
            overtravel=10.5,
            clearance_min=0.5,
            label="Touch Swipe Ø16",
        )
        d.keepout_plug(
            "usbc_plug",
            at=(0.0, -34.0, 14.5),
            axis=(0.0, -1.0, 0.0),
            size=(12.5, 7.0, 20.0),
            offset_tol=0.3,
            clearance_min=0.2,
            label="USB-C Plug",
        )
        return d

    def test_locked_ref_import_sha256_pin_sketch_guard_and_interference(self):
        expected_sha = hashlib.sha256(self.front_step.read_bytes()).hexdigest()

        # Wrong SHA-256 pin fails immediately
        d_bad = Design(self.project, {})
        with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
            d_bad.ref_part("body_front", "../wearable-body-v1/mechanical/Front.step", locked=True, sha256="0" * 64)

        # Snapshot root != source_root resolves relative external STEP cleanly
        snap = self.project / "snapshot_dir"
        snap.mkdir()
        d = Design(snap, {}, source_root=self.project)
        d.ref_part(
            "body_front",
            "../wearable-body-v1/mechanical/Front.step",
            locked=True,
            sha256=expected_sha,
        )
        d.ref_part("body_back", "../wearable-body-v1/mechanical/Back.step", locked=True)
        d.part("bumper", _make_bumper(clearance=0.25), material="TPU")

        # Sketch on locked reference is refused
        with self.assertRaisesRegex(ValueError, "locked reference"):
            d.apply_sketch(
                {
                    "part": "body_front",
                    "plane": "XY",
                    "op": "cut",
                    "offset": 0.0,
                    "depth": 5.0,
                    "kind": "rect",
                    "points": [[-5, -5], [5, 5]],
                }
            )

        d.finish()
        geometry.prepare(d)
        meta = d.declared()["partMeta"]
        self.assertTrue(meta["body_front"]["locked"])
        self.assertEqual(meta["body_front"]["sourceSha256"], expected_sha)
        self.assertEqual(meta["body_front"]["sourceBytes"], self.front_step.stat().st_size)

        # Clean bumper vs 2 locked refs (with 0.02 mm ref×ref seam) -> 0.0 mm³ interference
        inter = geometry.inspect_motion(d)
        self.assertEqual(inter["maxOverlap"], 0.0)
        self.assertEqual(inter["checkedRefs"], 2)

        # Clashing bumper vs frozen body_front raises Interference
        d_clash = self._build_design(clearance=-0.6)
        d_clash.finish()
        geometry.prepare(d_clash)
        with self.assertRaises(geometry.Interference) as ctx:
            geometry.inspect_motion(d_clash)
        self.assertGreater(ctx.exception.volume, 100.0)

    def test_multi_solid_external_step_reference(self):
        comp = cq.Compound.makeCompound(
            [
                cq.Workplane("XY").box(10, 10, 4).val(),
                cq.Workplane("XY").center(20, 0).box(6, 6, 4).val(),
            ]
        )
        multi_step = self.ref_dir / "Module.step"
        comp.exportStep(str(multi_step))

        d = Design(self.project, {})
        d.ref_part("mod", "../wearable-body-v1/mechanical/Module.step", locked=True)
        d.part("case", cq.Workplane("XY").workplane(offset=10).box(30, 20, 4))
        d.finish()
        geometry.prepare(d)
        inter = geometry.inspect_motion(d)
        self.assertEqual(inter["maxOverlap"], 0.0)
        self.assertEqual(inter["checkedRefs"], 1)

    def test_unified_keepouts_pass_and_scene_npz_roundtrip(self):
        d = self._build_design()
        d.finish()
        geometry.prepare(d)
        results = {k["id"]: k for k in geometry.evaluate_keepouts(d.parts)}

        self.assertTrue(results["cam_ov5640"]["ok"])
        self.assertEqual(results["cam_ov5640"]["vignettingPct"], 0.0)
        self.assertAlmostEqual(results["cam_ov5640"]["minClearanceMm"], 0.4929, places=3)

        self.assertTrue(results["touch_swipe"]["ok"])
        self.assertEqual(results["touch_swipe"]["overlapMm3"], 0.0)
        self.assertAlmostEqual(results["touch_swipe"]["minClearanceMm"], 1.5, places=2)

        self.assertTrue(results["usbc_plug"]["ok"])
        self.assertEqual(results["usbc_plug"]["overlapMm3"], 0.0)
        self.assertAlmostEqual(results["usbc_plug"]["minClearanceMm"], 0.7, places=2)

        # Save scene.npz + report.json and re-evaluate keepouts from Body list alone (zero rtree, zero design.py!)
        out_dir = self.project / "scene_rt"
        out_dir.mkdir()
        scene.save(out_dir, [p.body for p in d.parts.values()])
        rep = {
            "schema": scene.SCHEMA,
            "parts": [p.info for p in d.parts.values()],
            **d.declared(),
        }
        import json

        (out_dir / "report.json").write_text(json.dumps(rep), encoding="utf-8")
        reloaded = scene.Scene.read(out_dir)
        rt_results = {k["id"]: k for k in geometry.evaluate_keepouts(reloaded.bodies)}
        for kid in ("cam_ov5640", "touch_swipe", "usbc_plug"):
            self.assertTrue(rt_results[kid]["ok"], rt_results[kid])
            self.assertEqual(rt_results[kid]["overlapMm3"], 0.0)
            self.assertIsNotNone(rt_results[kid]["minClearanceMm"])

    def test_camera_fov_marginal_offset_tol_and_analytical_vignetting(self):
        # Marginal cutout R=3.60 mm: clear at nominal (3.464 mm), blocked at worst-case offset_tol=0.35 mm (3.814 mm)
        d_marg = Design(self.project, {})
        d_marg.part("bumper", _make_bumper(cam_cutout_r=3.60))
        d_marg.keepout_cone(
            "cam_ov5640",
            origin=(0.0, 21.75, 27.5),
            axis=(0.0, 0.0, 1.0),
            fov_deg=120.0,
            range_mm=25.0,
            offset_tol=0.35,
        )
        d_marg.finish()
        geometry.prepare(d_marg)
        ko = geometry.evaluate_keepouts(d_marg.parts)[0]
        self.assertFalse(ko["ok"])
        self.assertGreater(ko["overlapMm3"], 0.0)
        self.assertEqual(ko["nominalVignettingPct"], 0.0)
        self.assertGreater(ko["vignettingPct"], 0.5)

        # Analytical concentric aperture stop check (R=1.8 mm at far edge z=29.5 -> dz=2.0 mm)
        d_blk = Design(self.project, {})
        baffle = (
            cq.Workplane("XY")
            .workplane(offset=29.0)
            .center(0.0, 21.75)
            .rect(20.0, 20.0)
            .extrude(0.5)
            .faces(">Z")
            .workplane()
            .circle(1.8)
            .cutThruAll()
            .val()
        )
        d_blk.part("baffle", baffle)
        d_blk.keepout_cone(
            "cam_ov5640",
            origin=(0.0, 21.75, 27.5),
            axis=(0.0, 0.0, 1.0),
            fov_deg=120.0,
            range_mm=25.0,
            offset_tol=0.35,
        )
        d_blk.finish()
        geometry.prepare(d_blk)
        ko_blk = geometry.evaluate_keepouts(d_blk.parts)[0]
        theta_far = math.atan(1.8 / 2.0)
        analytical = 100.0 * (1.0 - (1.0 - math.cos(theta_far)) / (1.0 - math.cos(math.radians(60.0))))
        self.assertFalse(ko_blk["ok"])
        self.assertLess(abs(ko_blk["nominalVignettingPct"] - analytical), 0.3)
        self.assertGreaterEqual(ko_blk["vignettingPct"], ko_blk["nominalVignettingPct"])

    def test_finger_sweep_and_usbc_plug_failures(self):
        # Protruding front bezel (z_front = -1.0 mm) violates Ø16 finger sweep
        d_f = self._build_design(z_front=-1.0)
        d_f.finish()
        geometry.prepare(d_f)
        ko_f = {k["id"]: k for k in geometry.evaluate_keepouts(d_f.parts)}["touch_swipe"]
        self.assertFalse(ko_f["ok"])
        self.assertGreater(ko_f["overlapMm3"], 100.0)
        self.assertEqual(ko_f["minClearanceMm"], 0.0)

        # Undersized USB-C port cutout (10×5 mm) violates plug envelope
        d_u = self._build_design(usbc_cut_w=10.0, usbc_cut_h=5.0)
        d_u.finish()
        geometry.prepare(d_u)
        ko_u = {k["id"]: k for k in geometry.evaluate_keepouts(d_u.parts)}["usbc_plug"]
        self.assertFalse(ko_u["ok"])
        self.assertGreater(ko_u["overlapMm3"], 50.0)

    def test_recorder_live_clashes_for_locked_ref_and_keepout(self):
        live = Live(self.project)
        live.create()

        # 1. Clean design: 0 clashes, flags synced into recorder state
        rec_ok = Recorder(live)
        d_ok = self._build_design(recorder=rec_ok)
        d_ok.finish_preview()
        rec_ok.finish(complete=True)
        self.assertEqual(rec_ok.clashes(), [])
        self.assertTrue(rec_ok.now["body_front"]["look"].get("locked"))
        self.assertTrue(rec_ok.now["body_front"]["look"].get("checkInterference"))
        self.assertTrue(rec_ok.now["usbc_plug"]["look"].get("keepout"))

        # 2. Clashing bumper vs frozen body_front AND undersized USB-C vs keepout
        rec_bad = Recorder(live)
        d_bad = self._build_design(clearance=-0.6, usbc_cut_w=10.0, usbc_cut_h=5.0, recorder=rec_bad)
        d_bad.finish_preview()
        rec_bad.finish(complete=True)
        clashes = rec_bad.clashes()
        pairs = {(c["a"], c["b"]): c for c in clashes}
        self.assertTrue(
            ("bumper", "body_front") in pairs or ("body_front", "bumper") in pairs,
            f"Missing locked-ref clash in {clashes}",
        )
        usb_clash = pairs.get(("bumper", "usbc_plug")) or pairs.get(("usbc_plug", "bumper"))
        self.assertIsNotNone(usb_clash, f"Missing keepout clash in {clashes}")
        self.assertTrue(usb_clash.get("keepout"))

    def _write_project_design_py(self, *, usbc_cut_w: float = 14.5, include_plain_ref: bool = True):
        code = f"""
import cadquery as cq

def _make_bumper():
    clearance, wall, z_front, z_rear = 0.25, 2.6, 1.5, 29.5
    inner_xy = 68.0 + 2.0 * clearance
    outer_xy = inner_xy + 2.0 * wall
    r_in, r_out = 12.0 + clearance, 12.0 + clearance + wall
    outer = cq.Workplane("XY").workplane(offset=z_front).rect(outer_xy, outer_xy).extrude(z_rear - z_front).edges("|Z").fillet(r_out)
    inner = cq.Workplane("XY").workplane(offset=z_front - 0.1).rect(inner_xy, inner_xy).extrude(29.0 + clearance - z_front + 0.1).edges("|Z").fillet(r_in)
    b = outer.cut(inner)
    b = b.cut(cq.Workplane("XY").workplane(offset=27.0).center(0.0, 21.75).circle(4.8).extrude(4.5))
    b = b.cut(cq.Workplane("XZ").workplane(offset=inner_xy / 2.0 - 1.0).center(0.0, 14.5).rect({usbc_cut_w}, 9.0).extrude(wall + 4.0))
    return b.val()

def build(d):
    d.title, d.lang = "Wearable Addon", "en"
    d.ref_part("body_front", "../wearable-body-v1/mechanical/Front.step", locked=True, color="#cbd5e1")
    d.ref_part("body_back", "../wearable-body-v1/mechanical/Back.step", locked=True, color="#94a3b8")
    d.part("bumper", _make_bumper(), label="TPU Bumper", color="#2563eb", material="TPU")
    if {include_plain_ref!r}:
        d.part("plain_ctx", cq.Workplane("XY").workplane(offset=-25.0).box(10, 10, 4), label="Plain Context", process="reference")
    d.keepout_cone("cam_ov5640", origin=(0.0, 21.75, 27.5), axis=(0.0, 0.0, 1.0), fov_deg=120.0, range_mm=25.0, offset_tol=0.35)
    d.keepout_sweep("touch_swipe", plane_z=0.0, normal=(0.0, 0.0, -1.0), radius=24.0, finger_d=16.0, overtravel=10.5, clearance_min=0.5)
    d.keepout_plug("usbc_plug", at=(0.0, -34.0, 14.5), axis=(0.0, -1.0, 0.0), size=(12.5, 7.0, 20.0), offset_tol=0.3)
"""
        (self.project / "design.py").write_text(code, encoding="utf-8")

    def test_section_svg_studio_preview_and_look(self):
        self._write_project_design_py(usbc_cut_w=14.5, include_plain_ref=True)

        # 1. Section with default include_keepouts=True: includes bumper + locked refs + keepouts, excludes plain_ctx
        svg_all = self.project / "sec_all.svg"
        res_all = section.export_section(
            self.project,
            plane="YZ",
            offset_mm=0.0,
            output=self.project / "sec_all.json",
            svg_output=svg_all,
        )
        ids_all = {p["id"] for p in res_all["parts"]}
        self.assertEqual(ids_all, {"body_front", "body_back", "bumper", "cam_ov5640", "touch_swipe", "usbc_plug"})
        self.assertNotIn("plain_ctx", ids_all)
        svg_txt = svg_all.read_text(encoding="utf-8")
        self.assertIn('data-role="keepout"', svg_txt)
        self.assertIn('stroke-dasharray="5 3"', svg_txt)
        self.assertIn('data-role="locked-ref"', svg_txt)

        # 2. Section with include_keepouts=False: omits keepouts, keeps locked refs + bumper
        res_noko = section.export_section(
            self.project,
            plane="YZ",
            offset_mm=0.0,
            include_keepouts=False,
            output=self.project / "sec_noko.json",
        )
        ids_noko = {p["id"] for p in res_noko["parts"]}
        self.assertEqual(ids_noko, {"body_front", "body_back", "bumper"})

        # 3. Studio preview payload (passing keepouts)
        html_ok, data_ok = t3_preview.render_html(self.project, force_source=True)
        import base64
        import gzip
        import json
        import re

        m = re.search(r'<script id="studio-js" type="application/octet-stream">([^<]+)</script>', html_ok)
        self.assertIsNotNone(m)
        studio_js = json.loads(gzip.decompress(base64.b64decode(m.group(1))).decode("utf-8"))["studio"]
        self.assertIn("Locked refs", studio_js)
        self.assertIn("Keepouts", studio_js)
        parts_ok = {p["id"]: p for p in data_ok["parts"]}
        self.assertTrue(parts_ok["body_front"]["locked"])
        self.assertEqual(len(parts_ok["body_front"]["sourceSha256"]), 64)
        self.assertEqual(parts_ok["cam_ov5640"]["keepout"]["kind"], "cone")
        self.assertNotIn("violated", parts_ok["usbc_plug"]["keepout"])
        self.assertEqual(len(data_ok["keepoutChecks"]), 3)
        self.assertTrue(all(k["ok"] for k in data_ok["keepoutChecks"]))

        # 4. Studio preview payload flags violated keepout for terracotta highlight
        self._write_project_design_py(usbc_cut_w=10.0, include_plain_ref=False)
        _, data_fail = t3_preview.render_html(self.project, force_source=True)
        parts_fail = {p["id"]: p for p in data_fail["parts"]}
        self.assertTrue(parts_fail["usbc_plug"]["keepout"].get("violated"))

        # 5. Headless VTK look.py render works cleanly with locked refs + keepouts
        shot = look.look(self.project, view="iso")
        img = Path(shot["image"])
        self.assertTrue(img.is_file() and img.stat().st_size > 1000)

    def test_pipeline_build_verify_tamper_and_keepout_recheck(self):
        from open3dbuilds import pipeline

        self._write_project_design_py(usbc_cut_w=14.5, include_plain_ref=False)
        report = pipeline.build(self.project)
        self.assertEqual(len(report["keepoutChecks"]), 3)
        self.assertTrue(all(k["ok"] for k in report["keepoutChecks"]))
        self.assertEqual(report["interference"]["checkedRefs"], 2)

        verified = pipeline.verify(self.project)
        self.assertEqual(verified["lockedRefs"], 2)
        self.assertEqual(verified["keepouts"], 3)

        # 1-byte tamper on frozen Front.step MUST fail verify()
        orig_bytes = self.front_step.read_bytes()
        try:
            self.front_step.write_bytes(orig_bytes + b" ")
            with self.assertRaisesRegex(ValueError, "locked reference modified"):
                pipeline.verify(self.project)
        finally:
            self.front_step.write_bytes(orig_bytes)

        # Build MUST refuse keepout violation when USB-C cutout is undersized
        self._write_project_design_py(usbc_cut_w=10.0, include_plain_ref=False)
        with self.assertRaisesRegex(ValueError, "Keepout violation.*usbc_plug"):
            pipeline.build(self.project)

    def test_wave4_audit_hardening_invariants(self):
        """Regression tests for Wave 4 audit findings: P0-2, P1-3, P1-4, P1-5, P1-7, P0-1 Studio."""
        import json
        import subprocess

        from open3dbuilds import pipeline

        # --- P0-2: exact manifold3d.min_gap on crossed beams & 45° edges ---
        def _tess(shape):
            import trimesh

            v, t = shape.tessellate(0.05, 0.2)
            return trimesh.Trimesh([(p.x, p.y, p.z) for p in v], t, process=True)

        b1 = cq.Workplane("XY").box(100, 4, 4).val()
        b2 = cq.Workplane("XY").box(4, 100, 4).translate((0, 0, 4.5)).val()
        self.assertAlmostEqual(geometry.mesh_min_distance(_tess(b1), _tess(b2)), 0.5, places=3)

        e1 = cq.Workplane("XY").box(100, 10, 10).rotate((0, 0, 0), (1, 0, 0), 45).val()
        e2 = cq.Workplane("XY").box(10, 100, 10).rotate((0, 0, 0), (0, 1, 0), 45).translate((9, 11, 14.642)).val()
        self.assertAlmostEqual(geometry.mesh_min_distance(_tess(e1), _tess(e2)), e1.distance(e2), places=3)

        # Curved-mesh valid clearance_min=1.0 passes BOTH build() and verify() (chord slack)
        p_curve = self.root / "curved_gap"
        p_curve.mkdir()
        (p_curve / "design.py").write_text(
            "import cadquery as cq\n"
            "def build(d):\n"
            "    d.title = 'curved'\n"
            "    d.part('cyl', cq.Workplane('XY').circle(10.0).extrude(20.0))\n"
            "    d.keepout('ko', cq.Workplane('XY').center(21.0, 0).circle(10.0).extrude(20.0), clearance_min=1.0)\n"
            "    d.step('x', 'cyl')\n",
            encoding="utf-8",
        )
        pipeline.build(p_curve)
        self.assertEqual(pipeline.verify(p_curve)["keepouts"], 1)

        # --- P1-3: strict validation of against / ignore (no silent green pass on typos/self) ---
        for bad_line, regex in (
            ("d.keepout('cam', cq.Workplane('XY').box(10,10,10), against=['lidd'])", "unknown part.*against.*lidd"),
            ("d.keepout('cam', cq.Workplane('XY').box(10,10,10).translate((50,0,0)), ignore=['lidd'])", "unknown part.*ignore.*lidd"),
            ("d.keepout('cam', cq.Workplane('XY').box(10,10,10), against=['cam'])", "cannot target a keepout.*cam"),
        ):
            p_typo = tempfile.mkdtemp(dir=self.root)
            (Path(p_typo) / "design.py").write_text(
                f"import cadquery as cq\ndef build(d):\n    d.title='k'\n    d.part('lid', cq.Workplane('XY').box(20,20,20))\n    {bad_line}\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, regex):
                pipeline.build(Path(p_typo))

        # --- P1-4: keepouts evaluated across drive motion AND robot poses ---
        p_drv = self.root / "drive_ko"
        p_drv.mkdir()
        (p_drv / "design.py").write_text(
            "import cadquery as cq\n"
            "def build(d):\n"
            "    d.title = 'drv'\n"
            "    d.part('base', cq.Workplane('XY').box(20, 20, 5))\n"
            "    d.part('arm', cq.Workplane('XY').box(40, 5, 5).translate((30, 0, 20)))\n"
            "    d.keepout('cam', cq.Workplane('XY').box(6, 6, 6).translate((0, 30, 20)))\n"
            "    d.drive('crank', 180)\n"
            "    d.move('arm', axis=(0, 0, 1), pivot=(0, 0, 20), degrees=180)\n",
            encoding="utf-8",
        )
        with self.assertRaisesRegex(ValueError, r"Keepout violation \(cam at 50\.0% stroke\)"):
            pipeline.build(p_drv)

        p_rob = self.root / "robot_ko"
        p_rob.mkdir()
        (p_rob / "design.py").write_text(
            "import cadquery as cq\n"
            "def build(d):\n"
            "    d.title = 'rob'\n"
            "    d.part('base', cq.Workplane('XY').box(60, 60, 5).translate((0, 0, -20)))\n"
            "    d.part('arm', cq.Workplane('XY').box(60, 6, 6).translate((60, 0, 40)))\n"
            "    d.keepout('cam', cq.Workplane('XY').box(6, 6, 30).translate((0, 60, 40)))\n"
            "    d.base('base')\n"
            "    d.joint('j', 'base', 'arm', axis='z', at=(0, 0, 40), limits=(0, 180))\n"
            "    d.pose('stand', j=0)\n"
            "    d.pose('hit', j=90)\n",
            encoding="utf-8",
        )
        with self.assertRaisesRegex(ValueError, r"Keepout violation \(cam at pose:hit\)"):
            pipeline.build(p_rob)

        # --- P1-5: severity='warn' surfaced in printWarnings AND verify()['keepoutWarnings'] ---
        p_warn = self.root / "warn_ko"
        p_warn.mkdir()
        (p_warn / "design.py").write_text(
            "import cadquery as cq\n"
            "def build(d):\n"
            "    d.title = 'warn'\n"
            "    d.part('lid', cq.Workplane('XY').box(20, 20, 20))\n"
            "    d.keepout('cam', cq.Workplane('XY').box(10, 10, 10), severity='warn')\n",
            encoding="utf-8",
        )
        rep_w = pipeline.build(p_warn)
        self.assertTrue(any("Keepout violation (cam)" in w for w in rep_w["printWarnings"]), rep_w["printWarnings"])
        ver_w = pipeline.verify(p_warn)
        self.assertTrue(any("Keepout violation (cam)" in w for w in ver_w.get("keepoutWarnings", [])), ver_w)

        # --- P1-7: deleted locked ref fails verify; unpinned locked ref change warns on rebuild ---
        p_lock = self.root / "lock_drift"
        (p_lock / "inputs").mkdir(parents=True)
        core_path = p_lock / "inputs" / "core.step"
        cq.Workplane("XY").box(20, 20, 20).val().exportStep(str(core_path))
        (p_lock / "design.py").write_text(
            "import cadquery as cq\n"
            "def build(d):\n"
            "    d.title = 'lock'\n"
            "    d.ref_part('core', 'inputs/core.step', locked=True)\n"
            "    d.part('lid', cq.Workplane('XY').box(20, 20, 5).translate((0, 0, 20)))\n",
            encoding="utf-8",
        )
        pipeline.build(p_lock)
        raw_core = core_path.read_bytes()
        # Deleting the live locked ref MUST fail verify() (never silently fall back to snapshot!)
        core_path.unlink()
        with self.assertRaisesRegex(ValueError, "locked reference missing"):
            pipeline.verify(p_lock)
        # Tampering with 1 byte + rebuilding v002 MUST warn that locked ref changed since v001
        core_path.write_bytes(raw_core + b"\n")
        self.assertTrue(pipeline.unbuilt_source_edits(p_lock))
        rep_v2 = pipeline.build(p_lock)
        self.assertTrue(
            any("locked reference changed since v001" in w for w in rep_v2["printWarnings"]),
            rep_v2["printWarnings"],
        )

        # --- P0-1 Studio half: large-strain TPU study in t3_preview + strength.js judge() ---
        p_tpu = self.root / "tpu_studio"
        p_tpu.mkdir()
        (p_tpu / "design.py").write_text(
            "import cadquery as cq\n"
            "def build(d):\n"
            "    d.title = 'strap'\n"
            "    d.part('strap', cq.Workplane('XY').box(60, 10, 2, centered=(False, True, False)), material='TPU')\n"
            "    d.stress('strap', fixed='-x', loaded='+x', force=(40, 0, 0), size=3)\n",
            encoding="utf-8",
        )
        pipeline.build(p_tpu)
        studio_data = t3_preview._collect_scene_data(p_tpu)
        st = studio_data["studies"][0]
        self.assertEqual(st["verdict"], "notEvaluated")
        self.assertIsNone(st["safetyFactor"])
        self.assertIsNone(st["yieldLoadKg"])
        self.assertEqual(st["yieldText"], "")
        self.assertEqual(st["linearStrainLimitPct"], 5.0)
        self.assertGreater(st["peakStrainPct"], 5.0)

        # Verify strength.js judge() enforces the same B1 large-strain gate interactively
        strength_js = SCRIPTS.parent / "assets" / "studio" / "strength.js"
        js_check = (
            "const fs = require('fs');"
            f"const src = fs.readFileSync({json.dumps(str(strength_js))}, 'utf8');"
            "const body = src.slice(src.indexOf('function judge('), src.indexOf('const keepOriginal'));"
            "const KGF = 9.80665, V3 = { len: a => Math.hypot(...a) }, T = (a, b) => b, kgOf = st => V3.len(st.force) / KGF, mpa = x => Number(x.toFixed(2)) || Number(x.toPrecision(2));"
            "const DATA = { verdicts: new Proxy({}, { get: (_, k) => ({ en: k, ja: k }) }) };"
            "eval(body + ';globalThis.judge = judge');"
            "const st = { yieldMpa: 20, targetSf: 2, young: 26, linearStrainLimitPct: 5, force: [60, 0, 0], weakestPeakMpaPerN: .0618, ja: {} };"
            "judge(st, 3.7, 3.0);"
            "console.log(JSON.stringify({ verdict: st.verdict, sf: st.safetyFactor, yieldLoadKg: st.yieldLoadKg, yieldText: st.yieldText }));"
        )
        out = json.loads(subprocess.check_output(["node", "-e", js_check], text=True).strip())
        self.assertEqual(out["verdict"], "notEvaluated")
        self.assertIsNone(out["sf"])
        self.assertIsNone(out["yieldLoadKg"])
        self.assertEqual(out["yieldText"], "")


if __name__ == "__main__":
    unittest.main()
