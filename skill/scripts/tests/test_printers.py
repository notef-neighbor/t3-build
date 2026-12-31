"""Manufacturing checks on posed meshes, through the actual plate layout."""
from __future__ import annotations

import ast
import csv
import inspect
import json
from pathlib import Path
import sys
import tempfile
import unittest

import cadquery as cq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from open3dbuilds import exports, geometry, pipeline, printers
from open3dbuilds.design import Design


def box(x, y, z, w, depth, h):
    return cq.Workplane("XY", origin=(x, y, z)).box(w, depth, h, centered=(True, True, False))


class PrintabilityTest(unittest.TestCase):
    def inspect_part(self, shape, rotation=(0, 0, 0), nozzle=0.4, *, only=None):
        with tempfile.TemporaryDirectory() as tmp:
            d = Design(Path(tmp), {"printer": "p1s", "nozzle": nozzle})
            d.part("test", shape, print_rot=rotation)
            d.finish()
            geometry.prepare(d)
            geometry.lay_out(d)
            if only:
                self.assertEqual([hint["code"] for hint in d.print_hints], [only])
                hint = d.print_hints[0]
                self.assertEqual(hint["part"], "test")
                self.assertEqual(hint["action"], printers.CODE_ACTIONS[only])
                self.assertEqual(d.warnings, ["test · " + hint["text"]])
                self.assertNotIn("No geometry issues detected", printers.plate_hint(d.print_hints))
            return d.warnings

    def test_small_hanging_tip(self):
        hook = box(0, 0, 0, 12, 12, 40).union(
            cq.Workplane("XZ", origin=(0, 1.7, 0))
            .polyline([(6, 26), (18, 38), (18, 40), (0, 40), (0, 26)]).close().extrude(3.4)
        ).union(box(16.3, 0, 12, 3.4, 3.4, 27))
        self.assertIn("floating island starts 12.00 mm", str(self.inspect_part(hook, only="floating_island")))
        self.assertIn("hang free", printers.hanging(11.56, 12))

    def test_leaning_slab_and_flat_orientation(self):
        slab = cq.Workplane("XZ").polyline([(0, 0), (8, 0), (68, 60), (60, 60)]).close().extrude(20)
        self.assertIn("center of mass outside", str(self.inspect_part(slab, only="unstable_com")))
        self.assertEqual(self.inspect_part(slab, (90, 0, 0)), [])

    def test_tall_needle(self):
        tower = cq.Workplane("XY").circle(3.2).extrude(150)
        self.assertIn("tall slender part, use a brim", str(self.inspect_part(tower, only="slender_brim")))

    def test_thin_wall_on_wide_base(self):
        wall = box(0, 0, 0, 40, 0.2, 30).union(box(0, 0, 0, 40, 8, 1))
        self.assertIn("thin wall 0.20 mm", str(self.inspect_part(wall, only="thin_wall")))
        self.assertEqual(self.inspect_part(wall, nozzle=0.2), [])

    def test_box_and_recess_are_supported(self):
        solid = box(0, 0, 0, 20, 20, 10)
        self.assertEqual(self.inspect_part(solid), [])
        self.assertEqual(self.inspect_part(solid.cut(box(0, 0, 5, 8, 8, 6))), [])

    def test_flat_lid_with_vertical_lip_and_corner_posts(self):
        lid = box(0, 0, 20, 66, 66, 3)
        lip = box(0, 0, 18.8, 61.5, 61.5, 1.4).edges("|Z").fillet(1.8)
        lid = lid.union(lip.cut(box(0, 0, 18, 58.5, 58.5, 2)))
        for x in (-26.5, 26.5):
            lid = lid.union(cq.Workplane("XY", origin=(x, -26.5, 10)).circle(2.8).extrude(10.2))
        self.assertNotIn("floating island", str(self.inspect_part(lid, (180, 0, 0))))

    def test_every_emitted_code_has_an_action(self):
        codes = set()
        for module in (printers, geometry):
            for node in ast.walk(ast.parse(inspect.getsource(module))):
                if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "emit":
                    codes.add(ast.literal_eval(node.args[0]))
        self.assertTrue({"floating_island", "thin_wall", "unstable_com"} <= codes)
        self.assertFalse(codes - printers.CODE_ACTIONS.keys())
        for code, action in printers.CODE_ACTIONS.items():
            with self.subTest(code=code):
                self.assertIn(action, {"support", "brim", "reorient", "check"})
                hint = {"part": "p", "code": code, "action": action, "text": "…"}
                self.assertNotIn("No geometry issues detected", printers.plate_hint([hint]))

    def test_plate_hint_uses_actions_and_handles_legacy_warnings(self):
        check = "Check print warnings in your slicer"
        self.assertEqual(printers.plate_hint([], ["floating island"]), check)
        self.assertEqual(printers.plate_hint(None, ["薄壁"]), check)
        self.assertEqual(printers.plate_hint([{"action": "check", "text": "hang free"}]), check)
        self.assertEqual(printers.plate_hint([{"action": "unknown"}]), check)
        self.assertEqual(
            printers.plate_hint([]),
            "No geometry issues detected — ready for Bambu Studio / PrusaSlicer / OrcaSlicer",
        )
        summary = printers.plate_hint([{"action": a} for a in ("support", "brim", "reorient", "support")])
        self.assertEqual(summary.count("supports"), 1)
        self.assertIn("brim", summary)
        self.assertIn("reorient", summary.lower())

    def test_global_and_part_warnings_in_both_languages(self):
        machine = {"id": "custom", "margin": 4, "reserve": 0, "nozzle": 0.4, "bed": [100] * 3}
        job = {"id": "tip", "stock": [0.2, 10, 5], "color": "#abcdef", "overhangArea": 20}
        for lang, separator in (("en", ", "), ("zh", "，")):
            with self.subTest(lang=lang):
                t = lambda zh, en: zh if lang == "zh" else en
                hints = printers.preflight([job], {}, machine, t)
                self.assertEqual([h["part"] for h in hints], [None, None, "tip", "tip", "tip"])
                self.assertEqual([h["code"] for h in hints], [
                    "small_margin", "custom_bed", "no_flat_base", "thin_wall", "overhang",
                ])
                self.assertEqual([h["action"] for h in hints], ["check", "check", "reorient", "check", "support"])
                d = Design(Path("."), {})
                d.part("tip", box(0, 0, 0, 1, 1, 1), label="Tip")
                self.assertEqual(printers.warning_texts(hints, d.parts, t), [
                    hints[0]["text"], hints[1]["text"], "Tip · " + separator.join(h["text"] for h in hints[2:]),
                ])


class ShoppingListTest(unittest.TestCase):
    def test_report_parts_and_supplies(self):
        parts = [
            {"process": "buy", "id": f"s{i}", "label": " M3 " if i == 0 else "m3", "material": "Steel"}
            for i in range(4)
        ] + [
            {"process": "buy", "id": "b", "label": "M3", "material": "Brass", "qty": 2},
            {"process": "buy", "id": "w", "label": "Steel washer", "material": "steel"},
            {"process": "buy", "id": "p", "label": "Clip", "material": "PLA"},
            {"process": "buy", "id": "q", "label": "clip", "material": "petg", "qty": 3},
            {"process": "print", "id": "body"},
            {"process": "reference", "id": "ref"},
        ]
        supplies = ["Ｍ３", "m3 (STEEL)", " Steel  washer ", " 2 drops of glue ", "2 DROPS of glue", "",
                    {"name": "Cable ties", "qty": 3}, {"label": "Tape"}, {"label": "Wire", "qty": 0}]
        self.assertEqual(exports.shopping_list(parts, supplies), [
            {"label": "M3 (Steel)", "qty": "×4", "ids": ["s0", "s1", "s2", "s3"]},
            {"label": "M3 (Brass)", "qty": "×2", "ids": ["b"]},
            {"label": "Steel washer", "qty": "×1", "ids": ["w"]},
            {"label": "Clip", "qty": "×4", "ids": ["p", "q"]},
            {"label": "2 drops of glue", "qty": "", "ids": []},
            {"label": "Cable ties", "qty": "3", "ids": []},
            {"label": "Tape", "qty": "", "ids": []},
            {"label": "Wire", "qty": "0", "ids": []},
        ])
        self.assertEqual(exports.shopping_list([]), [])

    def test_published_report_and_bom(self):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            (project / "design.py").write_text(
                """import cadquery as cq
def build(d):
    d.part("pin", cq.Workplane("XY").box(0.2, 5, 2), label="Pin")
    d.part("s1", cq.Workplane("XY").box(3, 3, 3).translate((10, 0, 0)),
           label="M3", process="buy", material="Steel")
    d.supplies.extend(["m3", "Glue, clear", {"name": "Tape", "qty": "2 m"}, "=test"])
""", encoding="utf-8")
            pipeline.build(project, {"printer": "p1s"})
            folder = project / "versions/v001/files"
            report = json.loads((folder / "report.json").read_text(encoding="utf-8"))
            hints = report["printHints"]
            self.assertEqual([h["code"] for h in hints], ["small_contact", "thin_wall"])
            self.assertEqual(report["printWarnings"], ["Pin · " + ", ".join(h["text"] for h in hints)])
            self.assertEqual(len(exports.shopping_list(report["parts"], report["supplies"])), 4)
            with (folder / "bom.csv").open(encoding="utf-8-sig", newline="") as stream:
                reader = csv.DictReader(stream)
                self.assertEqual(reader.fieldnames, [
                    "ID", "Part", "Quantity", "Process", "Material", "Size in mm (as made)",
                    "Weight if solid, g", "Plate", "Suggested walls", "Suggested infill %",
                    "Suggested layer mm", "Area on the bed mm²", "Free area mm²", "Notes",
                ])
                rows = list(reader)
            self.assertTrue(all(None not in row and None not in row.values() for row in rows))
            self.assertEqual([(r["Process"], r["Part"], r["Quantity"]) for r in rows], [
                ("print", "Pin", "1"), ("buy", "M3", "1"), ("supply", "Glue, clear", ""),
                ("supply", "Tape", "2 m"), ("supply", "'=test", ""),
            ])


if __name__ == "__main__":
    unittest.main()
