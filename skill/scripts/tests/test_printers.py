"""Manufacturing checks on posed meshes, through the actual plate layout."""
from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest

import cadquery as cq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from open3dbuilds import geometry, printers
from open3dbuilds.design import Design


def box(x, y, z, w, depth, h):
    return cq.Workplane("XY", origin=(x, y, z)).box(w, depth, h, centered=(True, True, False))


class PrintabilityTest(unittest.TestCase):
    def inspect_part(self, shape, rotation=(0, 0, 0), nozzle=0.4):
        with tempfile.TemporaryDirectory() as tmp:
            d = Design(Path(tmp), {"printer": "p1s", "nozzle": nozzle})
            d.part("test", shape, print_rot=rotation)
            d.finish()
            geometry.prepare(d)
            geometry.lay_out(d)
            return d.warnings

    def test_small_hanging_tip(self):
        hook = box(0, 0, 0, 12, 12, 40).union(
            cq.Workplane("XZ", origin=(0, 1.7, 0))
            .polyline([(6, 26), (18, 38), (18, 40), (0, 40), (0, 26)]).close().extrude(3.4)
        ).union(box(16.3, 0, 12, 3.4, 3.4, 27))
        self.assertIn("floating island starts 12.00 mm", str(self.inspect_part(hook)))
        self.assertIn("hang free", printers.hanging(11.56, 12))

    def test_leaning_slab_and_flat_orientation(self):
        slab = cq.Workplane("XZ").polyline([(0, 0), (8, 0), (68, 60), (60, 60)]).close().extrude(20)
        self.assertIn("center of mass outside", str(self.inspect_part(slab)))
        self.assertEqual(self.inspect_part(slab, (90, 0, 0)), [])

    def test_tall_needle(self):
        tower = cq.Workplane("XY").circle(3.2).extrude(150)
        self.assertIn("tall slender part, use a brim", str(self.inspect_part(tower)))

    def test_thin_wall_on_wide_base(self):
        wall = box(0, 0, 0, 40, 0.2, 30).union(box(0, 0, 0, 40, 8, 1))
        self.assertIn("thin wall 0.20 mm", str(self.inspect_part(wall)))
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


if __name__ == "__main__":
    unittest.main()
