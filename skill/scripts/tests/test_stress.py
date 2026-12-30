"""Surface winding of a real quadratic tetrahedron solve."""
from __future__ import annotations

from collections import Counter
from pathlib import Path
import re
import signal
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from open3dbuilds import stress


class SurfaceTest(unittest.TestCase):
    def test_mesh_limit_suggests_coarser_size_for_named_study(self):
        case = dict(id="beam", label="Bending", young=2400, poisson=0.35, size=1, force=(0, 0, -10))
        with mock.patch.object(stress, "tetrahedra", return_value=(None, range(20001))) as mesh:
            for volume in (24000, 288):
                with self.assertRaisesRegex(ValueError, r"Bending \(beam\).*size=") as caught:
                    stress.solve(Path("beam.step"), case, volume)
                suggestion = re.search(r"size=([\d.]+)", str(caught.exception))
                self.assertGreater(float(suggestion[1]), case["size"])
            mesh.assert_called_once()

    def test_memory_limit(self):
        case = dict(id="beam", label="Bending", young=2400, poisson=0.35, size=3,
                    fixed="-x", loaded="+x", force=(0, 0, -10))
        with mock.patch.object(stress, "tetrahedra", return_value=(np.zeros((4, 3)), np.zeros((2, 4)))), \
             mock.patch("skfem.MeshTet"), mock.patch.object(stress, "patch", side_effect=([0], [1])), \
             mock.patch("skfem.Basis") as basis:
            basis.return_value.N = 85001
            with self.assertRaisesRegex(ValueError, r"Bending \(beam\).*memory limit.*size=3.8"):
                stress.solve(Path("beam.step"), case, 288)

    def test_outward_closed_surface(self):
        import cadquery as cq

        case = dict(young=2400, poisson=0.35, size=3, fixed="-x", loaded="+x", force=(0, 0, -10))
        sig_before = signal.getsignal(signal.SIGPIPE) if hasattr(signal, "SIGPIPE") else None
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "beam.step"
            cq.Workplane("XY").box(12, 6, 4).export(str(path))
            _, data = stress.solve(path, case, 288)
        if hasattr(signal, "SIGPIPE"):
            self.assertEqual(signal.getsignal(signal.SIGPIPE), sig_before)
        faces = data["faces"]
        edges = Counter((a, b) for face in faces for a, b in zip(face, np.roll(face, -1)))
        self.assertTrue(edges)
        self.assertEqual(sum(count > 1 for count in edges.values()), 0)
        self.assertTrue(all(edges[b, a] == 1 for a, b in edges))
        a, b, c = data["vertices"][faces].transpose(1, 0, 2)
        self.assertAlmostEqual(np.einsum("ij,ij->", a, np.cross(b, c)) / 6, 288.0)


if __name__ == "__main__":
    unittest.main()
