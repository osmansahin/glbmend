import sys
import unittest
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[1] / "examples")]
import meshfinish as mf
from finish_arrays import picture, sphere


class Pipeline(unittest.TestCase):
    def test_arrays_in_arrays_out(self):
        v, f = sphere()
        f = np.delete(f, slice(3000, 3006), axis=0)
        m = mf.finish(v, f, [mf.View(picture(), azimuth=270)], repair_options={"resolution": 96}, triangles=2000, texture_size=256)
        self.assertTrue(m.report.watertight)
        self.assertLessEqual(len(m.faces), 2000)
        self.assertEqual(m.base_color.shape, (256, 256, 3))
        self.assertGreater(m.cameras[0].iou_camera, 0.98)
        self.assertLess(int(m.faces.max()), len(m.vertices))
        # Upper half red, lower half blue, seen or not.
        c = m.vertices[m.faces].mean(1)
        uv = m.uvs[m.faces].mean(1)
        px = m.base_color[(uv[:, 1] * 256).astype(int), (uv[:, 0] * 256).astype(int)].astype(int)
        far = np.abs(c[:, 1]) > 0.1
        self.assertGreater(((px[:, 0] > px[:, 2]) == (c[:, 1] > 0))[far].mean(), 0.95)

    def test_errors_become_exceptions(self):
        with self.assertRaises(ValueError):
            mf.repair(np.zeros((3, 3)), np.array([[0, 1, 9]]))
        with self.assertRaises(TypeError):
            mf.repair(*sphere(16, 8), nonsense=1)


if __name__ == "__main__":
    unittest.main()
