import json
import struct
import sys
import tempfile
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
        v, f = sphere(16, 8)
        v[5, 1] = np.nan
        with self.assertRaisesRegex(ValueError, "finite"):
            mf.repair(v, f)
        plane = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]]), np.array([[0, 1, 2], [0, 2, 3]])
        with self.assertRaisesRegex(RuntimeError, "volume"):
            mf.repair(*plane, resolution=64)
        opaque = picture()
        opaque[..., 3] = 255
        with self.assertRaisesRegex(ValueError, "mask"):
            mf.align_camera(*sphere(), mf.View(opaque))
        with self.assertRaises(ValueError):
            mf.repair(*sphere(16, 8), hole_radius=4)

    def test_save_uses_the_given_name(self):
        m = mf.finish(*sphere(), [mf.View(picture(), azimuth=270)], already_clean=True, triangles=1000, texture_size=64)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "işler" / "çıktı.glb"
            p.parent.mkdir()
            m.save(p)
            self.assertEqual([q.name for q in p.parent.iterdir()], ["çıktı.glb"])
            data = p.read_bytes()
            doc = json.loads(data[20:20 + struct.unpack("<I", data[12:16])[0]])
            self.assertEqual(len(doc["accessors"][0]["min"]), 3)

    def test_view_weight_zero_only_places_the_camera(self):
        v, f = sphere()
        blue = picture().copy()
        blue[..., :3] = (20, 60, 200)
        red = picture().copy()
        red[..., :3] = (200, 40, 30)
        side = np.asarray(v)[:, 0] > 0.42
        mean = lambda w: mf.project_color(v, f, [mf.View(red, azimuth=270), mf.View(blue, azimuth=0, weight=w)])[side].mean(0)
        self.assertGreater(mean(1)[2], 0.3)
        self.assertGreater(mean(0)[0], mean(0)[2] * 2)
        for w in (-1, float("nan")):
            with self.assertRaises(ValueError):
                mean(w)

    def test_callers_with_an_older_or_newer_struct(self):
        import ctypes as C
        lib, v, f = C.CDLL(mf._library_path()), *sphere()  # without the prototypes of the package
        m = mf._mesh(v, f)
        # Older: the struct ends after `resolution`. What follows belongs to the caller.
        old = (C.c_uint32 * 6)(*[0xABABABAB] * 6)
        lib.mk_repair_defaults(old, C.c_size_t(8))
        self.assertEqual((old[0], old[2], old[5]), (8, 0xABABABAB, 0xABABABAB))
        self.assertGreater(old[1], 16)
        old[1] = 64
        report = (C.c_uint32 * 40)(*[0xABABABAB] * 40)
        report[0] = 16
        out = C.c_void_p()
        self.assertEqual(lib.mk_repair(m.ptr, old, C.byref(out), report), 0, mf._last_error())
        self.assertEqual((report[0], report[1], report[4]), (16, 1, 0xABABABAB))
        self.assertGreater(report[2], 100)
        lib.mk_mesh_free(out)
        # Newer: unknown fields at the end are left alone.
        new = (C.c_uint32 * 16)(*[7] * 16)
        lib.mk_repair_defaults(new, C.c_size_t(64))
        self.assertEqual(new[0], C.sizeof(mf._RepairOptions))
        self.assertEqual(new[15], 7)
        # Forgotten size.
        none = (C.c_uint32 * 16)()
        self.assertEqual(lib.mk_repair(m.ptr, none, C.byref(out), None), 2)
        self.assertIn(b"struct_size", mf._last_error())


if __name__ == "__main__":
    unittest.main()
