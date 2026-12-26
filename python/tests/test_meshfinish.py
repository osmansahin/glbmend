import json
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[1] / "examples")]
import meshfinish as mf
from finish_arrays import picture, sphere


def read_glb_bytes(data):
    n = struct.unpack("<I", data[12:16])[0]
    return json.loads(data[20:20 + n]), data[28 + n:]


def read_glb(path):
    return read_glb_bytes(Path(path).read_bytes())


def block(doc, blob, view):
    v = doc["bufferViews"][view]
    return blob[v["byteOffset"]:v["byteOffset"] + v["byteLength"]]


def accessor(doc, blob, name):
    a = doc["accessors"][doc["meshes"][0]["primitives"][0]["attributes"][name]]
    return np.frombuffer(block(doc, blob, a["bufferView"]), np.float32).reshape(a["count"], -1)


def image(doc, blob, k):
    return block(doc, blob, doc["images"][k]["bufferView"])


def decode_png(data):
    """8 bit RGB"""
    w, h = struct.unpack(">2I", data[16:24])
    at, raw = 8, b""
    while at < len(data):
        size, name = struct.unpack(">I4s", data[at:at + 8])
        raw += data[at + 8:at + 8 + size] if name == b"IDAT" else b""
        at += size + 12
    rows, last = np.frombuffer(zlib.decompress(raw), np.uint8).reshape(h, 1 + w * 3), np.zeros(w * 3, int)
    out = []
    for row in rows:
        line = row[1:].astype(int)
        for i in range(w * 3):
            a, b, c = line[i - 3] if i >= 3 else 0, last[i], last[i - 3] if i >= 3 else 0
            p = a + b - c
            line[i] = (line[i] + (0, a, b, (a + b) // 2, a if abs(p - a) <= min(abs(p - b), abs(p - c)) else b if abs(p - b) <= abs(p - c) else c)[row[0]]) & 255
        out.append(line)
        last = line
    return np.array(out).reshape(h, w, 3)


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

    def test_save_writes_the_arrays(self):
        m = mf.finish(*sphere(), [mf.View(picture(), azimuth=270)], already_clean=True, triangles=1000, texture_size=64)
        x, faces = m.vertices[:, 0].copy(), m.faces.copy()
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "new" / "a.glb"
            m.save(p)
            first = p.read_bytes()
            m.save(p)
            self.assertEqual(p.read_bytes(), first)
            m.vertices[:, 0] += 2
            m.save(p)
            doc, blob = read_glb(p)
            np.testing.assert_allclose(accessor(doc, blob, "POSITION")[:, 0], x + 2, atol=1e-6)
            self.assertEqual(image(doc, blob, 0), image(*read_glb_bytes(first), 0))
            m.base_color[:] = (0, 255, 0)
            m.save(p)
            doc, blob = read_glb(p)
            self.assertNotEqual(image(doc, blob, 0), image(*read_glb_bytes(first), 0))
            self.assertTrue((decode_png(image(doc, blob, 0)) == (0, 255, 0)).all())
            # Arrays that do not fit together are refused, the older file stays.
            whole = p.read_bytes()
            for name, wrong in (("faces", faces + len(x)), ("faces", faces + 0.5), ("normals", m.normals[1:]), ("normals", m.normals * 0), ("orm", m.orm[:32]), ("uvs", m.uvs * np.nan)):
                kept = getattr(m, name)
                setattr(m, name, wrong)
                with self.assertRaises(ValueError, msg=name):
                    m.save(p)
                setattr(m, name, kept)
            self.assertEqual(p.read_bytes(), whole)

    def test_topology_of_the_result(self):
        v, f, _ = mf.repair(*sphere(), resolution=96)  # the sphere as made is open at its poles
        m = mf.finish(v, f, [mf.View(picture(), azimuth=270)], already_clean=True, triangles=1000, texture_size=64)
        self.assertIsNone(m.report)
        t = m.topology
        self.assertEqual((t.closed_manifold, t.triangles, t.components, t.touching_points), (1, len(m.faces), 1, 0))
        m.faces = m.faces[1:]
        self.assertEqual((m.topology.closed_manifold, m.topology.open_edges), (0, 3))

    def test_faces_are_checked_before_the_conversion(self):
        v, f = sphere(48, 24)
        half, far, below = f.astype(float), f.astype(np.int64), f.astype(np.int64)
        half[0, 0] += 0.5
        far[0, 0] += 2 ** 32
        below[0, 0] = -1
        for wrong in (half, far, below):
            with self.assertRaises(ValueError):
                mf.repair(v, wrong, resolution=48)
        a, b = (mf.repair(v, f.astype(t), resolution=48)[0] for t in (np.int64, np.uint32))
        np.testing.assert_array_equal(a, b)

    def test_views_from_a_generator(self):
        view = mf.View(picture(), azimuth=270)
        m = mf.finish(*sphere(), (v for v in [view]), already_clean=True, triangles=1000, texture_size=64)
        self.assertEqual(len(m.cameras), 1)
        for views, options in (((), {}), ([mf.View(picture()[..., :3])], {}), ([view], {"nonsense": 1})):
            with self.assertRaises((ValueError, TypeError)):
                mf.finish(np.zeros((3, 3)), np.zeros((0, 3), int), views, **options)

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


def run_part():
    """unittest.main(), or with `--part i/n` every n-th test, so that several processes share the work."""
    if "--part" not in sys.argv:
        return unittest.main()
    k = sys.argv.index("--part")
    i, n = map(int, sys.argv[k + 1].split("/"))
    tests = [t for group in unittest.defaultTestLoader.loadTestsFromModule(sys.modules["__main__"]) for t in group]
    sys.exit(not unittest.TextTestRunner().run(unittest.TestSuite(tests[i - 1::n])).wasSuccessful())


if __name__ == "__main__":
    run_part()
