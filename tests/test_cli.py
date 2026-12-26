"""Runs the command line tool on small made up files.

usage: python tests/test_cli.py path/to/tool [--part 1/4 | name of a test]
"""
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

TOOL = os.path.abspath(sys.argv.pop(1)) if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else ""


def glb(path, parts, materials=()):
    """parts: list of (vertices, faces, material index or None)"""
    blob, views, accessors, prims = b"", [], [], []

    def add(data, component, count, kind, **more):
        nonlocal blob
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data)})
        accessors.append({"bufferView": len(views) - 1, "componentType": component, "count": count, "type": kind, **more})
        blob += data
        return len(accessors) - 1

    for v, f, m in parts:
        lo, hi = [min(p[k] for p in v) for k in range(3)], [max(p[k] for p in v) for k in range(3)]
        a = add(struct.pack(f"<{len(v) * 3}f", *[c for p in v for c in p]), 5126, len(v), "VEC3", min=lo, max=hi)
        i = add(struct.pack(f"<{len(f) * 3}I", *[c for t in f for c in t]), 5125, len(f) * 3, "SCALAR")
        prims.append({"attributes": {"POSITION": a}, "indices": i, **({} if m is None else {"material": m})})
    doc = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}], "meshes": [{"primitives": prims}],
           "accessors": accessors, "bufferViews": views, "buffers": [{"byteLength": len(blob)}]}
    if materials:
        doc["materials"] = [{"pbrMetallicRoughness": {"baseColorFactor": [*c, 1], "metallicFactor": 0}} for c in materials]
    js = json.dumps(doc).encode()
    js += b" " * (-len(js) % 4)
    Path(path).write_bytes(struct.pack("<5I", 0x46546C67, 2, 28 + len(js) + len(blob), len(js), 0x4E4F534A) + js + struct.pack("<2I", len(blob), 0x004E4942) + blob)


def png(path, size, pixel):
    rows = b"".join(b"\0" + b"".join(bytes(pixel(x, y)) for x in range(size)) for y in range(size))
    chunk = lambda k, d: struct.pack(">I", len(d)) + k + d + struct.pack(">I", zlib.crc32(k + d))
    Path(path).write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">2I5B", size, size, 8, 6, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


def read_png(path):
    d = Path(path).read_bytes()
    w, h, _, kind = struct.unpack(">2I2B", d[16:26])
    n, at, raw = {2: 3, 6: 4}[kind], 8, b""
    while at < len(d):
        size, name = struct.unpack(">I4s", d[at:at + 8])
        raw += d[at + 8:at + 8 + size] if name == b"IDAT" else b""
        at += size + 12
    raw, out, last = zlib.decompress(raw), [], bytearray(w * n)
    for y in range(h):
        f, row = raw[y * (w * n + 1)], bytearray(raw[y * (w * n + 1) + 1:(y + 1) * (w * n + 1)])
        for i in range(w * n):
            a, b, c = row[i - n] if i >= n else 0, last[i], last[i - n] if i >= n else 0
            p = a + b - c
            row[i] = (row[i] + (0, a, b, (a + b) // 2, a if abs(p - a) <= min(abs(p - b), abs(p - c)) else b if abs(p - b) <= abs(p - c) else c)[f]) & 255
        out.append([tuple(row[x * n:x * n + 3]) for x in range(w)])
        last = row
    return out


def sphere(cx=0.0, r=0.5, nu=48, nv=24):
    v = [(cx + r * math.sin(math.pi * j / nv) * math.cos(2 * math.pi * i / nu), r * math.cos(math.pi * j / nv), r * math.sin(math.pi * j / nv) * math.sin(2 * math.pi * i / nu)) for j in range(nv + 1) for i in range(nu)]
    f = []
    for j in range(nv):
        for i in range(nu):
            a, b = j * nu + i, j * nu + (i + 1) % nu
            f += [(a, b, a + nu), (b, b + nu, a + nu)]
    return v, f


def disc(x, y, size=200, alpha=0):
    inside = (x - size / 2 + 0.5) ** 2 + (y - size / 2 + 0.5) ** 2 < (size * 0.37) ** 2
    return ((200, 60, 40) if y < size / 2 else (40, 70, 190)) + (255 if inside else alpha,)


class Cli(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        glb(self.dir / "ball.glb", [(*sphere(), None)])
        png(self.dir / "ref.png", 200, disc)

    def tearDown(self):
        self.tmp.cleanup()

    def run_tool(self, *args):
        r = subprocess.run([TOOL, *map(str, args)], cwd=self.dir, capture_output=True, encoding="utf-8", errors="replace", timeout=300)
        return r.returncode, r.stdout + r.stderr

    def test_finish_names_folders_and_report(self):
        # The folder does not exist, the path uses the separator and letters of the system.
        prefix = os.path.join("yeni", "çıktı", "name")
        code, out = self.run_tool("finish", "ball.glb", prefix, "--ref", "ref.png,270", "--res", 96, "--lod", "2000,256", "--lod", "2000,128", "--lod", "1500,128", "--lod", "1200,128")
        self.assertEqual(code, 0, out)
        folder = self.dir / "yeni" / "çıktı"
        report = json.loads((folder / "name-report.json").read_text("utf-8"))
        names = [o["file"] for o in report["outputs"]]
        self.assertEqual(names, ["name-2k-256.glb", "name-2k-128.glb", "name-1500.glb", "name-1200.glb"])
        self.assertEqual([o["texture"] for o in report["outputs"]], [256, 128, 128, 128])
        for n in names:
            self.assertGreater((folder / n).stat().st_size, 10000)

    def test_wrong_arguments_fail_before_the_work(self):
        for extra, text in ((["--lod", "2000,256", "--lod", "2000,256"], "twice"), (["--lod", "2000,4"], "texture size"), (["--material", "1,2"], "--material")):
            code, out = self.run_tool("finish", "ball.glb", "o/a", "--ref", "ref.png,270", *extra)
            self.assertEqual(code, 1)
            self.assertIn(text, out)
            self.assertNotIn("grid", out)

    def test_picture_without_mask(self):
        png(self.dir / "photo.png", 200, lambda x, y: disc(x, y, alpha=255))
        code, out = self.run_tool("finish", "ball.glb", "o/a", "--ref", "photo.png,270")
        self.assertEqual(code, 1)
        self.assertIn("mask", out)

    def test_one_failing_level_keeps_the_others(self):
        code, out = self.run_tool("finish", "ball.glb", "o/a", "--ref", "ref.png,270", "--res", 96, "--lod", "20000,16", "--lod", "1000,128")
        report = json.loads((self.dir / "o" / "a-report.json").read_text("utf-8"))
        self.assertEqual(code, 1, out)
        self.assertIn("error", report["outputs"][0])
        self.assertEqual(report["outputs"][1]["file"], "a-1k.glb")
        self.assertTrue((self.dir / "o" / "a-1k.glb").exists())

    def test_open_sheet_is_an_error(self):
        glb(self.dir / "plane.glb", [([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)], [(0, 1, 2), (0, 2, 3)], None)])
        code, out = self.run_tool("repair", "plane.glb", "p.glb", "--res", 64)
        self.assertEqual(code, 1)
        self.assertIn("no volume", out)
        self.assertFalse((self.dir / "p.glb").exists())

    def test_scene_keeps_the_colours_of_every_material(self):
        glb(self.dir / "two.glb", [(*sphere(-0.55), 0), (*sphere(0.55), 1)], [(0.8, 0.02, 0.02), (0.02, 0.02, 0.8)])
        code, out = self.run_tool("scene", "two.glb", "shot", "--width", 161, "--height", 91, "--ss", 1, "--rays", 8, "--still", 0, "--no-rug")
        self.assertEqual(code, 0, out)
        im = read_png(self.dir / "shot" / "frame_0000.png")
        px = [p for row in im for p in row]
        self.assertGreater(sum(r > 2 * b and r > 60 for r, g, b in px), 200)
        self.assertGreater(sum(b > 2 * r and b > 60 for r, g, b in px), 200)

    def test_scene_without_ffmpeg_writes_all_frames(self):
        code, out = self.run_tool("scene", "ball.glb", "turn", "--width", 65, "--height", 41, "--ss", 1, "--rays", 4, "--seconds", 1, "--fps", 5, "--ffmpeg", "no-such-program")
        self.assertEqual(code, 0, out)
        self.assertIn("not written", out)
        self.assertEqual(len(list((self.dir / "turn").glob("*.png"))), 5)

    def test_switches_do_not_take_the_next_argument(self):
        code, out = self.run_tool("repair", "--mark", "ball.glb", "o.glb", "--res", 64)
        self.assertEqual(code, 0, out)
        self.assertTrue((self.dir / "o.glb").exists())
        code, out = self.run_tool("align", "--no-edges", "--no-elastic", "ball.glb", "ref.png")
        self.assertEqual(code, 0, out)
        code, out = self.run_tool("scene", "--no-rug", "ball.glb", "shot", "--width", 33, "--height", 33, "--ss", 1, "--rays", 4, "--still", 0)
        self.assertEqual(code, 0, out)
        code, out = self.run_tool("color", "--show-regions", "ball.glb", "c.glb", "--ref", "ref.png,270")
        self.assertEqual(code, 0, out)

    def test_numbers_are_read_completely(self):
        for extra, text in ((["--lod", "15o00,128"], "15o00"), (["--res", "64x"], "64x"), (["--material", "1,2,3,0.5,0.1z"], "0.1z"), (["--regions", "0"], "--regions"), (["--regions", "70000"], "--regions"), (["--res", "nan"], "nan"), (["--res", ""], "--res")):
            code, out = self.run_tool("finish", "ball.glb", "o/a", "--ref", "ref.png,270", *extra)
            self.assertEqual(code, 1, (extra, out))
            self.assertIn(text, out)
            self.assertFalse((self.dir / "o" / "a-report.json").exists(), extra)
        code, out = self.run_tool("finish", "ball.glb", "o/a", "--ref", "ref.png,27O")
        self.assertEqual(code, 1, out)
        self.assertIn("27O", out)

    def test_triangle_counts_may_be_written_as_in_the_file_names(self):
        code, out = self.run_tool("finish", "ball.glb", "o/a", "--ref", "ref.png,270", "--res", 96, "--lod", "2k,128")
        self.assertEqual(code, 0, out)
        report = json.loads((self.dir / "o" / "a-report.json").read_text("utf-8"))
        self.assertEqual(report["outputs"][0]["file"], "a-2k.glb")
        self.assertGreater(report["outputs"][0]["triangles"], 1500)

    def test_the_input_is_never_overwritten(self):
        raw = (self.dir / "ball.glb").read_bytes()
        for args in (["repair", "ball.glb", "ball.glb"], ["repair", "ball.glb", os.path.join(".", "ball.glb")], ["panel", "ball.glb", "ball.glb"], ["color", "ball.glb", "ball.glb", "--ref", "ref.png,270"], ["align", "ball.glb", "ref.png", "--overlay", "ref.png"]):
            picture = (self.dir / "ref.png").read_bytes()
            code, out = self.run_tool(*args)
            self.assertEqual(code, 1, out)
            self.assertIn("also an input", out)
            self.assertEqual((self.dir / "ball.glb").read_bytes(), raw)
            self.assertEqual((self.dir / "ref.png").read_bytes(), picture)
        shutil.copy(self.dir / "ball.glb", self.dir / "a-1k.glb")
        code, out = self.run_tool("finish", "a-1k.glb", "a", "--ref", "ref.png,270", "--res", 64, "--lod", "1k,64")
        self.assertEqual(code, 1, out)
        self.assertNotIn("grid", out)
        self.assertEqual((self.dir / "a-1k.glb").read_bytes(), raw)

    def test_unknown_and_repeated_options(self):
        for args, text in ((["info", "ball.glb", "--wrong", "33"], "--wrong"), (["repair", "ball.glb", "o.glb", "--rez", "64"], "--rez"), (["repair", "ball.glb", "o.glb", "--res", "64", "--res", "96"], "twice"), (["repair", "ball.glb", "o.glb", "extra.glb"], "extra.glb"),
                           (["info"], "needs"), (["repair", "ball.glb"], "needs"), (["info", "ball.glb", "--threads", "1.8"], "whole"), (["repair", "ball.glb", "o.glb", "--res", "64.9"], "whole"), (["panel", "ball.glb", "p.png", "--shade", "nice"], "--shade")):
            code, out = self.run_tool(*args)
            self.assertEqual(code, 1, (args, out))
            self.assertIn(text, out)
        self.assertFalse((self.dir / "o.glb").exists())
        for extra in (["--samples", "17"], ["--samples", "0"], ["--lod", "2k,128.5"], ["--lod", "1.2345k,128"], ["--height", "0"], ["--no-such", "1"]):
            code, out = self.run_tool("finish", "ball.glb", "o/a", "--ref", "ref.png,270", "--res", 64, *extra)
            self.assertEqual(code, 1, (extra, out))
            self.assertNotIn("grid", out)
            self.assertFalse((self.dir / "o").exists(), extra)

    def test_strict_tells_warnings_from_errors(self):
        png(self.dir / "bar.png", 200, lambda x, y: (200, 60, 40, 255 if 95 <= x < 105 and 20 <= y < 180 else 0))
        base = ["finish", "ball.glb", "o/a", "--res", 64, "--lod", "1k,64", "--no-elastic"]
        good, bad = ["--ref", "ref.png,270,0"], ["--ref", "bar.png,270,0"]
        for extra, want in ((good + ["--strict"], 0), (bad, 0), (bad + ["--strict"], 3), (bad + ["--strict", "--lod", "20000,16"], 1)):
            code, out = self.run_tool(*base, *extra)
            self.assertEqual(code, want, (extra, out))
            report = json.loads((self.dir / "o" / "a-report.json").read_text("utf-8"))
            self.assertEqual(bool(report["warnings"]), extra[1] == bad[1], report)
            self.assertTrue((self.dir / "o" / "a-1k.glb").exists())
        self.assertTrue(report["views"][0]["doubtful"])
        self.assertEqual(report["views"][0]["picture"], "bar.png")

    def test_values_that_were_not_measured_are_null(self):
        code, out = self.run_tool("repair", "ball.glb", "clean.glb", "--res", 64)
        self.assertEqual(code, 0, out)
        reports = []
        for extra in (["--res", 64], ["--clean", "clean.glb"], ["--clean", "clean.glb", "--res", 64]):
            code, out = self.run_tool("finish", "ball.glb", "o/a", "--ref", "ref.png,270,0", "--lod", "1k,64", *extra)
            self.assertEqual(code, 0, out)
            reports.append(json.loads((self.dir / "o" / "a-report.json").read_text("utf-8")))
        self.assertGreater(reports[0]["deviation_percent"]["visible_input_to_repaired_p99"], 0)
        self.assertIsNone(reports[1]["deviation_percent"])
        self.assertEqual(reports[0]["outputs"][0]["triangles"], reports[1]["outputs"][0]["triangles"])
        self.assertTrue(reports[1]["outputs"][0]["closed_manifold"])
        self.assertEqual(reports[1]["notes"], [])
        self.assertIn("--res", reports[2]["notes"][0])

    def test_file_names_with_commas(self):
        for name, tails in (("front,1.png", ("", ",270", ",auto,0")), ("ön yüz, 270.png", (",270,0,1",))):
            shutil.copy(self.dir / "ref.png", self.dir / name)
            for tail in tails:
                code, out = self.run_tool("color", "ball.glb", "c.glb", "--no-elastic", "--ref", name + tail)
                self.assertEqual(code, 0, (name + tail, out))
        code, out = self.run_tool("color", "ball.glb", "c.glb", "--ref", "none.png,270")
        self.assertIn("cannot open none.png", out)

    def test_still_outside_of_the_sequence(self):
        args = ["scene", "ball.glb", "s", "--width", 33, "--height", 33, "--ss", 1, "--rays", 4, "--no-rug", "--seconds", 1, "--fps", 3]
        code, out = self.run_tool(*args, "--still", 3)
        self.assertEqual(code, 1, out)
        self.assertIn("no frame 3", out)
        self.assertNotIn("lighting", out)
        code, out = self.run_tool(*args, "--still", 2)
        self.assertEqual(code, 0, out)
        self.assertEqual([p.name for p in (self.dir / "s").iterdir()], ["frame_0002.png"])

    def test_height_and_front(self):
        # The picture shows the +X side, where a knob sticks out.
        v, f = sphere()
        v = [(x * 2 if x > 0 else x, y, z) for x, y, z in v]
        glb(self.dir / "egg.glb", [(v, f, None)])
        for extra, front in (([], 0), (["--face-front"], 2)):
            code, out = self.run_tool("finish", "egg.glb", "o/a", "--ref", "ref.png,0,0", "--res", 64, "--lod", "1k,64", "--lod", "500,64", "--no-elastic", "--height", 1.52, *extra)
            self.assertEqual(code, 0, out)
            report = json.loads((self.dir / "o" / "a-report.json").read_text("utf-8"))
            for level in report["outputs"]:
                self.assertAlmostEqual(level["height"], 1.52, delta=0.02)
                data = (self.dir / "o" / level["file"]).read_bytes()
                doc = json.loads(data[20:20 + struct.unpack("<I", data[12:16])[0]])
                lo, hi = doc["accessors"][0]["min"], doc["accessors"][0]["max"]
                self.assertAlmostEqual(lo[1], 0, delta=0.02)
                long, across = front, 2 - front
                self.assertAlmostEqual(hi[long] - lo[long], 1.52 * 1.5, delta=0.1)
                self.assertAlmostEqual(hi[across] - lo[across], 1.52, delta=0.1)
                self.assertAlmostEqual(hi[long] + lo[long], 0, delta=0.05)

    def test_spread_mask(self):
        # The lower half of the picture is blue. Painted dark in the mask it stays on the seen side.
        png(self.dir / "mask.png", 100, lambda x, y: ((0, 0, 0) if y >= 49 else (255, 255, 255)) + (255,))
        png(self.dir / "dark.png", 100, lambda x, y: (0, 0, 0, 255))
        low = {}
        for name, mask in (("plain", []), ("none", ["--spread-mask", "none"]), ("masked", ["--spread-mask", "mask.png"])):
            code, out = self.run_tool("color", "ball.glb", name + ".glb", "--ref", "ref.png,270", *mask)
            self.assertEqual(code, 0, out)
            code, out = self.run_tool("panel", name + ".glb", name + ".png", "--shade", "albedo", "--size", 120, "--view", "270,0,.5,.5,1.1", "--view", "90,0,.5,.5,1.1")
            self.assertEqual(code, 0, out)
            low[name] = [read_png(self.dir / (name + ".png"))[85][x] for x in (60, 180)]  # in front, behind
        self.assertEqual(low["plain"], low["none"])
        for r, g, b in low["plain"] + low["masked"][:1]:
            self.assertGreater(b, r)
        self.assertGreater(low["masked"][1][0], low["masked"][1][2])
        for extra, text in ((["mask.png", "--spread-mask", "mask.png"], "more --spread-mask"), (["dark.png"], "leaves nothing"), (["missing.png"], "missing.png")):
            code, out = self.run_tool("color", "ball.glb", "bad.glb", "--ref", "ref.png,270", "--spread-mask", *extra)
            self.assertEqual(code, 1, out)
            self.assertIn(text, out)
        code, out = self.run_tool("color", "ball.glb", "mask.png", "--ref", "ref.png,270", "--spread-mask", "mask.png")
        self.assertEqual(code, 1)
        self.assertIn("also an input", out)

    def test_skipped_groups_are_named(self):
        path = self.dir / "ball.glb"
        code, out = self.run_tool("info", path)
        self.assertNotIn("skipped", out)
        data = path.read_bytes()
        n = struct.unpack("<I", data[12:16])[0]
        doc = json.loads(data[20:20 + n])
        doc["meshes"][0]["primitives"].append({"attributes": {"POSITION": 0}, "mode": 0})
        js = json.dumps(doc).encode()
        js += b" " * (-len(js) % 4)
        (self.dir / "dots.glb").write_bytes(struct.pack("<5I", 0x46546C67, 2, len(data) - n + len(js), len(js), 0x4E4F534A) + js + data[20 + n:])
        for args in (["info", "dots.glb"], ["repair", "dots.glb", "o.glb", "--res", 64]):
            code, out = self.run_tool(*args)
            self.assertEqual(code, 0, out)
            self.assertIn("skipped 1 group", out)

    @unittest.skipUnless(shutil.which("ffmpeg"), "needs ffmpeg")
    def test_video_goes_next_to_a_folder_with_shell_characters(self):
        names = ["turn%OS%x", "a & b ^ (1)", "çıktı $HOME"] + ([] if os.name == "nt" else ['q"uote`id`', "$(id)"])
        for name in names:
            code, out = self.run_tool("scene", "ball.glb", name, "--width", 65, "--height", 41, "--ss", 1, "--rays", 4, "--seconds", 1, "--fps", 5, "--ffmpeg", shutil.which("ffmpeg"))
            self.assertEqual(code, 0, out)
            self.assertNotIn("not written", out)
            self.assertGreater((self.dir / (name + ".mp4")).stat().st_size, 500, name)
        self.assertEqual(sorted(p.name for p in self.dir.glob("*.mp4")), sorted(n + ".mp4" for n in names))


def run_part():
    """unittest.main(), or with `--part i/n` every n-th test, so that several processes share the work."""
    if "--part" not in sys.argv:
        return unittest.main()
    k = sys.argv.index("--part")
    i, n = map(int, sys.argv[k + 1].split("/"))
    tests = [t for group in unittest.defaultTestLoader.loadTestsFromModule(sys.modules["__main__"]) for t in group]
    sys.exit(not unittest.TextTestRunner().run(unittest.TestSuite(tests[i - 1::n])).wasSuccessful())


if __name__ == "__main__":
    if not TOOL:
        sys.exit(__doc__)
    run_part()
