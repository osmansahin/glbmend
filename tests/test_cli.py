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


def read_png(path, channels=3):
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
        out.append([tuple(row[x * n:x * n + channels]) for x in range(w)])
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


def read_glb(path):
    data = Path(path).read_bytes()
    n = struct.unpack("<I", data[12:16])[0]
    return json.loads(data[20:20 + n]), data[28 + n:]


def write_glb(path, doc, blob):
    js = json.dumps(doc).encode()
    js += b" " * (-len(js) % 4)
    Path(path).write_bytes(struct.pack("<5I", 0x46546C67, 2, 28 + len(js) + len(blob), len(js), 0x4E4F534A) + js + struct.pack("<2I", len(blob), 0x004E4942) + blob)


def sheet(n, z, x0=0.0):
    """A flat square of n * n * 2 triangles that faces +Z."""
    v = [(x0 + x / n, y / n, z) for y in range(n + 1) for x in range(n + 1)]
    f = []
    for y in range(n):
        for x in range(n):
            a = y * (n + 1) + x
            f += [(a, a + 1, a + n + 2), (a, a + n + 2, a + n + 1)]
    return v, f


class Parts(unittest.TestCase):
    """Commands for files that are good already: parts, compare-geometry, fidelity and raw-topology."""
    setUp, tearDown, run_tool = Cli.setUp, Cli.tearDown, Cli.run_tool

    def assembly(self, path):
        # One part of three pieces with the same material and a fourth with another, drawn twice, and an animation.
        glb(path, [(*sheet(8, 0), 0), (*sheet(8, 0, 1.0), 0), (*sheet(8, 0, 2.0), 0), (*sheet(8, 0, 3.0), 1)], [(0.8, 0.1, 0.1), (0.1, 0.1, 0.8)])
        doc, blob = read_glb(path)
        times = struct.pack("<2f", 0, 1)
        moves = struct.pack("<6f", 0, 0, 0, 0, 5, 0)
        for data, kind, count, more in ((times, "SCALAR", 2, {"min": [0], "max": [1]}), (moves, "VEC3", 2, {})):
            doc["bufferViews"].append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data)})
            doc["accessors"].append({"bufferView": len(doc["bufferViews"]) - 1, "componentType": 5126, "count": count, "type": kind, **more})
            blob += data
        last = len(doc["accessors"])
        doc["buffers"][0]["byteLength"] = len(blob)
        doc["meshes"][0]["name"] = "Levha"
        doc["nodes"] = [{"name": "Ürün \"A\"", "children": [1, 2], "extras": {"kod": 1.50}}, {"name": "Sol kapak", "mesh": 0}, {"name": "Sağ kapak", "mesh": 0, "translation": [0, 0, 2]}]
        doc["animations"] = [{"name": "aç", "channels": [{"sampler": 0, "target": {"node": 1, "path": "translation"}}], "samplers": [{"input": last - 2, "output": last - 1}]}]
        write_glb(path, doc, blob)

    def test_parts_joins_and_keeps_names_and_animation(self):
        self.assembly(self.dir / "a.glb")
        code, out = self.run_tool("parts", "a.glb", "b.glb", "--report", "r.json")
        self.assertEqual(code, 0, out)
        report = json.loads((self.dir / "r.json").read_text("utf-8"))
        self.assertEqual(report["draw_calls"], [8, 4])
        self.assertEqual([p["name"] for p in report["parts"]], ["Sağ kapak", "Sol kapak"])
        self.assertEqual(report["triangles"][0], 2 * 4 * 128)
        self.assertLess(report["triangles"][1], 1024 / 4)  # flat; the border between the two colours stays as it is
        self.assertLess(report["deviation_percent"], 0.01)
        was, old = read_glb(self.dir / "a.glb")
        doc, blob = read_glb(self.dir / "b.glb")
        self.assertEqual(doc["nodes"], was["nodes"])
        self.assertEqual(doc["animations"][0]["name"], "aç")
        sampler = doc["animations"][0]["samplers"][0]
        for key, size in (("input", 8), ("output", 24)):
            def data(d, b):
                v = d["bufferViews"][d["accessors"][d["animations"][0]["samplers"][0][key]]["bufferView"]]
                return b[v["byteOffset"]:v["byteOffset"] + v["byteLength"]]
            self.assertEqual(data(doc, blob), data(was, old))
            self.assertEqual(len(data(doc, blob)), size)
        self.assertEqual(len(doc["accessors"]), 2 * 2 + 2)  # nothing unused is left
        self.assertEqual(doc["buffers"][0]["byteLength"], len(blob))
        code, out = self.run_tool("compare-geometry", "a.glb", "b.glb", "--max-percent", 0.01)
        self.assertEqual(code, 0, out)

    def test_parts_without_simplification_keeps_every_triangle(self):
        self.assembly(self.dir / "a.glb")
        code, out = self.run_tool("parts", "a.glb", "b.glb", "--max-error", 0)
        self.assertEqual(code, 0, out)
        doc, _ = read_glb(self.dir / "b.glb")
        self.assertEqual(sum(doc["accessors"][p["indices"]]["count"] for p in doc["meshes"][0]["primitives"]), 4 * 128 * 3)

    def test_parts_looks(self):
        self.assembly(self.dir / "a.glb")
        code, out = self.run_tool("parts", "a.glb", "b.glb", "--look", "*=rubber", "--look", "S*kapak=paint,#ff0000", "--look", "Vida*=steel")
        self.assertEqual(code, 0, out)
        self.assertIn("no part is called Vida*", out)
        doc, _ = read_glb(self.dir / "b.glb")
        self.assertEqual([m["name"] for m in doc["materials"]], ["paint"])
        pbr = doc["materials"][0]["pbrMetallicRoughness"]
        self.assertEqual(pbr["baseColorFactor"], [1, 0, 0, 1])
        self.assertEqual(pbr["metallicFactor"], 0)
        for look, text in (("Levha", "part=material"), ("Levha=gold-plate", "known are"), ("Levha=paint,red", "#e5501e")):
            code, out = self.run_tool("parts", "a.glb", "c.glb", "--look", look)
            self.assertEqual(code, 1, out)
            self.assertIn(text, out)
            self.assertFalse((self.dir / "c.glb").exists())

    def test_parts_hidden_from_outside(self):
        glb(self.dir / "a.glb", [(*sphere(), None)])
        doc, blob = read_glb(self.dir / "a.glb")
        doc["nodes"] = [{"name": "case", "mesh": 0}, {"name": "core", "mesh": 0, "scale": [0.5, 0.5, 0.5]}, {"name": "knob", "mesh": 0, "scale": [0.2, 0.2, 0.2], "translation": [0, 0.5, 0]}]
        doc["scenes"][0]["nodes"] = [0, 1, 2]
        write_glb(self.dir / "a.glb", doc, blob)
        code, out = self.run_tool("parts", "a.glb", "b.glb", "--drop-hidden")
        self.assertEqual(code, 0, out)
        self.assertIn("not visible from outside: core", out)
        doc, _ = read_glb(self.dir / "b.glb")
        self.assertEqual([("mesh" in n) for n in doc["nodes"]], [True, False, True])
        code, out = self.run_tool("parts", "a.glb", "b.glb")
        self.assertNotIn("not visible", out)

    def test_parts_refuses_what_it_cannot_read(self):
        glb(self.dir / "a.glb", [(*sphere(), None)])
        raw = (self.dir / "a.glb").read_bytes()
        doc, blob = read_glb(self.dir / "a.glb")
        def changed(edit):
            d = json.loads(json.dumps(doc))
            edit(d)
            return lambda p: write_glb(p, d, blob)
        cases = {
            "short": lambda p: p.write_bytes(raw[:len(raw) // 2]), "empty": lambda p: p.write_bytes(b""), "text": lambda p: p.write_bytes(b"solid part" * 9),
            "json": lambda p: p.write_bytes(raw[:60] + b"}" + raw[61:]),
            "index": changed(lambda d: d["accessors"][0].update(count=3)), "range": changed(lambda d: d["accessors"][0].update(count=10 ** 9)),
            "view": changed(lambda d: d["accessors"][0].update(bufferView=77)), "mesh": changed(lambda d: d["nodes"][0].update(mesh=5)),
            "loop": changed(lambda d: d["nodes"][0].update(children=[0])), "outside": changed(lambda d: d["buffers"][0].update(uri="x.bin")),
            "packed": changed(lambda d: d.update(extensionsUsed=["KHR_draco_mesh_compression"])), "nothing": changed(lambda d: d["nodes"][0].pop("mesh")),
        }
        for name, make in cases.items():
            make(self.dir / (name + ".glb"))
            code, out = self.run_tool("parts", name + ".glb", "o.glb")
            self.assertEqual(code, 1, (name, out))
            self.assertIn("error", out)
            self.assertFalse((self.dir / "o.glb").exists(), name)
        code, out = self.run_tool("parts", "a.glb", "a.glb")
        self.assertIn("also an input", out)

    def test_cutout(self):
        # A ring with a shadow on a background that gets darker downwards, then a busy background.
        def ring(x, y):
            d = math.hypot(x - 100, y - 90)
            if 30 < d < 60:
                return (190, 60, 40, 255)
            light = (240 - 0.2 * y) * (1 - 0.35 * math.exp(-((x - 100) / 50) ** 2 - ((y - 155) / 14) ** 2))
            return (int(light),) * 3 + (255,)
        png(self.dir / "photo.png", 200, ring)
        code, out = self.run_tool("cutout", "photo.png", "cut.png", "--strict")
        self.assertEqual(code, 0, out)
        self.assertIn("1 openings", out)
        alpha = [[p[3] for p in row] for row in read_png(self.dir / "cut.png", 4)]
        want = [[255 if 30 < math.hypot(x - 100, y - 90) < 60 else 0 for x in range(200)] for y in range(200)]
        wrong = sum((a > 127) != (b > 127) for r, s in zip(alpha, want) for a, b in zip(r, s))
        self.assertLess(wrong, 300)  # of 40,000; the outlines are 565 pixels long
        code, out = self.run_tool("cutout", "photo.png", "full.png", "--no-holes")
        self.assertGreater(read_png(self.dir / "full.png", 4)[90][100][3], 200)
        png(self.dir / "busy.png", 200, lambda x, y: ((x * 37 + y * 91) % 256, (x * 13 + y * 7) % 256, (x * y) % 256, 255))
        for name, text in (("busy.png", "not plain"), ("cut.png", "has a mask")):
            code, out = self.run_tool("cutout", name, "o.png")
            self.assertEqual(code, 1, out)
            self.assertIn(text, out)
            self.assertFalse((self.dir / "o.png").exists())
        png(self.dir / "blank.png", 200, lambda x, y: (240, 240, 240, 255))
        self.assertIn("nothing stands out", self.run_tool("cutout", "blank.png", "o.png")[1])

    def test_hard_surface(self):
        glb(self.dir / "ball.glb", [(*sphere(), None)])
        code, out = self.run_tool("repair", "ball.glb", "round.glb", "--res", "96", "--hard-surface", "0.6")
        self.assertEqual(code, 0, out)
        self.assertRegex(out, r"0 planes, 0 cylinders, 0 cones and 1 balls")
        for wrong in (("--hard-surface", "20"), ("--hard-edges", "200")):
            code, out = self.run_tool("repair", "ball.glb", "x.glb", "--res", "96", *wrong)
            self.assertEqual(code, 1, out)
            self.assertFalse((self.dir / "x.glb").exists())

    def test_compare_geometry_sees_a_tiny_loss(self):
        v, f = sphere()
        top = max(range(len(v)), key=lambda i: v[i][1])
        v2 = list(v)
        v2[top] = (v[top][0], v[top][1] + 0.05, v[top][2])
        glb(self.dir / "a.glb", [(v2, f, None)])
        glb(self.dir / "b.glb", [(v, f, None)])
        for args, want in ((["a.glb", "a.glb", "--max-percent", 0.0001, "--preserve-components"], 0), (["a.glb", "b.glb", "--max-percent", 1], 3), (["b.glb", "a.glb", "--max-percent", 1], 3), (["a.glb", "b.glb"], 1)):
            code, out = self.run_tool("compare-geometry", *args)
            self.assertEqual(code, want, out)
        code, out = self.run_tool("compare-geometry", "a.glb", "b.glb", "--max-percent", 1)
        row = json.loads(next(x[9:] for x in out.splitlines() if x.startswith("GEOMETRY ")))
        self.assertGreater(row["source_to_candidate_max"], 0.04)

    def test_fidelity_names_what_would_be_lost(self):
        glb(self.dir / "plain.glb", [(*sphere(), None)])
        doc, blob = read_glb(self.dir / "plain.glb")
        def case(name, edit):
            d = json.loads(json.dumps(doc))
            edit(d)
            write_glb(self.dir / (name + ".glb"), d, blob)
            code, out = self.run_tool("fidelity", name + ".glb")
            rows = [json.loads(x[9:]) for x in out.splitlines() if x.startswith("FIDELITY ")]
            return code, rows[0] if rows else None
        self.assertEqual(case("same", lambda d: None)[0], 0)
        for name, edit, reason in (("two", lambda d: (d["nodes"].append({"mesh": 0}), d["scenes"][0]["nodes"].append(1)), "scene_hierarchy_or_instances"), ("moved", lambda d: d["nodes"][0].update(translation=[1, 0, 0]), "authored_node_transform"),
                                   ("painted", lambda d: (d.update(materials=[{}]), d["meshes"][0]["primitives"][0].update(material=0)), "authored_material_or_texture")):
            code, row = case(name, edit)
            self.assertEqual(code, 3, name)
            self.assertIn(reason, row["reasons"])
        for name, edit in (("version", lambda d: d["asset"].pop("version")), ("size", lambda d: d["buffers"][0].update(byteLength=10 ** 7)), ("partial", lambda d: d["accessors"][1].update(count=2))):
            self.assertEqual(case(name, edit)[0], 1, name)
        for command in ("repair", "color", "finish"):
            extra = [] if command == "repair" else ["--ref", "ref.png,270"]
            code, out = self.run_tool(command, "two.glb", os.path.join("never", "o.glb"), "--fidelity-guard", *extra)
            self.assertEqual(code, 3, out)
            self.assertFalse((self.dir / "never").exists())

    def test_raw_topology(self):
        p = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (-1, 0, 0), (0, -1, 0), (0, 0, -1)]
        for name, v, f, want in (("single", p, [(0, 1, 2)], (3, 0, 0, 0, 0)), ("same winding", p, [(0, 1, 2), (0, 1, 3)], (4, 0, 1, 0, 0)), ("pinch", p, [(0, 1, 2), (0, 4, 5)], (6, 0, 0, 1, 0)), ("three at an edge", p, [(0, 1, 2), (1, 0, 3), (0, 1, 6)], (6, 1, 0, 0, 0)),
                                 ("no area", p, [(0, 0, 2), (0, 1, 4), (0, 1, 2)], (3, 0, 0, 0, 2)), ("closed", p, [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)], (0, 0, 0, 0, 0)), ("seam", p + [(0, 0, 0)], [(0, 1, 2), (7, 4, 5)], (6, 0, 0, 0, 0))):
            glb(self.dir / "t.glb", [(v, f, None)])
            code, out = self.run_tool("raw-topology", "t.glb")
            self.assertEqual(code, 0, out)
            row = json.loads(out.splitlines()[0])["primitives"][0]
            self.assertEqual(tuple(row[k] for k in ("open_edges", "nonmanifold_edges", "inconsistent_edges", "disconnected_fans", "degenerate")), want, name)
        glb(self.dir / "t.glb", [(p, [(0, 1, 99)], None)])
        self.assertEqual(self.run_tool("raw-topology", "t.glb")[0], 1)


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
