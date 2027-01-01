"""Converts small STEP files made on the spot. Needs the package cadquery-ocp, without it nothing runs.

usage: python tests/test_step2glb.py
"""
import importlib.util
import json
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "tools" / "step2glb.py"
HAVE = importlib.util.find_spec("OCP") is not None


def write_step(path, build, unit="MM"):
    """build(shape tool, colour tool) fills the document."""
    from OCP.Interface import Interface_Static
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    XCAFDoc_DocumentTool.SetLengthUnit_s(doc, 0.001)
    build(XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()), XCAFDoc_DocumentTool.ColorTool_s(doc.Main()))
    w = STEPCAFControl_Writer()
    Interface_Static.SetCVal_s("write.step.unit", unit)
    w.Transfer(doc)
    w.Write(str(path))


def plate():
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

    return BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(80.0, 40.0, 10.0).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(40, 20, -1), gp_Dir(0, 0, 1)), 12.0, 12.0).Shape()).Shape()


def named(label, name):
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name

    TDataStd_Name.Set_s(label, TCollection_ExtendedString(name, True))
    return label


@unittest.skipUnless(HAVE, "needs cadquery-ocp")
class Step(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def convert(self, *args):
        r = subprocess.run([sys.executable, str(SCRIPT), *map(str, args)], cwd=self.dir, capture_output=True, encoding="utf-8", timeout=120)
        row = next((json.loads(x) for x in r.stdout.splitlines() if x.startswith("{")), None)
        return r.returncode, row, r.stdout + r.stderr

    def doc(self, name):
        data = (self.dir / name).read_bytes()
        return json.loads(data[20:20 + struct.unpack("<I", data[12:16])[0]])

    def test_a_single_part(self):
        # What a CAD program writes for one part: no assembly in the file.
        write_step(self.dir / "p.step", lambda s, c: named(s.AddShape(plate(), False), "Plaka"))
        code, row, out = self.convert("p.step", "p.glb", "--report", "r.json", "--strict")
        self.assertEqual(code, 0, out)
        self.assertEqual((row["parts"], row["solids"], row["faces"], row["warnings"]), (1, 1, 7, []))
        for got, want in zip(row["size_mm"], (80, 40, 10)):
            self.assertAlmostEqual(got, want, places=2)
        self.assertLessEqual(row["surface_deviation_max_mm"], row["tolerance_mm"])
        self.assertEqual(json.loads((self.dir / "r.json").read_text("utf-8")), row)
        doc = self.doc("p.glb")
        self.assertEqual([n["name"] for n in doc["nodes"]], ["Plaka"])
        a = doc["accessors"][doc["meshes"][0]["primitives"][0]["attributes"]["POSITION"]]
        size = [h - l for h, l in zip(a["max"], a["min"])]  # metres, Y up
        for got, want in zip(size, (0.080, 0.010, 0.040)):
            self.assertAlmostEqual(got, want, places=5)
        self.assertEqual(doc["materials"][0]["pbrMetallicRoughness"]["metallicFactor"], 0)

    def test_an_assembly_with_colours_and_repeated_parts(self):
        from OCP.gp import gp_Trsf, gp_Vec
        from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
        from OCP.TopLoc import TopLoc_Location
        from OCP.XCAFDoc import XCAFDoc_ColorType

        def build(shapes, colours):
            top = named(shapes.NewShape(), "Ürün")
            part = named(shapes.AddShape(plate(), False), "Çelik levha")
            colours.SetColor(part, Quantity_Color(1.0, 0.0, 0.0, Quantity_TOC_sRGB), XCAFDoc_ColorType.XCAFDoc_ColorSurf)
            for k in range(3):
                move = gp_Trsf()
                move.SetTranslation(gp_Vec(0, 0, 20.0 * k))
                named(shapes.AddComponent(top, part, TopLoc_Location(move)), f"Levha {k + 1}")
            shapes.UpdateAssemblies()

        write_step(self.dir / "a.step", build)
        code, row, out = self.convert("a.step", "a.glb")
        self.assertEqual(code, 0, out)
        self.assertEqual((row["parts"], row["different_parts"], row["colours"]), (3, 1, 1))
        self.assertAlmostEqual(row["size_mm"][2], 50, places=2)
        doc = self.doc("a.glb")
        self.assertEqual([n["name"] for n in doc["nodes"]], ["Ürün", "Levha 1", "Levha 2", "Levha 3"])
        self.assertEqual(doc["meshes"][0]["name"], "Çelik levha")
        self.assertEqual([round(v, 3) for v in doc["materials"][0]["pbrMetallicRoughness"]["baseColorFactor"]], [1, 0, 0, 1])

    def test_inches_become_metres(self):
        write_step(self.dir / "p.step", lambda s, c: s.AddShape(plate(), False), "INCH")
        code, row, out = self.convert("p.step", "p.glb")
        self.assertEqual(code, 0, out)
        self.assertAlmostEqual(row["size_mm"][0], 80, places=2)

    def test_loose_surfaces_next_to_a_solid(self):
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
        from OCP.gp import gp_Dir, gp_Pln, gp_Pnt

        def build(shapes, colours):
            shapes.AddShape(plate(), False)
            shapes.AddShape(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, 60), gp_Dir(0, 0, 1)), -200.0, 200.0, -200.0, 200.0).Face(), False)

        write_step(self.dir / "p.step", build)
        code, row, out = self.convert("p.step", "p.glb")
        self.assertEqual(code, 0, out)
        self.assertEqual((row["parts"], row["left_out_surfaces"]), (1, 1))
        self.assertAlmostEqual(row["size_mm"][0], 80, places=2)
        code, row, out = self.convert("p.step", "p.glb", "--surfaces")
        self.assertEqual((row["parts"], row["left_out_surfaces"]), (2, 0))

    def test_what_is_no_step_file(self):
        (self.dir / "a.step").write_bytes(b"solid nothing")
        (self.dir / "b.SLDPRT").write_bytes(b"\xd0\xcf\x11\xe0" * 100)
        (self.dir / "c.step").write_text("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n")
        for name, text in (("a.step", "not a STEP file"), ("b.SLDPRT", "saved as STEP"), ("c.step", "error"), ("none.step", "none.step")):
            code, _, out = self.convert(name, "o.glb")
            self.assertEqual(code, 1, (name, out))
            self.assertIn(text, out)
            self.assertFalse((self.dir / "o.glb").exists())


if __name__ == "__main__":
    unittest.main()
