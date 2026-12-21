"""Check package and geometry independently of the Layer checkout."""

import importlib.util
import tempfile
import unittest
from itertools import combinations
from pathlib import Path

from hksop_language import api, core, matrix
from hksop_library import module

from hksop_creator import build

RECIPE = Path(__file__).parents[1] / "hksop_creator/pair.json"


class Recipe(unittest.TestCase):
    def test_typed_boundary(self):
        data = core.loads(RECIPE.read_text())
        doc = matrix.document(data["mapping"])
        module.validate_layout(doc, data["layout"])
        doc["constraints"] = [
            dict(lhs="O." + k, cmp="==", rhs=0, use="target") for k in ("dx", "dh", "da", "db")
        ]
        result = api.run("solve", doc)
        self.assertEqual(result["witness"], dict(yaw1=-50, pitch1=20, yaw2=50, pitch2=-20))


@unittest.skipUnless(importlib.util.find_spec("OCP"), "Install the cad extra to exercise STEP")
class Solids(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.dest = self.root / "pair"
        self.report = build.demo(self.dest)
        self.step = self.dest / module.STEP_NAME

    def test_geometry_and_ports(self):
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
        from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
        from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
        from OCP.TopoDS import TopoDS

        from hksop_creator import cad

        shape = cad.read(self.step)
        parts = list(cad.shapes(shape, TopAbs_SOLID))
        self.assertEqual(len(parts), 13)
        for a, b in combinations(parts, 2):
            intersection = BRepAlgoAPI_Common(a, b)
            self.assertTrue(intersection.IsDone())
            self.assertLess(abs(cad.volume(intersection.Shape())), 1e-6)
        holes = set()
        faces = {}
        cast = getattr(TopoDS, "Face", None) or TopoDS.Face_s
        for face in cad.shapes(shape, TopAbs_FACE):
            surface = BRepAdaptor_Surface(cast(face))
            if surface.GetType() == GeomAbs_Cylinder:
                c = surface.Cylinder()
                if abs(c.Radius() - 3.3) < 1e-6:
                    holes.add(tuple(round(q, 5) for q in c.Location().Coord()[:2]))
            if surface.GetType() == GeomAbs_Plane:
                plane = surface.Plane()
                x, y, z = plane.Location().Coord()
                if abs(abs(x) - 50) + abs(y) + abs(z - 62.5) < 1e-6:
                    faces[round(x)] = plane.Axis().Direction().Coord()
        data = module.read(self.dest)["document"]["meta"]["layout"]
        self.assertEqual(holes, set(map(tuple, data["holes_mm"])))
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
        from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

        # After seating the base, reserve a vertical tool corridor over every hole.
        for x, y in holes:
            tool = BRepPrimAPI_MakeCylinder(
                gp_Ax2(gp_Pnt(x, y, 8.01), gp_Dir(0, 0, 1)), 7, 110
            ).Shape()
            self.assertLess(abs(cad.volume(BRepAlgoAPI_Common(tool, shape).Shape())), 1e-6)
        incoming = data["ports"]["I"]["direction"] + [0]
        self.assertEqual(set(faces), {-50, 50})
        for x in (-50, 50):
            n = faces[x]
            dot = sum(i * j for i, j in zip(incoming, n, strict=True))
            incoming = [a - 2 * dot * b for a, b in zip(incoming, n, strict=True)]
            expected = [1, 0, 0] if x < 0 else data["ports"]["O"]["direction"] + [0]
            for a, b in zip(incoming, expected, strict=True):
                self.assertAlmostEqual(a, b)

    def test_two_files_keep_original_geometry(self):
        self.assertEqual(
            sorted(x.name for x in self.dest.iterdir()), ["mapping.json", "module.step"]
        )
        other = self.root / "copy"
        report = build.pack(core.loads(RECIPE.read_text()), self.step, other)
        self.assertEqual(report["step"], self.report["step"])
        self.assertFalse(build.verify(other)["manufacturing_released"])
        with self.assertRaises(FileExistsError):
            build.demo(other)
        self.step.write_bytes(self.step.read_bytes().replace(b"Author", b"Change"))
        with self.assertRaisesRegex(ValueError, "mismatch"):
            module.read(self.dest)

    def test_invalid_geometry_leaves_no_partial_pair(self):
        recipe = core.loads(RECIPE.read_text())
        other = self.root / "invalid"
        recipe["layout"]["size_mm"] = [120, 50]
        with self.assertRaisesRegex(ValueError, "envelope"):
            build.pack(recipe, self.step, other)
        self.assertFalse(other.exists())
        other = self.root / "75"
        r = build.demo(other, "75")
        self.assertEqual(r["module"]["id"], "Pair750")
        self.assertAlmostEqual(r["geometry"]["bounds_mm"][1][-1], 93)
        self.assertEqual(module.read(other)["document"]["meta"]["layout"]["height_mm"], 75)
