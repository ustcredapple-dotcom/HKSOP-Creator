import importlib.util
import tempfile
import unittest
from pathlib import Path

from hksop_library import kit_files


@unittest.skipUnless(importlib.util.find_spec("OCP"), "Requires CAD extra")
class Assembly(unittest.TestCase):
    def test_original_and_bad_transform(self):
        from hksop_creator import cad, kit_build

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            demo = folder / "demo.step"
            cad.demo(demo, 62.5)
            row = dict(
                id="fixture",
                instance=1,
                sha256=kit_files.digest(demo),
                source_solids=13,
                poses=[
                    dict(
                        transform=[1, 0, 0, 4, 0, 1, 0, 2, 0, 0, 1, 1],
                        pairs=[[i, i] for i in range(13)],
                    )
                ],
            )
            doc = dict(occurrences=[row], cylinders={}, targets=[{}] * 13)
            parts, bindings, bad = kit_build._assemble(doc, {row["sha256"]: demo})
            self.assertEqual(len(parts), 13)
            self.assertFalse(bad)
            self.assertEqual(list(bindings.values()), list(range(13)))
            with self.assertRaises(ValueError):
                kit_build._pose(next(iter(parts.values())), [2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0])
            parts, _, bad = kit_build._assemble(doc, {})
            self.assertFalse(parts)
            self.assertIn(row["sha256"], bad)

    def test_nonfabrication_geometry(self):
        import math

        from hksop_creator import cad, kit_build

        optic = kit_build._blank(dict(radius_mm=12.7, length_mm=6, base=[0, 0, 0], axis=[0, 1, 0]))
        self.assertAlmostEqual(cad.volume(optic), math.pi * 12.7**2 * 6, places=5)
