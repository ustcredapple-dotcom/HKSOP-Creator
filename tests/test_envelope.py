import importlib.util
import tempfile
import unittest
from pathlib import Path


@unittest.skipUnless(importlib.util.find_spec("OCP"), "Requires the CAD extra")
class Envelope(unittest.TestCase):
    def test_boxes(self):
        from hksop_creator import cad, envelope

        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "source.step"
            out = Path(tmp) / "ref.step"
            cad.demo(src, 62.5)
            before = envelope.measure(src)
            info = envelope.write(src, out)
            self.assertEqual(info["solids"], before["solids"])
            self.assertNotEqual(info["source_sha256"], info["sha256"])
            self.assertFalse(info["placement_allowed"])
            self.assertFalse(info["manufacturing_released"])
            with self.assertRaises(FileExistsError):
                envelope.write(src, out)
