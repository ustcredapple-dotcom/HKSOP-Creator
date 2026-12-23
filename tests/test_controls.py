"""The public CLI and Python entry point cannot synthesize substitute controls."""

import json
import os
import subprocess
import sys
import unittest
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from hksop_language import core
from hksop_library import controls, review

from hksop_creator import build, compose

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "docs/examples/mount-wish.json"


class CreateCustomize(unittest.TestCase):
    def setUp(self):
        self.w = core.loads(EXAMPLE.read_text())
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "review"
        env = os.environ.copy()
        env.pop("HKSOP_LIBRARY", None)
        env["HKSOP_HOME"] = temp.name
        self.enterContext(patch.dict(os.environ, env, clear=True))

    def test_no_substitute_without_the_originals_even_for_v1(self):
        for version in ("HKSOP-MountWish/1", controls.WISH):
            w = dict(self.w, format=version)
            r = compose.compose(w, self.path)
            self.assertEqual(
                [b["id"] for b in r["blocks"]], [controls.LX, controls.C0, controls.UP]
            )
            self.assertIn("Library", r["reason"])
            self.assertFalse(r["written"] or self.path.exists())
        for axis, key in (("x", "SlideX7"), ("yaw", "Turn10"), ("pitch", "Tilt8")):
            r = compose.compose(dict(self.w, blocks={axis: key}), self.path)
            self.assertIn(key, r["reason"])
            self.assertFalse(r["written"])

    def test_cli_names_agree_and_do_not_write_a_placeholder(self):
        for name in ("compose", "create-customize"):
            call = subprocess.run(
                [sys.executable, "-B", "-m", "hksop_creator", name, str(EXAMPLE), str(self.path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(call.returncode, 1, call.stderr)
            data = json.loads(call.stdout)
            self.assertEqual((data["state"], data["written"]), ("unknown", False))
            self.assertFalse(self.path.exists())

    def test_unbound_wish_or_invalid_library(self):
        p = compose.select({"wishes": {"M": self.w}, "source_sha256": self.w["project_sha256"]})
        self.assertEqual(p, self.w)
        with self.assertRaisesRegex(ValueError, "absolute"):
            compose.compose(self.w, self.path, library=Path("relative"))
        with self.assertRaisesRegex(ValueError, "Wrong station"):
            compose.compose(self.w, self.path, "N")
        self.assertFalse(self.path.exists())


@unittest.skipUnless(
    find_spec("OCP") and os.environ.get("HKSOP_CAD_TEST_LIBRARY"),
    "Optional original CAD pack required",
)
class OriginalCAD(unittest.TestCase):
    def test_loaded_round_trip_and_held_through_screw(self):
        root = Path(os.environ["HKSOP_CAD_TEST_LIBRARY"])
        with TemporaryDirectory() as tmp:
            folder = Path(tmp) / "model"
            result = compose.compose(core.loads(EXAMPLE.read_text()), folder, library=root)
            self.assertTrue(result["written"])
            self.assertEqual(result["geometry"]["solid_count"], 66)
            self.assertFalse(result["placement_allowed"])
            doc = review.read(folder)
            self.assertEqual(doc["step"], result["step"])
            verify = build.verify(folder, library=root)
            self.assertTrue(verify["geometry"]["model_verified"])
            self.assertEqual(verify["state"], "blocked")
            unknown = verify["geometry"]["uncertain_contacts"]
            pairs = {frozenset(row["parts"]) for row in unknown}
            self.assertIn(frozenset(("S5-12", "S5-29")), pairs)
            self.assertIn(frozenset(("S5-15", "S5-16")), pairs)
            for row in unknown:
                self.assertGreaterEqual(min(row["forward_mm3"], row["reverse_mm3"]), 0)
            for row in verify["geometry"]["holder_internal_overlaps"]:
                self.assertNotIn(frozenset(row["parts"]), pairs)
            contacts = verify["geometry"]["collisions"]
            self.assertTrue(any("LX7_base" in row["parts"] for row in contacts))
            (seat,) = [row for row in contacts if "S5-21" in row["parts"]]
            self.assertAlmostEqual(seat["common_mm3"], 0.547059, places=5)
            with (folder / review.STEP).open("ab") as stream:
                stream.write(b" ")
            with self.assertRaisesRegex(ValueError, "binding"):
                build.verify(folder, library=root)
