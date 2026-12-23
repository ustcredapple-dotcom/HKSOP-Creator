"""Every station receives an explicit outcome even without a local CAD library."""

import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from hksop_language import core
from hksop_library import controls
from hksop_library import handoff as protocol

from hksop_creator import handoff


class Batch(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(TemporaryDirectory()))
        self.enterContext(patch.dict(os.environ, {"HKSOP_HOME": str(root)}, clear=True))
        self.folder = root / "output"
        wish = core.loads((Path(__file__).parents[1] / "docs/examples/mount-wish.json").read_text())
        key = wish["project_sha256"]
        unknown = dict(
            format=controls.WISH,
            project_sha256=key,
            station="Other",
            missing="No verified detector face",
            kind="camera",
        )
        self.req = protocol.batch(key, {"M": wish, "Other": unknown})

    def test_create_verify_and_missing_assets(self):
        result = handoff.create(self.req, self.folder)
        self.assertEqual(set(result["jobs"]), {"M", "Other"})
        self.assertEqual(result["jobs"]["M"]["state"], "model_unavailable")
        self.assertEqual(result["jobs"]["M"]["controls"], [controls.LX, controls.C0, controls.UP])
        self.assertEqual(result["jobs"]["Other"]["state"], "needs_design")
        self.assertEqual({v.name for v in self.folder.iterdir()}, {protocol.ANSWER, protocol.QUEUE})
        self.assertEqual(result, handoff.verify(self.req, self.folder))
        with self.assertRaises(FileExistsError):
            handoff.create(self.req, self.folder)
        result["jobs"].pop("Other")
        (self.folder / protocol.ANSWER).write_text(core.dumps(result))
        with self.assertRaises(ValueError):
            handoff.verify(self.req, self.folder)

    def test_damaged_asset_is_local_to_its_station(self):
        with patch("hksop_creator.compose.compose", side_effect=ValueError("Wrong source asset")):
            result = handoff.create(self.req, self.folder)
        self.assertIn("Wrong source", result["jobs"]["M"]["reason"])
        self.assertFalse(result["jobs"]["M"]["installed"])
        self.assertEqual(result["jobs"]["Other"]["state"], "needs_design")

    def test_foreign_project_or_extra_file(self):
        handoff.create(self.req, self.folder)
        with self.assertRaises(ValueError):
            handoff.verify(dict(self.req, project_sha256="a" * 64), self.folder)
        (self.folder / "foreign.step").write_bytes(b"wrong")
        with self.assertRaises(ValueError):
            handoff.verify(self.req, self.folder)
