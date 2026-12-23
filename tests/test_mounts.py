"""Compose and verify the physical module in a directory without lab assets."""

import math
import unittest
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory

from hksop_language import core
from hksop_library import module, mounts

from hksop_creator import build, compose


def example():
    return core.loads((Path(__file__).parents[1] / "tests/fixtures/archived-v1.json").read_text())


def replay(source, output, station=None):
    """Build a pre-v2 fixture to exercise the archived module reader."""
    wish = compose.select(source, station)
    plan = mounts.legacy_solve(wish)
    if plan["state"] != "candidate":
        return dict(plan, station=wish["station"], written=False)
    recipe = mounts.legacy_recipe(wish)
    build._geometry()
    from hksop_creator import mount_cad

    meta = recipe["mapping"]["meta"]["mount"]
    parts = mount_cad.assemble(meta)

    def writer(path):
        mount_cad.write(path, parts)

    result = build._create(recipe, output, writer)
    return dict(
        result,
        state="candidate",
        station=wish["station"],
        written=True,
        settings=plan["settings"],
        blocks=plan["blocks"],
        unverified=plan["unverified"],
    )


class Selection(unittest.TestCase):
    def test_choose_wish_from_outstanding_set(self):
        wish = example()
        source = dict(
            source_sha256=wish["project_sha256"], wishes={"M": wish, "X": dict(wish, station="X")}
        )
        self.assertEqual(compose.select(source, "M"), wish)
        with self.assertRaises(ValueError):
            compose.select(source)
        with self.assertRaises(ValueError):
            compose.select(wish, "X")
        with self.assertRaises(ValueError):
            compose.select(dict(source, state="fail"), "M")
        with self.assertRaises(ValueError):
            compose.select(dict(source, source_sha256="f" * 64), "M")

    def test_no_output_for_unavailable_or_blocked_parts(self):
        with TemporaryDirectory() as tmp:
            for patch in (
                {"live": True},
                {"stock_only": True},
                {"target_mm": [99, 100, 60]},
                {"reserve": {"pitch": 7}},
                {"blocks": {"yaw": "AI21-C-R1"}},
                {"blocks": {"x": "unregistered"}},
            ):
                folder = Path(tmp) / "unused"
                r = compose.compose(dict(example(), **patch), folder)
                self.assertEqual(r["state"], "unknown")
                self.assertFalse(r["written"] or folder.exists())


@unittest.skipUnless(find_spec("OCP"), "CAD extra required")
class ArchivedGeometry(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "module"

    def test_measure_the_returned_face_and_full_xy_assembly(self):
        w = example()
        w["target_mm"][1] += 4
        r = replay(w, self.path)
        g = r["geometry"]["mount"]
        reference = dict(x=-4.25, y=4, yaw=2.5, pitch=-1.5)
        self.assertEqual(r["settings"], reference)
        self.assertEqual(set(g["parts"]), mounts.part_names(mounts.legacy_solve(w)))
        self.assertEqual(g["static_pairs"], math.comb(len(g["parts"]), 2))
        self.assertTrue(all(p["margin_mm"] > 0 for p in g["beam_clearance"]))
        self.assertEqual(g["mounting_offsets_mm"], mounts.HOLES)
        for k, v in reference.items():
            self.assertAlmostEqual(float(g["settings_readback"][k]), v, places=6)
        self.assertLess(math.dist(g["front_center_mm"], w["target_mm"]), 1e-6)
        self.assertLess(math.dist(g["outgoing"], w["outgoing"]), 1e-8)
        self.assertFalse(build.verify(self.path)["manufacturing_released"])
        self.assertEqual(len(list(self.path.iterdir())), 2)
        with self.assertRaises(FileExistsError):
            replay(w, self.path)
        step = self.path / module.STEP_NAME
        step.write_bytes(step.read_bytes() + b" ")
        with self.assertRaisesRegex(ValueError, "binding"):
            build.verify(self.path)

    def test_reversed_and_forward_limits_and_zero_axes(self):
        for j, (x, y, yaw, pitch) in enumerate([(-7, 7, -10, 8), (7, -7, 10, -8), (0, 0, 0, 0)]):
            normal = mounts.surface(-45 + yaw, pitch)
            w = mounts.exact(
                dict(
                    example(),
                    target_mm=[112.5 + x, 100 + y, 75],
                    reserve={},
                    outgoing=mounts.reflect([0, 1, 0], normal),
                )
            )
            r = replay(w, self.path.with_name(str(j)))
            self.assertTrue(r["written"])
            self.assertEqual(r["settings"], dict(x=x, y=y, yaw=yaw, pitch=pitch))
            self.assertLess(math.dist(r["geometry"]["mount"]["outgoing"], w["outgoing"]), 1e-8)

    def test_housing_obstruction_cannot_be_approved_by_the_mapping(self):
        # Reflection fits the face aperture in isolation, but clips the arm.
        w = dict(example(), radius_mm=7, reserve={})
        self.assertEqual(mounts.legacy_solve(w)["state"], "candidate")
        with self.assertRaisesRegex(ValueError, "envelope"):
            replay(w, self.path)
        self.assertFalse(self.path.exists())

    def test_through_seat_and_swapped_insert(self):
        from hksop_creator import mount_cad

        w = mounts.exact(
            dict(
                example(),
                kind="lens",
                reference="custom",
                normal_az_deg=180,
                target_mm=[112.5, 104, 75],
                incident=[1, 0, 0],
                outgoing=[1, 0, 0],
                reserve={},
            )
        )
        r = replay(w, self.path)
        self.assertEqual(
            [b["id"] for b in r["blocks"]], ["Foot50", "SlideY7", "RigidSeat", "Blank25"]
        )
        parts = mount_cad.read(self.path / module.STEP_NAME)
        parts["Blank25"] = mount_cad._pose(parts["Blank25"], (2, 0, 0))
        path = self.path.with_suffix(".step")
        mount_cad.write(path, parts)
        new = self.path.with_name("altered")
        with self.assertRaisesRegex(ValueError, "extent"):
            build.pack(mounts.legacy_recipe(w), path, new)
        self.assertFalse(new.exists())
