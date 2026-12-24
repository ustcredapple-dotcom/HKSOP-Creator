import importlib.util
import unittest
from collections import Counter

from hksop_creator import post_hardware as post

PIN = "metric-m1-post-pin-d2x8"
CAP = "metric-m1-post-m4x14"
BOARD = "hardware-iso4762-m6x12"
POST = "0000_custom-post-metric-25mm-m1_1_0"
PLATE = "0001_custom-test_1_0"
SPECS = {
    BOARD: dict(shape="cap", diameter=6, length=12, head_diameter=10, head_height=6),
    CAP: dict(shape="cap", diameter=4, length=14, head_diameter=7, head_height=4),
    PIN: dict(shape="dowel", diameter=2, length=8),
}
BOM = {BOARD: 4, CAP: 1, PIN: 2}


@unittest.skipUnless(importlib.util.find_spec("OCP"), "Requires CAD extra")
class PostHardware(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
        from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

        def box(z, h):
            return BRepPrimAPI_MakeBox(gp_Pnt(-17.5, -17.5, z), 35, 35, h).Shape()

        def cyl(x, y, z, r, h):
            return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), gp_Dir(0, 0, 1)), r, h).Shape()

        def cut(s, *args):
            return BRepAlgoAPI_Cut(s, cyl(*args)).Shape()

        support = box(-10, 10)
        stem = BRepAlgoAPI_Fuse(box(0, 6), cyl(0, 0, 6, 12.5, 19)).Shape()
        for x in (-12.5, 12.5):
            for y in (-12.5, 12.5):
                stem = cut(stem, x, y, -1, 3.2, 8)
                support = cut(support, x, y, -11, 2.5, 12)
        cls.support = support
        adapter = box(25, 12)
        for y in (-5, 5):
            stem = cut(stem, 0, y, 20.8, 1.005, 5)
            adapter = cut(adapter, 0, y, 24, 1.005, 5.2)
        cls.stem = cut(stem, 8.5, 0, 17, 1.65, 9)
        cls.no_seat = cut(adapter, 8.5, 0, 24, 2.15, 14)
        cls.adapter = cut(cls.no_seat, 8.5, 0, 33, 4.125, 5)
        cls.plate = cut(box(25, 6), 8.5, 0, 24, 2.15, 8)
        for y in (-5, 5):
            cls.plate = cut(cls.plate, 0, y, 24, 1.005, 8)

    def test_exact_bom_and_depth(self):
        original = dict(BOM)
        requests, evidence = post.plan({}, {POST: self.stem, PLATE: self.adapter}, original, SPECS)
        self.assertEqual(original, BOM)
        self.assertEqual(Counter(q["id"] for q in requests), BOM)
        self.assertFalse(evidence["unresolved"])
        for req in requests:
            self.assertEqual(req["axis"], [0, 0, 1])
            self.assertEqual(req["base"][2], {PIN: 21, BOARD: -6, CAP: 19}[req["id"]])
            if req["id"] == BOARD:
                self.assertIn("板厚", req["note"])
            else:
                self.assertEqual(req["hosts"], [POST, PLATE])

    def test_lateral_post_must_have_receiver(self):
        from hksop_creator.kit_build import _pose

        def turn(s):
            return _pose(s, [0, 0, 1, 0, 0, 1, 0, 0, -1, 0, 0, 80])

        parts = {POST: turn(self.stem), PLATE: turn(self.adapter)}
        req, _ = post.plan({}, parts, BOM, SPECS)
        self.assertEqual(Counter(q["id"] for q in req), {PIN: 2, CAP: 1})
        parts["0002_custom-part_1_0"] = turn(self.support)
        req, _ = post.plan({}, parts, BOM, SPECS)
        self.assertEqual(Counter(q["id"] for q in req), BOM)
        for entry in req:
            self.assertEqual(entry["axis"], [1, 0, 0])
            self.assertEqual(len(entry["hosts"]), 2)

    def test_reject_missing_offset_oversize_or_deep(self):
        from hksop_creator.kit_build import _pose

        offset = _pose(self.adapter, [1, 0, 0, 0.1, 0, 1, 0, 0, 0, 0, 1, 0])
        req, _ = post.plan({}, {POST: self.stem, PLATE: offset}, BOM, SPECS)
        self.assertEqual(Counter(q["id"] for q in req), {BOARD: 4})
        req, _ = post.plan({}, {POST: self.stem, PLATE: self.no_seat}, BOM, SPECS)
        self.assertNotIn(CAP, {q["id"] for q in req})
        oversized = {PIN: dict(SPECS[PIN], length=10), CAP: dict(SPECS[CAP], length=18)}
        req, _ = post.plan({}, {POST: self.stem, PLATE: self.adapter}, BOM, oversized)
        self.assertFalse(req)
        req, _ = post.plan({}, {POST: self.stem}, {"hardware-m6-board-length-select": 4}, {})
        self.assertFalse(req)

    def test_shim_changes_grip_and_pin_length(self):
        from hksop_creator.kit_build import _pose

        move = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 6]
        shim = "0002_custom-ps25-s6-r1_1_0"
        parts = {POST: self.stem, PLATE: _pose(self.adapter, move), shim: self.plate}
        hp, hc = "metric-m1-post-pin-d2x14", "metric-m1-post-m4x20"
        specs = {hp: dict(SPECS[PIN], length=14), hc: dict(SPECS[CAP], length=20)}
        req, _ = post.plan({}, parts, {hp: 2, hc: 1}, specs)
        self.assertEqual(Counter(q["id"] for q in req), {hp: 2, hc: 1})
        for item in req:
            self.assertIn(shim, item["hosts"])
            self.assertEqual(item["base"][2], 21 if item["id"] == hp else 19)

    def test_no_partial_group_when_stock_is_short(self):
        req, _ = post.plan({}, {POST: self.stem, PLATE: self.adapter}, {PIN: 1, BOARD: 2}, SPECS)
        self.assertFalse(req)

    def test_placed_base_plane_and_unselected_board_screws(self):
        from hksop_creator.kit_build import _pose

        parts = {POST: _pose(self.stem, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 47])}
        doc = {"targets": [{"bounds_mm": [-17.5, -17.5, 47, 17.5, 17.5, 72]}]}
        req, _ = post.plan(doc, parts, {BOARD: 4}, SPECS)
        self.assertEqual([q["base"][2] for q in req], [41] * 4)
        req, meta = post.plan(doc, parts, {"hardware-m6-board-length-select": 4}, {})
        self.assertFalse(req)
        self.assertEqual(len(meta["board_candidates"]), 4)
        self.assertTrue(all(q["grip_mm"] == 6 for q in meta["board_candidates"]))

    def test_two_posts_do_not_reuse_one_set_of_screws(self):
        from hksop_creator.kit_build import _pose

        dx = [1, 0, 0, 50, 0, 1, 0, 0, 0, 0, 1, 0]
        parts = {
            POST: self.stem,
            PLATE: self.adapter,
            "0002_custom-post-metric-25mm-m1_2_0": _pose(self.stem, dx),
            "0003_custom-test_2_0": _pose(self.adapter, dx),
        }
        req, _ = post.plan({}, parts, BOM, SPECS)
        self.assertEqual(Counter(q["id"] for q in req), BOM)
        more, _ = post.plan({}, parts, {k: 2 * n for k, n in BOM.items()}, SPECS)
        self.assertEqual(len(more), 2 * len(req))
        self.assertEqual(len(set(tuple(q["base"]) for q in more)), len(more))


class SlotCenterline(unittest.TestCase):
    def test_endpoint_roundoff_does_not_extend_slot(self):
        a, b = (-5, 5, 25), (6, -6, 25)
        self.assertTrue(post._on_segment((6 + 1e-8, -6 - 1e-8, 25), a, b))
        self.assertTrue(post._on_segment((0, 0, 25), a, b))
        self.assertFalse(post._on_segment((6.1, -6.1, 25), a, b))
        self.assertFalse(post._on_segment((0, 0.1, 25), a, b))
        self.assertFalse(post._on_segment((0, 0, 26), a, b))
        self.assertFalse(post._on_segment(a, a, a))
