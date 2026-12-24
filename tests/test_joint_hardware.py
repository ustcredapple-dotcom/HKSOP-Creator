"""Exercise internal hardware with synthetic B-reps, without supplier files."""

import importlib.util
import json
import unittest
from collections import Counter

M3 = dict(shape="cap", diameter=3., length=8., head_diameter=5.5, head_height=3.)
D6 = dict(shape="dowel", diameter=2., length=6.)


@unittest.skipUnless(importlib.util.find_spec("OCP"), "Requires CAD extra")
class JointHardwareTests(unittest.TestCase):
    def setUp(self):
        from hksop_creator import joint_hardware, mount_cad

        self.cad = mount_cad
        self.plan = joint_hardware.plan

    def slab(self, z, thickness, radius, xs=(0.,)):
        m = self.cad
        block = m._box(-15., -10., z, 30., 20., thickness)
        return m._cut(block, *(m._cyl((x, 0, z - 1), radius, thickness + 2) for x in xs))

    def example(self, xs=(0.,), gap=0.):
        m = self.cad
        support = self.slab(-9., 9., 1.25, xs)
        cover = self.slab(gap, 5., 1.6, xs)
        cover = m._cut(cover, *(m._cyl((x, 0, 2. + gap), 3.25, 4.) for x in xs))
        return {"0000_support_1_0": support, "0001_cover_1_0": cover}

    def solve(self, parts, specs, counts=None, doc=None):
        counts = counts or dict.fromkeys(specs, 1)
        before = dict(counts)
        req, evidence = self.plan(doc or {"occurrences": []}, parts, counts, specs)
        self.assertEqual(counts, before)
        self.assertLessEqual(Counter(row["id"] for row in req), Counter(counts))
        self.assertTrue(all(set(r["hosts"]) <= parts.keys() for r in req))
        self.assertFalse(evidence["manufacturing_released"])
        json.dumps([req, evidence], allow_nan=False)
        return req, evidence

    def test_counterbore_and_reversed_placement(self):
        parts = self.example()
        requests, _ = self.solve(parts, {"bolt": M3})
        self.assertEqual(len(requests), 1)
        self.assertEqual(requests[0]["base"], [0, 0, -6])
        self.assertEqual(requests[0]["axis"], [0, 0, 1])
        moved = {k: self.cad._pose(s, (12., -3., 2.), pitch=180) for k, s in parts.items()}
        requests, _ = self.solve(moved, {"bolt": M3})
        self.assertEqual(requests[0]["axis"], [0, 0, -1])
        self.assertEqual(requests[0]["base"], [12, -3, 8])

    def test_gap_off_axis_depth_and_oversize_head(self):
        offset = self.example()
        key = "0001_cover_1_0"
        offset[key] = self.cad._pose(offset[key], (.35, 0, 0))
        for case, spec in (
            (offset, M3),
            (self.example(gap=.25), M3),
            (self.example(), dict(M3, length=13.)),
            (self.example(), dict(M3, head_diameter=7.)),
        ):
            req, evidence = self.solve(case, {"bolt": spec})
            self.assertFalse(req)
            self.assertIn("bolt", evidence["unresolved"])

    def test_same_member_and_ambiguous_selection(self):
        doc = {"occurrences": [{"id": "mount", "instance": 1,
                                "poses": [{"pairs": [[0, 0], [1, 1]]}]}]}
        self.assertFalse(self.solve(self.example(), {"bolt": M3}, doc=doc)[0])
        self.assertFalse(self.solve(self.example(), {"bolt": M3, "other": M3})[0])
        parts = self.example((-6., 6.))
        self.assertFalse(self.solve(parts, {"bolt": M3})[0])
        req, _ = self.solve(parts, {"bolt": M3}, {"bolt": 2})
        self.assertEqual(len(req), 2)
        self.assertEqual({r["base"][0] for r in req}, {-6., 6.})

    def test_pair_of_dowel_holes(self):
        parts = {"block": self.slab(-4.7, 4.7, 1.005), "mirror": self.slab(0., 1.9, 1.005)}
        req, _ = self.solve(parts, {"pin": D6})
        self.assertEqual(req[0]["base"], [0, 0, -4.5])
        self.assertFalse(self.solve(parts, {"pin": dict(D6, length=8.)})[0])

    def test_mount_and_slotted_bracket_with_external_nut(self):
        m = self.cad
        support = self.slab(0., 12., 2.15)
        support = m._cut(support, m._cyl((0, 0, 9.), 4., 4.))
        plate = m._box(-12, -12, -5., 24., 24., 5.)
        plate = m._cut(plate, m._box(-2.15, -3., -6., 4.3, 6., 7.),
                       m._cyl((0., -3., -6.), 2.15, 7.), m._cyl((0., 3., -6.), 2.15, 7.))
        specs = {
            "stud": dict(shape="cap", diameter=4., length=20., head_diameter=7., head_height=4.),
            "washer": dict(shape="washer", bore=4.3, outer_diameter=9., height=.8),
            "nut": dict(shape="nut", bore_envelope=4., across_flats=7., height=3.2),
        }
        parts = {"bracket": plate, "mirror": support}
        req, _ = self.solve(parts, specs)
        self.assertEqual({r["id"]: r["base"][2] for r in req},
                         {"stud": -11., "washer": -5., "nut": -5.8})
        del specs["nut"]
        self.assertFalse(self.solve(parts, specs)[0])

    def test_existing_shaft_excludes_only_its_own_joint(self):
        parts = self.example((-6., 6.))
        parts["HW_prior_01"] = self.cad._cyl((-6., 0, -6.), 1.5, 8.)
        req, _ = self.solve(parts, {"bolt": M3})
        self.assertEqual(len(req), 1)
        self.assertEqual(req[0]["base"], [6, 0, -6])
        parts["HW_prior_02"] = self.cad._cyl((6., 0., -6.), 1.5, 8.)
        req, info = self.solve(parts, {"bolt": M3})
        self.assertFalse(req)
        self.assertIn("已装", info["unresolved"]["bolt"])

    def test_detector_board_washer_and_through_thread(self):
        parts = {"servo-pd-ug02-25-r3": self.slab(-5.5, 5.5, 1.25),
                 "pd-module-37p3-r1": self.slab(0., 1.6, 1.8)}
        washer = "servo-pd-m3-washer-0p5"
        hardware = {"bolt": M3, washer: dict(shape="washer", bore=3.2, outer_diameter=7.,
                                              height=.5)}
        req, _ = self.solve(parts, hardware)
        self.assertEqual({r["id"]: r["base"][2] for r in req}, {"bolt": -5.9, washer: 1.6})
        self.assertFalse(self.solve(parts, {"bolt": M3})[0])
