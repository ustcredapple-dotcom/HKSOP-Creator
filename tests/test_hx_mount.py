"""HX1 dimensional fixtures use only synthetic primitives, no supplier file."""

import importlib.util
import math
import unittest


@unittest.skipUnless(
    importlib.util.find_spec("OCP") and importlib.util.find_spec("numpy"), "Requires CAD extra"
)
class Drive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np

        from hksop_creator import hx_mount as h

        cls.h = h
        cls.np = np

    def test_registration(self):
        np, h = self.np, self.h
        # Shaft end datum and the near and remote front-cover holes of the pinned model.
        for src, tgt in [
            ([278.0701696801991, 63.97243977043085, 106.40353481318067], [0.0, 0.0, h.RAISE]),
            ([279.74999187, 74.2224198, 98.0979877], [8.30552244, 10.25, 4.5]),
            ([279.74999187, 53.9723608, 73.6480365], [32.75552244, -10, 4.5]),
        ]:
            self.assertTrue(np.allclose(h._pt(h.MOUNT, src), tgt, atol=1.0e-6))
        self.assertTrue(np.allclose(h.SHIFT @ h.SHAFT, h.MOUNT))
        self.assertAlmostEqual(float(np.linalg.det(h.SHIFT[:3, :3])), 1.0, places=11)
        self.assertAlmostEqual(h.RAISE, 2.82017781, places=7)

    def test_seat_and_slot(self):
        np, h = self.np, self.h
        start = np.array([7.5, 10.0])
        end = np.array([8.305522438893433, 10.25])
        plate = h.BRepPrimAPI_MakeBox(h.gp_Pnt(4.0, 7.5, -0.5), 31.0, 15.0, 5.0).Shape()
        stock = h._result(h.BRepAlgoAPI_Cut(plate, h._cylinder(*start, -1, 1.1, 6)))
        revised, slot = h._cut_slot(stock, start, end, -0.5, 4.5, np.eye(4))
        self.assertAlmostEqual(slot["slot_length_mm"], 3.2434254, places=6)
        self.assertAlmostEqual(slot["slot_angle_deg"], 17.2421262, places=6)
        self.assertAlmostEqual(slot["edge_web_mm"], 1.3, places=5)
        self.assertGreater(slot["head_seat_area_mm2"], 4.9)
        loss = (math.pi * 1.2**2 + 2.4 * math.dist(start, end)) * 5
        self.assertAlmostEqual(h.cad.volume(plate) - h.cad.volume(revised), loss, places=5)
        for xy in (start, end):
            self.assertFalse(h._both(revised, h._cylinder(*xy, -0.5, 1.0, 5.0))["blocked"])
        self.assertTrue(h._both(revised, h._cylinder(9.5, 10.0, -0.5, 1.0, 5.0))["blocked"])

    def test_m3_zone_is_bounded_axially_and_radially(self):
        h = self.h
        zone = h._cylinder(0.0, 0.0, 0.0, 1.5, 4.0)
        boss = h._cylinder(0.0, 0.0, -0.1, 2.0, 4.2)
        for radius, height, blocked in [(1.49, 3.0, False), (1.51, 3.0, True), (1.49, 4.05, True)]:
            with self.subTest(radius=radius, height=height):
                pin = h._cylinder(0.0, 0.0, 0.0, radius, height)
                report = h._both(boss, pin, zone)
                self.assertIs(report["blocked"], blocked)
                self.assertGreater(min(report["volumes_mm3"]), 0.0)

    def test_shoulder_does_not_shift_the_mirror_end(self):
        h = self.h
        foot = h._cylinder(0.0, 0.0, -7.0, 1.0, 6.0)
        collar = h._cylinder(0.0, 0.0, -1.0, 2.0, 1.0)
        body = h._result(h.BRepAlgoAPI_Fuse(foot, collar))
        rod = h._result(h.BRepAlgoAPI_Fuse(body, h._stud(4.0)))
        result, record = h._extend(rod)
        self.assertAlmostEqual(record["previous_length_mm"], 11.0, places=5)
        self.assertAlmostEqual(record["length_mm"], 13.82017781, places=5)
        self.assertAlmostEqual(record["hex_endpoint_change_mm"], 0.0, places=6)
        difference = h._result(h.BRepAlgoAPI_Cut(foot, result))
        self.assertAlmostEqual(h.cad.volume(difference), 0.0, places=6)

    def test_linked_screw_is_not_requested_twice(self):
        h, np = self.h, self.np
        screw = h._cylinder(7.5, 10.0, -1.0, 1.0, 10.0)
        changed, requests, slot = {}, [], {}
        h._add_bolt(
            "plate",
            {(7.5, 10.0): "0045_nominal"},
            {"0045_nominal": screw},
            changed,
            ["cover"],
            requests,
            {},
            {},
            slot,
            (7.5, 10.0),
            np.array([8.305522, 10.25]),
            np.eye(4),
            "41",
        )
        self.assertEqual(requests, [])
        self.assertEqual(slot["moved_screw"], "0045_nominal")
        self.assertTrue(changed["0045_nominal"].IsPartner(screw))
        self.assertAlmostEqual(h.envelope._bounds(changed["0045_nominal"])[0], 7.305522, places=5)

    def test_wrong_revision_is_rejected_without_edits(self):
        h = self.h
        doc = {
            "substitutions": {
                "5": {"id": "hiwonder-hx-30hm", "scope": "candidate_only", "sha256": "0" * 64}
            }
        }
        changed, requests, report = h.upgrade(doc, {}, {}, {})
        self.assertEqual((changed, requests), ({}, []))
        self.assertEqual(report["status"], "blocked")
        self.assertIn("revision", report["motors"]["5"]["error"])
        self.assertFalse(report["manufacturing_released"])

    def test_drift_is_corrected_without_changing_volume_limit(self):
        h, np = self.h, self.np
        plate = h.BRepPrimAPI_MakeBox(h.gp_Pnt(4.0, 7.5, -0.5), 31.0, 15.0, 5.0).Shape()
        theta = 1.7e-7
        R = np.array(
            [
                [math.cos(theta), 0, -math.sin(theta), 0.0],
                [0, 1.0, 0.0, 0.0],
                [math.sin(theta), 0, math.cos(theta), -4.0e-6],
                [0, 0, 0, 1.0],
            ]
        )
        a = h._datum_projection(h._move(plate, R))
        self.assertLess(np.max(abs(R - a)), 1.0e-9)
        self.assertEqual(h.VOL_TOL, 1.0e-6)

    def test_counterbore_projects_only_five_mm(self):
        h, np = self.h, self.np
        plate = h.BRepPrimAPI_MakeBox(h.gp_Pnt(3.0, 5.0, -0.5), 34.0, 10.0, 5.0).Shape()
        stock = h._result(h.BRepAlgoAPI_Cut(plate, h._cylinder(7.5, 10.0, -1.0, 1.2, 6.0)))
        stock = h._result(h.BRepAlgoAPI_Cut(stock, h._cylinder(7.5, 10.0, -1.0, 2.2, 3.0)))
        xy = np.array([8.30552244, 10.25])
        part, slot = h._cut_slot(
            stock, np.array([7.5, 10.0]), xy, 2.0, 4.5, np.eye(4), counter=True
        )
        self.assertAlmostEqual(slot["clamp_mm"], 3.0)
        self.assertAlmostEqual(slot["counterbore_mm"]["depth"], 2.0)
        self.assertFalse(h._both(part, h._cylinder(*xy, -0.5, 1.9, 2.0))["blocked"])
        req = []
        key = "hardware-iso4762-m2x8"
        h._add_bolt(
            "z",
            {},
            {},
            {},
            ["cover"],
            req,
            {key: 1},
            {key: dict(diameter=2, length=8, head_diameter=3.8)},
            slot,
            (7.5, 10.0),
            xy,
            np.eye(4),
            "16",
        )
        self.assertEqual(req[0]["id"], key)
        self.assertAlmostEqual(req[0]["base"][2], 9.5)

    def test_back_of_adjacent_motor(self):
        h, np = self.h, self.np
        bridge = h.BRepPrimAPI_MakeBox(h.gp_Pnt(8.25, -17.05, 36.5), 26.0, 9.0, 5.0).Shape()
        bridge = h._result(h.BRepAlgoAPI_Cut(bridge, h._cylinder(32.5, -10.0, 36.0, 1.2, 6.0)))
        label = "0033_motor-bracket-21_1_0"
        shell = h.BRepPrimAPI_MakeBox(h.gp_Pnt(8.0, -12.0, 30.0), 27.0, 24.0, 6.5).Shape()
        rib = h.BRepPrimAPI_MakeBox(h.gp_Pnt(17.33, -9.242, 36.5), 12.17, 2.0, 1.9).Shape()
        case = h._result(h.BRepAlgoAPI_Fuse(shell, rib))
        self.assertTrue(h._both(case, bridge)["blocked"])
        parts = {label: bridge, "cover": case}
        key = "hardware-h2-r3-m2x10"
        report = dict(contacts=[], slots=[])
        changed, requests = h._back_plate(
            parts,
            [label],
            ["cover"],
            np.eye(4),
            {key: 1},
            {key: dict(diameter=2, length=10, head_diameter=3.8)},
            "36",
            report,
        )
        self.assertEqual(len(requests), 1)
        self.assertEqual(requests[0]["axis"], [0.0, 0.0, 1.0])
        self.assertAlmostEqual(requests[0]["base"][2], 31.5)
        self.assertAlmostEqual(requests[0]["base"][1], -10.25)
        self.assertFalse(h._both(case, changed[label])["blocked"])

    def test_double_chamfer_retains_full_five_mm_grip(self):
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone

        h, np = self.h, self.np
        for a, b in [([7.5, 10.0], [8.30552244, 10.25]), ([32.5, -10.0], [32.75552244, -10.0])]:
            with self.subTest(x=a[0]):
                x, y = a
                s = h.BRepPrimAPI_MakeBox(h.gp_Pnt(3.0, -15.0, -0.5), 34.0, 30.0, 5.0).Shape()
                for z, r1, r2 in [(-0.5, 1.4, 1.1), (4.2, 1.1, 1.4)]:
                    axis = h.gp_Ax2(h.gp_Pnt(x, y, z), h.gp_Dir(0, 0, 1))
                    s = h._result(
                        h.BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeCone(axis, r1, r2, 0.3).Shape())
                    )
                s = h._result(h.BRepAlgoAPI_Cut(s, h._cylinder(x, y, -0.6, 1.1, 5.2)))
                self.assertIn((x, y, 1.1, -0.2, 4.2), set(h._bores(s)))
                part, slot = h._cut_slot(
                    s, np.array(a), np.array(b), -0.2, 4.2, np.eye(4), double_chamfer=True
                )
                self.assertEqual(slot["local_seat_z_mm"], -0.5)
                self.assertEqual(slot["clamp_mm"], 5.0)
                self.assertGreater(slot["head_seat_area_mm2"], 4.9)
                for shank_radius in (0.79, 1.0):
                    screw = h._result(
                        h.BRepAlgoAPI_Fuse(
                            h._cylinder(*b, -0.5, shank_radius, 10.0),
                            h._cylinder(*b, -2.5, 1.9, 2.0),
                        )
                    )
                    self.assertFalse(h._both(screw, part)["blocked"])
                req = []
                key = "hardware-h2-r3-m2x10"
                h._add_bolt(
                    "plate",
                    {},
                    {},
                    {},
                    ["cover"],
                    req,
                    {key: 1},
                    {key: dict(diameter=2, length=10, head_diameter=3.8)},
                    slot,
                    tuple(a),
                    np.array(b),
                    np.eye(4),
                    "21",
                )
                self.assertAlmostEqual(req[0]["base"][2], 9.5)
                self.assertAlmostEqual(slot["projection_mm"], 5.0)

    def test_lc2m_side_open_pocket_and_preserved_floor(self):
        h = self.h
        block = h.BRepPrimAPI_MakeBox(h.gp_Pnt(-21.0, -45.4, 100.0), 20.0, 8.9, 11.57).Shape()
        old = h._result(
            h.BRepAlgoAPI_Cut(block, h._cylinder(-20.71120344, -36.67, 107.57, 2.25, 5.0))
        )
        head = h._cylinder(-19.905681, -36.92, 109.57, 1.9, 2.0)
        self.assertTrue(h._both(old, head)["blocked"])
        revised, removed = h._lc2m_cut(old)
        self.assertLess(removed, 40.0)
        self.assertFalse(h._both(revised, head)["blocked"])
        self.assertAlmostEqual(h._distance(revised, head), 0.58, places=5)
        self.assertAlmostEqual(
            h._distance(revised, h._cylinder(-19.9, -36.92, 107.67, 0.5, 2.0)), 0.1, places=5
        )
