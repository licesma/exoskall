"""Fast checks of the geometry helpers on synthetic input (no dump, no network)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from exosolid import geom as G  # noqa: E402


class RibbonSegments(unittest.TestCase):
    W, T = 52.0, 8.0

    def test_line_is_a_prism(self):
        seg = {'type': 'line', 'p0': [0, 0, 0], 'p1': [100, 0, 0], 'n0': [0, 0, 1], 'n1': [0, 0, 1]}
        s, ck = G.ribbon_segment(seg, self.W / 2, self.T / 2, seg['n0'])
        self.assertTrue(s.is_valid)
        self.assertAlmostEqual(s.volume, 100 * self.W * self.T, places=6)
        bb = s.bounding_box()
        self.assertAlmostEqual(bb.max.Y - bb.min.Y, self.W, places=9)   # width along d x n
        self.assertAlmostEqual(bb.max.Z - bb.min.Z, self.T, places=9)   # thickness along n
        self.assertLess(ck['dump_n1_off_carried_deg'], 1e-9)

    def test_arc_is_a_revolve_with_the_plan_normal(self):
        # a level change: a bend of radius 15 about -y, n turning with the tangent
        r = 15.0
        seg = {'type': 'arc', 'p0': [0, 0, 0], 'pm': [r * math.sin(math.pi / 4), 0, r - r * math.cos(math.pi / 4)],
               'p1': [r, 0, r], 'c': [0, 0, r], 'r': r, 'n0': [0, 0, 1], 'n1': [-1, 0, 0]}
        s, ck = G.ribbon_segment(seg, self.W / 2, self.T / 2, seg['n0'])
        self.assertTrue(s.is_valid)
        # Pappus: section area x path of its centroid
        self.assertAlmostEqual(s.volume, self.W * self.T * r * math.pi / 2, places=5)
        self.assertLess(ck['dump_n1_off_carried_deg'], 1e-9)

    def test_rolled_line_turns_the_section(self):
        roll = math.radians(30.0)
        n1 = [0.0, -math.sin(roll), math.cos(roll)]
        seg = {'type': 'line', 'p0': [0, 0, 0], 'p1': [60, 0, 0], 'n0': [0, 0, 1], 'n1': n1,
               'roll_rad': [0.0, roll]}
        s, ck = G.ribbon_segment(seg, self.W / 2, self.T / 2, seg['n0'])
        self.assertTrue(s.is_valid)
        self.assertLess(ck['dump_n1_off_carried_deg'], 1e-6)
        # a twisted ruled section keeps the area at every station: volume = area x length
        self.assertAlmostEqual(s.volume, 60 * self.W * self.T, delta=0.002 * 60 * self.W * self.T)

    def test_plan_turn_arc_has_width_in_its_plane(self):
        r = 31.0
        a = math.radians(90.0)
        seg = {'type': 'arc', 'p0': [r, 0, 0], 'pm': [r * math.cos(a / 2), r * math.sin(a / 2), 0],
               'p1': [0, r, 0], 'c': [0, 0, 0], 'r': r, 'n0': [0, 0, 1], 'n1': [0, 0, 1]}
        s, _ck = G.ribbon_segment(seg, self.W / 2, self.T / 2, seg['n0'])
        self.assertTrue(s.is_valid)
        self.assertAlmostEqual(s.volume, self.W * self.T * r * a, places=4)


class Outlines(unittest.TestCase):
    def test_sector_and_pad_fuse_to_one_valid_solid(self):
        # the exact-circle sector shares the pad's surface: one valid solid at any angle
        for a0, a1 in ((325.5, 340.5), (-34.5, -19.5), (200.0, 359.0)):
            pad = G.cylinder(26.0, 0.0, 8.0)
            st = G.sector(a0, a1, 20.0, 26.0, -3.6, 1.0)
            f = pad.fuse(st)
            self.assertTrue(f.is_valid, (a0, a1))
            self.assertEqual(len(f.solids()), 1)

    def test_outline_with_arc(self):
        segs = [{'type': 'line', 'p0': [0, -10], 'p1': [20, -10]},
                {'type': 'arc', 'p0': [20, -10], 'pm': [30, 0], 'p1': [20, 10], 'c': [20, 0], 'r': 10.0},
                {'type': 'line', 'p0': [20, 10], 'p1': [0, 10]},
                {'type': 'line', 'p0': [0, 10], 'p1': [0, -10]}]
        s = G.outline_prism(segs, -1.0, 1.0)
        self.assertAlmostEqual(s.volume, 2.0 * (20 * 20 + math.pi * 100 / 2), places=6)

    def test_place_moves_into_a_frame(self):
        R = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
        s = G.place(G.box(0, 10, 0, 1, 0, 1), (R, [5, 5, 5]))
        bb = s.bounding_box()
        self.assertAlmostEqual(bb.min.X, 4.0, places=9)
        self.assertAlmostEqual(bb.max.Y, 15.0, places=9)


if __name__ == '__main__':
    unittest.main()
