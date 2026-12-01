"""checker.common.geometry2d: polygons, distances, clipping, convex pieces."""
import math
import unittest

from checker.common import geometry2d as g2

SQUARE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
L_SHAPE = [(0.0, 0.0), (20.0, 0.0), (20.0, 5.0), (5.0, 5.0), (5.0, 20.0), (0.0, 20.0)]


class Geometry2d(unittest.TestCase):

    def test_area_sign_and_orientation(self):
        self.assertEqual(g2.poly_area(SQUARE), 100.0)
        self.assertEqual(g2.poly_area(list(reversed(SQUARE))), -100.0)
        self.assertEqual(g2.poly_area(g2.ensure_ccw(list(reversed(SQUARE)))), 100.0)

    def test_point_in_poly_and_distances(self):
        self.assertTrue(g2.point_in_poly((5.0, 5.0), SQUARE))
        self.assertFalse(g2.point_in_poly((15.0, 5.0), SQUARE))
        self.assertFalse(g2.point_in_poly((10.0, 10.0), L_SHAPE))   # the notch
        self.assertEqual(g2.poly_boundary_dist((5.0, 4.0), SQUARE), 4.0)
        self.assertEqual(g2.rect_dist((13.0, 14.0), 0.0, 10.0, 0.0, 10.0), 5.0)
        self.assertEqual(g2.inradius(SQUARE), 5.0)

    def test_arc_segment_distance(self):
        # quarter arc of radius 10 about the origin, counter-clockwise from (10, 0)
        arc = {'type': 'arc', 'p0': [10.0, 0.0], 'pm': [10 * math.cos(math.pi / 4),
                                                        10 * math.sin(math.pi / 4)],
               'p1': [0.0, 10.0], 'c': [0.0, 0.0], 'r': 10.0}
        self.assertAlmostEqual(g2.seg2d_dist((3.0, 4.0), arc), 5.0)          # inside the span
        self.assertAlmostEqual(g2.seg2d_dist((0.0, -5.0), arc), math.hypot(10, 5))  # endpoint
        line = {'type': 'line', 'p0': [0.0, 0.0], 'p1': [10.0, 0.0]}
        self.assertEqual(g2.outline_dist((5.0, 3.0), [line], SQUARE), 3.0)
        self.assertEqual(g2.outline_dist((5.0, 3.0), None, SQUARE), 3.0)

    def test_convex_pieces_cover_the_polygon(self):
        pieces = g2.convex_pieces(L_SHAPE)
        self.assertGreaterEqual(len(pieces), 2)
        self.assertAlmostEqual(sum(g2.poly_area(p) for p in pieces), g2.poly_area(L_SHAPE))
        self.assertTrue(all(g2._is_convex_ccw(p) for p in pieces))

    def test_clip_halfplane(self):
        half = g2.clip_halfplane(SQUARE, 1.0, 0.0, 5.0)              # keep x >= 5
        self.assertAlmostEqual(g2.poly_area(half), 50.0)
        self.assertEqual(g2.clip_halfplane(SQUARE, 1.0, 0.0, 20.0), [])

    def test_simplify_ring_keeps_corners(self):
        dense = [(x * 0.5, 0.0) for x in range(21)] + [(10.0, y * 0.5) for y in range(1, 21)] + \
            [(10.0 - x * 0.5, 10.0) for x in range(1, 21)] + [(0.0, 10.0 - y * 0.5)
                                                              for y in range(1, 20)]
        s = g2.simplify_ring(dense, 0.05)
        self.assertEqual(sorted(s), sorted(SQUARE))


if __name__ == '__main__':
    unittest.main()
