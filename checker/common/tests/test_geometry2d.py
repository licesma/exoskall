"""checker.common.geometry2d: what stays own beside Shapely (convex pieces, the adapters)."""
import unittest

from shapely.geometry import Polygon

from checker.common import geometry2d as g2

SQUARE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
L_SHAPE = [(0.0, 0.0), (20.0, 0.0), (20.0, 5.0), (5.0, 5.0), (5.0, 20.0), (0.0, 20.0)]


class Geometry2d(unittest.TestCase):

    def test_orientation(self):
        self.assertEqual(Polygon(g2.ccw_points(list(reversed(SQUARE)))).exterior.is_ccw, True)
        self.assertEqual(g2.ccw_points(SQUARE), SQUARE)
        self.assertTrue(Polygon(g2.ccw(Polygon(list(reversed(L_SHAPE))))).exterior.is_ccw)

    def test_signed_distance(self):
        sq = Polygon(SQUARE)
        self.assertEqual(g2.signed_distance(sq, (5.0, 4.0)), 4.0)
        self.assertEqual(g2.signed_distance(sq, (15.0, 5.0)), -5.0)
        self.assertEqual(g2.signed_distance(sq, (10.0, 5.0)), 0.0)

    def test_a_crossing_outline_is_mended(self):
        bowtie = g2.polygon([(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)])
        self.assertTrue(bowtie.is_valid)
        self.assertAlmostEqual(bowtie.area, 50.0)
        self.assertTrue(g2.polygon([(0.0, 0.0), (1.0, 1.0)]).is_empty)

    def test_convex_pieces_cover_the_polygon(self):
        for shape in (Polygon(L_SHAPE), Polygon(SQUARE, [[(4, 4), (6, 4), (6, 6), (4, 6)]])):
            pieces = g2.convex_pieces(shape)
            self.assertGreaterEqual(len(pieces), 2)
            self.assertAlmostEqual(sum(Polygon(p).area for p in pieces), shape.area, places=9)
            for p in pieces:
                self.assertTrue(g2._turns_left(p))
                self.assertTrue(Polygon(p).exterior.is_ccw)
            union = Polygon()
            for p in pieces:
                union = union.union(Polygon(p))
            self.assertAlmostEqual(union.symmetric_difference(shape).area, 0.0, places=9)
        # an L is two pieces once its triangles are merged; a convex polygon is its own piece
        self.assertEqual(len(g2.convex_pieces(Polygon(L_SHAPE))), 2)
        self.assertEqual(sorted(g2.convex_pieces(Polygon(SQUARE))[0]), sorted(SQUARE))
        self.assertEqual(g2.convex_pieces(Polygon()), [])

    def test_simplified_keeps_corners(self):
        dense = [(x * 0.5, 0.0) for x in range(21)] + [(10.0, y * 0.5) for y in range(1, 21)] + \
            [(10.0 - x * 0.5, 10.0) for x in range(1, 21)] + [(0.0, 10.0 - y * 0.5)
                                                              for y in range(1, 20)]
        s = g2.simplified(dense, 0.05)
        self.assertEqual(sorted(s), sorted(SQUARE))


if __name__ == '__main__':
    unittest.main()
