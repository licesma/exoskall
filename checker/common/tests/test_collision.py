"""checker.common.collision: convex primitives, coal's test, the 0.1 mm overlap tolerance."""
import unittest

from checker.common import collision as C
from checker.common.transforms import I3, IDENTITY, rod


class Collision(unittest.TestCase):

    def test_gjk_basics(self):
        # tools/test_score_arm.py test_gjk_basics, unchanged (coal's test since EXO-885)
        a = C.Prim('box', (1.0, 1.0, 1.0), I3, (0.0, 0.0, 0.0))
        b = C.Prim('box', (1.0, 1.0, 1.0), I3, (1.85, 0.0, 0.0))     # 0.15 deep
        c = C.Prim('box', (1.0, 1.0, 1.0), I3, (1.95, 0.0, 0.0))     # 0.05 deep: under tol
        self.assertTrue(C.prims_overlap(a, IDENTITY, b, IDENTITY))
        self.assertFalse(C.prims_overlap(a, IDENTITY, c, IDENTITY))
        self.assertTrue(C.prims_overlap(a, IDENTITY, c, IDENTITY, eroded=False))
        cyl = C.Prim('cyl', (1.0, -1.0, 1.0), I3, (0.0, 0.0, 0.0))
        far = C.Prim('cyl', (1.0, -1.0, 1.0), I3, (1.5, 1.5, 0.0))     # 2.12 apart, r 1 + 1
        near = C.Prim('cyl', (1.0, -1.0, 1.0), I3, (1.3, 1.3, 0.0))    # 1.84 apart
        self.assertFalse(C.prims_overlap(cyl, IDENTITY, far, IDENTITY))
        self.assertTrue(C.prims_overlap(cyl, IDENTITY, near, IDENTITY))

    def test_coal_shapes_where_the_primitives_are(self):
        # EXO-885: a cylinder's coal shape sits on its z range, a prism's hull on its polygon
        cyl = C.Prim('cyl', (1.0, 2.0, 4.0), I3, (0.0, 0.0, 0.0), erode=False)
        below = C.Prim('sphere', (0.5,), I3, (0.0, 0.0, 1.0), erode=False)    # 0.5 under it
        above = C.Prim('sphere', (0.5,), I3, (0.0, 0.0, 3.0), erode=False)
        self.assertFalse(C.overlap(cyl, IDENTITY, below, IDENTITY))
        self.assertTrue(C.overlap(cyl, IDENTITY, above, IDENTITY))
        sq = C.Prim('prism', ([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)], 0.0, 1.0), I3,
                    (10.0, 0.0, 0.0), erode=False)
        self.assertTrue(C.overlap(sq, IDENTITY, C.Prim('sphere', (0.2,), I3, (11.0, 1.0, 0.5),
                                                       erode=False), IDENTITY))
        self.assertFalse(C.overlap(sq, IDENTITY, C.Prim('sphere', (0.2,), I3, (1.0, 1.0, 0.5),
                                                        erode=False), IDENTITY))

    def test_prism_sphere_and_hull(self):
        tri = [(0.0, 0.0), (4.0, 0.0), (0.0, 4.0)]
        pr = C.Prim('prism', (tri, 0.0, 1.0), I3, (0.0, 0.0, 0.0))
        sp_in = C.Prim('sphere', (0.5,), I3, (1.0, 1.0, 0.5))
        sp_out = C.Prim('sphere', (0.5,), I3, (3.0, 3.0, 0.5))      # beyond the hypotenuse
        self.assertTrue(C.prims_overlap(pr, IDENTITY, sp_in, IDENTITY))
        self.assertFalse(C.prims_overlap(pr, IDENTITY, sp_out, IDENTITY))
        hull = C.Prim('hull', (((0, 0, 0), (2, 0, 0), (0, 2, 0), (0, 0, 2), (1, 1, 1)),),
                      I3, (0.0, 0.0, 0.0))
        self.assertTrue(C.prims_overlap(hull, IDENTITY, sp_in, IDENTITY))

    def test_erosion_vanishes_for_thin_solids(self):
        self.assertIsNone(C.erode_dims('box', (1.0, 1.0, 0.04), 0.05))
        self.assertIsNone(C.offset_convex([(0.0, 0.0), (0.05, 0.0), (0.0, 0.05)], 0.05))
        self.assertEqual(C.COLLISION_TOL_MM, 0.1)

    def test_placed_moves_a_primitive(self):
        a = C.Prim('box', (1.0, 1.0, 1.0), I3, (0.0, 0.0, 0.0))
        b = C.Prim('box', (1.0, 1.0, 1.0), I3, (10.0, 0.0, 0.0))
        T = (rod((0.0, 0.0, 1.0), 0.0), (9.0, 0.0, 0.0))             # a moved onto b
        self.assertTrue(C.prims_overlap(a, T, b, IDENTITY))


if __name__ == '__main__':
    unittest.main()
