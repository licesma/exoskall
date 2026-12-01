"""One boundary for collision and measurement, and arcs drawn through their three points
(EXO-653, the shared-code findings of Codex EXO-651 on rule 5; script:
fixtures/audit_scripts/codex_exo651_rule5/reproduce_rule5.py).
"""
import unittest

from checker.common import boundary as B
from checker.common.geometry2d import poly_area
from checker.common.ribbon import arc_defects, arc_info, declared_arc
from checker.common.testing import arm_of, stored_dump


def plate_area(model, L):
    """Area of the plate the model collides with (its convex pieces)."""
    return sum(abs(poly_area(p.dims[0])) for part in model.link_parts[id(L)]
               if part.role == 'plate' for p in part.prims)


class OneBoundary(unittest.TestCase):

    def test_a_plate_without_outline_xy_is_built_from_its_segments(self):
        base = stored_dump('yam')
        d = stored_dump('yam')
        d['links'][0]['plate']['outline_xy'] = []          # EXO-651: two head hits vanished
        a, b = arm_of(base).model, arm_of(d).model
        self.assertEqual(B.outline_polygon(d['links'][0]['plate'])[1], 'segments')
        self.assertAlmostEqual(plate_area(b, d['links'][0]), plate_area(a, base['links'][0]),
                               delta=0.5)

    def test_the_mount_boundary_is_the_pieces_boundary(self):
        d = stored_dump('yam', 'gen-v2')
        mo = d['end_link']['mount']
        self.assertLess(B.mount_outline_deviation_mm(mo), 1e-6)
        bound = B.union_boundary(B.mount_pieces(mo))
        del mo['outline_xy']                               # EXO-651: 1.9 mm became 7.4 mm
        self.assertIsNone(B.mount_outline_deviation_mm(mo))
        self.assertEqual(B.union_boundary(B.mount_pieces(mo)), bound)
        # a seam between two pieces is no boundary: a square cut in two has four sides' worth
        halves = [[(0, 0), (1, 0), (1, 2), (0, 2)], [(1, 0), (2, 0), (2, 2), (1, 2)]]
        length = sum(((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5
                     for a, b in B.union_boundary(halves))
        self.assertAlmostEqual(length, 8.0, places=9)

    def test_a_shortcut_through_an_exact_arc_is_measured_along_the_arc(self):
        d = stored_dump('piper')
        P = d['links'][1]['plate']
        self.assertLess(B.outline_deviation_mm(P), 1e-3)
        P['outline_xy'] = [v for v in P['outline_xy'] if not (v[0] < -1 and v[1] < -1)]
        self.assertGreater(B.outline_deviation_mm(P), 8.0)  # EXO-651: reported 0.00049 mm


class ArcsFromThreePoints(unittest.TestCase):

    def test_a_declared_radius_against_its_points_loses(self):
        d = stored_dump('piper')
        arc = d['links'][2]['centre_line'][1]
        r_drawn = arc_info(arc)[1]
        arc['r'] = 14                                      # EXO-651: the bend rule failed
        self.assertAlmostEqual(arc_info(arc)[1], r_drawn, places=6)
        self.assertAlmostEqual(arc_defects(arc)['radius_off_mm'], r_drawn - 14, places=6)

    def test_stored_arcs_keep_scorer3s_numbers(self):
        for key in ('piper', 'yam'):
            for L in stored_dump(key)['links']:
                for sg in L.get('centre_line') or []:
                    if sg['type'] == 'arc':
                        self.assertEqual(arc_info(sg), declared_arc(sg))

    def test_an_arc_whose_middle_point_is_off_centre_ends_at_p1(self):
        d = stored_dump('piper')
        arc = d['links'][2]['centre_line'][1]
        c, r, k, e1, e2, theta = arc_info(arc)
        import math
        f = theta / 5.0                                    # pm a fifth of the way along
        arc['pm'] = [c[i] + r * (e1[i] * math.cos(f) + e2[i] * math.sin(f)) for i in range(3)]
        c2, r2, _k, e12, e22, theta2 = arc_info(arc)
        end = [c2[i] + r2 * (e12[i] * math.cos(theta2) + e22[i] * math.sin(theta2))
               for i in range(3)]
        self.assertLess(max(abs(a - b) for a, b in zip(end, arc['p1'])), 1e-9)
        self.assertAlmostEqual(theta2, theta, places=9)


if __name__ == '__main__':
    unittest.main()
