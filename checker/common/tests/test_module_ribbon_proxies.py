"""checker.common.module, ribbon and proxies: the checker's own dimensions, the swept ribbon,
the convex pieces of stops, pads and plates."""
import copy
import math
import unittest

from shapely.geometry import Polygon

from checker.common import module, proxies, ribbon
from checker.common.testing import stored_dump
from checker.common.transforms import cross, dot, sub, unit


class Module(unittest.TestCase):

    def test_the_documented_module(self):
        M = module.DOC_MODULE
        self.assertEqual(M['stator_r'], 27.0)
        self.assertEqual(M['joint_stop']['hi_deg'] - M['joint_stop']['lo_deg'], 15.0)
        self.assertFalse(hasattr(module, 'CAP_DEG'))           # the 330 deg cap is gone
        self.assertEqual((module.M3_HEAD_R, module.M3_HEAD_H), (2.75, 3.0))

    def test_every_stored_dump_agrees_and_a_lie_is_listed(self):
        d = stored_dump('yam')
        self.assertEqual(module.module_differences(d['module']), [])
        lie = copy.deepcopy(d['module'])
        lie['joint_stop']['lo_deg'] -= 5.0                       # Fable C6
        lie['actuator_box']['x'] = [-9.0, 9.0]                   # Fable E2
        del lie['inserts']['radius']
        diffs = module.module_differences(lie)
        self.assertEqual(len(diffs), 4)
        self.assertTrue(any(x.startswith('joint_stop.lo_deg') for x in diffs))
        self.assertIn('inserts.radius missing in the dump', diffs)
        self.assertEqual(module.module_differences(None)[0], 'stator_r missing in the dump')


class Ribbon(unittest.TestCase):

    def test_roll_turns_the_section(self):
        # tools/test_score_arm.py test_roll_turns_the_section, unchanged
        d = stored_dump('yam')
        L = [x for x in d['links'] if x['name'] == 'link_23'][0]
        sg = L['centre_line'][0]
        sg['roll_rad'] = [0.0, 0.5]
        (n0, n1), = ribbon.transported(L)
        tt = unit(sub(tuple(sg['p1']), tuple(sg['p0'])))
        self.assertAlmostEqual(dot(n0, n1), math.cos(0.5), places=9)
        self.assertAlmostEqual(dot(cross(n0, n1), tt), math.sin(0.5), places=9)
        self.assertGreaterEqual(len(ribbon.ribbon_pieces(L)), 29)      # one piece per degree
        walk = ribbon.section_walk(L, 10.0)
        self.assertAlmostEqual(dot(walk[-1][2], n1), 1.0, places=9)

    def test_sweep_has_no_twist_without_a_roll(self):
        for L in stored_dump('piper')['links']:
            frames = ribbon.transported(L)
            for (a, b), sg in zip(frames, L['centre_line']):
                if sg['type'] == 'line':
                    self.assertEqual(a, b)
                tt = ribbon.seg_tangent(sg, 1)
                self.assertLess(abs(dot(b, tt)), 1e-9)            # the section stays square

    def test_centre_samples_add_up_to_the_length(self):
        L = stored_dump('yam')['links'][2]
        total = 0.0
        for sg in L['centre_line']:
            if sg['type'] == 'line':
                total += math.sqrt(sum((a - b) ** 2 for a, b in zip(sg['p0'], sg['p1'])))
            else:
                c, r, _k, _e1, _e2, th = ribbon.arc_info(sg)
                total += r * th
        self.assertAlmostEqual(sum(ds for _p, ds in ribbon.centre_samples(L, 1.0)), total,
                               places=6)


class Proxies(unittest.TestCase):

    def test_sector_and_annulus_pieces(self):
        sec = proxies.sector_pieces(168.0, 7.5, 21.05, 27.0, -4.0, -0.4)
        self.assertEqual(len(sec), 2)                              # 15 deg in pieces of <= 10
        area = sum(Polygon(p).area for p, _a, _b in sec)
        self.assertTrue(all(Polygon(p).exterior.is_ccw for p, _a, _b in sec))
        exact = math.radians(15.0) / 2.0 * (27.0 ** 2 - 21.05 ** 2)
        self.assertLess(abs(area - exact), 0.01 * exact)           # chords, not arcs
        ann = proxies.annulus_pieces(6.9, 26.0, 0.0, 8.0)
        self.assertEqual(len(ann), 24)

    def test_plate_pieces_cut_the_opening(self):
        outline = [(-40.0, -40.0), (40.0, -40.0), (40.0, 40.0), (-40.0, 40.0)]
        quad = [(-10.1, -9.6), (10.1, -9.6), (10.1, 24.6), (-10.1, 24.6)]
        pieces, ok = proxies.plate_pieces(outline, quad)
        self.assertTrue(ok)
        self.assertAlmostEqual(sum(Polygon(p).area for p in pieces), 6400.0 - 20.2 * 34.2,
                               places=6)
        self.assertTrue(all(Polygon(p).exterior.is_ccw and Polygon(p).convex_hull.area -
                            Polygon(p).area < 1e-9 for p in pieces))


if __name__ == '__main__':
    unittest.main()
