"""The gen-v0 YAM dump against what the Fusion build of it measured (EXO-472, EXO-518,
EXO-519). Reads the dump in the repo; builds in a few seconds; no network."""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

import probe as T  # noqa: E402
from exosolid import build as B, check as CK, clash as CL, contacts as CT, dump as D, export as X  # noqa: E402
from exosolid import pose as K  # noqa: E402

DUMP = os.path.join(HERE, '..', '..', 'scores', 'gen-v0__criteria-v0', 'dumps', 'yam.plan.json')


@unittest.skipUnless(os.path.isfile(DUMP), 'the gen-v0 YAM dump is not in this checkout')
class YamGenV0(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = D.load(DUMP)
        cls.parts, cls.missing, _src, inv = B.build_parts(cls.d)
        cls.by = dict((p.name, p) for p in cls.parts)
        cls.device, cls.ms, cls.pkg, cls.robot = T.device(cls.d, cls.parts, inv)

    def test_every_part_is_one_valid_closed_solid(self):
        for p in self.parts:
            v = CK.validity(p.shape)
            self.assertTrue(v['valid'] and v['solids'] == 1 and v['closed'] and v['volume_mm3'] > 0, p.name)
        self.assertEqual([m['part'] for m in self.missing], ['end link'])   # gen-v0 has none

    def test_link_volumes_against_fusion(self):
        # Fusion solids (EXO-472 STEP): ours have no fillets and no digits, so they are larger by
        # the debossed digits (9.2 mm3) and, on link_45 / link_56, the r 10 outer round (1117)
        fusion = {'link_23': 129010.101, 'link_34': 124377.667, 'link_45': 70270.502, 'link_56': 57604.973}
        extra = {'link_23': 9.2, 'link_34': 9.2, 'link_45': 1126.7, 'link_56': 1126.0}
        for n, v in fusion.items():
            self.assertAlmostEqual(self.by[n].shape.volume - v, extra[n], delta=0.5, msg=n)

    def test_axes_against_the_urdf(self):
        q = {'A1': 20, 'A2': 30, 'A3': 40, 'A4': -25, 'A5': 10, 'A6': 60}
        rows = CK.module_axes(self.d, self.parts, self.robot, q, self.device.motions(q))
        self.assertEqual(len(rows), 6)
        for r in rows:
            self.assertLess(r['axis_vs_urdf_deg'], 1e-3, r)
            self.assertLess(r['origin_off_urdf_axis_mm'], 1e-3, r)
            self.assertAlmostEqual(r['slide_measured_mm'], r['slide_plan_mm'], delta=1e-3)

    def test_link_features_on_the_solid(self):
        L = dict((x['name'], x) for x in self.d['links'])['link_45']
        m = CK.link_measures(self.d, self.by['link_45'], L)
        self.assertAlmostEqual(m['pad_r_mm'], 26.0, places=6)
        self.assertAlmostEqual(m['journal_r_mm'], 15.05, places=6)
        for k in ('rotor_holes', 'counterbores', 'insert_holes'):
            self.assertEqual(m[k]['missing'], 0, k)
            self.assertLess(m[k]['max_pos_err_mm'], 1e-6, k)
        self.assertEqual(m['plate_faces_z_mm'], [-32.5, -24.5])
        sec = m['section']
        self.assertEqual(sec['segments_measured'], sec['segments'])
        self.assertLess(sec['width_err_max_mm'], 1e-4)
        self.assertLess(sec['thickness_err_max_mm'], 1e-4)
        self.assertLess(sec['turn_from_carried_max_deg'], 1e-6)

    def clashes(self, q):
        res = CL.run(self.parts, self.ms, self.device.placements(q), CT.by_pair(self.pkg['contacts']),
                     CL.Zones(X.body_frames(self.d)))
        return dict(((r['a'], r['b']), r['volume_mm3']) for r in res['rows'])

    def test_home_fails_and_posed_clash_match_fusion(self):
        got = self.clashes({})
        # EXO-519: link_Y12 against two of Y1's M3 heads, 11.879 and 5.736 mm3
        self.assertAlmostEqual(got[('link_12', 'A1 rotor M3 head 3 (link_12)')], 11.879, delta=0.02)
        self.assertAlmostEqual(got[('link_12', 'A1 rotor M3 head 2 (link_12)')], 5.736, delta=0.02)
        # EXO-519: joint4 -25 deg, link_Y23 x link_Y45 941.8 mm3 (the B-rep boolean said 0 here)
        got = self.clashes({'A4': -25.0})
        self.assertAlmostEqual(got[('link_23', 'link_45')], 941.8, delta=0.01 * 941.8)

    def test_stop_contacts(self):
        rows = CK.stop_brackets(self.d, self.parts, self.device, dict((m['label'], 0.0) for m in self.d['modules']),
                                self.ms, B.windows_deg(self.d, K.Chain(D.urdf_path(self.d)[0])))
        self.assertEqual([r['joint'] for r in rows if 'not_applicable' in r], ['A6'])
        rows = [r for r in rows if 'pass' in r]
        self.assertEqual(len(rows), 5)
        for r in rows:
            self.assertTrue(r['pass'], r)
            # EXO-519: 1.626 mm3 at 0.25 deg past a limit
            self.assertAlmostEqual(r['lower_outside_mm3'], 1.626, delta=0.01)


if __name__ == '__main__':
    unittest.main()
