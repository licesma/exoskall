"""checker.common.model and stops: the planned arm as proxies, its collisions, its stops."""
import math
import unittest

from checker.common import model as M
from checker.common import stops
from checker.common.collision import Prim
from checker.common.proxies import Part
from checker.common.testing import stored_arm, stored_dump, arm_of
from checker.common.transforms import I3, xf


class Model(unittest.TestCase):

    def test_yam_parts_and_placement(self):
        arm = stored_arm('yam')
        m = arm.model
        self.assertEqual(m.n, 6)
        names = set(p.name for p in m.parts)
        for k in range(1, 7):
            self.assertIn('A%d.stator' % k, names)
        for L in arm.dump['links']:
            ia, ib = m.link_module(L)
            self.assertEqual((ia, ib), (int(L['a'][1:]) - 1, int(L['b'][1:]) - 1))
        # the exempt pairs: each fused top in its own module, each link stop on its joint stop
        self.assertIn('A1.stator x link_12.top', m.exempt_list)
        self.assertIn('A1.joint_stop x link_12.stop', m.exempt_list)
        self.assertEqual(m.notes, [])

    def test_placement_is_measured_not_labelled(self):
        d = stored_dump('yam')
        for L in d['links']:
            L['a'], L['b'] = 'A6', 'A6'                          # labels lie
        m = arm_of(d, 'yam').model
        self.assertEqual([m.link_module(L) for L in d['links']],
                         [(k, k + 1) for k in range(5)])

    def test_collisions_at_home_and_bent(self):
        m = stored_arm('yam').model
        self.assertFalse(M.collides(m, [0.0] * 6))
        # joint5 at -30 deg: link_45 (body 4, on A4's rotor) meets link_56 (body 5, on A5's
        # rotor) (EXO-535 YAM validation, EXO-519 solids)
        hits = m.pair_hits(4, 5, m.body_T([0, 0, 0, 0, math.radians(-30.0), 0]))
        self.assertTrue(any('link_45' in a.name + b.name and 'link_56' in a.name + b.name
                            for a, b, _h in hits))
        hint = []
        self.assertTrue(M.collides(m, [0, 0, 0, 0, -30.0, 0], hint=hint))
        self.assertEqual(len(hint), 1)

    def test_envelope_and_added_part(self):
        m = stored_arm('yam').model
        Ts = m.body_T([0.0] * m.n)
        F = m.frames[0]
        probe = Prim('cyl', (3.0, -10.0, -5.0), F[0], F[1], erode=False)   # in A1's stator
        self.assertIn('A1.stator', M.envelope_hits(m, probe, Ts[0], set(), Ts))
        strut = m.add_part(Part('strut', 1, [Prim('box', (5.0, 5.0, 5.0), I3,
                                                  xf(F, (0.0, 0.0, -14.0)))], 0, 'strut'))
        self.assertIn('strut', m.p_names)
        self.assertTrue(m.pair_hits(0, 1, Ts))
        self.assertIs(strut.prims[0].part, strut)


class Stops(unittest.TestCase):

    def test_gen_v0_yam_stops_sit_on_the_urdf_limits(self):
        rows = stored_arm('yam').stops()
        for r in rows[:5]:
            self.assertTrue(r['engaged'])
            lo, hi = r['device_interval_deg']
            self.assertAlmostEqual(lo, r['urdf_lower_deg'], places=3)
            self.assertAlmostEqual(hi, r['urdf_upper_deg'], places=3)
        self.assertTrue(rows[5]['device_free'])                   # gen-v0: no end link
        self.assertIsNone(rows[5]['carrier'])

    def test_gen_v2_end_link_carries_the_last_stop(self):
        rows = stored_arm('yam', 'gen-v2').stops()
        self.assertEqual(rows[5]['carrier'], 'end_A6')
        self.assertAlmostEqual(rows[5]['engagement_mm']['radial'], 4.95, places=9)
        self.assertAlmostEqual(rows[5]['engagement_mm']['axial'], 3.2, places=9)
        self.assertAlmostEqual(rows[5]['device_interval_deg'][1], 120.00028, places=4)

    def test_contacts_and_engagement(self):
        js = {'lo_deg': 160.5, 'hi_deg': 175.5, 'r_in': 21.05, 'r_out': 27.0, 'z': [-4.0, -0.4]}
        # a link stop of half width 10 centred at 0 deg: contacts where the 17.5 deg gap closes
        dn, up, gap = stops.stop_contacts(0.0, 10.0, 1, js, 0.0)
        self.assertAlmostEqual(up, 168.0 - 17.5, places=6)
        self.assertAlmostEqual(dn, -(360.0 - 168.0 - 17.5), places=6)
        self.assertEqual(stops.stop_contacts(168.0, 10.0, 1, js, 0.0)[:2], (None, None))
        self.assertEqual(stops.stop_engagement({'r_in': 20.0, 'r_out': 20.5, 'z': [-3.6, 0.0]},
                                               js)[0], 20.5 - 21.05)
        self.assertFalse(stops.engages(0.99, 3.0))
        self.assertTrue(stops.engages(1.0, 1.0))


if __name__ == '__main__':
    unittest.main()
