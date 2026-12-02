"""checker.common.stops measures what it reports (EXO-653): each test is a reviewer's case.

The cases come from the Codex checks of rule 3 (EXO-642), rule 1 (EXO-645) and rule 2 (EXO-648);
their scripts are kept in fixtures/audit_scripts/codex_exo64*/. Before EXO-653 every one of
these rows was wrong: a label picked the carrier, the dump's joint name picked the limits, a
block of no volume or floating clear of its pad engaged, a planner window decided whether a
contact existed, and the dump's axis sign turned the block.
"""
import copy
import math
import unittest

from checker.common import stops
from checker.common.testing import (arm_of, judged_against, stored_arm, stored_dump,
                                    urdf_with_limits)

CENTRE_MIRROR_DEG = 2 * 348.00225      # EXO-642: a block mirrored to match a flipped sign


def rows_of(dump):
    return arm_of(dump).stops()


class CarrierByIndex(unittest.TestCase):
    """1a: the carrier is found by module index, the joint by corpus order, never a label."""

    def test_gen3_mislabelled_joint_keeps_the_corpus_limits(self):
        d = stored_dump('kinova_gen3')
        d['links'][1]['stop_block'] = None
        d['modules'][1]['joint'] = 'joint_1'            # the claim: module 2 is joint_1
        row = rows_of(d)[1]
        self.assertEqual(row['joint'], 'joint_2')
        self.assertEqual(row['declared_joint'], 'joint_1')
        self.assertFalse(row['joint_matches_declared'])
        self.assertIsNotNone(row['urdf_lower_deg'])     # joint_2 is finite: a limit to pass
        self.assertEqual(row['travel_state'], stops.FREE)

    def test_gen3_duplicated_label_borrows_nothing(self):
        d = stored_dump('kinova_gen3')
        d['modules'][3]['label'] = 'A2'
        d['links'][3]['stop_block'] = None
        row = rows_of(d)[3]
        self.assertIsNone(row['stop_block'])
        self.assertIsNone(row['carrier'])
        self.assertEqual(row['travel_state'], stops.FREE)
        self.assertEqual(rows_of(stored_dump('kinova_gen3'))[3]['carrier'], 'link_45')

    def test_yam_last_module_renamed_a1_has_no_end_stop(self):
        d = stored_dump('yam', 'gen-v2')
        d['modules'][-1]['label'] = 'A1'
        d['end_link']['stop_block'] = None
        rows = rows_of(d)
        self.assertIsNone(rows[-1]['stop_block'])
        self.assertEqual(rows[-1]['travel_state'], stops.FREE)
        self.assertEqual(rows[0]['carrier'], 'link_A12')

    def test_the_carrier_is_found_by_index_whatever_the_label(self):
        d = stored_dump('yam', 'gen-v2')
        d['modules'][-1]['label'] = 'A1'
        m = arm_of(d).model
        self.assertEqual(stops.stop_carrier(m, 5)[0]['name'], 'end_A6')
        self.assertEqual(stops.stop_carrier(m, 5)[2], 'frame_a')


class SolidAndAttached(unittest.TestCase):
    """1b: a stop is a solid of positive volume attached to its carrier's pad."""

    def test_stored_stops_are_solid_attached_and_held(self):
        for r in stored_arm('yam', 'gen-v2').stops():
            self.assertEqual(r['travel_state'], stops.HELD)
            self.assertTrue(r['attached'])
            self.assertGreater(r['stop_volume_mm3'], 0.0)
            self.assertLessEqual(r['attachment_mm']['gap'], 0.0)

    def test_ur3e_zero_half_width_is_no_solid(self):
        d = stored_dump('ur3e')
        d['links'][0]['stop_block']['half_deg'] = 0
        row = rows_of(d)[0]
        self.assertFalse(row['engaged'])
        self.assertEqual(row['travel_state'], stops.NOT_SOLID)

    def test_yam_end_stop_floating_below_its_pad_is_detached(self):
        for z in ([-3.6, -1.0], [-3.6, -1.4]):            # EXO-642, EXO-648
            d = stored_dump('yam', 'gen-v2')
            d['end_link']['stop_block']['z'] = z
            row = rows_of(d)[-1]
            self.assertFalse(row['engaged'])
            self.assertEqual(row['travel_state'], stops.DETACHED, z)
            self.assertAlmostEqual(row['attachment_mm']['gap'], -z[1], places=9)

    def test_yam_stop_500_mm_off_is_detached(self):
        d = stored_dump('yam')
        d['links'][2]['stop_block']['z'] = [500, 505]   # EXO-645
        self.assertFalse(rows_of(d)[2]['engaged'])
        self.assertEqual(rows_of(d)[2]['travel_state'], stops.DETACHED)

    def test_malformed_stop_numbers_are_a_state_not_an_exception(self):
        sb = {'centre_deg': 'NaN', 'half_deg': 10, 'r_in': 20, 'r_out': 26, 'z': [-3.6, 0]}
        self.assertIn('not finite', stops.stop_block_problem(sb))
        self.assertFalse(stops.has_numbers(sb))
        self.assertIsNone(stops.stop_block_problem({'centre_deg': 0, 'half_deg': 10,
                                                    'r_in': 20, 'r_out': 26, 'z': [-3.6, 0]}))


class TravelFromGeometry(unittest.TestCase):
    """1c, 1d: the free arc is solved from the blocks alone; a window is only compared."""

    def panda_a4(self, half):
        d = stored_dump('franka_panda', 'gen-v2')
        d['links'][3]['stop_block'].update(centre_deg=138.00225, half_deg=half)
        return d

    def test_panda_contacts_do_not_need_the_planner_window(self):
        d = self.panda_a4(147.5)                         # EXO-648: fails without the hint
        row = rows_of(d)[3]
        self.assertAlmostEqual(row['contacts_deg'][0], -175.0, places=3)
        self.assertAlmostEqual(row['contacts_deg'][1], -125.0, places=3)
        self.assertEqual(row['travel_state'], stops.HELD)
        w = copy.deepcopy(d)
        w['planner_stop_windows_deg'] = {'A4': [-175.0, -125.0]}
        row_w = rows_of(w)[3]
        self.assertEqual(row_w['contacts_deg'], row['contacts_deg'])
        self.assertTrue(row_w['planner_window_matches'])

    def test_panda_twenty_degree_travel_is_not_zero_travel(self):
        row = rows_of(self.panda_a4(162.5))[3]           # EXO-642: read as "travel undefined"
        self.assertAlmostEqual(row['contacts_deg'][0], -160.0, places=3)
        self.assertAlmostEqual(row['contacts_deg'][1], -140.0, places=3)
        self.assertEqual(row['travel_state'], stops.HELD)

    def test_a_window_never_moves_the_contacts(self):
        d = stored_dump('yam', 'gen-v2')
        base = [r['contacts_deg'] for r in rows_of(d)]
        d['planner_stop_windows_deg'] = dict((m['label'], [-10.0, 10.0]) for m in d['modules'])
        rows = rows_of(d)
        self.assertEqual([r['contacts_deg'] for r in rows], base)
        self.assertFalse(any(r['planner_window_matches'] for r in rows))

    def test_two_turns_in_the_range_are_reported_not_picked_by_a_window(self):
        # UR5e shoulder lift (+-360), its stop turned 180 deg: the dead wedge sits on 0, the
        # mid-range; the free arc fits the range on two turns, which geometry cannot tell apart
        d = stored_dump('ur5e')
        d['links'][1]['stop_block']['centre_deg'] += 180.0
        row = rows_of(d)[1]
        self.assertEqual(row['travel_state'], stops.HELD)
        self.assertEqual(len(row['turns_in_range']), 2)
        self.assertEqual(row['turn'], 'overlaps the URDF range most')
        d['planner_stop_windows_deg'] = {'A2': [15.0, 345.0]}
        self.assertEqual(rows_of(d)[1]['contacts_deg'], row['contacts_deg'])

    def test_free_arc_closed_form(self):
        js = {'lo_deg': 160.5, 'hi_deg': 175.5}
        self.assertEqual(stops.free_arc(0.0, 10.0, 1, js), (168.0 + 17.5, 168.0 + 360 - 17.5))
        self.assertIsNone(stops.free_arc(0.0, 172.5, 1, js))        # overlaps all round
        a, b = stops.free_arc(0.0, 10.0, -1, js)
        self.assertAlmostEqual(b - a, 360.0 - 35.0)
        # a turn holding the mid-range is taken; else the turn overlapping the range most
        self.assertEqual(stops.place_turn((10.0, 50.0), -20.0, 20.0)[:2], (10.0, 50.0))
        self.assertEqual(stops.place_turn((200.0, 220.0), -176.0, -4.0)[:2], (-160.0, -140.0))


class ClosedFormOnAnyTurn(unittest.TestCase):
    """Fable EXO-686 (W5), EXO-687 (W6), EXO-688: the travel in closed form, on the turn that
    fits; a window is a claim; malformed windows, a rounding at 1.0 mm, a negative width."""

    def test_ur5e_wedge_over_mid_range_and_zero_still_holds(self):
        for x in (164, 166, 170, 180, 194, 196):
            d = stored_dump('ur5e')
            d['links'][1]['stop_block']['centre_deg'] += x
            row = rows_of(d)[1]
            self.assertEqual(row['travel_state'], stops.HELD, x)
            dn, up = row['held_travel_deg']
            self.assertTrue(-360.0 <= dn and up <= 360.0, (x, dn, up))

    def test_a_400_deg_joint_holds_its_travel(self):
        d = stored_dump('ur5e')
        sb = d['links'][1]['stop_block']
        sb.update(half_deg=82.5, centre_deg=168.00225 - 280.0)
        lim = math.radians(200.0)
        path = urdf_with_limits({'shoulder_lift_joint': (-lim, lim)}, arm_of(d).urdf_path)
        row = arm_of(judged_against(d, path), urdf_path=path).stops()[1]
        self.assertAlmostEqual(row['held_travel_deg'][0], 10.0, places=6)
        self.assertAlmostEqual(row['held_travel_deg'][1], 190.0, places=6)

    def test_a_window_claim_never_moves_ur5e_a4(self):
        base = rows_of(stored_dump('ur5e'))[3]['contacts_deg']
        for win in ([195.0, 360.0], [100.0, 300.0], [-360.0, -359.0], [None, None], [10.0],
                    'x'):
            d = stored_dump('ur5e')
            d['planner_stop_windows_deg'] = {'A4': win}
            self.assertEqual(rows_of(d)[3]['contacts_deg'], base, win)

    def test_closed_form_equals_a_walk_on_stored_stops(self):
        # scorer-3's walk (stops.stop_contacts, removed in EXO-880), here as the test's own:
        # 0.25 deg steps from the reference, then 60 bisections, where the gap closes
        def walk(c, h, s, js, ref, sign):
            m, half = (js['lo_deg'] + js['hi_deg']) / 2.0, (js['hi_deg'] - js['lo_deg']) / 2.0
            gap = lambda q: abs((c + s * q - m + 180.0) % 360.0 - 180.0) - (half + h)
            prev = q = ref
            while gap(q) >= 0:
                prev, q = q, q + sign * 0.25
            a, b = prev, q
            for _k in range(60):
                mid = (a + b) / 2.0
                a, b = (a, mid) if gap(mid) < 0 else (mid, b)
            return a
        for key, gen in (('ur5e', 'gen-v0'), ('kinova_gen3', 'gen-v0'), ('yam', 'gen-v2'),
                         ('franka_panda', 'gen-v2')):
            for r in stored_arm(key, gen).stops():
                if r['contacts_deg'] is None:
                    continue
                sb, lo, hi = r['stop_block'], r['urdf_lower_deg'], r['urdf_upper_deg']
                ref = 0.0 if lo is None else (lo + hi) / 2.0
                for k, sign in ((0, -1.0), (1, 1.0)):
                    q = walk(sb['centre_deg'], sb['half_deg'], r['sign'],
                             stops.DOC_JOINT_STOP, ref, sign)
                    self.assertLess(abs(q - r['contacts_deg'][k]), 1e-9)

    def test_one_mm_of_engagement_survives_rounding(self):
        d = stored_dump('yam')
        d['links'][3]['stop_block']['z'] = [-1.4, 0.0]           # 0.9999999999999999 mm
        row = rows_of(d)[3]
        self.assertLess(row['engagement_mm']['axial'], 1.0)
        self.assertTrue(row['engaged'])

    def test_negative_width_is_no_solid(self):
        d = stored_dump('yam')
        d['links'][3]['stop_block']['half_deg'] = -7.4
        self.assertEqual(rows_of(d)[3]['travel_state'], stops.NOT_SOLID)

    def test_a_refused_end_link_is_named_as_the_carrier(self):
        d = stored_dump('franka_panda', 'gen-v2')
        d['end_link']['status'] = 'refused'
        row = rows_of(d)[-1]
        self.assertEqual(row['carrier_status'], 'refused')
        self.assertEqual(row['travel_state'], stops.FREE)


class MeasuredSign(unittest.TestCase):
    """1e: the block turns by the measured axis sign; the declared one is reported."""

    def test_flipped_declared_sign_changes_nothing_measured(self):
        base = rows_of(stored_dump('yam', 'gen-v2'))[0]
        d = stored_dump('yam', 'gen-v2')
        d['modules'][0]['axis_sign'] = -1
        row = rows_of(d)[0]
        self.assertEqual(row['contacts_deg'], base['contacts_deg'])
        self.assertEqual(row['sign'], 1)
        self.assertEqual(row['declared_sign'], -1)
        self.assertFalse(row['sign_matches_declared'])
        self.assertTrue(base['sign_matches_declared'])

    def test_block_mirrored_for_the_flipped_sign_is_measured_as_placed(self):
        d = stored_dump('yam', 'gen-v2')
        d['modules'][0]['axis_sign'] = -1
        sb = d['links'][0]['stop_block']
        sb['centre_deg'] = CENTRE_MIRROR_DEG - sb['centre_deg']
        dn, up = rows_of(d)[0]['contacts_deg']
        self.assertAlmostEqual(dn, -179.99985, places=3)     # past the -150 deg limit

    def test_declared_sign_of_one_and_a_half_is_no_match(self):
        d = stored_dump('yam', 'gen-v2')
        d['modules'][0]['axis_sign'] = 1.5
        self.assertFalse(rows_of(d)[0]['sign_matches_declared'])


if __name__ == '__main__':
    unittest.main()
