"""Rule 2b, encoder zero: CHECKLIST.md R2-08 to R2-14, then the cases of the Codex and Fable
checks (EXO-648 items 4 to 7, EXO-697 W3, S2, S4), each a planted fault on a stored dump (or a
valid variant) asserted by reason code."""
import copy
import math
import os
import re
import tempfile
import unittest

from checker.common.testing import arm_of, judged_against, stored_arm, stored_dump
from checker.rule2_matches_robot import check
from checker.rule2_matches_robot.tests.planted import (
    checked, codes, codes_of, fixture_arm, link, panda_with_end_link, stored_dump, texts,
    without_interface)

NO_ENGAGE = 'R2b stop does not engage'
NO_REFERENCE = 'R2b no zero reference'
NO_CONTACT = 'R2b stop has no contact angle'
NOT_SOLID = 'R2b stop is not a solid'
DETACHED = 'R2b stop not attached'
PAD_NOTCH = {'angle_deg': 0.0, 'kind': 'a notch on the pad rim', 'r_in': 19.0, 'r_out': 40.0,
             'width': 1.0, 'z': [0.0, 8.0],           # drawn: cuts any pad rim from r 19 to 40
             'stator_mark': {'angle_deg': 0.0, 'r_in': 25.5, 'r_out': 27.5, 'width': 2.0,
                             'z': [-6.0, -4.0]}}      # and the stator mark it reads (EXO-1001)


def urdf_without_limit(base, joint):
    """A scratch copy of a URDF with one joint's <limit> element removed."""
    with open(base) as fh:
        text = fh.read()
    i = text.index('<joint name="%s"' % joint)
    j = text.index('</joint>', i)
    seg = re.sub(r'<limit[^>]*/>', '', text[i:j])
    assert seg != text[i:j]
    path = os.path.join(tempfile.mkdtemp(prefix='checker_r2_'), os.path.basename(base))
    with open(path, 'w') as fh:
        fh.write(text[:i] + seg + text[j:])
    return path


def joint_row(result, module):
    return [j for j in result.information['encoder_zero']['joints']
            if j.get('module') == module][0]


def starts(result, code, prefix):
    return any(t.startswith(prefix) for t in texts(result, code))


class Checklist(unittest.TestCase):

    def test_R2_08_stop_block_ends_before_the_joint_stop(self):
        r = check(fixture_arm('fable_C3'))
        why = [t for t in texts(r, NO_ENGAGE) if t.startswith('A4 ')]
        self.assertEqual(len(why), 1, texts(r, NO_ENGAGE))
        self.assertIn('-0.55 mm radially', why[0])

    def test_R2_09_stop_block_too_short_rides_over(self):
        r = check(fixture_arm('fable_C4'))
        why = [t for t in texts(r, NO_ENGAGE) if t.startswith('A4 ')]
        self.assertEqual(len(why), 1, codes(r))
        self.assertIn('-0.10 mm axially', why[0])

    def test_R2_10_gen3_stop_that_misses(self):
        r = check(fixture_arm('codex_gen3_stop_no_contact'))
        self.assertTrue(any('(joint_2)' in t for t in texts(r, NO_ENGAGE)), codes(r))

    def test_R2_11_stop_block_removed(self):
        d = stored_dump('yam')
        link(d, 'link_12')['stop_block'] = None
        self.assertTrue(starts(checked(d), NO_REFERENCE, 'A1 (joint1): no stop'))

    def test_R2_12_a_stop_record_is_not_a_zero_by_itself(self):
        # engaging blocks that overlap all the way round never meet: no contact, no zero
        d = stored_dump('yam')
        link(d, 'link_45')['stop_block']['half_deg'] = 179.0
        self.assertTrue(starts(checked(d), NO_CONTACT, 'A4 '))
        r = check(fixture_arm('fable_A1b'))           # the plan as made: A1..A5 hold
        self.assertEqual(r.numbers['joints_with_zero_reference'], 5)
        self.assertIn('the stop contact of link_12', joint_row(r, 'A1')['zero_reference'])

    def test_R2_13_index_notch_is_a_zero_reference_without_a_stop(self):
        d = panda_with_end_link(stop=False)
        d['end_link']['index'] = dict(PAD_NOTCH)
        r = checked(d)
        self.assertEqual(codes_of(r, 'R2b'), [])
        self.assertIn('index notch of end_A7', joint_row(r, 'A7')['zero_reference'])
        self.assertTrue(any('index notch is judged as drawn' in x for x in r.not_checked))
        # the owner's "planned part": a notch on an inter-joint link counts too
        d = stored_dump('yam')
        link(d, 'link_12').update(stop_block=None, index=dict(PAD_NOTCH))
        r = checked(d)
        self.assertIn('index notch of link_12', joint_row(r, 'A1')['zero_reference'])
        # without the notch the joint has none
        self.assertTrue(starts(checked(panda_with_end_link(stop=False)), NO_REFERENCE, 'A7 '))

    def test_R2_42_a_joint_without_urdf_limits_is_zeroed_by_its_stop(self):
        # EXO-733: the shared row's stop_state is measured whatever the limits, so 2b judges
        # the joint (it was NOT CHECKED: travel_state classed it before measuring the stop)
        path = urdf_without_limit(stored_arm('yam').urdf_path, 'joint4')
        r = check(arm_of(judged_against(stored_dump('yam'), path), 'yam', urdf_path=path))
        self.assertEqual([x.text[:3] for x in r.reasons if x.code.startswith('R2b')],
                         ['A6 '])                         # gen-v0: no end link on A6's rotor
        self.assertFalse([x for x in r.not_checked if 'joint4' in x])
        a4 = joint_row(r, 'A4')
        self.assertIn('the stop contact of link_45', a4['zero_reference'])
        self.assertEqual((a4['stop_state'], a4['travel_state']), ('held', 'limits unknown'))
        d = judged_against(stored_dump('yam'), path)
        link(d, 'link_45')['stop_block'] = None
        r = check(arm_of(d, 'yam', urdf_path=path))
        self.assertTrue(starts(r, NO_REFERENCE, 'A4 (joint4): no stop'))

    def test_R2_14_the_measured_sign_turns_the_stop(self):
        # the shared rows turn the link stop by the MEASURED sign; a declared sign that is not
        # it fails 2a, and 2b reports both
        r = check(fixture_arm('fable_A4'))
        self.assertIn('R2a axis sign against the frame', codes(r))
        a4 = joint_row(r, 'A4')
        self.assertEqual((a4['sign'], a4['declared_sign']), (-1, 1))
        self.assertIn('the stop contact of link_45', a4['zero_reference'])


class StopMeasured(unittest.TestCase):
    """The stop must be a solid on its pad, found by module index, its contacts measured
    from the blocks alone (Codex EXO-648 items 4, 5, 7; Fable EXO-697 S4)."""

    def test_floating_or_flat_stop_is_no_reference(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['stop_block']['z'] = [-3.6, -1.4]          # 1.4 mm clear of its pad
        self.assertTrue(starts(checked(d), DETACHED, 'A6 '))
        for half in (0.0, -5.0):                                  # no width
            d = stored_dump('yam', 'gen-v2')
            d['end_link']['stop_block']['half_deg'] = half
            self.assertTrue(starts(checked(d), NOT_SOLID, 'A6 '), half)

    def test_contact_found_without_the_planner_window(self):
        # Codex: Panda A4's stop centred 138.00225, half 147.5 holds between -175 and -125 deg;
        # scorer-3's search from 0 and mid-range found no contact unless the planner said where
        for window in (None, {'A4': [-175.0, -125.0]}):
            d = stored_dump('franka_panda', 'gen-v2')
            d['links'][3]['stop_block'].update(centre_deg=138.00225, half_deg=147.5)
            if window:
                d['planner_stop_windows_deg'] = window
            r = checked(d)
            self.assertEqual(codes_of(r, 'R2b'), [], window)
            self.assertIn('-175.000 deg', joint_row(r, 'A4')['zero_reference'])

    def test_a_label_borrows_no_other_joints_stop(self):
        # Codex: the last module relabelled A1, the end link's stop removed: joint6 has none
        d = stored_dump('yam', 'gen-v2')
        d['modules'][-1]['label'] = 'A1'
        d['end_link']['stop_block'] = None
        r = checked(d)
        self.assertTrue(any('(joint6)' in t for t in texts(r, NO_REFERENCE)), codes(r))
        self.assertEqual(r.numbers['joints_with_zero_reference'], 5)

    def test_a_link_without_frame_a_is_placed_nowhere(self):
        # Fable S2: no frame_a anywhere, link_A12 removed, a copy of link_A34 relabelled A1
        d = stored_dump('yam', 'gen-v2')
        for L in d['links']:
            L.pop('frame_a', None)
        d['links'] = [L for L in d['links'] if L['name'] != 'link_A12']
        ghost = copy.deepcopy(link(d, 'link_A34'))
        ghost.update(name='relabelled', a='A1')
        d['links'].append(ghost)
        r = checked(d)
        self.assertTrue(starts(r, NO_REFERENCE, 'A1 '), codes(r))
        self.assertNotIn('relabelled', str(joint_row(r, 'A1')['zero_reference']))

    def test_R2_51_a_joint_stop_in_the_bearing_seat_is_no_stop(self):
        # Codex EXO-877 item 3 (st_stops.py): the round 4 iiwa's A2 joint stop at r 19.5 to
        # 21.04, inside the bearing seat (r 21.05), its link stop at r 20 to 21.04: it engages
        # 1.04 mm and stands on nothing; rule 2 passed it
        d = stored_dump('kuka_iiwa14', 'round-4')
        self.assertEqual(checked(d).numbers['joints_with_zero_reference'], 7)
        d['modules'][1]['joint_stop'].update(r_in=19.5, r_out=21.04)
        d['links'][1]['stop_block'].update(r_in=20.0, r_out=21.04)
        r = checked(d)
        self.assertTrue(starts(r, NOT_SOLID, 'A2 '))
        self.assertIn('stands off the stator', texts(r, NOT_SOLID)[0])
        self.assertEqual(r.numbers['joints_with_zero_reference'], 6)
        self.assertEqual(r.verdict, 'fail')

    def test_R2_52_a_joint_stop_centre_a_turn_round(self):
        # Codex EXO-877 item 6 (states.py wrapped): the same block, its centre written 360 deg
        # round, failed 2b; angles are compared modulo a turn
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop']['centre_deg'] -= 360.0
        r = checked(d)
        self.assertEqual(r.numbers['joints_with_zero_reference'], 7)
        self.assertNotIn(NOT_SOLID, codes(r))

    def test_engagement_either_side_of_one_millimetre(self):
        for r_out, ok in ((22.05, True), (22.04, False)):         # joint stop from r 21.05
            d = stored_dump('yam')
            link(d, 'link_12')['stop_block']['r_out'] = r_out
            self.assertEqual(starts(checked(d), NO_ENGAGE, 'A1 '), not ok, r_out)


class Notch(unittest.TestCase):
    """A notch counts only as a supported feature at a finite angle on the planned part on the
    joint's rotor, and one valid reference is enough (Codex item 6, Fable W3)."""

    def test_a_record_that_is_no_notch(self):
        for index in ({'made_up': True}, {'kind': 'none: there is no notch'},
                      {'angle_deg': 0.0, 'kind': 'a painted line'},
                      {'angle_deg': 'east', 'kind': 'a notch on the pad rim'}, 'yes', True):
            d = stored_dump('yam', 'gen-v2')
            d['links'][0].update(stop_block=None, index=index)
            r = checked(d)
            self.assertTrue(starts(r, NO_REFERENCE, 'A1 '), index)
            self.assertEqual(r.verdict, 'fail', index)       # a 2b failure fails the rule

    def test_R2_53_words_that_hold_the_name_are_no_notch(self):
        # Codex EXO-877 item 6 (st_stops.py): gen-v2 YAM link_12 with no stop and the index
        # kind 'no notch on the pad rim is cut' passed 2b; the kind must begin with the feature
        for kind, ok in (('no notch on the pad rim is cut', False),
                         ('there is not a notch on the pad rim', False),
                         ('a notch on the pad rim', True),
                         ('a notch on the pad rim at module +X, read against the stator\'s mark '
                          'at the URDF zero; the pad is keyed to the rotor (EXO-370)', True)):
            d = stored_dump('yam', 'gen-v2')
            d['links'][0].update(stop_block=None, index=dict(PAD_NOTCH, kind=kind))
            r = checked(d)
            self.assertEqual(starts(r, NO_REFERENCE, 'A1 '), not ok, kind)

    def test_R2_54_a_notch_is_drawn_geometry_not_a_label(self):
        # EXO-845 W4 (probe index_label): Kinova Gen3 gen-v0, link_12 without its stop and an
        # index {kind, angle_deg} alone: 2b took it as A1's zero (a continuous joint)
        d = stored_dump('kinova_gen3')
        link(d, 'link_12').update(stop_block=None, index={'kind': 'a notch on the pad rim',
                                                          'angle_deg': 12.0})
        r = checked(d)
        self.assertTrue(starts(r, NO_REFERENCE, 'A1 '))
        self.assertIn('no drawn notch', texts(r, NO_REFERENCE)[0])
        pad_r = link(d, 'link_12')['pad']['r']
        for notch, ok in ((dict(PAD_NOTCH), True),
                          (dict(PAD_NOTCH, r_out=pad_r - 0.5), False),    # inside the rim
                          (dict(PAD_NOTCH, width=0.0), False),
                          (dict(PAD_NOTCH, z=[9.0, 10.0]), False)):       # above the pad
            link(d, 'link_12')['index'] = notch
            self.assertEqual(starts(checked(d), NO_REFERENCE, 'A1 '), not ok, notch)

    def test_a_valid_notch_beside_a_stop_that_misses(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['index'] = dict(PAD_NOTCH)
        d['end_link']['stop_block']['r_out'] = 20.5
        r = check(without_interface(d, 'yam'))
        self.assertEqual(r.verdict, 'pass', codes(r))
        self.assertIn('index notch of end_A6', joint_row(r, 'A6')['zero_reference'])

    def test_R2_74_a_notch_needs_its_stator_mark(self):
        # Codex EXO-993 (EXO-1001): Gen3's stator marks deleted passed on the notches alone; a
        # notch turns with its link and the documented stator has no fixed mark of its own
        d = stored_dump('kinova_gen3', 'gen-v5')
        for part in d['links'] + [d['end_link']]:
            if part.get('index'):
                part['index'].pop('stator_mark', None)
        r = check(arm_of(d, 'kinova_gen3'))
        self.assertEqual(r.verdict, 'fail')
        self.assertIn('R2b no zero reference', r.codes)
        self.assertTrue(all('draws no stator mark' in x.text for x in r.reasons
                            if x.code == 'R2b no zero reference'))

    def test_R2_70_the_notch_and_its_stator_mark(self):
        # generator v5 (EXO-916 3): Gen3's continuous joints A1, A3, A5 and its end link A7 are
        # zeroed by drawn notches read against their stator marks
        d = stored_dump('kinova_gen3', 'gen-v5')
        r = checked(d)
        refs = [joint_row(r, m)['zero_reference'] or '' for m in ('A1', 'A3', 'A5', 'A7')]
        self.assertTrue(all(x.startswith('the index notch') for x in refs), refs)
        self.assertEqual(codes_of(r, 'R2b'), [])
        d['links'][0]['index']['stator_mark']['angle_deg'] += 10.0     # mark 10 deg off
        r = checked(d)
        self.assertTrue(starts(r, NO_REFERENCE, 'A1 '))
        self.assertIn('reads against no mark', texts(r, NO_REFERENCE)[0])
        d = stored_dump('kinova_gen3', 'gen-v5')
        d['links'][0]['index']['stator_mark']['r_out'] = 26.5          # inside the stator rim
        self.assertTrue(starts(checked(d), NO_REFERENCE, 'A1 '))
        d = stored_dump('kinova_gen3', 'gen-v5')       # a chord across the pad where the
        L = d['links'][0]                              # notch stands: the rim is cut away
        a = math.radians(L['index']['angle_deg'])
        L['pad']['outline_xy'] = [[26.0 * math.cos(t), 26.0 * math.sin(t)] for t in
                                  [math.radians(k) for k in range(0, 360, 5)]
                                  if math.cos(t - a) < 0.9]
        r = checked(d)
        self.assertTrue(starts(r, NO_REFERENCE, 'A1 '))
        self.assertIn('cut away by the pad', texts(r, NO_REFERENCE)[0])

    def test_a_notch_on_another_rotor_or_a_refused_part(self):
        d = stored_dump('yam')                                    # A6's rotor is bare
        link(d, 'link_56')['index'] = dict(PAD_NOTCH)
        self.assertTrue(starts(checked(d), NO_REFERENCE, 'A6 '))
        d = stored_dump('yam')
        link(d, 'link_12').update(status='refused', index=dict(PAD_NOTCH))
        self.assertTrue(starts(checked(d), NO_REFERENCE, 'A1 '))


if __name__ == '__main__':
    unittest.main()
