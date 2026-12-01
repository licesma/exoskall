"""Rule 2b, encoder zero: CHECKLIST.md R2-08 to R2-14, each a planted fault on a stored dump
(or a valid variant) asserted by reason code."""
import unittest

from checker.rule2_matches_robot import check
from checker.rule2_matches_robot.tests.planted import (checked, codes, fixture_arm, link,
                                                       panda_with_end_link, stored_dump, texts)

NO_ENGAGE = 'R2b stop does not engage'
NO_REFERENCE = 'R2b no zero reference'
NO_CONTACT = 'R2b stop has no contact angle'


def zero_codes(result):
    return [c for c in codes(result) if c.startswith('R2b')]


def joint_row(result, module):
    return [j for j in result.information['encoder_zero']['joints'] if j['module'] == module][0]


class EncoderZero(unittest.TestCase):

    def test_R2_08_stop_block_ends_before_the_joint_stop(self):
        r = check(fixture_arm('fable_C3'))
        self.assertIn(NO_ENGAGE, zero_codes(r))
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
        r = checked(d)
        self.assertTrue(any(t.startswith('A1 (joint1): no stop') for t in
                            texts(r, NO_REFERENCE)), codes(r))

    def test_R2_12_a_stop_record_is_not_a_zero_by_itself(self):
        # engaging blocks that overlap at every angle never meet: no contact, no zero
        d = stored_dump('yam')
        link(d, 'link_45')['stop_block']['half_deg'] = 179.0
        r = checked(d)
        self.assertTrue(any(t.startswith('A4 ') for t in texts(r, NO_CONTACT)), codes(r))
        # the unmodified plan: every stop that engages and meets is A1..A5's zero
        r = check(fixture_arm('fable_A1b'))
        self.assertEqual(r.numbers['joints_with_zero_reference'], 5)
        self.assertIn('the stop contact of link_12', joint_row(r, 'A1')['zero_reference'])

    def test_R2_13_index_notch_is_a_zero_reference_without_a_stop(self):
        notch = {'angle_deg': 0.0, 'kind': 'a notch on the pad rim'}
        d = panda_with_end_link(stop=False)
        d['end_link']['index'] = notch
        r = checked(d)
        self.assertNotIn(NO_REFERENCE, codes(r))
        self.assertIn('index notch of end_A7', joint_row(r, 'A7')['zero_reference'])
        # the owner's "planned part": a notch on an inter-joint link counts too
        d = stored_dump('yam')
        link(d, 'link_12')['stop_block'] = None
        link(d, 'link_12')['index'] = notch
        r = checked(d)
        self.assertIn('index notch of link_12', joint_row(r, 'A1')['zero_reference'])
        self.assertFalse(any(t.startswith('A1 ') for t in texts(r, NO_REFERENCE)))
        # and without the notch the joint has none
        d = panda_with_end_link(stop=False)
        self.assertTrue(any(t.startswith('A7 ') for t in texts(checked(d), NO_REFERENCE)))

    def test_R2_14_the_declared_sign_is_held_to_the_measured_one(self):
        # 2b reads the shared stop rows, which turn the link stop by the DECLARED sign; a
        # declared sign that is not the measured one fails 2a, so the rule cannot pass on it
        r = check(fixture_arm('fable_A4'))
        self.assertEqual(r.verdict, 'fail')
        self.assertIn('R2a axis sign against the frame', codes(r))
        a4 = joint_row(r, 'A4')
        self.assertEqual(a4['sign'], 1)                          # the declared sign, flipped
        self.assertIn('the stop contact of link_45', a4['zero_reference'])
        r = check(fixture_arm('fable_A1b'))                      # unflipped: measured = declared
        self.assertEqual([j['sign'] for j in r.information['encoder_zero']['joints']],
                         [m['axis_sign'] for m in r.information['axes']['modules']])


if __name__ == '__main__':
    unittest.main()
