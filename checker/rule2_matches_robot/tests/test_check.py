"""Rule 2 as a whole: the interface, the verdict from its parts, a plan that cannot be judged,
the documented module, the gen-v0 baseline and the scorer-3 code map. The audit findings, one
test per CHECKLIST.md line: test_axes.py (2a), test_encoder_zero.py (2b),
test_gripper_mount.py (2c)."""
import os
import unittest

from checker.common.results import FAIL, NOT_CHECKED, PASS, VERDICTS, RuleResult
from checker.common.testing import load_fixture, patched_dump, stored_arm, stored_dump
from checker.rule2_matches_robot import RULE, TITLE, check, scorer3
from checker.rule2_matches_robot.check import NUMBERS, REASONS, Finding, verdict_of
from checker.rule2_matches_robot.tests.planted import RULE_DIR, checked, codes

NOT_IN_SCORER3 = ('R2 no plan', 'R2 module is not the documented module',
                  'R2c tool direction unknown', 'R2c flange pattern unknown')


class Interface(unittest.TestCase):

    def test_returns_a_result_of_this_rule(self):
        for gen in ('gen-v0', 'gen-v2'):
            r = check(stored_arm('yam', gen))
            self.assertIsInstance(r, RuleResult)
            self.assertEqual((r.rule, r.title), (RULE, TITLE))
            self.assertIn(r.verdict, VERDICTS)
            self.assertTrue(set(r.codes) <= set(REASONS), r.codes)
            self.assertTrue(set(r.numbers) <= set(NUMBERS), set(r.numbers) - set(NUMBERS))

    def test_fixtures_rebuild(self):
        for f in sorted(os.listdir(os.path.join(RULE_DIR, 'tests', 'fixtures'))):
            if f.endswith('.patch.json'):
                d = patched_dump(load_fixture(RULE_DIR, f))
                self.assertEqual(d['format'], 'exo-plan-dump/1', f)

    def test_pure_and_repeatable(self):
        arm = stored_arm('franka_panda', 'gen-v2')
        before = repr(arm.dump)
        a, b = check(arm), check(arm)
        self.assertEqual(a.to_dict(), b.to_dict())
        self.assertEqual(repr(arm.dump), before)

    def test_every_code_maps_onto_scorer3(self):
        for code in REASONS:
            if code not in NOT_IN_SCORER3:
                self.assertTrue(scorer3.CODE_MAP[code].startswith('R2 '), code)
        self.assertEqual(set(scorer3.CODE_MAP) | set(NOT_IN_SCORER3), set(REASONS))


class Verdict(unittest.TestCase):

    def part(self, fails=False, unjudged=False):
        f = Finding()
        if fails:
            f.fail('R2a axis off the URDF axis line', 'planted')
        if unjudged:
            f.cannot_judge('R2c tool direction unknown', 'planted')
        return f

    def test_fail_beats_not_checked_beats_pass(self):
        self.assertEqual(verdict_of(a=self.part(), b=self.part()).verdict, PASS)
        self.assertEqual(verdict_of(a=self.part(), b=self.part(unjudged=True)).verdict,
                         NOT_CHECKED)
        r = verdict_of(a=self.part(fails=True), b=self.part(unjudged=True))
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(r.numbers, {'a_pass': False, 'b_pass': False})

    def test_no_plan(self):
        d = stored_dump('yam')
        d['urdf_sha256'] = '0' * 64                    # a plan made for another URDF
        r = checked(d)
        self.assertEqual((r.verdict, r.codes), (FAIL, ['R2 no plan']))
        d = stored_dump('yam')
        d['modules'] = []                              # no plan geometry
        self.assertEqual(checked(d).codes, ['R2 no plan'])

    def test_a_plan_for_another_module_fails(self):
        d = stored_dump('yam', 'gen-v2')
        d['module']['joint_stop']['lo_deg'] -= 5.0
        r = checked(d)
        self.assertEqual(r.codes, ['R2 module is not the documented module'])
        self.assertIn('joint_stop.lo_deg', r.reasons[0].text)

    def test_a_module_on_another_joint_or_a_joint_that_slides(self):
        d = stored_dump('yam')
        d['modules'][0]['joint'] = 'joint2'
        self.assertEqual(checked(d).codes.count('R2a module not on its corpus joint'), 1)
        arm = stored_arm('yam')
        arm.urdf.joints['joint3']['type'] = 'prismatic'
        self.assertIn('R2a joint does not turn', check(arm).codes)

    def test_gen_v0_baseline(self):
        # scorer-3's Base test: 2a passes, the last joint has no stop, no end link is planned
        r = check(stored_arm('yam'))
        self.assertTrue(r.numbers['axes_pass'])
        self.assertEqual(codes(r), ['R2b no zero reference', 'R2c no end link'])
        self.assertFalse(r.information['pass_without_gripper_mount'])
        self.assertIn('four M3 positions', r.information['encoder_zero']['four_rotor_positions'])


if __name__ == '__main__':
    unittest.main()
