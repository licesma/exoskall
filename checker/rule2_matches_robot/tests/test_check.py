"""Rule 2 as a whole: the interface, the verdict from its parts, a plan that cannot be judged,
the URDF and the documented module, the README and REASONS in step with every module of the
rule, the scorer-3 code map. The audit findings, one test per CHECKLIST.md line:
test_axes.py (2a), test_encoder_zero.py (2b), test_gripper_mount.py (2c)."""
import ast
import os
import re
import unittest

from checker.common.results import FAIL, NOT_CHECKED, PASS, VERDICTS, RuleResult
from checker.common.testing import load_fixture, patched_dump, stored_arm, stored_dump
from checker.rule2_matches_robot import RULE, TITLE, check, scorer3
from checker.rule2_matches_robot.check import NUMBERS, REASONS, verdict_of
from checker.rule2_matches_robot.finding import Finding
from checker.rule2_matches_robot.tests.planted import (RULE_DIR, arm_of, checked, codes,
                                                        without_interface)

NOT_IN_SCORER3 = ('R2 URDF not verified', 'R2 module is not the documented module',
                  'R2c flange outward sense unknown', 'R2c tool interface part not known',
                  'R2c corpus records disagree')
MODULES = ('check.py', 'axes.py', 'encoder_zero.py', 'gripper_mount.py', 'tool_interface.py',
           'geometry.py', 'finding.py')


def source(name):
    with open(os.path.join(RULE_DIR, name)) as fh:
        return fh.read()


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
        self.assertEqual(set(scorer3.CODE_MAP) | set(NOT_IN_SCORER3), set(REASONS))
        for code in scorer3.CODE_MAP:
            self.assertEqual(scorer3.CODE_MAP[code][:3], 'R2 ', code)


class Documents(unittest.TestCase):
    """The README names every constant of every module of the rule; every code a module fails
    or reports with is in REASONS, and every REASONS code is used."""

    def test_readme_names_every_constant(self):
        readme = source('README.md')
        for name in MODULES:
            for const in re.findall(r'^([A-Z][A-Z0-9_]+) = ', source(name), re.M):
                if const not in ('RULE', 'TITLE', 'REASONS', 'NUMBERS'):
                    self.assertIn(const, readme, '%s: %s' % (name, const))

    def test_every_code_used_is_a_reason_and_every_reason_is_used(self):
        used = set()
        for name in MODULES:
            for node in ast.walk(ast.parse(source(name))):
                if isinstance(node, ast.Str) and re.match(r'R2[abc]? [A-Za-z]', node.s) and \
                        len(node.s) < 60 and name != 'check.py':
                    used.add(node.s)
        used.add('R2 not checked: no plan')
        self.assertTrue(used <= set(REASONS), used - set(REASONS))
        self.assertEqual(set(REASONS) - used, {'R2 URDF not verified',
                                               'R2 module is not the documented module'})


class Verdict(unittest.TestCase):

    def part(self, fails=False, unjudged=False):
        f = Finding()
        if fails:
            f.fail('R2a axis off the URDF axis line', 'planted')
        if unjudged:
            f.cannot_judge('R2c flange pattern unknown', 'planted')
        return f

    def test_fail_beats_not_checked_beats_pass(self):
        self.assertEqual(verdict_of(a=self.part(), b=self.part()).verdict, PASS)
        self.assertEqual(verdict_of(a=self.part(), b=self.part(unjudged=True)).verdict,
                         NOT_CHECKED)
        r = verdict_of(a=self.part(fails=True), b=self.part(unjudged=True))
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(r.numbers, {'a_pass': False, 'b_pass': False})

    def test_no_plan_is_not_checked(self):
        # rule 1 fails a missing plan; rule 2 cannot judge one (as rules 3 and 4)
        d = stored_dump('yam')
        d['urdf_sha256'] = '0' * 64                    # a plan made for another URDF
        d2 = stored_dump('yam')
        d2['modules'] = []                             # no plan geometry
        d3 = stored_dump('yam')
        d3['modules'][2]['R'] = 'not a frame'          # modules that cannot be read
        for dump in (d, d2, d3):
            r = checked(dump)
            self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, ['R2 not checked: no plan']))
        self.assertEqual(scorer3.CODE_MAP['R2 not checked: no plan'], 'R2 no plan')
        card = {'rules': {'2': {'pass': False, 'axes': {'pass': False, 'reasons': ['no plan']}}}}
        self.assertEqual(scorer3.stored_verdict({}, card), NOT_CHECKED)
        d = stored_dump('yam', 'gen-v2')               # a plan without its last module still
        d['modules'].pop()                             # fails (it is a plan)
        self.assertEqual(checked(d).verdict, FAIL)

    def test_a_plan_without_its_urdf_hash_is_not_checked(self):
        d = stored_dump('yam', 'gen-v2')
        del d['urdf_sha256']
        r = check(without_interface(d, 'yam'))
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, ['R2 URDF not verified']))

    def test_a_plan_for_another_module_fails(self):
        for field, value in ((('joint_stop', 'lo_deg'), 155.5), (('stator_r',), 'NaN'),
                             (('pad_t',), 999)):
            d = stored_dump('yam', 'gen-v2')
            rec = d['module']
            for k in field[:-1]:
                rec = rec[k]
            rec[field[-1]] = value
            r = check(without_interface(d, 'yam'))
            self.assertEqual(r.codes, ['R2 module is not the documented module'], field)

    def test_gen_v0_baseline(self):
        # scorer-3's Base test: 2a passes, the last joint has no stop, no end link is planned
        r = check(stored_arm('yam'))
        self.assertTrue(r.numbers['axes_pass'])
        self.assertEqual(codes(r), ['R2b no zero reference', 'R2c no end link'])
        self.assertFalse(r.information['pass_without_gripper_mount'])
        self.assertIn('four M3 positions', r.information['encoder_zero']['four_rotor_positions'])
        self.assertEqual(check(without_interface(stored_dump('yam', 'gen-v2'), 'yam')).verdict,
                         PASS)


if __name__ == '__main__':
    unittest.main()
