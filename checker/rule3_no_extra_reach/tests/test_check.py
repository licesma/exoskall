"""Rule 3 tests: planted faults that must be caught and valid arms that must pass.

CHECKLIST.md (one directory up) lists every finding the audits made for this rule, with its
input fixture in fixtures/ (load it with checker.common.testing.load_fixture and
patched_dump). Write one test per checklist line, named after its id (test_R3_01_...), the
fault planted on a stored dump and the reason code asserted by name. Until the rule is ported
(EXO-613 step 1) only the interface is tested.
"""
import os
import unittest

from checker.common.results import RuleResult, VERDICTS
from checker.common.testing import load_fixture, patched_dump, stored_arm
from checker.rule3_no_extra_reach import RULE, TITLE, check

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Interface(unittest.TestCase):

    def test_returns_a_result_of_this_rule(self):
        for gen in ('gen-v0', 'gen-v2'):
            r = check(stored_arm('yam', gen))
            self.assertIsInstance(r, RuleResult)
            self.assertEqual((r.rule, r.title), (RULE, TITLE))
            self.assertIn(r.verdict, VERDICTS)

    def test_fixtures_rebuild(self):
        for f in sorted(os.listdir(os.path.join(RULE_DIR, 'tests', 'fixtures'))):
            if f.endswith('.patch.json'):
                d = patched_dump(load_fixture(RULE_DIR, f))
                self.assertEqual(d['format'], 'exo-plan-dump/1', f)


if __name__ == '__main__':
    unittest.main()
