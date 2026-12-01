"""The package as agreed (EXO-614): its layout, the rule interface, the documents in step with
the code, standard library only, independent of tools/ and fusion_scripts/, fixtures intact,
and the parity harness's comparison."""
import ast
import hashlib
import json
import os
import re
import sys
import unittest

from checker import parity, run
from checker.common.arm import REPO
from checker.common.results import FAIL, PASS, Reason, RuleResult
from checker.common.testing import patched_dump
from checker.rules import RULES

CHECKER = os.path.join(REPO, 'checker')
RULE_DIRS = ('rule1_builds', 'rule2_matches_robot', 'rule3_no_extra_reach', 'rule4_coverage',
             'rule5_printable')
NOT_CONSTANTS = ('RULE', 'TITLE', 'REASONS', 'NUMBERS')
EM_DASH = chr(0x2014)
STDLIB = set(getattr(sys, 'stdlib_module_names', ())) or {   # Python 3.9 has no list
    'argparse', 'ast', 'collections', 'contextlib', 'copy', 'functools', 'gzip', 'hashlib',
    'inspect', 'io', 'itertools', 'json', 'math', 'os', 're', 'random', 'shutil', 'struct',
    'sys', 'tempfile', 'time', 'traceback', 'types', 'unittest', 'xml'}


def py_files():
    for root, dirs, files in os.walk(CHECKER):
        dirs[:] = [d for d in dirs if d not in ('fixtures', '__pycache__')]
        for f in files:
            if f.endswith('.py'):
                yield os.path.join(root, f)


class Layout(unittest.TestCase):

    def test_five_rule_directories_in_order(self):
        self.assertEqual([p.__name__.split('.')[-1] for p in RULES], list(RULE_DIRS))
        for k, (pkg, d) in enumerate(zip(RULES, RULE_DIRS), 1):
            self.assertEqual(pkg.RULE, k)
            self.assertTrue(callable(pkg.check))
            for f in ('README.md', 'CHECKLIST.md', 'check.py', 'scorer3.py', '__init__.py',
                      os.path.join('tests', '__init__.py'), os.path.join('tests', 'fixtures')):
                self.assertTrue(os.path.exists(os.path.join(CHECKER, d, f)), (d, f))
            for fn in ('stored_verdict', 'stored_numbers', 'stored_codes'):
                self.assertTrue(callable(getattr(pkg.scorer3, fn)), (d, fn))
        for f in ('README.md', 'CONTRIBUTING.md', 'run.py', 'parity.py', 'rules.py'):
            self.assertTrue(os.path.isfile(os.path.join(CHECKER, f)), f)

    def test_readme_names_every_constant_reason_and_number(self):
        for pkg, d in zip(RULES, RULE_DIRS):
            readme = open(os.path.join(CHECKER, d, 'README.md')).read()
            src = open(os.path.join(CHECKER, d, 'check.py')).read()
            consts = [n for n in re.findall(r'^([A-Z][A-Z0-9_]+) = ', src, re.M)
                      if n not in NOT_CONSTANTS]
            for n in consts:
                self.assertTrue(n in readme, '%s: constant %s not in README' % (d, n))
            for code in pkg.check.__globals__['REASONS']:
                self.assertTrue('`%s`' % code in readme, '%s: reason %r not in README'
                                % (d, code))
            for n in pkg.check.__globals__['NUMBERS']:
                self.assertTrue(n in readme, '%s: number %s not in README' % (d, n))

    def test_checklist_ids_are_unique(self):
        for k, d in enumerate(RULE_DIRS, 1):
            text = open(os.path.join(CHECKER, d, 'CHECKLIST.md')).read()
            ids = re.findall(r'\*\*(R%d-\d\d)\*\*' % k, text)
            self.assertGreater(len(ids), 10, d)
            self.assertEqual(len(ids), len(set(ids)), d)

    def test_every_module_says_what_it_is(self):
        for p in py_files():
            tree = ast.parse(open(p).read())
            if os.path.basename(p) == '__init__.py' and not tree.body:
                continue
            self.assertTrue(ast.get_docstring(tree), p)


class Independence(unittest.TestCase):

    def test_standard_library_only_and_nothing_from_tools_or_the_generator(self):
        for p in py_files():
            tree = ast.parse(open(p).read())
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    names = [a.name for a in node.names]
                elif isinstance(node, ast.ImportFrom):
                    if node.level:
                        continue
                    names = [node.module]
                else:
                    continue
                for n in names:
                    top = n.split('.')[0]
                    self.assertTrue(top == 'checker' or top in STDLIB,
                                    '%s imports %s' % (p, n))
            src = open(p).read()
            for line in src.splitlines():
                line = line.strip()
                if line.startswith(('import ', 'from ')) and any(
                        bad in line for bad in ('score_arm', 'fusion_scripts', 'sweepgen',
                                                'armgen', 'pairgen', 'BuildArm')):
                    self.fail('%s: %s' % (p, line))

    def test_no_em_dash(self):
        for root, dirs, files in os.walk(CHECKER):
            dirs[:] = [d for d in dirs if d not in ('audit_scripts', '__pycache__')]
            for f in files:
                if f.endswith(('.py', '.md')):
                    text = open(os.path.join(root, f), encoding='utf-8').read()
                    self.assertNotIn(EM_DASH, text, os.path.join(root, f))


class Fixtures(unittest.TestCase):

    def test_every_patch_fixture_rebuilds_on_its_committed_base(self):
        n = 0
        for d in RULE_DIRS:
            fx_dir = os.path.join(CHECKER, d, 'tests', 'fixtures')
            for f in sorted(os.listdir(fx_dir)):
                if not f.endswith('.patch.json'):
                    continue
                fx = json.load(open(os.path.join(fx_dir, f)))
                for k in ('what', 'source_issue', 'expected', 'reproduction', 'base', 'patch'):
                    self.assertIn(k, fx, (d, f))
                with open(os.path.join(REPO, fx['base']['path']), 'rb') as fh:
                    self.assertEqual(hashlib.sha256(fh.read()).hexdigest(),
                                     fx['base']['sha256'], (d, f))
                self.assertEqual(patched_dump(fx)['format'], 'exo-plan-dump/1')
                n += 1
        self.assertGreater(n, 80)

    def test_gen_v2_dumps_are_the_stored_ones(self):
        import gzip
        fx = os.path.join(CHECKER, 'common', 'tests', 'fixtures', 'dumps_gen_v2')
        man = json.load(open(os.path.join(fx, 'MANIFEST.json')))
        for name, rec in man['files'].items():
            with gzip.open(os.path.join(fx, name + '.gz'), 'rb') as fh:
                self.assertEqual(hashlib.sha256(fh.read()).hexdigest(), rec['sha256'], name)


class Parity(unittest.TestCase):

    def card(self, ok=True, planned=5):
        v1 = {'rules': {'1': {'pass': ok, 'links_planned': planned, 'links_needed': 5,
                              'end_link': 'planned and valid',
                              'codes': [] if ok else ['R1 link missing']}}}
        return {}, v1

    def test_compare(self):
        pkg = RULES[0]
        v0, v1 = self.card()
        nums = {'links_planned': 5, 'links_needed': 5, 'end_link': 'planned and valid'}
        r = RuleResult(1, 'Builds', PASS, numbers=nums)
        self.assertEqual(parity.compare(pkg, r, v0, v1), ('same', []))
        r = RuleResult(1, 'Builds', PASS, numbers=dict(nums, links_planned=4))
        self.assertEqual(parity.compare(pkg, r, v0, v1)[0], 'numbers')
        r = RuleResult(1, 'Builds', FAIL, [Reason('R1 link missing', 'x')], numbers=nums)
        cell, diffs = parity.compare(pkg, r, v0, v1)
        self.assertEqual(cell, 'VERDICT')
        self.assertTrue(any(x.startswith('codes') for x in diffs))
        self.assertTrue(parity.same_value([1.0, {'a': 2.0}], [1.0 + 1e-12, {'a': 2.0}]))
        self.assertFalse(parity.same_value(1.0, 1.001))

    def test_run_card_of_a_stub(self):
        from checker.common.testing import stored_arm
        card = run.check_arm(stored_arm('yam'), rule_numbers=(1, 2, 3, 5))
        self.assertEqual(card['verdict'], 'NOT CHECKED')
        self.assertEqual(card['rules']['4']['verdict'], 'skipped')
        self.assertIn('| yam | gen-v0 |', run.table_row(card))


if __name__ == '__main__':
    unittest.main()
