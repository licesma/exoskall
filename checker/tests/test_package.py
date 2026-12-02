"""The package as agreed (EXO-614): its layout, the rule interface, the documents in step with
the code, the standard library and the pinned libraries only (EXO-885: checker/requirements.txt,
the environment of checker/environment.py), independent of tools/ and fusion_scripts/,
fixtures intact, and the parity harness's comparison."""
import ast
import hashlib
import importlib.util
import json
import os
import re
import sys
import sysconfig
import unittest

from checker import environment, parity, run
from checker.common.arm import REPO
from checker.common.results import FAIL, PASS, Reason, RuleResult
from checker.common.testing import patched_dump
from checker.rules import RULES

CHECKER = os.path.join(REPO, 'checker')
RULE_DIRS = ('rule1_builds', 'rule2_matches_robot', 'rule3_no_extra_reach', 'rule4_coverage',
             'rule5_printable')
NOT_CONSTANTS = ('RULE', 'TITLE', 'REASONS', 'NUMBERS')
EM_DASH = chr(0x2014)
# The files that run before the environment is entered or under another interpreter
# (tools/run_corpus.py imports checker.common.results with the system Python 3.9): standard
# library only, whatever the rest imports
STDLIB_ONLY = ('environment.py', '__init__.py', os.path.join('common', '__init__.py'),
               os.path.join('common', 'results.py'))
STDLIB_DIR = os.path.realpath(sysconfig.get_paths()['stdlib'])


def is_stdlib(name):
    """Is `name` a standard library module (built in, or found under the stdlib directory and
    not in site-packages)? Python 3.9 has no sys.stdlib_module_names."""
    if name in sys.builtin_module_names:
        return True
    names = getattr(sys, 'stdlib_module_names', None)
    if names is not None:
        return name in names
    spec = importlib.util.find_spec(name)
    if spec is None or spec.origin is None:
        return False
    origin = os.path.realpath(spec.origin)
    return origin.startswith(STDLIB_DIR) and 'site-packages' not in origin


def read(path):
    with open(path, encoding='utf-8') as fh:
        return fh.read()


def py_files():
    for root, dirs, files in os.walk(CHECKER):
        dirs[:] = [d for d in dirs if d not in ('fixtures', '__pycache__')]
        for f in files:
            if f.endswith('.py'):
                yield os.path.join(root, f)


class Layout(unittest.TestCase):

    def test_five_rule_directories_in_order(self):
        self.assertEqual([p.__name__.split('.')[-1] for p in RULES], list(RULE_DIRS))
        from checker import rules            # the ordered tuple only (EXO-880: an uncalled
        self.assertEqual([n for n in vars(rules) if not n.startswith('_')    # lookup removed)
                          and callable(vars(rules)[n])], [])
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
            readme = read(os.path.join(CHECKER, d, 'README.md'))
            src = read(os.path.join(CHECKER, d, 'check.py'))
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
            text = read(os.path.join(CHECKER, d, 'CHECKLIST.md'))
            ids = re.findall(r'\*\*(R%d-\d\d)\*\*' % k, text)
            self.assertGreater(len(ids), 10, d)
            self.assertEqual(len(ids), len(set(ids)), d)

    def test_every_module_says_what_it_is(self):
        for p in py_files():
            tree = ast.parse(read(p))
            if os.path.basename(p) == '__init__.py' and not tree.body:
                continue
            self.assertTrue(ast.get_docstring(tree), p)


class Independence(unittest.TestCase):

    def test_standard_and_pinned_libraries_only_and_nothing_from_tools_or_the_generator(self):
        pinned = set(environment.IMPORTS.values())
        bootstrap = set(os.path.join(CHECKER, f) for f in STDLIB_ONLY)
        for p in py_files():
            tree = ast.parse(read(p))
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
                    ok = top == 'checker' or is_stdlib(top) or (
                        top in pinned and p not in bootstrap)
                    self.assertTrue(ok, '%s imports %s' % (p, n))
            src = read(p)
            for line in src.splitlines():
                line = line.strip()
                if line.startswith(('import ', 'from ')) and any(
                        bad in line for bad in ('score_arm', 'fusion_scripts', 'sweepgen',
                                                'armgen', 'pairgen', 'BuildArm')):
                    self.fail('%s: %s' % (p, line))

    def test_the_pinned_environment(self):
        # EXO-885: exact pins, every direct library among them, and the suite runs in them
        pins = environment.pins()
        self.assertTrue(pins)
        for name in environment.IMPORTS:
            self.assertIn(name, pins)
        self.assertEqual(environment.pin_problems(), [])
        self.assertTrue(environment.in_environment())

    def test_a_missing_environment_names_its_setup(self):
        # EXO-885: run.py and parity.py never run outside the pinned environment: with none
        # they exit 2 naming the one command that makes it
        import subprocess
        env = dict(os.environ, **{environment.VENV_VAR: os.path.join(REPO, 'no_such_venv')})
        env.pop(environment.REEXEC_VAR, None)
        for script in ('run.py', 'parity.py'):
            p = subprocess.run([sys.executable, '-I', os.path.join(CHECKER, script), '--help'],
                               env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self.assertEqual(p.returncode, environment.EXIT_NO_ENVIRONMENT, script)
            self.assertIn(environment.SETUP, p.stderr.decode(), script)

    def test_another_interpreter_enters_the_environment(self):
        # tools/run_corpus.py starts run.py with the system Python (3.9): it re-executes itself
        # in the environment, from a checkout or an export
        import subprocess
        outside = '/usr/bin/python3'
        if not os.path.isfile(outside):
            self.skipTest('no system Python here')
        env = dict(os.environ)
        env.pop(environment.REEXEC_VAR, None)
        p = subprocess.run([outside, '-I', os.path.join(CHECKER, 'run.py'), '--help'], env=env,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertEqual(p.returncode, 0, p.stderr.decode())
        p = subprocess.run([outside, '-I', os.path.join(CHECKER, 'environment.py'), 'check'],
                           env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertEqual(p.returncode, 0, p.stderr.decode())
        self.assertIn('pins held', p.stdout.decode())

    def test_no_em_dash(self):
        for root, dirs, files in os.walk(CHECKER):
            dirs[:] = [d for d in dirs if d not in ('audit_scripts', '__pycache__')]
            for f in files:
                if f.endswith(('.py', '.md')):
                    text = read(os.path.join(root, f))
                    self.assertNotIn(EM_DASH, text, os.path.join(root, f))


class Fixtures(unittest.TestCase):

    def test_every_patch_fixture_rebuilds_on_its_committed_base(self):
        n = 0
        for d in RULE_DIRS:
            fx_dir = os.path.join(CHECKER, d, 'tests', 'fixtures')
            for f in sorted(os.listdir(fx_dir)):
                if not f.endswith('.patch.json'):
                    continue
                fx = json.loads(read(os.path.join(fx_dir, f)))
                for k in ('what', 'source_issue', 'expected', 'reproduction', 'base', 'patch'):
                    self.assertIn(k, fx, (d, f))
                with open(os.path.join(REPO, fx['base']['path']), 'rb') as fh:
                    self.assertEqual(hashlib.sha256(fh.read()).hexdigest(),
                                     fx['base']['sha256'], (d, f))
                self.assertEqual(patched_dump(fx)['format'], 'exo-plan-dump/1')
                n += 1
        self.assertGreater(n, 80)

    def test_gen_v5_dumps_are_the_stored_ones(self):
        import gzip
        fx = os.path.join(CHECKER, 'common', 'tests', 'fixtures', 'dumps_gen_v5')
        man = json.loads(read(os.path.join(fx, 'MANIFEST.json')))
        self.assertEqual(len(man['files']), 7)
        for name, rec in man['files'].items():
            with gzip.open(os.path.join(fx, name + '.gz'), 'rb') as fh:
                self.assertEqual(hashlib.sha256(fh.read()).hexdigest(), rec['sha256'], name)

    def test_gen_v2_dumps_are_the_stored_ones(self):
        import gzip
        fx = os.path.join(CHECKER, 'common', 'tests', 'fixtures', 'dumps_gen_v2')
        man = json.loads(read(os.path.join(fx, 'MANIFEST.json')))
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

    def test_run_card_of_stand_in_rules(self):
        # the runner's own logic, independent of which real rules are still stubs
        from types import SimpleNamespace
        from checker.common.results import NOT_CHECKED
        from checker.common.testing import stored_arm

        def rule(k, verdict=NOT_CHECKED, boom=False):
            def check(arm):
                if boom:
                    raise RuntimeError('planted')
                return RuleResult(k, 'r%d' % k, verdict, [] if verdict == PASS else
                                  [Reason('R%d x' % k, 'planted')])
            return SimpleNamespace(RULE=k, TITLE='r%d' % k, check=check)
        arm = stored_arm('yam')
        card = run.check_arm(arm, rules=[rule(k) for k in range(1, 6)])
        self.assertEqual((card['verdict'], card['not_judged']), ('NOT CHECKED', [1, 2, 3, 4, 5]))
        card = run.check_arm(arm, rule_numbers=(1, 2, 3, 5),
                             rules=[rule(k, PASS) for k in range(1, 6)])
        self.assertEqual(card['rules']['4']['verdict'], 'skipped')
        self.assertEqual((card['verdict'], card['not_judged']), ('NOT CHECKED', [4]))
        card = run.check_arm(arm, rules=[rule(k, PASS) for k in range(1, 6)])
        self.assertEqual(card['verdict'], 'REPRODUCED')
        card = run.check_arm(arm, rules=[rule(k, FAIL if k == 3 else PASS)
                                         for k in range(1, 6)])
        self.assertEqual(card['verdict'], 'FAILED')
        self.assertTrue(run.table_row(card).endswith('| R3 x |'))
        card = run.check_arm(arm, rules=[rule(k, PASS, boom=(k == 2)) for k in range(1, 6)])
        self.assertEqual((card['verdict'], card['rules']['2']['verdict']), ('ERROR', 'error'))
        # Codex EXO-877 item 9 (runner.py): a rule returning another rule's result, or none,
        # is an error of that rule, inside the boundary (it was REPRODUCED, or AttributeError)
        swapped = [rule(k, PASS) for k in range(1, 6)]
        swapped[0].check, swapped[1].check = swapped[1].check, swapped[0].check
        card = run.check_arm(arm, rules=swapped)
        self.assertEqual((card['verdict'], card['rules']['1']['verdict']), ('ERROR', 'error'))
        self.assertIn('rule 1 returned 2', card['rules']['1']['error'])
        broken = [rule(k, PASS) for k in range(1, 6)]
        broken[0].check = lambda a: None
        self.assertEqual(run.check_arm(arm, rules=broken)['verdict'], 'ERROR')
        with self.assertRaises(TypeError):
            run.check_arm(arm, strict=True, rules=broken)
        with self.assertRaises(RuntimeError):
            run.check_arm(arm, strict=True, rules=[rule(k, boom=(k == 2)) for k in range(1, 6)])

    def test_strict_parity_fails_when_nothing_is_compared(self):
        # Codex EXO-877 item 9 (parity_gate.py): --strict exited 0 for an unimplemented rule, a
        # dump that is not the one scored and a set that does not exist
        import contextlib
        import io
        import shutil
        import tempfile
        from types import SimpleNamespace
        from checker.common.testing import stored_dump
        tmp = tempfile.mkdtemp(prefix='checker_parity_')
        self.addCleanup(shutil.rmtree, tmp)
        d = stored_dump('kuka_iiwa14', 'round-4')
        p0 = os.path.join(tmp, 'gen-v3__criteria-v0__scorer-3')
        p1 = os.path.join(tmp, 'gen-v3__criteria-v1__scorer-3')
        os.makedirs(os.path.join(p0, 'dumps'))
        os.makedirs(p1)
        with open(os.path.join(p0, 'dumps', 'kuka_iiwa14.plan.json'), 'w') as fh:
            json.dump(d, fh)
        card = {'rules': {}, 'planner': d['planner'], 'plan_status': d['status'],
                'solve': dict(d['solve'])}
        saved = parity.SCORES, parity.RULES
        parity.SCORES = tmp

        def strict(argv):
            with contextlib.redirect_stdout(io.StringIO()):
                return parity.main(argv + ['--strict'])
        try:
            parity.RULES = [SimpleNamespace(RULE=1, scorer3=RULES[0].scorer3,
                                            check=lambda a: RuleResult(1, 'stub', PASS))]
            with open(os.path.join(p1, 'kuka_iiwa14.json'), 'w') as fh:
                json.dump(card, fh)
            self.assertEqual(strict(['--rules', '1']), 1)               # differs from the card
            card['solve']['combos_tried'] = (card['solve'].get('combos_tried') or 0) + 1
            with open(os.path.join(p1, 'kuka_iiwa14.json'), 'w') as fh:
                json.dump(card, fh)
            self.assertEqual(strict(['--rules', '1']), 1)               # not the one scored
            self.assertEqual(strict(['--sets', 'no_such_set']), 1)      # nothing selected
        finally:
            parity.SCORES, parity.RULES = saved

    def test_card_provenance_exit_status_and_gzipped_dumps(self):
        # EXO-845 (EXO-891 items 1, 2; I): the card names what made it; run.py exits 1 when an
        # arm could not be judged (ERROR, NOT LOADED), 0 on a judgement, FAILED included; a
        # folder of .plan.json.gz is read; home moved is on the card's front
        import contextlib
        import hashlib
        import io
        import shutil
        import tempfile
        from checker.common.arm import load_arm
        from checker.common.testing import stored_dump_path
        path = stored_dump_path('kuka_iiwa14', 'round-4')
        card = run.check_arm(load_arm(path), rule_numbers=(1, 2))
        pv = card['provenance']
        with open(path, 'rb') as fh:
            self.assertEqual(pv['dump_sha256'], hashlib.sha256(fh.read()).hexdigest())
        self.assertEqual(len(pv['checker']['content_sha256']), 64)
        self.assertEqual(len(pv['urdf_sha256']), 64)
        self.assertEqual(len(pv['corpus_sha256']), 64)
        self.assertEqual(pv['settings']['rule 4']['settings']['pose_tol_mm'], 1.0)
        self.assertEqual(pv['settings']['rule 3'], {'r3b_samples': 1000})
        envr = pv['environment']                  # EXO-885: the interpreter and every pin
        self.assertEqual(envr['packages'], environment.pins())
        self.assertEqual(envr['python'], __import__('platform').python_version())
        self.assertEqual(envr['requirements_sha256'], environment.requirements_sha256())
        self.assertIsNone(card['home_moved'])
        self.assertEqual(run.home_moved({'4': {'numbers': {'home_moved_deg': 20.5,
                                                           'home_moved_max_deg': 12.0},
                                               'information': {'home_note': 'HOME MOVED'}}}),
                         {'deg': 20.5, 'max_deg': 12.0, 'note': 'HOME MOVED'})
        folder = os.path.dirname(path)                      # a folder of .plan.json.gz
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(run.main(['--dumps', folder, '--rules', '1,2']), 0)
        self.assertIn('| kuka_iiwa14 | gen-v3 | partial | FAILED |', out.getvalue())
        tmp = tempfile.mkdtemp(prefix='checker_run_')
        self.addCleanup(shutil.rmtree, tmp)
        with open(os.path.join(tmp, 'yam.plan.json'), 'w') as fh:
            fh.write('{"format": "exo-plan-dump/1"')                  # not JSON: NOT LOADED
        empty = os.path.join(tmp, 'empty')
        os.mkdir(empty)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(run.main(['--dumps', tmp, '--rules', '1']), 1)
            self.assertEqual(run.main(['--dumps', empty, '--rules', '1']), 1)   # no arm judged

    def test_one_definition_of_no_plan(self):
        # EXO-845 (EXO-891 items 3, 4): gen-v3 YAM with status no_plan and its geometry kept
        # failed rule 1 and passed rules 2, 3, 5; without its `failures` claim list rule 4 was
        # NOT CHECKED while the others passed
        from checker.common.testing import arm_of
        from checker.rule2_matches_robot.tests.planted import gen_v3_dump
        from checker.rule4_coverage.check import validate_plan
        d = gen_v3_dump('yam')
        d['status'] = 'no_plan'
        card = run.check_arm(arm_of(d, 'yam'), rule_numbers=(1, 2, 3, 5))
        verdicts = dict((k, card['rules'][k]['verdict']) for k in '1235')
        self.assertEqual(verdicts, {'1': 'fail', '2': 'not checked', '3': 'not checked',
                                    '5': 'not checked'})
        d = gen_v3_dump('yam')
        d.pop('failures')
        arm = arm_of(d, 'yam')
        self.assertIsNone(validate_plan(arm))
        self.assertEqual(arm.plan_problems(), [])

    def test_run_card_of_the_real_rules(self):
        # whatever is implemented today: no rule raises on a stored plan, every verdict is one
        # of the four, and the arm verdict follows from them (rule 4, slow, left out)
        from checker.common.results import VERDICTS
        from checker.common.testing import stored_arm
        card = run.check_arm(stored_arm('yam'), rule_numbers=(1, 2, 3, 5))
        verdicts = dict((k, card['rules'][k]['verdict']) for k in '12345')
        self.assertEqual(verdicts['4'], 'skipped')
        for k in '1235':
            self.assertIn(verdicts[k], VERDICTS, card['rules'][k].get('error'))
        self.assertEqual(card['verdict'], 'FAILED' if FAIL in verdicts.values() else
                         'NOT CHECKED')
        self.assertIn('| yam | gen-v0 |', run.table_row(card))

if __name__ == '__main__':
    unittest.main()
