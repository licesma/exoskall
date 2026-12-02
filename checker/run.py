"""Check one planned arm, or every arm of a dump directory, against the five rules.

    python3 -I checker/run.py --dump scores/gen-v0__criteria-v0/dumps/yam.plan.json
    python3 -I checker/run.py --dumps scores/gen-v0__criteria-v0/dumps [--arms yam,ur5e]

Options: --corpus (default arms/corpus.json), --rules 1,2,3,5 (default all five; rule 4 is the
slow one), --robot-meshes KEY=DIR (the robot's own mesh files, for rules 3 and 4; repeatable;
default: the arm's vendored meshes in checker/common/robot_models, if any),
--out DIR (write one JSON card per arm), --urdf PATH (one arm only: another URDF, tests).

For each arm it prints one card (every rule's verdict, named reasons, numbers and what was not
checked) and, at the end, one table row per arm. There is no rule logic here: each rule's
`check(arm)` decides (checker/rules.py lists them in order), and
checker.common.results.arm_verdict combines them (REPRODUCED only if all five pass). A rule
that raises, or returns anything but its own RuleResult (another rule's number, None), is shown
as ERROR (the arm's verdict too) and the run goes on; --strict re-raises.
"""
import argparse
import json
import os
import sys
import time
import traceback

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
if REPO not in sys.path:
    sys.path.insert(0, REPO)

from checker.common.arm import DEFAULT_CORPUS, load_arm  # noqa: E402
from checker.common.dump import DumpError, generator_version  # noqa: E402
from checker.common.results import (FAIL, NOT_CHECKED, NOT_IMPLEMENTED, PASS,  # noqa: E402
                                    RuleResult, arm_verdict)
from checker.rules import RULES  # noqa: E402

FORMAT = 'exo-checker-card/1'
LEVEL = ('plan level: the planner\'s geometry as data (the plan dump), judged with the '
         'checker\'s own constants and proxies; no CAD, no print')
CELL = {PASS: 'pass', FAIL: 'FAIL', NOT_CHECKED: 'n/c', NOT_IMPLEMENTED: 'n/i'}
TABLE_HEAD = ('| arm | generator | plan | verdict | R1 | R2 | R3 | R4 | R5 | first reason |\n'
              '|---|---|---|---|---|---|---|---|---|---|')


def check_arm(arm, rule_numbers=(1, 2, 3, 4, 5), strict=False, rules=RULES):
    """The card of one LoadedArm: each selected rule's result (or error), the arm verdict.
    `rules` are the five rule packages (checker/rules.py; tests pass stand-ins)."""
    results, rows, times = [], {}, {}
    for pkg in rules:
        if pkg.RULE not in rule_numbers:
            rows[str(pkg.RULE)] = {'rule': pkg.RULE, 'title': pkg.TITLE, 'verdict': 'skipped'}
            continue
        t0 = time.time()
        try:
            r = pkg.check(arm)
            if not isinstance(r, RuleResult) or r.rule != pkg.RULE:
                raise TypeError('rule %d returned %r, not its own RuleResult' % (
                    pkg.RULE, getattr(r, 'rule', r)))
        except Exception as e:
            if strict:
                raise
            rows[str(pkg.RULE)] = {'rule': pkg.RULE, 'title': pkg.TITLE, 'verdict': 'error',
                                   'error': '%s: %s' % (type(e).__name__, e),
                                   'trace': traceback.format_exc()[-2000:]}
        else:
            results.append(r)
            rows[str(pkg.RULE)] = r.to_dict()
        times[str(pkg.RULE)] = round(time.time() - t0, 2)
    verdict, not_judged = arm_verdict(results)
    if any(v.get('verdict') == 'error' for v in rows.values()):
        verdict = 'ERROR'
    d = arm.dump
    return {'format': FORMAT, 'level': LEVEL, 'arm': arm.key,
            'generator': generator_version(d), 'plan_status': d.get('status'),
            'dump': arm.dump_path, 'urdf': arm.urdf_path, 'verdict': verdict,
            'not_judged': not_judged, 'rules': rows, 'time_s': times}


def print_card(card, out=sys.stdout):
    w = out.write
    w('\n== %s (%s, plan %s): %s%s\n' % (card['arm'], card['generator'], card['plan_status'],
                                        card['verdict'], '' if not card['not_judged'] else
                                        ' (not judged: rule %s)' % ', '.join(
                                            str(k) for k in card['not_judged'])))
    for k in '12345':
        r = card['rules'][k]
        w('  rule %s %s: %s\n' % (k, r['title'], r['verdict']))
        if r['verdict'] == 'error':
            w('    error: %s\n' % r['error'])
        for x in r.get('reasons', []):
            w('    %s: %s\n' % (x['code'], x['text']))
        if r.get('numbers'):
            w('    numbers: %s\n' % json.dumps(r['numbers'], sort_keys=True, default=str)[:400])
        for x in r.get('not_checked', []):
            w('    not checked: %s\n' % x)


def table_row(card):
    def cell(k):
        v = card['rules'][k]['verdict']
        return CELL.get(v, {'error': 'ERR', 'skipped': '-'}.get(v, v))
    first = ''
    for k in '12345':
        rs = card['rules'][k].get('reasons') or []
        if rs:
            first = rs[0]['code']
            break
    return '| %s | %s | %s | %s | %s | %s |' % (
        card['arm'], card['generator'], card['plan_status'], card['verdict'],
        ' | '.join(cell(k) for k in '12345'), first)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--dump', help='one plan dump (<arm>.plan.json)')
    src.add_argument('--dumps', help='a directory of plan dumps: every <arm>.plan.json in it')
    ap.add_argument('--arms', default='', help='comma separated arm keys (with --dumps)')
    ap.add_argument('--corpus', default=DEFAULT_CORPUS)
    ap.add_argument('--rules', default='1,2,3,4,5', help='comma separated rule numbers')
    ap.add_argument('--robot-meshes', action='append', default=[],
                    help='KEY=DIR: the robot\'s own mesh files for arm KEY (rules 3 and 4); '
                    'default: its vendored meshes (checker/common/robot_models), if any')
    ap.add_argument('--urdf', help='another URDF for the one --dump arm (tests only)')
    ap.add_argument('--out', help='write one JSON card per arm into this directory')
    ap.add_argument('--strict', action='store_true', help='a rule that raises stops the run')
    a = ap.parse_args(argv)
    rule_numbers = tuple(int(x) for x in a.rules.split(',') if x.strip())
    meshes = dict(x.split('=', 1) for x in a.robot_meshes)
    if a.dump:
        paths = [a.dump]
    else:
        only = [k for k in a.arms.split(',') if k]
        paths = sorted(os.path.join(a.dumps, f) for f in os.listdir(a.dumps)
                       if f.endswith('.plan.json') and (not only or f[:-10] in only))
    rows = []
    for p in paths:
        key = os.path.basename(p)[:-len('.plan.json')] if p.endswith('.plan.json') else None
        try:
            arm = load_arm(p, a.corpus, key=None, urdf_path=a.urdf if a.dump else None,
                           robot_meshes=meshes.get(key))
        except (DumpError, KeyError, ValueError) as e:
            if a.strict:
                raise
            print('\n== %s: cannot be loaded: %s' % (p, e))
            rows.append('| %s | - | - | NOT LOADED | - | - | - | - | - | %s |' % (key, e))
            continue
        card = check_arm(arm, rule_numbers, a.strict)
        print_card(card)
        rows.append(table_row(card))
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            with open(os.path.join(a.out, arm.key + '.json'), 'w') as fh:
                json.dump(card, fh, indent=1, sort_keys=True, default=str)
    print('\n' + TABLE_HEAD)
    for r in rows:
        print(r)
    return 0


if __name__ == '__main__':
    sys.exit(main())
