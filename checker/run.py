"""Check one planned arm, or every arm of a dump directory, against the five rules.

    python3 -I checker/run.py --dump scores/gen-v0__criteria-v0/dumps/yam.plan.json
    python3 -I checker/run.py --dumps scores/gen-v0__criteria-v0/dumps [--arms yam,ur5e]

Options: --corpus (default arms/corpus.json), --rules 1,2,3,5 (default all five; rule 4 is the
slow one), --robot-meshes KEY=DIR (the robot's own mesh files, for rules 3 and 4; repeatable;
default: the arm's vendored meshes in checker/common/robot_models, if any),
--out DIR (write one JSON card per arm), --urdf PATH (one arm only: another URDF, tests).

For each arm it prints one card (every rule's verdict, named reasons, numbers and what was not
checked, where home moved for rule 4, and the card's provenance: the checker's commit and the
content hash of its files, the interpreter and every pinned library's version, the dump's,
URDF's and corpus's sha256, each rule's settings) and, at the end, one table row per arm. Dumps
are `<arm>.plan.json` or `<arm>.plan.json.gz`.

Exit status: 0 when every arm was judged (FAILED and NOT CHECKED included: a judgement); 1 when
one could not be: a rule raised (ERROR) or a dump could not be loaded (NOT LOADED); 2 when the
checker's environment is missing or does not hold its pins. Started by any Python (tools/
run_corpus.py uses the system 3.9), run.py re-executes itself with the environment's
(checker/environment.py, EXO-885).

There is no rule logic here: each rule's `check(arm)` decides (checker/rules.py lists them in
order), and checker.common.results.arm_verdict combines them (REPRODUCED only if all five pass).
A rule that raises, or returns anything but its own RuleResult (another rule's number, None), is
shown as ERROR (the arm's verdict too) and the run goes on; --strict re-raises.
"""
import argparse
import hashlib
import inspect
import json
import os
import subprocess
import sys
import time
import traceback

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
if REPO not in sys.path:
    sys.path.insert(0, REPO)

from checker import environment  # noqa: E402  (standard library only)
if __name__ == '__main__':
    environment.enter(__file__)       # the pinned environment, or exit 2 naming its setup

from checker.common.arm import DEFAULT_CORPUS, load_arm  # noqa: E402
from checker.common.dump import DumpError, generator_version  # noqa: E402
from checker.common.results import (FAIL, NOT_CHECKED, PASS, RuleResult,  # noqa: E402
                                    arm_verdict)
from checker.rules import RULES  # noqa: E402

FORMAT = 'exo-checker-card/1'
LEVEL = ('plan level: the planner\'s geometry as data (the plan dump), judged with the '
         'checker\'s own constants and proxies; no CAD, no print')
CELL = {PASS: 'pass', FAIL: 'FAIL', NOT_CHECKED: 'n/c'}
TABLE_HEAD = ('| arm | generator | plan | verdict | R1 | R2 | R3 | R4 | R5 | first reason |\n'
              '|---|---|---|---|---|---|---|---|---|---|')


CHECKER = os.path.join(REPO, 'checker')
_CHECKER_ID = {}
_ENVIRONMENT = {}


def environment_of_run():
    """The interpreter and every pinned library version this process runs with
    (checker.environment.describe), computed once per process."""
    if not _ENVIRONMENT:
        _ENVIRONMENT.update(environment.describe())
    return dict(_ENVIRONMENT)


def checker_identity():
    """Which checker judged: {'commit': the git commit of the checker's directory or None (an
    export has no git), 'dirty': whether its files differ from that commit (None without git),
    'content_sha256': the sha256 over every file of the package (path and bytes, __pycache__
    left out), which names the code with or without git}. Computed once per process."""
    if not _CHECKER_ID:
        h = hashlib.sha256()
        for root, dirs, files in os.walk(CHECKER):
            dirs[:] = sorted(d for d in dirs if d != '__pycache__')
            for f in sorted(files):
                if f.endswith('.pyc'):
                    continue
                p = os.path.join(root, f)
                h.update(os.path.relpath(p, CHECKER).encode() + b'\0')
                with open(p, 'rb') as fh:
                    h.update(fh.read())
        commit = dirty = None
        try:
            commit = subprocess.check_output(['git', '-C', CHECKER, 'rev-parse', 'HEAD'],
                                             stderr=subprocess.DEVNULL).decode().strip()
            dirty = bool(subprocess.check_output(
                ['git', '-C', CHECKER, 'status', '--porcelain', '--', '.'],
                stderr=subprocess.DEVNULL).strip())
        except (OSError, subprocess.CalledProcessError):
            pass
        _CHECKER_ID.update(commit=commit, dirty=dirty, content_sha256=h.hexdigest())
    return dict(_CHECKER_ID)


def file_sha256(path):
    """sha256 of a file, None when there is no such file."""
    if not path or not os.path.isfile(path):
        return None
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def rule_settings(pkg):
    """The settings a rule's check ran with: the defaults of its `check` parameters after `arm`
    (rule 4's Settings as a dict), as run.py calls it."""
    out = {}
    try:
        params = list(inspect.signature(pkg.check).parameters.values())[1:]
    except (TypeError, ValueError):
        return out
    for p in params:
        if p.default is not inspect.Parameter.empty:
            v = p.default
            out[p.name] = v._asdict() if hasattr(v, '_asdict') else v
    return out


def provenance(arm, rules):
    """What a card was made from and by (EXO-845: a card could not be traced): the checker
    (`checker_identity`), its environment (`environment_of_run`: the interpreter and each pinned
    library's version, EXO-885), the dump (its path and the sha256 of its file; of its
    canonical JSON when it has no file), the URDF and the corpus files' sha256, each rule's
    settings."""
    dump_file = file_sha256(arm.dump_path)
    corpus = getattr(arm, 'corpus_path', None)
    return {'checker': checker_identity(), 'environment': environment_of_run(),
            'dump_sha256': dump_file or hashlib.sha256(json.dumps(
                arm.dump, sort_keys=True, default=str).encode()).hexdigest(),
            'dump_sha256_of': 'file' if dump_file else 'canonical JSON',
            'urdf_sha256': arm.urdf_sha256, 'corpus': corpus,
            'corpus_sha256': file_sha256(corpus),
            'settings': dict(('rule %d' % pkg.RULE, rule_settings(pkg)) for pkg in rules)}


def home_moved(rows):
    """Rule 4's home, when it moved off the URDF zero (a contact there), for the card's front:
    {'deg', 'max_deg', 'note'}; None when rule 4 did not run or home is the URDF zero."""
    r4 = rows.get('4') or {}
    nums = r4.get('numbers') or {}
    deg = nums.get('home_moved_deg')
    if not deg:
        return None
    return {'deg': deg, 'max_deg': nums.get('home_moved_max_deg'),
            'note': (r4.get('information') or {}).get('home_note')}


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
            'not_judged': not_judged, 'home_moved': home_moved(rows), 'mount': mount_line(rows),
            'rules': rows,
            'time_s': times, 'provenance': provenance(arm, rules)}


def mount_line(rows):
    """'mount: generated (ISO 9409-1)' or 'mount: manual adapter' (rule 2c, EXO-988), None when
    rule 2 did not judge the mount."""
    info = ((rows.get('2') or {}).get('information') or {}).get('gripper_mount') or {}
    return 'mount: %s' % info['mount'] if info.get('mount') else None


def print_card(card, out=None):
    w = (out or sys.stdout).write
    w('\n== %s (%s, plan %s): %s%s\n' % (card['arm'], card['generator'], card['plan_status'],
                                        card['verdict'], '' if not card['not_judged'] else
                                        ' (not judged: rule %s)' % ', '.join(
                                            str(k) for k in card['not_judged'])))
    if card.get('mount'):
        w('  %s\n' % card['mount'])
    if card.get('home_moved'):
        w('  HOME MOVED %.2f deg from the URDF zero (rule 4): %s\n'
          % (card['home_moved']['deg'], card['home_moved']['note']))
    pv = card.get('provenance') or {}
    w('  checker %s (files %s), dump %s, URDF %s\n' % (
        (pv.get('checker') or {}).get('commit'),
        ((pv.get('checker') or {}).get('content_sha256') or '')[:12],
        (pv.get('dump_sha256') or '')[:12], (pv.get('urdf_sha256') or '')[:12]))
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
                       if arm_key(f) and (not only or arm_key(f) in only))
    rows, failed = [], 0
    for p in paths:
        key = arm_key(os.path.basename(p))
        try:
            arm = load_arm(p, a.corpus, key=None, urdf_path=a.urdf if a.dump else None,
                           robot_meshes=meshes.get(key))
        except (DumpError, KeyError, ValueError) as e:
            if a.strict:
                raise
            print('\n== %s: cannot be loaded: %s' % (p, e))
            rows.append('| %s | - | - | NOT LOADED | - | - | - | - | - | %s |' % (key, e))
            failed += 1
            continue
        card = check_arm(arm, rule_numbers, a.strict)
        print_card(card)
        rows.append(table_row(card))
        failed += card['verdict'] == 'ERROR'
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            with open(os.path.join(a.out, arm.key + '.json'), 'w') as fh:
                json.dump(card, fh, indent=1, sort_keys=True, default=str)
    print('\n' + TABLE_HEAD)
    for r in rows:
        print(r)
    return 1 if failed or not rows else 0


def arm_key(filename):
    """The arm key of a dump file name (`<arm>.plan.json` or `<arm>.plan.json.gz`), else None."""
    for ext in ('.plan.json', '.plan.json.gz'):
        if filename.endswith(ext):
            return filename[:-len(ext)]
    return None


if __name__ == '__main__':
    sys.exit(main())
