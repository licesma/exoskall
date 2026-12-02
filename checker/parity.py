"""The five rules against the stored scorer-3 cards: per rule, per arm, what differs.

    python3 -I checker/parity.py [--sets gen-v0,gen-v2] [--arms yam,piper] [--rules 1,2,3,5]
                                 [--details] [--strict] [--out DIR]

For every stored scorer-3 card pair under scores/ (scores/<gen>__criteria-v1__scorer-3/<arm>.json
with its criteria v0 twin scores/<gen>__criteria-v0__scorer-3/<arm>.json), it loads the plan
dump that card was scored from (scores/<gen>__criteria-v0__scorer-3/dumps/, else the committed
scores/<gen>__criteria-v0/dumps/; the dump must match the card's planner tag, plan status and
search record, or the arm is reported, not compared), runs each selected rule's `check(arm)`
and compares, through that rule's `scorer3` module:
  verdict  'pass' / 'fail' / 'not checked' against the stored one;
  numbers  every number the stored card has for the rule, by the name check() reports it
           (floats equal within PARITY_REL_TOL; lists and dicts element by element);
  codes    the reason codes, as multisets (the rule's CODE_MAP translates renamed codes).
Robot meshes (rules 3 and 4) are the arm's vendored ones (checker.common.robot_models: YAM's
are byte for byte the files its stored cards were scored with); an arm whose stored card used
meshes that are not vendored is named in the table. The planner's hard-limit timeout comes from
<arm>.run.json.

The table has one row per arm and one cell per rule: `same`, `VERDICT` (verdicts differ),
`numbers` / `codes` (verdict same, the rest not), `ERR`. --details
lists every difference. The goal for each rule builder: zero differences, or each one explained
as a fix in the rule's README ("Parity with scorer-3"). Rule 4 is slow (minutes to hours per
arm): select it alone and one arm at a time. --strict exits 1 on any difference or error, and
when nothing was compared (no card selected, every dump not the one
scored: EXO-880, it exited 0 there). --out DIR writes, per compared arm, the checker's own
results as a card (`<set>__<arm>.json`: each rule's result, its time, the provenance run.py
records), so two runs compare number by number (EXO-885). Started by any Python, it re-executes
itself with the checker's environment, or exits 2 naming its setup (checker/environment.py).
"""
import argparse
import collections
import json
import math
import os
import sys
import time

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
if REPO not in sys.path:
    sys.path.insert(0, REPO)

from checker import environment  # noqa: E402  (standard library only)
if __name__ == '__main__':
    environment.enter(__file__)       # the pinned environment, or exit 2 naming its setup

from checker import run  # noqa: E402
from checker.common.arm import DEFAULT_CORPUS, load_arm  # noqa: E402
from checker.common.robot_models import mesh_dir  # noqa: E402
from checker.rules import RULES  # noqa: E402

SCORES = os.path.join(REPO, 'scores')
PARITY_REL_TOL = 1e-9
PARITY_ABS_TOL = 1e-12


def card_sets():
    """{gen: (v1 card dir, v0 card dir)} for every stored scorer-3 run."""
    out = {}
    for d in sorted(os.listdir(SCORES)):
        if d.endswith('__criteria-v1__scorer-3'):
            gen = d.split('__')[0]
            out[gen] = (os.path.join(SCORES, d),
                        os.path.join(SCORES, '%s__criteria-v0__scorer-3' % gen))
    return out


def dump_path(gen, key):
    for d in (os.path.join(SCORES, '%s__criteria-v0__scorer-3' % gen, 'dumps'),
              os.path.join(SCORES, '%s__criteria-v0' % gen, 'dumps')):
        p = os.path.join(d, key + '.plan.json')
        if os.path.isfile(p):
            return p
    return None


def dump_matches_card(dump, card):
    """None when the dump is the one the card was scored from, else why not."""
    if (dump.get('planner') or {}).get('tag') != (card.get('planner') or {}).get('tag'):
        return 'planner tag %s, card %s' % ((dump.get('planner') or {}).get('tag'),
                                            (card.get('planner') or {}).get('tag'))
    if dump.get('status') != card.get('plan_status'):
        return 'plan status %s, card %s' % (dump.get('status'), card.get('plan_status'))
    cs, ds = card.get('solve') or {}, dump.get('solve') or {}
    for k in ('combos_total', 'combos_tried', 'stopped_by_budget'):
        if k in cs and cs[k] != ds.get(k):
            return 'solve.%s %r, card %r' % (k, ds.get(k), cs[k])
    return None


def robot_meshes_of(v1):
    """The mesh directory a stored card's rule 3b used (a temporary folder in scorer-3's runs),
    else None."""
    model = ((v1.get('rules') or {}).get('3') or {}).get('3b', {}).get('model') or ''
    if model.startswith('robot meshes in '):
        return model[len('robot meshes in '):].split(' (')[0]
    return None


def same_value(a, b):
    """Equal, floats within PARITY_REL_TOL; lists and dicts element by element."""
    if isinstance(a, bool) or isinstance(b, bool) or a is None or b is None:
        return a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        if math.isnan(a) or math.isnan(b):
            return False
        return abs(a - b) <= max(PARITY_ABS_TOL, PARITY_REL_TOL * max(abs(a), abs(b)))
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(same_value(x, y) for x, y in zip(a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return set(a) == set(b) and all(same_value(a[k], b[k]) for k in a)
    return a == b


def compare(pkg, result, v0, v1):
    """(cell, [difference sentences]) for one rule on one arm."""
    m = pkg.scorer3
    diffs = []
    sv = m.stored_verdict(v0, v1)
    if result.verdict != sv:
        diffs.append('verdict: checker %s, scorer-3 %s' % (result.verdict, sv))
    for name, want in sorted(m.stored_numbers(v0, v1).items()):
        if name not in result.numbers:
            diffs.append('number %s: not reported (scorer-3 %s)' % (name, json.dumps(want)[:200]))
        elif not same_value(result.numbers[name], want):
            diffs.append('number %s: checker %s, scorer-3 %s' % (
                name, json.dumps(result.numbers[name], default=str)[:200],
                json.dumps(want)[:200]))
    got = collections.Counter(m.CODE_MAP.get(c, c) for c in result.codes)
    want = collections.Counter(m.stored_codes(v0, v1))
    if got != want:
        diffs.append('codes: checker only %s; scorer-3 only %s' % (
            sorted((got - want).elements()), sorted((want - got).elements())))
    if not diffs:
        return 'same', []
    if diffs[0].startswith('verdict'):
        return 'VERDICT', diffs
    return ('numbers' if any(d.startswith('number') for d in diffs) else 'codes'), diffs


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--sets', default='', help='generator versions, e.g. gen-v0,gen-v2 '
                    '(default: every stored scorer-3 run)')
    ap.add_argument('--arms', default='', help='comma separated arm keys')
    ap.add_argument('--rules', default='1,2,3,5', help='rule numbers (rule 4 is slow; ask '
                    'for it explicitly)')
    ap.add_argument('--corpus', default=DEFAULT_CORPUS)
    ap.add_argument('--details', action='store_true', help='list every difference')
    ap.add_argument('--strict', action='store_true', help='exit 1 on a difference or error')
    ap.add_argument('--out', help='write the checker\'s results per compared arm as a card '
                    '(<set>__<arm>.json) into this directory')
    a = ap.parse_args(argv)
    if a.out:
        os.makedirs(a.out, exist_ok=True)
    rules = [p for p in RULES if p.RULE in [int(x) for x in a.rules.split(',') if x.strip()]]
    only = [k for k in a.arms.split(',') if k]
    sets = card_sets()
    if a.sets:
        sets = dict((g, sets[g]) for g in a.sets.split(',') if g in sets)
    rows, details = [], []
    tally = collections.Counter()
    skipped = 0                                   # arms listed but not compared, with the why
    for gen, (d1, d0) in sorted(sets.items()):
        for f in sorted(os.listdir(d1)):
            if not f.endswith('.json') or (only and f[:-5] not in only):
                continue
            key = f[:-5]
            with open(os.path.join(d1, f)) as fh:
                v1 = json.load(fh)
            head = '| %s | %s |' % (gen, key)
            if v1.get('scorer_failed'):
                rows.append(head + ' stored card is a scorer failure |')
                skipped += 1
                continue
            if 'rules' not in v1:
                continue                                   # not a scorecard (summary data)
            p0 = os.path.join(d0, f)
            v0 = json.load(open(p0)) if os.path.isfile(p0) else {}
            dp = dump_path(gen, key)
            if dp is None:
                rows.append(head + ' no stored dump |')
                skipped += 1
                continue
            if robot_meshes_of(v1) and not mesh_dir(key):
                head += ' (stored card used robot meshes, none vendored)'
            try:
                arm = load_arm(dp, a.corpus, key=key)            # vendored meshes, if any
            except Exception as e:
                rows.append(head + ' cannot load: %s |' % e)
                tally['ERR'] += 1
                skipped += 1
                continue
            why = dump_matches_card(arm.dump, v1)
            if why:
                rows.append(head + ' dump is not the one scored (%s) |' % why)
                skipped += 1
                continue
            cells = []
            own, times = {}, {}
            for pkg in rules:
                t0 = time.time()
                try:
                    res = pkg.check(arm)
                    own[str(pkg.RULE)] = res.to_dict()
                    cell, diffs = compare(pkg, res, v0, v1)
                except Exception as e:
                    cell, diffs = 'ERR', ['error: %s: %s' % (type(e).__name__, e)]
                    own[str(pkg.RULE)] = {'rule': pkg.RULE, 'verdict': 'error',
                                          'error': '%s: %s' % (type(e).__name__, e)}
                times[str(pkg.RULE)] = round(time.time() - t0, 2)
                tally[cell] += 1
                cells.append(cell)
                for x in diffs:
                    details.append('%s %s rule %d: %s' % (gen, key, pkg.RULE, x))
                if time.time() - t0 > 60:
                    print('  (%s %s rule %d took %.0f s)' % (gen, key, pkg.RULE,
                                                           time.time() - t0), flush=True)
            rows.append(head + ' ' + ' | '.join(cells) + ' |')
            if a.out:
                with open(os.path.join(a.out, '%s__%s.json' % (gen, key)), 'w') as fh:
                    json.dump({'format': 'exo-parity-card/1', 'set': gen, 'arm': key,
                               'dump': dp, 'cells': dict(zip((str(p.RULE) for p in rules),
                                                             cells)),
                               'rules': own, 'time_s': times,
                               'provenance': run.provenance(arm, rules)},
                              fh, indent=1, sort_keys=True, default=str)
    print('| set | arm | ' + ' | '.join('R%d' % p.RULE for p in rules) + ' |')
    print('|---|---|' + '---|' * len(rules))
    for r in rows:
        print(r)
    print('\ncells: %s' % ', '.join('%s %d' % kv for kv in sorted(tally.items())))
    if a.details and details:
        print('\ndifferences:')
        for x in details:
            print('  ' + x)
    compared = sum(tally.values())
    print('compared: %d cells; arms not compared: %d' % (compared, skipped))
    bad = sum(v for k, v in tally.items() if k != 'same')
    return 1 if (a.strict and (bad or not compared)) else 0


if __name__ == '__main__':
    sys.exit(main())
