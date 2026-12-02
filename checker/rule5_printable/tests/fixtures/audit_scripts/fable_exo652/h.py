"""Scratch helpers for the EXO-652 review (not part of the repo)."""
import sys, copy, json, math, gzip
sys.path.insert(0, '/tmp/exo652/src')
from checker.common.testing import arm_of, load_fixture, patched_dump, stored_arm, stored_dump
from checker.common.results import FAIL, NOT_CHECKED, PASS
from checker.rule5_printable import check
from checker.rule5_printable.parts import printed_parts, reference_pose
from checker.common.proxies import Part
from checker.common.collision import Prim
from checker.common.transforms import xf

RULE_DIR = '/tmp/exo652/src/checker/rule5_printable'

def link(d, name):
    return [L for L in d['links'] if L['name'] == name][0]

def show(res, part=None, numbers=True):
    print('verdict', res.verdict)
    for r in res.reasons:
        if part is None or r.numbers.get('part') == part:
            print('  ', r.code, '|', r.text[:230])
    if numbers:
        for k, v in sorted(res.numbers.items()):
            if part is None:
                print('  ', k, json.dumps(v, default=str)[:300])
            elif part in v:
                print('  ', k, v[part])

def codes(res, part=None):
    return sorted(r.code for r in res.reasons if part is None or r.numbers.get('part') == part)

def load_json(path):
    op = gzip.open if path.endswith('.gz') else open
    with op(path, 'rt') as fh:
        return json.load(fh)

def scale_plate(d, name, k):
    P = link(d, name)['plate']
    P['outline_xy'] = [[x * k, y * k] for x, y in P['outline_xy']]
    for sg in P['outline']:
        for key in ('p0', 'pm', 'p1', 'c'):
            if key in sg:
                sg[key] = [sg[key][0] * k, sg[key][1] * k]
        if 'r' in sg:
            sg['r'] *= k

def others(d, key, rules=(1, 2, 3)):
    """Verdict and codes of the other rules on the same dump (to see who catches a fault)."""
    import importlib
    names = {1: 'rule1_builds', 2: 'rule2_matches_robot', 3: 'rule3_no_extra_reach'}
    out = {}
    for n in rules:
        m = importlib.import_module('checker.%s' % names[n])
        try:
            r = m.check(arm_of(copy.deepcopy(d), key))
            out[n] = (r.verdict, sorted(set(r.codes)))
        except Exception as e:
            out[n] = ('ERR', '%s: %s' % (type(e).__name__, e))
    return out
