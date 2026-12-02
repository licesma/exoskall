"""Run from scratch with PYTHONPATH=review-369c29d python3 -B heads_review.py CASE."""
import copy
import sys
from checker.common.geometry2d import clip_halfplane
from checker.common.testing import arm_of, load_fixture, patched_dump, stored_dump
from checker.common.transforms import add, mul, sub, unit
from checker.rule5_printable import check
from checker.rule5_printable.tests.test_check import RULE_DIR, yam_v2_channelled

def clipped_head():
    d = patched_dump(load_fixture(RULE_DIR, 'codex_buried_head_own_plate.patch.json'))
    p = d['links'][1]['plate']
    p['outline_xy'] = clip_halfplane(p['outline_xy'], 0, -1, -271.23142221511555)
    return d

def renamed_end(name):
    d = stored_dump('piper')
    l = d['links'][0]
    s = l['centre_line'][0]
    s['p0'] = add(s['p0'], mul(unit(sub(s['p1'], s['p0'])), 16))
    e = d['end_link'] = {k:copy.deepcopy(l[k]) for k in ('a','status','frame_a','pad','stop_block')}
    e['name'] = name
    q = [[-5,-5],[5,-5],[5,5],[-5,5]]
    e['mount'] = {'outline_xy':q,'pieces_xy':[q],'z':[8,12]}
    return d

def mount_tongue(fix):
    d = yam_v2_channelled()
    m = d['end_link']['mount']
    q = m['outline_xy']
    cap = [q[9], [3,109], [-4,109], q[11]]
    q[10:11] = cap[1:3]
    if fix:
        m['pieces_xy'].append(cap)
    return d

if __name__ == '__main__':
    for case in sys.argv[1:]:
        d = clipped_head() if case == 'clip' else renamed_end(case)
        if case in ('stale','fixed'):
            d = mount_tongue(case == 'fixed')
        r = check(arm_of(d))
        print(case, r.verdict, [(rr.code,rr.numbers.get('part'),rr.numbers.get('screw')) for rr in r.reasons],flush=True)
