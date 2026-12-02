"""Scratch harness (EXO-646): rule 1 at ea240ee on edited copies of stored dumps."""
import sys, copy, math, json
sys.path.insert(0, '/tmp/exo646/src')
sys.path.insert(0, '/tmp/exo646/src/tools')
from checker.common.testing import arm_of, stored_dump, stored_arm, load_fixture, patched_dump
from checker.common.transforms import add, col, frame_of, mul, mv, rod, sub, unit, cross, dot, norm
from checker.rule1_builds import check
from checker.rule1_builds.tests.test_check import (fixture, judge, link, module, yam_with_end_link,
                                                   shorten_last_segment, turn_planned_section,
                                                   plant_seed_rescue)

def show(tag, d, **kw):
    try:
        r = judge(d, **kw)
    except Exception as e:
        print('%-58s RAISES %s: %s' % (tag, type(e).__name__, str(e)[:120]))
        return None
    print('%-58s %s %s %s' % (tag, r.verdict.upper(), sorted(set(r.codes)), r.numbers))
    for x in r.reasons:
        print('      - %s' % x.text[:260])
    return r

_S = None
def scorer3(d, key=None):
    """scorer-3's rules 1, 2, 3, 5 verdicts on a dump dict (no coverage)."""
    global _S
    if _S is None:
        import score_arm as S
        _S = S
    S = _S
    from checker.common.arm import DEFAULT_CORPUS, corpus_entry, urdf_path_of
    d = copy.deepcopy(d)
    e = corpus_entry(DEFAULT_CORPUS, key or d['arm'])
    up = urdf_path_of(DEFAULT_CORPUS, e)
    urdf = S.Urdf(up)
    d.setdefault('arm_joints', list(e['arm_joints']))
    model = S.Model(d, urdf, e)
    out = {}
    r1 = S.rule1(d, model, None); out['1'] = (r1['pass'], r1['codes'])
    r2 = S.rule2(d, model, urdf, e); out['2'] = dict((k, (r2[k]['pass'], r2[k]['reasons'][:2])) for k in ('axes', 'encoder', 'end_mount'))
    r5 = S.rule5(d, model); out['5'] = (r5['pass'], r5.get('codes'), [x[:160] for x in r5['reasons'][:4]])
    return out

_BASE = {}
def scorer3_new(d, base_key='yam', gen='gen-v0'):
    """Reasons scorer-3's rules 1, 2, 5 give on d beyond those of the unedited base dump."""
    global _S
    if _S is None:
        import score_arm as S
        _S = S
    S = _S
    from checker.common.arm import DEFAULT_CORPUS, corpus_entry, urdf_path_of
    def run(x):
        x = copy.deepcopy(x)
        e = corpus_entry(DEFAULT_CORPUS, x['arm'])
        up = urdf_path_of(DEFAULT_CORPUS, e)
        urdf = S.Urdf(up)
        x.setdefault('arm_joints', list(e['arm_joints']))
        model = S.Model(x, urdf, e)
        out = set()
        out |= set('R1: ' + t[:170] for t in S.rule1(x, model, None)['reasons'])
        r2 = S.rule2(x, model, urdf, e)
        for k in ('axes', 'encoder', 'end_mount'):
            out |= set('R2 %s: %s' % (k, t[:170]) for t in r2[k]['reasons'])
        try:
            r3 = S.rule3(x, model, urdf)
            out |= set('R3: ' + t[:170] for t in r3.get('reasons', []))
        except Exception as e:
            out.add('R3 raises %s' % type(e).__name__)
        out |= set('R5: ' + t[:170] for t in S.rule5(x, model)['reasons'])
        return out
    k = (base_key, gen)
    if k not in _BASE:
        _BASE[k] = run(stored_dump(base_key, gen))
    try:
        new = run(d)
    except Exception as e:
        return ['scorer-3 raises %s: %s' % (type(e).__name__, str(e)[:100])]
    return sorted(new - _BASE[k])

def both(tag, d, base_key='yam', gen='gen-v0'):
    r = show(tag, d)
    new = scorer3_new(d, base_key, gen)
    print('      scorer-3 rules 1,2,3,5, reasons beyond the unedited dump: %s' % (new if new else 'NONE'))
    return r
