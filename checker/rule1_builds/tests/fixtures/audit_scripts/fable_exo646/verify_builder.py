"""EXO-636 verification (scratch, not in the package): checker rule 1 against scorer-3's own
rule1 (tools/score_arm.py) on every stored dump, the older /tmp dumps and every patch fixture of
the five rule directories. Compares pass, codes (multiset), links_planned, links_needed,
end_link, provenance, and per link: name, status, modules, connected, problems text."""
import collections
import copy
import glob
import hashlib
import json
import os
import re
import sys

REPO = '/tmp/exo646/src'
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'tools'))
import score_arm as S  # noqa: E402
from checker.common.testing import arm_of, patched_dump  # noqa: E402
from checker.rule1_builds import check  # noqa: E402

corpus = json.load(open(REPO + '/arms/corpus.json'))
by = dict((e['key'], e) for e in corpus['arms'])


def scorer3(d):
    d = copy.deepcopy(d)
    e = by[d['arm']]
    up = os.path.normpath(os.path.join(REPO, e['urdf']))
    u = S.Urdf(up)
    d.setdefault('arm_joints', list(e['arm_joints']))
    sha = hashlib.sha256(open(up, 'rb').read()).hexdigest()
    m = None
    if d.get('urdf_sha256') and d['urdf_sha256'] != sha:
        d['_urdf_mismatch'] = 'x'
    elif d.get('modules') and d.get('links') is not None:
        m = S.Model(d, u, e)
    return S.rule1(d, m, None)


def mine(d):
    return check(arm_of(copy.deepcopy(d)))


def compare(name, d, expect_diff=False):
    try:
        a = scorer3(d)
    except Exception as e:
        a = {'error': '%s: %s' % (type(e).__name__, e)}
    b = mine(d)
    diffs = []
    if 'error' in a:
        diffs.append('scorer-3 raised %s; checker %s %s' % (a['error'], b.verdict, b.codes))
        return diffs
    if a['pass'] != b.passed:
        diffs.append('pass %s vs %s' % (a['pass'], b.passed))
    if collections.Counter(a['codes']) != collections.Counter(b.codes):
        diffs.append('codes %s vs %s' % (sorted(a['codes']), sorted(b.codes)))
    for k in ('links_planned', 'links_needed', 'end_link'):
        if a[k] != b.numbers[k]:
            diffs.append('%s %r vs %r' % (k, a[k], b.numbers[k]))
    if a['provenance'] != b.information['provenance']:
        diffs.append('provenance %r vs %r' % (a['provenance'], b.information['provenance']))
    ra = [(r['name'], r['status'], r.get('modules'), r.get('connected'),
           '; '.join(r.get('problems', [])), r.get('reason')) for r in a['links']]
    rb = [(r['name'], r['status'], r.get('modules'), r.get('connected'),
           '; '.join(r.get('problems', [])), r.get('reason')) for r in b.information['links']]
    # scorer-3 rows: links on no consecutive pair carry connected False and no problems key
    if ra != rb:
        for x, y in zip(ra, rb):
            if x != y:
                diffs.append('row %r vs %r' % (x, y))
        if len(ra) != len(rb):
            diffs.append('rows %d vs %d' % (len(ra), len(rb)))
    # reason texts, as multisets (scorer-3's reasons are plain sentences)
    def norm_text(t):
        t = t.replace('the plan scored was made', 'the plan judged was made')
        t = t.replace('the plan scored is the best', 'the plan judged is the best')
        return re.sub(r'^no plan \(status ([^,)]*)[^)]*\)$', r'no plan (status \1)', t)
    ta = collections.Counter(norm_text(t) for t in a['reasons'])
    tb = collections.Counter(norm_text(r.text) for r in b.reasons)
    if ta != tb:
        diffs.append('texts only scorer-3 %s; only checker %s' % (
            sorted((ta - tb).elements())[:3], sorted((tb - ta).elements())[:3]))
    return diffs


n, bad = 0, 0
paths = sorted(glob.glob(REPO + '/scores/gen-v0__criteria-v0/dumps/*.plan.json'))
paths += sorted(glob.glob(REPO + '/scores/gen-v2__criteria-v0__scorer-3/dumps/*.plan.json'))
paths += sorted(glob.glob('/tmp/exo535/old/*/dumps/*.plan.json'))
paths += [p for p in ['/tmp/exo535/yam_v1_at_v0answer.plan.json',
                      '/tmp/exo535/scratch/yam_v2.plan.json'] if os.path.isfile(p)]
for p in paths:
    d = json.load(open(p))
    try:
        diffs = compare(p, d)
    except Exception as e:
        diffs = ['checker raised %s: %s' % (type(e).__name__, e)]
    n += 1
    if diffs:
        bad += 1
        print('DUMP', p.replace(REPO + '/', ''))
        for x in diffs:
            print('   ', x[:600])
for fx in sorted(glob.glob(REPO + '/checker/rule*/tests/fixtures/*.patch.json')):
    f = json.load(open(fx))
    d = patched_dump(f)
    try:
        diffs = compare(fx, d)
    except Exception as e:
        diffs = ['checker raised %s: %s' % (type(e).__name__, e)]
    n += 1
    if diffs:
        bad += 1
        print('FIXTURE', fx.replace(REPO + '/checker/', ''))
        for x in diffs:
            print('   ', x[:600])
print('%d inputs, %d with differences' % (n, bad))
