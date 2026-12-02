import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
key = 'piper'
base = check(arm_of(stored_dump(key), key)); print('piper base', base.verdict, others(stored_dump(key), key))
def run(label, edit, rules=(1,)):
    d = stored_dump(key); edit(d)
    try:
        r = check(arm_of(copy.deepcopy(d), key))
        print('%-48s R5 %s %s' % (label, r.verdict, [(c, ) for c in sorted(set(codes(r)))]), '| others', others(d, key, rules))
        return r
    except Exception as e:
        print('%-48s R5 ERR %s: %s' % (label, type(e).__name__, str(e)[:150]))
# C5 sections
def sec(w, t):
    def f(d):
        for L in d['links']:
            L['section']['width'], L['section']['thickness'] = w, t
    return f
def sec1(name, w, t):
    def f(d):
        L = link(d, name); L['section']['width'], L['section']['thickness'] = w, t
    return f
r = run('link_12 section 52 x 7.79 (armgen.BAR_T)', sec1('link_12', 52.0, 7.79))
for x in r.reasons: print('     ', x.text[:160])
r = run('link_12 section 52 x 5 (walls 5 mm)', sec1('link_12', 52.0, 5.0))
for x in r.reasons: print('     ', x.text[:160])
r = run('link_12 section 24.9 x 8', sec1('link_12', 24.9, 8.0))
for x in r.reasons: print('     ', x.text[:160])
r = run('link_12 section 25 x 7.8', sec1('link_12', 25.0, 7.8))
for x in r.reasons: print('     ', x.text[:160])
# no ribbon at all
def noribbon(d): link(d, 'link_12')['centre_line'] = []
run('link_12 centre_line [] (pad and plate only)', noribbon)
# C8 two pieces: cut the ribbon: drop 30 mm out of the middle of the first straight
def cut(d):
    L = link(d, 'link_12'); sg = L['centre_line'][0]
    p0, p1 = sg['p0'], sg['p1']
    ln = math.dist(p0, p1)
    a = [p0[i] + (p1[i] - p0[i]) * 0.3 for i in range(3)]; b = [p0[i] + (p1[i] - p0[i]) * 0.7 for i in range(3)]
    s1 = dict(sg, p1=a); s2 = dict(sg, p0=b)
    L['centre_line'][0:1] = [s1, s2]
    print('   (link_12 first straight %.1f mm, gap %.1f mm)' % (ln, 0.4 * ln))
run('link_12 ribbon cut in two (gap in the straight)', cut)
# C15 all links refused / half refused
def refuse_all(d):
    for L in d['links']: L['status'] = 'refused'; L['reason'] = 'test'
r = run('every link refused', refuse_all)
print('     numbers', r.numbers, 'not_checked tail', r.not_checked[len(r.not_checked) - 1][:80])
def refuse_some(d):
    for L in d['links'][1:]: L['status'] = 'refused'; L['reason'] = 'test'
r = run('4 of 5 links refused', refuse_some)
print('     numbers', {k: list(v) for k, v in r.numbers.items()})
