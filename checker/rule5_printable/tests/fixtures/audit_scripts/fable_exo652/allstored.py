import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
import os, time, pickle
D = '/tmp/exo652/src/scores/gen-v0__criteria-v0/dumps'
out = {}
t0 = time.time()
for f in sorted(os.listdir(D)):
    if not f.endswith('.plan.json'): continue
    key = f[:-len('.plan.json')]
    d = load_json(os.path.join(D, f))
    try:
        arm = arm_of(d, key)
        res = check(arm)
    except Exception as e:
        print(key, 'ERR', type(e).__name__, e); continue
    nl = len(d.get('links') or []); npl = sum(1 for L in d.get('links') or [] if L['status'] == 'planned')
    webs = res.numbers.get('web_min_mm', {})
    rings = res.numbers.get('ring_min_mm', {})
    print('%-16s %-11s links %d/%d  web_min %s ring_min %s codes %s' % (
        key, res.verdict, npl, nl, ('%.6f' % min(webs.values())) if webs else '-', ('%.4f' % min(rings.values())) if rings else '-',
        sorted(set(res.codes))))
    for r in res.reasons:
        if r.code == 'R5 web under 3.0':
            print('      ', r.text[:200])
    per = res.information.get('parts', {}) if res.information else {}
    for name, det in per.items():
        w = det.get('web_mm')
        if w and any(v['to_ribbon'] is not None for v in w.values()):
            print('       ribbon web', name, {k: (round(v['to_outline'], 4), None if v['to_ribbon'] is None else round(v['to_ribbon'], 4)) for k, v in w.items()})
print('%.0f s' % (time.time() - t0))
