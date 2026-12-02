"""EXO-636 scratch: per stored planned link / end link, the largest overlap_mm at which
material.one_connected_body still holds (bisection), and the same for the Fable sliver case."""
import sys, glob, copy
sys.path.insert(0, '/Users/esteban/repos/exo')
from checker.common.arm import load_arm
from checker.common.material import one_connected_body
from checker.common.testing import stored_dump, arm_of
from checker.common.transforms import cross, unit, sub, add, mul

def margin(model, rec, lo=0.5, hi=12.0):
    if not one_connected_body(model, rec, lo).one_body:
        return 0.0
    for _ in range(12):
        m = (lo + hi) / 2
        if one_connected_body(model, rec, m).one_body: lo = m
        else: hi = m
    return lo

out = []
paths = sorted(glob.glob('/Users/esteban/repos/exo/scores/gen-v0__criteria-v0/dumps/*.plan.json')) + \
    sorted(glob.glob('/Users/esteban/repos/exo/scores/gen-v[23]__criteria-v0__scorer-3/dumps/*.plan.json'))
for p in paths:
    a = load_arm(p, robot_meshes=False)
    if a.model is None: continue
    recs = [L for L in a.dump['links'] if L.get('status') == 'planned']
    if a.model.end_link is not None: recs.append(a.model.end_link)
    for L in recs:
        if id(L) not in a.model.link_parts: continue
        out.append((margin(a.model, L), p.split('/')[-3][:6] + ' ' + p.split('/')[-1][:-10], L['name']))
out.sort()
for m, w, n in out[:12]: print('%.3f %s %s' % (m, w, n))
print('records', len(out))
# Fable sliver: link_56 segment 0 moved 51.3 mm along cross(t, n0)
for shift in (51.3, 51.0, 50.0, 45.0):
    d = stored_dump('yam'); L = [x for x in d['links'] if x['name'] == 'link_56'][0]; sg = L['centre_line'][0]
    t = unit(sub(tuple(sg['p1']), tuple(sg['p0']))); w = unit(cross(t, tuple(sg['n0'])))
    for k in ('p0', 'p1'): sg[k] = list(add(tuple(sg[k]), mul(w, shift)))
    a = arm_of(d); print('sliver shift', shift, 'margin %.3f' % margin(a.model, a.dump['links'][4]), one_connected_body(a.model, a.dump['links'][4], 0.5).components)
