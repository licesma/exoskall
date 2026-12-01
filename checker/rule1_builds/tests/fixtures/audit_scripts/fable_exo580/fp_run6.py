import sys, json, copy, math, time
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
e, base = fp.load('yam')
def frame(d, lab):
    m = fp.mod(d, lab)
    return (tuple(tuple(r) for r in m['R']), tuple(m['t']))
def seg(p0, p1, n):
    return {'type': 'line', 'p0': list(p0), 'p1': list(p1), 'n0': list(n), 'n1': list(n)}
b = fp.quick(base, e)
print('BASE', fp.brief(b), [x for x in b['r5']['reasons']])
d = copy.deepcopy(base); L = fp.link(d, 'link_56'); FB = frame(d, 'A6')
n0 = L['centre_line'][0]['n0']
W = lambda p: S.xf(FB, p)
pts = [(0.0, 64.5, -64.0), (0.0, 64.5, 60.0), (0.0, 0.0, 62.0), (0.0, 0.0, -28.5)]
L['centre_line'] = [seg(W(pts[i]), W(pts[i + 1]), n0) for i in range(len(pts) - 1)]
r = fp.quick(d, e)
print('B3b clean', fp.brief(r))
print('  R1', r['r1']['reasons'], '\n  R5', r['r5']['reasons'])
print('  home hits', fp.home_hits(r['model'], r['urdf'], e['arm_joints']))
# does the ribbon overlap its own module's stator / actuator? (scorer never tests same-body parts) test directly:
m = r['model']
rib = [p for p in m.parts if p.name == 'link_56.ribbon'][0]
for nm in ('A6.stator', 'A6.xl330'):
    other = [p for p in m.parts if p.name == nm][0]
    T = (S.I3, (0.0, 0.0, 0.0))
    print('  direct test %s x link_56.ribbon (same rigid body, never tested by the scorer): overlap =' % nm, m._part_hit(rib, T, other, T) is not None, '; bodies', rib.body, other.body)
