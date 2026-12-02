import sys, math, copy
sys.path.insert(0, '/Users/esteban/repos/exo')
from checker.common.testing import stored_dump, arm_of
from checker.common.transforms import add, sub, mul, unit, cross, mv, rod, norm, mm, rpy, frame_of, col
from checker.rule1_builds import check
from checker.rule1_builds import link_body
from checker.common.material import one_connected_body
from checker.common.ribbon import arc_defects
link = lambda d, n: [L for L in d['links'] if L['name'] == n][0]
def codes(d): return check(arm_of(d)).codes
def split(L, f=0.5):
    sg = L['centre_line'][0]; m = list(add(tuple(sg['p0']), mul(sub(tuple(sg['p1']), tuple(sg['p0'])), f)))
    L['centre_line'] = [dict(sg, p1=m), dict(sg, p0=list(m))]
    return L['centre_line']
# gap
for g in (0.0009, 0.0011):
    d = stored_dump('yam'); a, b = split(link(d, 'link_23')); w = unit(cross(unit(sub(tuple(a['p1']), tuple(a['p0']))), tuple(a['n0'])))
    b['p0'] = list(add(tuple(b['p0']), mul(w, g))); print('gap', g, codes(d))
# corner
for th in (0.45, 0.55):
    d = stored_dump('yam'); a, b = split(link(d, 'link_23')); n = unit(tuple(a['n0']))
    v = sub(tuple(b['p1']), tuple(b['p0'])); b['p1'] = list(add(tuple(b['p0']), mv(rod(n, math.radians(th)), v)))
    print('corner', th, codes(d))
# section
for th in (0.09, 0.11):
    d = stored_dump('yam'); sg = link(d, 'link_23')['centre_line'][0]; t = unit(sub(tuple(sg['p1']), tuple(sg['p0'])))
    sg['n1'] = list(mv(rod(t, math.radians(th)), tuple(sg['n1']))); print('section', th, codes(d))
# arc end radial
for dl in (0.0003, 0.0004, 0.002, 0.003):
    d = stored_dump('yam'); cl = link(d, 'link_45')['centre_line']; arc, out = cl[1], cl[2]
    rad = unit(sub(tuple(arc['p1']), tuple(arc['c']))); dv = mul(rad, dl)
    arc['p1'] = list(add(tuple(arc['p1']), dv))
    for k in ('p0', 'p1'): out[k] = list(add(tuple(out[k]), dv))
    print('arc', dl, {k: v for k, v in arc_defects(arc).items()}, codes(d))
# overlap (sliver shift)
for s in (50.8, 50.85, 50.9, 51.1, 51.15, 51.2):
    d = stored_dump('yam'); L = link(d, 'link_56'); sg = L['centre_line'][0]
    t = unit(sub(tuple(sg['p1']), tuple(sg['p0']))); w = unit(cross(t, tuple(sg['n0'])))
    for k in ('p0', 'p1'): sg[k] = list(add(tuple(sg[k]), mul(w, s)))
    a = arm_of(d); print('sliver', s, [one_connected_body(a.model, a.dump['links'][4], o).one_body for o in (0.9, 1.0, 1.1)], codes(d))
print('---')
d = stored_dump('yam'); a = arm_of(d); L = link(d, 'link_23'); P = L['plate']
print('plate R', [[round(x, 6) for x in r] for r in P['R']]); print('module A3 R', [[round(x, 6) for x in r] for r in d['modules'][2]['R']])
from checker.common.transforms import mt
def tilt(P, deg):
    R = tuple(tuple(r) for r in P['R']); Rx = rod((1.0, 0.0, 0.0), math.radians(deg))
    P['R'] = [list(r) for r in mm(R, Rx)]
for deg in (0.2679, 0.27, 0.3274, 0.33):
    d = stored_dump('yam'); L = link(d, 'link_23'); tilt(L['plate'], deg); a = arm_of(d)
    print('tilt', deg, link_body.plate_seat_offset_mm(L, a.model, 2), codes(d))
for top in (8.0005, 8.0015):
    d = stored_dump('yam'); link(d, 'link_23')['pad']['z'] = [0.0, top]; print('pad top', top, codes(d))
for z in ([-0.5, 7.5],):
    d = stored_dump('yam'); link(d, 'link_23')['pad']['z'] = z; print('pad', z, codes(d))
for dl in (0.0005, 0.0006):
    d = stored_dump('yam'); cl = link(d, 'link_45')['centre_line']; arc, out = cl[1], cl[2]
    dv = mul(unit(sub(tuple(arc['p1']), tuple(arc['c']))), dl); arc['p1'] = list(add(tuple(arc['p1']), dv))
    for k in ('p0', 'p1'): out[k] = list(add(tuple(out[k]), dv))
    print('arc', dl, max(v for k, v in arc_defects(arc).items() if k.endswith('_mm')), codes(d))
