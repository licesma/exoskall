import sys, json, copy, math, time
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
e, base = fp.load('yam')
b = fp.quick(base, e)
print('BASE              ', fp.brief(b))

def show(tag, d, extra=None, entry=e, urdf=None):
    try:
        r = fp.quick(d, entry, urdf)
    except Exception as ex:
        print('%-46s SCORER EXCEPTION %s: %s' % (tag, type(ex).__name__, ex)); return None
    print('%-46s %s' % (tag, fp.brief(r)))
    if extra:
        extra(r)
    return r

def perp(m):
    return [m['R'][i][0] for i in range(3)]

# ---- rule 2 axes ----
d = copy.deepcopy(base); m = fp.mod(d, 'A3'); x = perp(m); m['t'] = [m['t'][i] + 1.0 * x[i] for i in range(3)]
show('A1 axis 1 mm off its line', d, lambda r: print('    ', r['r2']['axes']['reasons'][:1]))
d = copy.deepcopy(base); m = fp.mod(d, 'A3'); x = perp(m); m['t'] = [m['t'][i] + 0.0009 * x[i] for i in range(3)]
show('A1b axis 0.0009 mm off (under tol)', d)
d = copy.deepcopy(base); m = fp.mod(d, 'A5'); R = tuple(tuple(r) for r in m['R'])
m['R'] = [list(r) for r in S.mm(S.rod((1.0, 0.0, 0.0), math.radians(0.5)), R)]
show('A2 axis tilted 0.5 deg', d, lambda r: print('    ', r['r2']['axes']['reasons'][:1]))
# consistent lie: module AND its links moved together 1 mm (frame, pad, plate, centre lines)
d = copy.deepcopy(base); m = fp.mod(d, 'A3'); x = perp(m)
m['t'] = [m['t'][i] + 1.0 * x[i] for i in range(3)]
for L in d['links']:
    if L['b'] == 'A3':
        L['plate']['origin'] = [L['plate']['origin'][i] + 1.0 * x[i] for i in range(3)]
show('A3 module and its plate moved 1 mm together', d, lambda r: print('    ', r['r2']['axes']['reasons'][:1]))
d = copy.deepcopy(base); m = fp.mod(d, 'A4'); m['axis_sign'] = -m['axis_sign']
show('A4 dumped axis sign flipped', d, lambda r: print('    ', r['r2']['axes']['reasons'][:1]))
# frame flipped AND sign flipped consistently (module mounted upside down, sign consistent): legit design freedom
d = copy.deepcopy(base); m = fp.mod(d, 'A2')
z = [m['R'][i][2] for i in range(3)]
m['t'] = [m['t'][i] + 30.0 * z[i] for i in range(3)]
show('A5 module slid 30 mm along its axis (links not)', d, lambda r: print('    R1', r['r1']['reasons'][:2]))
# module spun 20 deg about its own axis, links untouched
d = copy.deepcopy(base); m = fp.mod(d, 'A4'); R = tuple(tuple(r) for r in m['R'])
z = S.col(R, 2)
m['R'] = [list(r) for r in S.mm(S.rod(z, math.radians(20.0)), R)]
show('A6 module A4 spun 20 deg about its axis', d, lambda r: print('    R1', r['r1']['reasons'][:2], 'R5', r['r5']['reasons'][:3]))

# ---- rule 1 ----
d = copy.deepcopy(base); sg = fp.link(d, 'link_56')['centre_line'][-1]
v = [sg['p1'][i] - sg['p0'][i] for i in range(3)]; Ln = math.sqrt(sum(c * c for c in v))
sg['p1'] = [sg['p1'][i] - v[i] * 10.0 / Ln for i in range(3)]
show('B1 link_56 ends 10 mm short of its plate', d, lambda r: print('    ', r['r1']['reasons'][:1]))
d = copy.deepcopy(base); sg = fp.link(d, 'link_56')['centre_line'][-1]
sg['p1'] = [sg['p1'][i] - v[i] * 2.0 / Ln for i in range(3)]
show('B1b link_56 ends 2 mm short', d, lambda r: print('    ', r['r1']['reasons'][:1]))
d = copy.deepcopy(base); sg = fp.link(d, 'link_23')['centre_line'][0]
v = [sg['p1'][i] - sg['p0'][i] for i in range(3)]; Ln = math.sqrt(sum(c * c for c in v))
sg['p0'] = [sg['p0'][i] + v[i] * 40.0 / Ln for i in range(3)]
show('B2 link_23 starts 40 mm along (off the pad?)', d, lambda r: print('    ', r['r1']['reasons'][:1]))
