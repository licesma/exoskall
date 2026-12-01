"""EXO-526 regression tests for the CURRENT planner (YAM and every new robot): the general pair
solver `pairgen`, the current square solver in `sweepgen`, the range gate `rangegate`, and the
independent checker of `tools/pair_property_test.py`. G1 and Luna are tested on their frozen
legacy planner by tools/test_armgen.py.

    python3 tools/test_pairgen.py            # everything, YAM at its recorded answers (~10 min)
    python3 tools/test_pairgen.py --fast     # without YAM
    python3 tools/test_pairgen.py --solve    # also re-solve YAM with plan_arm (~45 min more)

One block per EXO-526 item; every block says what it plants or reproduces.
"""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '_adsk_stub'))
sys.path.insert(0, os.path.join(HERE, '..', 'fusion_scripts', 'BuildArm'))
sys.path.insert(0, HERE)

import armgen as g                 # noqa: E402
import sweepgen as s               # noqa: E402
import pairgen as P                # noqa: E402
import rangegate as RG             # noqa: E402
import pair_property_test as T     # noqa: E402

FAST = '--fast' in sys.argv
fails = []


def ok(name, cond, detail=''):
    print('%s %s%s' % ('ok  ' if cond else 'FAIL', name, ('  [%s]' % detail) if detail else ''))
    if not cond:
        fails.append(name)


def route_of(R, t, pad_r=26.0, width=52.0, **kw):
    r, fit = s.spin_check(R, t, pad_r, width, **kw)
    good, bad, num = T.check(R, t, pad_r, r, fit['spin'])
    return r, fit, good, bad, num


# ---- item 1: near-parallel pairs with a ROLL get a twisted link (Fable near_parallel.py) ----
def rot(axis, a):
    x, y, z = axis
    c, sn = math.cos(a), math.sin(a)
    C = 1 - c
    return [[c + x * x * C, x * y * C - z * sn, x * z * C + y * sn],
            [y * x * C + z * sn, c + y * y * C, y * z * C - x * sn],
            [z * x * C - y * sn, z * y * C + x * sn, c + z * z * C]]


def mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def roll_probe(sense, across, delta_deg, spin=37.0):
    """Fable's probe: parallel axes (both senses), B `across` mm along x_A, the plate centre in
    the pad's mid-plane, then B rolled by delta about x_A (the line joining the modules)."""
    Rb = [[1, 0, 0], [0, 1, 0], [0, 0, 1]] if sense > 0 else [[1, 0, 0], [0, -1, 0], [0, 0, -1]]
    Rb = mm(Rb, rot((0, 0, 1), math.radians(spin)))
    R = mm(rot((1, 0, 0), math.radians(delta_deg)), Rb)
    zb = [R[i][2] for i in range(3)]
    C = (across, 0.0, 4.0)
    return R, [C[i] + 28.5 * zb[i] for i in range(3)]


t0 = time.time()
n_roll = 0
for sense in (1, -1):
    for across in (120.0, 265.0):
        for d in (0.6, 1.0, 2.0, 5.0, 10.0):
            R, t = roll_probe(sense, across, d)
            try:
                r, fit, good, bad, num = route_of(R, t)
                spine = r['spine'] / math.sqrt(sum(v * v for v in t))
                cond = good and spine <= 1.2
                n_roll += cond
                if not cond:
                    ok('item 1: roll probe sense %+d across %.0f roll %.1f' % (sense, across, d),
                       False, '%s spine %.2f x %s' % (r.get('family'), spine, bad))
            except ValueError as e:
                ok('item 1: roll probe sense %+d across %.0f roll %.1f' % (sense, across, d),
                   False, 'REFUSED %s' % str(e)[:200])
ok('item 1: all 20 roll probes get a checked link with spine <= 1.2 x (%.0f s)'
   % (time.time() - t0), n_roll == 20, '%d of 20' % n_roll)

# continuity across the 0.01 rad boundary and rigid-rotation invariance (Codex threshold.py)
def tilted(tilt_rad, phi_deg, t=(150.0, 0.0, 32.5)):
    ph = math.radians(phi_deg)
    z = (math.sin(tilt_rad) * math.cos(ph), math.sin(tilt_rad) * math.sin(ph),
         math.cos(tilt_rad))
    x = T.unit(T.cross((1.0, 0.0, 0.0) if abs(z[0]) < 0.9 else (0.0, 1.0, 0.0), z))
    y = T.cross(z, x)
    return [[x[i], y[i], z[i]] for i in range(3)], list(t)


verdicts = []
for tilt in (0.0099, 0.01, 0.0101):
    R, t = tilted(tilt, 90.0)
    for ang in (0.0, 35.0):
        U = rot((1, 0, 0), math.radians(ang))
        R2, t2 = g.relative_frame(U, [0, 0, 0], mm(U, R),
                                  [sum(U[i][k] * t[k] for k in range(3)) / 1000.0 for i in range(3)])
        try:
            r, fit, good, bad, num = route_of(R2, t2)
            verdicts.append((tilt, ang, good, round(s.path_length(r), 6), r.get('family')))
        except ValueError:
            verdicts.append((tilt, ang, None, None, None))
ok('item 1: verdict continuous across 0.01 rad and unchanged by a 35 deg rigid rotation',
   all(v[2] for v in verdicts) and len(set(v[3] for v in verdicts if v[1] == 0.0)) >= 1
   and all(v[3] == w[3] for v in verdicts for w in verdicts if v[0] == w[0]),
   str(verdicts))

# ---- item 3: nothing on a rotor pad screw, both solvers' current path ----
# a pad screw at 90 deg (0, 11, 8): a pair whose plate stands just over it is refused
pts = [(0.0, 11.0, 8.3), (0.0, 11.0, 30.0)]
num = {'t_ab': [0.0, 0.0, 300.0], 'x_b': [1, 0, 0], 'y_b': [0, 1, 0], 'z_b': [0, 0, 1]}
ok('item 3: material 0.3 mm over a rotor screw head is a head clash',
   P.head_clash(num, pts[:1])[0] is not None)
ok('item 3: material 22 mm over it is only a driver-path report, not a clash',
   P.head_clash(num, pts[1:])[0] is None and P.driver_path(num, pts[1:])[0] is not None)
ok('item 3: the same point as the link\'s own PLATE is a clash too (the plate on a pad screw)',
   P.head_clash(num, [], pts[:1])[0] is not None)
# a stator insert: the plate is its seat (a plate square to a snapped axis stands 0.2 mm off
# it, Luna's square links were refused for that); a ribbon there stands on the head
ins = (g.INSERT_RADIUS * math.cos(math.radians(g.INSERT_ANGLES[0])),
       g.INSERT_RADIUS * math.sin(math.radians(g.INSERT_ANGLES[0])))
q_ins = (ins[0], ins[1], 300.0 + P.ZETA_FREE - 0.2)
ok('item 3: the own plate 0.2 mm past an insert seat is not a clash (it IS the seat)',
   P.head_clash(num, [], [q_ins])[0] is None)
ok('item 3: ribbon material 0.2 mm over an insert seat is a head clash',
   P.head_clash(num, [q_ins])[1] == 'stator insert')
ok('item 3: 0.04 mm over the seat (under FLAT_TOL) is flat, not a clash',
   P.head_clash(num, [(ins[0], ins[1], 300.0 + P.ZETA_FREE - 0.04)])[0] is None)

# ---- item 4: web and rings on BOTH faces at 0.3 and 179.7 deg (Codex geo_web.py) ----
for th in (0.3, 179.7):
    R, t = T.pair(th, 180.0, 40.0, 150.0)
    r, fit, good, bad, num = route_of(R, t)
    ok('item 4: %.1f deg pair: web %.4f and rings %.3f on both faces, checker passes'
       % (th, num['opening_web'], num['insert_ring_min']),
       good and num['opening_web'] >= 3.0 - 1e-6, str(bad))

# ---- item 5: a step under 0.05 mm is flat ----
R, t = T.pair(180.0, 0.0, -24.5 + 0.03, 200.0)
r, fit, good, bad, num = route_of(R, t)
ok('item 5: a 0.03 mm step is a flat plate, one straight', r.get('family') == 'flat'
   and len(r['path']) == 1 and good, '%s %d segs %s' % (r.get('family'), len(r['path']), bad))
R, t = T.pair(180.0, 0.0, -24.5 + 0.2, 200.0)
r, fit, good, bad, num = route_of(R, t)
ok('item 5: a 0.2 mm step is still a step', r.get('family') == 'step', r.get('family'))

# ---- item 6: the two checks that could never reject, with planted violations ----
inside = (0.0, 0.0, -10.0)                 # inside module B's stator shell, frame B
ok('item 6: solid_dist is SIGNED (negative inside)', P.solid_dist(inside, P.KEEP_B) < 0.0,
   '%.3f' % P.solid_dist(inside, P.KEEP_B))
num_b = {'t_ab': [0.0, 0.0, 0.0], 'x_b': [1, 0, 0], 'y_b': [0, 1, 0], 'z_b': [0, 0, 1],
         'u': [1.0, 0.0, 0.0], 'w': [0.0, 1.0, 0.0]}
gap, _at = P.module_b_gap(num_b, [inside])
ok('item 6: a collar point planted inside module B gives a negative gap, so the collar check '
   '(gap < 0 refuses) rejects it', gap < 0.0, '%.3f' % gap)
# self-plate: an edge route whose SECOND segment crosses its own plate
R, t = T.pair(180.0, 0.0, -24.5, 200.0)
r, fit, good, bad, num = route_of(R, t)
nm = r['numbers']
Ct = r['plate_centre']
segs = [('line', (0.0, 0.0, 4.0), (r['end_point'][0], 0.0, 4.0)),
        ('line', (r['end_point'][0], 0.0, 4.0), (r['end_point'][0], 0.0, 30.0)),
        ('line', (r['end_point'][0], 0.0, 30.0), (r['end_point'][0], 0.0, 31.0))]
own, _p = P.ribbon_vs_own_plate(nm, r['R_t'], r['flange'], segs, P.Section(52, 8))
ok('item 6: an edge-entry link planted through its own plate is caught', own is not None,
   str(own))

# ---- item 7: the checker proves the link reaches both pads (Codex checker_mutants.py) ----
R, t = T.pair(0.0, 90.0, 32.5, 150.0)
r, fit, good, bad, num = route_of(R, t)
sg = r['path'][-1]
short = dict(r, path=r['path'][:-1] + [('line', sg[1], (75.0, sg[2][1], sg[2][2]))])
g2, b2, _n = T.check(R, t, 26.0, short, fit['spin'])
ok('item 7: a link shortened 75 mm short of its plate fails the checker', not g2, str(b2[:1]))
# the known-feasible witness the full run missed once: a face entry whose shortest-spine vertex
# puts the collar 0.001 mm into module B; the solver steps into the vertex interval
R = [[0.9942595647201846, 0.025852855008776376, 0.10382460137329877],
     [-0.04769566050737317, 0.9757141488940104, 0.21379201017999305],
     [-0.0957759987219899, -0.21751673392162735, 0.971346193966329]]
t = [-25.01290540849811, -51.505705362622244, -113.59896379748851]
r, fit, good, bad, num = route_of(R, t)
ok('item 7: the witness at 13.7 deg is found by stepping into the face vertex interval',
   good and r.get('retreat', 0.0) > 0.0, '%s, stepped %s mm, checker %s'
   % (r.get('candidate'), r.get('retreat'), bad[:1]))
ok('item 7: the checker measures that collar against module B (signed, >= 0 on the link taken)',
   num.get('gap_collar_b') is not None and num['gap_collar_b'] >= -1e-6,
   'collar gap %s' % num.get('gap_collar_b'))

# ---- item 8: non-default pad or section ----
for pad_r, width, depth, what in ((20.5, 20.0, 8.0, 'pad r 20.5'), (26.0, 52.0, 4.0,
                                                                   'section 52 x 4')):
    try:
        P.general_route(*T.pair(0.0, 0.0, 32.5 - 28.5, 150.0), pad_r, width, thickness=depth,
                        spin_free=True)
        ok('item 8: %s is refused by name' % what, False)
    except ValueError as e:
        ok('item 8: %s is refused by name' % what, 'EXO-526' in str(e), str(e)[:90])

# ---- item 9: selection and fixed spin (Codex selection.py, recover_fixed.py) ----
R, t = T.pair(20.0, 0.0, 120.0, 150.0)
r, fit, good, bad, num = route_of(R, t)
ok('item 9: (20, 0, 120, 150) takes the 209.5 mm one-bend link',
   abs(r['spine'] - 209.52) < 0.1 and r['n_bends'] == 1 and good,
   '%.2f mm, %d bends' % (r['spine'], r['n_bends']))
Rfix = g.spin_frame(R, fit['spin'])
try:
    r2 = s.sweep_route(Rfix, t, 26.0, 52.0)
    ok('item 9: the same pair with module B fixed at that spin is not refused', True,
       r2['candidate'])
except ValueError as e:
    ok('item 9: the same pair with module B fixed at that spin is not refused', False,
       str(e)[:120])

# ---- item 2: the range gate's contact test against exact references (fast) ----
def _obb(rng):
    c = [rng.uniform(-30, 30) for _ in range(3)]
    ax = [rng.gauss(0, 1) for _ in range(3)]
    n = math.sqrt(sum(v * v for v in ax))
    R = RG._rot([v / n for v in ax], rng.uniform(0, math.pi))
    h = [rng.uniform(2, 25) for _ in range(3)]
    return c, R, h


def _sat(A, B):
    """Exact overlap of two boxes: the 15-axis separating axis test."""
    (ca, Ra, ha), (cb, Rb, hb) = A, B
    ea = [[Ra[k][i] for k in range(3)] for i in range(3)]
    eb = [[Rb[k][i] for k in range(3)] for i in range(3)]
    axes = ea + eb + [RG._cross(x, y) for x in ea for y in eb]
    d = RG._sub(cb, ca)
    for L in axes:
        if RG._norm(L) < 1e-9:
            continue
        ra = sum(ha[i] * abs(RG._dot(ea[i], L)) for i in range(3))
        rb = sum(hb[i] * abs(RG._dot(eb[i], L)) for i in range(3))
        if abs(RG._dot(d, L)) > ra + rb:
            return False
    return True


def _hull_of(bx):
    c, R, h = bx
    return RG.Hull('t.box', [RG._add(c, RG._mv(R, (sx * h[0], sy * h[1], sz * h[2])))
                             for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])


import random                                   # noqa: E402
rng = random.Random(526)
agree = 0
for _ in range(1500):
    A, B = _obb(rng), _obb(rng)
    agree += RG.intersect(_hull_of(A), RG.IDENT, _hull_of(B), RG.IDENT) == _sat(A, B)
ok('item 2: GJK agrees with the exact separating-axis test on 1500 random box pairs',
   agree == 1500, '%d of 1500' % agree)
agree = 0
for _ in range(1500):
    k = [rng.gauss(0, 1) for _ in range(3)]
    n = math.sqrt(sum(v * v for v in k))
    k = tuple(v / n for v in k)
    cyl = RG.Cyl('t.cyl', (0.0, 0.0, 0.0), k, -10.0, 15.0, 20.0)
    q = tuple(rng.uniform(-30, 30) for _ in range(3))
    h = RG._dot(q, k)
    rad = RG._norm(RG._sub(q, tuple(h * v for v in k)))
    inside = -10.0 <= h <= 15.0 and rad <= 20.0
    agree += RG.intersect(cyl, RG.IDENT, RG.Hull('t.pt', [q]), RG.IDENT) == inside
ok('item 2: GJK agrees with point-in-cylinder on 1500 random points', agree == 1500,
   '%d of 1500' % agree)
agree = 0
for _ in range(300):
    k = [rng.gauss(0, 1) for _ in range(3)]
    n = math.sqrt(sum(v * v for v in k))
    k = tuple(v / n for v in k)
    gap = rng.choice((1.0, 0.01, -0.01, -1.0))
    off = rng.choice((0.0, 10.0, 54.0))           # coaxial, overlapping discs, discs apart
    e = RG._cross(k, (1.0, 0.0, 0.0) if abs(k[0]) < 0.9 else (0.0, 1.0, 0.0))
    e = tuple(v / RG._norm(e) for v in e)
    c1 = RG.Cyl('t.a', (0.0, 0.0, 0.0), k, -24.5, -0.4, 27.0)
    c2 = RG.Cyl('t.b', RG._add((0.0, 0.0, 0.0), e, off), k, -0.4 + gap, 30.0, 26.0)
    agree += RG.intersect(c1, RG.IDENT, c2, RG.IDENT) == (gap <= 0.0 and off < 53.0)
ok('item 2: GJK on stacked parallel cylinders (the case that found the support bug): 300',
   agree == 300, '%d of 300' % agree)
M = RG.motions({'joints': [{'label': 'J', 'origin': (10.0, 0.0, 0.0), 'axis': (0.0, 0.0, 1.0)}]},
               {'J': math.radians(90.0)})[1]
p = RG._add(RG._mv(M[0], (20.0, 0.0, 0.0)), M[1])
ok('item 2: a joint turns its body about the axis through its own origin',
   max(abs(p[0] - 10.0), abs(p[1] - 10.0), abs(p[2])) < 1e-12, str(p))

# ---- item 2: the range gate on YAM (Fable and Codex witnesses; the plan as repaired) ----
# Two recorded YAM answers (free axis sign, slides), sized here by `sweepgen.plan_at` in
# seconds: UNREPAIRED (the EXO-526 solve with 'range_repair': False, a fixture on which the
# witnesses touch) and REPAIRED (what `plan_arm(YAM_SPEC)` returns). `--solve` re-solves YAM
# with `plan_arm` and checks it still returns the repaired answer (about 45 min).
YAM_UNREPAIRED = ({'Y1': 1}, {'Y2': 11.147, 'Y3': -55.447, 'Y4': 11.147, 'Y5': 21.0,
                              'Y6': 28.401})
YAM_REPAIRED = ({'Y1': -1}, {'Y2': 29.728515625, 'Y3': -74.02851562536082,
                             'Y4': -20.271484374639186, 'Y5': 21.0, 'Y6': 48.4013671875})
if not FAST:
    import BuildArmGen
    t0 = time.time()
    YAM = BuildArmGen.YAM_SPEC
    WIT = ({'Y4': -25.0}, {'Y4': -70.0}, {'Y2': 150.0, 'Y3': 15.0, 'Y4': -45.0})

    def rad(q):
        return dict((k, math.radians(v)) for k, v in q.items())

    def reported(gate, lab, v):
        return any(r['from_deg'] - 0.2 <= v <= r['to_deg'] + 0.2
                   for r in gate['joints'][lab]['lost'])
    plan0 = s.plan_at(YAM, *YAM_UNREPAIRED)
    gate0 = RG.range_gate(plan0, pairs=False)
    ok('item 2: the unrepaired YAM fixture routes 5 of 5 links',
       all(L['route'] is not None for L in plan0['links']))
    hit70, hit3 = RG.pose_contacts(plan0, rad(WIT[1])), RG.pose_contacts(plan0, rad(WIT[2]))
    ok('item 2: the gate sees joint4 -70 (Y6 into Y1) in the fixture and reports it as lost',
       bool(hit70) and reported(gate0, 'Y4', -70.0), str(hit70[:2]))
    ok('item 2: (150, 15, -45) touches in the fixture (Y6 into Y1)', bool(hit3), str(hit3[:2]))
    plan = s.plan_at(YAM, *YAM_REPAIRED)
    ok('item 2: the repaired YAM answer routes 5 of 5 links',
       all(L['route'] is not None for L in plan['links']))
    gate = RG.range_gate(plan, poses=WIT)
    for q in WIT:
        hits = RG.pose_contacts(plan, rad(q))
        rep_ = len(q) == 1 and reported(gate, *list(q.items())[0])
        ok('item 2: repaired YAM at %s: free, or the gate reports the loss' % q,
           not hits or rep_, 'contacts %s, reported %s' % (hits[:2], rep_))
    # Fable's joint5 block, every degree: a contact anywhere in it must be a reported loss
    unrep = [v for v in range(-90, -12)
             if RG.pose_contacts(plan, rad({'Y5': float(v)})) and not reported(gate, 'Y5', v)]
    ok('item 2: repaired YAM joint5 over Fable\'s block -90..-12.9, every degree: free or '
       'reported', not unrep, 'unreported contacts at %s' % unrep[:5])
    for lab in ('Y4', 'Y5'):
        v = gate['joints'][lab]
        ok('item 2: YAM joint %s: free %.1f of %.1f deg, lost %s (reported)' % (
            lab, v['free_deg'], v['range_deg'][1] - v['range_deg'][0],
            [(round(r['from_deg'], 1), round(r['to_deg'], 1)) for r in v['lost']]), True)
    ok('item 2: YAM fixtures sized and gated in %.0f s' % (time.time() - t0), True)
    if '--solve' in sys.argv:
        t0 = time.time()
        p_s = s.plan_arm(YAM, gate=False)
        same = (p_s['combo'] == YAM_REPAIRED[0] and all(
            abs(p_s['slides'].get(k, 0.0) - v) < 1e-3 for k, v in YAM_REPAIRED[1].items()))
        ok('item 2: plan_arm(YAM_SPEC) still returns the recorded repaired answer (%.0f s)'
           % (time.time() - t0), same, '%s %s' % (p_s['combo'], dict(
               (k, round(v, 3)) for k, v in p_s['slides'].items())))

print()
if fails:
    print('FAILED (%d): %s' % (len(fails), fails))
    sys.exit(1)
print('all checks passed')
