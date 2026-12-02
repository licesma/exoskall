"""EXO-578 regression tests for generator v2 (the CURRENT planner; G1 and Luna stay on the
frozen legacy planner, tested by tools/test_armgen.py). One block per EXO-578 item.

    python3 tools/test_gen_v2.py            # all
    python3 tools/test_gen_v2.py --fast     # without the slower plan-level blocks
"""
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '_adsk_stub'))
sys.path.insert(0, os.path.join(REPO, 'fusion_scripts', 'BuildArm'))

import armgen as g                 # noqa: E402
import sweepgen as s               # noqa: E402
import rangegate as RG             # noqa: E402

FAST = '--fast' in sys.argv
PANDA_BUDGET = 450.0      # EXO-672: work units (about CPU s) for the Panda regression plan
fails = []


def ok(name, cond, detail=''):
    print('%s %s%s' % ('ok  ' if cond else 'FAIL', name, ('  [%s]' % detail) if detail else ''))
    if not cond:
        fails.append(name)


def corpus_entry(key):
    with open(os.path.join(REPO, 'arms', 'corpus.json')) as fh:
        for a in json.load(fh)['arms']:
            if a['key'] == key:
                return a
    raise KeyError(key)


# ---- item 1: the END LINK ----
ring, pieces, _chans = s.end_mount_outline()
heads = [(g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a)),
          g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a))) for a in g.ROTOR_HOLE_ANGLES]
clear = min(min(math.hypot(px - hx, py - hy) for hx, hy in heads)
            for px, py in [(x, y) for pc in pieces for (x, y) in pc])
ok('item 1: the mount block outline covers the hub and clears every rotor screw head',
   s._point_in_poly((0.0, 0.0), ring) and not any(s._point_in_poly(h, ring) for h in heads),
   '%d ring points, %d convex pieces' % (len(ring), len(pieces)))
# volume test: each head counterbore cylinder against each convex piece of the block (GJK)
F = ([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]], (0.0, 0.0, 0.0))
hit = []
for hx, hy in heads:
    cyl = RG.Cyl('h', (hx, hy, 0.0), (0.0, 0.0, 1.0), g.rotor_head_seat_z(),
                 g.rotor_head_seat_z() + 3.0 + g.MIN_CLEARANCE, g.ROTOR_CBORE_R)
    for pc in pieces:
        hull = RG.Hull('m', [(x, y, z) for (x, y) in pc for z in (g.ROTOR_PAD_T, 40.0)])
        if RG.intersect(cyl, RG.IDENT, hull, RG.IDENT):
            hit.append((hx, hy))
ok('item 1: no piece of the mount block touches a rotor head (r 3.1, to 1 mm over its top)',
   not hit, str(hit[:2]))
ok('item 1: the nearest block point is %.2f mm from a head axis (head r %.1f + 0.4 clear)'
   % (clear, g.ROTOR_CBORE_R), clear >= g.ROTOR_CBORE_R + s.END_SLOT_CLEAR - 1e-9)

if not FAST:
    import BuildArmGen
    spec = dict(BuildArmGen.YAM_SPEC)
    joints, by_child = g.parse_urdf(spec['urdf'])
    t0 = time.time()
    ans = {'Y2': 29.728515625, 'Y3': -74.02851562536082, 'Y4': -20.271484374639186,
           'Y5': 21.0}
    plan = s.plan_at(spec, {'Y1': -1}, dict(ans, Y6=-16.0))
    E = plan['end_link']
    lj = g.limited_joint(dict(joints['joint6'], name='joint6'), plan['signs']['Y6'],
                         g.ROTOR_PAD_R)
    ok('item 1: YAM gets end_Y6 on joint6, not refused, mount face 16 mm over the rotor face',
       E is not None and not E['refused'] and abs(E['face_h'] - 16.0) < 1e-9,
       '%s face %.3f' % (E and E['refused'], E and E['face_h']))
    ok('item 1: end_Y6 carries joint6\'s stop sized from its URDF limits (limited_joint)',
       abs(E['stop']['stop_angle'] - lj['stop_angle']) < 1e-12
       and abs(E['stop']['stop_half'] - lj['stop_half']) < 1e-12,
       '%.5f +- %.5f deg' % (E['stop']['stop_angle'], E['stop']['stop_half']))
    Rt, tt = s.link_world_frame('gripper', joints, by_child)
    em = E['end_mount']
    dt = max(abs(em['t'][i] - tt[i] * 1000.0) for i in range(3))
    dR = max(abs(em['R'][i][k] - Rt[i][k]) for i in range(3) for k in range(3))
    ok('item 1: the end mount IS the URDF tip frame (gripper)', dt < 1e-9 and dR < 1e-12,
       '%.1e mm, %.1e' % (dt, dR))
    ok('item 1: the tip origin lies on the mount face (module frame z = face height)',
       abs(E['tip_local'][2] - E['face_h']) < 1e-12
       and math.hypot(E['tip_local'][0], E['tip_local'][1]) < 1e-9)
    names = set(p.name for body in RG.bodies(plan) for p in body)
    ok('item 1: the range gate carries the end link (pad, stop, mount block)',
       {'Y6.pad', 'Y6.stop', 'end_Y6.mount'} <= names)
    plan2 = s.plan_at(spec, {'Y1': -1}, dict(ans, Y6=-10.0))
    ok('item 1: a last module 6 mm too close to the tip refuses the end link by name',
       plan2['end_link']['refused'] is not None and 'needs 16.0' in plan2['end_link']['refused'],
       plan2['end_link']['refused'])
    smax = s.end_slide_max(spec, joints, by_child, plan['signs'])
    ok('item 1: the slide solvers keep the last module at or below -16 mm (end_slide_max)',
       abs(smax['Y6'] + 16.0) < 1e-9, str(smax))
    frames0 = s.seed_frames(spec, joints, by_child, plan['shift'],
                            signs={'Y1': -1})[0]
    sl, rows = s.solve_slides(frames0, plan['order'], init=smax, slide_max=smax)
    ok('item 1: the body-only slide solve starts Y6 at -16 and never moves it past it',
       sl['Y6'] <= -16.0 + 1e-9, str(dict((k, round(v, 3)) for k, v in sl.items())))
    print('     (item 1 plan-level blocks in %.0f s)' % (time.time() - t0))

# ---- item 2: the first joint's seed and the spec built from the corpus ----
corpus_path = os.path.join(REPO, 'arms', 'corpus.json')
with open(corpus_path) as fh:
    corpus = json.load(fh)['arms']
crash, n_arms = [], 0
for e in corpus:
    if not e.get('in_scope') and e['key'] != 'yam':
        continue
    n_arms += 1
    try:
        sp = s.spec_from_entry(e, corpus_path)
        jj, bc = g.parse_urdf(sp['urdf'])
        o, _a = g.joint_world_pose(sp['origin_at'], jj, bc)
        _f, _l, table = s.seed_frames(sp, jj, bc, o)
        free = sorted(k for k, v in table.items() if v['solved'])
        for k in range(2 ** len(free)):
            combo = dict((lab, 1 if (k >> i) & 1 == 0 else -1) for i, lab in enumerate(free))
            s.seed_frames(sp, jj, bc, o, signs=combo)
    except Exception as ex:
        crash.append('%s: %s' % (e['key'], ex))
ok('item 2: every in-scope corpus arm and YAM seeds every sign combination without a crash '
   '(%d arms)' % n_arms, not crash, '; '.join(crash[:3]))
vertical = [e['key'] for e in corpus if e.get('in_scope') and abs(abs(g.joint_world_pose(
    e['arm_joints'][0], *g.parse_urdf(os.path.join(REPO, e['urdf'])))[1][2]) - 1.0) < 1e-9]
ok('item 2: that includes the arms with a vertical first joint (%d)' % len(vertical),
   len(vertical) >= 15, ', '.join(vertical[:4]))
import BuildArmGen                                       # noqa: E402
y = BuildArmGen.YAM_SPEC
yb = s.spec_from_entry(s.corpus_entry('yam', corpus_path), corpus_path, prefix='Y')
ok('item 2: YAM_SPEC is the builder\'s output (modules, links, limits, tip) plus Fusion '
   'document options', all(y[k] == yb[k] for k in ('derived', 'links', 'limited', 'tip_link',
                                                     'origin_at', 'fixed')),
   ', '.join(sorted(k for k in y if k not in yb or y[k] != yb[k])))
ok('item 2: the first-joint seed never lies along the axis (world Z axis, arm straight up)',
   abs(g.dot(g.unit(s.off_axis_seed([[0.0, 0.0, 1.0]], [0.0, 0.0, 1.0])), [0.0, 0.0, 1.0]))
   < 0.98)

# ---- EXO-608 item 1: rings, flange pattern, outward face, index mark ----
def _end_of(key, combo=None, slides=None):
    sp = s.spec_from_entry(s.corpus_entry(key, corpus_path), corpus_path)
    jj, bc = g.parse_urdf(sp['urdf'])
    o = g.joint_world_pose(sp['origin_at'], jj, bc)[0]
    _f0, _l0, tb = s.seed_frames(sp, jj, bc, o)
    free = sorted(k for k, v in tb.items() if v['solved'])
    cb = dict((k, 1) for k in free)
    cb.update(combo or {})
    smax = s.end_slide_max(sp, jj, bc, s.axis_signs_of(sp, cb, tb)) or {}
    sl = dict(smax)
    sl.update(slides or {})
    fr = s.seed_frames(sp, jj, bc, o, signs=cb, slides=sl)[0]
    sg = s._signs_of(sp, jj, bc, fr)
    return s.end_link(sp, jj, bc, o, fr, sg, s.joint_stops(sp, jj, s.spec_links(sp), sg))
e_y = _end_of('yam')
ok('EXO-608 1a: every rotor screw ring on the end link is >= 2.0 mm, by construction and as '
   'measured (YAM: %.3f, bounded by %s)' % (min(r['ring'] for r in e_y['rings']),
                                           min(e_y['rings'], key=lambda r: r['ring'])['bound']),
   e_y['refused'] is None and min(r['ring'] for r in e_y['rings']) >= 2.0)
e_u = _end_of('ur5e')
ok('EXO-608 1c: UR5e\'s ISO 9409-1-50-4-M6 flange is drilled in the plan: 4 M6 inserts on '
   'the 50 mm circle and a 6 mm dowel pin, on a block and pad grown to r %.2f, rings >= 2.0'
   % e_u['pad_r'], e_u['refused'] is None and len(e_u['holes']) == 4 and e_u['pin'] is not None
   and e_u['pad_r'] > 26.0 and min(r['ring'] for r in e_u['rings']) >= 2.0,
   'pin at the ISO place: %s; channel turns %s'
   % (e_u['pin_iso'], [c['turn_deg'] for c in e_u['channels']]))
_e101 = dict(s.corpus_entry('so101', corpus_path))
_e101.pop('tool_interface', None)
_s101 = s.spec_from_entry(_e101, corpus_path)
ok('EXO-608 1c: an arm whose corpus gives no pattern and no tool interface keeps a blank '
   'face (SO-101 without its EXO-917 record)', s.interface_spec(_s101) is None
   and not _s101.get('end_mount_flange'))
miss = []
for ph in range(0, 90, 5):
    try:
        s._mount_layout(s.flange_pattern('ISO 9409-1-50-4-M6'), float(ph))
    except ValueError:
        miss.append(ph)
ok('EXO-608 1c: an ISO 50 flange fits at every clocking (0..85 deg in 5 deg steps), the pin '
   'moving off its ISO place where a rotor screw is under it', not miss, str(miss))
e_p = _end_of('franka_panda', {'A7': -1}, {'A7': -123.0})
ok('EXO-608 1b: Panda with A7 sign -1 (face 180 deg backwards, Codex) is refused by name',
   e_p['refused'] is not None and 'faces back' in e_p['refused'], e_p['refused'])
e_g = _end_of('kinova_gen3')
ok('EXO-608 1d: a continuous last joint (Gen3) gets an index mark as its zero reference',
   e_g['stop'] is None and e_g['index'] is not None, str(e_g['index'] and e_g['index']['kind'][:40]))


def _notch_ok(ix, pad_r, pad_z):
    """The checker's 2b reading of a notch (rule2_matches_robot.encoder_zero), restated: its
    kind begins with 'a notch on the pad rim', it is drawn (angle, r_in, r_out, width, z) and
    it cuts its pad's rim."""
    return (ix is not None and ix['kind'].startswith('a notch on the pad rim')
            and ix['r_in'] < pad_r <= ix['r_out'] and ix['width'] > 0.0
            and min(ix['z'][1], max(pad_z)) - max(ix['z'][0], min(pad_z)) > 0.0)


_sg3 = s.spec_from_entry(s.corpus_entry('kinova_gen3', corpus_path), corpus_path)
_pg3 = s.plan_at(_sg3, {}, {})
_dg3 = s.plan_data(_pg3)
_cont = [j['label'] for j in _pg3['joints'] if j['lower'] is None]
_bad3 = []
for _L in _pg3['links']:
    if _L['a'] in _cont and _L['route'] is not None:
        _ix = _L.get('index')
        _u = _L['route']['u']
        _th = math.radians(_ix['angle_deg']) if _ix else 0.0
        if not _notch_ok(_ix, _L['pad_r'], [0.0, g.PAD_T]) or (
                math.cos(_th) * _u[0] + math.sin(_th) * _u[1] > 0.0):
            _bad3.append(_L['name'])
_zr = dict((m_['label'], m_['zero_reference']) for m_ in _dg3['modules'])
ok('EXO-916 3: Gen3\'s continuous joints (%s) carry an index notch drawn as geometry on the '
   'link on their rotor (behind the ribbon, cutting the pad rim, its stator mark at the same '
   'angle), plan_data names it as their zero reference, and the end link\'s notch is drawn too'
   % ', '.join(_cont), not _bad3 and all(
       (_zr[l_] or '').startswith('the index notch of') for l_ in _cont
       if any(L_['a'] == l_ and L_['route'] is not None for L_ in _pg3['links'])
       or l_ == _pg3['end_link']['a'])
   and _notch_ok(_pg3['end_link']['index'], _pg3['end_link']['pad_r'], [0.0, g.ROTOR_PAD_T])
   and all(L_.get('index') for L_ in _dg3['links'] if L_['a'] in _cont
           and L_['status'] == 'planned'), str(_bad3))

# ---- item 1 (owner, 2026-12-01): the end mount holds the robot's TOOL FLANGE ----
sp_p = s.spec_from_entry(s.corpus_entry('franka_panda', corpus_path), corpus_path)
sp_y = s.spec_from_entry(s.corpus_entry('yam', corpus_path), corpus_path)
ok('item 1: Panda\'s end mount holds panda_link8 (the flange) with its ISO 9409 pattern; '
   'YAM (no flange_link) keeps its tip link',
   sp_p['mount_link'] == 'panda_link8' and 'ISO 9409' in (sp_p['end_mount_pattern'] or '')
   and sp_y['mount_link'] == 'gripper', '%s / %s' % (sp_p['mount_link'], sp_y['mount_link']))
jp, bp = g.parse_urdf(sp_p['urdf'])
ax7 = g.joint_world_pose('panda_joint7', jp, bp)[1]
sm = [s.end_slide_max(sp_p, jp, bp, {'A7': sg})['A7'] for sg in (1, -1)]
ok('item 1: with the flange 107 mm out along joint7, the last module may sit up to 91 mm '
   'out (its face 16 mm short of the flange), whichever way it faces', sorted(round(v, 6)
                                                                           for v in sm)
   == [-123.0, 91.0], str(sm))

# ---- item 3 (and Fable A): the gate's speed-ups give the same answer; the reference pose ----
import pairgen as P                                      # noqa: E402
sys.path.insert(0, HERE)
import pair_property_test as T                          # noqa: E402
plan_fixture = {'joints': [{'label': 'J1', 'origin': (0.0, 0.0, 0.0), 'axis': (0.0, 0.0, 1.0),
                            'lower': math.radians(20.0), 'upper': math.radians(90.0)},
                           {'label': 'J2', 'origin': (0.0, 0.0, 0.0), 'axis': (1.0, 0.0, 0.0),
                            'lower': -1.0, 'upper': 1.0}]}
ref = RG.reference_pose(plan_fixture)
ok('item 3: a joint whose range excludes 0 is held at its limit nearest 0 (Fable gate_zero)',
   abs(ref['J1'] - math.radians(20.0)) < 1e-12 and ref['J2'] == 0.0, str(ref))

# ---- item 5: a plate or wall on a screw head is a VOLUME test (Codex EXO-575 witness) ----
def rz(a):
    c, sn = math.cos(math.radians(a)), math.sin(math.radians(a))
    return [[c, -sn, 0.0], [sn, c, 0.0], [0.0, 0.0, 1.0]]


def mmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


Mw = rz(-44.0)
Rw = mmul(Mw, [[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
tw = [sum(Mw[i][k] * v for k, v in enumerate((35.5, -20.0, 45.5))) for i in range(3)]
try:
    s.spin_check(Rw, tw, 26.0, 52.0)
    ok('item 5: Codex\'s square pair with the plate through a rotor screw head is refused', False)
except ValueError as e:
    ok('item 5: Codex\'s square pair with the plate through a rotor screw head is refused',
       'volume test' in str(e), str(e)[:120])
orig = P.head_volume_clash
P.head_volume_clash = lambda r: None
s._ROUTE_MEMO.clear()
try:
    rr, ff = s.spin_check(Rw, tw, 26.0, 52.0)
    good, bad, num = T.check(Rw, tw, 26.0, rr, ff['spin'])
    ok('item 5: with the solver\'s volume test planted off, the checker\'s own volume test '
       'rejects that link', not good and num['head_volume_hits'] > 0,
       '%s points' % num['head_volume_hits'])
finally:
    P.head_volume_clash = orig
    s._ROUTE_MEMO.clear()

# ---- item 6: the planner's section is the swept one (rotation minimising) ----
a_, b_ = math.radians(30.0), math.radians(20.0)
dv = (math.cos(a_) * math.cos(b_), math.sin(a_) * math.cos(b_), math.sin(b_))
_d, nv = s._seg_frame(('line', (0.0, 0.0, 0.0), dv), (0.0, 0.0, 0.0))
want = (-math.cos(a_) * math.sin(b_), -math.sin(a_) * math.sin(b_), math.cos(b_))
ok('item 6: after a 30 deg plan turn a 20 deg rise keeps the section normal in the vertical '
   'plane of the path (the sweep\'s frame; the old (s, z) rule twisted it)',
   max(abs(nv[i] - want[i]) for i in range(3)) < 1e-12, str([round(v, 6) for v in nv]))

# ---- Codex EXO-574 small items ----
Rs, ts = T.pair(87.0, 180.0, 0.0, 60.0)
rs, _fs = s.spin_check(Rs, ts, 26.0, 52.0)
ok('selection: (87, 180, 0, 60) takes the shorter of its two three-arc links (158 mm spine)',
   rs['spine'] < 160.0, '%.2f mm, %d arcs' % (rs['spine'], rs['n_bends']))
th = 90.0 - math.degrees(0.01)
Rb, tb = T.pair(th, 90.0, 40.0, 60.0)
U = RG._rot(T.unit((1.0, 2.0, 3.0)), math.radians(5.0))
RR, tt = g.relative_frame(U, [0.0, 0.0, 0.0], RG._mm(U, Rb), RG._mv(U, [v / 1000.0 for v in tb]))


def verdict(R, t):
    try:
        return round(s.path_length(s.spin_check(R, t, 26.0, 52.0)[0]), 3)
    except ValueError:
        return None
v0, v1 = verdict(Rb, tb), verdict(RR, tt)
ok('switch: a pair AT 0.573 deg from square keeps its verdict under a 5 deg rigid rotation',
   v0 == v1 or (v0 is not None and v1 is not None and abs(v0 - v1) < 1e-6), '%s / %s' % (v0, v1))
try:
    s.plan_arm({'planner': 'legacy', 'key': 'luna'})
    ok('legacy: plan_arm refuses a legacy spec by name', False)
except ValueError as e:
    ok('legacy: plan_arm refuses a legacy spec by name', 'legacy' in str(e), str(e)[:80])
_pt = g.ROTOR_PAD_T
g.ROTOR_PAD_T = 9.0
try:
    P.attachment_check(27.0, P.Section(20.0, 8.0))
    ok('pad: a 9 mm rotor pad with an 8 mm section is refused by name', False)
except ValueError as e:
    ok('pad: a 9 mm rotor pad with an 8 mm section is refused by name', 'rotor pad 9.0' in str(e))
finally:
    g.ROTOR_PAD_T = _pt
ok('bend cap: no general link turns an arc over %.0f deg (the pair above: %.1f)'
   % (P.BEND_MAX_DEG, rs['max_bend_deg']), rs['max_bend_deg'] <= P.BEND_MAX_DEG + 1e-9)

# ---- EXO-608 items 2, 3, 7 (fast) ----
ok('EXO-608 3: a robot angle is matched by whole turns into the stop window (720 deg joint)',
   abs(RG._wrap_into(math.radians(300.0), (math.radians(-165.0), math.radians(165.0)))
       - math.radians(-60.0)) < 1e-12
   and RG._wrap_into(math.radians(175.0), (math.radians(-165.0), math.radians(165.0))) is None)
fake = {'links': [{'name': 'link_A12', 'a': 'A1', 'b': 'A2', 'route': None}], 'end_link': None}
cv0, st0 = RG.coverage(fake, n=10)
ok('EXO-608 2: an incomplete plan (a refused link) covers nothing, and says why',
   cv0 == 0.0 and 'incomplete' in st0, st0.get('incomplete'))
import importlib                                          # noqa: E402
import BuildArm as BA                                     # noqa: E402
_repo = BA.REPO_DIR
try:
    BA.REPO_DIR = '/nonexistent'
    y_missing = BuildArmGen._yam_entry_spec()
finally:
    BA.REPO_DIR = _repo
ok('EXO-608 7: BuildArmGen (and so G1 and Luna) imports without arms/corpus.json; YAM says '
   'it is unavailable', 'unavailable' in y_missing, y_missing.get('unavailable', '')[:60])
pr_ = []
th60 = math.radians(60.0)
s._level_change(pr_, (0.0, 0.0, 4.0), (math.cos(th60), math.sin(th60)), 60.0, 15.0)
want = (-math.cos(th60), -math.sin(th60), 0.0)
errs = [math.degrees(math.acos(min(1.0, abs(sum(a_ * b_ for a_, b_ in zip(
    want, s._seg_frame(sg, pt)[1])))))) for sg, pt in ((pr_[0], pr_[0][3]), (pr_[1], pr_[1][1]),
                                                       (pr_[2], pr_[2][1]))]
ok('EXO-608 7: the section normal on a vertical riser after a 60 deg lateral departure is the '
   'level change\'s own (Codex: a 60 deg jump)', max(errs) < 1e-6, str([round(e, 3)
                                                                       for e in errs]))
import copy                                               # noqa: E402
Rm, tm = T.pair(0.0, 90.0, 32.5, 150.0)
rm, fm = s.spin_check(Rm, tm, 26.0, 52.0)


def mutant(fun):
    z = copy.deepcopy(rm)
    fun(z)
    return T.check(Rm, tm, 26.0, z, fm['spin'])[0]


def jump(z):
    pts = [(x, 0.0, 4.0) for x in (0.0, 60.0, 90.0, 150.0)]
    z.update(path=[('line', a_, b_) for a_, b_ in zip(pts, pts[1:])],
             roll=[(0.0, 0.0), (math.radians(80.0),) * 2, (0.0, 0.0)])
caught = [not mutant(f) for f in (
    lambda z: z.update(R_t=[[-row[0], row[1], row[2]] for row in z['R_t']]),
    lambda z: z.update(pad_r=5.0), lambda z: z.update(width=0.2), jump)]
ok('EXO-608 7: the checker catches the four route mutations it let pass (reflected plate, '
   'r 5 pad, 0.2 mm width, 80 deg section jump); the unmutated route passes',
   all(caught) and T.check(Rm, tm, 26.0, rm, fm['spin'])[0], str(caught))

if not FAST:
    # ---- items 4 and 7 on YAM: Codex's two gate poses, coverage, plan as plain data ----
    plan47 = s.plan_at(spec, {'Y1': -1}, {'Y2': 29.728515625, 'Y3': -74.02851562536082,
                                          'Y4': -20.271484374639186, 'Y5': 21.0,
                                          'Y6': 48.4013671875})

    def qd(*v):
        return dict(('Y%d' % (i + 2), math.radians(x)) for i, x in enumerate(v))
    ok('item 4: Codex\'s false hit (203, 24, -73, 51) is gone with the real stator sector',
       not RG.pose_contacts(plan47, qd(203, 24, -73, 51)))
    ok('EXO-608 7: Codex\'s four-joint fold (155, 10, -35, -45) touches (Y12 ribbon into the '
       'Y56 plate), seen at that pose', bool(RG.pose_contacts(plan47, qd(155, 10, -35, -45))))
    Et = plan['end_link']
    names_t = set(p_.name for body in RG.bodies(plan) for p_ in body)
    ok('EXO-608 5: the end link carries the %s mm tool box, in the gate\'s bodies'
       % (Et['tool'] and Et['tool']['size']), Et['tool'] is not None
       and 'end_Y6.tool' in names_t)
    Bs = RG.bodies(plan47)
    k6 = plan47['order'].index('Y6') + 1
    Bs[k6] += RG._rotor_heads('Y6', RG._frame_mm(plan47, 'Y6'))
    Bs[k6].sphere = None
    nb = len(Bs)
    hits = RG.contacts(Bs, RG.motions(plan47, qd(42, 28, -93, -18, -91)),
                       [(i, j) for i in range(nb) for j in range(i + 1, nb)])
    ok('item 4: Codex\'s missed contact (42, 28, -93, -18, -91) is found once Y6 carries its '
       'rotor screws (Y2 stator x Y6 heads)', ('Y2.stator', 'Y6.rotorheads') in hits,
       str(sorted(set(hits))[:3]))
    cov, st = RG.coverage(plan, n=60)
    ok('item 4: pose coverage is computed over all body pairs (%.3f of 60, top contact %s)'
       % (cov, st['touching'][:1]), 0.0 <= cov <= 1.0)
    plan['range'] = RG.range_gate(plan, pairs=False)
    plan['coverage'] = {'share': cov, 'stats': st, 'what': 'test'}
    d = s.plan_data(plan)
    txt = json.dumps(d)
    ok('item 7: plan_data is plain data (json round trip) with the end mount and zero refs',
       json.loads(txt)['end_mount']['link'] == 'gripper'
       and d['modules'][-1]['zero_reference'] == 'the lower stop contact of end_Y6',
       '%d bytes' % len(txt))
    t0 = time.time()
    c0 = time.process_time()
    quick = s.plan_arm(spec, budget_s=1.0, improve=False, gate=False)
    ok('item 3: with a 1 s budget plan_arm still returns a complete plan (the first quick '
       'answer), marked stopped by budget', quick['search']['stopped_by_budget']
       and len(quick['links']) == 5 and quick.get('end_link') is not None,
       '%.0f s CPU' % (time.process_time() - c0))

# ---- EXO-672 (fast): per-joint stop arcs (owner, 2026-12-01, EXO-530) ----
_fl = g.STOP_ARC_FLOOR_DEG
_rows = []
for rng_deg in (180.0, 330.0, 332.0, 340.0, 350.0):
    a_, b_ = g.stop_arcs(math.radians(rng_deg))
    _rows.append((rng_deg, math.degrees(a_), math.degrees(b_)))
ok('EXO-672 cap: equal blocks on every joint, (360 - travel) / 2 each (%s); one turn reaches '
   '%.1f deg (floor %.1f)' % (', '.join('%.0f: %.1f/%.1f' % r_ for r_ in _rows),
                              math.degrees(g.max_limited_range()), _fl),
   g.STOP_SPLIT == 'equal' and all(abs(r_[1] - r_[2]) < 1e-9
                                   and abs(r_[1] - (360.0 - r_[0]) / 2.0) < 1e-9 for r_ in _rows)
   and abs(math.degrees(g.max_limited_range()) - (360.0 - 2.0 * _fl)) < 1e-9)
_r5 = g.stop_root_r(math.radians(8.0))
ok('EXO-916 2: an 8 deg link stop has its root moved out to r %.3f, where its chord is the '
   'owner\'s 3 mm wall (%.2f mm; gen-v4 drew 1.80)' % (_r5, g.STOP_MIN_CHORD_MM),
   abs(2.0 * _r5 * math.sin(math.radians(4.0)) - g.STOP_MIN_CHORD_MM) < 1e-9
   and g.stop_root_r(math.radians(30.0)) == g.STOP_R_IN and g.STOP_MIN_CHORD_MM >= 3.0)
_pj = {'name': 'pj', 'lower': math.radians(-166.0031), 'upper': math.radians(166.0031)}
_lp = g.limited_joint(_pj, 1)
_gap = [g.stop_gap(_lp, _pj['lower']), g.stop_gap(_lp, _pj['upper']),
        g.stop_gap(_lp, 0.0)]
ok('EXO-672 cap: Panda\'s 332 deg joint is no longer capped: the stops touch exactly at '
   '-166.0031 and +166.0031 deg (gaps %.1e, %.1e) and clear at 0' % tuple(_gap[:2]),
   not _lp['capped'] and abs(_gap[0]) < 1e-9 and abs(_gap[1]) < 1e-9 and _gap[2] > 0.0)
_old = (g.STOP_ARC_FLOOR_DEG, g.STOP_ARC_MAX_DEG, g.STOP_SPLIT)
try:
    g.STOP_ARC_FLOOR_DEG, g.STOP_ARC_MAX_DEG, g.STOP_SPLIT = 15.0, 15.0, 'drawn'
    _l15 = g.limited_joint(_pj, 1)
    _l15b = g.limited_joint({'name': 'h', 'lower': -math.pi / 2.0, 'upper': math.pi / 2.0}, 1)
    ok('EXO-672 cap: STOP_SPLIT drawn, STOP_ARC_FLOOR_DEG = STOP_ARC_MAX_DEG = 15 give back '
       'EXO-208 exactly '
       '(the 330 deg cap, the 15 deg stator block on a 180 deg joint)',
       _l15['capped'] and abs(math.degrees(_l15['range']) - 330.0) < 1e-9
       and abs(_l15['stop_half'] - 7.5) < 1e-9
       and abs(math.degrees(_l15b['joint_stop_arc']) - 15.0) < 1e-9
       and abs(_l15b['stop_half'] - 82.5) < 1e-9)
finally:
    g.STOP_ARC_FLOOR_DEG, g.STOP_ARC_MAX_DEG, g.STOP_SPLIT = _old

# ---- EXO-916 2 (fast): stops sized by load and coverage together ----
# the strength model reproduces Fable's plain table (EXO-550: the lane r 20..26, 1.8 mm root)
_dev = []
for _arc, _lo, _hi in s.STOP_BREAK_PLAIN:
    _s5 = math.sin(math.radians(_arc) / 2.0)
    _r0 = max(20.0, 1.80 / (2.0 * _s5))
    _bl = s.block_break_nm(_arc, _r0, 26.0, (max(_r0, g.JOINT_STOP_R_IN) + 26.0) / 2.0)
    _dev += [abs(_bl[0] / _lo - 1.0), abs(_bl[1] / _hi - 1.0)]
ok('EXO-916 2: the stop strength model (root bending and shear) gives Fable\'s plain table at '
   '5, 7, 10, 14 and 15 deg within %.1f percent, and grows past 15 deg (the table stopped '
   'there)' % (100.0 * max(_dev)), max(_dev) < 0.06
   and s.block_break_nm(30.0, 20.0, 26.0, 23.5)[0] > 1.5 * s.block_break_nm(15.0, 20.0, 26.0,
                                                                            23.5)[0])
_cp1 = os.path.join(REPO, 'arms', 'corpus.json')
_bad2, _seen2 = [], []
for _key in ('ur5e', 'wx250s', 'franka_panda', 'ur10e'):
    _spk = s.spec_from_entry(s.corpus_entry(_key, _cp1), _cp1)
    _jk, _bk = g.parse_urdf(_spk['urdf'])
    _ok_, _a_ = g.joint_world_pose(_spk['origin_at'], _jk, _bk)
    _sp2, _rec2 = s.choose_stops(_spk, _jk, _bk, _ok_)
    _seen2.append('%s %.3f' % (_key, _rec2['stop_only']))
    if _rec2['stop_only'] < _rec2['target'] - 1e-12:
        _bad2.append('%s bound %.3f under %.3f' % (_key, _rec2['stop_only'], _rec2['target']))
    for _j in _rec2['joints']:
        if _j['safety_met'] and _j['break_low_nm'] < s.STOP_SAFETY * _j['demand_nm'] - 1e-9:
            _bad2.append('%s %s weak' % (_key, _j['joint']))
    _pp = s.plan_at(_sp2, {}, {})
    for _lab, _st in _pp['stops'].items():
        _a2 = math.degrees(_st['joint_stop_arc'])
        _jc = 2.0 * _st['joint_stop_r_in'] * math.sin(math.radians(_a2) / 2.0)
        _lc = 2.0 * _st['stop_r_in'] * math.sin(math.radians(_st['stop_half']))
        _jw = _jk[_pp['names'][_lab]]
        if min(_jc, _lc) < 3.0 or not (_jw['lower'] - 1e-9 <= _st['window'][0]
                                       and _st['window'][1] <= _jw['upper'] + 1e-9) or (
                _st['joint_stop_r_in'] > g.MODULE_R - s.STOP_FOOT_MM + 1e-9
                or _st['stop_r_in'] > g.ROTOR_PAD_R - s.STOP_FOOT_MM + 1e-9):
            _bad2.append('%s %s chords %.3f %.3f' % (_key, _lab, _jc, _lc))
ok('EXO-916 2: on UR5e, WidowX and Panda every chosen travel keeps the stops-only bound at its '
   'target (%s), every joint said to be strong breaks at twice its demand or more, every stop '
   'window lies inside the URDF limits and both blocks\' root chords are 3 mm or more (the '
   'checker\'s rule 5) with the roots on their parts (UR10e A5 put them at r 29.1)'
   % ', '.join(_seen2), not _bad2, '; '.join(_bad2[:3]))
_spl = dict(_sp2, stop_lanes=dict((k_, 38.0) for k_ in _sp2['stop_lanes']))
_pl = s.plan_at(_spl, {}, {})
_lab1 = [L_['a'] for L_ in _pl['links'] if L_['route'] is not None][0]
_jsl = [b_ for body in RG.bodies(_pl) for b_ in body if b_.name == _lab1 + '.jointstop']
_F1 = RG._frame_mm(_pl, _lab1)
_rmax = max(math.hypot(*RG._mtv(_F1[0], RG._sub(p_, _F1[1]))[:2]) for b_ in _jsl
            for p_ in b_.pts)
_zmin = min(RG._mtv(_F1[0], RG._sub(p_, _F1[1]))[2] for b_ in _jsl for p_ in b_.pts)
ok('EXO-916 2: a lug in the r 38 lane is in the planner\'s bodies with its buttress (to r %.1f, '
   'down to z %.1f: 45 deg under the overhang) and its pad ear, so its contacts are seen over '
   'the whole range' % (_rmax, _zmin), abs(_rmax - 38.0) < 1e-6 and abs(
       _zmin - (g.JOINT_STOP_Z[0] - 11.0)) < 1e-6 and any(
       b_.name == _lab1 + '.stop' and max(math.hypot(*RG._mtv(_F1[0], RG._sub(p_, _F1[1]))[:2])
                                    for p_ in b_.pts) > 37.9 for body in RG.bodies(_pl)
       for b_ in body))
_sp1 = s.spec_from_entry(s.corpus_entry('kuka_iiwa14', _cp1), _cp1)
try:
    _p1 = s.plan_at(_sp1, {}, {})
    _e1 = None
except Exception as e_:
    _p1, _e1 = None, '%s: %s' % (type(e_).__name__, e_)
ok('EXO-672 cap: an arm with capped and narrowed stops is sized end to end by plan_at '
   '(iiwa 14, joints of 340 and 350 deg)', _p1 is not None and _p1['stops']
   and all('joint_stop_arc' in v for v in _p1['stops'].values()), _e1)

# ---- EXO-672 (fast): the robot's own self-collision (robot meshes as data) ----
import robotself                                          # noqa: E402
_spy = s.spec_from_entry(s.corpus_entry('yam', _cp1), _cp1)
_py = s.plan_at(_spy, {}, {})
if robotself.libraries() is None:
    ok('EXO-916 1: the robot self-collision filter needs pinocchio and coal (EXO-885 pins); '
       'without them it is OFF and says so', robotself.model_for(_py) is None
       and not robotself.status_of(_py)['on'] and 'cannot be imported'
       in robotself.status_of(_py)['why'])
else:
    _rm = robotself.model_for(_py)
    _q661 = [math.radians(v) for v in (0.0, 0.0, 0.0, -65.0, 0.0, 0.0)]
    _shr = RG.robot_self_share(_py, n=200)
    ok('EXO-672 robot: YAM\'s meshes (checker/common/robot_models/yam, read as data) make a '
       'robot model; the folded pose (0, 0, 0, -65, 0, 0) is the robot hitting itself, and '
       '%.3f of the drawn configurations are redrawn as such' % (_shr or 0.0),
       _rm is not None and _rm.collides(_q661) and not _rm.collides([0.0] * 6)
       and _shr is not None and 0.0 < _shr < 0.3)
    # EXO-916 1 (Codex EXO-913): every vendored folder gives a model with every arm link mapped
    # (links.json or the URDF's mesh names), and the colliding share on EXO-885's draws (seed
    # 885, uniform in the URDF box, one turn at most) is coal's on the same meshes there
    _want = {'franka_panda': 0.0295, 'wx250s': 0.063, 'ur5e': 0.3625, 'so101': 0.12,
             'vx300s': 0.0465, 'kuka_iiwa14': 0.002, 'xarm7': 0.0715, 'kinova_gen3': 0.0065,
             'franka_fr3': 0.0295, 'piper': 0.0175, 'kinova_jaco2': 0.0165,
             'flexiv_rizon4': 0.024, 'ur10e': 0.2005, 'ur3e': 0.2905, 'xarm6': 0.085,
             'kuka_iiwa7': 0.0015, 'unitree_z1': 0.0425, 'yam': 0.072}
    _bad = []
    import random as _random                              # noqa: E402
    for _key, _share in sorted(_want.items()):
        _e = s.corpus_entry(_key, _cp1)
        _labs = ['A%d' % (i_ + 1) for i_ in range(len(_e['arm_joints']))]
        _pk = {'urdf': os.path.join(REPO, _e['urdf']), 'key': _key, 'order': _labs,
               'names': dict(zip(_labs, _e['arm_joints']))}
        _m = robotself.model_for(_pk)
        _jj, _bc = g.parse_urdf(_pk['urdf'])
        _rnd = _random.Random(885)
        _hit = 0
        for _i in range(2000):
            _qq = []
            for _jn in _e['arm_joints']:
                _j = _jj[_jn]
                _qq.append(_rnd.uniform(-math.pi, math.pi) if _j['lower'] is None else
                           _rnd.uniform(_j['lower'], min(_j['upper'], _j['lower'] + 2 * math.pi)))
            _hit += 1 if (_m is not None and _m.collides(_qq)) else 0
        _st = robotself.status_of(_pk)
        # partial only where the folder leaves the gripper out (its README): the Interbotix
        # gripper link, the Jaco2 hand, YAM's gripper, and files of the hands
        if _m is None or abs(_hit / 2000.0 - _share) > 1e-9 or any(
                not any(w_ in ln_ for w_ in ('gripper', 'link_6')) for ln_ in _st['missing']):
            _bad.append('%s %s %.4f' % (_key, _st.get('why'), _hit / 2000.0))
    ok('EXO-916 1: all 18 vendored robot models load (links.json or the URDF mesh names, fixed '
       'links folded, the maker\'s disabled pairs), and on 2,000 of EXO-885\'s draws each '
       'arm\'s colliding share is coal\'s there (the old hulls found files for 6 of 18)',
       not _bad, '; '.join(_bad[:3]))
    _pk = {'urdf': os.path.join(REPO, s.corpus_entry('koch_v11', _cp1)['urdf']), 'key':
           'koch_v11', 'order': ['A1'], 'names': {'A1': s.corpus_entry('koch_v11',
                                                                      _cp1)['arm_joints'][0]}}
    ok('EXO-916 1: an arm without a vendored model (Koch v1.1) has the filter OFF, said in its '
       'status', robotself.model_for(_pk) is None and not robotself.status_of(_pk)['on']
       and 'no vendored robot model' in robotself.status_of(_pk)['why'])

# ---- EXO-916 1 (fast): Codex EXO-913's defects, each its reproduction ----
_REPRO = r'''
import sys, json
sys.path.insert(0, %r)
import rangegate as rg
labels = ["A%%d" %% (i + 1) for i in range(6)]
joints = [dict(label=s_, origin=(k * 100., 0., 0.), axis=(0., 0., 1.), lower=None, upper=None)
          for k, s_ in enumerate(labels)]
plan = dict(order=labels, slides={}, links=[], end_link=None, joints=joints)
hits = [("A1.pad", "A2.stator"), ("A3.pad", "A4.stator"), ("A5.pad", "A6.stator")]
rg.coverage_targets = lambda *a, **k: [[0.] * 6]
rg.contacts = lambda *a, **k: list(hits)
_, st = rg.coverage(plan, n=1, Bs=[[], []], branches=False)
print(json.dumps(rg.repair_modules(plan, dict(home=[], tool=[], stats=st))))
'''
import subprocess as _sp                                   # noqa: E402
_outs = set()
for _seed in ('1', '2', '3'):
    _env = dict(os.environ, PYTHONHASHSEED=_seed)
    _p = _sp.run([sys.executable, '-c', _REPRO % os.path.join(REPO, 'fusion_scripts', 'BuildArm')],
                 stdout=_sp.PIPE, stderr=_sp.PIPE, universal_newlines=True, env=_env)
    _outs.add(_p.stdout.strip() or _p.stderr[-300:])
ok('EXO-916 1: three tied contact pairs name the same modules under PYTHONHASHSEED 1, 2, 3 '
   '(Codex repair_repro.py: three seeds gave three lists)', len(_outs) == 1, str(sorted(_outs)))
_lab6 = ['A%d' % (i_ + 1) for i_ in range(6)]
_pl6 = dict(order=_lab6, slides={}, end_link=None,
            links=[dict(name='link_A34', a='A3', b='A4', route=None)],
            joints=[dict(label=l_, origin=(k_ * 100., 0., 0.), axis=(0., 0., 1.), lower=None,
                         upper=None) for k_, l_ in enumerate(_lab6)])
ok('EXO-916 1: a refused interior link names both its ends for the repair, home clear '
   '(Codex: zero moves were tried)', RG.repair_modules(_pl6, dict(home=[], tool=[],
                                                                   stats={}))[:2] == ['A3', 'A4'])
_ei = dict(s.corpus_entry('kuka_iiwa14', _cp1))
_ei['flange_bolt_circle_mm'] = _ei['flange_thread'] = None
_si = s.spec_from_entry(_ei, _cp1)
ok('EXO-916 1: a corpus flange without its bolt circle and thread is not drilled at an '
   'invented 50 mm and M6 (Codex round4_cases.py), and the spec says what is missing',
   'end_mount_flange' not in _si and 'flange_bolt_circle_mm' in _si['end_mount_flange_why'],
   _si.get('end_mount_flange_why', '')[:90])
ok('EXO-916 1: an ISO size the table does not hold, or a thread without an insert bore, is no '
   'pattern (no 6 mm pin or bore invented)', s.flange_pattern('ISO 9409-1-45-4-M5') is None
   and s.flange_pattern('ISO 9409-1-50-4-M7') is None
   and s.flange_pattern('ISO 9409-1-50-4-M6')['pin_r'] == 3.0)
_Ef = {'name': 'end_A7', 'a': 'A7', 'refused': None, 'flange_refused': 'no channel'}
ok('EXO-916 1: an end link whose corpus flange was refused is not a planned end link (rank, '
   'early stop, status)', not s.end_link_planned(_Ef) and s.end_link_planned(
       dict(_Ef, flange_refused=None)) and s.plan_status(
       {'links': [], 'end_link': _Ef, 'joints': [], 'stops': {}})[1] == [
       'end_A7 (its flange pattern)'])

# ---- EXO-672 (fast): the flange from the corpus (EXO-822, EXO-842) ----
ok('EXO-672 flange: four holes sit at +-45 and +-135 deg from the pin, seven every 45 deg with '
   'the pin in the eighth place', [a_ % 360 for a_ in s.flange_hole_angles(4, 0.0)]
   == [45.0, 135.0, 225.0, 315.0]
   and [a_ % 360 for a_ in s.flange_hole_angles(7, 0.0)] == [45.0 * k for k in range(1, 8)])
_pat4 = {'pcd': 50.0, 'n': 4, 'thread': 'M6', 'hole_r': s.INSERT_BORE_R[6], 'pin_r': 3.0,
         'text': 'test'}
_miss4 = []
for _ph in range(-180, 180, 5):
    try:
        s._corpus_mount_layout(_pat4, float(_ph), (0.0, 0.0))
    except ValueError:
        _miss4.append(_ph)
ok('EXO-672 flange: a 4-hole flange with its pin FIXED (rule 2) gets channels to every rotor '
   'screw at every clocking of the pin (full turn, 5 deg steps)', not _miss4, str(_miss4))
_rec = json.load(open(os.path.join(HERE, 'test_gen_focus.json')))['search']
for _key, _n in (('franka_panda', 4), ('ur5e', 4), ('kuka_iiwa14', 7), ('yam', 0)):
    _a = _rec[_key]['answer']
    import BuildArmGen as _BG
    _sp = dict(_BG.YAM_SPEC) if _key == 'yam' else s.spec_from_entry(s.corpus_entry(_key, _cp1),
                                                                      _cp1)
    _sp['stop_windows'] = dict((k_, tuple(v_)) for k_, v_ in _a['stop_windows'].items())
    _pl = s.plan_at(_sp, _a['combo'], _a['slides'])
    _E = _pl['end_link']
    _fl = _sp.get('end_mount_flange')
    _jj, _bc = g.parse_urdf(_sp['urdf'])
    _Rt, _tt = s.link_world_frame(_sp['mount_link'], _jj, _bc)
    _RA, _tA = _pl['frames'][_E['a']]
    if _fl and _E['holes']:
        _want = [_tt[i] * 1000.0 + _fl['bolt_circle_mm'] / 2.0
                 * sum(_Rt[i][k_] * _fl['pin_direction'][k_] for k_ in range(3)) for i in range(3)]
        (_px, _py, _pr), _o = _E['pin']
        _got = [(_tA[i] + _pl['shift'][i]) * 1000.0 + _RA[i][0] * _px + _RA[i][1] * _py
                + _RA[i][2] * _E['mount_z'][1] for i in range(3)]
        _err = math.sqrt(sum((a_ - b_) ** 2 for a_, b_ in zip(_want, _got)))
        _ring = min(r_['ring'] for r_ in _E['rings'])
        ok('EXO-672 flange: %s, the pin hole (6 mm) %.1e mm from flange origin + 25 mm x the '
           'corpus pin direction, %d holes, rings >= %.3f mm, the face free at q = 0'
           % (_key, _err, len(_E['holes']), _ring),
           _err < 1e-6 and abs(2 * _pr - 6.0) < 1e-12 and len(_E['holes']) == _n
           and _ring >= g.HOLE_FLAT_RING and not RG.face_blocked(_pl) and not _E['refused'])
    elif _fl:
        ok('EXO-916 4: %s\'s %d-hole flange is drilled (gen-v4 left it blank)' % (_key, _n),
           len(_E['holes']) == _n and _E['pin'] is not None and not _E['flange_refused'])
    else:
        ok('EXO-672 flange: %s has no corpus flange: nothing drilled' % _key,
           not _E['holes'] and _E['pin'] is None and not _E['refused'])

# ---- EXO-916 4 (fast): the end link as the robot's real tool interface ----
def _end_first(key, spec=None):
    """The end link of `key` at the first sign combination that plans it, the last module at
    its slide bound (the face at end_h_min)."""
    import itertools
    sp = spec or s.spec_from_entry(s.corpus_entry(key, _cp1), _cp1)
    jj, bc = g.parse_urdf(sp['urdf'])
    o = g.joint_world_pose(sp['origin_at'], jj, bc)[0]
    _f0, _l0, tb = s.seed_frames(sp, jj, bc, o)
    free = sorted(k for k, v in tb.items() if v['solved'])
    E = None
    for bits in itertools.product((1, -1), repeat=len(free)):
        cb = dict(zip(free, bits))
        sl = dict(s.end_slide_max(sp, jj, bc, s.axis_signs_of(sp, cb, tb)) or {})
        fr = s.seed_frames(sp, jj, bc, o, signs=cb, slides=sl)[0]
        sg = s._signs_of(sp, jj, bc, fr)
        E = s.end_link(sp, jj, bc, o, fr, sg, s.joint_stops(sp, jj, s.spec_links(sp), sg))
        if not E['refused']:
            break
    return sp, E


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


_ti_ok = []
for _key, _n in (('kuka_iiwa14', 7), ('franka_panda', 4), ('ur5e', 4)):
    _spk, _Ek = _end_first(_key)
    _ti = s.corpus_entry(_key, _cp1).get('tool_interface') or {}
    _bo = _Ek.get('bore') or {}
    _rot = [(g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a_)),
             g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a_))) for a_ in g.ROTOR_HOLE_ANGLES]
    _good = (_Ek['mount_kind'] == 'bore' and not _Ek['refused'] and not _Ek['flange_refused']
             and len(_Ek['holes']) == _n and _Ek['pin'] is not None
             and all(r_['ring'] >= r_.get('need', 2.0) - 1e-9 for r_ in _Ek['rings'])
             and all(i_['insert_depth'] + s.INSERT_FLOOR_MM <= _Ek['tip_local'][2] + 1e-9
                     for i_ in _Ek['hole_inserts'])
             and abs(2.0 * _bo.get('r', 0.0) - _ti['register']['diameter_mm']) < 1e-9
             and all(_dist(p_, (_bo['x'], _bo['y'])) + s.DRIVER_R <= _bo['r'] + 1e-9
                     for p_ in _rot)
             and 2.0 * _Ek['pad_r'] >= _ti['face_diameter_mm'] - 1e-9
             and all(any(s._point_in_poly((x_, y_), pc_) for pc_ in _Ek['mount_pieces'])
                     for x_, y_, _r in _Ek['holes'] + [_Ek['pin'][0]])
             and not any(RG.intersect(
                 RG.Cyl('h', (x_, y_, g.rotor_head_seat_z()), (0.0, 0.0, 1.0), 0.0,
                        3.0 + 1.0, RG.HEAD_R), RG.IDENT,
                 RG.Hull('m', [(px, py, z_) for (px, py) in pc
                               for z_ in (g.ROTOR_PAD_T, _Ek['mount_z'][1])]), RG.IDENT)
                 for x_, y_ in _rot for pc in _Ek['mount_pieces']))
    _ti_ok.append('%s %s' % (_key, 'ok' if _good else 'BAD'))
ok('EXO-916 4: iiwa 14 (7 x M6), Panda and UR5e (4 x M6) are drilled from the corpus '
   'tool_interface on one printed piece whose register is a bore down to the pad (Codex '
   'EXO-914\'s recess-as-access): every insert %.1f deep under the face with its %.1f mm wall, '
   'the pin, the recess at the maker\'s diameter, the face at least the maker\'s, a straight '
   'driver reaching all four rotor screws down the bore and no piece of the mount on a rotor '
   'head (%s)' % (s.INSERTS[6][1], s.INSERTS[6][2], ', '.join(_ti_ok)),
   all(t_.endswith(' ok') for t_ in _ti_ok))
_old_style = s.MOUNT_STYLE
try:
    s.MOUNT_STYLE = 'cup'
    _spc, _Ec = _end_first('kuka_iiwa14', s.spec_from_entry(s.corpus_entry('kuka_iiwa14', _cp1),
                                                            _cp1))
finally:
    s.MOUNT_STYLE = _old_style
_cup = _Ec.get('cup') or {}
_feat = [(h[0], h[1], h[2] + 3.3) for h in _Ec['holes']] + (
    [(_Ec['pin'][0][0], _Ec['pin'][0][1], _Ec['pin'][0][2] + 2.0)] if _Ec['pin'] else [])
_clear = [_dist((c_['x'], c_['y']), (fx, fy)) - c_['cbore_r'] - fr
          for c_ in _cup.get('screws', []) for fx, fy, fr in _feat]
_clear += [_dist((c_['x'], c_['y']), (p_['x'], p_['y'])) - max(
    c_['cbore_r'], s.INSERTS[3][0] / 2.0 + s.INSERTS[3][2]) - p_['r']
    for c_ in _cup.get('screws', []) for p_ in _cup.get('head_pockets', [])]
ok('EXO-916 4: with MOUNT_STYLE cup (the owner\'s first ask) iiwa 14 gets the two-piece mount: '
   'the pad, then a printed cup on its own four M3 into pad inserts, clocked by a dowel, '
   'pocketed over the rotor heads, face %.1f mm up (end_h_min %.1f; clearances %.2f mm at '
   'least)' % (_Ec['tip_local'][2], _spc['end_h_min'], min(_clear or [-1.0])),
   _Ec['mount_kind'] == 'cup' and not _Ec['refused'] and len(_Ec['holes']) == 7
   and min(_clear) >= -1e-9 and _spc['end_h_min'] >= g.ROTOR_PAD_T + 13.7 + s.CUP_FLOOR_MM
   - 1e-9 and all(c_['seat_z'] + s.M3_HEAD_H <= _Ec['tip_local'][2] - s.CUP_HEAD_CLEAR + 1e-9
                  for c_ in _cup['screws']), _Ec.get('refused'))
_spw, _Ew = _end_first('wx250s')
_spv, _Ev = _end_first('vx300s')
_jjw, _bcw = g.parse_urdf(_spw['urdf'])
_Rg, _tg = s.link_world_frame('wx250s/gripper_link', _jjw, _bcw)
ok('EXO-916 4: the Interbotix faces stand at the tool interface\'s face (gripper_link, 43 mm '
   'behind ee_arm_link), not at the flange link; WidowX\'s low-confidence horn holes and boss '
   'are not built and said; ViperX\'s 8 x M2 (medium) are, on a cup over the rotor screws',
   max(abs(_Ew['face_frame']['t'][i] - 1000.0 * _tg[i]) for i in range(3)) < 1e-6
   and not _Ew['holes'] and any('confidence low' in n_ for n_ in _Ew['tool_notes'])
   and _Ev['mount_kind'] == 'cup' and len(_Ev['holes']) == 8 and not _Ev['refused'],
   '%s %s' % (_Ew['tool_notes'][:1], _Ev.get('refused')))
_tix = {'kind': 'maker_flange', 'frame': {'link': 'flange', 'normal': [1.0, 0.0, 0.0],
                                          'x_axis': [0.0, 1.0, 0.0], 'origin_mm': [0, 0, 0]},
        'holes': [{'x': 20.0, 'y': 0.0, 'thread': 'M7', 'depth_mm': 8.0}],
        'confidence': {'frame': 'high', 'holes': 'high'}, 'register': None, 'pin': None}
_ix = s.interface_spec({'tool_interface': _tix})
ok('EXO-916 4: a corpus hole whose thread has no insert here is not drilled, and said '
   '(nothing invented)', _ix is not None and not _ix['holes'] and 'M7' in _ix['notes'][0])
_dm = s.plan_data(s.plan_at(s.spec_from_entry(s.corpus_entry('ur5e', _cp1), _cp1), {}, {}))
_mo = (_dm.get('end_link') or {}).get('mount') or {}
ok('EXO-916 4: plan_data writes the mount\'s kind, bore, register, insert depths and walls, '
   'face frame and notes (the fields the checker must read)',
   _mo.get('kind') in ('bore', 'channels', 'cup') and 'register' in _mo and 'bore' in _mo
   and all('depth' in h_ and 'wall' in h_ for h_ in _mo.get('holes') or [])
   and 'face_frame' in _mo and 'tool_notes' in _mo)

# ---- EXO-916 5 (fast): coverage reachable from home, more than one shape per link ----
_rec5 = json.load(open(os.path.join(HERE, 'test_gen_focus.json')))['search']


def _recorded(key):
    sp_ = s.spec_from_entry(s.corpus_entry(key, _cp1), _cp1)
    a_ = _rec5[key]['answer']
    sp_['stop_windows'] = dict((k_, tuple(v_)) for k_, v_ in a_['stop_windows'].items())
    return sp_, s.plan_at(sp_, a_['combo'], a_['slides'])


_sp5, _p5 = _recorded('ur5e')
_tr = RG.home_travel(_p5)
_win = dict((j_['label'], RG._device_range(j_, _p5)) for j_ in _p5['joints'])
ok('EXO-916 5: every joint\'s travel from home lies inside its stops and holds its reference '
   'angle (UR5e at its gen-v4 answer: the shoulder lift cut at +8 deg, as UR10e\'s: %s)'
   % ', '.join(
       '%s %.0f..%.0f' % (k_, math.degrees(v_[0]), math.degrees(v_[1]))
       for k_, v_ in sorted(_tr.items())),
   all(_win[k_][0] - 1e-9 <= v_[0] <= v_[1] <= _win[k_][1] + 1e-9 for k_, v_ in _tr.items())
   and all(v_[0] <= RG.reference_pose(_p5)[k_] <= v_[1] for k_, v_ in _tr.items()))
# the travel stops where two bodies first meet: just past each cut end, a contact
_bad5 = []
_Bs5 = RG.bodies(_p5)
for _k, _j in enumerate(_p5['joints']):
    _lo, _hi = _tr[_j['label']]
    _pairs = [(_k, _k + 1)]
    for _end, _sg in ((_hi, 1.0), (_lo, -1.0)):
        _lim = _win[_j['label']][1 if _sg > 0 else 0]
        if abs(_end - _lim) < 1e-6:
            continue
        _past = _end + _sg * math.radians(RG.REACH_REFINE_DEG * 1.01)
        if not RG.contacts(_Bs5, RG.motions(_p5, {_j['label']: _past}), _pairs):
            _bad5.append('%s %.2f' % (_j['label'], math.degrees(_end)))
ok('EXO-916 5: where a travel from home is cut short of its stop, the two bodies the joint joins '
   'meet just past it (the checker\'s R_j)',
   not _bad5, str(_bad5[:3]))
_cv_end, _st_end = None, None
_old = RG.REACH_FROM_HOME
try:
    RG.REACH_FROM_HOME = False
    _cv_end, _st_end = RG.coverage(_p5, n=60)
finally:
    RG.REACH_FROM_HOME = _old
_cv_home, _st_home = RG.coverage(_p5, n=60)
_cut2 = [p_ for p_, c_ in _st_home['touching'] if 'link_A23.ribbon' in p_]
ok('EXO-916 5: on that answer the targets the shoulder\'s cut travel excludes are lost to the '
   'pair that cuts it (what the repair is told: %s), and the travel cut is the robot-side '
   'reach rule 4 measures (A2 %.0f..%.0f deg)' % (_cut2[:1], math.degrees(_tr['A2'][0]),
                                                 math.degrees(_tr['A2'][1])),
   bool(_cut2) and _tr['A2'][1] < math.radians(20.0))
_spP, _pP = _recorded('franka_panda')
_nv = [(L_['name'], L_['route'].get('variants')) for L_ in _pP['links']
       if L_['route'] is not None]
_many = [n_ for n_, v_ in _nv if (v_ or 1) > 1]
_ok5 = False
if _many:
    _aP = _rec5['franka_panda']['answer']
    _pPv = s.plan_at(dict(_spP, route_variants={_many[0]: 1}), _aP['combo'], _aP['slides'])
    _L0 = [L_ for L_ in _pP['links'] if L_['name'] == _many[0]][0]['route']
    _L1 = [L_ for L_ in _pPv['links'] if L_['name'] == _many[0]][0]['route']
    _ok5 = (_L1 is not None and _L1['variant'] == 1 and _pPv['route_variants'] == {
        _many[0]: 1} and (_L1['landing'], _L1['level_order']) != (_L0['landing'],
                                                                   _L0['level_order']))
ok('EXO-916 5: a link with more than one feasible placement can take another, and the plan '
   'carries the choice (Panda\'s gen-v4 answer, %s of %s)' % (_many[:1], _nv), _ok5)

# ---- EXO-916 6 (fast): the planner's kinematics on pinocchio, behind parity ----
try:
    import numpy as _np
    import pinocchio as _pin
except ImportError:
    _pin = None
if _pin is None:
    ok('EXO-916 6: without pinocchio the planner\'s own product of exponentials is used',
       RG._pin_chain([{'origin': (0, 0, 0), 'axis': (0, 0, 1), 'label': 'A1'}], (1, 0, 0))
       is None)
else:
    import random as _rnd6
    _par = []
    for _key in ('ur5e', 'franka_panda', 'kuka_iiwa14', 'kinova_gen3'):
        _sp6 = s.spec_from_entry(s.corpus_entry(_key, _cp1), _cp1)
        _jj6, _bc6 = g.parse_urdf(_sp6['urdf'])
        _o6 = g.joint_world_pose(_sp6['origin_at'], _jj6, _bc6)[0]
        _rows6 = s._joint_rows(_sp6, _jj6, _bc6, _o6)
        _Rm6, _tm6 = s.link_world_frame(_sp6['mount_link'], _jj6, _bc6)
        _pf6 = tuple((_tm6[i] - _o6[i]) * 1000.0 for i in range(3))
        _um = _pin.buildModelFromUrdf(_sp6['urdf'])
        _ud = _um.createData()
        _fu = _um.getFrameId(_sp6['mount_link'])
        _r6 = _rnd6.Random(916)
        _w = [0.0, 0.0]
        for _i in range(128):
            _q = [_r6.uniform(-math.pi, math.pi) if r_['lower'] is None else
                  _r6.uniform(r_['lower'], r_['upper']) for r_ in _rows6]
            _A, _B = RG._fk_own(_rows6, _q, _pf6), RG._fk(_rows6, _q, _pf6)
            _w[0] = max(_w[0], max(abs(_A[1][k_] - _B[1][k_]) for k_ in range(3)))
            _x = _pin.neutral(_um)
            for r_, v_ in zip(_rows6, _q):
                _jm = _um.joints[_um.getJointId(r_['name'])]
                if _jm.nq == 1:
                    _x[_jm.idx_q] = v_
                else:
                    _x[_jm.idx_q:_jm.idx_q + 2] = [math.cos(v_), math.sin(v_)]
            _pin.framesForwardKinematics(_um, _ud, _x)
            _pu = _ud.oMf[_fu].translation * 1000.0 - _np.array(_o6) * 1000.0
            _w[1] = max(_w[1], float(_np.max(_np.abs(_pu - _np.array(_B[1])))))
        _par.append((_key, _w))
    ok('EXO-916 6: the planner\'s flange by pinocchio equals its own product of exponentials and '
       'pinocchio\'s model of the URDF itself on 128 poses of UR5e, Panda, iiwa 14 and Gen3 '
       '(worst %.1e and %.1e mm)' % (max(w_[0] for _k, w_ in _par), max(w_[1] for _k, w_ in _par)),
       all(w_[0] < 1e-9 and w_[1] < 1e-9 for _k, w_ in _par), str(_par))

# ---- EXO-672 (fast): ranking, inverse kinematics branches, window placement ----
def _q(home=0, cov=1.0, tool=False, covt=None):
    return {'home': [('a', 'b')] * home, 'tool': ['x'] if tool else [], 'cov_device': cov,
            'cov_tool': cov if covt is None else covt, 'stats': {}, 'n': 200}


ok('EXO-672 1: a plan with a device contact at the reference pose never ranks before one '
   'without, whatever its coverage', RG.quality_key(_q(0, 0.40)) < RG.quality_key(_q(1, 1.0))
   and RG.better(_q(0, 0.40), _q(1, 1.0)) and not RG.better(_q(1, 1.0), _q(0, 0.40)))
ok('EXO-672 1: then the device coverage (rule 4\'s), then the tool box free at rest, then the '
   'coverage with the tool', RG.better(_q(0, 0.95), _q(0, 0.94, tool=False))
   and RG.better(_q(0, 0.94, tool=False), _q(0, 0.94, tool=True))
   and not RG.better(_q(0, 0.93, tool=False), _q(0, 0.94, tool=True))
   and RG.better(_q(0, 0.94, covt=0.90), _q(0, 0.94, covt=0.80)))
cp_ = os.path.join(REPO, 'arms', 'corpus.json')


def _pseudo(key):
    sp_ = s.spec_from_entry(s.corpus_entry(key, cp_), cp_)
    jj_, bc_ = g.parse_urdf(sp_['urdf'])
    o_, _a = g.joint_world_pose(sp_['origin_at'], jj_, bc_)
    rows_ = s._joint_rows(sp_, jj_, bc_, o_)
    _R, t_ = s.link_world_frame(sp_['mount_link'], jj_, bc_)
    return sp_, jj_, bc_, o_, {'joints': rows_, 'shift': o_,
                               'end_link': {'end_mount': {'t': [v * 1000.0 for v in t_]}}}


sp_u, jj_u, bc_u, o_u, ps_u = _pseudo('ur5e')
RG._IK_CACHE.clear()
book_ = RG._ik_book(ps_u)
bad_, nsol_ = [], []
for i_, qv_ in enumerate(RG.coverage_targets(ps_u, 20)):
    Rt_, pt_, _w, _o = RG._fk(ps_u['joints'], qv_, book_['pf'])
    sols_ = RG.ik_alternatives(ps_u, i_, qv_)
    nsol_.append(len(sols_))
    for sv_ in sols_:
        R_, p_, _w, _o = RG._fk(ps_u['joints'], sv_, book_['pf'])
        if (RG._norm(RG._sub(p_, pt_)) > RG.IK_TOL_MM + 1e-6
                or RG._rot_err(Rt_, R_)[1] > math.radians(RG.IK_TOL_DEG) + 1e-9):
            bad_.append(i_)
ok('EXO-672 3: every inverse kinematics branch found holds the target flange pose (UR5e, 20 '
   'configurations, %d solutions, up to %d for one)' % (sum(nsol_), max(nsol_)),
   not bad_ and max(nsol_) >= 6, str(bad_[:3]))
win_u = dict((r['label'], RG._device_range(r)) for r in ps_u['joints'])
k_same = RG.kinematic_coverage(ps_u, win_u, n=100, branches=False)
k_br = RG.kinematic_coverage(ps_u, win_u, n=100)
ok('EXO-672 3: the stops alone hold UR5e at %.2f by the same joints, %.2f with the other '
   'branches' % (k_same, k_br), k_same < k_br and k_br >= 0.95)
sp_w, jj_w, bc_w, o_w, ps_w = _pseudo('wx250s')
spw2, wrec_ = s.place_windows(sp_w, jj_w, bc_w, o_w)
ok('EXO-672 2: WidowX\'s three capped joints get windows placed where the stop-only bound is '
   'highest (%.3f symmetric -> %.3f)' % (wrec_['stop_only_symmetric'],
                                          wrec_['stop_only_placed']),
   wrec_['stop_only_placed'] >= wrec_['stop_only_symmetric'] and len(wrec_['joints']) == 3)
_t = math.pi
try:
    s.window_in_limits((math.radians(-120.0), math.radians(210.0)), -_t, _t, 'elbow_joint')
    _raised = False
except ValueError as e_:
    _raised = 'on no turn' in str(e_)
ok('EXO-672 2: gen-v3\'s UR5e elbow window -120 .. +210 deg against its +-180 limits is refused '
   '(rule 3); a window a turn off a 720 deg joint is moved onto the turn inside its limits',
   _raised and all(abs(a_ - b_) < 1e-12 for a_, b_ in zip(
       s.window_in_limits((math.radians(200.0), math.radians(530.0)), -2 * _t, 2 * _t),
       (math.radians(-160.0), math.radians(170.0)))))
# the invariant on every capped focus arm: each placed window, and each stop's window, lies
# inside the URDF limits (rule 3)
outside_ = []
for key_ in ('wx250s', 'vx300s', 'ur5e', 'franka_panda', 'kuka_iiwa14'):
    spk, jjk, bck, ok_o, _ps = (sp_w, jj_w, bc_w, o_w, ps_w) if key_ == 'wx250s' \
        else _pseudo(key_)
    spk2, _rec = (spw2, wrec_) if key_ == 'wx250s' else s.place_windows(spk, jjk, bck, ok_o)
    names_ = dict((j['label'], j['name']) for j in s.spec_joints(spk2))
    sgn_ = dict((j['label'], 1) for j in s.spec_joints(spk2))
    stops_ = s.joint_stops(spk2, jjk, s.spec_links(spk2), sgn_)
    for lab_, st_ in stops_.items():
        jd_ = jjk[names_[lab_]]
        lo_w, hi_w = st_['window']
        if not (jd_['lower'] - 1e-9 <= lo_w and hi_w <= jd_['upper'] + 1e-9):
            outside_.append('%s %s %.1f..%.1f' % (key_, lab_, math.degrees(lo_w),
                                                   math.degrees(hi_w)))
ok('EXO-672 2: on WidowX, ViperX, UR5e, Panda and iiwa 14 every stop window lies inside its '
   'joint\'s URDF limits (rule 3; the invariant gen-v3 broke on the UR5e elbow)', not outside_,
   '; '.join(outside_[:3]))

# ---- EXO-966 1: links that do not refuse ----
# WidowX, the face at the wrist rotate horn (EXO-917): A6 sits at most 16 mm behind it, so its
# landing plate stands over A5's rotor pad once A5 is slid clear; the EXO-151 collar alone would
# stand on A5's rotor screw head there, and is left off
sp_x = s.spec_from_entry(s.corpus_entry('wx250s', cp_), cp_)
cx_ = {'A1': 1, 'A2': -1, 'A3': 1, 'A5': 1}
slx_ = {'A1': 0.0, 'A2': 0.0, 'A3': 0.0, 'A4': 0.0, 'A5': -38.0, 'A6': -16.0}
s.COLLAR_YIELDS = False
s._ROUTE_MEMO.clear()
px0_ = s.plan_at(sp_x, cx_, slx_)
s.COLLAR_YIELDS = True
s._ROUTE_MEMO.clear()
px_ = s.plan_at(sp_x, cx_, slx_)
L0_ = [L for L in px0_['links'] if L['name'] == 'link_A56'][0]
L1_ = [L for L in px_['links'] if L['name'] == 'link_A56'][0]
ok('EXO-966 1: WidowX link_A56 (A5 slid 38 mm, A6 16 mm behind the servo-horn face) is drawn '
   'without its collar, which alone stood on a rotor screw head (%s)'
   % (L1_['route'] or {}).get('collar_why'),
   L1_['route'] is not None and L1_['route'].get('collar_r') == 0.0
   and L0_['route'] is None and 'screw' in (L0_['refused'] or ''), (L0_['refused'] or '')[:120])
# Jaco2, a 60 deg wrist with A6 at the face: link_A45 and link_A56 cross in one plane with the
# rule's shapes; another shape of link_A45, at its own spin of A5, clears it
sp_j = s.spec_from_entry(s.corpus_entry('kinova_jaco2', cp_), cp_)
cj_ = {'A1': -1, 'A3': -1}
slj_ = {'A1': 33.7783203125, 'A2': 0.0, 'A3': 24.5, 'A4': -4.48828125, 'A5': 200.0, 'A6': -16.0}
pj_ = s.plan_at(sp_j, cj_, slj_)
Lj_ = [L for L in pj_['links'] if L['name'] == 'link_A45'][0]
nvj_ = (Lj_['route'] or {}).get('variants', 1)
best_ = None
for vk_ in range(1, nvj_):
    pv_ = s.plan_at(dict(sp_j, route_variants={'link_A45': vk_}), cj_, slj_)
    Lv_ = [L for L in pv_['links'] if L['name'] == 'link_A45'][0]
    if Lv_['route'] is None:
        continue
    hv_ = RG.rest_contacts(pv_)[0]
    if best_ is None or len(hv_) < len(best_[1]):
        best_ = (vk_, hv_, Lv_['route']['candidate'])
h0j_ = RG.rest_contacts(pj_)[0]
ok('EXO-966 1: Jaco2 link_A45 (axes 60 deg apart) offers %d shapes; with the rule\'s it meets '
   'link_A56 at the reference pose (%d contacts), with variant %s (%s) %s'
   % (nvj_, len(h0j_), best_ and best_[0], best_ and best_[2],
      'nothing' if best_ and not best_[1] else best_ and best_[1]),
   nvj_ >= 3 and len(h0j_) > 0 and best_ is not None and not best_[1]
   and best_[2] != Lj_['route']['candidate'])

# ---- EXO-966 2: insert walls and rings on the mount; a boss never over a hole ----
def _end_at_face(key):
    sp_ = s.spec_from_entry(s.corpus_entry(key, cp_), cp_)
    jj_, bc_ = g.parse_urdf(sp_['urdf'])
    o_ = g.joint_world_pose(sp_['origin_at'], jj_, bc_)[0]
    _f, _l, tb_ = s.seed_frames(sp_, jj_, bc_, o_)
    cb_ = dict((k_, 1) for k_, v_ in tb_.items() if v_['solved'])
    sl_ = dict(s.end_slide_max(sp_, jj_, bc_, s.axis_signs_of(sp_, cb_, tb_)) or {})
    fr_ = s.seed_frames(sp_, jj_, bc_, o_, signs=cb_, slides=sl_)[0]
    sg_ = s._signs_of(sp_, jj_, bc_, fr_)
    return s.end_link(sp_, jj_, bc_, o_, fr_, sg_, s.joint_stops(sp_, jj_, s.spec_links(sp_), sg_))


E_s = _end_at_face('sawyer')
_ins = (E_s.get('cup') or {}).get('pad_inserts') or []
_w = max(s.INSERTS[3][2], g.HOLE_FLAT_RING)
ok('EXO-966 2: Sawyer\'s cup (ISO 9409-1-40) keeps every pad insert its wall and 2 mm ring to the '
   'pad\'s centre hole and rim (the cup grown to R %.2f)' % E_s['pad_r'],
   E_s['mount_kind'] == 'cup' and _ins and all(
       math.hypot(i_['x'], i_['y']) - i_['bore_r'] - _w >= g.TOP_CENTRE_R - 1e-9
       and math.hypot(i_['x'], i_['y']) + i_['bore_r'] + _w <= E_s['pad_r'] + 1e-9 for i_ in _ins))
E_z = _end_at_face('unitree_z1')
_reg = E_z.get('register') or {}
ok('EXO-966 2: Z1\'s 56 mm boss stands proud of its face and is scalloped round each of its %d M3 '
   'insert bores it would cover' % len(_reg.get('scallops') or []),
   _reg.get('stands') == 'proud of the face' and len(_reg.get('scallops') or []) == len(E_z['holes'])
   and all(math.hypot(h_[0] - sc_['x'], h_[1] - sc_['y']) < 1e-9 for h_, sc_ in
           zip(E_z['holes'], _reg['scallops'])))

# ---- EXO-966: the robot self-collision requests ask coal with contacts on ----
import robotself as RS_      # noqa: E402
_libs = RS_.libraries()
if _libs is None:
    print('skip EXO-966 contacts: pinocchio, coal or numpy not importable here')
else:
    _pin, _coal, _np = _libs
    _m = _pin.Model()
    _gm = _pin.GeometryModel()
    for _i in range(2):
        _gm.addGeometryObject(_pin.GeometryObject('cube%d' % _i, 0, 0, _pin.SE3.Identity(),
                                                  _coal.Box(0.0004, 0.0004, 0.0004)))
    _gm.addCollisionPair(_pin.CollisionPair(0, 1))
    _gd = RS_.contacts_on(_pin.GeometryData(_gm))
    ok('EXO-966: the robot filter\'s collision requests ask with contacts on, and two '
       'coincident 0.4 mm cubes (a full overlap) collide',
       all(r_.enable_contact for r_ in _gd.collisionRequests)
       and bool(_pin.computeCollisions(_m, _m.createData(), _gm, _gd, _pin.neutral(_m), True)))

if not FAST:
    # ---- EXO-672 1: Panda, the gen-v3 regression ----
    sp_p = s.spec_from_entry(s.corpus_entry('franka_panda', cp_), cp_)
    v3 = s.plan_at(sp_p, {'A1': 1, 'A2': 1, 'A4': 1, 'A6': 1, 'A7': 1},
                   {'A1': -38.0, 'A2': 0.0, 'A3': -3.1875, 'A4': 0.0, 'A5': -38.0, 'A6': 0.0,
                    'A7': 91.0})
    h3, t3 = RG.rest_contacts(v3)
    ok('EXO-672 1: gen-v3\'s Panda answer keeps its end link (the tool box refuses nothing) '
       'and its contacts at the reference pose are SEEN (%d device, tool meets %s)'
       % (len(h3), t3[:2]), not v3['end_link']['refused'] and len(h3) > 0)
    t0 = time.time()
    c0 = time.process_time()
    pp = s.plan_arm(sp_p, budget_s=PANDA_BUDGET, gate=False)
    Ep = pp['end_link']
    ok('EXO-672 1: Panda planned at %.0f units: complete, nothing touching at the reference '
       'pose, the mount face free at q = 0, the end link planned with joint7\'s stop and the mount on panda_link8 (%.0f s '
       'CPU; device coverage %.3f)' % (PANDA_BUDGET, time.process_time() - c0,
                                        pp['coverage']['share_device']),
       pp['status'] == 'complete' and not pp['home_contacts'] and not pp['face_blocked']
       and Ep is not None
       and not Ep['refused'] and Ep['stop'] is not None and Ep['mount_link'] == 'panda_link8'
       and Ep['mount_ring'], '%s %s %s' % (pp['status'], pp['refused'], pp['home_contacts']))

print()
if fails:
    print('FAILED (%d): %s' % (len(fails), fails))
    sys.exit(1)
print('all checks passed')
