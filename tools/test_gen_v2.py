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
ring, pieces = s.end_mount_outline()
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

print()
if fails:
    print('FAILED (%d): %s' % (len(fails), fails))
    sys.exit(1)
print('all checks passed')
