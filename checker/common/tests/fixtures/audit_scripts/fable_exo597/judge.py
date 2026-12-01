"""EXO-597 scratch: one planned arm judged against the owner's five criteria (EXO-528), with
my own code. Input: the planner's plain data (plan_v2.py output) and the corpus entry.

    python3 -I -B judge.py <export root> <plan json> <N samples> <out json> [tool]

Rule 1  every link and the end link planned.
Rule 2  module axes on the URDF axes (own FK); every limited joint has a stop carrier whose
        lower contact is the encoder zero reference; the mount face holds the flange frame.
Rule 3  no stop lets a joint pass a URDF limit: contact angles from the planned stop blocks
        against the module's joint stop, per joint, the last one through the end link.
Rule 4  C_pose: share of robot flange poses (joint vectors uniform in the URDF box) reached
        by a device joint vector inside its stops with nothing touching but the stops (the
        same vector, a full-turn equivalent, or another branch found by damped least squares
        at 1 mm / 0.5 deg). C_conf beside it. Pass mark 0.95.
Rule 5  web 3.0 on both plate faces and rings 2.0 (own measurement), bends at most 135 deg,
        no link material over a rotor pad screw head.
`tool` adds a 80 x 80 x 120 mm box on the mount face (a gripper stand-in) to rule 4.
"""
import json
import math
import os
import random
import sys
import time

sys.path.insert(0, '/tmp/exo597_review/scratch')
import lin                          # noqa: E402
from lin import add, sub, mul, dot, cross, norm, unit, mv, tr, col   # noqa: E402
import geom                         # noqa: E402
import v2arm                        # noqa: E402

root, plan_p, N, outp = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
TOOL = len(sys.argv) > 5 and sys.argv[5] == 'tool'
JS_LO, JS_HI = 160.50225, 175.50225
OPEN_X, OPEN_Y = (-10.1, 10.1), (-9.6, 24.6)
data = json.load(open(plan_p))
key = data['key']
corpus = json.load(open(os.path.join(root, 'arms', 'corpus.json')))
entry = [a for a in corpus['arms'] if a['key'] == key][0]
urdf_p = os.path.join(root, entry['urdf'])
TB = (40.0, 40.0, 120.0) if not os.environ.get("EXO_TOOL") else tuple(float(v) for v in os.environ["EXO_TOOL"].split(","))
arm = v2arm.Arm(data, urdf_p, tool_box=TB if TOOL else None)
U = arm.urdf
if os.environ.get('EXO_NOCOLL'):
    arm.collisions = lambda q, **kw: []       # stop-only variant: what the stops alone cost
out = {'key': key, 'rules': {}}
print('=== %s (%s), %d joints; plan: budget %s s, cpu %.0f s' % (key, entry.get('name'), arm.nj, data['review']['budget_s'], data['review']['cpu_s']))

# ---------------- rule 1 ----------------
ref = [L['name'] for L in data['links'] if L['status'] != 'planned']
E = data.get('end_link')
r1 = not ref and E is not None and E['status'] == 'planned'
print('RULE 1 %s: %d of %d links planned%s; end link %s' % ('PASS' if r1 else 'FAIL', len(data['links']) - len(ref), len(data['links']), '' if not ref else ' (refused: %s)' % ', '.join(ref), 'none' if E is None else E['status']))
for L in data['links']:
    if L['status'] != 'planned':
        print('        %s: %s' % (L['name'], (L.get('reason') or '')[:260]))
if E is not None and E['status'] != 'planned':
    print('        end link: %s' % (E.get('reason') or '')[:260])
out['rules']['1'] = {'pass': r1, 'refused': ref, 'end_link': None if E is None else E['status']}

# ---------------- rule 2 ----------------
worst_ax, worst_off = 0.0, 0.0
for m, n in zip(data['modules'], arm.names):
    _Tb, ax, o, _T = U.fk(n)
    z = col(tuple(tuple(r) for r in m['R']), 2)
    a = lin.ang(z, mul(ax, m['axis_sign']))
    d = sub(tuple(m['t']), mul(o, 1000.0))
    perp = norm(sub(d, mul(z, dot(d, z))))
    worst_ax, worst_off = max(worst_ax, a), max(worst_off, perp)
no_stop = [m['label'] for m, n in zip(data['modules'], arm.names)
           if U.joints[n]['lower'] is not None and not m.get('stop_carrier')]


def link_frame(link):
    """World frame of a URDF link at q = 0 (own FK through fixed and moving joints)."""
    chain, lk = [], link
    byc = dict((j['child'], j) for j in U.joints.values())
    while lk in byc:
        chain.append(byc[lk])
        lk = byc[lk]['parent']
    T = lin.TID
    for j in reversed(chain):
        T = lin.tmul(T, (lin.rpy(*j['rpy']), mul(j['xyz'], 1000.0)))
    return T


mount_link = data['review'].get('mount_link')
em = data.get('end_mount')
mount_txt, mount_ok = 'no end mount', False
if em is not None and E is not None and E['status'] == 'planned':
    Tm = link_frame(mount_link)
    t_em = tuple(em['t'])
    scale = 1000.0 if max(abs(v) for v in t_em) < 5.0 else 1.0     # metres or mm
    t_em = mul(t_em, scale)
    dpos = norm(sub(t_em, Tm[1]))
    Rem = tuple(tuple(r) for r in em['R'])
    drot = math.degrees(math.acos(max(-1.0, min(1.0, (sum(lin.mm(tr(Rem), Tm[0])[i][i] for i in range(3)) - 1.0) / 2.0))))
    # the physical face: plane z = mount z1 in the last module's frame
    Fa = (tuple(tuple(r) for r in E['frame_a']['R']), tuple(E['frame_a']['t']))
    q = mv(tr(Fa[0]), sub(Tm[1], Fa[1]))
    z1 = E['mount']['z'][1]
    face_gap = q[2] - z1
    lateral = math.hypot(q[0], q[1])
    rmax = max(math.hypot(p[0], p[1]) for p in E['mount']['outline_xy'])
    # angle between the flange frame's axes and the face normal (the last module's z)
    zdots = [abs(dot(col(Tm[0], i), col(Fa[0], 2))) for i in range(3)]
    mount_ok = dpos < 1e-3 and drot < 1e-3 and abs(face_gap) < 1e-3 and lateral <= rmax + 1e-6
    mount_txt = ('mount link %s: recorded frame %.2e mm / %.2e deg off own FK; flange origin %.3f mm off the '
                 'mount face plane, %.1f mm off the last axis (mount r %.1f); rotor face %.1f mm under the '
                 'flange origin; flange axes . face normal %s'
                 % (mount_link, dpos, drot, face_gap, lateral, rmax, q[2], ['%.3f' % v for v in zdots]))
r2 = worst_ax < 1e-9 and worst_off < 1e-6 and not no_stop and mount_ok
print('RULE 2 %s: axes %.1e rad, origins %.1e mm off the URDF axis lines; limited joints without a stop carrier: %s; %s'
      % ('PASS' if r2 else 'FAIL', worst_ax, worst_off, no_stop or 'none', mount_txt))
out['rules']['2'] = {'pass': r2, 'axis_rad': worst_ax, 'off_mm': worst_off, 'no_stop': no_stop, 'mount': mount_txt}

# ---------------- rule 3 ----------------
blocks = {}
for L in data['links']:
    if L['status'] == 'planned' and L.get('stop_block'):
        blocks[L['a']] = L['stop_block']
if E is not None and E['status'] == 'planned' and E.get('stop_block'):
    blocks[E['a']] = E['stop_block']
dev_limits, rows3, r3 = [], [], True
for m, n in zip(data['modules'], arm.names):
    j = U.joints[n]
    if j['lower'] is None:
        dev_limits.append((-math.pi, math.pi))
        rows3.append('%s no URDF limit (continuous)' % m['label'])
        continue
    sb = blocks.get(m['label'])
    if sb is None:
        dev_limits.append((j['lower'], j['upper']))
        rows3.append('%s NO STOP (URDF %.1f..%.1f)' % (m['label'], math.degrees(j['lower']), math.degrees(j['upper'])))
        r3 = False
        continue
    c, h, s = sb['centre_deg'], sb['half_deg'], m['axis_sign']
    plus = (JS_LO - (c + h)) % 360.0
    minus = ((c - h) - JS_HI) % 360.0
    plus = 0.0 if plus > 360.0 - 1e-6 else plus
    minus = 0.0 if minus > 360.0 - 1e-6 else minus
    # the free arc is 360 - joint stop - block. The block's lower contact is `minus` back from
    # the drawn pose, modulo a full turn: a range that excludes 0 needs the other wrap, so both
    # are formed and the one nearer the URDF range is the physical one (the block is one solid).
    free_arc = 360.0 - (JS_HI - JS_LO) - 2.0 * h
    cands = []
    for mm_ in (minus, minus - 360.0):
        pp_ = free_arc - mm_
        cands.append((-mm_, pp_) if s > 0 else (-pp_, mm_))
    _ulo, _uhi = math.degrees(j['lower']), math.degrees(j['upper'])
    lo, hi = min(cands, key=lambda c_: abs(c_[0] - _ulo) + abs(c_[1] - _uhi))
    ulo, uhi = math.degrees(j['lower']), math.degrees(j['upper'])
    over = max(ulo - lo, hi - uhi)
    if over > 1e-6:
        r3 = False
    dev_limits.append((math.radians(lo), math.radians(hi)))
    eng_r = min(sb['r_out'], 27.0) - max(sb['r_in'], 21.05)
    eng_z = min(sb['z'][1], -0.4) - max(sb['z'][0], -4.0)
    rows3.append('%s stop %.3f..%.3f vs URDF %.3f..%.3f (overtravel %+.1e deg%s; engages %.2f mm radially, %.1f axially)'
                 % (m['label'], lo, hi, ulo, uhi, over, '' if (uhi - ulo) - (hi - lo) < 1e-3 else ', CAPPED: %.1f deg of the range given up' % ((uhi - ulo) - (hi - lo)), eng_r, eng_z))
print('RULE 3 %s (no stop past a URDF limit):' % ('PASS' if r3 else 'FAIL'))
for r in rows3:
    print('        ' + r)
out['rules']['3'] = {'pass': r3, 'rows': rows3}

# ---------------- rule 5 (cheap, before the sampling) ----------------
webs, rings, bends, heads = [], [], [], []
for L in data['links']:
    if L['status'] != 'planned':
        continue
    P = L['plate']
    Rt = tuple(tuple(r) for r in P['R'])
    o = tuple(P['origin'])
    mb = arm.mod[L['b']]
    Rb, tb = tuple(tuple(r) for r in mb['R']), tuple(mb['t'])
    poly = [tuple(p) for p in P['outline_xy']]
    zP, zB = col(Rt, 2), col(Rb, 2)
    edge = []
    n = 120
    for i in range(n + 1):
        f = i / float(n)
        edge += [(OPEN_X[0] + (OPEN_X[1] - OPEN_X[0]) * f, OPEN_Y[0]), (OPEN_X[0] + (OPEN_X[1] - OPEN_X[0]) * f, OPEN_Y[1]),
                 (OPEN_X[0], OPEN_Y[0] + (OPEN_Y[1] - OPEN_Y[0]) * f), (OPEN_X[1], OPEN_Y[0] + (OPEN_Y[1] - OPEN_Y[0]) * f)]
    web = ring = None
    for zeta in P['z']:
        for (x, y) in edge:
            p0 = add(tb, mv(Rb, (x, y, 0.0)))
            k = (zeta - dot(sub(p0, o), zP)) / dot(zB, zP)
            qq = mv(tr(Rt), sub(add(p0, mul(zB, k)), o))
            d = geom.poly_dist((qq[0], qq[1]), poly) if geom.point_in_poly((qq[0], qq[1]), poly) else -1.0
            web = d if web is None or d < web else web
        for a in (0.0, 180.0, 270.0):
            hx, hy = 19.25 * math.cos(math.radians(a)), 19.25 * math.sin(math.radians(a))
            p0 = add(tb, mv(Rb, (hx, hy, 0.0)))
            k = (zeta - dot(sub(p0, o), zP)) / dot(zB, zP)
            qq = mv(tr(Rt), sub(add(p0, mul(zB, k)), o))
            d = geom.poly_dist((qq[0], qq[1]), poly) - 1.6
            dx = max(OPEN_X[0] - hx, 0.0, hx - OPEN_X[1])
            dy = max(OPEN_Y[0] - hy, 0.0, hy - OPEN_Y[1])
            d = min(d, math.hypot(dx, dy) - 1.6)
            ring = d if ring is None or d < ring else ring
    webs.append((L['name'], web))
    rings.append((L['name'], ring))
    for sg in L['centre_line']:
        if sg['type'] == 'arc':
            c = tuple(sg['c'])
            r0, r1, rm = sub(tuple(sg['p0']), c), sub(tuple(sg['p1']), c), sub(tuple(sg['pm']), c)
            ax = cross(r0, rm)
            if norm(ax) < 1e-12:
                ax = cross(r0, r1)
            ax = unit(ax)
            bends.append((L['name'], math.degrees(math.atan2(dot(cross(r0, r1), ax), dot(r0, r1)) % (2 * math.pi)), sg['r']))
# material over a rotor pad screw head: own proxies of every link / plate / mount of the SAME body
for k in range(1, arm.nj + 1):
    lab = arm.order[k - 1]
    F = arm.frame(lab)
    for a in (0.0, 90.0, 180.0, 270.0):
        hx, hy = 11.0 * math.cos(math.radians(a)), 11.0 * math.sin(math.radians(a))
        col_ = geom.cylinder('col', lin.tmul(F, (lin.I3, (hx, hy, 0.0))), 2.75, 8.05, 8.0 + 21.0, n=10)
        for p in arm.bodies[k]:
            part = p.name.split('.', 1)[1] if '.' in p.name else p.name
            if part.startswith('ribbon') or part.startswith('plate') or p.name == 'end.mount':
                if norm(sub(p.c, col_.c)) <= p.r + col_.r and geom.sat(col_, p, enough=0.1) <= -0.05:
                    heads.append((lab, a, p.name))
wmin = min([w for _n, w in webs] or [99.0])
rmin = min([r for _n, r in rings] or [99.0])
bmax = max([b for _n, b, _r in bends] or [0.0])
r5 = wmin >= 3.0 - 1e-6 and rmin >= 2.0 - 1e-6 and bmax <= 135.0 + 1e-6 and not heads
print('RULE 5 %s: smallest web %.4f mm (need 3.0), smallest ring %.3f (need 2.0), largest bend %.1f deg (cap 135), material in a 21 mm column over a rotor pad screw: %s'
      % ('PASS' if r5 else 'FAIL', wmin, rmin, bmax, sorted(set(heads))[:6] or 'none'))
out['rules']['5'] = {'pass': r5, 'web_min': wmin, 'ring_min': rmin, 'bend_max': bmax, 'heads': sorted(set(heads))}

# ---------------- rule 4 ----------------
rnd = random.Random(597)
S = 100.0


def rot_err(Rt, R):
    Em = lin.mm(Rt, tr(R))
    c = max(-1.0, min(1.0, (Em[0][0] + Em[1][1] + Em[2][2] - 1.0) / 2.0))
    ang = math.acos(c)
    v = (Em[2][1] - Em[1][2], Em[0][2] - Em[2][0], Em[1][0] - Em[0][1])
    n = norm(v)
    if n < 1e-12:
        return (0.0, 0.0, 0.0), ang
    return (v[0] / n * ang, v[1] / n * ang, v[2] / n * ang), ang


def solve(A, b):
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-14:
            return None
        M[c], M[p] = M[p], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            if f:
                for k in range(c, n + 1):
                    M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (M[i][n] - sum(M[i][k] * x[k] for k in range(i + 1, n))) / M[i][i]
    return x


def ik(target, q0, iters=50):
    q = list(q0)
    lam = 1.0
    n = arm.nj
    for _ in range(iters):
        axes, T = arm.joint_axes(q)
        dp = sub(target[1], T[1])
        rv, ang = rot_err(target[0], T[0])
        if norm(dp) < 1.0 and ang < math.radians(0.5):
            return q
        e = [dp[0], dp[1], dp[2], rv[0] * S, rv[1] * S, rv[2] * S]
        J = [[0.0] * n for _ in range(6)]
        for k, (a, o) in enumerate(axes):
            jv = cross(a, sub(T[1], o))
            for r in range(3):
                J[r][k] = jv[r]
                J[3 + r][k] = a[r] * S
        A = [[sum(J[r][i] * J[r][j] for r in range(6)) + (lam if i == j else 0.0) for j in range(n)] for i in range(n)]
        g_ = [sum(J[r][i] * e[r] for r in range(6)) for i in range(n)]
        dq = solve(A, g_)
        if dq is None:
            return None
        for i in range(n):
            lo, hi = dev_limits[i]
            q[i] = min(hi, max(lo, q[i] + max(-0.5, min(0.5, dq[i]))))
        lam = max(1e-3, lam * 0.6)
    return None


def inside(q):
    return all(dev_limits[i][0] - 1e-9 <= q[i] <= dev_limits[i][1] + 1e-9 for i in range(arm.nj))


t0 = time.time()
home = arm.collisions([min(hi, max(lo, 0.0)) for lo, hi in dev_limits])
rob = [(lo, hi) if lo is not None else (-math.pi, math.pi) for lo, hi in arm.robot_limits]
n_free = n_cov = n_out = n_wrap = n_alt = 0
first = {}
lost_rows = []
for it in range(N):
    q = [rnd.uniform(lo, hi) for lo, hi in rob]
    _axes, T = arm.joint_axes(q)
    ok_in = inside(q)
    hit = None
    if ok_in:
        h = arm.collisions(q, first=True)
        hit = h[0] if h else None
        if not h:
            n_free += 1
            n_cov += 1
            continue
    else:
        n_out += 1
        # the same pose a full turn away
        q2 = list(q)
        for i in range(arm.nj):
            lo, hi = dev_limits[i]
            if not (lo <= q2[i] <= hi):
                for w in (-2 * math.pi, 2 * math.pi):
                    if lo <= q2[i] + w <= hi:
                        q2[i] += w
                        break
        if inside(q2) and not arm.collisions(q2, first=True):
            n_cov += 1
            n_wrap += 1
            continue
    got = False
    # seeds: the vector itself with half turns on one or two joints (the usual branch flips),
    # wrapped into the stops, then random ones
    seeds = []
    base = list(q)
    for i in range(arm.nj):
        for w in (math.pi, -math.pi):
            v = list(base)
            v[i] += w
            seeds.append(v)
    for i in range(arm.nj):
        v = list(base)
        v[i] = -v[i]
        seeds.append(v)
    for v in seeds:
        for i in range(arm.nj):
            lo, hi = dev_limits[i]
            while v[i] > hi and v[i] - 2 * math.pi >= lo:
                v[i] -= 2 * math.pi
            while v[i] < lo and v[i] + 2 * math.pi <= hi:
                v[i] += 2 * math.pi
            v[i] = min(hi, max(lo, v[i]))
    seeds += [[rnd.uniform(lo, hi) for lo, hi in dev_limits] for _ in range(int(os.environ.get('EXO_SEEDS', '12')))]
    for q0 in seeds:
        q3 = ik(T, q0)
        if q3 is None or not inside(q3):
            continue
        if not arm.collisions(q3, first=True):
            got = True
            break
    if got:
        n_cov += 1
        n_alt += 1
    else:
        kk = 'outside the stops' if hit is None else '%s x %s' % (hit[0].split('[')[0], hit[1].split('[')[0])
        first[kk] = first.get(kk, 0) + 1
        lost_rows.append([round(math.degrees(v)) for v in q])
cconf, cpose = n_free / float(N), n_cov / float(N)
ci = 2.0 * math.sqrt(max(cpose * (1 - cpose), 1e-9) / N)
r4 = cpose >= 0.95 and not home
print('RULE 4 %s: C_pose %.3f +- %.3f (need 0.95); C_conf %.3f; planner\'s own number %s; %d samples in %.0f s; contact at the reference pose: %s'
      % ('PASS' if r4 else 'FAIL', cpose, ci, cconf, (data.get('coverage') or {}).get('share'), N, time.time() - t0, [(a, b) for a, b, s in home][:3] or 'none'))
print('        outside the device stops %d (%d back by a full turn), rescued by another branch %d, lost %d' % (n_out, n_wrap, n_alt, N - n_cov))
for k, v in sorted(first.items(), key=lambda kv: -kv[1])[:8]:
    print('        lost %4d  %s' % (v, k))
out['rules']['4'] = {'pass': r4, 'c_pose': cpose, 'ci': ci, 'c_conf': cconf, 'planner': (data.get('coverage') or {}).get('share'),
                     'home': [(a, b) for a, b, s in home], 'lost_by': first, 'n': N, 'tool': TOOL}
print('VERDICT %s: rules passed %s' % (key, [k for k in '12345' if out['rules'][k]['pass']]))
json.dump(out, open(outp, 'w'), indent=1)
