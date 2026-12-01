"""EXO-597 scratch: what the module's stops ALONE cost in pose coverage, per corpus arm, with no
plan and no collisions: the 330 deg cap (a joint whose URDF range is wider is capped about its
midpoint, as armgen.capped_joint does). Robot flange poses from joint vectors uniform in the
URDF box; a pose is covered if the same vector, a full-turn equivalent, or another inverse
kinematics branch (damped least squares, flip seeds then random ones, 1 mm / 0.5 deg) lies
inside the capped ranges. An upper bound on rule 4 for this module.

    python3 -I -B stoponly.py <export root> <N> [keys...]
"""
import json
import math
import os
import random
import sys
import time

sys.path.insert(0, '/tmp/exo597_review/scratch')
import lin                          # noqa: E402
from lin import sub, cross, dot, norm, unit, mv, tr, mul   # noqa: E402

root, N = sys.argv[1], int(sys.argv[2])
keys = sys.argv[3:]
corpus = json.load(open(os.path.join(root, 'arms', 'corpus.json')))
CAP = math.radians(330.0)
S = 100.0


def chain_of(U, names, tip):
    ch, prev = [], None
    for n in names:
        full = U.chain_to(n)
        seg = full if prev is None else full[full.index(prev) + 1:]
        T = lin.TID
        for nm in seg:
            j = U.joints[nm]
            T = lin.tmul(T, (lin.rpy(*j['rpy']), mul(j['xyz'], 1000.0)))
        ch.append((T, unit(U.joints[n]['axis'])))
        prev = n
    return ch


def axes_T(ch, q):
    T = lin.TID
    out = []
    for k, (Tf, ax) in enumerate(ch):
        Tb = lin.tmul(T, Tf)
        out.append((mv(Tb[0], ax), Tb[1]))
        T = (lin.mm(Tb[0], lin.rot_axis(ax, q[k])), Tb[1])
    return out, T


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


def ik(ch, dev, target, q0, iters=50):
    q = list(q0)
    lam = 1.0
    n = len(ch)
    for _ in range(iters):
        axes, T = axes_T(ch, q)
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
            lo, hi = dev[i]
            q[i] = min(hi, max(lo, q[i] + max(-0.5, min(0.5, dq[i]))))
        lam = max(1e-3, lam * 0.6)
    return None


for a in sorted([x for x in corpus['arms'] if x.get('headline')], key=lambda x: x.get('popularity_rank') or 99):
    if keys and a['key'] not in keys:
        continue
    U = lin.Urdf(os.path.join(root, a['urdf']))
    names = a['arm_joints']
    ch = chain_of(U, names, a.get('tip_link'))
    rob, dev, capped = [], [], []
    for i, n in enumerate(names):
        lo, hi = U.joints[n]['lower'], U.joints[n]['upper']
        if lo is None:
            rob.append((-math.pi, math.pi))
            dev.append((-4 * math.pi, 4 * math.pi))
            continue
        rob.append((lo, hi))
        if hi - lo > CAP + math.radians(0.003):
            mid = 0.5 * (lo + hi)
            dev.append((mid - CAP / 2, mid + CAP / 2))
            capped.append('%d (%.0f)' % (i + 1, math.degrees(hi - lo)))
        else:
            dev.append((lo, hi))
    rnd = random.Random(597)
    t0 = time.time()
    cov = same = wrap = alt = 0

    def inside(q):
        return all(dev[i][0] - 1e-9 <= q[i] <= dev[i][1] + 1e-9 for i in range(len(q)))
    n_s = N if capped else 1
    for _ in range(n_s):
        q = [rnd.uniform(lo, hi) for lo, hi in rob]
        if inside(q):
            cov += 1
            same += 1
            continue
        q2 = list(q)
        for i in range(len(q)):
            lo, hi = dev[i]
            if not (lo <= q2[i] <= hi):
                for w in (-2 * math.pi, 2 * math.pi):
                    if lo <= q2[i] + w <= hi:
                        q2[i] += w
                        break
        if inside(q2):
            cov += 1
            wrap += 1
            continue
        _ax, T = axes_T(ch, q)
        seeds = []
        for i in range(len(q)):
            for w in (math.pi, -math.pi):
                v = list(q)
                v[i] += w
                seeds.append(v)
            v = list(q)
            v[i] = -v[i]
            seeds.append(v)
        for v in seeds:
            for i in range(len(v)):
                lo, hi = dev[i]
                while v[i] > hi and v[i] - 2 * math.pi >= lo:
                    v[i] -= 2 * math.pi
                while v[i] < lo and v[i] + 2 * math.pi <= hi:
                    v[i] += 2 * math.pi
                v[i] = min(hi, max(lo, v[i]))
        seeds += [[rnd.uniform(max(lo, -math.pi), min(hi, math.pi)) for lo, hi in dev] for _ in range(14)]
        for q0 in seeds:
            q3 = ik(ch, dev, T, q0)
            if q3 is not None and inside(q3):
                cov += 1
                alt += 1
                break
    c = cov / float(n_s)
    print('%2s %-14s %d joints, capped %s: stop-only C_pose %.3f%s (same %d, full turn %d, other branch %d of %d) %.0f s'
          % (a.get('popularity_rank'), a['key'], len(names), ', '.join(capped) or 'none', c,
             '' if not capped else ' +- %.3f' % (2 * math.sqrt(max(c * (1 - c), 1e-9) / n_s)), same, wrap, alt, n_s, time.time() - t0))
    sys.stdout.flush()
