"""For each joint k: sweep q_k alone over the device interval at 1 deg and test ONLY the two
rigid bodies that joint k separates directly (body k and body k+1). Their relative pose
depends on q_k alone, so a blocked band between the reference angle and a free angle makes
that free angle unreachable whatever the other joints do. Reports the share of each joint's
swept range that the scorer counts as free but that lies behind such a band."""
import sys, json, math
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
arms = sys.argv[1:]
for arm in arms:
    e, d = fp.load(arm)
    urdf = S.Urdf(fp.REPO + '/' + e['urdf'])
    d.setdefault('arm_joints', list(e['arm_joints']))
    model = S.Model(d, urdf, e)
    r3 = S.rule3(d, model, urdf)
    iv = S.intervals(model, urdf, d['arm_joints'], r3)
    ref = [math.radians(v[2]) for v in iv]
    prod_free = 1.0; prod_conn = 1.0
    rows = []
    for k in range(model.n):
        a, b, r0, turn = iv[k]
        if turn:
            qs = [x for x in S.grid(-180.0, 180.0, 1.0) if x < 180.0 - 1e-9]
        else:
            qs = S.grid(a, b, 1.0)
        hit = []
        for qd in qs:
            q = list(ref); q[k] = math.radians(qd)
            Ts = model.body_T(q)
            hit.append(bool(model.pair_hits(k, k + 1, Ts, first_only=True)))
        n = len(qs)
        free = [not h for h in hit]
        # connected free set containing the reference
        i0 = min(range(n), key=lambda i: abs(qs[i] - r0))
        conn = [False] * n
        if free[i0]:
            i = i0
            while 0 <= i < n and free[i]:
                conn[i] = True; i += 1
                if turn and i == n: i = 0
                if conn[i % n] if turn else False: break
            i = i0 - 1
            while (i >= 0 or turn) and free[i % n] and not conn[i % n]:
                conn[i % n] = True; i -= 1
        f, c = sum(free) / float(n), sum(conn) / float(n)
        prod_free *= f; prod_conn *= c
        if f - c > 1e-9 or not free[i0]:
            bands = []
            s = None
            for i in range(n):
                if hit[i] and s is None: s = qs[i]
                if not hit[i] and s is not None: bands.append((round(s), round(qs[i - 1]))); s = None
            if s is not None: bands.append((round(s), round(qs[-1])))
            rows.append('%s: free %.3f, reachable from ref %.3f, ref %.1f %s, adjacent-body bands %s' % (
                d['arm_joints'][k], f, c, r0, 'BLOCKED AT REF' if not free[i0] else '', bands))
    print('%-18s adjacent-body free product %.3f, connected-to-reference product %.3f%s' % (
        arm, prod_free, prod_conn, ''.join('\n      ' + r for r in rows)))
    sys.stdout.flush()
