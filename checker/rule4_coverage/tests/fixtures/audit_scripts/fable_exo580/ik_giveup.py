"""For robot samples the scorer counted as NOT covered collision-free: search harder (own
kinematics and own inverse kinematics, many seeds, inside the stops and inside the URDF limits)
and test every shape found with the scorer's OWN collision test and with the independent one.
usage: ik_giveup.py arm rows.json max_samples n_seeds"""
import sys, json, math, random, time
sys.path.insert(0, '/tmp/exo580/work')
import own
REPO = '/Users/esteban/repos/exo'
arm, rows_path, MAXS, NSEED = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
corpus = json.load(open(REPO + '/arms/corpus.json'))
e = [a for a in corpus['arms'] if a['key'] == arm][0]
dump = json.load(open('/tmp/exo580/dumps/%s.plan.json' % arm))
rob = own.Robot(REPO + '/' + e['urdf'], e['arm_joints'], e['tip_link'])
dev = own.Device(dump, rob)
col = own.Collider(dump, h=2.5)
sys.path.insert(0, '/tmp/exo580/head')
import score_arm as S
urdf = S.Urdf(REPO + '/' + e['urdf'])
dump.setdefault('arm_joints', list(e['arm_joints']))
model = S.Model(dump, urdf, e)
r3 = S.rule3(dump, model, urdf)
ws = S.Workspace(model, urdf, e, r3)
n = dev.n
# D and inside the URDF limits (a joint with no stop keeps its URDF interval here)
box = []
for s, (lo, hi) in zip(dev.stops, rob.limits):
    if s is None:
        box.append((lo, hi) if lo is not None and hi - lo < 360.0 else None)
    else:
        a, b = s
        if lo is not None and hi - lo < 360.0:
            a, b = max(a, lo), min(b, hi)
        box.append((a, b))
print('search box', [None if b is None else (round(b[0], 1), round(b[1], 1)) for b in box])
rows = json.load(open(rows_path))['rows']
unc = [r for r in rows if not r['cf']]
print('%d rows, %d not covered collision-free by the scorer (%.3f covered)' % (len(rows), len(unc), 1 - len(unc) / float(len(rows))))
rnd = random.Random(580)
t0 = time.time()
rescued_scorer = rescued_both = 0
tried = 0
for r in unc[:MAXS]:
    q = r['q']
    T, _ = rob.fk(q)
    tried += 1
    ok_s = ok_b = False
    nsol = 0
    seeds = [own.clamp_box(q, box)] + [[rnd.uniform(-180, 180) if b is None else rnd.uniform(b[0], b[1]) for b in box] for _ in range(NSEED)]
    for s0 in seeds:
        qq, pe, re_ = own.ik(dev, T, s0, iters=50, box=box, tol_mm=0.3, tol_rad=math.radians(0.15))
        if pe <= 1.0 and re_ <= 0.5:
            nsol += 1
            # the scorer's own pose test and collision test on this shape
            _Ts, Td = ws.device_fk(qq)
            Tr, _ax = ws.robot_fk(q)
            pe_s = S.norm(S.sub(Tr[1], Td[1])); re_s = math.degrees(S.norm(S.rot_log(S.mm(Tr[0], S.mt(Td[0])))))
            if pe_s <= S.C_POSE_TOL_MM and re_s <= S.C_POSE_TOL_DEG and ws.to_box(qq) is not None and not ws.collides(qq):
                ok_s = True
                if col.hit(dev.body_T(qq)) is None:
                    ok_b = True
                    break
    rescued_scorer += ok_s; rescued_both += ok_b
    if tried % 20 == 0:
        print('  %d tried: %d have a free shape by the scorer\'s own test, %d by both tests (%.0f s)' % (tried, rescued_scorer, rescued_both, time.time() - t0)); sys.stdout.flush()
N = float(len(rows))
cov_sc = 1 - len(unc) / N
frac = rescued_scorer / float(tried)
print('%s: of %d samples the scorer called not covered, %d (%.0f %%) have a device shape inside the stops and the URDF limits, at the same tip pose within 1 mm / 0.5 deg, free of collisions by the scorer\'s own test (%d also by the independent test).' % (arm, tried, rescued_scorer, 100 * frac, rescued_both))
print('scorer C_pose_cf on these rows %.3f; with the rescued share applied to all its misses: about %.3f' % (cov_sc, cov_sc + (1 - cov_sc) * frac))
