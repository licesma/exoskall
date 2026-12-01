"""Koch v1.1: own kinematics and own collision test against the scorer's, same configurations."""
import sys, json, math, random, time
sys.path.insert(0, '/tmp/exo580/work')
import own
REPO = '/Users/esteban/repos/exo'
arm = sys.argv[1] if len(sys.argv) > 1 else 'koch_v11'
M = int(sys.argv[2]) if len(sys.argv) > 2 else 300
corpus = json.load(open(REPO + '/arms/corpus.json'))
e = [a for a in corpus['arms'] if a['key'] == arm][0]
dump = json.load(open('/tmp/exo580/dumps/%s.plan.json' % arm))
rob = own.Robot(REPO + '/' + e['urdf'], e['arm_joints'], e['tip_link'])
dev = own.Device(dump, rob)
print('robot limits', [(round(a, 2), round(b, 2)) if a is not None else None for a, b in rob.limits])
print('own stop travel', [None if s is None else (round(s[0], 3), round(s[1], 3)) for s in dev.stops])
rnd = random.Random(20261130)
worst_p = worst_r = 0.0
for _ in range(200):
    q = [rnd.uniform(-180, 180) for _ in range(dev.n)]
    Tr, lines = rob.fk(q)
    Td, Ts = dev.fk(q)
    worst_p = max(worst_p, own.vnorm(own.vsub(Tr[1], Td[1])))
    worst_r = max(worst_r, own.rot_angle(own.mmul(Tr[0], own.mT(Td[0]))))
print('device tip vs robot tip over 200 random shapes: %.2e mm, %.2e rad' % (worst_p, worst_r))
t0 = time.time()
col = own.Collider(dump, h=2.5)
print('own collider: %d surface points, built in %.1f s' % (col.npts, time.time() - t0))
for b in col.bodies:
    print('   ', [(p.name, len(p.pts)) for p in b][:7])
# the scorer, for comparison only
sys.path.insert(0, '/tmp/exo580/head')
import score_arm as S
urdf = S.Urdf(REPO + '/' + e['urdf'])
dump.setdefault('arm_joints', list(e['arm_joints']))
model = S.Model(dump, urdf, e)
r3 = S.rule3(dump, model, urdf)
ws = S.Workspace(model, urdf, e, r3)
print('scorer stop intervals', [j.get('stop_contacts_deg') and [round(v, 3) for v in j['stop_contacts_deg']] for j in r3['joints']])
box = [(-180.0, 180.0) if s is None else s for s in dev.stops]
agree = {'both_hit': 0, 'both_free': 0, 'scorer_only': 0, 'own_only': 0}
dis = []
t_own = t_sc = 0.0
for k in range(M):
    q = [rnd.uniform(a, b) for a, b in box]
    t = time.time(); Ts = dev.body_T(q); ho = col.hit(Ts); t_own += time.time() - t
    t = time.time(); hs = ws.collides(q); t_sc += time.time() - t
    key = 'both_hit' if (ho and hs) else 'both_free' if (not ho and not hs) else 'scorer_only' if hs else 'own_only'
    agree[key] += 1
    if key in ('scorer_only', 'own_only'):
        dis.append((key, q, ho))
print('collision verdicts on %d random device shapes:' % M, agree, 'own %.2f s/pose, scorer %.2f s/pose' % (t_own / M, t_sc / M))
# what the scorer found where only it reports a hit: pair and depth
for key, q, ho in dis[:40]:
    Ts = model.body_T([math.radians(v) for v in q])
    pairs = []
    for i in range(model.n + 1):
        for j in range(i + 1, model.n + 1):
            for pa, pb, hit in model.pair_hits(i, j, Ts):
                pairs.append((round(S.overlap_depth(hit[0], Ts[i], hit[1], Ts[j]), 2), pa.name + ' x ' + pb.name))
    pairs.sort(reverse=True)
    print('  ', key, [round(v, 1) for v in q], 'scorer pairs (deepest first):', pairs[:3], 'own:', ho)
