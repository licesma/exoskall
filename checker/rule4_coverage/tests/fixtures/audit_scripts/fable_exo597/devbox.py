"""EXO-597 scratch: joint vectors uniform INSIDE the device's stops: how often does the device touch itself, and where."""
import json, math, os, random, sys
sys.path.insert(0, '/tmp/exo597_review/scratch')
import v2arm
root, plan_p, N = sys.argv[1], sys.argv[2], int(sys.argv[3])
data = json.load(open(plan_p))
corpus = json.load(open(os.path.join(root, 'arms', 'corpus.json')))
entry = [a for a in corpus['arms'] if a['key'] == data['key']][0]
arm = v2arm.Arm(data, os.path.join(root, entry['urdf']))
lims = []
for (lo, hi) in arm.robot_limits:
    if lo is None: lims.append((-math.pi, math.pi)); continue
    w = hi - lo; cap = math.radians(330.0)
    if w > cap + 1e-6:
        mid = 0.5 * (lo + hi); lims.append((mid - cap / 2, mid + cap / 2))
    else: lims.append((lo, hi))
rnd = random.Random(5)
hit = 0; first = {}
for _ in range(N):
    q = [rnd.uniform(lo, hi) for lo, hi in lims]
    h = arm.collisions(q, first=True)
    if h:
        hit += 1
        k = '%s x %s' % (h[0][0], h[0][1]); first[k] = first.get(k, 0) + 1
print('%s: %d vectors inside the stops, %d touch (%.1f %%), contact-free share %.3f' % (data['key'], N, hit, 100.0 * hit / N, 1 - hit / float(N)))
for k, v in sorted(first.items(), key=lambda kv: -kv[1])[:10]: print('   %4d  %s' % (v, k))
