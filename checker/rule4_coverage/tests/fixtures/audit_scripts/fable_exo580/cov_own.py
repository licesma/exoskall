"""Own rule 4 (C_pose over collision-free device shapes) for one arm, nothing from the scorer.
usage: cov_own.py arm N seed [scorer_rows.json] [extra box as json]"""
import sys, json, math, random, time
sys.path.insert(0, '/tmp/exo580/work')
import own
REPO = '/Users/esteban/repos/exo'
arm, N, seed = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rows_path = sys.argv[4] if len(sys.argv) > 4 and sys.argv[4] != '-' else None
NSEED = int(sys.argv[5]) if len(sys.argv) > 5 else 40
corpus = json.load(open(REPO + '/arms/corpus.json'))
e = [a for a in corpus['arms'] if a['key'] == arm][0]
dump = json.load(open('/tmp/exo580/dumps/%s.plan.json' % arm))
rob = own.Robot(REPO + '/' + e['urdf'], e['arm_joints'], e['tip_link'])
dev = own.Device(dump, rob)
col = own.Collider(dump, h=2.5)
n = dev.n
box = [None if s is None else s for s in dev.stops]          # D: None = no stop, turns freely
rlim = [(-180.0, 180.0) if a is None else (a, b) for a, b in rob.limits]
rnd = random.Random(seed)
TOL_MM, TOL_DEG = 1.0, 0.5

def same_shape(q):
    """The same arm shape inside D (each angle modulo a turn), or None."""
    out = []
    for v, b in zip(q, box):
        if b is None:
            out.append(own.wrap(v)); continue
        k = math.ceil((b[0] - v) / 360.0 - 1e-12)
        w = v + 360.0 * k
        if w > b[1] + 1e-9:
            return None
        out.append(w)
    return out

cache = {}
def free(q):
    key = tuple(round(v, 4) for v in q)
    if key not in cache:
        cache[key] = col.hit(dev.body_T(q)) is None
    return cache[key]

def rand_in_box():
    return [rnd.uniform(-180.0, 180.0) if b is None else rnd.uniform(b[0], b[1]) for b in box]

def covered(q, T):
    """(same in D, same free, covered by some free shape in D, number of distinct shapes found)"""
    s = same_shape(q)
    same = s is not None
    if same and free(s):
        return True, True, True, 1
    seeds = [own.clamp_box(q, box)]
    # structured: base flip, elbow style negations
    for flip in range(1, 4):
        g = list(q)
        if flip & 1:
            g[0] = g[0] + 180.0
            for k in range(1, n):
                g[k] = -g[k]
        if flip & 2:
            for k in range(1, n - 1):
                g[k] = -g[k]
        seeds.append(own.clamp_box(g, box))
    for _ in range(NSEED):
        seeds.append(rand_in_box())
    sols = []
    for s0 in seeds:
        qq, pe, re_ = own.ik(dev, T, s0, iters=60, box=box, tol_mm=TOL_MM * 0.3, tol_rad=math.radians(TOL_DEG * 0.3))
        if pe <= TOL_MM and re_ <= TOL_DEG:
            if any(max(abs(own.wrap(a - b)) for a, b in zip(qq, o)) < 2.0 for o in sols):
                continue
            sols.append(qq)
            if free(qq):
                return same, False, True, len(sols)
    return same, False, False, len(sols)

t0 = time.time()
if rows_path:
    rows = json.load(open(rows_path))['rows'][:N]
    samples = [r['q'] for r in rows]
else:
    rows = None
    samples = [[rnd.uniform(a, b) for a, b in rlim] for _ in range(N)]
n_same = n_same_free = n_cov = 0
agree = {'both': 0, 'neither': 0, 'scorer_only': 0, 'own_only': 0}
own_only = []
for i, q in enumerate(samples):
    T, _ = rob.fk(q)
    same, sfree, cov, ns = covered(q, T)
    n_same += same; n_same_free += sfree; n_cov += cov
    if rows:
        sc = rows[i]['cf']
        k = 'both' if (sc and cov) else 'neither' if (not sc and not cov) else 'scorer_only' if sc else 'own_only'
        agree[k] += 1
    if (i + 1) % 100 == 0:
        print('  %d: C_conf %.3f C_conf_cf %.3f C_pose_cf %.3f  %s  (%.0f s)' % (i + 1, n_same / (i + 1.0), n_same_free / (i + 1.0), n_cov / (i + 1.0), agree if rows else '', time.time() - t0))
        sys.stdout.flush()
M = float(len(samples))
se = math.sqrt(max(1e-12, (n_cov / M) * (1 - n_cov / M) / M))
print('%s own check, %d samples, seed %s, %d random seeds: same shape in D %.3f, same shape free %.3f, POSE COVERED BY A FREE SHAPE %.3f (+- %.3f one sigma), %d collision checks, %.0f s' % (
    arm, len(samples), 'scorer rows' if rows else seed, NSEED, n_same / M, n_same_free / M, n_cov / M, se, len(cache), time.time() - t0))
if rows:
    print('per-sample against the scorer:', agree, 'scorer C_pose_cf on these rows %.3f' % (sum(1 for r in rows if r['cf']) / M))
