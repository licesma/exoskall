"""Sample spread of rule 4 (C_pose_cf) for one arm: runs score_arm's own Workspace.run with
a per-sample recorder inserted (source patch in memory only), N samples, a given seed."""
import sys, json, inspect, math, time
sys.path.insert(0, '/tmp/exo580/head')
import score_arm as S

arm, N, seed, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
corpus = json.load(open('/Users/esteban/repos/exo/arms/corpus.json'))
entry = [e for e in corpus['arms'] if e['key'] == arm][0]
dump = json.load(open('/tmp/exo580/dumps/%s.plan.json' % arm))
urdf = S.Urdf('/Users/esteban/repos/exo/' + entry['urdf'])
dump.setdefault('arm_joints', list(entry['arm_joints']))
model = S.Model(dump, urdf, entry)
r3 = S.rule3(dump, model, urdf)
S.C_POSE_SAMPLES = N
S.C_TASK_SAMPLES = 0
S.C_POS_ROBOT_SAMPLES = 200
S.C_SEED = seed
src = inspect.getsource(S.Workspace.run)
import textwrap
src = textwrap.dedent(src)
needle = "        reached, same, cf = pose_reached(qd, T)\n        if same:\n"
assert src.count(needle) == 1, src.count(needle)
src = src.replace(needle, "        reached, same, cf = pose_reached(qd, T)\n        REC.append((qd, reached, same, cf))\n        if same:\n")
REC = []
S.REC = REC
ns = {}
exec(compile(src, 'run_patched', 'exec'), S.__dict__, ns)
ws = S.Workspace(model, urdf, entry, r3)
t0 = time.time()
res = ns['run'](ws, True)
rows = [{'q': [round(v, 4) for v in q], 'reached': bool(r), 'same': bool(s), 'cf': bool(c)} for q, r, s, c in REC]
json.dump({'arm': arm, 'N': N, 'seed': seed, 'C_pose_cf': res['C_pose_cf'], 'C_pose': res['C_pose'], 'C_conf': res['C_conf'], 'C_conf_cf': res['C_conf_cf'], 'time_s': time.time() - t0, 'rows': rows}, open(out, 'w'))
print(arm, N, seed, res['C_pose_cf'], res['C_pose'], res['C_conf'], res['C_conf_cf'], round(time.time() - t0))
for n in (500, 1000, 2000, 4000, 8000):
    if n <= len(rows):
        print(' prefix', n, sum(1 for r in rows[:n] if r['cf']) / float(n))
