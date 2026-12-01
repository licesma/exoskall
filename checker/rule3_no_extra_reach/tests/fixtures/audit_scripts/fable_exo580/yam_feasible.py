import sys, json, math
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
e, d = fp.load('yam')
urdf = S.Urdf(fp.REPO + '/' + e['urdf'])
rm = S.RobotMeshModel(urdf, e, '/tmp/exo535_yam_meshes_dl')
print('robot mesh model usable', rm.usable, 'links', rm.links, 'missing', rm.missing)
rows = json.load(open('/tmp/exo580/spread/yam_600_5352.json'))['rows']
n = len(rows)
feas = [r for r in rows if not rm.collides(r['q'])]
print('robot samples %d; robot itself collision-free (own meshes, non-adjacent links, no table, no gripper): %d (%.3f)' % (n, len(feas), len(feas) / float(n)))
print('rule 4 as scored (all samples in the URDF box): %.3f' % (sum(1 for r in rows if r['cf']) / float(n)))
print('rule 4 over robot-feasible samples only: %.3f' % (sum(1 for r in feas if r['cf']) / float(len(feas))))
inf = [r for r in rows if r not in feas]
print('of the %d robot-infeasible samples, the device covers %d' % (len(inf), sum(1 for r in inf if r['cf'])))
