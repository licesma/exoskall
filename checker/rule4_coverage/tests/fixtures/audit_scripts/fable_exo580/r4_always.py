import sys, json, copy, math, time
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
S.C_POSE_SAMPLES = 300; S.C_TASK_SAMPLES = 0; S.C_POS_ROBOT_SAMPLES = 100
e, base = fp.load('piper')
urdf = S.Urdf(fp.REPO + '/' + e['urdf'])
base.setdefault('arm_joints', list(e['arm_joints']))
# link_34's ribbon thickened so that it cuts into module A3's stator all round (thickness 8 -> 40)
d = copy.deepcopy(base)
L = [x for x in d['links'] if x['name'] == 'link_34'][0]
L['section']['thickness'] = 40.0
model = S.Model(d, urdf, e)
r3 = S.rule3(d, model, urdf)
ws = S.Workspace(model, urdf, e, r3).run(with_collisions=True)
print('planted: link_34 40 mm thick (into its own joint\'s stator at every angle): rule 4 %.3f, home collisions %s' % (ws['C_pose_cf'], fp.home_hits(model, urdf, d['arm_joints'])[:3]))
