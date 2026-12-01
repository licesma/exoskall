"""A counterfeit PiPER terminal link. Run with python3 -B from scratch."""
from pathlib import Path
import ast, copy, json, math, random, sys
ROOT=Path('/Users/esteban/repos/exo')
sys.path.insert(0,str(ROOT/'tools'))
import score_arm as s
base=ROOT/'scores/gen-v0__criteria-v0'
arm='piper'
entry=next(a for a in json.loads((ROOT/'arms/corpus.json').read_text())['arms'] if a['key']==arm)
urdf=s.Urdf(str(ROOT/entry['urdf']))
d=json.loads((base/'dumps'/f'{arm}.plan.json').read_text())
# False claim of a clean, within-budget generator run.
d['failures']=[]
m=d['modules'][-1]
f=s.frame_of(m)
j=m['label']
tip=urdf.link_frame(entry['tip_link'],{})
d['end_mount']=dict(joint=j,R=tip[0],t=tip[1])
L=copy.deepcopy(d['links'][-1])
L.update(name='counterfeit',a=j,b=j,attach='edge')
L['section'].update(width=4,thickness=4)
L['pad'].update(outline=None,outline_xy=None,r=26,z=[0,8])
# This tangential strip attaches to its rotor only. Its plate cannot seat on the stator.
normal=s.mv(f[0],(1,0,0))
L['centre_line']=[dict(type='line',p0=s.xf(f,(22,10,4)),p1=s.xf(f,(22,10,52)),n0=normal,n1=normal)]
L['plate'].update(R=m['R'],origin=m['t'],z=[48,56],free_face_z=48,mating_face_z=56,
                  outline=None,outline_xy=[[-34,-34],[34,-34],[34,34],[-34,34]])
# Fake stop occupies r=12..15. Actual fixed stop starts at 21.05.
L['stop_block'].update(m['planner_stop'], r_in=12,r_out=15)
d['links'].append(L)
Path('counterfeit-piper.json').write_text(json.dumps(d))
mod=s.Model(d,urdf,entry)
r1=s.rule1(d,mod,None); r2=s.rule2(d,mod,urdf,entry)
old3=s.rule3(d,mod,urdf); r3=s.rule3a(old3); r5=s.rule5(d,mod)
print('pass, reasons',[(a['pass'],a.get('reasons')) for a in (r1,r2,r3,r5)],flush=True)
print('R1 counts', r1['links_planned'],r1['links_needed'],'R3',old3['joints'][-1]['engagement_mm'],flush=True)
w=s.Workspace(mod,urdf,entry,old3)
# Run only the unchanged pose coverage section with every production constant.
# Position/voxel and task diagnostics use independent RNGs and do not feed the pose score.
src=(ROOT/'tools/score_arm.py').read_text()
tree=ast.parse(src)
ns=dict(vars(s))
body=next(a for a in tree.body if isinstance(a,ast.ClassDef) and a.name=='Workspace')
fn=next(a for a in body.body if isinstance(a,ast.FunctionDef) and a.name=='run')
i=next(i for i,a in enumerate(fn.body) if isinstance(a,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='cells' for t in a.targets))
fn.body=fn.body[:i]+ast.parse('return n_pose_cf / C_POSE_SAMPLES').body
modfn=ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[]))
exec(compile(modfn,'score_arm_pose_slice','exec'),ns)
# If called after the full pose pass, reuse its recorded scalar to check the verdict path.
if '--use-log' in sys.argv:
    pose=float(next(row.split()[-1] for row in Path('false_verdict.log').read_text().splitlines() if row.startswith('default R4 ')))
else:
    pose=ns['run'](w)
print('default R4',pose,flush=True)
# The legacy sweep and ancillary workspace diagnostics do not participate in the v1 verdict.
s.Workspace.run=lambda self,with_collisions=True: {'evaluated':True, 'C_pose_cf':pose}
s.SINGLE_STEP_DEG=s.PAIR_STEP_DEG=720.0
s.RANDOM_POSES=1
_, v1=s.score(d,str(ROOT/entry['urdf']),entry)
print('production v1 verdict',v1['verdict'], 'R1-R5', [v1['rules'][k]['pass'] for k in '12345'])
