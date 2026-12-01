from pathlib import Path
import json,sys,copy,math
from time import process_time
repo=Path('/Users/esteban/repos/exo')
sys.path.insert(0,str(repo/'tools'))
import score_arm as S

def load(arm):
    d=json.loads((repo/f'scores/gen-v0__criteria-v0/dumps/{arm}.plan.json').read_text())
    e=next(e for e in json.loads((repo/'arms/corpus.json').read_text())['arms'] if e['key']==arm)
    return d,e,S.Urdf(str(repo/d['urdf']))
def write(d,key):
    Path(__file__).with_name(key+'.json').write_text(json.dumps(d))
def score(d,key):
    write(d,key)
    m=S.Model(d,u,e)
    r=S.rule5(d,m); print(key,r['pass'],r['reasons'],flush=True)
    return m,r
def at(L,local,position):
    P=L['plate'];P['origin']=S.sub(position,S.mv(P['R'],local))
if __name__=='__main__':
  base,e,u=load('piper')
  d=copy.deepcopy(base);m0,r0=score(d,'control')
  # shrink complete plate geometry consistently, so its rim goes radially in by .5001 mm
  d=copy.deepcopy(base); P=d['links'][1]['plate']; radial=29.5927866599134;k=(radial-0.5001)/radial
  P['outline_xy']=[[x*k,y*k] for x,y in P['outline_xy']]
  for sg in P['outline']:
    for coord in ('p0','pm','p1','c'):
      if coord in sg: sg[coord]=[v*k for v in sg[coord]]
    if 'r' in sg: sg['r']*=k
  m,r=score(d,'web');print('measured web',r['links'][1]['web_min'])
  d=copy.deepcopy(base)
  # Move an actual plate point 24 mm outboard from its centre, not in the opening, into A1 head
  target=S.xf(m0.frames[0],(11.,0,8.5));at(d['links'][1],(24.,0,-28.5),target)
  m,r=score(d,'head')
  print('screw catches',r['links'][0]['screws_covered'])
  d=copy.deepcopy(base); L=d['links'][1]
  L['pad']['r']=15.;L['pad'].pop('outline_xy',None);L['pad'].pop('outline',None)
  m,r=score(d,'ring');print('ring values',r['links'][1]['rings'][0], 'true',15-11-d['module']['rotor_holes']['cbore_r'])
  d=copy.deepcopy(base)
  sg=d['links'][3]['centre_line'][0];target=S.mul(S.add(sg['p0'],sg['p1']),.5);at(d['links'][1],(24.,0,-28.5),target)
  write(d,'home')
  for des,d1 in [('control',base),('home',d)]:
    m=S.Model(d1,u,e);ref=[math.radians(S.sweep_interval(u.joints[name])[2]) for name in d1['arm_joints']]; Ts=m.body_T(ref);hits=[(pa.name,pb.name) for pa,pb,_ in m.pair_hits(2,4,Ts)]
    print(des,'home link23 x link45',hits)
  # probe in centre of link23 receiving actuator opening, which EXO-518 measures solid-to-solid
  part=next(p for p in m0.parts if p.name=='link_23.plate'); FB=m0.frames[2]; p=S.xf(FB,(0,0,-28.5))
  probe=S.Prim('box',(0.5,0.5,0.5),FB[0],p);identity=(S.I3,(0,0,0))
  print('1mm cube well inside opening collides with plate proxy:',any(S.prims_overlap(pr,identity,probe,identity) for pr in part.prims))
