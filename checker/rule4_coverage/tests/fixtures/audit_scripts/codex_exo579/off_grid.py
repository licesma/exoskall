from print_probes import *
import random
d,e,u=load('piper');m=S.Model(d,u,e);rr=S.rule3(d,m,u);ws=S.Workspace(m,u,e,rr);iv=S.intervals(m,u,d['arm_joints'],rr); home=[x[2] for x in iv]
sweeps={home[1],0.,*S.grid(iv[1][0],iv[1][1],2.),*S.grid(iv[1][0],iv[1][1],10.)}
def random_second(seed,ranges):
 r=random.Random(seed)
 return [[r.uniform(x[0],x[1]) for x in ranges][1] for _ in range(2000)]
aa=random_second(535,iv); bb=random_second(5354,ws.robot_iv); angles=sorted(set(aa+bb).union(sweeps)); lo,hi=max(((a,b) for a,b in zip(angles,angles[1:]) if 3.<a<b<175),key=lambda it:it[1]-it[0]);mid=(lo+hi)/2.
# 0.5 mm cubes centred 500 mm off the A2 axis: upper cube's centre visits lower cube only at planted q2.
axis=m.axis[1]; origin=m.frames[1][1]; lever=S.mul(S.col(m.frames[1][0],0),500.)
for idx,angle in [(0,mid),(1,0.)]:
 P=d['links'][idx]['plate'];P['origin']=S.add(origin,S.mv(S.rod(axis,math.radians(angle)),lever));P['outline_xy']=[[-.25,-.25],[.25,-.25],[.25,.25],[-.25,.25]]
 P.pop('outline',None);P['origin']=S.sub(P['origin'],S.mv(P['R'],(0.,0.,-32.25)));P['z']=[-32.5,-32.];P['free_face_z']=-32.5;P['mating_face_z']=-32.
write(d,'offgrid')
m=S.Model(d,u,e)
left,right=(next(p for p in m.parts if p.name==name) for name in ['link_12.plate','link_23.plate'])
def pair(b):
 q=[0.]*m.n;q[1]=math.radians(b);T=m.body_T(q)
 return bool(m._part_hit(left,T[left.body],right,T[right.body]))
print('angle/gap',mid,lo,hi,'nearest separation mm',2*500*math.sin(math.radians(hi-mid)/2),'sum bounding radii',left.r+right.r)
print('positive',pair(mid),'sweep',sum(map(pair,sweeps)),'of',len(sweeps),'random',sum(map(pair,aa)),len(aa),'v1 primary',sum(map(pair,bb)),len(bb))
