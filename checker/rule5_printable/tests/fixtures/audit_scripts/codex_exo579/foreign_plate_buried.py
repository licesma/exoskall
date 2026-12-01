from print_probes import *
d,e,u=load('piper');m=S.Model(d,u,e)
P=d['links'][1]['plate'];fa=m.frames[4]
xy=S.mtv(P['R'],S.sub(S.xf(fa,(11.,0.,7.)),P['origin']))[:2]
# A 4 mm-wide tongue on the original plate extending into the 0 degree M3 head.
poly=[(x*1.001,y*1.001) for x,y in P['outline_xy']]
start=next(k for k in range(len(poly)) if abs(poly[k][0]-22.0)<.1 and poly[k][1]>40.)
end=next(k for k in range(start+1,len(poly)) if abs(poly[k][0]-18.0)<.1 and poly[k][1]>40.)
path=[(20.,poly[start][1]),(100.,145.),(100.,212.),(xy[0],xy[1]-6.),(xy[0],xy[1]+6.)]
P['outline_xy']=poly[:start]+[(x+2.,y) for x,y in path]+[(x-2.,y) for x,y in reversed(path)]+poly[end+1:]
P.pop('outline')
write(d,'foreign_plate_buried')
m=S.Model(d,u,e);r=S.rule5(d,m)
print('R5',r['pass'],r['reasons'])
T=(S.I3,(0.,0.,0.));p=next(p for p in m.parts if p.name=='link_23.plate')
true_head=S.Prim('cyl',(2.75,6.,9.),fa[0],S.xf(fa,(11.,0.,0.)))
print('plate crosses actual A5 0 degree head:',any(S.prims_overlap(x,T,true_head,T) for x in p.prims))
print('ts',p.body,'A5 rotor body',5,'landing plate z',P['z'],'A5 head z in plate coords',[(z,S.mtv(P['R'],S.sub(S.xf(fa,(11.,0.,z)),P['origin']))[2]) for z in [6.,7.,8.,9.]])

qref=[math.radians(S.sweep_interval(u.joints[j])[2]) for j in d['arm_joints']]
Ts=m.body_T(qref)
print('actual A5 M3 intersection at scorer reference',any(S.prims_overlap(x,Ts[2],true_head,Ts[5]) for x in p.prims))
print('R1 status for the edited link:',S.connectivity(d['links'][1],m))
