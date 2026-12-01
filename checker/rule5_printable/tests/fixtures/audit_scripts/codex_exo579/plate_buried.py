from print_probes import *
d,e,u=load('piper');m=S.Model(d,u,e)
P=d['links'][1]['plate'];fa=m.frames[1]
xy=S.mtv(P['R'],S.sub(S.xf(fa,(11.,0.,7.)),P['origin']))[:2]
# A 4 mm-wide tongue on the original plate extending into the 0 degree M3 head.
poly=[(x*1.001,y*1.001) for x,y in P['outline_xy']]
P['outline_xy']=S.hull2d(poly+[(xy[0]+dx,xy[1]+dy) for dx in [-2.,2.] for dy in [-2.,2.]])
P.pop('outline')
write(d,'plate_buried')
m=S.Model(d,u,e);r=S.rule5(d,m)
print('R5',r['pass'],r['reasons'])
T=(S.I3,(0.,0.,0.));p=next(p for p in m.parts if p.name=='link_23.plate')
true_head=S.Prim('cyl',(2.75,6.,9.),fa[0],S.xf(fa,(11.,0.,0.)))
print('plate crosses actual A2 0 degree head:',any(S.prims_overlap(x,T,true_head,T) for x in p.prims))
print('ts',p.body,'A2 rotor body',2,'landing plate z',P['z'],'A2 head z in plate coords',[(z,S.mtv(P['R'],S.sub(S.xf(fa,(11.,0.,z)),P['origin']))[2]) for z in [6.,7.,8.,9.]])
