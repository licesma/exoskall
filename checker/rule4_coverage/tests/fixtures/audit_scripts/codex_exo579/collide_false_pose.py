from print_probes import *
base,e,u=load('piper');m=S.Model(base,u,e)
q=[0.]*m.n; Ts=m.body_T(q);I=Ts[0]
print('unmodified any home hits',[(a.name,b.name) for i in range(m.n+1) for j in range(i+1,m.n+1) for a,b,_ in m.pair_hits(i,j,Ts)])
FB=m.frames[2]
for a,r in [(.047,.052),(.046,.051),(.045,.053)]:
 c=S.xf(FB,(10+a,24.5+a,-28.5))
 probe=S.Prim('cyl',(r,-1.,1.),FB[0],c)
 print(a,r,'positive clearance to wall, actuator:',.1-a-r,math.sqrt(2)*a-r, 'model hits', [(p.name) for p in m.parts if any(S.prims_overlap(b,I,probe,I) for b in p.prims)])
fa=m.frames[0]; c=S.xf(fa,(11.0+2.925,0.,7.0))
probe=S.Prim('cyl',(.1,-.5,.5),fa[0],c)
print('counterbore pose; true radial clearance each side',2.925-.1-2.75,3.1-2.925-.1, 'model hits',[(p.name) for p in m.parts if any(S.prims_overlap(b,I,probe,I) for b in p.prims)])
c=S.xf(fa,(0.,0.,4.))
probe=S.Prim('cyl',(2.,-1.,1.),fa[0],c)
print('4 mm diameter probe in 13.8 mm through-bore; hole wall clearance',6.9-2., 'model hits',[(p.name) for p in m.parts if any(S.prims_overlap(b,I,probe,I) for b in p.prims)])
dd=copy.deepcopy(base);incoming=dd['links'][2]
incoming['section']['width']=incoming['section']['thickness']=4.
n=S.col(fa[0],0)
incoming['centre_line']=[{'type':'line','p0':S.xf(fa,(0,0,3.)),'p1':S.xf(fa,(0,0,5.)),'n0':n,'n1':n}]
write(dd,'bore');other=S.Model(dd,u,e); ts=other.body_T(q)
print('square coupon in edited dump: radial clearance',6.9-2.*math.sqrt(2.),'all scored home hits:',[(a.name,b.name) for i in range(m.n+1) for j in range(i+1,m.n+1) for a,b,_ in other.pair_hits(i,j,ts)] )
