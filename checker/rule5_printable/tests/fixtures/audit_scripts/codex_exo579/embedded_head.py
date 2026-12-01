import print_probes as test
from print_probes import *
d,e,u=load('piper');test.e=e;test.u=u;m=S.Model(d,u,e); fa=m.frames[0]
for z in [7.,8.5]:
 dd=copy.deepcopy(d);L=dd['links'][1];L['section']['width']=.5;L['section']['thickness']=.5
 n=S.col(fa[0],2);L['centre_line']=[{'type':'line','p0':S.xf(fa,(10.,0.,z)),'p1':S.xf(fa,(12.,0.,z)),'n0':n,'n1':n}]
 test.score(dd,'embedded' if z==7. else 'exposed')
