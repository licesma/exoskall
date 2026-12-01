from reachlib import *
ws=workspace('franka_panda')
fn,near,dev=query(ws,5352)
rng=random.Random(5354)
for i in range(10):q=draw(ws,rng)
T,_=ws.robot_fk(q)
s0=ws.ik
tr=[]
def counted(*args,**kw):
    out=s0(*args,**kw); tr.append(out[1:]);return out
ws.ik=counted
print('default',fn(q,T),'calls',len(tr),'within both',sum(p<=1 and a<=.5 for p,a in tr),flush=True)
default=near(T,19)
for parentidx,i in enumerate(default[len(tr)-1:],start=len(tr)):
    q2,pe,ae=s0(T,dev[i][0],True,1,.5)
    if pe<=1 and ae<=.5 and not ws.collides(q2):print('unused default seed',parentidx+1,pe,ae,flush=True)
i=near(T,50)[20]
print('working seed is in default 19', i in default,'actual seed', dev[i][0],flush=True)
