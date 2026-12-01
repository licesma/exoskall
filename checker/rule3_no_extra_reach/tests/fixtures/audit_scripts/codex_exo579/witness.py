from reachlib import *
from time import process_time
def run_panda():
    ws=workspace('franka_panda')
    fn,nearest,dev=query(ws,5352)
    rng=random.Random(5354)
    for i in range(1,31):
        q=draw(ws,rng); T,_=ws.robot_fk(q); reached,same,cf=fn(q,T)
        if cf: continue
        for seed_index,idx in enumerate(nearest(T,50)[19:]):
            q2,pe,ae=ws.ik(T,dev[idx][0],True,1,.5)
            if pe<=1 and ae<=.5 and ws.in_robot(q2) and not ws.collides(q2):
                print('panda',i,[round(x,6) for x in q],'default', (reached,same,cf),'extra seed',seed_index+20,'witness',[round(x,6) for x in q2],pe,ae,'CPU',process_time(),flush=True);return
    print('no witness',flush=True)
def run_sawyer():
    ws=workspace('sawyer');rm=s.RobotModel(ws.urdf,ws.model.entry)
    rng=random.Random(5354); hits=0
    for i in range(1,2001):
        q=draw(ws,rng)
        if rm.collides(q):
            hits+=1
            if hits==1:print('sawyer first robot self-collision in rule4 draws',i,[round(x,3) for x in q],flush=True)
    print('sawyer raw colliding draws',hits,flush=True)
run_sawyer()
run_panda()
