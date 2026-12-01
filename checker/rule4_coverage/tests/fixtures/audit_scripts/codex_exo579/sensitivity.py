from reachlib import *
import time
ws=workspace('piper')
for seed in (5352, 6327):
    fn,_,_=query(ws,seed)
    rnd=random.Random(seed+2); hit=0
    for i in range(1,8001):
        q=draw(ws,rnd);T,_=ws.robot_fk(q)
        hit+=fn(q,T)[2]
        if i in (500,2000,8000):print('piper',seed,i,hit,hit/i,time.process_time(),flush=True)
