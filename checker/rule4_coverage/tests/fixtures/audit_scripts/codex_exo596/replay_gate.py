from bench import *
import math,itertools,rangegate as rg
from pathlib import Path
old=json.loads(Path('/tmp/exo573_review/out/plan_yam_at.json').read_text())
q=lambda vals:{'Y'+str(k+2):math.radians(v) for k,v in enumerate(vals)}
pold=old
p=s.plan_at(obj('yam'),old['signs'],old['slides'])
control=s.plan_at(obj('yam'),{'Y1':-1},old['slides'])
Q=[q([42,28,-93,-18,-91]),q([203,24,-73,51]),q([155,10,-35,-45])]
for tag,plan in [('old geometry',pold),('v2 true signs',p),('author fixture',control)]:
    bs=rg.bodies(plan)
    def hits(x): return rg.pose_contacts(plan,x,bs)
    print(tag,plan['signs'],[(l['name'],l['route'] is not None) for l in plan['links']],(plan.get('end_link') or {}).get('refused'),[hits(x) for x in Q],flush=True)
    q4=Q[-1]
    print('subsets',sum(bool(hits(dict(t))) for i in range(4) for t in itertools.combinations(q4.items(),i)))
    idx=6
    bs[idx]+=rg._rotor_heads('Y6',rg._frame_mm(plan,'Y6'))
    bs[idx].sphere=None
    print('add omitted heads',hits(Q[0]))
