from reachlib import *
def vertical(d):
    for i,m in enumerate(d['modules']):
        m['t']=[0.,0.,2000.*(i+1)]
        m['R']=s.I3
key='piper'
d=json.loads((R/'scores/gen-v0__criteria-v0/dumps'/(key+'.plan.json')).read_text()); vertical(d)
Path(__file__).with_name('piper_vertical.plan.json').write_text(json.dumps(d))
ws=workspace(key,vertical)
fn,_,_=query(ws,5352,ndev=1)
rng=random.Random(5354)
for i in range(100):
    q=draw(ws,rng); T,_=ws.robot_fk(q)
    b=ws.to_box(q)
    if b is None or ws.collides(b):continue
    _,Td=ws.device_fk(q)
    print(i+1, [round(x,3) for x in q], fn(q,T), T[1][2],Td[1][2],ws.T_tip0[1][2],flush=True)
    break
