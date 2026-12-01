from reachlib import *
key='piper'
d=json.loads((R/'scores/gen-v0__criteria-v0/dumps'/(key+'.plan.json')).read_text())
def move(d):
    d['modules'][0]['t'][0] += 1000.0
move(d)
Path(__file__).with_name('piper_bad_axis.plan.json').write_text(json.dumps(d))
ws=workspace(key,move)
fn,_,_=query(ws,5352,ndev=1)
q=[90,45,-80,0,0,0]
T,_=ws.robot_fk(q)
_,Td=ws.device_fk(q)
print(q,ws.to_box(q),ws.collides(q),fn(q,T),s.norm(s.sub(T[1],Td[1])),math.degrees(s.norm(s.rot_log(s.mm(T[0],s.mt(Td[0]))))))
