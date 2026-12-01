from reachlib import *
key='piper'
def mutate(d):
    d['links']=[]
    for i,m in enumerate(d['modules']):
        m['R']=s.I3;m['t']=[0.,0.,2000.*(i+1)]
ws=workspace(key,mutate)
reach,_,_=query(ws,5352,ndev=1)
rnd=random.Random(5354); declared=possible=0
for _ in range(2000):
    q=draw(ws,rnd);T,_=ws.robot_fk(q)
    assert not ws.collides(q) and ws.to_box(q) is not None
    declared+=reach(q,T)[2]; possible+=abs(T[1][2]-ws.T_tip0[1][2])<=s.C_POSE_TOL_MM
print('declared',declared,'max physically possible by z',possible,'samples',2000)
