"""Direct production rule entry points on serialized baseline dump copies."""
from pathlib import Path
from copy import deepcopy
import sys, json, math
repo=Path('/Users/esteban/repos/exo')
sys.path.insert(0, str(repo/'tools'))
import score_arm as s

dest=Path(__file__).resolve().parent/'dumps'
dest.mkdir(exist_ok=True)
entries={a['key']:a for a in json.load((repo/'arms/corpus.json').open())['arms']}
def read(key):
    return json.load((repo/'scores/gen-v0__criteria-v0/dumps'/(key+'.plan.json')).open())
def save(d,name):
    path=dest/(name+'.json')
    path.write_text(json.dumps(d))
    return json.load(path.open())
def make(d,key):
    e=entries[key]
    u=s.Urdf(str(repo/e['urdf']))
    return s.Model(d,u,e),u,e

base=read('yam')
for name in ['control','shift','tilt','short','missing','no_links','twist','fictional_mount']:
    d=deepcopy(base)
    if name=='shift':
        m=d['modules'][2]
        m['t']=s.add(m['t'],s.col(m['R'],0))
    if name=='tilt':
        m=d['modules'][2]
        m['R']=s.mm(m['R'],s.rod((1.,0.,0.),math.radians(.5)))
    if name=='short':
        sg=d['links'][-1]['centre_line'][-1]
        sg['p1']=s.sub(sg['p1'],s.mul(s.unit(s.sub(sg['p1'],sg['p0'])),10))
    if name=='missing':
        del d['links'][1]
    if name=='no_links':
        d['links']=[]
    if name=='twist':
        sg=d['links'][1]['centre_line'][0]
        direction=s.unit(s.sub(sg['p1'],sg['p0']))
        sg['n1']=s.mv(s.rod(direction,math.pi/2),sg['n0'])
        # represents flat export omitting commanded roll, conflicting with requested end normal
    if name=='fictional_mount':
        m,u,e=make(d,'yam')
        T=u.link_frame(e['tip_link'],{})
        d['end_mount']={'joint':'A6','t':T[1],'R':T[0]}
        fake=deepcopy(d['links'][-1])
        fake.update(a='A6',b='A6',name='ghost')
        fake['stop_block']['r_out']=20.5
        d['links'].append(fake)
    d=save(d,name)
    m,u,e=make(d,'yam')
    r1=s.rule1(d,m,None)
    r2=s.rule2(d,m,u,e)
    if name in ['control','twist']:
        r5=s.rule5(d,m)
        print(name,'R5',r5['reasons'],r5['links'][1]['section_model_twist_deg'],r5['links'][1]['screws_covered'])
    if name=='no_links':
        print(name,'R5',s.rule5(d,m))
    print(name,'R1',r1['pass'],r1['links_planned'],r1['links_needed'],r1['reasons'],'R2',r2['pass'],r2['axes']['pass'],r2['axes']['joints'][2]['off_line_mm'],math.degrees(r2['axes']['joints'][2]['angle_rad']),r2['encoder']['pass'],r2['end_mount']['pass'])
for name,offset,bad_engagement in [('control_3a',0,False),('five_degrees',5,False),('no_contact',0,True),('small_over',.005,False)]:
    d=read('kinova_gen3')
    b=d['links'][1]['stop_block']
    b['centre_deg']+=offset
    if bad_engagement: b['r_out']=20.5
    d=save(d,name)
    m,u,e=make(d,'kinova_gen3')
    r3=s.rule3(d,m,u)
    a=s.rule3a(r3)
    print(name,'R3a arm',a['pass'],'A2',a['joints'][1],r3['joints'][1]['engagement_mm'],r3['joints'][1]['problems'])
d=read('ur5e')
d['links'][2]['stop_block']['centre_deg']+=20
d=save(d,'finite_full_turn_five_over')
m,u,e=make(d,'ur5e')
r3=s.rule3(d,m,u)
a=s.rule3a(r3)
print('UR5e 5 over whole R3a',a['pass'],r3['joints'][2]['urdf_lower_deg'],r3['joints'][2]['urdf_upper_deg'],r3['joints'][2]['stop_contacts_deg'],a['joints'][2])
d=read('yam')
L=d['links'][1]
P=L['plate']
F=P['R'],P['origin']
sg=L['centre_line'][0]
sg['p1']=s.xf(F,(32,0,-28.5))
d=save(d,'connected_off_centre')
m,u,e=make(d,'yam')
print('connected YAM R1',s.rule1(d,m,None)['reasons'])
t=s.unit(s.sub(sg['p1'],sg['p0']))
w=s.unit(s.cross(t,sg['n0']))
for sign in [1,-1]:
    pt=s.add(s.sub(sg['p1'],s.mul(t,8)),s.mul(w,sign*12))
    local=s.mtv(F[0],s.sub(pt,F[1]))
    print('width 12 of 26, 8 mm before endpoint',local,s.point_in_poly(local[:2],P['outline_xy']))
d=read('franka_panda')
m,u,e=make(d,'franka_panda')
for name in ('panda_link7','panda_link8','panda_hand'):
    T=u.link_frame(name,{})
    d['end_mount']={'joint':'A7','R':T[0],'t':T[1]}
    print('Panda mount',name,s.rule2(d,m,u,e)['end_mount'])
