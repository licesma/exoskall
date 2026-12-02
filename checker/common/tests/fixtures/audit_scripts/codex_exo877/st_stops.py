"""Base round-4 KUKA iiwa14. Separate edits at A2: move only centre_deg one
turn; put both stop radial intervals in the bearing seat; put a false index
on an ordinary link on gen-v2 YAM; remove the locating pin on the KUKA.
Actual rule codes beside expected codes. Also compare direct angular contact
with the shared stop rows for real, strong, and near-full-turn sectors.
"""
from pathlib import Path
import math
import sys
import zipfile
from xml.etree import ElementTree
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from checker.common.testing import arm_of, stored_dump
from checker.rule1_builds import check as r1
from checker.rule2_matches_robot import check as r2
from checker.rule3_no_extra_reach import check as r3

def kuka():
    return stored_dump('kuka_iiwa14', 'round-4')

def results(label, d, rules, expect):
    a = arm_of(d)
    print(label)
    for rule in rules:
        result = rule(a, r3b_samples=0) if rule is r3 else rule(a)
        print('actual', result.rule, result.verdict, result.codes, 'expected', expect)
    return a

def width_by_scan(fixed, moving, sign):
    # Count angular increments of free travel by an independent overlap predicate.
    # The two endpoints and centre of either sector suffice for these arcs below 180.
    def inside(a,x,h):
        return abs((a-x+180)%360-180) < h
    def blocked(q):
        fc, fh = fixed
        mc, mh = (moving[0]+sign*q)%360,moving[1]
        return (inside(fc,mc,mh) or inside(mc,fc,fh) or
                any(inside(mc+k*mh,fc,fh) for k in (-1,1)) or
                any(inside(fc+k*fh,mc,mh) for k in (-1,1)))
    return sum(not blocked(i/100+.0033) for i in range(36000))/100

def printed_shell_inner_radius():
    # Top rim at z=3.5 in the shipped 3MF local system (20.5 mm above
    # bottom z=-17). The established joint coordinate has its rim at -4.
    with zipfile.ZipFile(Path(__file__).resolve().parents[1]/'parts/stator.3mf') as z:
        xml=ElementTree.fromstring(z.read('3D/3dmodel.model'))
    vs=[[float(v.attrib[k]) for k in 'xyz'] for v in xml.findall('.//{*}vertex')]
    nearest=[]
    for tri in xml.findall('.//{*}triangle'):
        pts=[vs[int(tri.attrib[k])] for k in ('v1','v2','v3')]
        if not all(p[2]==3.5 for p in pts):
            continue
        edges=list(zip(pts,pts[1:]+pts[:1]))
        signs=[x*Y-X*y for (x,y,_),(X,Y,_) in edges]
        if min(signs)>=0 or max(signs)<=0:
            nearest.append(0)
            continue
        distances=[]
        for (x,y,_),(X,Y,_) in edges:
            dx,dy=X-x,Y-y
            t=max(0,min(1,-(x*dx+y*dy)/(dx*dx+dy*dy)))
            distances.append(math.hypot(x+t*dx,y+t*dy))
        nearest.append(min(distances))
    print('stator.3mf shell rim:',len(nearest),'planar triangles, innermost material',
          round(min(nearest),6),'mm, test block outer 21.04 mm')

if __name__ == '__main__':
    printed_shell_inner_radius()
    d = kuka()
    d['modules'][1]['joint_stop']['centre_deg'] -= 360
    results('same block, centre -360, endpoints identical',d,(r1,r2,r3),'PASS []')
    d = kuka()
    js = d['modules'][1]['joint_stop']
    js.update(r_in=19.5, r_out=21.04)
    sb = d['links'][1]['stop_block']
    sb.update(r_in=20.0,r_out=21.04)
    a=results('block foot wholly inside r21.05 stator bore',d,(r2,r3),'FAIL detached stator stop')
    row=a.stops()[1]
    print('bearing-seat radius 21.05, foot outside bearing seat 0 mm2; radial/axial engagement',row['engagement_mm'])
    d=stored_dump('yam','gen-v2')
    d['links'][0].update(stop_block=None,index={'angle_deg':0,'kind':'no notch on the pad rim is cut'})
    results('ordinary link with a textual non-notch and no stop',d,(r2,), 'FAIL R2b no zero reference')
    d=kuka()
    d['end_link']['mount']['pin']=None
    a=results('remove sourced locating pin',d,(r2,), 'FAIL missing locating pin')
    print('corpus flange_pin_direction',a.entry.get('flange_pin_direction'))
    for label, arc, r in [('real',60,27),('strong',15,33),('small',1.2,27)]:
        d=kuka()
        js=d['modules'][1]['joint_stop']
        c=0.25
        js.update(centre_deg=c,lo_deg=c-arc/2,hi_deg=c+arc/2,arc_deg=arc,
                  r_out=r,shape='strong' if r==33 else 'plain')
        sb=d['links'][1]['stop_block']
        sb.update(centre_deg=c+180,half_deg=arc/2,r_out=r)
        d['planner_stop_windows_deg']['A2']=[-12,12]
        row=arm_of(d).stops()[1]
        iv=row['held_travel_deg']
        measured=width_by_scan((c,arc/2),(c+180,arc/2),row['sign'])
        print(label, 'independent %.2f, checker' % measured,
              None if iv is None else round(iv[1]-iv[0],3), row['travel_state'],
              'planner agrees',row['planner_window_matches'])
    for width in (1.8,3.0):
        a=math.degrees(2*math.asin(width/40))
        print('chord',width,'mm at r20: block %.4f deg, 2-block travel %.4f deg' % (a,360-2*a))
    print('5 deg floor r required %.4f mm' % (1.8/(2*math.sin(math.radians(2.5)))))
