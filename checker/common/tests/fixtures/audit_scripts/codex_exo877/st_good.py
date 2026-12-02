"""Round-4 KUKA A2/A4/A6: substitute A1's 15-degree stator, increasing the
moving arc by the lost 45 degrees (60 to 105), same centre. On A7 use a
32 mm mount with 7 M6 insert bores and the sourced dowel over the 50 mm
circle. Four tapering slots clear the rotor screw heads (3.9 mm
half-width at the screw, decreasing 0.11 mm/mm along slot); each runs
from 4 mm behind its screw toward the midpoint of the nearest two
flange holes at 0/45 deg around that quadrant. Z heights stay as returned.
Default runs R1,2,3a,5. 'r4' runs only R4 CHEAP, vendored robot model.
"""
import math,sys,copy
from pathlib import Path
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from checker.common.flange import flange_frame
from checker.common.transforms import mtv,mv,sub
from checker.common.testing import stored_dump,arm_of
from checker.common.geometry2d import clip_halfplane
from checker.common.robot_models import mesh_dir

def turn(p,a):
    c,s=math.cos(a),math.sin(a)
    return [p[0]*c-p[1]*s,p[0]*s+p[1]*c]
def polar(r,a):
    return [r*math.cos(a),r*math.sin(a)]
def shape():
    radius=32
    # For each rotor screw the slot passes midway between two flange bores.
    dx=(25+25/math.sqrt(2))/2-11
    dy=25/math.sqrt(2)/2
    t=math.atan2(dy,dx)
    v=(math.cos(t),math.sin(t));n=(-v[1],v[0])
    def point(s,w):
        return [11+s*v[0]+w*n[0],s*v[1]+w*n[1]]
    def side(s,k):
        return point(s,k*(3.9-.11*s))
    def mouth(k):
        x,y=side(0,k)
        X,Y=side(1,k)
        u,w=X-x,Y-y
        norm=u*u+w*w
        h=x*u+y*w
        return side((-h+math.sqrt(h*h+norm*(radius**2-x*x-y*y)))/norm,k)
    low,high=mouth(-1),mouth(1)
    a,b=[math.atan2(p[1],p[0]) for p in (low,high)]
    def perimeter(start,stop,n):
        return [polar(radius,start+(stop-start)*i/n) for i in range(n+1)]
    start,end=math.radians(-40),math.radians(50)
    arc1,arc2=perimeter(start,a,6),perimeter(b,end,6)
    outline=arc1+[side(-4,-1),side(-4,1)]+arc2
    # Three convex polygons cover one wedge after the open slot is removed.
    wedge=[[0.,0.]]+arc1+arc2
    pieces=[]
    rest=wedge
    for X,Y,offset in [(v[0],v[1],-4),(n[0]-.11*v[0],n[1]-.11*v[1],-3.9),
                       (-n[0]-.11*v[0],-n[1]-.11*v[1],-3.9)]:
        c=11*X+offset
        out=clip_halfplane(rest,-X,-Y,-c)
        if out: pieces.append(out)
        rest=clip_halfplane(rest,X,Y,c)
    return ([turn(p,k*math.pi/2) for k in range(4) for p in outline[:-1]],
            [[turn(p,k*math.pi/2) for p in pc] for k in range(4) for pc in pieces],math.degrees(t))

def edited():
    d=stored_dump('kuka_iiwa14','round-4')
    for i in (1,3,5):
        old=d['modules'][i]['joint_stop']['arc_deg']
        d['modules'][i]['joint_stop']=copy.deepcopy(d['modules'][0]['joint_stop'])
        s=d['links'][i]['stop_block']
        s['half_deg']+=(old-d['modules'][i]['joint_stop']['arc_deg'])/2
    a=arm_of(d)
    R,T=flange_frame(a.urdf,a.entry)
    e=d['end_link']; F=e['frame_a']
    direction=mtv(F['R'],mv(R,a.entry['flange_pin_direction']))
    centre=mtv(F['R'],sub(T,F['t']))
    angle=math.atan2(direction[1],direction[0])
    radius=a.entry['flange_bolt_circle_mm']/2
    def bore(i,r,kind):
        x,y=polar(radius,angle+math.pi*i/4)
        return dict(x=centre[0]+x,y=centre[1]+y,r=r,kind=kind)
    m=e['mount']
    m['outline_xy'],m['pieces_xy'],clock=shape()
    for ch in m['channels']: ch['turn_deg']=clock
    m['pin']=bore(0,3.,'locating dowel')
    m['holes']=[bore(i,4.05,'M6 heat-set insert bore') for i in range(1,8)]
    return d
if __name__=='__main__':
    a=arm_of(edited(),robot_meshes=mesh_dir('kuka_iiwa14'))
    if sys.argv[1:]==['r4']:
        from checker.rule4_coverage.check import check,CHEAP
        r=check(a,settings=CHEAP)
        print('R4',r.verdict,r.codes,r.numbers,'expected PASS')
    else:
        from checker.rule1_builds import check as r1
        from checker.rule2_matches_robot import check as r2
        from checker.rule3_no_extra_reach import check as r3
        from checker.rule5_printable import check as r5
        print('A2/4/6 contacts',[a.stops()[i]['contacts_deg'] for i in (1,3,5)])
        for rule in (r1,r2,r3,r5):
            r=rule(a,r3b_samples=0) if rule==r3 else rule(a)
            print('R',r.rule,r.verdict,r.codes,'expected PASS []',flush=True)
            if r.codes: print([reason.text for reason in r.reasons],flush=True)
