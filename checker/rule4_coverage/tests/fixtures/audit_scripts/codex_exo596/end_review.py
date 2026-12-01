"""Independent URDF FK, measured stator mesh, angular contact and gripper probes. Usage python3 end_review.py [plan.json ...]."""
import json, math, os, random, sys, zipfile
from itertools import product
from pathlib import Path
import xml.etree.ElementTree as X
W = Path(__file__).resolve().parent
REPO = W/'export'
corpus={e['key']:e for e in json.loads((REPO/'arms/corpus.json').read_text())['arms']}
rad=math.radians
deg=math.degrees
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def plus(a,b):return tuple(x+y for x,y in zip(a,b))
def minus(a,b):return tuple(x-y for x,y in zip(a,b))
def mv(A,b):return tuple(dot(a,b) for a in A)
def mm(A,B):return tuple(tuple(dot(a,b) for b in zip(*B)) for a in A)
def Trans(A):return tuple(zip(*A))
def compose(a,b):return mm(a[0],b[0]),plus(mv(a[0],b[1]),a[1])
def inv(T):return Trans(T[0]),mv(Trans(T[0]),[-x for x in T[1]])
def point(T,p):return plus(mv(T[0],p),T[1])
ident=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))
zero=(0.,0.,0.)
def rotation(a,t):
    x,y,z=a
    c,s=math.cos(t),math.sin(t)
    v=1-c
    return ((c+x*x*v, x*y*v-z*s,x*z*v+y*s),(y*x*v+z*s,c+y*y*v,y*z*v-x*s),(z*x*v-y*s,z*y*v+x*s,c+z*z*v))
def dist(a,b):return math.dist(a,b)
def ang(a,b):return deg(math.acos(max(-1.,min(1.,dot(a,b)))))
def section(P):
    return [tuple(map(float,P.get(n,'0 0 0').split())) for n in ('xyz','rpy')]
def rot_rpy(r):
    return mm(mm(rotation((0,0,1),r[2]),rotation((0,1,0),r[1])),rotation((1,0,0),r[0]))
def ur_model(e):
    J={}
    for x in X.parse(REPO/e['urdf']).getroot().findall('joint'):
        o=x.find('origin'); p,r=(zero,zero) if o is None else section(o)
        a=x.find('axis')
        axis=tuple(map(float,a.get('xyz').split())) if a is not None else (1,0,0)
        J[x.find('child').get('link')]=(x.get('name'),x.find('parent').get('link'),(rot_rpy(r),tuple(1000*v for v in p)),axis,x.find('limit'))
    def chain(link,q):
        if link not in J:return ident,zero
        name,parent,static,axis,_=J[link]
        t=compose(chain(parent,q),static)
        return compose(t,(rotation(axis,q[name]),zero)) if name in q else t
    return J,chain
def angstop_interval(mid,half,s,ul,uh,s0,s1):
    # delta=forbidden if rotating sector lies between these two extrema.
    low=s0-mid-half
    high=s1-mid+half
    expected=(ul+uh)/2
    candidates=[]
    for turn in range(-5,6):
        a,b=sorted(((high+360*turn)/s,(low+360*(turn+1))/s))
        if a < expected < b:candidates.append((a,b))
    return candidates[0]
def flat_gap(h,P):
    d=1e30
    for a,b in zip(P,P[1:]+P[:1]):
        u,v=b[0]-a[0],b[1]-a[1]
        if u*u+v*v>1e-20:
            t=min(1,max(0,((h[0]-a[0])*u+(h[1]-a[1])*v)/(u*u+v*v)))
            d=min(d,math.hypot(h[0]-a[0]-t*u,h[1]-a[1]-t*v))
    return d
def f6(x): return [round(i,6) for i in x]
Z=zipfile.ZipFile(REPO/'parts/stator.3mf')
vs=[(float(t.get('x')),float(t.get('y')),float(t.get('z'))-7.5) for t in X.fromstring(Z.read('3D/3dmodel.model')).findall('.//{*}vertex')]
top=[v for v in vs if v[2]>-3.99999]
SLO,SHI=map(lambda f:f(deg(math.atan2(y,x)) for x,y,z in top),(min,max))
print('measured stator s0,s1 r0,r1 z0,z1',f6((SLO,SHI,min(math.hypot(x,y) for x,y,z in top),max(math.hypot(x,y) for x,y,z in top),-4,max(z for x,y,z in top))))
def check(file):
    d=json.load(open(file));e=corpus[d['key']]; J,fk=ur_model(e);mods=d['modules']; E=d['end_link']; F=d['end_mount']; print('\n',file,d['key']);rows={j[0]:(c,j) for c,j in J.items()}
    labs=[m['label'] for m in mods]; arm=e['arm_joints']; tip=e.get('flange_link') or e['tip_link']
    # Choose real outward convention, +Z on Panda/YAM, +X flange (tool0 +Z) on UR, -Z SO101 points toward its fixed tool center.
    box_axes = {'yam':ident, 'franka_panda':ident,'ur5e':rot_rpy((math.pi/2,0,math.pi/2)), 'so101':rot_rpy((0,math.pi,0))}[d['key']]
    ref=fk(tip,{})
    Rerr=mm(Trans(ref[0]),F['R'])
    rotation_diff=deg(math.acos(max(-1.,min(1.,(sum(Rerr[i][i] for i in range(3))-1)/2))))
    flange_normal=Trans(mm(ref[0],box_axes))[2]
    print('nominal mount FK mm,deg; material face normal deg; actual axial height',dist(ref[1],F['t']),rotation_diff,ang(F['face_normal'],flange_normal),E['mount']['z'][-1])
    face_centre=point((E['frame_a']['R'],E['frame_a']['t']),(0.,0.,E['mount']['z'][-1]))
    print('physical centre/declared origin offset mm',dist(ref[1],face_centre))
    print('tool enters own mount on centreline',dot(F['face_normal'],flange_normal)<-.9999)
    # z+ top face in the uncut pad; planner rule measures ring past M3 throughhole edge on upper pad face.
    poly=E['mount']['outline_xy']; print('upper face nominal ring from hole edge (mm)',f6(tuple(flat_gap(h,poly)-1.6 for h in ((11.,0.),(0.,11.),(-11.,0.),(0.,-11.)))))
    stops={L['a']:L.get('stop_block') for L in d['links'] if L['status']=='planned'}; stops[E['a']]=E['stop_block'] if E['status']=='planned' else None
    ranges=[]; urb=[]; joints_local=[];err=[]
    for i,m in enumerate(mods):
        name=arm[i];c,j=rows[name]
        R,p=fk(c,{})
        axis=mv(R,j[3]); tdelta=minus(m['t'],p); dis=math.sqrt(max(0,dot(tdelta,tdelta)-dot(tdelta,axis)**2))
        local=compose(inv((R,p)),(m['R'],m['t']));joints_local.append(local)
        err.append((dis,ang(mv(m['R'],(0,0,m['axis_sign'])),axis)))
        lim=j[-1]; ul,uh=[deg(float(lim.get(l))) for l in ('lower','upper')]
        urb.append((ul,uh));st=stops.get(m['label']); 
        if st:
            gl,gh=angstop_interval(st['centre_deg'],st['half_deg'],m['axis_sign'],ul,uh,SLO,SHI)
            print(name,'contact deg',f6((gl,gh)), 'URDF deg',f6((ul,uh)),'overlap mm',round(min(st['r_out'],27)-max(st['r_in'],21.0499983),6),round(min(st['z'][1],-.4)-max(st['z'][0],-4),6))
        else:
            mr=(ul+uh)/2;span=min(uh-ul,330.0);gl,gh=mr-span/2,mr+span/2;print(name,'missing carrier, use intended cap for box')
        ranges.append((max(gl,ul)+1e-5,min(gh,uh)-1e-5))
    print('worst axis mm,deg',f6(tuple(map(max,zip(*err)))))
    # At each pose transform the actual 3MF vertices of each stator and points on printed
    # actuated screw heads to the hypothetical gripper. A point strictly in the box is a
    # positive witness, independent of the generator's gate. Accept cleanly mated face only.
    # Build immutable local clouds; 65 actual mesh vertices on all heights incl stop, and true screw head solid points.
    xyz=vs[::max(1,len(vs)//72)]+top[::3]
    screwp=[(11*math.cos(rad(a)),11*math.sin(rad(a)),7.5) for a in (0,90,180,270)]
    box=(30,40,100)
    curves={}
    for L in d['links']:
        if L['status']!='planned':continue
        # Interior samples of a straight swept ribbon. Stay clear of end holes by
        # sampling only segments wholly clear of either module's projected radius.
        i=labs.index(L['a']); m=mods[i]; mod_inv=inv((m['R'],m['t']))
        cloud=[];width=L['section']['width'];h=L['section']['thickness']
        for l in L['centre_line']:
            if l['type']!='line':continue
            v=minus(l['p1'],l['p0']);ll=math.sqrt(dot(v,v))
            if ll<1e-7:continue
            tangent=tuple(k/ll for k in v)
            n=l['n0']; x,y,z=tangent;a,b,c=n
            w=(y*c-z*b,z*a-x*c,x*b-y*a)
            for npt in range(1, max(2,1+int(ll/12))):
                f=npt/max(2,1+int(ll/12));mid=plus(l['p0'],tuple(f*k for k in v))
                for side in [-.8,0,.8]:
                    pt=plus(mid,tuple(side*width/2*k for k in w))
                    # Avoid all subtraction and interfaces near either module.
                    if all(math.dist(pt,mods[ii]['t'])>65 for ii in (i,i+1)):
                        cloud.append(point(mod_inv,pt))
        if cloud:curves[i]=cloud
    def sample(vals):
        q={n:rad(v) for n,v in zip(arm,vals)}
        B=compose(fk(tip,q),(box_axes,zero)); ib=inv(B)
        for i,m in enumerate(mods):
            child,j=rows[arm[i]]
            R,p=fk(child,q); orient=compose(ib,compose((R,p),joints_local[i]))
            pre=compose(orient,(rotation((0,0,1),-m['axis_sign']*q[arm[i]]),zero))
            # only solid stator vertices and installed rotor screw head centres.
            groups=[('stator.3mf',pre,xyz,40)]
            if i+1 < len(mods) and stops.get(m['label']):groups.append(('rotor head',orient,screwp,18))
            if i in curves:
                pts=curves[i];groups.append(('straight ribbon',orient,pts,max(math.sqrt(dot(p,p)) for p in pts)))
            for kind,T,pts,bound in groups:
                x,y,z=T[1]
                if abs(x)>box[0]+bound or abs(y)>box[1]+bound or not -bound<z<box[2]+bound:continue
                for pt in pts:
                    x,y,z=point(T,pt); inside=min(box[0]-abs(x),box[1]-abs(y),z,box[2]-z)
                    if inside>0.1:return m['label'],kind,f6(pt),round(inside,3)
        return None
    if os.environ.get('END_Q'):
        for vals in json.loads(os.environ['END_Q']):
            assert all(lo<=v<=hi for v,(lo,hi) in zip(vals,ranges))
            print('specific pose',vals,sample(vals))
        return
    home=[max(a,min(b,0)) for a,b in ranges]
    sw=[home[:-1]+[min(ranges[-1][1],ranges[-1][0]+5*i)] for i in range(2+int((ranges[-1][1]-ranges[-1][0])/5))]
    cnt=0; ex=None
    if os.environ.get('END_FAST'):
        sw=[home]  # one lightweight reference-point check, no range sweep
    for q in sw:
        hit=sample(q)
        if hit:cnt+=1;ex=ex or (f6(q),hit)
    print('last-joint only: hit/poses',cnt,len(sw),'example',ex)
    rnd=random.Random(78);cnt=0;ex=None
    sample_n=int(os.environ.get('END_N','512'))
    for i in range(sample_n):
        q=[rnd.uniform(a,b) for a,b in ranges]
        hit=sample(q)
        if hit:cnt+=1;ex=ex or (f6(q),hit)
    print('all-joint: hit/poses',cnt,sample_n,'example',ex)
    rowsfile=Path(file).with_suffix('.pose.rows.json')
    if rowsfile.exists() and e['key']=='yam':
        classified=json.load(open(rowsfile)); rd=random.Random(578)
        nh,ncheck=0,0;ex=None
        for row in classified:
            v=[rd.uniform(lo,hi) for lo,hi in urb]
            if row['robot_hit'] or row['result']!='same':continue
            ncheck+=1;h=sample(v)
            if h:nh+=1;ex=ex or (row['i'],f6(v),h)
        print('shared samples contacting hypothetical tool within independently accepted same-q / robot proxy free',nh,ncheck, 'example',ex)
if __name__=='__main__':
    for f in sys.argv[1:]:check(f)
