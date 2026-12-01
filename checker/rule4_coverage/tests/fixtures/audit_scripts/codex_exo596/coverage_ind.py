"""Independent pose comparison, EXO-578. Run python3 serial.py coverage_ind.py results/xxx.pkl 600.
Target: seed 578, original ordered URDF joint intervals. FK includes intervening fixed joints.
Device: measured signed module axes and end flange, stopped ranges from the physical sector angles.
Geometry: independent EXO-573 SAT, new plate clipping, screws, mount lobes, and broadphase.
YAM robot: six available visual STL triangle meshes, gripper missing. Panda: pinned collision meshes, fingers at zero and SRDF exclusions.
Counts include alternate configurations confirmed by pose FK, separate by connectedness and conditioning.
"""
import math,random,sys,pathlib,pickle,json,collections,time
from itertools import product, combinations
work=pathlib.Path(__file__).resolve().parent
sys.path.extend([str(work/'export/fusion_scripts/BuildArm'),str(work/'export/tools/_adsk_stub')])  # unpickle generator's section record
sys.path.insert(0,'/tmp/exo573_review/scratch')
import mybodies,geom,lin,robotproxy
from lin import add,sub,mv,mm,tr,tmul,tinv,tapply,dot,cross,mul,norm,unit,I3,TID
from functools import lru_cache
def clip(poly,a,b,d):
    if not poly:return []
    out=[];old=poly[-1];v=a*old[0]+b*old[1]-d
    for pt in poly:
        s=a*pt[0]+b*pt[1]-d
        if (v<0)!=(s<0):
            f=v/(v-s)
            out.append((old[0]+(pt[0]-old[0])*f,old[1]+(pt[1]-old[1])*f))
        if s<=0:out.append(pt)
        old,v=pt,s
    return out
class Arm(mybodies.Arm):
    def _build(self,piece):
        super()._build(piece)
        normals = (0,90,180,270)
        def screws(i,F,name,locs,r,z0,z1):
            for deg in locs:
                a=math.radians(deg)
                T=tmul(F,(I3,(r*math.cos(a),r*math.sin(a),0.0)))
                self.bodies[i].append(geom.cylinder(name,T,2.75,z0,z1,12))
        for k,l in enumerate(self.plan['links']):
            if 'route' in l:
                screws(k+1,self.frame(l['a']),l['a']+'.head',normals,11,6,9)
                screws(k+1,self.frame(l['b']),l['name']+'.head',(0,180,270),19.25,-35.5,-32.5)
        E=self.plan['end_link'];k=self.nj
        if E and not E['refused']:
            F=self.frame(self.order[-1]);sb=E['stop'];lab=E['a']
            self.bodies[k].append(geom.cylinder(lab+'.pad',F,E['pad_r'],*E['pad_z']))
            if sb:self.bodies[k]+=mybodies.sector(lab+'.lstop',F,sb['stop_angle']-sb['stop_half'],sb['stop_angle']+sb['stop_half'],20,E['pad_r'],-sb['stop_h'],0)
            screws(k,F,lab+'.head',normals,11,6,9)
            self.bodies[k]+=[geom.prism(lab+'.mount',F,geom.hull2d(pc),*E['mount_z']) for pc in E['mount_pieces']]
    def _plate(self,name,F,L,route):
        # Clip the through opening, given in module B coordinates. Sampling every 1 mm.
        G=tmul(F,(route.get('R_t') or route['R_b'],L['t_ab']))
        B=self.frame(L['b']);proj=tmul(tinv(B),G)
        zs=(-32.5,-24.5); rect=(-10.1,10.1,-9.6,24.6)
        poly=geom.outline_points(route['flange'],1)
        cuts=[]
        for i in (0,1):
            a,b,c=proj[0][i];p=proj[1][i]
            lo,hi=rect[2*i:2*i+2]
            cuts += [(a,b,max(lo-p-c*z for z in zs)),(-a,-b,max(-hi+p+c*z for z in zs))]
        xs,ys=zip(*poly); out=[]
        for x in range(math.floor(min(xs)),math.ceil(max(xs)),20):
            slab=clip(clip(poly,1,0,x+20),-1,0,-x)
            for y in range(math.floor(min(ys)),math.ceil(max(ys)),20):
                tile=clip(clip(slab,0,1,y+20),0,-1,-y)
                for a,b,d in cuts:
                    subpoly=geom.hull2d(clip(tile,a,b,d))
                    if len(subpoly)>=3:out.append(geom.prism(name+'.plate',G,subpoly,*zs))
        return out
    def excluded(self,i,a,j,b):
        return super().excluded(i,a,j,b) or j==i+1 and b.name==self.order[i]+'.head' and a.name.split('.')[0]==self.order[i]
    def device_motion(self,q,withjac=False):
        R,t=TID;J=[]
        for (ax,orig),v in zip(self.axes,q):
            if withjac:J.append((mv(R,ax),add(mv(R,orig),t)))
            U=lin.rot_axis(ax,v);delta=sub(orig,mv(U,orig))
            t=add(mv(R,delta),t);R=mm(R,U)
        return tmul((R,t),self.end),J
    def robot_flange(self,q):
        return tmul(self.link_frames(q)[-1],self.flange_rel)
    def clear(self,q):
        Ms=self.motions(q)
        for i,j in self.pairs:
            X=tmul(tinv(Ms[i]),Ms[j])
            if norm(sub(tapply(X,self.bs[j][0]),self.bs[i][0]))>self.bs[i][1]+self.bs[j][1]+1: continue
            for b,aa in self.comps[i,j]:
                c=tapply(X,b.c);m=None
                for a in aa:
                    if (c[0]-a.c[0])**2+(c[1]-a.c[1])**2+(c[2]-a.c[2])**2>(a.r+b.r)**2:continue
                    if m is None:m=b.moved(X)
                    if separated(a,m):continue
                    return (a.name,b.name)
        return None
def separated(a,b):
    def apart(n):
        nx,ny,nz=n
        A=[nx*x+ny*y+nz*z for x,y,z in a.verts];B=[nx*x+ny*y+nz*z for x,y,z in b.verts]
        return min(A)>max(B)+1e-8 or min(B)>max(A)+1e-8
    for n in a.normals+b.normals:
        if apart(n):return True
    for u in a.edges:
        for v in b.edges:
            n=cross(u,v)
            if dot(n,n)>1e-12 and apart(n):return True
    return False
def rotvec(a,b):
    M=mm(a,tr(b)); c=max(-1,min(1,(M[0][0]+M[1][1]+M[2][2]-1)/2))
    ang=math.acos(c);v=(M[2][1]-M[1][2],M[0][2]-M[2][0],M[1][0]-M[0][1])
    return (mul(v,ang/norm(v)) if norm(v)>1e-12 else (0,0,0)),ang
def err(a,b):
    return norm(sub(a[1],b[1])),math.degrees(rotvec(a[0],b[0])[1])
def solve(A,b):
    n=len(b);M=[list(x)+[y] for x,y in zip(A,b)]
    for k in range(n):
        h=max(range(k,n),key=lambda i:abs(M[i][k]));M[k],M[h]=M[h],M[k]
        if abs(M[k][k])<1e-8:return
        for r in range(k+1,n):
            f=M[r][k]/M[k][k]
            for j in range(k+1,n+1):M[r][j]-=f*M[k][j]
    out=[0]*n
    for i in reversed(range(n)):out[i]=(M[i][-1]-sum(M[i][k]*out[k] for k in range(i+1,n)))/M[i][i]
    return out
def ik(a,q,T,dev,iterations=30):
    for n in range(iterations):
        Td,J=a.device_motion(q,True)
        e,ang=rotvec(T[0],Td[0]);d=sub(T[1],Td[1])
        if norm(d)<=1 and ang<=math.radians(.5):return q
        jac=[cross(z,sub(Td[1],orig))+mul(z,100) for z,orig in J]
        E=d+mul(e,100);H=[[sum(u[k]*v[k] for k in range(6))+(9 if i==j else 0) for j,v in enumerate(jac)] for i,u in enumerate(jac)]
        delta=solve(H,[sum(x*y for x,y in zip(u,E)) for u in jac])
        if delta is None:return None
        step=max(1,max(abs(x) for x in delta)/.5)
        q2=[max(l,min(h,x+y/step)) for (l,h),x,y in zip(dev,q,delta)]
        if max(abs(x-y) for x,y in zip(q,q2))<1e-6:return None
        q=q2
    return None
def stop_iv(p):
    out=[]
    for j in p['joints']:
        label=j['label'];sg=p['signs'][label]
        if j['lower'] is None:out.append((-math.pi,math.pi));continue
        st=p['stops'].get(label)
        if not st:
            out.append((j['lower'],j['upper']));continue
        a,b=160.50225,175.50225
        lo,hi=st['stop_angle']-st['stop_half'],st['stop_angle']+st['stop_half']
        low,high=b-lo,a-hi+360
        likely=math.degrees((j['lower']+j['upper'])/2)*sg
        k=round((likely-(low+high)/2)/360)
        x,y=(low+360*k)*sg,(high+360*k)*sg
        out.append(tuple(math.radians(v) for v in sorted((x,y))))
    return out
def setup(p):
    old=dict(p,frames={k:{'R':v[0],'t':v[1]} for k,v in p['frames'].items()},links=[{k:v for k,v in L.items() if k!='route' or v} for L in p['links']])
    a=Arm(old,p['urdf'],40)
    # independent chain FK with fixed intermediates, device FK uses measured module axes
    a.chain=[];prev=None
    for name in a.names:
        ch=a.urdf.chain_to(name);seg=ch if not prev else ch[ch.index(prev)+1:];F=TID
        for x in seg:
            j=a.urdf.joints[x];F=tmul(F,(lin.rpy(*j['rpy']),mul(j['xyz'],1000)))
        a.chain.append((*F,unit(a.urdf.joints[name]['axis'])));prev=name
    a.base=TID
    em=p['end_link']['end_mount'];a.end=(em['R'],em['t'])
    u=a.urdf.fk(a.urdf.by_child[em['link']])[3];a.flange_rel=tmul(tinv(a.T0[-1]),(u[0],mul(u[1],1000)))
    a.axes=[(mul(lin.col(a.frame(k)[0],2),p['signs'][k]),a.frame(k)[1]) for k in a.order]
    a.pairs=list(combinations(range(a.nj+1),2))
    a.comps={(i,j):[(b,[x for x in a.bodies[i] if not a.excluded(i,x,j,b)]) for b in a.bodies[j]] for i,j in a.pairs}
    return a
def main():
    pp=pathlib.Path(sys.argv[1]);p=pickle.loads(pp.read_bytes());N=int(sys.argv[2]) if len(sys.argv)>2 else 600
    started=time.process_time();seed=int(sys.argv[4]) if len(sys.argv)>4 else 578;maxcpu=float(sys.argv[5]) if len(sys.argv)>5 else math.inf
    tag=pp.stem if seed==578 else pp.stem+'-seed'+str(seed)
    a=setup(p);split=not all(l['route'] for l in p['links']) or p['end_link']['refused']
    from robot_tri import Robot
    meshdirs={'yam':'/tmp/exo535_yam_meshes_dl','franka_panda':'/Users/esteban/repos/uminoid/third_party/pinocchio/models/example-robot-data/robots/panda_description/meshes/collision'}
    robot=Robot(meshdirs[p['key']],a) if p['key'] in meshdirs else None
    cachefile=work/'results/yam-claim.pose.rows.json'
    cached_rows=json.loads(cachefile.read_text()) if p['key']=='yam' and seed==578 and pp.stem!='yam-claim' and cachefile.exists() else []
    dev=stop_iv(p);rd=random.Random(seed);extra=random.Random(595);cnt=collections.Counter();cntf=collections.Counter();hits=collections.Counter();maxerr=[0,0]
    lim=[(j['lower'],j['upper']) if j['lower'] is not None else (-math.pi,math.pi) for j in p['joints']]
    print('BEGIN',pp,'N',N,'disconnected',split,'devdeg',[(round(math.degrees(x),3),round(math.degrees(y),3)) for x,y in dev],flush=True)
    print('static',a.clear([min(hi,max(0,lo)) for lo,hi in lim]),flush=True)
    outrows=[]
    for i in range(N):
        q=[rd.uniform(x,y) for x,y in lim];T=a.robot_flange(q);rb=cached_rows[i]['robot_hit'] if i<len(cached_rows) else bool(robot and robot.collides(q))
        e=err(T,a.device_motion(q)[0]);maxerr=[max(x,y) for x,y in zip(maxerr,e)]
        inside=all(l-1e-7<=v<=h+1e-7 for v,(l,h) in zip(q,dev))
        qs=[v+2*math.pi*round(((l+h)/2-v)/(2*math.pi)) for v,(l,h) in zip(q,dev)]
        ok=all(l-1e-7<=v<=h+1e-7 for v,(l,h) in zip(qs,dev));hit=a.clear(qs) if ok else 'stops'
        if not hit and max(e[0],e[1]/.5)<=1:
            result='same' if inside else 'wrapped'
        else:
            hits[tuple(hit) if isinstance(hit,tuple) else str(hit)]+=1;result='unresolved'
            nseed=int(sys.argv[3]) if len(sys.argv)>3 else (3 if N<=200 else 1)
            # Clamp a periodic solution, local perturbation, random IK seed.
            for j in range(0 if split else nseed):
                guess=([min(h,max(l,v+extra.uniform(-.3,.3))) for v,(l,h) in zip(qs,dev)] if j<2 else [extra.uniform(l,h) for l,h in dev])
                x=ik(a,guess,T,dev)
                if x and not a.clear(x) and (not robot or not robot.collides(x)):
                    assert err(T,a.device_motion(x)[0])[0]<=1.000001 and err(T,a.device_motion(x)[0])[1]<=.500001
                    result='IK';break
        outrows.append({'i':i,'robot_hit':rb,'result':result,'hit':hit})
        cnt[result]+=1
        if not rb:cntf[result]+=1
        if i%100==99: print(i+1,cnt,cntf,flush=True)
        if time.process_time()-started>maxcpu:break
    ans=dict(file=pp.name,n=i+1,cpu=time.process_time()-started,seed=seed,split=split,planner=p.get('coverage',{}).get('share'),counts=cnt,robot_conditioned=cntf,mesh_links=robot.counts if robot else None,commonFKmax=maxerr,top=hits.most_common(6))
    print('RESULT',json.dumps(ans),flush=True)
    pathlib.Path('results/'+tag+'.pose.rows.json').write_text(json.dumps(outrows))
    pathlib.Path('results/'+tag+'.pose.json').write_text(json.dumps(ans,indent=2))
if __name__=='__main__':main()
