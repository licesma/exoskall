"""Collision test on available YAM meshes. Non-neighbouring links, binary STL triangles,
double-sided segment/triangle intersections accelerated by triangle AABB trees. Link mesh
poses come straight from visual URDF origins. No removal of pre-existing contacts."""
import math,struct,xml.etree.ElementTree as ET
from pathlib import Path
import lin
from lin import add,sub,dot,cross,mul,tapply,tmul,norm,tinv
class Node:
    __slots__='c','r','vol','children','tris'
    def __init__(self,triangles):
        low=[min(t[2][i] for t in triangles) for i in range(3)]
        hi=[max(t[3][i] for t in triangles) for i in range(3)]
        self.c=tuple((a+b)/2 for a,b in zip(low,hi));self.r=tuple((a-b)/2 for a,b in zip(hi,low))
        self.vol=sum(x*x for x in self.r);self.children=self.tris=None
        if len(triangles)<=8:
            self.tris=[item[0] for item in triangles];return
        d=max(range(3),key=lambda i: self.r[i]);triangles.sort(key=lambda t:t[1][d]);m=len(triangles)//2
        self.children=(Node(triangles[:m]),Node(triangles[m:]))
def inside_tri_seg(a,delta,v0,e1,e2):
    h=cross(delta,e2);det=dot(e1,h)
    if abs(det)<1e-10:return False
    rd=1/det
    s=sub(a,v0);u=dot(s,h)*rd
    if not 0<=u<=1:return False
    k=cross(s,e1);v=dot(delta,k)*rd
    if v<0 or u+v>1:return False
    return 0<=dot(e2,k)*rd<=1
def tricross(A,B):
    a,b,c=A;d,e,f=B;e1=sub(e,d);e2=sub(f,d)
    n=cross(e1,e2);s=dot(n,sub(a,d));t=dot(n,sub(b,d));u=dot(n,sub(c,d))
    if (s>0 and t>0 and u>0) or (s<0 and t<0 and u<0):return False
    a1=sub(b,a);a2=sub(c,a);n=cross(a1,a2)
    s=dot(n,sub(d,a));t=dot(n,sub(e,a));u=dot(n,sub(f,a))
    if (s>0 and t>0 and u>0) or (s<0 and t<0 and u<0):return False
    return (inside_tri_seg(a,a1,d,e1,e2) or inside_tri_seg(b,sub(c,b),d,e1,e2) or inside_tri_seg(c,sub(a,c),d,e1,e2) or inside_tri_seg(d,e1,a,a1,a2) or inside_tri_seg(e,sub(f,e),a,a1,a2) or inside_tri_seg(f,sub(d,f),a,a1,a2))
class Robot:
    def __init__(self,dirname,arm):
        self.arm=arm;xml=ET.parse(arm.urdf_path);self.trees=[];self.counts=[]
        lnames=[arm.urdf.joints[arm.names[0]]['parent']]+[arm.urdf.joints[n]['child'] for n in arm.names]
        panda=arm.plan['key']=='franka_panda'
        if panda:
            lnames+=['panda_hand','panda_leftfinger','panda_rightfinger']
            sr=ET.parse(Path(dirname).parents[1]/'srdf/panda.srdf')
            excluded={frozenset((x.get('link1'),x.get('link2'))) for x in sr.findall('disable_collisions')}
        else:
            excluded={frozenset((a,b)) for a,b in zip(lnames,lnames[1:])}
        self.pairs=[(i,j) for i in range(len(lnames)) for j in range(i+1,len(lnames)) if frozenset((lnames[i],lnames[j])) not in excluded and not (panda and i>=arm.nj and j>=arm.nj)]
        self.names=lnames;self.last_pair=None
        self.extra=[]
        for i,nm in enumerate(lnames):
            if i>arm.nj:
                T=arm.urdf.fk(arm.urdf.by_child[nm])[3]
                self.extra.append(tmul(tinv(arm.T0[-1]),(T[0],mul(T[1],1000))))
            link=xml.find(f"link[@name='{nm}']");tri=[]
            for vis in link.findall('collision' if panda else 'visual'):
                shape=vis.find('geometry')[0]
                o=vis.find('origin')
                vs=lambda k: tuple(float(x) for x in (o.get(k,'0 0 0') if o is not None else '0 0 0').split())
                T=(lin.rpy(*vs('rpy')),mul(vs('xyz'),1000))
                verts=[]
                if shape.tag=='mesh':
                    path=Path(dirname)/Path(shape.get('filename')).name
                    if not path.is_file():continue
                    blob=path.read_bytes()
                    for k in range(struct.unpack_from('<I',blob,80)[0]):
                        f=struct.unpack_from('<12f',blob,84+50*k);verts.append(tuple(mul(f[h:h+3],1000) for h in (3,6,9)))
                elif shape.tag=='box':
                    half=[float(x)*500 for x in shape.get('size').split()]
                    for d in range(3):
                        for sign in (-1,1):
                            corners=[]
                            for h,k in ((-1,-1),(-1,1),(1,1),(1,-1)):
                                corner=[0.0]*3;corner[d]=sign*half[d];corner[(d+1)%3]=h*half[(d+1)%3];corner[(d+2)%3]=k*half[(d+2)%3];corners.append(tuple(corner))
                            verts.extend([(corners[0],corners[1],corners[2]),(corners[0],corners[2],corners[3])])
                for raw in verts:
                    v=tuple(tapply(T,x) for x in raw);c=mul(add(add(*v[:2]),v[2]),1/3);lo=tuple(map(min,zip(*v)));hi=tuple(map(max,zip(*v)))
                    if norm(cross(sub(v[0],v[1]),sub(v[0],v[2])))>1e-8:tri.append((v,c,lo,hi))
            self.counts.append(len(tri));self.trees.append(Node(tri) if tri else None)
    def collides(self,q):
        frames=self.arm.link_frames(q)
        last=frames[-1]
        frames += [tmul(last,t) for t in self.extra]
        for i,j in self.pairs:
                A,B=self.trees[i],self.trees[j]
                if A is None or B is None:continue
                X=tmul(tinv(frames[i]),frames[j]);R=tuple(tuple(map(abs,row)) for row in X[0]);bb={};tris={};todo=[(A,B)]
                while todo:
                    a,b=todo.pop()
                    if b not in bb:bb[b]=(tapply(X,b.c),lin.mv(R,b.r))
                    c,r=bb[b]
                    if any(abs(a.c[k]-c[k])>a.r[k]+r[k]+1e-8 for k in range(3)):continue
                    if a.children and (not b.children or a.vol>b.vol):todo.extend((h,b) for h in a.children);continue
                    if b.children:todo.extend((a,h) for h in b.children);continue
                    if b not in tris:tris[b]=[tuple(tapply(X,v) for v in t) for t in b.tris]
                    for u in a.tris:
                        if any(tricross(u,t) for t in tris[b]):
                            self.last_pair=(self.names[i],self.names[j]);return True
        return False
