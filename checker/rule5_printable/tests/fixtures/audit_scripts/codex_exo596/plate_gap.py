from bench import *
import rangegate as RG, math
sys.path.insert(0,'/tmp/exo573_review/scratch')
import lin,geom
p=pickle.loads((src/'results/yam-claim.pkl').read_bytes());candidates=[]
for L in p['links']:
    F=RG._frame_mm(p,L['a']);r=L['route'];G=lin.tmul(F,(r.get('R_t') or r['R_b'],r['numbers']['t_ab']));Gi=lin.tinv(G)
    B=RG._frame_mm(p,L['b']);Bi=lin.tinv(B);BM=lin.tmul(Bi,G)
    poly=geom.outline_points(r['flange'],0.4)
    pieces=RG._plate_wedges(L['name'],F,r)
    polys=[geom.hull2d([lin.tapply(Gi,v)[:2] for v in s0.pts]) for s0 in pieces]
    def d2seg(p,a,b):
        dx,dy=b[0]-a[0],b[1]-a[1];l=dx*dx+dy*dy
        f=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/l)) if l else 0
        return math.hypot(p[0]-a[0]-dx*f,p[1]-a[1]-dy*f)
    for deg in range(-180,180,20):
        for off in [-.4,-.2,-.1,0,.1,.2,.4]:
            h=math.radians(deg+off)
            for rad in range(16,61,2):
                pt=(rad*math.cos(h),rad*math.sin(h))
                if not geom.point_in_poly(pt,poly):continue
                if any(geom.point_in_poly(pt,p0) for p0 in polys):continue
                bv=lin.tapply(BM,pt+(-28.5,))
                x,y=bv[:2]
                if -10.5<x<10.5 and -10<y<25:continue
                if any(math.hypot(x-x0,y-y0)<4 for x0,y0 in ((19.25,0),(-19.25,0),(0,-19.25))):continue
                gap=min(d2seg(pt,a,b) for p0 in polys for a,b in zip(p0,p0[1:]+p0[:1]))
                inside=min(d2seg(pt,a,b) for a,b in zip(poly,poly[1:]+poly[:1]))
                if gap>0 and inside>.2:candidates.append((min(gap,inside),L['name'],pt,bv,gap,inside))
print(max(candidates,default=None))
