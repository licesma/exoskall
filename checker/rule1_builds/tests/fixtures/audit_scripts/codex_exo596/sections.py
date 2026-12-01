from bench import s
import math
def err(a,b):
    return math.degrees(math.acos(min(1,abs(sum(i*j for i,j in zip(a,b))))))
p=[]
theta=math.radians(60)
s._level_change(p,(0,0,4),(math.cos(theta),math.sin(theta)),60,15)
want=(-math.cos(theta),-math.sin(theta),0)
for seg,point in [(p[0],p[0][3]),(p[1],p[1][1]),(p[2],p[2][1])]:
    _,normal=s._seg_frame(seg, point)
    print(seg[0],normal,'error_deg',err(want,normal))

# Footprints on the real outline, as opposed to the wedges inside the proxy.
import rangegate as rg
from math import sin,cos,pi
g=s.g
F=rg.IDENT
circle=[('arc',(26.,0.),(26/2**.5,26/2**.5),(0.,26.),(0.,0.),26.)]
def rotate(p,i):
    x,y=p
    for _ in range(i):x,y=-y,x
    return (x,y)
base=circle[0]
segs=[('arc',rotate(base[1],i),rotate(base[2],i),rotate(base[3],i),(0.,0.),26.) for i in range(4)]
fake={'flange':segs,'R_b':F[0], 'numbers':{'t_ab':(0.,0.,0.)}}
wedges=rg._plate_wedges('p',F,fake)
# At an intermediate ray missed by one angular bucket, show finite-volume intersection vs every wedge.
for deg in (19.95,20,20.05,39.95,40,40.05):
    phi=math.radians(deg)
    c=(21*math.cos(phi),21*math.sin(phi),0)
    test=rg.Cyl('probe',c,(0,0,1),-29,-28,.02)
    print('solid plate',deg,21,'hit',any(rg.intersect(test,F,w,F) for w in wedges))
