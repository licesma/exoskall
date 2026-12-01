import sys,math,copy
from pathlib import Path
from unittest.mock import patch
from contextlib import redirect_stdout
from io import StringIO
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'export/tools'))
import pair_property_test as pr
import sweepgen
R,t=pr.pair(0,90,32.5,150)
r,fit=sweepgen.spin_check(R,t,26,52)
print('reference route',r['path'],r['u'],r['w'],r.get('roll'),r['pad_r'],fit['spin'],flush=True)
def emit(name,z,R2=R,t2=t,f=fit['spin']):
    ok,bad,_=pr.check(R2,t2,26,z,f)
    print(name,'SURVIVED' if ok else 'CAUGHT',bad[:2],flush=True)
emit('control',r)
def test(name,fun,**kw):
    z=copy.deepcopy(r)
    fun(z)
    emit(name,z,**kw)
def cut(z,at):
    a=z['path'][-1]
    z['path'][-1]=('line',a[1],(at,0,4))
test('cut75',lambda z:cut(z,75))
test('plate displaced transversely 40',lambda z:None,t2=pr.add(t,(0,40,0)))
test('fitted spin sign reversed',lambda z:None,f=-fit['spin'])
test('reflect plate local X',lambda z:z.update(R_t=[[-row[0],row[1],row[2]] for row in z['R_t']]))
test('moving physical rotor radius to 5',lambda z:z.update(pad_r=5.0))
test('returned width 0.2 instead of 52',lambda z:z.update(width=.2))
def jump(z):
    # Same flat centreline as the control, with an instantaneous 80 degree
    # step in the cross-section at stations 60 and 90, away from both pads.
    pts=[(x,0.,4.) for x in [0.,60.,90.,150.]]
    z.update(path=[('line',a,b) for a,b in zip(pts,pts[1:])],
             roll=[(0.,0.),(math.radians(80),)*2,(0.,0.)])
test('interior 80 deg orientation jumps',jump)
