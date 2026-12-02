"""Round-4 KUKA iiwa14. Change A2's moving stop_block half_deg to 175
and r_out to 22.04 mm; everything else stays as returned. Default prints
independent all-angle interference lower bounds, the second from BRep
vertices made by the default headless build, and neutral/actual Boolean
volume at the minimum. Pass r4 to run ONLY CHEAP Rule 4 with vendored STL.
"""
from pathlib import Path
import math,sys,subprocess,os
root=Path(__file__).resolve().parents[1]
sys.dont_write_bytecode=True
sys.path.insert(0,str(root))
from checker.common.testing import stored_dump,arm_of
from checker.common.robot_models import mesh_dir
def edited():
    d=stored_dump('kuka_iiwa14','round-4')
    d['links'][1]['stop_block'].update(half_deg=175.,r_out=22.04)
    return d

def run_rule():
    from checker.rule4_coverage.check import check,CHEAP
    a=arm_of(edited(),robot_meshes=mesh_dir('kuka_iiwa14'))
    res=check(a,settings=CHEAP)
    print('R4',res.verdict,res.codes,res.numbers,'expected FAIL jam, zero coverage')

def overlap(a,b):
    span=max(0,a[0]+b[0]-360)
    inner,outer=max(a[1],b[1]),min(a[2],b[2])
    h=min(a[4],b[4])-max(a[3],b[3])
    return span,outer-inner,h,math.radians(span)*(outer*outer-inner*inner)*h/2

def geometry():
    sys.path.insert(0,str(root/'solids'))
    from exosolid import parts as P, geom as G
    from build123d import Axis
    d=edited();m=d['modules'][1];L=d['links'][1];s=L['stop_block'];js=m['joint_stop']
    fixed_src=P.StandInModule(P.module_numbers(d))
    fixed=next(shape for _,kind,_,shape in fixed_src.bodies() if kind=='joint_stop')
    I=([[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],[0.,0.,0.])
    rotor=P.rotor_adds(d['module'],I,L['pad']['r'],None,s)[1]
    neutral_stator=G.sector(js['lo_deg'],js['hi_deg'],js['r_in'],js['r_out'],*js['z'])
    def dimensions(shape):
        # Extract angular span from actual longest circular edge length/radius;
        # endpoints alone cannot distinguish a 350 degree sector from a 10.
        from build123d import GeomType
        spans=[math.degrees(e.length/e.radius) for e in shape.edges() if e.geom_type==GeomType.CIRCLE]
        vs=shape.vertices()
        rs=[math.hypot(v.X,v.Y) for v in vs];zs=[v.Z for v in vs]
        return max(spans),min(rs),max(rs),min(zs),max(zs)
    for tag,stator in [('neutral record',neutral_stator),('headless built',fixed)]:
        ds,dr=dimensions(stator),dimensions(rotor)
        print(tag,'BRep stator and rotor (arc,inner,outer,z0,z1)',tuple(round(v,5) for v in ds),tuple(round(v,5) for v in dr))
        print(tag,'all-angle minimum: %.3f deg, %.3f mm radial, %.3f mm axial, %.6f mm3'%
              overlap(ds,dr))
        # The narrow moving gap lies inside the fixed sector at q=0 for A2.
        for deg in (0,90):
            common=stator.intersect(rotor.rotate(Axis.Z,deg))
            vol=sum(sh.volume for sh in common.solids()) if common is not None else 0
            print(tag, 'direct Boolean at',deg,'deg:',round(vol,6),'mm3')
    a=arm_of(d);print('shared A2 travel state',a.stops()[1]['travel_state'],'expected jammed')
if __name__=='__main__':
    if sys.argv[1:]==['r4']:run_rule()
    elif sys.version_info[:2]==(3,13):geometry()
    else:
        env=dict(os.environ,TMPDIR=str(root/'_review/st_tmp'),XDG_CACHE_HOME=str(root/'_review/st_tmp'),
                 MPLCONFIGDIR=str(root/'_review/st_tmp'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
        sys.exit(subprocess.call([str(root.parent/'venv/bin/python'),'-I','-B',__file__],env=env))
