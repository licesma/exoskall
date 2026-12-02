"""Round-4 iiwa: change only link A2's stop half-width to 160 degrees
and outer radius to 22.04 mm. Its own stator sector is 60 degrees at
r21.05..27. The stops occupy at least 20 degrees of common angle at every
configuration and overlap by 0.99 mm radially and 3.2 mm axially.
Default runs only R4 CHEAP. Pass 'geometry' for just the analytic witness.
"""
from pathlib import Path
import math,sys
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from checker.common.testing import arm_of,stored_dump
from checker.common.robot_models import mesh_dir
def arm():
    d=stored_dump('kuka_iiwa14','round-4')
    d['links'][1]['stop_block'].update(half_deg=160.,r_out=22.04)
    return arm_of(d,robot_meshes=mesh_dir('kuka_iiwa14'))
if __name__=='__main__':
    a=arm()
    row=a.stops()[1]
    js,sb=row['joint_stop'],row['stop_block']
    span=2*sb['half_deg']+js['arc_deg']-360.
    vz=min(js['z'][1],sb['z'][1])-max(js['z'][0],sb['z'][0])
    volume=math.radians(span)/2*(min(js['r_out'],sb['r_out'])**2-max(js['r_in'],sb['r_in'])**2)*vz
    print('Every angle: >= %.4f deg overlap, >= %.5f mm3 interference; state %s'%
          (span,volume,row['travel_state']),flush=True)
    if sys.argv[1:]==['geometry']:
        sys.exit()
    from checker.rule4_coverage.check import check,CHEAP
    r=check(a,settings=CHEAP)
    print('Rule 4',r.verdict,r.codes,r.numbers,'expected FAIL jammed, 0 coverage')
