from pathlib import Path
import tempfile, sys, math, json
D=Path(__file__).resolve().parent
sys.path[:0]=[str(D/'export/fusion_scripts/BuildArm'),str(D/'export/tools/_adsk_stub')]
import sweepgen as s,armgen as g
x="""<robot name="wrist"><link name="base"/><link name="wrist"/><link name="tool"/><joint name="j" type="revolute"><parent link="base"/><child link="wrist"/><origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint><joint name="f" type="fixed"><parent link="wrist"/><child link="tool"/><origin xyz="0 0 0.016" rpy="0 0.5235987756 0"/></joint></robot>"""
with tempfile.TemporaryDirectory(dir=D) as td:
    path=Path(td)/'arm.urdf';path.write_text(x)
    z=s.spec_from_urdf(str(path),['j'],'tool')
    p=s.plan_at(z,{'A1':1},{})
    E=p['end_link'];ft=E['end_mount'];cos=sum(a*b for a,b in zip(ft['face_normal_world'],[t[2] for t in ft['R']]))
    print('refused',E['refused'],'face vs intended deg', math.degrees(math.acos(cos)), 'face offset',E['face_h'])
    from end_review import flat_gap
    print('flat rings', [round(flat_gap(h,E['mount_ring'])-g.HOLE_R,7) for h in ((11.,0.),(0.,11.),(-11.,0.),(0.,-11.))])
