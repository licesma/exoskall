from bench import *
import tempfile
with tempfile.TemporaryDirectory(dir=src) as tmp:
    u=pathlib.Path(tmp)/'offset.urdf'
    u.write_text("""<robot name="offset"><link name="base"/><link name="rotor"/><link name="tool"/>
    <joint name="joint1" type="revolute"><parent link="base"/><child link="rotor"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
    <joint name="tip" type="fixed"><parent link="rotor"/><child link="tool"/><origin xyz=".030 0 0"/></joint></robot>""")
    spec=s.spec_from_urdf(str(u),['joint1'],'tool')
    p=s.plan_arm(spec,budget_s=120)
    print('taken',p['search']['taken_key'],'end refusal',p['end_link']['refused'],'coverage',p['coverage']['share'],'combos',p['search']['quick'],p['search']['full'],'sec',p['search']['cpu_s'])
