from bench import *
from tempfile import TemporaryDirectory
with TemporaryDirectory(dir=src) as tmp:
    u=pathlib.Path(tmp)/'single.urdf'
    u.write_text('<robot name="one"><link name="base"/><link name="rotor"/><joint name="j" type="revolute"><parent link="base"/><child link="rotor"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>')
    d=s.plan_robot(str(u),['j'],'typo-does-not-exist',budget_s=1)
    print(d['arm_joints'],d['end_link']['status'],d['end_mount']['link'],d['end_mount']['t'],d['coverage']['share'],json.loads(json.dumps(d))==d)
