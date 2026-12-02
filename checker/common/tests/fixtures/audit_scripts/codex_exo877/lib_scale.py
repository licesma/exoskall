"""Base gen-v2 YAM dump. Stamped with the SHA of the same URDF after the only URDF
edit 'scale="1 1 1"' -> 'scale="1 1"' on the base mesh. Collision geometry alone is
malformed. Compare production --rules 3 on this file with and without vendored meshes.
"""
from pathlib import Path
import tempfile,sys
sys.dont_write_bytecode=True
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
from checker.common.testing import stored_arm, stored_dump, arm_of, judged_against
from checker.common.robot_models import mesh_dir
from checker.run import check_arm
a=stored_arm('yam','gen-v2')
with tempfile.TemporaryDirectory(dir=root/'_review') as d:
    u=Path(d)/'a.urdf'
    text=Path(a.urdf_path).read_text()
    assert text.count('filename="assets/base.stl" scale="1 1 1"')==1
    u.write_text(text.replace('filename="assets/base.stl" scale="1 1 1"','filename="assets/base.stl" scale="1 1"'))
    for meshes in (None,mesh_dir('yam')):
        arm=arm_of(judged_against(stored_dump('yam','gen-v2'),str(u)),urdf_path=str(u),robot_meshes=meshes)
        card=check_arm(arm,rule_numbers=[3])
        row=card['rules']['3']
        print('meshes',bool(meshes),'actual',row['verdict'],row.get('error'),[r['code'] for r in row.get('reasons',[])],
              'expected pass, codes [], 3b unavailable')
