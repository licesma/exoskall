from checker.common.testing import arm_of, forget_urdf_hash, stored_arm, stored_dump
from checker.common.transforms import col, dot, rpy
from checker.common.urdf import Urdf
from checker.common.geometry2d import point_in_poly
from checker.rule2_matches_robot.tests.planted import checked
from checker.rule2_matches_robot.tests.test_gripper_mount import drilled_panda
from checker.rule2_matches_robot import check
import math, tempfile, xml.etree.ElementTree as ET
def out(case,r): print(case,r.verdict,r.codes)
d=stored_dump('yam','gen-v2'); m=d['end_link']['mount'];m['z'][0]=20
out('floating mount',checked(d))
d=stored_dump('yam','gen-v2');m=d['end_link']['mount'];m['pieces_xy']=[[]]
out('no material',checked(d))
d=stored_dump('yam','gen-v2');m=d['end_link']['mount'];m['pieces_xy']=[[[30,30],[31,30],[31,31],[30,31]]]
out('pieces elsewhere',checked(d))
d=drilled_panda();m=d['end_link']['mount'];p=(25,0)
print('pin inside actual footprint', any(point_in_poly(p,pc) for pc in m['pieces_xy']))
out('pin in air',checked(d))
d=drilled_panda();m=d['end_link']['mount'];m['pieces_xy']=[[[ -7,-7],[7,-7],[7,7],[-7,7]]];m['outline_xy']=m['pieces_xy'][0]
out('all five features are in air',checked(d))
d=stored_dump('franka_panda','gen-v2');arm=arm_of(d);xml=ET.parse(arm.urdf_path);xml.find("./joint[@name='panda_joint8']/origin").set('rpy','0.5235987755982988 0 0')
with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
 xml.write(f, encoding='utf-8');f.flush()
 d=forget_urdf_hash(d);test=arm_of(d,urdf_path=f.name)
 test.entry['flange_from_tip'].update(rotation=rpy(math.pi/6,0,0),rpy=[math.pi/6,0,0])
 rr=check(test);F=test.urdf.link_frame('panda_link8',{})
 out('physical mount tilted to robot',rr)
 print('angle to physical flange z, angle reported',math.degrees(math.acos(dot(col(F[0],2),col(test.model.frames[-1][0],2)))),rr.numbers['mount_face_to_tool_deg'])
