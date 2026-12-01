"""Run with PYTHONDONTWRITEBYTECODE=1 python3 review_edges.py path/to/export."""
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(sys.argv[1]).resolve()))
from checker.common.robot_models import mesh_dir
from checker.common.testing import arm_of, stored_arm, stored_dump
from checker.rule3_no_extra_reach import check
from checker.rule3_no_extra_reach.tests.test_check import YAM_ROBOT_ONLY_POSE_DEG

d = stored_dump('kinova_gen3')
d['modules'][3]['label'] = 'A2'
d['links'][3]['stop_block'] = None
r = check(arm_of(d))
print('Duplicate A2', r.verdict, r.information['joints'][3]['carrier'])

d = stored_dump('yam', 'gen-v2')
d['links'][3]['stop_block']['r_out'] = 22.04
r = check(arm_of(d))
print('0.99 mm engagement', r.verdict, r.information['joints'][3]['contacts_deg'])

for move in (False, True):
    a = stored_arm('sawyer')
    if move:
        for parent in ('right_l1', 'right_l2', 'right_l4'):
            child = a.urdf.links[parent + '_2']
            collision = child.find('collision')
            child.remove(collision)
            a.urdf.links[parent].append(collision)
    b = check(a, r3b_samples=80).information['3b']
    print('Sawyer same geometry', move, b['robot_also_free'], b['device_collision_free'])

with TemporaryDirectory() as folder:
    for filename in ('base.stl', 'link4.stl'):
        Path(folder, filename).symlink_to(Path(mesh_dir('yam'), filename))
    a = stored_arm('yam', 'gen-v2', robot_meshes=folder)
    robot, source = a.robot_collision()
    b = check(a, r3b_samples=20).information['3b']
    print('Partial YAM mesh', robot.links, robot.collides(YAM_ROBOT_ONLY_POSE_DEG),
          b['computed'], b['robot_also_free'], b['device_collision_free'])
