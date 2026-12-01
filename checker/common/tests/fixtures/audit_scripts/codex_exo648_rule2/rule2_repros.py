"""Run in the pristine export using PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -B ../rule2_repros.py."""
from pathlib import Path
import math
import sys
import tempfile
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path.cwd()))
from checker.common.module import DOC_MODULE
from checker.common.stops import stop_contacts
from checker.common.testing import arm_of, forget_urdf_hash, stored_dump
from checker.common.transforms import col, dot, rpy
from checker.rule2_matches_robot import check
from checker.rule2_matches_robot.tests.planted import checked
from checker.rule2_matches_robot.tests.test_gripper_mount import drilled_panda


def yam():
    return stored_dump('yam', 'gen-v2')


def show(case, dump, expected, observed):
    result = checked(dump)
    print(f'{case}: {result.verdict} {result.codes}; expected {expected}')
    assert result.verdict == observed
    return result


d = yam()
d['end_link']['mount']['z'][0] = 20
show('12 mm air gap above pad', d, 'fail', 'pass')

d = yam()
d['end_link']['mount']['pieces_xy'] = [[]]
show('outline but zero mount primitives', d, 'fail', 'pass')

d = drilled_panda()
m = d['end_link']['mount']
m['outline_xy'] = [[-7, -7], [7, -7], [7, 7], [-7, 7]]
m['pieces_xy'] = [m['outline_xy']]
show('all five bores outside the mount', d, 'fail', 'pass')


def rectangle(x0, y0, x1, y1):
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


d = drilled_panda()
m = d['end_link']['mount']
del m['outline_xy']
m['pieces_xy'] = [rectangle(-32, -32, 32, -4), rectangle(-32, 4, 32, 32),
                  rectangle(-32, -4, -4, 4), rectangle(4, -4, 32, 4)]
show('registered square plate with central opening', d, 'pass', 'fail')

d = stored_dump('franka_panda', 'gen-v2')
xml = ET.parse(arm_of(d).urdf_path)
tilt = math.pi / 6
xml.find("./joint[@name='panda_joint8']/origin").set('rpy', f'{tilt} 0 0')
with tempfile.NamedTemporaryFile(suffix='.urdf') as f:
    xml.write(f, encoding='utf-8')
    f.flush()
    arm = arm_of(forget_urdf_hash(d), urdf_path=f.name)
    arm.entry['flange_from_tip'].update(rotation=rpy(tilt, 0, 0), rpy=[tilt, 0, 0])
    flange = arm.urdf.link_frame('panda_link8', {})[0]
    face = arm.model.frames[-1][0]
    angle = math.degrees(math.acos(dot(col(flange, 2), col(face, 2))))
    result = check(arm)
    print('tilted flange:', result.verdict, 'FK says', angle, 'reported', result.numbers['mount_face_to_tool_deg'])
    assert result.verdict == 'pass' and abs(angle - 30) < 1e-6

d = yam()
d['end_link']['stop_block']['z'] = [-3.6, -1.4]
show('floating last stop', d, 'fail', 'pass')

d = yam()
d['end_link']['stop_block']['half_deg'] = 0
show('zero angular thickness last stop', d, 'fail', 'pass')

d = yam()
d['links'][0]['stop_block'] = None
d['links'][0]['index'] = {'made_up': True}
show('unrecognized inter-joint index', d, 'fail', 'pass')

d = yam()
d['end_link']['index'] = {'angle_deg': 0, 'kind': 'a notch on the pad rim'}
d['end_link']['stop_block']['r_out'] = 20.5
show('notch plus ineffective stop', d, 'pass', 'fail')

d = stored_dump('franka_panda', 'gen-v2')
block = d['links'][3]['stop_block']
block.update(centre_deg=138.00225, half_deg=147.5)
show('reachable contact skipped', d, 'pass', 'fail')
print('actual contacts:', stop_contacts(block['centre_deg'], block['half_deg'], 1,
                                        DOC_MODULE['joint_stop'], -150)[:2])

d = yam()
d['modules'][-1]['label'] = 'A1'
d['end_link']['stop_block'] = None
show('duplicate label credits first stop twice', d, 'fail', 'pass')

d = yam()
d['modules'].pop()
result = show('missing final module', d, 'fail 2a and 2b', 'fail')
print('reported 2b:', result.numbers['encoder_zero_pass'], result.numbers['joints'])

d = yam()
R = d['modules'][-1]['R']
for row in R:
    row[2] += .005 * row[0]
d['end_link']['frame_a']['R'] = R
result = show('tilted nonrigid axis', d, 'fail', 'pass')
print('reported angle:', result.numbers['axes_worst_angle_rad'])

for field, bad in [('pad_t', 999), ('stator_r', 'NaN')]:
    d = yam()
    d['module'][field] = bad
    show('bad module field ' + field, d, 'fail', 'pass')

d = yam()
d['modules'][0]['axis_sign'] = 1.5
show('fractional encoder sign', d, 'fail', 'pass')

for field, expected, exc in [('joint', 'fail', KeyError), ('claim', 'pass', IndexError)]:
    d = yam()
    if field == 'joint':
        d['modules'][0]['joint'] = 'nonexistent'
    else:
        d['end_mount']['t'] = [1, 2]
    try:
        checked(d)
    except exc as e:
        print(field, type(e).__name__, 'expected', expected)
    else:
        raise AssertionError(f'{field} no longer raises {exc.__name__}')

d = stored_dump('franka_panda', 'gen-v2')
d['links'][3]['stop_block'].update(centre_deg=138.00225, half_deg=147.5)
d['planner_stop_windows_deg'] = {'A4': [-175, -125]}
show('same geometry with planner window', d, 'pass', 'pass')

from checker.common.transforms import frame_of
from checker.rule2_matches_robot.tests.planted import frame_record, slide_last_module

d = stored_dump('open_manipulator_x')
frame = frame_of(d['modules'][-1])
d['end_link'] = {
    'name': 'end_A4', 'a': 'A4', 'status': 'planned', 'frame_a': frame_record(frame),
    'pad': {'r': 26, 'z': [0, 8]}, 'stop_block': None,
    'index': {'kind': 'a notch on the pad rim', 'angle_deg': 0},
    'mount': {'pieces_xy': [rectangle(-32, -32, 32, 32)], 'z': [8, 16],
              'holes': [{'x': 25, 'y': 0, 'r': 3}]},
}
slide_last_module(d, col(frame[0], 2), -16)
arm = arm_of(d)
arm.entry['flange_pattern'] = 'ISO 9409-1-50-4-M6'
result = check(arm)
print('one of four bores with unreadable outward sense:', result.verdict, result.codes)
assert result.verdict == 'not checked'
