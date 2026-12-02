"""Run against the 7051a5b export, with that export's path as the argument."""
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(sys.argv[1]).resolve()))
from checker.common.stops import stop_contacts
from checker.common.testing import arm_of, forget_urdf_hash, stored_dump
from checker.rule3_no_extra_reach.check import check


def show(label, d, i, **kw):
    arm = arm_of(d, **kw)
    result = check(arm)
    joint = result.information['joints'][i]
    print(label, result.verdict, result.codes, joint['contacts_deg'], joint['engagement_mm'])
    return arm


d = stored_dump('yam', 'gen-v2')
d['modules'][0]['axis_sign'] = -1
show('Unchanged geometry', d, 0)
sb = d['links'][0]['stop_block']
sb['centre_deg'] = 2 * 348.00225 - sb['centre_deg']
a = show('Mirrored block and reversed sign', d, 0)
print('Physical contacts using measured +1 sign',
      stop_contacts(sb['centre_deg'], sb['half_deg'], 1, a.model.M['joint_stop'], 15.0)[:2])

d = stored_dump('kinova_gen3')
d['modules'][1]['joint'] = 'joint_1'
d['links'][1]['stop_block'] = None
show('Mislabelled unstopped finite joint', d, 1)

d = stored_dump('ur3e')
d['links'][0]['stop_block']['half_deg'] = 0
show('Zero-volume stop', d, 0)

d = stored_dump('yam', 'gen-v2')
d['end_link']['stop_block']['z'] = [-3.6, -1.0]
show('Unattached end stop', d, -1)

d = stored_dump('franka_panda', 'gen-v2')
d['links'][3]['stop_block'].update(centre_deg=138.00225, half_deg=162.5)
a = show('Legal 20 degree travel', d, 3)
print('Measured from -150',
      stop_contacts(138.00225, 162.5, 1, a.model.M['joint_stop'], -150.0)[:2])

d = stored_dump('yam', 'gen-v2')
tree = ET.parse(arm_of(d).urdf_path)
del tree.find(".//joint[@name='joint6']/limit").attrib['upper']
d['end_link']['stop_block'] = None
with tempfile.TemporaryDirectory() as td:
    path = Path(td) / 'robot.urdf'
    tree.write(path)
    show('Revolute joint missing one bound', forget_urdf_hash(d), -1, urdf_path=path)
