import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
import copy, math
from checker.common.stops import stop_contacts, joint_stops
from checker.common.module import DOC_MODULE
from checker.common.transforms import col, dot
JS = DOC_MODULE['joint_stop']

def measured_sign(arm, i):
    F = arm.model.frames[i]
    return 1 if dot(col(F[0], 2), arm.model.axis[i]) > 0 else -1

print('== sanity: dumped axis_sign equals the measured sign on every stored dump')
import json
keys = [e['key'] for e in json.load(open(DEFAULT_CORPUS))['arms'] if e['key'] != 'denso_hsr065']
bad = 0
for k in keys:
    a = stored_arm(k)
    for i, m in enumerate(a.dump['modules']):
        if int(m['axis_sign']) != measured_sign(a, i) or m['joint'] != a.entry['arm_joints'][i]:
            bad += 1; print('  differs', k, i)
for k in ('yam', 'so101', 'franka_panda'):
    a = stored_arm(k, 'gen-v2')
    for i, m in enumerate(a.dump['modules']):
        if int(m['axis_sign']) != measured_sign(a, i) or m['joint'] != a.entry['arm_joints'][i]:
            bad += 1; print('  differs', k, i)
print('  differences:', bad)

print('== P1: YAM gen-v2, A2 (joint2, 0..210, sign -1): dumped axis_sign flipped, stop mirrored about the joint stop centre')
d = stored_dump('yam', 'gen-v2')
m = (JS['lo_deg'] + JS['hi_deg']) / 2.0
sb = link(d, 'link_A23')['stop_block']
print('  before: sign', d['modules'][1]['axis_sign'], 'centre', sb['centre_deg'])
d['modules'][1]['axis_sign'] = 1
sb['centre_deg'] = 2 * m - sb['centre_deg']
a = arm_of(d, 'yam')
r = judge(a)
show(r, ['A2'])
ms = measured_sign(a, 1)
dn, up, g = stop_contacts(sb['centre_deg'], sb['half_deg'], ms, JS, -105.0)
print('  measured sign of module A2 against the URDF axis:', ms, '-> contacts with it: [%.4f, %.4f]' % (dn, up))

print('== P2: YAM gen-v2, A5 (joint5 +-90): stop narrowed to a +-120 travel; then module A5 relabelled joint6')
d = stored_dump('yam', 'gen-v2')
link(d, 'link_A56')['stop_block']['half_deg'] -= 30.0
r = judge(arm_of(d, 'yam')); show(r, ['A5'])
d['modules'][4]['joint'] = 'joint6'
r = judge(arm_of(d, 'yam')); show(r, ['A5', 'A6'])
