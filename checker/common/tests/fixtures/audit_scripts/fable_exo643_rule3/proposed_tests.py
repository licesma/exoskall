import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
def j(r, mod):
    return [x for x in r.information['joints'] if x['module'] == mod][0]
print('== tolerance boundary (YAM gen-v0 link_45, joint4 -97..90, sign', stored_dump('yam')['modules'][3]['axis_sign'], ')')
for delta in (5e-7, 2e-6, -5e-7, -2e-6):
    d = stored_dump('yam'); link(d, 'link_45')['stop_block']['centre_deg'] += delta
    a4 = j(judge(arm_of(d, 'yam')), 'A4')
    print('   turned %+.0e deg: overtravel %.3e -> %s' % (delta, a4['overtravel_deg'], a4['code'] or 'passes'))
print('== YAM gen-v0 with link_34 removed from the dump')
d = stored_dump('yam'); d['links'] = [L for L in d['links'] if L['name'] != 'link_34']
r = judge(arm_of(d, 'yam')); print('  ', [(x['module'], x['code']) for x in r.information['joints'] if not x['passes']]); print('  ', r.reasons[0].text)
print('== Gen3 with a stop block planted on a continuous joint (joint_1 carrier)')
d = stored_dump('kinova_gen3')
for L in d['links']:
    print('   ', L['name'], L['a'], 'stop', None if L['stop_block'] is None else round(L['stop_block']['half_deg'], 2))
L = d['links'][0]
L['stop_block'] = {'centre_deg': 348.00225, 'half_deg': 7.5, 'r_in': 20.0, 'r_out': 26.0, 'z': [-3.6, 0.0]}
r = judge(arm_of(d, 'kinova_gen3')); a1 = j(r, 'A1')
print('  ', r.verdict, a1['joint'], a1['urdf_limits_deg'], a1['contacts_deg'], a1['passes'], a1['overtravel_deg'], a1['urdf_range_lost_deg'])
print('== codes on UR5e with no stop at all (fixture G4b), numbers on UR5e')
fx = load_fixture('/tmp/exo643_fable/src/checker/rule3_no_extra_reach', 'fable_G4b.patch.json')
r = judge(arm_of(patched_dump(fx), fx['base']['arm'])); print('  ', r.codes)
r = judge(stored_arm('ur5e')); print('  ', r.numbers)
print('== 3b pinned: Sawyer 40 draws')
r = judge(stored_arm('sawyer'), 40); b = r.information['3b']
print('  ', b['device_collision_free'], b['robot_also_free'], b['share_robot_also_reaches'], [[round(v, 3) for v in iv] for iv in b['sample_box_deg']])
