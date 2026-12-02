import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
import math, traceback
from break2_lib import plant_end_link

def j(r, mod):
    return [x for x in r.information['joints'] if x['module'] == mod][0]

def attempt(label, fn):
    try:
        r = fn()
        print('  ', label, '->', r.verdict, r.codes)
        return r
    except Exception as e:
        print('  ', label, '-> RAISES', type(e).__name__, e)

print('== claims that are malformed (planner_stop_windows_deg is a claim field)')
for win in ([None, None], 'x', [10.0], {'lo': 1}):
    d = stored_dump('ur5e'); d['planner_stop_windows_deg'] = {'A4': win}
    attempt('window %r' % (win,), lambda: judge(arm_of(d, 'ur5e')))

print('== degenerate stop blocks (YAM link_45)')
for half in (-7.4, -7.45, -7.5, -8.0, 170.0, 172.5, 180.0):
    d = stored_dump('yam'); link(d, 'link_45')['stop_block']['half_deg'] = half
    r = attempt('half_deg %s' % half, lambda: judge(arm_of(d, 'yam')))
    if r: print('        ', j(r, 'A4')['contacts_deg'], j(r, 'A4')['code'], [x.text for x in r.reasons if x.text.startswith('A4')])

print('== 3b sampling box of a stop that does not engage (Sawyer link_23 r_out 20.5, joint right_j1)')
d = stored_dump('sawyer'); link(d, 'link_23')['stop_block']['r_out'] = 20.5
r = judge(arm_of(d, 'sawyer'), 3)
print('  ', r.codes, 'A2 box', r.information['3b']['sample_box_deg'][1], 'URDF', j(r, 'A2')['urdf_limits_deg'], 'range lost reported', j(r, 'A2')['urdf_range_lost_deg'])

print('== 3b box when the travel lies outside the limits (Sawyer link_23 stop turned 180)')
d = stored_dump('sawyer'); link(d, 'link_23')['stop_block']['centre_deg'] += 180
r = judge(arm_of(d, 'sawyer'), 3)
print('  ', r.codes, 'A2 contacts', j(r, 'A2')['contacts_deg'], 'box', r.information['3b']['sample_box_deg'][1], 'URDF', j(r, 'A2')['urdf_limits_deg'])

print('== a module missing from the plan (YAM gen-v0, last module deleted)')
d = stored_dump('yam'); d['modules'] = d['modules'][:-1]
r = attempt('5 modules for 6 joints', lambda: judge(arm_of(d, 'yam')))
if r: print('     ', r.numbers)

print('== no plan variants')
d = stored_dump('yam'); d['modules'] = []
r = attempt('modules []', lambda: judge(arm_of(d, 'yam')))
if r: print('     ', [x.text for x in r.reasons])

print('== inverted and zero-width URDF limits (YAM joint4)')
YAM_URDF = urdf_path_of(DEFAULT_CORPUS, corpus_entry(DEFAULT_CORPUS, 'yam'))
for lims in ((1.5708, -1.69297), (0.0, 0.0)):
    u = urdf_with_limits({'joint4': lims}, YAM_URDF, 'yam_j4_%s.urdf' % abs(hash(lims)), '/tmp/exo643_fable/work')
    r = attempt('joint4 limits %r' % (lims,), lambda: judge(arm_of(forget_urdf_hash(stored_dump('yam')), 'yam', urdf_path=u)))
    if r: print('     ', [x.text for x in r.reasons if x.text.startswith('A4')])

print('== largest overtravel of a passing joint on the stored dumps (the README says 8.5e-14, Gen3 joint_4)')
import json
best = (0.0, None)
keys = [(e['key'], 'gen-v0') for e in json.load(open(DEFAULT_CORPUS))['arms'] if e['key'] != 'denso_hsr065'] + [(k, 'gen-v2') for k in ('yam', 'so101', 'franka_panda')]
for k, gen in keys:
    r = judge(stored_arm(k, gen))
    for x in r.information['joints']:
        if x['passes'] and x['overtravel_deg'] and x['overtravel_deg'] > best[0]:
            best = (x['overtravel_deg'], (k, gen, x['joint']))
print('  ', best)
