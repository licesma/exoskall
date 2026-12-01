import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
import math, os
sys.path.insert(0, '/tmp/exo643_fable/scripts')
from break2_lib import plant_end_link

def j(r, mod):
    return [x for x in r.information['joints'] if x['module'] == mod][0]

def fits_on_some_turn(contacts, lims, tol=1e-6):
    """Independent arithmetic: is there an integer k with [dn, up] + 360 k inside [lo, hi]?"""
    dn, up = contacts; lo, hi = lims
    k = math.ceil((lo - tol - dn) / 360.0)
    return (k, up + 360 * k <= hi + tol)

print('== UR5e A2 shoulder_lift (+-360): the stop turned by x deg, no planner window')
for x in (0, 30, 150, 164, 166, 170, 180, 194, 196, 210):
    d = stored_dump('ur5e'); link(d, 'link_23')['stop_block']['centre_deg'] += x
    a2 = j(judge(arm_of(d, 'ur5e')), 'A2')
    # the free arc is the one of the unturned stop shifted by -x (sign +1): [-165 - x, 165 - x]
    arc = [-165.0 - x, 165.0 - x]
    print('   x %5.1f  contacts %-22s from %-6s -> %-34s | free arc %s fits on turn k=%s: %s' % (
        x, None if a2['contacts_deg'] is None else [round(v, 3) for v in a2['contacts_deg']],
        a2['contacts_measured_from_deg'], a2['code'] or 'passes', arc, *fits_on_some_turn(arc, [-360.0, 360.0])))

print('== UR5e unchanged geometry, planner window claims on A4 (wrist_1, +-360, contacts +-165)')
for win in (None, [-165.0, 165.0], [-360.0, -359.0], [195.0, 360.0], [100.0, 300.0]):
    d = stored_dump('ur5e')
    if win: d['planner_stop_windows_deg'] = {'A4': win}
    a4 = j(judge(arm_of(d, 'ur5e')), 'A4')
    print('   window %-18s contacts %-22s from %-7s -> %s' % (win, [round(v, 3) for v in a4['contacts_deg']], a4['contacts_measured_from_deg'], a4['code'] or 'passes'))

print('== Sawyer right_j6 (+-270.001, 540 deg): an end link with a single-turn stop (330 deg travel), turned by x')
for x in (0, 100, 104, 106, 180, 200, 255, 256, 300):
    d = plant_end_link(stored_dump('sawyer'), centre=348.00225 + x)
    r = judge(arm_of(d, 'sawyer')); a7 = j(r, 'A7')
    arc = [-165.0 - x, 165.0 - x]
    lims = a7['urdf_limits_deg']
    print('   x %5.1f  contacts %-22s from %-6s -> %-34s | free arc %s fits on turn k=%s: %s' % (
        x, None if a7['contacts_deg'] is None else [round(v, 3) for v in a7['contacts_deg']],
        a7['contacts_measured_from_deg'], a7['code'] or 'passes', arc, *fits_on_some_turn(arc, lims)))

print('== a 400 deg joint (UR5e shoulder_lift URDF limits set to +-200) with a 180 deg travel placed at [10, 190]')
u = urdf_with_limits({'shoulder_lift_joint': (-math.radians(200), math.radians(200))},
                     urdf_path_of(DEFAULT_CORPUS, corpus_entry(DEFAULT_CORPUS, 'ur5e')), 'ur5e_200.urdf', '/tmp/exo643_fable/work')
d = forget_urdf_hash(stored_dump('ur5e'))
sb = link(d, 'link_23')['stop_block']
# joint stop centre 168.00225 half 7.5; travel 180 -> link half = 180 - 90 - 7.5 = 82.5; free arc centre at 100 -> wedge centre at 280: c + q = 168.00225 at q = 280 -> c = -111.99775
sb['half_deg'] = 82.5; sb['centre_deg'] = 168.00225 - 280.0
a2 = j(judge(arm_of(d, 'ur5e', urdf_path=u)), 'A2')
print('   contacts', a2['contacts_deg'], 'from', a2['contacts_measured_from_deg'], '->', a2['code'] or 'passes', '| arc [10, 190] fits:', fits_on_some_turn([10.0, 190.0], [-200.0, 200.0]))

print('== Panda gen-v2 joint7 (+-166.003, capped to 330): stop turned by t, NO planner window')
for t in (0.0, 1.0, 1.003, 1.004, 2.0, -1.0, -2.0):
    d = stored_dump('franka_panda', 'gen-v2')
    d['end_link']['stop_block']['centre_deg'] -= d['modules'][-1]['axis_sign'] * t
    a7 = j(judge(arm_of(d, 'franka_panda')), 'A7')
    print('   turn %+.3f contacts %s -> %s (over %s)' % (t, [round(v, 4) for v in a7['contacts_deg']], a7['code'] or 'passes', a7['overtravel_deg']))
