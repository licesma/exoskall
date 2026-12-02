import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
import json, math
from checker.common.module import DOC_MODULE
from break2_lib import plant_end_link
JS = DOC_MODULE['joint_stop']
TOL = 1e-6

def free_arc(sb, sign):
    """(down, up): the one arc the joint turns through, as unwrapped URDF deg on some turn."""
    m = (JS['lo_deg'] + JS['hi_deg']) / 2.0
    half = (JS['hi_deg'] - JS['lo_deg']) / 2.0 + sb['half_deg']      # half the dead wedge
    centre = sign * (m - sb['centre_deg'])                           # q where the blocks align
    return centre + half, centre + 360.0 - half

def on_the_turn_of(arc, lo):
    """The arc on the lowest turn whose lower contact is not below `lo`."""
    k = math.ceil((lo - TOL - arc[0]) / 360.0)
    return arc[0] + 360.0 * k, arc[1] + 360.0 * k

# 1. the closed form equals the measured contacts (mod 360) on every stored dump
keys = [(e['key'], 'gen-v0') for e in json.load(open(DEFAULT_CORPUS))['arms'] if e['key'] != 'denso_hsr065'] + [(k, 'gen-v2') for k in ('yam', 'so101', 'franka_panda')]
worst, n, verdict_diff = 0.0, 0, 0
for k, gen in keys:
    a = stored_arm(k, gen)
    for row in a.stops():
        if row['stop_block'] is None or row['contacts_deg'] is None:
            continue
        dn, up = free_arc(row['stop_block'], row['sign'])
        if row['urdf_lower_deg'] is not None:
            dn, up = on_the_turn_of((dn, up), row['urdf_lower_deg'])
            closed_pass = up <= row['urdf_upper_deg'] + TOL
            walked_pass = C.past_a_limit(row) is None
            verdict_diff += closed_pass != walked_pass
            worst = max(worst, abs(dn - row['contacts_deg'][0]), abs(up - row['contacts_deg'][1]))
        else:
            worst = max(worst, abs((up - dn) - (row['contacts_deg'][1] - row['contacts_deg'][0])))
        n += 1
print('stored dumps: %d stopped joints, largest difference closed form against measured contacts %.3g deg, verdicts that differ: %d' % (n, worst, verdict_diff))

# 2. the cases of this review
def closed(a, mod):
    row = [r for r in a.stops() if r['module'] == mod][0]
    dn, up = on_the_turn_of(free_arc(row['stop_block'], row['sign']), row['urdf_lower_deg'])
    return (round(dn, 3), round(up, 3)), up <= row['urdf_upper_deg'] + TOL
for x in (164, 166, 180, 194, 196):
    d = stored_dump('ur5e'); link(d, 'link_23')['stop_block']['centre_deg'] += x
    print('UR5e A2 turned %d:' % x, closed(arm_of(d, 'ur5e'), 'A2'))
for x in (104, 106, 180, 200, 255):
    d = plant_end_link(stored_dump('sawyer'), centre=348.00225 + x)
    print('Sawyer A7 turned %d:' % x, closed(arm_of(d, 'sawyer'), 'A7'))
