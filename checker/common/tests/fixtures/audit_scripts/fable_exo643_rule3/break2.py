import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
import copy, math, os, re, tempfile
SCR = '/tmp/exo643_fable/work'
os.makedirs(SCR, exist_ok=True)

def plant_end_link(d, centre=348.00225, half=7.5):
    """An end link with a stop block on the last module's rotor (as gen-v2 dumps one)."""
    m = d['modules'][-1]
    d['end_link'] = {'name': 'end_' + m['label'], 'a': m['label'], 'status': 'planned',
                     'frame_a': {'R': m['R'], 't': m['t']}, 'pad': {'r': 26.0, 'z': [0.0, 8.0]},
                     'stop_block': {'centre_deg': centre, 'half_deg': half, 'r_in': 20.0,
                                    'r_out': 26.0, 'z': [-3.6, 0.0]}, 'mount': None}
    return d

print('== P3: placeholder limits (corpus notes): ARX L5 and Koch v1.1 with a single-turn stop planted on the last joint')
for k in ('arx_l5', 'koch_v11'):
    a = arm_of(plant_end_link(stored_dump(k)), k)
    r = judge(a)
    print(' ', k, [n for n in a.entry['notes'] if 'placeholder' in n.lower()][0][:110])
    show(r)

print('== P4: YAM gen-v0, URDF joint6 revolute with <limit> lacking lower= (URDF default 0) / lacking <limit> upper and lower')
YAM_URDF = urdf_path_of(DEFAULT_CORPUS, corpus_entry(DEFAULT_CORPUS, 'yam'))
t = open(YAM_URDF).read()
i = t.index('<joint name="joint6"'); j = t.index('</joint>', i)
print('   original:', re.search(r'<limit[^>]*>', t[i:j]).group(0), '| type', re.search(r'type="[^"]*"', t[i:j]).group(0))
seg = re.sub(r'\s+lower="[^"]*"', '', t[i:j])
p = os.path.join(SCR, 'yam_j6_no_lower.urdf'); open(p, 'w').write(t[:i] + seg + t[j:])
print('   edited:  ', re.search(r'<limit[^>]*>', seg).group(0))
r = judge(arm_of(forget_urdf_hash(stored_dump('yam')), 'yam', urdf_path=p)); show(r, ['A6'])
seg = re.sub(r'<limit[^>]*/>', '', t[i:j])
p = os.path.join(SCR, 'yam_j6_no_limit.urdf'); open(p, 'w').write(t[:i] + seg + t[j:])
r = judge(arm_of(forget_urdf_hash(stored_dump('yam')), 'yam', urdf_path=p)); show(r, ['A6'])
print('   information class:', [(x['class'], x['class_name']) for x in r.information['joints'] if x['module'] == 'A6'])

print('== text: Panda gen-v2 with its end link refused')
d = stored_dump('franka_panda', 'gen-v2'); d['end_link']['status'] = 'refused'
r = judge(arm_of(d, 'franka_panda')); print('  ', r.verdict, [(x.code, x.text) for x in r.reasons])

print('== axial: YAM gen-v0 link_45 stop block above the rotor face / thin / reversed z')
for z in ([0.6, 4.2], [-1.39, 0.0], [-1.4, 0.0], [-1.5, 0.0], [0.0, -3.6]):
    d = stored_dump('yam'); link(d, 'link_45')['stop_block']['z'] = z
    r = judge(arm_of(d, 'yam'))
    j4 = [x for x in r.information['joints'] if x['module'] == 'A4'][0]
    print('   z', z, 'engagement', j4['engagement_mm'], 'passes', j4['passes'], j4['code'])
print('== radial boundary: r_out 22.05')
for ro in (22.05, 22.0499999, 22.06):
    d = stored_dump('yam'); link(d, 'link_45')['stop_block']['r_out'] = ro
    r = judge(arm_of(d, 'yam'))
    j4 = [x for x in r.information['joints'] if x['module'] == 'A4'][0]
    print('   r_out', ro, 'engagement', j4['engagement_mm'], 'passes', j4['passes'], j4['code'])
