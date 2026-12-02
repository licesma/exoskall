import sys; sys.path.insert(0,'/tmp/exo649/scratch')
from h import *
from checker.rule2_matches_robot.tests.test_gripper_mount import drilled_panda
import checker.rule1_builds as R1
import checker.rule5_printable as R5
import checker.rule3_no_extra_reach as R3

def others(d, key=None, rules=(R1, R5)):
    for m in rules:
        try:
            r = m.check(arm_of(copy.deepcopy(d), key))
            print('   rule %d: %s %s' % (m.RULE, r.verdict, sorted(set(r.codes))))
        except Exception as e:
            print('   rule %d: EXC %s %s' % (m.RULE, type(e).__name__, e))

def rot_xy(p, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return [c * p[0] - s * p[1], s * p[0] + c * p[1]]

# M1 outline says the face holds the flange, the material (pieces) is elsewhere
d = panda_with_end_link()
block = [[20.0, -5.0], [30.0, -5.0], [30.0, 5.0], [20.0, 5.0]]
d['end_link']['mount']['pieces_xy'] = [block]          # outline_xy stays the 14 x 14 hub round the axis
r = run('M1 panda synthetic end link: outline_xy = hub on the axis, pieces_xy = one block 20..30 mm off the axis', d)
others(d)
# same on the stored gen-v2 panda: keep outline, replace the pieces by a small block off axis within the pad
d = stored_dump('franka_panda', 'gen-v2')
d['end_link']['mount']['pieces_xy'] = [[[15.0, -4.0], [22.0, -4.0], [22.0, 4.0], [15.0, 4.0]]]
r = run('M1b gen-v2 panda: outline_xy kept, pieces_xy = one 7 x 8 block 15..22 mm off the axis', d)
others(d)

# M2 blank mount turned 90 deg about the tool axis (outline and pieces), yam and panda gen-v2
for key in ('yam', 'franka_panda'):
    d = stored_dump(key, 'gen-v2'); mo = d['end_link']['mount']
    mo['outline_xy'] = [rot_xy(p, 90.0) for p in mo['outline_xy']]
    mo['pieces_xy'] = [[rot_xy(p, 90.0) for p in pc] for pc in mo['pieces_xy']]
    r = run('M2 %s gen-v2 blank mount block turned 90 deg about the last axis' % key, d)
    print('   not covered:', r.not_checked[-1])
# M2c drilled panda: everything (holes and pin) turned 90 deg
d = drilled_panda(); mo = d['end_link']['mount']
for hh in mo['holes'] + [mo['pin']]:
    hh['x'], hh['y'] = rot_xy((hh['x'], hh['y']), 90.0)
run('M2c drilled panda: holes and pin turned 90 deg about the tool axis', d)
# M2d drilled panda mirrored (y -> -y): a 4 hole pattern with the pin on x is its own mirror
d = drilled_panda(); mo = d['end_link']['mount']
for hh in mo['holes'] + [mo['pin']]:
    hh['y'] = -hh['y']
run('M2d drilled panda: holes and pin mirrored in y', d)
# M2e holes only, no pin, where the corpus names a pattern; pin only no holes
d = drilled_panda(pin=False); run('M2e drilled panda, no pin', d)
d = drilled_panda(holes=0); run('M2f drilled panda, pin only', d)
# M2g holes as points (r 0) and 5 holes with 4 right
d = drilled_panda(); 
for hh in d['end_link']['mount']['holes']: hh['r'] = 0.0
run('M2g drilled panda, holes of radius 0', d)
d = drilled_panda(); d['end_link']['mount']['holes'].append({'x': 0.0, 'y': 0.0, 'r': 3.0})
run('M2h drilled panda, a fifth hole at the centre', d)
# holes outside the block outline
d = drilled_panda(pcd=50.0); mo = d['end_link']['mount']
print('   panda gen-v2 mount outline max r %.2f' % max(math.hypot(*p) for p in mo['outline_xy']))

# M3 mount face right, block goes down through its own module and the previous link's plate
d = stored_dump('franka_panda', 'gen-v2'); d['end_link']['mount']['z'] = [-40.0, d['end_link']['mount']['z'][1]]
r = run('M3 gen-v2 panda mount block z from -40 (through module A7 and the plate of link_A67) to the face', d)
others(d)
# M3b the pad of the end link not on the rotor face (pad z 100..108) but frame_a right
d = stored_dump('franka_panda', 'gen-v2'); d['end_link']['pad']['z'] = [100.0, 108.0]
r = run('M3b gen-v2 panda end link pad lifted 100 mm off the rotor face', d); others(d)
# M3c previous link's ribbon passes 40 mm in front of the face (beyond the 20 mm probe): move end of nothing; skip

# M4 wrong rotor: end link on A6 (frame_a), stored gen-v2
d = stored_dump('franka_panda', 'gen-v2'); d['end_link']['frame_a'] = frame_record(frame_of(module(d, 'A6')))
run('M4 gen-v2 panda end link frame_a = module A6', d)
# M4b end link clocked 90 deg on the rotor (one of the four M3 positions): frame_a turned 90 about z
d = stored_dump('franka_panda', 'gen-v2'); R, t = frame_of(d['modules'][-1])
d['end_link']['frame_a'] = frame_record((mm(R, rotz(90.0)), t))
run('M4b gen-v2 panda end link frame_a turned 90 deg about the last axis', d)

# M5 tool side: a 10 mm cube 30 mm in front of the face (beyond the probe), and 10 mm in front
from checker.common.collision import Prim
from checker.common.proxies import Part
for dist in (10.0, 30.0):
    arm = arm_of(stored_dump('franka_panda', 'gen-v2'))
    R, o = arm.urdf.link_frame('panda_link8', {})
    tool = (0.0, 0.0, -1.0)
    c = add(o, mul(tool, dist))
    arm.model.add_part(Part('planted.block', 3, [Prim('box', (5.0, 5.0, 5.0), I3, c)], None, 'ribbon'))
    show('M5 a 10 mm cube centred %.0f mm out of the face on the tool axis (on body 3)' % dist, check(arm))
# M6 tiny face: a 1 x 1 mm block under the flange
d = stored_dump('franka_panda', 'gen-v2'); sq = [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]]
d['end_link']['mount'].update(outline_xy=sq, pieces_xy=[sq])
r = run('M6 gen-v2 panda mount block 1 x 1 mm under the flange', d); others(d)
# M7 malformed: mount without z; hole without x
d = stored_dump('franka_panda', 'gen-v2'); del d['end_link']['mount']['z']; run('M7 mount without z', d)
d = drilled_panda(); del d['end_link']['mount']['holes'][0]['x']; run('M7b hole without x', d)
d = drilled_panda(); d['end_link']['mount']['pin'] = [25.0, 0.0, 3.0]; run('M7c pin as a list', d)
