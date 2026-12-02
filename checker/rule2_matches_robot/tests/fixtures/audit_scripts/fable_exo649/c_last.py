import sys; sys.path.insert(0,'/tmp/exo649/scratch')
from h import *
import checker.rule1_builds as R1
import checker.rule3_no_extra_reach as R3

def others(d, key=None, rules=(R1, R3)):
    for m in rules:
        try:
            r = m.check(arm_of(copy.deepcopy(d), key))
            print('   rule %d: %s %s' % (m.RULE, r.verdict, sorted(set(r.codes))))
        except Exception as e:
            print('   rule %d: EXC %s %s' % (m.RULE, type(e).__name__, e))

def tilt(d, label, deg, scale):
    """Module `label` tilted `deg` about its own x, its z column made `scale` long; the pad
    frame of the part on its rotor follows it."""
    m = module(d, label); R, t = frame_of(m)
    a = math.radians(deg)
    Rx = ((1, 0, 0), (0, math.cos(a), -math.sin(a)), (0, math.sin(a), math.cos(a)))
    R2 = mm(R, Rx)
    R3_ = [[R2[i][j] * (scale if j == 2 else 1.0) for j in range(3)] for i in range(3)]
    m['R'] = R3_
    for L in d['links'] + [d['end_link']]:
        fa = L.get('frame_a')
        if fa and norm(sub(tuple(fa['t']), t)) < 1e-6:
            fa['R'] = [list(r) for r in R3_]
    return d

for deg in (0.2, 5.0):
    d = tilt(stored_dump('franka_panda', 'gen-v2'), 'A7', deg, 1.0 / math.cos(math.radians(deg)))
    run('T1 gen-v2 panda, A7 tilted %.1f deg, its z column 1/cos long (%.7f), end link with it' % (deg, 1.0 / math.cos(math.radians(deg))), d)
    others(d)
    d = tilt(stored_dump('franka_panda', 'gen-v2'), 'A7', deg, 1.0)
    r = check(arm_of(d)); print('   control (same tilt, unit z):', r.verdict, sorted(set(r.codes)))
d = tilt(stored_dump('franka_panda', 'gen-v2'), 'A4', 2.0, 1.0 / math.cos(math.radians(2.0)))
run('T2 gen-v2 panda, A4 (mid chain) tilted 2 deg, z column 1/cos long, link_A45 pad frame with it', d)

# L2 again, with rule 1
d = stored_dump('yam', 'gen-v2')
for L in d['links']: L.pop('frame_a', None)
d['links'] = [L for L in d['links'] if L['name'] != 'link_A12']
ghost = copy.deepcopy(link(d, 'link_A34')); ghost['name'] = 'relabelled'; ghost['a'] = 'A1'
d['links'].append(ghost)
r = check(arm_of(d)); print('L2 rule 2:', r.verdict, sorted(set(r.codes)))
others(d, rules=(R1,))
