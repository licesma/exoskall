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

def reflect_module(d, label):
    """Module `label` given a left-handed frame (its x axis reversed); every record that
    carries that frame (the pad of the link or end link on its rotor) follows it."""
    m = module(d, label); R, t = frame_of(m)
    Rm = [[R[i][j] * (-1.0 if j == 0 else 1.0) for j in range(3)] for i in range(3)]
    m['R'] = Rm
    for L in d['links'] + ([d['end_link']] if d.get('end_link') else []):
        fa = L.get('frame_a')
        if fa and norm(sub(tuple(fa['t']), t)) < 1e-6:
            fa['R'] = [list(r) for r in Rm]
    return d

base = arm_of(stored_dump('franka_panda', 'gen-v2'))
print('base rule2', check(base).verdict)
others(stored_dump('franka_panda', 'gen-v2'))
for lab in ('A7', 'A4'):
    d = reflect_module(stored_dump('franka_panda', 'gen-v2'), lab)
    r = run('F1 gen-v2 panda, module %s with a reflected frame (x reversed, det -1), its pad frame with it' % lab, d)
    j = [x for x in r.information['encoder_zero']['joints'] if x['module'] == lab][0]
    jb = [x for x in check(base).information['encoder_zero']['joints'] if x['module'] == lab][0]
    print('   zero reference now: %s | as planned: %s' % (j.get('zero_reference'), jb.get('zero_reference')))
    others(d)
# determinant and orthonormality as a number
R = frame_of(module(d, 'A4'))[0]
det = dot(col(R,0), cross(col(R,1), col(R,2))); print('   det of the reflected frame', det)

# F2 not a rotation: last module z column doubled and the frame tilted 3 deg; mount height set so the face still "holds" the flange
d = stored_dump('franka_panda', 'gen-v2')
m = d['modules'][-1]; R, t = frame_of(m)
a = math.radians(3.0)
Rx = ((1,0,0),(0,math.cos(a),-math.sin(a)),(0,math.sin(a),math.cos(a)))
R2 = mm(R, Rx)
R3m = [[R2[i][j] * (2.0 if j == 2 else 1.0) for j in range(3)] for i in range(3)]
m['R'] = R3m; d['end_link']['frame_a'] = {'R': R3m, 't': list(t)}
arm = arm_of(copy.deepcopy(d))
fl = arm.urdf.link_frame('panda_link8', {})[1]
loc = mtv(tuple(tuple(r) for r in R3m), sub(fl, t)); print('   flange in the stretched frame', [round(v,3) for v in loc])
d['end_link']['mount']['z'] = [8.0, loc[2]]
r = run('F2 gen-v2 panda, A7 tilted 3 deg with its z column doubled, mount height reset to the flange', d)
others(d)
