import sys; sys.path.insert(0,'/tmp/exo649/scratch')
from h import *

# C1 axis parallel but offset: gen-v2 panda A4 moved 0.002 mm and 5 mm square to its axis, link frames moved with it
def shift_module(d, label, vec_local):
    m = module(d, label)
    R, t = frame_of(m)
    dv = mv(R, vec_local)
    m['t'] = list(add(t, dv))
    for L in d['links']:
        if L.get('a') == label and L.get('frame_a'):
            L['frame_a']['t'] = list(add(tuple(L['frame_a']['t']), dv))
    return d
for off in (0.0009, 0.0011, 5.0):
    d = shift_module(stored_dump('franka_panda', 'gen-v2'), 'A4', (off, 0, 0))
    r = run('C1 panda gen-v2 A4 moved %.4f mm along its own x' % off, d)

# C2a module frame turned over (z reversed) with the declared sign kept
d = stored_dump('franka_panda', 'gen-v2')
m = module(d, 'A4'); R, t = frame_of(m)
m['R'] = [list(r_) for r_ in mm(R, FLIP_ABOUT_X)]
run('C2a panda A4 frame turned over, declared sign kept', d)
# C2b both turned over and sign flipped: a legal alternative for 2a
d = stored_dump('franka_panda', 'gen-v2')
m = module(d, 'A4'); R, t = frame_of(m)
m['R'] = [list(r_) for r_ in mm(R, FLIP_ABOUT_X)]; m['axis_sign'] = -m['axis_sign']
run('C2b panda A4 frame turned over AND declared sign flipped (links not moved)', d)

# C3a two module records swapped wholesale in the list
d = stored_dump('yam', 'gen-v2')
d['modules'][1], d['modules'][2] = d['modules'][2], d['modules'][1]
run('C3a yam modules[1] and [2] swapped wholesale', d)
# C3b frames swapped, labels kept
d = stored_dump('yam', 'gen-v2')
a, b = d['modules'][1], d['modules'][2]
a['R'], b['R'] = b['R'], a['R']; a['t'], b['t'] = b['t'], a['t']
run('C3b yam A2/A3 frames swapped, labels kept', d)
# C3c joint labels swapped, frames kept
d = stored_dump('yam', 'gen-v2')
a, b = d['modules'][1], d['modules'][2]
a['joint'], b['joint'] = b['joint'], a['joint']
run('C3c yam A2/A3 joint labels swapped, frames kept', d)
# C3d panda A1 and A3 (collinear at home) frames swapped
d = stored_dump('franka_panda', 'gen-v2')
a, b = d['modules'][0], d['modules'][2]
print('A1 t', a['t'], 'A3 t', b['t'], 'A5 t', d['modules'][4]['t'])
a['R'], b['R'] = b['R'], a['R']; a['t'], b['t'] = b['t'], a['t']
r = run('C3d panda A1/A3 frames swapped (collinear at home)', d)
print([ (x['module'], round(x['slide_mm'],1), x['axis_sign']) for x in r.information['axes']['modules']])

# C-scale: a module frame that is not a rotation: last module tilted 3 deg, z column doubled
d = stored_dump('franka_panda', 'gen-v2')
m = d['modules'][-1]; R, t = frame_of(m)
a = math.radians(3.0)
Rx = ((1,0,0),(0,math.cos(a),-math.sin(a)),(0,math.sin(a),math.cos(a)))
R2 = mm(R, Rx)
R3 = tuple(tuple(R2[i][j] * (2.0 if j == 2 else 1.0) for j in range(3)) for i in range(3))
m['R'] = [list(r_) for r_ in R3]
d['end_link']['frame_a'] = {'R': [list(r_) for r_ in R3], 't': list(t)}
run('Cscale panda A7 tilted 3 deg with its z column doubled (not a rotation), end link moved with it', d)
# same tilt, proper rotation: control
d = stored_dump('franka_panda', 'gen-v2')
m = d['modules'][-1]
m['R'] = [list(r_) for r_ in R2]
d['end_link']['frame_a'] = {'R': [list(r_) for r_ in R2], 't': list(t)}
run('Cscale control: A7 tilted 3 deg, proper rotation', d)
# reflected module frame (x reversed), end link with it
d = stored_dump('franka_panda', 'gen-v2')
m = d['modules'][-1]; R, t = frame_of(m)
Rm = tuple(tuple(R[i][j] * (-1.0 if j == 0 else 1.0) for j in range(3)) for i in range(3))
m['R'] = [list(r_) for r_ in Rm]
d['end_link']['frame_a'] = {'R': [list(r_) for r_ in Rm], 't': list(t)}
run('Cmirror panda A7 frame reflected (x reversed), end link with it', d)
# a module on a joint the URDF does not have
d = stored_dump('yam', 'gen-v2'); d['modules'][0]['joint'] = 'no_such_joint'
run('Cname yam module A1 joint label not in the URDF', d)
# fewer modules than joints
d = stored_dump('yam', 'gen-v2'); d['modules'] = d['modules'][:-1]
run('Cfewer yam last module removed', d)
