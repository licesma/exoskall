import sys; sys.path.insert(0,'/tmp/exo649/scratch')
from h import *
from checker.common.flange import tool_direction

def ur_with_end_link(key='ur5e', pin=lambda R0: col(R0, 0)):
    arm = stored_arm(key)
    tool, _s = tool_direction(arm.urdf, arm.entry, arm.model)
    d = stored_dump(key)
    m = d['modules'][-1]
    R, t = frame_of(m)
    t = add(t, mul(tool, -16.0))                      # slide A6 16 mm back along its axis (legal)
    m['t'] = list(t)
    for L in d['links']:                              # the plate of link_56 goes with the module
        if L.get('b') == m['label'] and L.get('plate'):
            L['plate']['origin'] = list(add(tuple(L['plate']['origin']), mul(tool, -16.0)))
    F = (R, t)
    Rf, of = arm.urdf.link_frame('flange', {})
    R0, o0 = arm.urdf.link_frame('tool0', {})
    loc = mtv(F[0], sub(of, F[1]))
    ring = [[34.0 * math.cos(math.radians(a)), 34.0 * math.sin(math.radians(a))] for a in range(0, 360, 10)]
    ang = lambda w: math.degrees(math.atan2(mtv(F[0], w)[1], mtv(F[0], w)[0]))
    x0, p = ang(col(R0, 0)), ang(pin(R0))
    holes = [{'x': 25.0 * math.cos(math.radians(x0 + 45.0 + 90.0 * k)),
              'y': 25.0 * math.sin(math.radians(x0 + 45.0 + 90.0 * k)), 'r': 4.05} for k in range(4)]
    d['end_link'] = {'name': 'end_A6', 'a': 'A6', 'joint': m['joint'], 'status': 'planned', 'reason': None,
                     'frame_a': frame_record(F), 'pad': {'r': 34.0, 'z': [0.0, 8.0]},
                     'stop_block': None, 'index': {'angle_deg': 0.0, 'kind': 'a notch on the pad rim'},
                     'mount': {'outline_xy': ring, 'pieces_xy': [ring], 'z': [8.0, loc[2]], 'holes': holes,
                               'pin': {'x': 25.0 * math.cos(math.radians(p)), 'y': 25.0 * math.sin(math.radians(p)), 'r': 3.0}}}
    return d, loc, x0, m['axis_sign']

d, loc, x0, sgn = ur_with_end_link()
print('ur5e flange in A6 frame', [round(v, 3) for v in loc], '| tool0 +x at %.1f deg in the module frame | A6 sign %s' % (x0, sgn))
run('U1 ur5e, A6 slid 16 mm back, end link with 4 holes 45 deg off tool0 x and the pin on tool0 +x (the checker\'s reading)', d)
d, _, _, _ = ur_with_end_link(pin=lambda R0: mul(col(R0, 1), -1.0))
run('U2 same, pin on tool0 -y (UR drawing: pin on the connector side; UR tool frame: +y away from the connector)', d)
d, _, _, _ = ur_with_end_link(pin=lambda R0: col(R0, 1))
run('U3 same, pin on tool0 +y', d)
