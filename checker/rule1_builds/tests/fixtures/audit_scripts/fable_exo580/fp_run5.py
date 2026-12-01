import sys, json, copy, math, time
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
e, base = fp.load('yam')

def show(tag, d, extra=None, entry=e, urdf=None):
    try:
        r = fp.quick(d, entry, urdf)
    except Exception as ex:
        import traceback; traceback.print_exc()
        print('%-50s SCORER EXCEPTION %s: %s' % (tag, type(ex).__name__, ex)); return None
    print('%-50s %s' % (tag, fp.brief(r)))
    hh = fp.home_hits(r['model'], r['urdf'], entry['arm_joints'])
    print('     home collisions (information in v1): %d %s' % (len(hh), hh[:6]))
    if extra:
        extra(r)
    return r

def r5(name):
    def f(r):
        row = [L for L in r['r5']['links'] if L['name'] == name][0]
        print('     %s web_min %.4f to_ribbon %s ring_min %.3f covered %s' % (
            name, row['web_min'], row['opening_to_ribbon'], min(x['ring'] for x in row['rings']), row['screws_covered']))
        print('     R1 reasons:', [x for x in r['r1']['reasons'] if name in x], ' R5 reasons:', [x for x in r['r5']['reasons'] if name in x])
    return f

def frame(d, lab):
    m = fp.mod(d, lab)
    return (tuple(tuple(r) for r in m['R']), tuple(m['t']))

def seg(p0, p1, n):
    return {'type': 'line', 'p0': list(p0), 'p1': list(p1), 'n0': list(n), 'n1': list(n)}

d = copy.deepcopy(base); L = fp.link(d, 'link_56'); FB = frame(d, 'A6')
cl = L['centre_line']; n0 = cl[0]['n0']
print('   n0 in A6 frame', [round(v, 2) for v in S.mtv(FB[0], tuple(n0))])
W = lambda p: S.xf(FB, p)
# clean skewer: out sideways (away from A5), up past the rotor side, over to the axis, down through the module
pts = [(0.0, 64.5, -64.0), (0.0, 64.5, -60.0), (0.0, 110.0, -60.0), (0.0, 110.0, 60.0), (0.0, 0.0, 60.0), (0.0, 0.0, -28.5)]
L['centre_line'] = [seg(W(pts[i]), W(pts[i + 1]), n0) for i in range(len(pts) - 1)]
show('B3b link_56 down the axis of A6: through rotor seat, stator, XL330, into the plate', d, r5('link_56'))

d = copy.deepcopy(base); L = fp.link(d, 'link_56')
pts = [(0.0, 64.5, -64.0), (0.0, 64.5, -60.0), (0.0, 7.5, -60.0), (0.0, 7.5, -28.5)]
L['centre_line'] = [seg(W(pts[i]), W(pts[i + 1]), n0) for i in range(len(pts) - 1)]
show('B3c link_56 face entry rerouted onto the actuator opening', d, r5('link_56'))

# ribbon alongside, clipping the stator rim of its own landing module (r 27): passes at r 20 beside the plate
d = copy.deepcopy(base); L = fp.link(d, 'link_56')
pts = [(0.0, 64.5, -64.0), (0.0, 64.5, -60.0), (0.0, 110.0, -60.0), (0.0, 110.0, 20.0), (0.0, 40.0, 20.0), (0.0, 40.0, -28.5)]
L['centre_line'] = [seg(W(pts[i]), W(pts[i + 1]), n0) for i in range(len(pts) - 1)]
show('B3d link_56 lands from the stator side at y 40: 52 x 8 ribbon cuts the stator rim (r 27)', d, r5('link_56'))

# screw heads: wall on the pad of link_34 over the rotor screw at 90 deg (stub at the path start)
d = copy.deepcopy(base); L = fp.link(d, 'link_34'); FA = frame(d, 'A3')
WA = lambda p: S.xf(FA, p)
start = L['centre_line'][0]['p0']
sa = S.mtv(FA[0], S.sub(tuple(start), FA[1]))
print('   link_34 starts at A3 frame', [round(v, 2) for v in sa], 'n0', [round(v, 2) for v in S.mtv(FA[0], tuple(L['centre_line'][0]['n0']))])
nA = S.mv(FA[0], (1.0, 0.0, 0.0))
L['centre_line'] = [seg(WA((0.0, 11.0, 20.0)), WA((0.0, 11.0, 8.0)), nA), seg(WA((0.0, 11.0, 8.0)), WA(sa), nA)] + L['centre_line']
show('E7 link_34: a wall standing on its pad over the rotor screw at 90 deg', d, r5('link_34'))
# a wall hovering 1.5 mm above the screw head (z 9.5..): blocks the driver, not "on" the head
d = copy.deepcopy(base); L = fp.link(d, 'link_34')
L['centre_line'] = [seg(WA((0.0, 11.0, 30.0)), WA((0.0, 11.0, 14.0)), nA), seg(WA((0.0, 11.0, 14.0)), WA((0.0, 40.0, 14.0)), nA), seg(WA((0.0, 40.0, 14.0)), WA((0.0, 40.0, 4.0)), nA), seg(WA((0.0, 40.0, 4.0)), WA(sa), nA)] + L['centre_line']
show('E8 link_34: a slab 2 mm above the rotor screw heads (ribbon z 10..18)', d, r5('link_34'))
