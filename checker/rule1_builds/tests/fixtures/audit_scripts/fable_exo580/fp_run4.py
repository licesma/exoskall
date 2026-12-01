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
    print('     home collisions (v0 rule 4, information in v1): %d %s' % (len(hh), hh[:6]))
    if extra:
        extra(r)
    return r

def r5(name):
    def f(r):
        row = [L for L in r['r5']['links'] if L['name'] == name][0]
        print('     %s web_min %.4f ring_min %.3f covered %s' % (
            name, row['web_min'], min(x['ring'] for x in row['rings']), row['screws_covered']))
        print('     R1 reasons:', [x for x in r['r1']['reasons'] if name in x], ' R5 reasons:', [x for x in r['r5']['reasons'] if name in x])
    return f

def frame(d, lab):
    m = fp.mod(d, lab)
    return (tuple(tuple(r) for r in m['R']), tuple(m['t']))

show('BASE', base, r5('link_23'))
# B3a: the edge-entry ribbon of link_23 runs on to the centre of module A3 (over the actuator opening)
d = copy.deepcopy(base); L = fp.link(d, 'link_23'); FB = frame(d, 'A3')
sg = L['centre_line'][-1]
end_b = S.mtv(FB[0], S.sub(tuple(sg['p1']), FB[1]))
print('   link_23 ends at module A3 frame', [round(v, 2) for v in end_b], 'opening x -10.1..10.1 y -9.6..24.6')
p0_b = S.mtv(FB[0], S.sub(tuple(sg['p0']), FB[1]))
print('   link_23 starts at module A3 frame', [round(v, 2) for v in p0_b])
# new end: continue the same straight line until it is over the opening centre (x=0,y=7.5) projected on the line
dirb = S.unit(S.sub(end_b, p0_b))
# extend by 40 mm
new_end_b = S.add(end_b, S.mul(dirb, 40.0))
print('   new end in A3 frame', [round(v, 2) for v in new_end_b])
sg['p1'] = list(S.xf(FB, new_end_b))
show('B3a link_23 ribbon runs 40 mm further, across the actuator opening', d, r5('link_23'))

# B3b: link_56 skewers its own landing module A6 from the rotor side down into its plate
d = copy.deepcopy(base); L = fp.link(d, 'link_56'); FB = frame(d, 'A6'); FA = frame(d, 'A5')
cl = L['centre_line']
print('   link_56 segs', [(s['type'], [round(v,1) for v in S.mtv(FB[0], S.sub(tuple(s['p0']), FB[1]))], [round(v,1) for v in S.mtv(FB[0], S.sub(tuple(s['p1']), FB[1]))]) for s in cl])
start = cl[0]['p0']; n0 = cl[0]['n0']
Q = list(S.xf(FB, (0.0, 0.0, 60.0)))
E = list(S.xf(FB, (0.0, 0.0, -28.5)))
L['centre_line'] = [{'type': 'line', 'p0': start, 'p1': Q, 'n0': n0, 'n1': n0},
                    {'type': 'line', 'p0': Q, 'p1': E, 'n0': n0, 'n1': n0}]
show('B3b link_56 goes down through module A6 (rotor, stator, actuator) into its plate', d, r5('link_56'))

# B3c: section twist: planner model says the section is rolled 30 deg at the plate, export has no roll
d = copy.deepcopy(base); L = fp.link(d, 'link_23'); sg = L['centre_line'][-1]
tt = S.unit(S.sub(tuple(sg['p1']), tuple(sg['p0'])))
sg['n1'] = list(S.mv(S.rod(tt, math.radians(30.0)), tuple(sg['n1'])))
def tw(r):
    row = [x for x in r['r5']['links'] if x['name'] == 'link_23'][0]
    print('     section_model_twist_deg reported: %.1f (information only)' % row['section_model_twist_deg'])
show('F1 link_23: planner section rolled 30 deg at the plate, swept flat', d, tw)
# F2: the swept section itself is rolled 30 deg all along (n0 of first segment): an edge entry no longer lies in its plate
d = copy.deepcopy(base); L = fp.link(d, 'link_23'); sg = L['centre_line'][0]
sg['n0'] = list(S.mv(S.rod(tt, math.radians(30.0)), tuple(sg['n0']))); sg['n1'] = sg['n0']
show('F2 link_23 swept section rolled 30 deg: edge entry tilted in its plate', d, tw)
d = copy.deepcopy(base); L = fp.link(d, 'link_23'); sg = L['centre_line'][0]
sg['n0'] = list(S.mv(S.rod(tt, math.radians(90.0)), tuple(sg['n0']))); sg['n1'] = sg['n0']
show('F3 link_23 swept section rolled 90 deg: ribbon on edge through its plate and stator', d, tw)
