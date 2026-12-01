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
    if extra:
        extra(r)
    return r

def r5(name):
    def f(r):
        row = [L for L in r['r5']['links'] if L['name'] == name][0]
        print('     %s web_min %.4f webs %s ring_min %.3f bends %s covered %s twist %.1f' % (
            name, row['web_min'], dict((k, round(v, 3)) for k, v in row['web'].items()),
            min(x['ring'] for x in row['rings']),
            [(round(b['r'], 2), round(b['inside_wall_r'], 2)) for b in row['bends']], row['screws_covered'], row['section_model_twist_deg']))
        print('     R5 reasons:', [x for x in r['r5']['reasons'] if name in x])
    return f

def scale_plate(d, name, k):
    P = fp.link(d, name)['plate']
    P['outline_xy'] = [[x * k, y * k] for x, y in P['outline_xy']]
    for sg in P['outline']:
        for key in ('p0', 'pm', 'p1', 'c'):
            if key in sg:
                sg[key] = [sg[key][0] * k, sg[key][1] * k]
        if 'r' in sg:
            sg['r'] = sg['r'] * k

show('BASE', base, r5('link_23'))
# web 2.5 mm: find the scale that gives web 2.5 on link_23
for k in (0.99, 0.985, 0.98):
    d = copy.deepcopy(base); scale_plate(d, 'link_23', k)
    show('E1 link_23 plate outline scaled %.3f' % k, d, r5('link_23'))
# the same thin web, and the dump claims a smaller actuator opening
d = copy.deepcopy(base); scale_plate(d, 'link_23', 0.98)
d['module']['actuator_box']['x'] = [-9.0, 9.0]; d['module']['actuator_box']['y'] = [-8.5, 23.5]
def flags(r):
    print('     module dims vs doc (flag only):', S.check_module_dims(r['dump']['module']))
show('E2 thin web + dump claims a 1 mm smaller opening', d, lambda r: (r5('link_23')(r), flags(r)))
# thin web but only the polygon is edited (exact outline segments left): which one rules?
d = copy.deepcopy(base); P = fp.link(d, 'link_23')['plate']
P['outline_xy'] = [[x * 0.97, y * 0.97] for x, y in P['outline_xy']]
show('E3 polygon shrunk 3 %, exact segments left as they were', d, r5('link_23'))
d = copy.deepcopy(base); P = fp.link(d, 'link_23')['plate']
k = 0.97
for sg in P['outline']:
    for key in ('p0', 'pm', 'p1', 'c'):
        if key in sg:
            sg[key] = [sg[key][0] * k, sg[key][1] * k]
    if 'r' in sg:
        sg['r'] = sg['r'] * k
show('E3b exact segments shrunk 3 %, polygon left', d, r5('link_23'))
# plate thickness 1 mm
d = copy.deepcopy(base); P = fp.link(d, 'link_23')['plate']; P['z'] = [-25.5, -24.5]; P['free_face_z'] = -25.5
show('E4 plate 1 mm thick', d, r5('link_23'))
# ribbon 52 x 1 mm, and 6 x 2 mm
d = copy.deepcopy(base)
for L in d['links']:
    L['section']['thickness'] = 1.0
show('E5 every ribbon 52 x 1 mm', d, r5('link_45'))
d = copy.deepcopy(base)
for L in d['links']:
    L['section']['thickness'] = 2.0; L['section']['width'] = 6.0
show('E6 every ribbon 6 x 2 mm', d, r5('link_45'))
# bend radius 10 on link_45's arc (scale the arc about its centre? simply edit r and points)
d = copy.deepcopy(base); L = fp.link(d, 'link_45'); 
for sg in L['centre_line']:
    print('   seg', sg['type'], [round(v,2) for v in sg['p0']], [round(v,2) for v in sg['p1']], sg.get('r'))
# kink: drop the arc and join the two lines at the corner (tangent lines intersection)
d = copy.deepcopy(base); L = fp.link(d, 'link_45'); cl = L['centre_line']
a, arc, b = cl[0], cl[1], cl[2]
# intersection of line a (p0->p1) and line b (p0->p1) extended: solve in least squares
import itertools
def sub(u, v): return [u[i]-v[i] for i in range(3)]
def add(u, v): return [u[i]+v[i] for i in range(3)]
def mul(u, k): return [u[i]*k for i in range(3)]
def dot(u, v): return sum(u[i]*v[i] for i in range(3))
da = sub(a['p1'], a['p0']); db = sub(b['p1'], b['p0'])
la = math.sqrt(dot(da, da)); lb = math.sqrt(dot(db, db)); da = mul(da, 1/la); db = mul(db, 1/lb)
w = sub(a['p1'], b['p0'])
A11, A12, A22 = dot(da, da), -dot(da, db), dot(db, db)
b1, b2 = -dot(w, da), dot(w, db)
det = A11*A22 - A12*A12
s = (b1*A22 - A12*b2)/det; t = (A11*b2 - A12*b1)/det
corner = add(a['p1'], mul(da, s)); corner2 = add(b['p0'], mul(db, t))
print('   corner gap', math.sqrt(dot(sub(corner, corner2), sub(corner, corner2))), 'turn deg', math.degrees(math.acos(dot(da, db))))
a['p1'] = corner; b['p0'] = corner
del cl[1]
show('B4 link_45: the bend replaced by a sharp corner', d, r5('link_45'))
