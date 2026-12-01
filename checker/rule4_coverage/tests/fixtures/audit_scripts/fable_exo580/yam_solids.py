import sys, json, math
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
e, d = fp.load('yam')
urdf = S.Urdf(fp.REPO + '/' + e['urdf'])
model = S.Model(d, urdf, e)
n = model.n
def hits(qdeg, depth=True):
    Ts = model.body_T([math.radians(v) for v in qdeg])
    out = {}
    for i in range(n + 1):
        for j in range(i + 1, n + 1):
            for pa, pb, hit in model.pair_hits(i, j, Ts):
                key = ' x '.join(sorted((pa.name, pb.name)))
                out[key] = round(S.overlap_depth(hit[0], Ts[i], hit[1], Ts[j]), 2) if depth else True
    return out
poses = [('home', [0, 0, 0, 0, 0, 0]),
         ('joint4 -25 (solids: link_23 x link_45 941.8 mm3)', [0, 0, 0, -25, 0, 0]),
         ('joint4 -70 (solids: link_23 x link_45 15153; Y1 stator x Y6 stator 3082; link_56 x Y1 stator 699; link_12 x link_56 453; link_12 x an XL330 79)', [0, 0, 0, -70, 0, 0]),
         ('(j2,j3,j4) = (150,15,-45) (solids: XL330 x stator 4995; link_56 x XL330 3866; stator x stator 3079; XL330 x XL330 2403; link_56 x stator 1046)', [0, 150, 15, -45, 0, 0])]
for name, q in poses:
    h = hits(q)
    print(name)
    for k in sorted(h):
        print('     %-40s depth %.2f mm' % (k, h[k]))
# first contact angles, one joint alone
def first(k, lo, hi, step=0.25):
    out = []
    x = 0.0
    sgn = -1 if lo < 0 else 1
    q = [0.0] * 6
    for target, s in ((lo, -1), (hi, 1)):
        x = 0.0
        while (x - target) * s < 0:
            x += s * step
            q[k] = x
            h = hits(q, depth=False)
            if h:
                out.append((round(x, 2), sorted(h)[:3])); break
        else:
            out.append((None, []))
        q[k] = 0.0
    return out
print('joint5 alone first contact down/up:', first(4, -90, 90))
print('joint4 alone first contact down/up:', first(3, -97, 90))
# joint2 with joint3 at 0.5
q = [0, 0, 0.5, 0, 0, 0]
x = 0.0
while x < 210:
    x += 0.5; q[1] = x
    h = hits(q, depth=False)
    if h:
        print('joint2 with joint3 0.5: first contact at', x, sorted(h)[:3]); break
# stops: contact angle check with the scorer's stop model at 0.25 inside / outside
r3 = S.rule3(d, model, urdf)
for j in r3['joints']:
    print(j['module'], 'stops', j.get('stop_contacts_deg'), 'urdf', j.get('urdf_lower_deg'), j.get('urdf_upper_deg'), 'engagement', j.get('engagement_mm'))
r5 = S.rule5(d, model)
for L in r5['links']:
    print(L['name'], 'web %.4f' % L['web_min'], 'webs', dict((k, round(v, 4)) for k, v in L['web'].items()), 'to_ribbon', dict((k, round(v, 3)) for k, v in L['opening_to_ribbon'].items()), 'ring min %.3f' % min(x['ring'] for x in L['rings']), 'ring min by face', dict((f, round(min(x['ring'] for x in L['rings'] if x['face'] == f), 3)) for f in set(x['face'] for x in L['rings'])), L['screws_covered'])
