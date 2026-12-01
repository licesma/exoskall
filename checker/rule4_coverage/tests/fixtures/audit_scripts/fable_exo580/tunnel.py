"""Rule 4 planted faults on Piper (baseline 0.993): a 4 x 4 mm strut fixed to the body that
carries module A2's stator, parallel to joint 2's axis, 270 mm out, in the sweep plane of
link_23's ribbon. P1: at the ribbon's home direction (the link is pierced at home).
P2: 20 deg further (joint2 can no longer pass it). Scorer's own Workspace, N samples."""
import sys, json, copy, math, time
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
N = int(sys.argv[1]) if len(sys.argv) > 1 else 600
which = sys.argv[2:] or ['base', 'P1', 'P2', 'P2truth']
S.C_POSE_SAMPLES = N; S.C_TASK_SAMPLES = 0; S.C_POS_ROBOT_SAMPLES = 100
e, base = fp.load('piper')
urdf = S.Urdf(fp.REPO + '/' + e['urdf'])
base.setdefault('arm_joints', list(e['arm_joints']))

def strut_box(q0_deg):
    """(centre, R, half extents) of the strut at angle q0 round joint 2, home coordinates."""
    m0 = S.Model(copy.deepcopy(base), urdf, e)
    L23 = [L for L in base['links'] if L['name'] == 'link_23'][0]
    sg = L23['centre_line'][0]
    p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
    t = S.unit(S.sub(p1, p0))
    k = 1                                   # joint 2 = module index 1
    axis, pt = m0.axis[k], m0.frames[k][1]
    P = S.add(p0, S.mul(t, 270.0))
    Tq = S.rot_about_line(axis, pt, math.radians(q0_deg))
    Pq = S.xf(Tq, P)
    tq = S.mv(Tq[0], t)
    wd = S.cross(axis, tq)
    return Pq, S.from_cols(axis, tq, wd), (15.0, 2.0, 2.0)


def run(tag, d, iv_override=None, strut=None):
    t0 = time.time()
    model = S.Model(d, urdf, e)
    if strut is not None:
        c, R, h = strut_box(strut)
        model._add(S.Part('strut', 1, [S.Prim('box', h, R, c)], 1, 'strut'))
        model.body_sphere = []
        for parts in model.body_parts:
            if not parts:
                model.body_sphere.append(None); continue
            cc = (sum(p.c[0] for p in parts) / len(parts), sum(p.c[1] for p in parts) / len(parts), sum(p.c[2] for p in parts) / len(parts))
            model.body_sphere.append((cc, max(S.norm(S.sub(p.c, cc)) + p.r for p in parts)))
    r3 = S.rule3(d, model, urdf)
    if iv_override:
        for j, iv in iv_override.items():
            r3['joints'][j]['device_interval_deg'] = list(iv)
    names = d['arm_joints']
    # joint 2 alone: where is it blocked (1 deg steps), reference pose otherwise
    iv = S.intervals(model, urdf, names, r3)
    ref = [math.radians(v[2]) for v in iv]
    blocked = []
    a, b = iv[1][0], iv[1][1]
    x = a
    while x <= b + 1e-9:
        q = list(ref); q[1] = math.radians(x)
        Ts = model.body_T(q)
        hit = any(model.pair_hits(i, j, Ts, first_only=True) for i in range(model.n + 1) for j in range(i + 1, model.n + 1))
        if hit:
            blocked.append(x)
        x += 1.0
    home = fp.home_hits(model, urdf, names)
    ws = S.Workspace(model, urdf, e, r3).run(with_collisions=True)
    v = ws['C_pose_cf']
    print('%-8s rule 4 (C_pose_cf) %.3f -> %s at 95 %%; C_conf_cf %.3f; home collisions %d %s; joint2 alone blocked at %s (of %.0f..%.0f); %.0f s' % (
        tag, v, 'PASS' if v >= 0.95 else 'FAIL', ws['C_conf_cf'], len(home), home[:2],
        ('%.0f..%.0f deg' % (blocked[0], blocked[-1])) if blocked else 'nowhere', a, b, time.time() - t0))
    sys.stdout.flush()

for w in which:
    if w == 'base':
        run('base', copy.deepcopy(base))
    elif w == 'P1':
        run('P1', copy.deepcopy(base), strut=0.0)
    elif w == 'P2':
        run('P2', copy.deepcopy(base), strut=20.0)
    elif w == 'P2truth':
        # what the device can really reach with the P2 strut: joint2 from its lower stop to the strut
        run('P2truth', copy.deepcopy(base), {1: (0.0, 13.0)})
