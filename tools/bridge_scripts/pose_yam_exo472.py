"""EXO-472 (for the EXO-516 review): pose the BUILT YAM arm at the Codex collision witnesses by
temporary occurrence transforms, measure the interference on the solids, then put every
occurrence back exactly where the builder placed it (checked) and save `yam arm exo472`.

Kinematics are the URDF's own (product of exponentials about the home-pose joint axes, from
`own_fk` in measure_yam_exo472.py, nothing of the generator): module wrapper GYj moves with
joints 1..j-1 (its stator is on the parent side), link_Yj(j+1) with joints 1..j.

What is reported per pose: every interference hit of one Fusion run over the whole arm that is
NOT already present at home with the same two labels and volume (rigid-group internals, the race
clamps and the home FAILs are pose-independent and drop out), split into
  * ROTOR  - link_Yk(k+1) against module Yk's rotor-side parts (rotor bottom, M3 bolts / nuts,
             horn screws, bearing): an artefact of turning the link while the module copy's
             rotor stays drawn at home; in the machine they turn together;
  * REAL   - everything else, with volume and depth (smallest extent of the overlap box).

Run: /usr/bin/python3 tools/fusion_run.py tools/bridge_scripts/pose_yam_exo472.py --timeout 1500
A wrapper may set POSES (list of (name, {joint: deg})) and SHOT (pose name to photograph).
"""
import importlib
import math
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, '/Users/esteban/repos/exo/fusion_scripts/BuildArm')
import armgen, BuildArm, BuildArmGen  # noqa: E401
importlib.reload(armgen); importlib.reload(BuildArm); importlib.reload(BuildArmGen)

DOC = 'yam arm exo472'
SPEC = BuildArmGen.YAM_SPEC
POSES = globals().get('POSES') or [
    ('j4_m70', {'joint4': -70.0}),
    ('j2_150_j3_15_j4_m45', {'joint2': 150.0, 'joint3': 15.0, 'joint4': -45.0}),
    ('j4_m25', {'joint4': -25.0}),
]
SHOT = globals().get('SHOT', 'auto')
OUT = '/Users/esteban/repos/exo/gento_luna/exo/screenshots/'
ROTOR_SIDE = ('inner_bottom', 'M3x18 bolt', 'nut', 'screw', '5972K159')
_log = log


def log(m):   # noqa: F811
    _log(str(m).encode('ascii', 'backslashreplace').decode())


if app.activeDocument is None or app.activeDocument.name != DOC:
    raise RuntimeError('the active document is %r, not %r - stopping'
                       % (app.activeDocument.name if app.activeDocument else None, DOC))
design = adsk.fusion.Design.cast(app.activeProduct)
root = design.rootComponent
arm = [root.occurrences.item(i) for i in range(root.occurrences.count)
       if root.occurrences.item(i).component.name == SPEC['name']][0]
kids = dict((arm.childOccurrences.item(i).component.name, arm.childOccurrences.item(i))
            for i in range(arm.childOccurrences.count))
_src = open('/Users/esteban/repos/exo/tools/bridge_scripts/measure_yam_exo472.py').read()
_ns = {'math': math, 'ET': ET}
exec(compile(_src[_src.index('def dot(a, b):'):_src.index('def wrapper(lab):')], 'own_fk', 'exec'),
     _ns)
fk = _ns['own_fk'](SPEC['urdf'])
shift_cm = [(fk[SPEC['origin_at']][0][i] - SPEC['offset'][i]) * 100.0 for i in range(3)]
JN = [j['name'] for j in SPEC['derived']]           # joint1..joint6
LAB = [j['label'] for j in SPEC['derived']]         # Y1..Y6
lim = {}
for j in ET.parse(SPEC['urdf']).getroot().findall('joint'):
    L = j.find('limit')
    if L is not None:
        lim[j.get('name')] = (math.degrees(float(L.get('lower'))), math.degrees(float(L.get('upper'))))


def wrapper_name(lab):
    return [k for k in kids if k.startswith('G%s_' % lab)][0]


def mat(a):
    return [a[0:4], a[4:8], a[8:12], a[12:16]]


def mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rot(axis, p, deg):
    """4x4 rotation by deg about the line through p (cm) along the unit axis."""
    t = math.radians(deg)
    x, y, z = axis
    c, s, C = math.cos(t), math.sin(t), 1 - math.cos(t)
    R = [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
         [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
         [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]
    tr = [p[i] - sum(R[i][k] * p[k] for k in range(3)) for i in range(3)]
    return [R[0] + [tr[0]], R[1] + [tr[1]], R[2] + [tr[2]], [0, 0, 0, 1]]


def flat(M):
    return [v for row in M for v in row]


home = dict((n, kids[n].transform.asArray()) for n in kids)


def set_m(name, M):
    m = adsk.core.Matrix3D.create()
    m.setWithArray(flat(M))
    BuildArm.set_occ_matrix(kids[name], m, arm)


def pose(q):
    """Place every wrapper and link for joint angles q {joint name: deg}."""
    T = [[[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]]
    for k, jn in enumerate(JN):
        p_m, a = fk[jn]
        p_cm = [p_m[i] * 100.0 - shift_cm[i] for i in range(3)]
        T.append(mul(T[-1], rot(a, p_cm, q.get(jn, 0.0))))
    for k, lab in enumerate(LAB):
        set_m(wrapper_name(lab), mul(T[k], mat(home[wrapper_name(lab)])))
        ln = 'g_link_%s%s' % (lab, LAB[k + 1][1:]) if k + 1 < len(LAB) else None
        if ln in kids:
            set_m(ln, mul(T[k + 1], mat(home[ln])))
    adsk.doEvents()
    return T


def module_origins():
    out = {}
    for lab in LAB:
        m = kids[wrapper_name(lab)].transform.asArray()
        out[lab] = (m[3] * 10, m[7] * 10, m[11] * 10)
    return out


def all_hits():
    bodies, _n = BuildArm.collect_bodies(arm)
    return BuildArm.analyze_interference(design, bodies)


def key(h):
    return (tuple(sorted((h[0], h[1]))), round(h[2], 2))


def depth(bb):
    return -1.0 if bb is None else min(bb[1][i] - bb[0][i] for i in range(3))


log('URDF limits (deg): %s' % ', '.join('%s %.1f..%.1f' % (j, lim[j][0], lim[j][1]) for j in JN))
results = []
try:
    pose({})
    base = {}
    for h in all_hits():
        base[key(h)] = base.get(key(h), 0) + 1
    log('home: %d hits in one run over the whole arm (the reference that drops out)'
        % sum(base.values()))
    for name, q in POSES:
        for jn, d in q.items():
            if not (lim[jn][0] - 1e-9 <= d <= lim[jn][1] + 1e-9):
                log('  NOTE %s: %s %.1f deg is OUTSIDE the URDF range %.1f..%.1f'
                    % (name, jn, d, lim[jn][0], lim[jn][1]))
        pose(q)
        org = module_origins()
        left = dict(base)
        real, rotor = [], []
        for h in all_hits():
            k = key(h)
            if left.get(k, 0) > 0:
                left[k] -= 1
                continue
            a, b, vol, bb = h
            link = [x for x in (a, b) if x.startswith('g_link_Y')]
            other = [x for x in (a, b) if not x.startswith('g_link_Y')]
            is_rotor = False
            if len(link) == 1 and other and bb is not None and any(t in other[0] for t in ROTOR_SIDE):
                kk = link[0].split('g_link_Y')[1][0]
                c = [(bb[0][i] + bb[1][i]) / 2 for i in range(3)]
                near = min(LAB, key=lambda l: sum((c[i] - org[l][i]) ** 2 for i in range(3)))
                is_rotor = near == 'Y' + kk
            (rotor if is_rotor else real).append(h)
        gone = sum(v for v in left.values() if v > 0)
        log('')
        log('POSE %s %s: %d REAL new hit(s), %d rotor-turn artefact(s), %d home hit(s) gone'
            % (name, q, len(real), len(rotor), gone))
        for a, b, vol, bb in sorted(real, key=lambda h: -h[2]):
            c = [(bb[0][i] + bb[1][i]) / 2 for i in range(3)] if bb else None
            near = min(LAB, key=lambda l: sum((c[i] - org[l][i]) ** 2 for i in range(3))) if c else '?'
            log('    REAL %s <-> %s  %.3f mm3, depth %.3f mm, box centre %s (nearest module %s)'
                % (a, b, vol, depth(bb), c and ['%.1f' % v for v in c], near))
        for a, b, vol, bb in rotor:
            log('    rotor-turn artefact %s <-> %s  %.3f mm3' % (a, b, vol))
        results.append((name, q, real))
    worst = max(results, key=lambda r: max([h[2] for h in r[2]] or [0.0]))
    if SHOT and worst[2]:
        name, q, real = worst if SHOT == 'auto' else [r for r in results if r[0] == SHOT][0]
        pose(q)
        h = max(real, key=lambda x: x[2])
        bb = h[3]
        c = [(bb[0][i] + bb[1][i]) / 20.0 for i in range(3)]
        vp = app.activeViewport
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            o.isLightBulbOn = (o.component.name == SPEC['name'])
        for d_, ext, tag in (([1.0, 1.0, 0.7], 45.0, 'arm'), ([1.0, 0.6, 0.5], 12.0, 'hit')):
            n = math.sqrt(sum(v * v for v in d_))
            cam = vp.camera
            cam.isFitView = False
            cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
            lo, hi = arm.boundingBox.minPoint, arm.boundingBox.maxPoint
            t = (adsk.core.Point3D.create((lo.x + hi.x) / 2, (lo.y + hi.y) / 2, (lo.z + hi.z) / 2)
                 if tag == 'arm' else adsk.core.Point3D.create(*c))
            cam.target = t
            cam.eye = adsk.core.Point3D.create(t.x + 200 * d_[0] / n, t.y + 200 * d_[1] / n,
                                               t.z + 200 * d_[2] / n)
            cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
            cam.viewExtents = ext
            cam.isSmoothTransition = False
            vp.camera = cam
            adsk.doEvents()
            vp.camera = cam
            adsk.doEvents()
            path = OUT + 'exo472_collision_%s_%s.png' % (name, tag)
            ok = vp.saveAsImageFile(path, 1600, int(round(1600.0 * vp.height / vp.width)))
            log('  screenshot %s -> %s (%s); worst hit %s <-> %s %.3f mm3'
                % (tag, path, ok, h[0], h[1], h[2]))
        for i in range(root.occurrences.count):
            root.occurrences.item(i).isLightBulbOn = True
finally:
    for n, a in home.items():
        set_m(n, mat(a))
    adsk.doEvents()
    worst_d = max(max(abs(x - y) for x, y in zip(kids[n].transform.asArray(), a))
                  for n, a in home.items())
    log('')
    log('every occurrence put back at its built transform: largest matrix entry difference %.1e'
        % worst_d)
    if worst_d > 1e-9:
        raise RuntimeError('the arm is NOT back at home (%.3e) - not saving' % worst_d)
    log('save: %s' % app.activeDocument.save('EXO-472 posed for the EXO-516 witnesses and put back'))
