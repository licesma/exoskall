"""EXO-472 screenshots, TAG exo472: the generated YAM arm in `yam arm exo472`.

Whole arm iso / side / top / front, and close-ups of the base joint (Y1, link_Y12, Y2), of the
flat edge-entry plate link_Y23 (its whole length, its Y2 rotor end and its Y3 stator end), of
the elbow (Y3 with link_Y23 and link_Y34 stacked on it) and of the wrist end (Y4..Y6, link_Y45,
link_Y56). Nothing is posed: every occurrence stays where the builder put it (URDF q = 0).
Camera targets are read off the PLACED module wrappers, not off the plan.

Run: /usr/bin/python3 tools/fusion_run.py tools/bridge_scripts/shot_exo472.py --timeout 600
A wrapper may set SHOTS = ('iso', ...) to retake some.
"""
import math

DOC = 'yam arm exo472'
ARM = 'generated_yam_arm'
OUT = '/Users/esteban/repos/exo/gento_luna/exo/screenshots/'
TAG = 'exo472'
SHOTS = globals().get('SHOTS')
_log = log


def log(m):   # noqa: F811
    _log(str(m).encode('ascii', 'backslashreplace').decode())


if app.activeDocument is None or app.activeDocument.name != DOC:
    raise RuntimeError('the active document is %r, not %r - stopping'
                       % (app.activeDocument.name if app.activeDocument else None, DOC))
design = adsk.fusion.Design.cast(app.activeProduct)
root = design.rootComponent
vp = app.activeViewport
arm = None
for i in range(root.occurrences.count):
    o = root.occurrences.item(i)
    o.isLightBulbOn = (o.component.name == ARM)
    if o.component.name == ARM:
        arm = o
if arm is None:
    raise RuntimeError('%s is not in %s' % (ARM, DOC))


def bulbs(occ):
    n = 0
    for j in range(occ.childOccurrences.count):
        c = occ.childOccurrences.item(j)
        if not c.isLightBulbOn:
            c.isLightBulbOn = True
            n += 1
        n += bulbs(c)
    return n


log('%d light bulb(s) switched on under %s' % (bulbs(arm), ARM))
kids = dict((arm.childOccurrences.item(i).component.name, arm.childOccurrences.item(i))
            for i in range(arm.childOccurrences.count))
P = {}
Z = {}
for nm, o in kids.items():
    if nm.startswith('GY'):
        m = o.transform.asArray()
        lab = nm.split('_')[0][1:]
        P[lab] = [m[3] * 10.0, m[7] * 10.0, m[11] * 10.0]
        Z[lab] = [m[2], m[6], m[10]]
log('module origins (mm): %s' % ', '.join('%s (%.1f %.1f %.1f)' % ((k,) + tuple(v))
                                          for k, v in sorted(P.items())))


def save(name):
    h = int(round(1600.0 * vp.height / vp.width))
    path = OUT + '%s_%s.png' % (TAG, name)
    ok = vp.saveAsImageFile(path, 1600, h)
    log('  %-20s -> %s (%s)' % (name, path, ok))


def shoot(name, tgt_mm, d_world, dist_cm, ext_cm, up):
    if SHOTS and name not in SHOTS:
        return
    n = math.sqrt(sum(v * v for v in d_world)) or 1.0
    t = adsk.core.Point3D.create(tgt_mm[0] / 10.0, tgt_mm[1] / 10.0, tgt_mm[2] / 10.0)
    cam = vp.camera
    cam.isFitView = False
    cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
    cam.target = t
    cam.eye = adsk.core.Point3D.create(t.x + dist_cm * d_world[0] / n,
                                       t.y + dist_cm * d_world[1] / n,
                                       t.z + dist_cm * d_world[2] / n)
    cam.upVector = adsk.core.Vector3D.create(*up)
    cam.viewExtents = ext_cm
    cam.isSmoothTransition = False
    vp.camera = cam
    adsk.doEvents()
    vp.camera = cam
    adsk.doEvents()
    vp.refresh()
    adsk.doEvents()
    save(name)


def mid(*ps):
    return [sum(p[i] for p in ps) / len(ps) for i in range(3)]


def box_of(occs):
    lo, hi = [1e9] * 3, [-1e9] * 3
    for o in occs:
        bb = o.boundingBox
        for i, k in enumerate('xyz'):
            lo[i] = min(lo[i], getattr(bb.minPoint, k) * 10.0)
            hi[i] = max(hi[i], getattr(bb.maxPoint, k) * 10.0)
    return lo, hi


ASPECT = float(vp.width) / float(vp.height)


def plate(lab):
    """Centre of the landing plate under module `lab` (its frame z -28.5), mm."""
    return [P[lab][i] - 28.5 * Z[lab][i] for i in range(3)]


def fit(name, d, pts, pad, up=(0, 0, 1), margin=1.12):
    """Orthographic view along -d framing the spheres (pts, pad mm) with `margin`."""
    n = math.sqrt(sum(v * v for v in d))
    f = [-v / n for v in d]
    u0 = [up[i] - sum(up[k] * f[k] for k in range(3)) * f[i] for i in range(3)]
    un = math.sqrt(sum(v * v for v in u0))
    u = [v / un for v in u0]
    r = [f[1] * u[2] - f[2] * u[1], f[2] * u[0] - f[0] * u[2], f[0] * u[1] - f[1] * u[0]]
    pr = [sum(p[i] * r[i] for i in range(3)) for p in pts]
    pu = [sum(p[i] * u[i] for i in range(3)) for p in pts]
    pf = [sum(p[i] * f[i] for i in range(3)) for p in pts]
    cr, cu, cf = (min(pr) + max(pr)) / 2, (min(pu) + max(pu)) / 2, sum(pf) / len(pf)
    c = [cr * r[i] + cu * u[i] + cf * f[i] for i in range(3)]
    w, h = max(pr) - min(pr) + 2 * pad, max(pu) - min(pu) + 2 * pad
    ext = max(h, w / ASPECT) * margin / 10.0
    shoot(name, c, d, 200, ext, list(up))


ALL = [P[k] for k in P] + [plate(k) for k in ('Y2', 'Y3', 'Y4', 'Y5', 'Y6')]
UP = (0, 0, 1)
fit('arm_iso', [1.0, 1.0, 0.7], ALL, 45)
fit('arm_iso_back', [-1.0, -1.0, 0.7], ALL, 45)
fit('arm_side', [0.0, 1.0, 0.0], ALL, 45)
fit('arm_side_other', [0.0, -1.0, 0.0], ALL, 45)
fit('arm_top', [0.0, 0.0, 1.0], ALL, 45, up=(0, 1, 0))
fit('arm_front', [1.0, 0.0, 0.0], ALL, 45)
# base joint: Y1, link_Y12, Y2
fit('base_joint', [1.0, 0.8, 0.5], [P['Y1'], P['Y2'], plate('Y2')], 42)
# link_Y12's plate stands on Y1's rotor pad: from above, over the M3 counterbores
fit('base_pad_top', [0.35, -0.25, 1.0], [P['Y1'], [P['Y1'][0], P['Y1'][1] + 9.4, P['Y1'][2] + 40]], 34,
    up=(0, 1, 0))
fit('base_joint_under', [0.9, -1.0, -0.35], [P['Y1'], P['Y2'], plate('Y2')], 42)
# link_Y23: the whole flat plate, then each end
fit('link_Y23', [0.25, 1.0, 0.45], [P['Y2'], plate('Y3')], 34)
fit('link_Y23_Y3_end', [0.6, 1.0, 0.8], [plate('Y3')], 40)
fit('link_Y23_Y3_end_under', [-0.5, -0.35, -0.8], [plate('Y3'), P['Y3']], 40)
fit('link_Y23_Y2_end', [0.5, 1.0, 0.7], [P['Y2']], 40)
# the elbow: Y3 with both plates
fit('elbow', [-1.0, 0.5, 0.45], [P['Y3'], plate('Y3')], 42)
# the wrist end: Y4..Y6
W = [P['Y4'], P['Y5'], P['Y6'], plate('Y5'), plate('Y6')]
fit('wrist', [1.0, 0.9, 0.6], W, 42)
fit('wrist_back', [-0.6, -1.0, 0.5], W, 42)

for i in range(root.occurrences.count):
    root.occurrences.item(i).isLightBulbOn = True
cam = vp.camera
cam.isFitView = True
vp.camera = cam
log('EXO-472 screenshots done; nothing was posed and every root occurrence is visible again')
