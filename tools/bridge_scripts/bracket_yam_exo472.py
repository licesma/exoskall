"""EXO-472: bracket the link-stop contact in FUSION, on the built YAM solids, for every joint a
link carries the stop of (Y1..Y5; Y6 has no link after it, so nothing carries its stop).

`bracket_exo218.py` for the YAM document, with the rotation taken off the URDF itself: the
limits are read from yam.urdf with ElementTree and the link occurrence is turned by q about the
URDF joint axis (own forward kinematics, the one `measure_yam_exo472.py` uses) through the placed
module's origin - so nothing here depends on the generator's axis signs or frames. A quarter of a
degree INSIDE each URDF limit must give no link-vs-STATOR interference, a quarter OUTSIDE must
give one, and q = 0 none. Link-vs-rotor / bearing hits are excluded (in the machine the rotor
turns with the link; only this script's rotation leaves it behind, EXO-204). Every link is put
back at identity afterwards.

Run: /usr/bin/python3 tools/fusion_run.py tools/bridge_scripts/bracket_yam_exo472.py --timeout 1500
A wrapper may set ONLY = ('Y1', 'Y2') to split the run.
"""
import importlib
import math
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, '/Users/esteban/repos/exo/fusion_scripts/BuildArm')
sys.path.insert(0, '/Users/esteban/repos/exo/tools/bridge_scripts')
import armgen, BuildArm, BuildArmGen  # noqa: E401
importlib.reload(armgen); importlib.reload(BuildArm); importlib.reload(BuildArmGen)

DOC = 'yam arm exo472'
SPEC = BuildArmGen.YAM_SPEC
ONLY = globals().get('ONLY') or ('Y1', 'Y2', 'Y3', 'Y4', 'Y5', 'Y6')
BRACKET = math.radians(0.25)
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

# the measure script's own FK (copied there from tools/pair_property_test.py)
_src = open('/Users/esteban/repos/exo/tools/bridge_scripts/measure_yam_exo472.py').read()
_ns = {'math': math, 'ET': ET}
exec(compile(_src[_src.index('def dot(a, b):'):_src.index('def wrapper(lab):')], 'own_fk', 'exec'),
     _ns)
fk = _ns['own_fk'](SPEC['urdf'])
lim = {}
for j in ET.parse(SPEC['urdf']).getroot().findall('joint'):
    L = j.find('limit')
    if L is not None:
        lim[j.get('name')] = (float(L.get('lower')), float(L.get('upper')))


def wrapper_of(lab):
    return [k for k in kids if k.startswith('G%s_' % lab)][0]


def stator_label(lab):
    st = BuildArm.module_stator_occ(kids[wrapper_of(lab)].childOccurrences.item(0), in_context=True)
    return st.component.name + '/'


def hits(gname, lab, stator):
    bodies = adsk.core.ObjectCollection.create()
    for nm in (gname, wrapper_of(lab)):
        bs, _n = BuildArm.collect_bodies(kids[nm])
        for j in range(bs.count):
            bodies.add(bs.item(j))
    out, other = [], []
    for a, b, vol, bb in BuildArm.analyze_interference(design, bodies):
        if armgen.classify_interference(a, b, bb) != 'FAIL':
            continue
        link_side = [x for x in (a, b) if x.startswith(gname + '/')]
        st_side = [x for x in (a, b) if x.startswith(stator)]
        (out if (link_side and st_side) else other).append((a, b, vol))
    return out, other


rows = []
for name, a, b, pad_r, width in [(L['name'], L['a'], L['b'], L['pad_r'], L['width'])
                                 for L in SPEC['links']]:
    if a not in ONLY:
        continue
    gname = 'g_' + name
    if gname not in kids:
        log('%s NOT BUILT - nothing carries its stop' % a)
        rows.append((a, False))
        continue
    jn = [j['name'] for j in SPEC['derived'] if j['label'] == a][0]
    lo, hi = lim[jn]
    p_w, a_w = fk[jn]
    m0 = kids[wrapper_of(a)].transform.asArray()
    org = adsk.core.Point3D.create(m0[3], m0[7], m0[11])
    stator = stator_label(a)
    occ = kids[gname]

    def place(q):
        m = adsk.core.Matrix3D.create()
        m.setToRotation(q, adsk.core.Vector3D.create(*a_w), org)
        BuildArm.set_occ_matrix(occ, m, arm)
        adsk.doEvents()

    log('%s %s (%s): URDF limits %+.5f .. %+.5f deg, turned about the URDF axis (%+.6f %+.6f '
        '%+.6f) through the module origin; stator %s'
        % (a, jn, gname, math.degrees(lo), math.degrees(hi), a_w[0], a_w[1], a_w[2], stator[:-1]))
    ok = True
    for what, q0 in (('lower', lo), ('upper', hi)):
        q_in = q0 + BRACKET if what == 'lower' else q0 - BRACKET
        q_out = q0 - BRACKET if what == 'lower' else q0 + BRACKET
        place(q_in)
        h_in, o_in = hits(gname, a, stator)
        place(q_out)
        h_out, o_out = hits(gname, a, stator)
        good = (not h_in) and bool(h_out)
        ok = ok and good
        log('    %-5s %+.5f deg: 0.25 INSIDE -> %d hit(s) %s [+%d excluded]; 0.25 OUTSIDE -> %d '
            'hit(s) %s [+%d excluded]   %s'
            % (what, math.degrees(q0), len(h_in), ('%s<->%s %.3f mm3' % h_in[0]) if h_in else '',
               len(o_in), len(h_out), ('%s<->%s %.3f mm3' % h_out[0]) if h_out else '',
               len(o_out), 'PASS' if good else 'FAIL'))
    place(0.0)
    h0, o0 = hits(gname, a, stator)
    ok = ok and not h0
    log('    zero  %d link-vs-stator hit(s) [+%d excluded]   %s'
        % (len(h0), len(o0), 'PASS' if not h0 else 'FAIL'))
    m = occ.transform.asArray()
    ident = max(abs(m[k] - (1.0 if k in (0, 5, 10, 15) else 0.0)) for k in range(16))
    log('    %s back at identity: max matrix entry off %.1e' % (gname, ident))
    rows.append((a, ok))
for j in SPEC['derived']:
    if j['label'] in ONLY and j['label'] not in [r[0] for r in rows]:
        log('%s %s: NOT BRACKETED - no link carries its stop (last joint of the chain); the rule '
            'sizes it, whatever mounts on its rotor must carry it' % (j['label'], j['name']))
log('EXO-472 Fusion bracket: %s' % ', '.join('%s %s' % (l, 'PASS' if o else 'FAIL') for l, o in rows))
