"""EXO-472: MEASURE the built YAM arm in `yam arm exo472` on its solids (EXO-63, EXO-218).

Every number below is read off the B-rep of the built bodies (faces, edges, point containment,
Fusion's interference analysis), except where a line says PLAN. Frames: a module's frame is
read from its placed wrapper occurrence and checked against its own stator solid (outer
cylinder axis, underside plane), then against an INDEPENDENT forward kinematics of the URDF
(`own_fk`, copied from tools/pair_property_test.py, which shares no code with the generator).

  1. module axes vs the URDF (solid stator cylinder + wrapper transform vs own FK);
  2. each link's two ends: rotor end (joint face -8.0 on the rotor bottom's joint face, journal
     axis on the module axis, contact sampled), stator end (mating face on the stator
     underside -24.5, contact sampled), the three insert holes against the module's inserts;
  3. the actuator opening on the solid against the XL330 body, the web round it and the flat
     ring round every insert hole, from the edges of the plate's two planar faces;
  4. interference over the whole arm, EVERY hit listed with its class.

Run: /usr/bin/python3 tools/fusion_run.py tools/bridge_scripts/measure_yam_exo472.py --timeout 900
Set ONLY = ('axes', 'ends', 'interference') subsets through a wrapper to split the run.
"""
import importlib
import math
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, '/Users/esteban/repos/exo/fusion_scripts/BuildArm')
import armgen, sweepgen, pairgen, BuildArm, BuildArmGen  # noqa: E401
importlib.reload(armgen); importlib.reload(sweepgen); importlib.reload(pairgen)
importlib.reload(BuildArm); importlib.reload(BuildArmGen)

DOC = 'yam arm exo472'
ONLY = globals().get('ONLY') or ('axes', 'ends', 'interference')
SPEC = BuildArmGen.YAM_SPEC
_log = log


def log(m):   # noqa: F811
    _log(str(m).encode('ascii', 'backslashreplace').decode())


if app.activeDocument is None or app.activeDocument.name != DOC:
    raise RuntimeError('the active document is %r, not %r - stopping (nothing measured)'
                       % (app.activeDocument.name if app.activeDocument else None, DOC))
design = adsk.fusion.Design.cast(app.activeProduct)
root = design.rootComponent
arm = [root.occurrences.item(i) for i in range(root.occurrences.count)
       if root.occurrences.item(i).component.name == SPEC['name']]
if len(arm) != 1:
    raise RuntimeError('%d occurrences named %s' % (len(arm), SPEC['name']))
arm = arm[0]
kids = dict((arm.childOccurrences.item(i).component.name, arm.childOccurrences.item(i))
            for i in range(arm.childOccurrences.count))
log('document %r, arm %s: %s' % (DOC, arm.component.name, ', '.join(sorted(kids))))
LABS = [j['label'] for j in SPEC['derived']]
NAMES = dict((j['label'], j['name']) for j in SPEC['derived'])


# ---------------- small helpers ----------------
def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return [v / n for v in a]


def own_fk(urdf):
    """Joint origin (m) and unit axis of every joint at q = 0, from the URDF text alone
    (tools/pair_property_test.py `own_fk`, copied so nothing of the generator is used)."""
    def rpy(r, p_, y):
        cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p_), math.sin(p_),
                                  math.cos(y), math.sin(y))
        Rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
        Ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
        Rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]

        def mm(A, B):
            return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        return mm(Rz, mm(Ry, Rx))
    rt = ET.parse(urdf).getroot()
    J = dict((j.get('name'), j) for j in rt.findall('joint'))
    parent_of = dict((j.find('child').get('link'), j.get('name')) for j in J.values())
    out = {}
    for name, j in J.items():
        chain, n = [], name
        while True:
            chain.append(J[n])
            pl = J[n].find('parent').get('link')
            if pl not in parent_of:
                break
            n = parent_of[pl]
        R = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
        tt = [0.0, 0.0, 0.0]
        for jj in reversed(chain):
            o = jj.find('origin')
            xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
            ang = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
            tt = [tt[i] + sum(R[i][k] * xyz[k] for k in range(3)) for i in range(3)]
            Rj = rpy(*ang)
            R = [[sum(R[i][k] * Rj[k][c] for k in range(3)) for c in range(3)] for i in range(3)]
        ax = jj.find('axis')
        av = [float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split()]
        out[name] = (tt, unit([sum(R[i][k] * av[k] for k in range(3)) for i in range(3)]))
    return out


def wrapper(lab):
    w = [k for k in kids if k.startswith('G%s_' % lab)]
    if len(w) != 1:
        raise RuntimeError('%s: %d wrappers' % (lab, len(w)))
    return kids[w[0]]


def frame_of(lab):
    """(R columns, t mm) of the placed wrapper, world (the arm occurrence is at identity)."""
    m = wrapper(lab).transform.asArray()
    R = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]]
    t = [m[3] * 10.0, m[7] * 10.0, m[11] * 10.0]
    return BuildArm.Frame(R, t)


def walk_bodies(occ, path=''):
    out = []
    p = path + '>' + occ.component.name if path else occ.component.name
    for i in range(occ.bRepBodies.count):
        out.append((p + '/' + occ.bRepBodies.item(i).name, occ.bRepBodies.item(i)))
    for i in range(occ.childOccurrences.count):
        out += walk_bodies(occ.childOccurrences.item(i), p)
    return out


def module_occ(lab):
    w = wrapper(lab)
    return w.childOccurrences.item(0)


def stator_body(lab):
    st = BuildArm.module_stator_occ(module_occ(lab), in_context=True)
    if st is None:
        raise RuntimeError('%s: no stator found on the solid' % lab)
    return st.bRepBodies.item(0)


def cyl_faces(body, r_mm, tol=0.01):
    out = []
    for i in range(body.faces.count):
        f = body.faces.item(i)
        g = f.geometry
        if isinstance(g, adsk.core.Cylinder) and abs(g.radius * 10.0 - r_mm) < tol:
            out.append((f, [g.origin.x * 10, g.origin.y * 10, g.origin.z * 10],
                        unit([g.axis.x, g.axis.y, g.axis.z])))
    return out


def plane_faces(body, F, axis_local, value, tol=0.01):
    """Planar faces of `body` whose plane, in frame F, is square to the local axis and sits at
    `value` along it. Returns [(face, outward normal . axis)]."""
    a_w = armgen.matvec(F.R, axis_local)
    out = []
    for i in range(body.faces.count):
        f = body.faces.item(i)
        g = f.geometry
        if not isinstance(g, adsk.core.Plane):
            continue
        n = [g.normal.x, g.normal.y, g.normal.z]
        if abs(abs(dot(n, a_w)) - 1.0) > 1e-6:
            continue
        p = F.local(g.origin)
        if abs(dot(p, axis_local) - value) < tol:
            ok, nn = f.evaluator.getNormalAtPoint(f.pointOnFace)
            sgn = -1.0 if f.isParamReversed else 1.0
            out.append((f, sgn * dot([nn.x, nn.y, nn.z], a_w)))
    return out


IN = (adsk.fusion.PointContainment.PointInsidePointContainment,
      adsk.fusion.PointContainment.PointOnPointContainment)


def solid(body, F, p):
    return body.pointContainment(F.point(p)) in IN


def edge_points(e):
    """The edge as a polyline, world Point3D (chord tolerance 0.005 mm, as hole_ring_probe)."""
    ev = e.evaluator
    ok, p0, p1 = ev.getParameterExtents()
    ok, pts = ev.getStrokes(p0, p1, 0.0005)
    if not ok or not pts:
        raise RuntimeError('cannot stroke an edge')
    return list(pts)


def seg_dist(p, a, b):
    d = [b[0] - a[0], b[1] - a[1]]
    L2 = d[0] * d[0] + d[1] * d[1]
    t = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / L2))
    return math.hypot(p[0] - a[0] - t * d[0], p[1] - a[1] - t * d[1])


def loop_polys(face, F):
    """Each loop of a planar face as (isOuter, [polyline per edge, (x, y) in F, mm])."""
    out = []
    for li in range(face.loops.count):
        lp = face.loops.item(li)
        polys = []
        for ei in range(lp.edges.count):
            polys.append([tuple(F.local(q)[:2]) for q in edge_points(lp.edges.item(ei))])
        out.append((lp.isOuter, polys))
    return out


def poly_min_dist(polys_a, polys_b, near=None):
    """Smallest distance between two sets of 2D polylines (segment to segment: the two sets
    do not cross, so it is the least endpoint-to-segment distance both ways). `near` =
    (x, y, r) skips segments of B farther than r from (x, y). Returns (d, point, point)."""
    best = None
    sa = [(p[k], p[k + 1]) for p in polys_a for k in range(len(p) - 1)]
    sb = [(p[k], p[k + 1]) for p in polys_b for k in range(len(p) - 1)]
    if near is not None:
        sb = [(a, b) for a, b in sb if min(math.hypot(a[0] - near[0], a[1] - near[1]),
                                          math.hypot(b[0] - near[0], b[1] - near[1])) <= near[2]]
    for a1, a2 in sa:
        for b1, b2 in sb:
            for p, q1, q2 in ((a1, b1, b2), (a2, b1, b2), (b1, a1, a2), (b2, a1, a2)):
                d = seg_dist(p, q1, q2)
                if best is None or d < best[0]:
                    best = (d, p, q1)
    return best


fk = own_fk(SPEC['urdf'])
off = SPEC['offset']
shift_own = [fk[SPEC['origin_at']][0][i] - off[i] for i in range(3)]
F = dict((lab, frame_of(lab)) for lab in LABS)

# ---------------- 1. axes ----------------
if 'axes' in ONLY:
    log('')
    log('1. MODULE AXES vs an INDEPENDENT URDF FK (own_fk), on the placed modules. Wrapper frame '
        'read from the occurrence; the stator SOLID checked against it (its r 27 outer cylinder '
        'axis and its underside plane z -24.5).')
    worst = (0.0, 0.0)
    for lab in LABS:
        Fm = F[lab]
        z = [Fm.R[i][2] for i in range(3)]
        st = stator_body(lab)
        cyls = cyl_faces(st, armgen.MODULE_R, 0.05)
        cang = cperp = None
        for f, o, a in cyls:
            ang = math.degrees(math.acos(min(1.0, abs(dot(a, z)))))
            d = sub(o, Fm.t)
            perp = norm([d[i] - dot(d, z) * z[i] for i in range(3)])
            cang = ang if cang is None else max(cang, ang)
            cperp = perp if cperp is None else max(cperp, perp)
        under = plane_faces(st, Fm, [0, 0, 1], armgen.STATOR_UNDERSIDE_Z)
        p_w, a_w = fk[NAMES[lab]]
        t_urdf = [Fm.t[i] / 1000.0 + shift_own[i] for i in range(3)]
        sgn = 1 if dot(z, a_w) > 0 else -1
        ang = math.degrees(math.acos(min(1.0, abs(dot(z, a_w)))))
        d = [(t_urdf[i] - p_w[i]) * 1000.0 for i in range(3)]
        along = dot(d, [sgn * v for v in a_w])
        perp = norm([d[i] - dot(d, a_w) * a_w[i] for i in range(3)])
        worst = (max(worst[0], ang), max(worst[1], perp))
        log('  %s %s: axis vs URDF %.2e deg (module +Z = %+d x URDF axis), origin off the URDF '
            'axis line %.2e mm, slide along it %+.3f mm | stator solid: %d r27 cylinder face(s), '
            'axis %.2e deg off the wrapper Z, %.2e mm off its origin; underside plane at -24.5: '
            '%d face(s), outward normal . Z %s'
            % (lab, NAMES[lab], ang, sgn, perp, along, len(cyls), -1 if cang is None else cang, -1 if cperp is None else cperp,
               len(under), ['%+.3f' % s for _f, s in under]))
    log('  worst: axis %.2e deg, origin off the axis line %.2e mm' % worst)

# ---------------- 2./3. link ends, opening, web, rings ----------------
if 'ends' in ONLY:
    log('')
    log('2./3. LINK ENDS on the solids (module frames from the wrappers; mm).')
    for name, a, b, pad_r, width in sweepgen.spec_links(SPEC):
        gname = 'g_' + name
        if gname not in kids:
            log('  %s NOT BUILT' % gname)
            continue
        lb = kids[gname].bRepBodies.item(0)
        FA, FB = F[a], F[b]
        log('  %s (%s rotor -> %s stator): volume %.1f mm3, %d faces' % (gname, a, b,
                                                                         lb.volume * 1000.0,
                                                                         lb.faces.count))
        # rotor end: journal axis, joint face, contact on the rotor bottom's joint face
        jr = cyl_faces(lb, armgen.TOP_JOURNAL_R, 0.01)
        za = [FA.R[i][2] for i in range(3)]
        for f, o, ax in jr:
            d = sub(o, FA.t)
            log('    rotor end: journal r %.3f axis %.2e deg off module %s Z, %.2e mm off its axis'
                % (armgen.TOP_JOURNAL_R, math.degrees(math.acos(min(1.0, abs(dot(ax, za))))),
                   a, norm([d[i] - dot(d, za) * za[i] for i in range(3)])))
        jf = plane_faces(lb, FA, [0, 0, 1], armgen.TOP_JOINT_Z)
        mod_bodies = walk_bodies(module_occ(a))
        bot = [(n, bd) for n, bd in mod_bodies
               if plane_faces(bd, FA, [0, 0, 1], armgen.TOP_JOINT_Z)
               and 'XL330' not in n and 'stator' not in n.split('>')[-1]]
        n_c = n_t = 0
        for k in range(36):
            th = math.radians(5.0 + 10.0 * k)
            for r in (9.0, 13.6):
                p_up = [r * math.cos(th), r * math.sin(th), armgen.TOP_JOINT_Z + 0.05]
                p_dn = [r * math.cos(th), r * math.sin(th), armgen.TOP_JOINT_Z - 0.05]
                n_t += 1
                if solid(lb, FA, p_up) and any(solid(bd, FA, p_dn) for _n, bd in bot):
                    n_c += 1
        log('    rotor end: link joint face(s) at module z %.1f: %d (outward normal . Z %s); '
            'module bodies with a face there: %s; contact (link 0.05 above AND rotor bottom 0.05 '
            'below) at %d of %d sample points (r 9.0 / 13.6, every 10 deg, holes included)'
            % (armgen.TOP_JOINT_Z, len(jf), ['%+.0f' % s for _f, s in jf],
               ', '.join(n.split('>')[-1] for n, _b in bot) or 'NONE', n_c, n_t))
        # stator end: mating face, contact on the stator underside
        st = stator_body(b)
        mf = plane_faces(lb, FB, [0, 0, 1], armgen.STATOR_UNDERSIDE_Z)
        sf = plane_faces(st, FB, [0, 0, 1], armgen.STATOR_UNDERSIDE_Z)
        n_c = n_t = n_hole = 0
        for k in range(72):
            th = math.radians(2.5 + 5.0 * k)
            for r in (21.5, 23.5, 25.5):
                q = [r * math.cos(th), r * math.sin(th)]
                p_up = q + [armgen.STATOR_UNDERSIDE_Z + 0.05]
                p_dn = q + [armgen.STATOR_UNDERSIDE_Z - 0.05]
                if not solid(st, FB, p_up):
                    continue
                n_t += 1
                if solid(lb, FB, p_dn):
                    n_c += 1
                else:
                    n_hole += 1
        log('    stator end: link face(s) at module %s z %.1f: %d (outward normal . Z %s); stator '
            'underside face(s) there: %d (normal . Z %s); where the stator has material 0.05 '
            'above, the link has material 0.05 below at %d of %d samples (r 21.5/23.5/25.5, '
            'every 5 deg; the misses are the insert holes and the mark)'
            % (b, armgen.STATOR_UNDERSIDE_Z, len(mf), ['%+.0f' % s for _f, s in mf], len(sf),
               ['%+.0f' % s for _f, s in sf], n_c, n_t))
        # inserts: link holes r HOLE_R square to Z_B vs the module's insert bodies
        zb = [FB.R[i][2] for i in range(3)]
        holes = []
        for f, o, ax in cyl_faces(lb, armgen.HOLE_R, 0.01):
            if abs(abs(dot(ax, zb)) - 1.0) > 1e-6:
                continue
            q = FB.local(adsk.core.Point3D.create(o[0] / 10, o[1] / 10, o[2] / 10))
            if math.hypot(q[0], q[1]) < armgen.INSERT_RADIUS + 3:
                holes.append(q[:2])
        ins = []
        for n, bd in walk_bodies(module_occ(b)):
            if 'insert' not in n.lower():
                continue
            cs = [(o, ax) for _f, o, ax in cyl_faces(bd, 0.0, 99.0)
                  if abs(abs(dot(ax, zb)) - 1.0) < 1e-6]
            if cs:
                q = FB.local(adsk.core.Point3D.create(cs[0][0][0] / 10, cs[0][0][1] / 10,
                                                      cs[0][0][2] / 10))
                ins.append((n.split('>')[-1], q[:2]))
        rows = []
        for nm, qi in ins:
            best = min(holes, key=lambda h: math.hypot(h[0] - qi[0], h[1] - qi[1])) if holes else None
            rows.append('%s at (%.3f, %.3f) r %.3f: link hole %s'
                        % (nm, qi[0], qi[1], math.hypot(*qi),
                           'NONE' if best is None else 'at (%.3f, %.3f), %.4f off its axis'
                           % (best[0], best[1], math.hypot(best[0] - qi[0], best[1] - qi[1]))))
        log('    inserts (module %s, on the solid): %d insert bodies, %d link holes O%.1f square '
            'to the plate: %s' % (b, len(ins), len(holes), 2 * armgen.HOLE_R, '; '.join(rows)))
        # actuator opening: the link's walls at x / y in frame B vs the XL330 body
        walls = {}
        for ax_i, lab_ in ((0, 'x'), (1, 'y')):
            axis = [1 if k == ax_i else 0 for k in range(3)]
            for f in range(lb.faces.count):
                fc = lb.faces.item(f)
                g = fc.geometry
                if not isinstance(g, adsk.core.Plane):
                    continue
                n = [g.normal.x, g.normal.y, g.normal.z]
                if abs(abs(dot(n, armgen.matvec(FB.R, axis))) - 1.0) > 1e-6:
                    continue
                c = FB.local(fc.pointOnFace)
                if fc.area * 100.0 > 20.0 and (abs(c[0]) < 13 and -12 < c[1] < 27
                        and armgen.STATOR_UNDERSIDE_Z - armgen.PAD_T - 1 < c[2]
                        < armgen.STATOR_UNDERSIDE_Z + 1):
                    walls.setdefault(lab_, []).append(round(c[ax_i], 4))
        xl = [(n, bd) for n, bd in walk_bodies(module_occ(b)) if 'XL330' in n and 'Body1' in n]
        box = BuildArmGen.body_box_in(xl[0][1], wrapper(b)) if xl else None
        log('    actuator opening (module %s frame, walls of the link inside the plate slab): x %s, '
            'y %s; XL330 Body1 box x %.3f..%.3f y %.3f..%.3f z %.3f..%.3f (PLAN opening x '
            '+-%.2f y %.2f..%.2f)'
            % (b, sorted(set(walls.get('x', []))), sorted(set(walls.get('y', []))),
               box[0][0], box[1][0], box[0][1], box[1][1], box[0][2], box[1][2],
               armgen.CUTOUT_X[1] + armgen.ACT_OPEN_MARGIN,
               armgen.CUTOUT_Y[0] - armgen.ACT_OPEN_MARGIN,
               armgen.CUTOUT_Y[1] + armgen.ACT_OPEN_MARGIN) if box else
            '    no XL330 Body1 found')
        # web, exact: the plate's rim cylinder (axis on Z_B) against the opening's far corners
        rims = []
        for f, o, ax in cyl_faces(lb, 0.0, 99.0):
            q = FB.local(adsk.core.Point3D.create(o[0] / 10, o[1] / 10, o[2] / 10))
            if abs(abs(dot(ax, zb)) - 1.0) < 1e-9 and math.hypot(q[0], q[1]) < 1e-3:
                r_ = f.geometry.radius * 10.0
                if r_ > armgen.STATOR_PAD_R - 0.5:
                    rims.append(r_)
        xw = max(abs(v) for v in walls.get('x', [0.0]))
        yw = max(walls.get('y', [0.0]))
        log('    plate rim cylinder(s) on the module %s axis: r %s; opening far corner (+-%.4f, %.4f) '
            'at r %.4f -> rim web %s (PLAN land_r and web: see the build report)'
            % (b, ['%.4f' % r_ for r_ in sorted(set(round(r_, 6) for r_ in rims))], xw, yw,
               math.hypot(xw, yw), ['%.4f' % (r_ - math.hypot(xw, yw))
                                     for r_ in sorted(set(round(r_, 6) for r_ in rims))]))
        # web and rings, from the loops of the plate's two planar faces
        for zf, what in ((armgen.STATOR_UNDERSIDE_Z, 'mating face'),
                         (armgen.STATOR_UNDERSIDE_Z - armgen.PAD_T, 'free face')):
            for fc, sgn in plane_faces(lb, FB, [0, 0, 1], zf):
                loops = loop_polys(fc, FB)
                outer = [polys for is_o, polys in loops if is_o]
                inner = [polys for is_o, polys in loops if not is_o]
                opening, hole_loops, other = None, [], []
                for polys in inner:
                    pts = [p for poly in polys for p in poly]
                    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
                    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
                    if max(xs) - min(xs) > 15 and abs(cx) < 2 and 5 < cy < 10:
                        opening = polys
                    elif (abs(max(xs) - min(xs) - 2 * armgen.HOLE_R) < 0.05
                          and abs(max(ys) - min(ys) - 2 * armgen.HOLE_R) < 0.05
                          and abs(math.hypot(cx, cy) - armgen.INSERT_RADIUS) < 0.1):
                        hole_loops.append(((cx, cy), polys))
                    else:
                        other.append(polys)
                if not outer:
                    continue
                if opening is None:
                    log('    %s z %.1f: %d loops, NO opening loop found on it' % (what, zf, len(loops)))
                    continue
                web = poly_min_dist(opening, outer[0], near=(0.0, 0.0, 45.0))
                web_o = [poly_min_dist(opening, o) for o in other] + \
                        [poly_min_dist(opening, h) for _c, h in hole_loops]
                web_o = [w for w in web_o if w is not None]
                ring = []
                for (cx, cy), h in hole_loops:
                    cands = [poly_min_dist(h, outer[0], near=(cx, cy, 15.0)),
                             poly_min_dist(h, opening)] + \
                            [poly_min_dist(h, o) for o in other] + \
                            [poly_min_dist(h, h2) for c2, h2 in hole_loops if c2 != (cx, cy)]
                    cands = [c for c in cands if c is not None]
                    rmin = min(cands, key=lambda c: c[0])
                    ring.append('%.0f deg %.3f' % (math.degrees(math.atan2(cy, cx)) % 360, rmin[0]))
                log('    %s z %.1f (normal . Z %+.0f): %d loops; WEB opening -> plate edge %.3f mm at '
                    'opening (%.2f, %.2f)%s; insert hole edge to the nearest other edge (flat ring) '
                    '%s' % (what, zf, sgn, len(loops), web[0], web[1][0], web[1][1],
                            '' if not web_o else ', to any other loop %.3f'
                            % min(w[0] for w in web_o), ', '.join(ring) or 'no hole loops'))

# ---------------- 4. interference ----------------
if 'interference' in ONLY:
    log('')
    n, hits, how = BuildArm.check_interference(design, arm)
    kinds = {}
    for h in hits:
        kinds[h[0]] = kinds.get(h[0], 0) + 1
    log('4. INTERFERENCE: %d bodies, %d hits %s - %s' % (n, len(hits), kinds, how))
    for kind, a_, b_, vol, bb in sorted(hits, key=lambda h: (h[0], -h[3])):
        log('    %-15s %s <-> %s  %.3f mm3  depth %.3f' % (
            kind, a_, b_, vol, -1 if bb is None else min(bb[1][i] - bb[0][i] for i in range(3))))
log('')
log('measure done')
