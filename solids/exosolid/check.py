"""Checks MEASURED ON THE SOLIDS: validity, module axes against the URDF, link ends on their
module frames, section, holes, end link pattern, stop contacts, pairwise interference.

Features are recognised on the finished B-rep (cylindrical and planar faces after every
boolean), never read back from the builder's inputs.
"""
import math

from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Pln, gp_Pnt, gp_Dir

from build123d import Shape

from . import geom as G
from . import meshes as MS
from . import pose as K


# ---------------- validity ----------------

def validity(shape):
    sols = list(shape.solids())
    shells = list(shape.shells())
    closed = all(BRep_Tool.IsClosed_s(sh.wrapped) for sh in shells) if shells else False
    bb = shape.bounding_box()
    return {'valid': bool(shape.is_valid), 'solids': len(sols), 'shells': len(shells),
            'closed': bool(closed), 'volume_mm3': shape.volume,
            'bbox_mm': [[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]],
            'faces': len(shape.faces())}


# ---------------- faces as features ----------------

def cylinders(shape):
    """[(radius, point on axis, unit axis, area)] of every cylindrical face."""
    out = []
    for f in shape.faces():
        ad = BRepAdaptor_Surface(f.wrapped)
        if ad.GetType() != GeomAbs_Cylinder:
            continue
        cy = ad.Cylinder()
        ax = cy.Axis()
        o, dr = ax.Location(), ax.Direction()
        out.append((cy.Radius(), [o.X(), o.Y(), o.Z()], [dr.X(), dr.Y(), dr.Z()], f.area))
    return out


def planes(shape):
    """[(unit normal, point, area, centre)] of every planar face."""
    out = []
    for f in shape.faces():
        ad = BRepAdaptor_Surface(f.wrapped)
        if ad.GetType() != GeomAbs_Plane:
            continue
        pl = ad.Plane()
        o, dr = pl.Location(), pl.Axis().Direction()
        c = f.center()
        out.append(([dr.X(), dr.Y(), dr.Z()], [o.X(), o.Y(), o.Z()], f.area, [c.X, c.Y, c.Z]))
    return out


def axis_line_offset(p_line, d_line, p):
    """Distance from point p to the line (p_line, d_line)."""
    v = G.v_sub(p, p_line)
    return G.v_norm(G.v_cross(v, G.v_unit(d_line)))


def holes_in_frame(shape, F, radius, tol_r=1e-4, axis_tol_deg=0.01):
    """Cylindrical faces of `radius` whose axis is parallel to frame F's z: their (x, y) in F,
    one entry per distinct axis."""
    R, t = F
    z = [R[0][2], R[1][2], R[2][2]]
    out = []
    for r, o, d, _a in cylinders(shape):
        if abs(r - radius) > tol_r:
            continue
        if min(G.angle_deg(d, z), G.angle_deg(d, G.v_scale(z, -1))) > axis_tol_deg:
            continue
        q = G.world_to_frame(F, o)
        if not any(math.hypot(q[0] - x, q[1] - y) < 1e-6 for x, y in out):
            out.append((q[0], q[1]))
    return out


def match_points(found, want):
    """Max distance from each wanted (x, y) to the nearest found one, and the unmatched count."""
    worst, missing = 0.0, 0
    for w in want:
        if not found:
            missing += 1
            continue
        dmin = min(math.hypot(f[0] - w[0], f[1] - w[1]) for f in found)
        if dmin > 0.05:
            missing += 1
        else:
            worst = max(worst, dmin)
    return worst, missing


def ring(radius, angles):
    return [(radius * math.cos(math.radians(a)), radius * math.sin(math.radians(a))) for a in angles]


# ---------------- module axes against the URDF ----------------

def module_axes(d, parts, kin, urdf, q_deg, M):
    """Per module: the stator's cylinder axis (measured on the posed stator solid) against the
    URDF joint axis from the stand-alone FK at the same pose; the rotor face plane along it
    against the URDF origin (the slide)."""
    out = []
    mods = dict((m['label'], m) for m in d['modules'])
    q_by_name = dict((kin.names[lab], math.radians(q_deg.get(lab, 0.0))) for lab in kin.labels)
    for lab in kin.labels:
        st = [p for p in parts if p.kind == 'stator' and p.meta.get('joint') == lab]
        rf = [p for p in parts if p.kind == 'rotor' and p.meta.get('joint') == lab]
        if not st:
            continue
        sp = G.motion(st[0].shape, M[st[0].body])
        cyl = [c for c in cylinders(sp) if abs(c[0] - d['module']['stator_r']) < 1e-6]
        if not cyl:
            out.append({'joint': lab, 'error': 'no r %.3f cylinder on the stator' % d['module']['stator_r']})
            continue
        _r, o_m, d_m, _a = max(cyl, key=lambda c: c[3])
        _R, o_u, ax_u = urdf.joint_frame(kin.names[lab], q_by_name)
        sign = mods[lab]['axis_sign']
        # +z of the module, measured: from the stator's centre toward the rotor face
        c_st = sp.center()
        z_m = G.v_unit(d_m)
        if rf:
            c_rf = G.motion(rf[0].shape, M[rf[0].body]).center()
            if G.v_dot(G.v_sub([c_rf.X, c_rf.Y, c_rf.Z], [c_st.X, c_st.Y, c_st.Z]), z_m) < 0:
                z_m = G.v_scale(z_m, -1.0)
        want = G.v_scale(ax_u, sign)
        ang = G.angle_deg(z_m, want)
        perp = axis_line_offset(o_m, z_m, o_u)
        row = {'joint': lab, 'urdf_joint': kin.names[lab], 'axis_vs_urdf_deg': ang,
               'origin_off_urdf_axis_mm': perp}
        if rf:
            rfs = G.motion(rf[0].shape, M[rf[0].body])
            tops = [pl for pl in planes(rfs) if G.angle_deg(pl[0], z_m) < 1e-3 or G.angle_deg(pl[0], G.v_scale(z_m, -1)) < 1e-3]
            if tops:
                ztop = max(G.v_dot(G.v_sub(pl[1], o_u), z_m) for pl in tops)
                row['slide_measured_mm'] = ztop
                row['slide_plan_mm'] = mods[lab]['slide']
        out.append(row)
    return out


# ---------------- links ----------------

def section_at(shape, p, d, wd, n, reach):
    """Extent of the solid's section by the plane (p, d) along wd and n, within `reach` of p."""
    pln = gp_Pln(gp_Pnt(*p), gp_Dir(*d))
    sec = BRepAlgoAPI_Section(shape.wrapped, pln)
    sec.Build()
    edges = Shape.cast(sec.Shape()).edges()
    us, vs = [], []
    for e in edges:
        for k in range(41):
            q = e.position_at(k / 40.0)
            v = G.v_sub([q.X, q.Y, q.Z], p)
            if G.v_norm(v) > reach:
                continue
            us.append(G.v_dot(v, wd))
            vs.append(G.v_dot(v, n))
    if not us:
        return None
    return {'width_mm': max(us) - min(us), 'thickness_mm': max(vs) - min(vs),
            'centre_off_mm': [0.5 * (max(us) + min(us)), 0.5 * (max(vs) + min(vs))]}


def link_measures(d, part, L, M=None):
    """On the link solid at q = 0 (the frames it was planned in)."""
    s = part.shape
    mod = d['module']
    FA, FB = part.meta['frame_a'], part.meta['frame_b']
    zA = [FA[0][0][2], FA[0][1][2], FA[0][2][2]]
    out = {}
    # rotor end: the journal and the pad, centred on module a's axis
    for nm, r in (('journal', mod['fused_top']['journal_r']), ('pad', L['pad']['r'])):
        cyl = [c for c in cylinders(s) if abs(c[0] - r) < 1e-6
               and min(G.angle_deg(c[2], zA), G.angle_deg(c[2], G.v_scale(zA, -1))) < 1e-3]
        if cyl:
            out[nm + '_r_mm'] = cyl[0][0]
            out[nm + '_axis_off_mm'] = max(axis_line_offset(FA[1], zA, c[1]) for c in cyl)
        else:
            out[nm + '_r_mm'] = None
    # rotor holes, counterbores, centre hole, in frame A
    rh = mod['rotor_holes']
    want = ring(rh['radius'], rh['angles_deg'])
    for nm, r in (('rotor_holes', rh['hole_r']), ('counterbores', rh['cbore_r'])):
        found = holes_in_frame(s, FA, r)
        w, miss = match_points(found, want)
        out[nm] = {'r_mm': r, 'found': len(found), 'max_pos_err_mm': w, 'missing': miss}
    # stator end: insert holes in frame B, the plate's mating and free faces
    ins = mod['inserts']
    found = holes_in_frame(s, FB, ins['hole_r'])
    w, miss = match_points(found, ring(ins['radius'], ins['angles_deg']))
    out['insert_holes'] = {'r_mm': ins['hole_r'], 'found': len(found), 'max_pos_err_mm': w, 'missing': miss}
    zB = [FB[0][0][2], FB[0][1][2], FB[0][2][2]]
    zs = []
    for nrm, o, area, c in planes(s):
        if min(G.angle_deg(nrm, zB), G.angle_deg(nrm, G.v_scale(zB, -1))) < 1e-3 and area > 100.0:
            zz = G.v_dot(G.v_sub(o, FB[1]), zB)
            if abs(zz - mod['plate_z'][0]) < 0.6 or abs(zz - mod['plate_z'][1]) < 0.6:
                zs.append(zz)
    out['plate_faces_z_in_b_mm'] = sorted(set(round(z, 6) for z in zs))
    # the ribbon section, measured where the ribbon is clear of the rotor end (farther than
    # pad_r from axis A) and of the landing plate (outside its outline's circumradius)
    pl = L['plate']
    FP = (pl['R'], pl['origin'])
    zP = [pl['R'][0][2], pl['R'][1][2], pl['R'][2][2]]
    pc = G.v_add(pl['origin'], zP, 0.5 * (pl['z'][0] + pl['z'][1]))
    pr = max(math.hypot(q[0], q[1]) for q in pl['outline_xy'])
    reach = 0.5 * math.hypot(L['section']['width'], L['section']['thickness']) + 0.01

    def clearance(q):
        dA = axis_line_offset(FA[1], zA, q) - L['pad']['r']
        dP = G.v_norm(G.v_sub(q, pc)) - pr
        return min(dA, dP)
    best = None
    for seg in L['centre_line']:
        rolled = seg.get('roll_rad') and any(seg['roll_rad'])
        for k in range(1, 40):
            f = k / 40.0
            if seg['type'] == 'line':
                q = G.v_add(seg['p0'], G.v_sub(seg['p1'], seg['p0']), f)
                dd = G.v_unit(G.v_sub(seg['p1'], seg['p0']))
                if rolled:
                    rr = seg['roll_rad']
                    n = G.rot_about(dd, (rr[1] - rr[0]) * f, seg['n0'])
                else:
                    n = seg['n0']
            else:
                kk, ang = G.arc_axis(seg)
                v0 = G.v_sub(seg['p0'], seg['c'])
                q = G.v_add(seg['c'], G.rot_about(kk, ang * f, v0))
                dd = G.v_unit(G.v_cross(kk, G.rot_about(kk, ang * f, v0)))
                n = G.rot_about(kk, ang * f, seg['n0'])
            c = clearance(q)
            if best is None or c > best[0]:
                best = (c, q, dd, G.v_unit(n), seg['type'])
    if best is None or best[0] <= 0.0:
        out['section'] = {'not_measured': 'no point of the centre line is clear of the rotor end and the '
                                          'plate (the ribbon lies inside them)'}
    else:
        c, q, dd, n, typ = best
        sec = section_at(s, q, dd, G.v_unit(G.v_cross(dd, n)), n, reach)
        if sec:
            sec['at'] = 'on a %s, %.1f mm clear of the rotor end and the plate' % (typ, c)
        out['section'] = sec
    return out


def end_link_measures(d, part, E):
    s = part.shape
    FA = part.meta['frame_a']
    out = {}
    mo = E['mount']
    holes = mo.get('holes') or []
    if holes:
        rr = holes[0]['r']
        found = holes_in_frame(s, FA, rr)
        w, miss = match_points(found, [(h['x'], h['y']) for h in holes])
        out['flange_holes'] = {'n_plan': len(holes), 'r_mm': rr, 'found': len(found),
                               'max_pos_err_mm': w, 'missing': miss,
                               'pattern': (mo.get('pattern') or {}).get('text')}
        if found:
            out['flange_holes']['pcd_measured_mm'] = 2.0 * sum(math.hypot(*f) for f in found) / len(found)
    pin = mo.get('pin')
    if pin:
        found = holes_in_frame(s, FA, pin['r'])
        w, miss = match_points(found, [(pin['x'], pin['y'])])
        out['pin'] = {'r_mm': pin['r'], 'found': len(found), 'pos_err_mm': w, 'missing': miss}
    rh = d['module']['rotor_holes']
    found = holes_in_frame(s, FA, rh['hole_r'])
    w, miss = match_points(found, ring(rh['radius'], rh['angles_deg']))
    out['rotor_holes'] = {'found': len(found), 'max_pos_err_mm': w, 'missing': miss}
    zA = [FA[0][0][2], FA[0][1][2], FA[0][2][2]]
    tops = [G.v_dot(G.v_sub(o, FA[1]), zA) for nrm, o, area, c in planes(s)
            if min(G.angle_deg(nrm, zA), G.angle_deg(nrm, G.v_scale(zA, -1))) < 1e-3 and area > 50.0]
    out['mount_face_z_mm'] = max(tops) if tops else None
    out['mount_face_z_plan_mm'] = mo['z'][1]
    return out


# ---------------- interference ----------------

def _bbox(shape):
    bb = shape.bounding_box()
    return (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)


def _bb_overlap(a, b, pad=0.01):
    return all(a[i] <= b[i + 3] + pad and b[i] <= a[i + 3] + pad for i in range(3))


def _volume(shape_wrapped):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape_wrapped, g)
    return g.Mass()


def common(a, b):
    """(OCP shape, volume) of the boolean intersection of two shapes; (None, None) if the
    kernel fails."""
    op = BRepAlgoAPI_Common(a.wrapped if hasattr(a, 'wrapped') else a,
                            b.wrapped if hasattr(b, 'wrapped') else b)
    op.Build()
    if not op.IsDone():
        return None, None
    sh = op.Shape()
    return sh, _volume(sh)


def overlap_volume(a, b):
    return common(a, b)[1]


def bearing_zone(d, F):
    """The fused top and journal room inside module F (r <= disk_r, journal_z0 .. 0): where a
    solid stand-in stator overlaps the link's rotor end by design (the planner's model)."""
    ft = d['module']['fused_top']
    return G.place(G.cylinder(ft['disk_r'] + 0.01, ft['journal_z'][0] - 0.01, 0.01), F)


def classify(pa, pb):
    """Which overlaps can be the module's own design and which are findings.

    'module-internal': two bodies of one module (stator and actuator; with a real module STEP
    the rotor parts too). 'own-joint': a body of module k against the link or end link that
    module k's rotor carries; only the part of that overlap inside the bearing room (the
    fused top and journal, r <= disk_r, z journal..0 of module k) is the design, the rest is
    a finding (a screw head under a plate is one). 'bearing': module k's stator side against
    its own rotor side."""
    ja, jb = pa.meta.get('joint'), pb.meta.get('joint')
    side_a, side_b = pa.meta.get('side'), pb.meta.get('side')
    if ja and ja == jb and side_a and side_b and side_a == side_b:
        return 'module-internal'
    for p, q in ((pa, pb), (pb, pa)):
        if p.meta.get('side') and q.kind in ('link', 'end_link') and q.meta.get('a') == p.meta.get('joint'):
            return 'own-joint'
    if ja and ja == jb and side_a and side_b and side_a != side_b:
        return 'bearing'
    return None


def _mbox(m):
    b = m.bounding_box()
    return tuple(b)


def interference(d, parts, M, ms, pairs=None, min_report=1e-3, brep_check=True):
    """Every pair of posed parts whose boxes meet: overlap volume, classified.

    The volume is the mesh boolean (meshes.MeshSet, robust on coplanar faces); the B-rep
    boolean of the same pair is reported beside it (`brep_mm3`) and the two are compared.
    Pairs under `min_report` mm3 in both are face contacts: counted, not listed."""
    posed_m = [ms.posed(i, M[p.body]) for i, p in enumerate(parts)]
    boxes = [_mbox(m) for m in posed_m]
    posed_b = {}

    def brep(i):
        if i not in posed_b:
            posed_b[i] = G.motion(parts[i].shape, M[parts[i].body])
        return posed_b[i]
    rows, n_tested, n_touch, n_disagree = [], 0, 0, 0
    idx = range(len(parts))
    cand = pairs if pairs is not None else [(i, j) for i in idx for j in idx if i < j]
    n_same = 0
    for i, j in cand:
        pa, pb = parts[i], parts[j]
        if (pa.meta.get('joint') and pa.meta.get('joint') == pb.meta.get('joint') and pa.meta.get('side')
                and pa.meta.get('side') == pb.meta.get('side')):
            n_same += 1          # two bodies of one module on one side: rigid, the module's own design
            continue
        if not _bb_overlap(boxes[i], boxes[j]):
            continue
        n_tested += 1
        inter = posed_m[i] ^ posed_m[j]
        v = inter.volume()
        vb = overlap_volume(brep(i), brep(j)) if brep_check else None
        if v < min_report and (vb is None or vb < min_report):
            n_touch += 1
            continue
        agree = None if vb is None else abs(v - vb) <= max(0.5, 0.02 * max(v, vb))
        if agree is False:
            n_disagree += 1
        cls = classify(pa, pb)
        row = {'a': pa.name, 'b': pb.name, 'volume_mm3': v, 'brep_mm3': vb, 'engines_agree': agree}
        if cls == 'own-joint':
            # the design part: the rotor end inside the module's bearing room; the rest is real
            st = i if pa.meta.get('side') else j
            F = parts[st].meta['frame']
            zone, _s, _v = MS.manifold_of(bearing_zone(d, F))
            vz = (inter ^ zone.transform(MS.affine(M[parts[st].body]))).volume()
            row['in_bearing_room_mm3'] = vz
            rest = v - vz
            row['outside_bearing_room_mm3'] = rest
            if parts[st].kind == 'joint_stop':
                cls = 'stop contact' if rest > min_report else 'design (bearing room)'
            else:
                cls = ('design (bearing room)' if rest <= max(min_report, 1e-4 * v)
                       else 'CLASH outside the bearing room' if rest >= 1.0 else 'sliver outside the bearing room')
        elif cls in ('module-internal', 'bearing'):
            cls = 'design (%s)' % cls
        else:
            cls = 'CLASH' if v >= 1.0 else 'sliver (< 1 mm3)'
        row['class'] = cls
        rows.append(row)
    rows.sort(key=lambda r: -(r['volume_mm3'] or 0.0))
    return {'pairs_tested': n_tested, 'face_contacts_or_zero': n_touch, 'rows': rows,
            'pairs_skipped_same_module_same_side': n_same,
            'brep_disagreements': n_disagree,
            'engine': 'mesh boolean (manifold3d) on the kernel tessellation (chord %.2f mm); '
                      'brep_mm3 = OpenCascade BRepAlgoAPI_Common on the same posed solids' % MS.TOL,
            'clash_rule': 'CLASH: overlap >= 1 mm3 between bodies that are not one module or a '
                          'module and the link its own rotor carries; sliver: 0.001 to 1 mm3'}


def pairs_across(parts, j):
    """Part pairs whose relative position depends on joint j (1-based body numbering)."""
    out = []
    for a in range(len(parts)):
        for b in range(a + 1, len(parts)):
            ba, bb = parts[a].body, parts[b].body
            if (ba < j) != (bb < j):
                out.append((a, b))
    return out


# ---------------- stops ----------------

def stop_brackets(d, parts, kin, ref_deg, ms, step=0.25):
    """For every joint whose rotor carries a link stop: the overlap of that link (or end link)
    with the module's joint stop at each end of the planned window, `step` deg inside and
    outside (others at the reference pose). Inside should be 0, outside > 0."""
    out = []
    windows = d.get('planner_stop_windows_deg') or {}
    for m in d['modules']:
        lab = m['label']
        carrier = [p for p in parts if p.kind in ('link', 'end_link') and p.meta.get('a') == lab
                   and p.meta.get('stop')]
        js = [p for p in parts if p.kind == 'joint_stop' and p.meta.get('joint') == lab]
        if not js:      # a real module: the joint stop is on its stator body
            js = [p for p in parts if p.meta.get('joint') == lab and p.meta.get('side') == 'stator'
                  and p.name.split(' ', 1)[-1].lower().startswith('stator')]
        if not carrier or not js:
            continue
        if lab in windows:
            lo, hi = windows[lab]
            src = 'planner_stop_windows_deg'
        elif m.get('planner_limits_rad'):
            lo, hi = (math.degrees(v) for v in m['planner_limits_rad'])
            src = 'planner_limits_rad'
        else:
            continue
        row = {'joint': lab, 'carrier': carrier[0].name, 'window_deg': [lo, hi], 'window_from': src}
        for nm, q in (('lower_inside', lo + step), ('lower_outside', lo - step),
                      ('upper_inside', hi - step), ('upper_outside', hi + step)):
            qd = dict(ref_deg)
            qd[lab] = q
            M = kin.motions(qd)
            ia, ib = parts.index(carrier[0]), parts.index(js[0])
            row[nm + '_mm3'] = (ms.posed(ia, M[carrier[0].body]) ^ ms.posed(ib, M[js[0].body])).volume()
            a = G.motion(carrier[0].shape, M[carrier[0].body])
            b = G.motion(js[0].shape, M[js[0].body])
            row[nm + '_brep_mm3'] = overlap_volume(a, b)
        row['pass'] = (row['lower_inside_mm3'] is not None and row['lower_inside_mm3'] < 1e-3
                       and row['upper_inside_mm3'] < 1e-3 and row['lower_outside_mm3'] > 1e-3
                       and row['upper_outside_mm3'] > 1e-3)
        out.append(row)
    return out
