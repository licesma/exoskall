"""Checks MEASURED ON THE SOLIDS: validity, module axes against the URDF, link ends on their
module frames, the ribbon section at every segment, holes (one to one, on the axis, at the
right depth), end link pattern, stop contacts, pairwise interference.

Features are recognised on the finished B-rep (cylindrical and planar faces after every
boolean, plane sections), never read back from the builder's inputs. What is computed from
the dump's own vectors (how far its stored section normals are from the carried frame) is
named `dump_...` and kept apart from the measurements.
"""
import math

import numpy as np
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

AXIS_TOL_DEG = 1e-6            # a module axis measured on the posed stator against the URDF
AXIS_TOL_MM = 1e-6             # ... its line, and the rotor face slide
HOLE_POS_TOL_MM = 0.05         # a hole axis this close to the plan's is that hole
HOLE_R_TOL_MM = 1e-4
HOLE_Z_TOL_MM = 1e-3
SECTION_TOL_MM = 1e-3          # width and thickness of the ribbon section
SECTION_TOL_DEG = 1e-3         # its orientation against the carried frame
CLASH_MM3 = 1.0                # an overlap at least this big (beyond the method's band) is a CLASH
REPORT_MM3 = 1e-3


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
    return [(c['r'], c['o'], c['d'], c['area']) for c in cylinder_faces(shape)]


def cylinder_faces(shape):
    """Every cylindrical face: radius, axis point o and unit direction d, area, and its axial
    extent [v0, v1] along d from o (the face's own parameter range)."""
    out = []
    for f in shape.faces():
        ad = BRepAdaptor_Surface(f.wrapped)
        if ad.GetType() != GeomAbs_Cylinder:
            continue
        cy = ad.Cylinder()
        ax = cy.Axis()
        o, dr = ax.Location(), ax.Direction()
        out.append({'r': cy.Radius(), 'o': [o.X(), o.Y(), o.Z()], 'd': [dr.X(), dr.Y(), dr.Z()],
                    'area': f.area, 'v': (ad.FirstVParameter(), ad.LastVParameter())})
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


def _parallel(d, z, tol_deg):
    return G.line_angle_deg(d, z) <= tol_deg


def coaxial_cylinders(shape, F, axis_tol_deg=0.01):
    """Cylindrical faces whose axis is parallel to frame F's z, grouped by axis (x, y in F) and
    radius: [{'x', 'y', 'r', 'z': [z0, z1] in F (union of the faces' extents), 'area'}]."""
    R, t = F
    z = [R[0][2], R[1][2], R[2][2]]
    groups = []
    for c in cylinder_faces(shape):
        if not _parallel(c['d'], z, axis_tol_deg):
            continue
        q = G.world_to_frame(F, c['o'])
        dz = G.v_dot(c['d'], z)
        zz = sorted([q[2] + dz * c['v'][0], q[2] + dz * c['v'][1]])
        for g in groups:
            if math.hypot(g['x'] - q[0], g['y'] - q[1]) < 1e-6 and abs(g['r'] - c['r']) < 1e-6:
                g['z'] = [min(g['z'][0], zz[0]), max(g['z'][1], zz[1])]
                g['area'] += c['area']
                break
        else:
            groups.append({'x': q[0], 'y': q[1], 'r': c['r'], 'z': zz, 'area': c['area']})
    return groups


def holes_in_frame(shape, F, radius, tol_r=HOLE_R_TOL_MM, axis_tol_deg=0.01):
    """(x, y) in F of the distinct cylindrical faces of `radius` parallel to F's z (kept for
    callers of the first version; `match_holes` is the check)."""
    return [(g['x'], g['y']) for g in coaxial_cylinders(shape, F, axis_tol_deg) if abs(g['r'] - radius) <= tol_r]


def match_points(found, want, tol=HOLE_POS_TOL_MM):
    """One to one: each wanted (x, y) takes the nearest found point no other wanted point took
    (closest pairs first). Returns (max distance of the matched ones, unmatched count)."""
    pairs = sorted((math.hypot(f[0] - w[0], f[1] - w[1]), i, j)
                   for i, w in enumerate(want) for j, f in enumerate(found))
    used_w, used_f, worst = set(), set(), 0.0
    for dist, i, j in pairs:
        if dist > tol or i in used_w or j in used_f:
            continue
        used_w.add(i)
        used_f.add(j)
        worst = max(worst, dist)
    return worst, len(want) - len(used_w)


def match_holes(shape, F, want_xy, r_plan, z_plan, depth='exact'):
    """The plan's holes (x, y in F, radius r_plan, axial interval z_plan in F) against the
    solid's cylindrical faces parallel to F's z, ONE TO ONE: a found axis serves one hole.
    Radius and extent are measured. A hole is FOUND when an axis within HOLE_POS_TOL_MM carries
    a face of radius r_plan (HOLE_R_TOL_MM) whose extent covers z_plan (HOLE_Z_TOL_MM). With
    depth 'exact' a found hole whose face runs PAST z_plan is listed in `blocked`: other
    material of the same part reaches into the cut there (e.g. a plate over a counterbore, so
    the screw cannot go in): a finding about the plan, not a fault of the builder."""
    groups = coaxial_cylinders(shape, F)
    per_hole = isinstance(z_plan[0], (list, tuple))      # one (z0, z1, tol) per hole
    pairs = sorted((math.hypot(g['x'] - w[0], g['y'] - w[1]) + 10.0 * abs(g['r'] - r_plan), i, j)
                   for i, w in enumerate(want_xy) for j, g in enumerate(groups)
                   if math.hypot(g['x'] - w[0], g['y'] - w[1]) <= HOLE_POS_TOL_MM)
    used_w, used_g, rows = set(), set(), {}
    for _k, i, j in pairs:
        if i in used_w or j in used_g:
            continue
        used_w.add(i)
        used_g.add(j)
        g, w = groups[j], want_xy[i]
        zr = g['z']
        z0, z1, tol = (z_plan[i] if per_hole else (z_plan[0], z_plan[1], HOLE_Z_TOL_MM))
        covers = zr[0] <= z0 + tol and zr[1] >= z1 - tol
        exact = abs(zr[0] - z0) <= tol and abs(zr[1] - z1) <= tol
        rows[i] = {'pos_err_mm': math.hypot(g['x'] - w[0], g['y'] - w[1]), 'r_mm': g['r'],
                   'z_mm': zr, 'r_ok': abs(g['r'] - r_plan) <= HOLE_R_TOL_MM, 'covers': covers,
                   'longer': covers and not exact}
    holes = [rows.get(i) for i in range(len(want_xy))]
    ok = [h for h in holes if h and h['r_ok'] and h['covers']]
    extra = [g for j, g in enumerate(groups) if j not in used_g and abs(g['r'] - r_plan) <= HOLE_R_TOL_MM]
    return {'n_plan': len(want_xy), 'r_plan_mm': r_plan, 'z_plan_mm': [list(z) for z in z_plan] if per_hole else list(z_plan),
            'depth_rule': depth,
            'found': len(ok), 'missing': len(want_xy) - len(ok),
            'max_pos_err_mm': max(h['pos_err_mm'] for h in ok) if ok else None,
            'r_measured_mm': sorted(set(round(h['r_mm'], 9) for h in holes if h)),
            'z_measured_mm': [h['z_mm'] if h else None for h in holes],
            'not_found': [i for i, h in enumerate(holes) if not (h and h['r_ok'] and h['covers'])],
            'blocked': ([i for i, h in enumerate(holes) if h and h['r_ok'] and h['longer']]
                        if depth == 'exact' else []),
            'extra_same_radius': len(extra)}


def ring(radius, angles):
    return [(radius * math.cos(math.radians(a)), radius * math.sin(math.radians(a))) for a in angles]


# ---------------- module axes against the URDF ----------------

def module_axes(d, parts, kin, urdf, q_deg, M):
    """Per module: the stator's cylinder axis (measured on the posed stator solid) against the
    URDF joint axis from the stand-alone FK at the same pose; the rotor face plane along it
    against the URDF origin (the slide). A module without a stand-in stator gives a row with
    `not_measured` (a real module STEP has no single stator cylinder of the dump's radius)."""
    out = []
    mods = dict((m['label'], m) for m in d['modules'])
    q_by_name = dict((kin.names[lab], math.radians(q_deg.get(lab, 0.0))) for lab in kin.labels)
    for lab in kin.labels:
        st = [p for p in parts if p.kind == 'stator' and p.meta.get('joint') == lab]
        rf = [p for p in parts if p.kind == 'rotor' and p.meta.get('joint') == lab]
        if not st:
            out.append({'joint': lab, 'not_measured': 'no stand-in stator body (module from a STEP)'})
            continue
        sp = G.motion(st[0].shape, M[st[0].body])
        cyl = [c for c in cylinders(sp) if abs(c[0] - d['module']['stator_r']) < 1e-6]
        if not cyl:
            out.append({'joint': lab, 'not_measured': 'no r %.3f cylinder on the stator' % d['module']['stator_r']})
            continue
        _r, o_m, d_m, _a = max(cyl, key=lambda c: c[3])
        _R, o_u, ax_u = urdf.joint_frame(kin.names[lab], q_by_name)
        sign = mods[lab]['axis_sign']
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
            tops = [pl for pl in planes(rfs) if G.line_angle_deg(pl[0], z_m) < 1e-3]
            if tops:
                ztop = max(G.v_dot(G.v_sub(pl[1], o_u), z_m) for pl in tops)
                row['slide_measured_mm'] = ztop
                row['slide_plan_mm'] = mods[lab]['slide']
        out.append(row)
    return out


# ---------------- the ribbon section ----------------

def _hull_min_rect(P):
    """Minimum-area rectangle around 2D points (rotating calipers over the convex hull):
    (long side, short side, angle of the long side from +x in deg, -90 .. 90, centre)."""
    from scipy.spatial import ConvexHull
    P = np.asarray(P, float)
    try:
        H = P[ConvexHull(P).vertices]
    except Exception:
        return None
    best = None
    for i in range(len(H)):
        e = H[(i + 1) % len(H)] - H[i]
        n = np.linalg.norm(e)
        if n < 1e-12:
            continue
        u = e / n
        v = np.array([-u[1], u[0]])
        a, b = H @ u, H @ v
        area = (a.max() - a.min()) * (b.max() - b.min())
        if best is None or area < best[0]:
            best = (area, u, v, a.min(), a.max(), b.min(), b.max())
    if best is None:
        return None
    _area, u, v, a0, a1, b0, b1 = best
    la, lb = a1 - a0, b1 - b0
    c = u * 0.5 * (a0 + a1) + v * 0.5 * (b0 + b1)
    long_dir = u if la >= lb else v
    ang = math.degrees(math.atan2(long_dir[1], long_dir[0]))
    ang = (ang + 90.0) % 180.0 - 90.0
    return max(la, lb), min(la, lb), ang, c


def _inside(segs, x=0.0, y=0.0):
    """Is (x, y) inside the closed curve given as 2D segments [((x0, y0), (x1, y1))] (even-odd,
    any order and direction)?"""
    c = False
    for (x0, y0), (x1, y1) in segs:
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            c = not c
    return c


def section_at(shape, p, d, wd, n, reach, W=None, T=None):
    """The solid's section by the plane through p normal to d: the closed loop of the section
    that holds p, in the basis (wd, n). Returns its minimum rectangle (width along its long side,
    thickness, the turn of the long side from wd, deg, signed about d, centre offset) and, from
    the loop's straight edges that are the ribbon's own faces (at T/2 from p within 45 deg of wd,
    or at W/2 within 45 deg of n), `edge_turn_deg`, the largest turn of those edges from the
    carried frame. None when no loop of the section holds p."""
    from build123d import Wire
    pln = gp_Pln(gp_Pnt(*p), gp_Dir(*d))
    sec = BRepAlgoAPI_Section(shape.wrapped, pln)
    sec.Build()
    edges = [e for e in Shape.cast(sec.Shape()).edges()]
    if not edges:
        return None
    near = []
    for e in edges:
        a = e.position_at(0.5)
        if G.v_norm(G.v_sub([a.X, a.Y, a.Z], p)) <= 4.0 * reach:
            near.append(e)
    try:
        wires = Wire.combine(near, tol=1e-5)
    except Exception:
        wires = []

    def uv(q):
        v = G.v_sub([q.X, q.Y, q.Z], p)
        return (G.v_dot(v, wd), G.v_dot(v, n))
    for w in wires:
        pts, segs, lines = [], [], []
        for e in w.edges():
            is_line = str(e.geom_type).upper().endswith('LINE')
            k_n = 1 if is_line else 20
            poly = [uv(e.position_at(k / float(k_n))) for k in range(k_n + 1)]
            pts += poly
            segs += list(zip(poly, poly[1:]))
            if is_line:
                lines.append((poly[0], poly[-1]))
        if len(pts) < 3 or not _inside(segs):
            continue
        r = _hull_min_rect(pts)
        if r is None:
            continue
        long_, short, ang, c = r
        out = {'width_mm': long_, 'thickness_mm': short, 'turn_from_carried_deg': ang,
               'centre_off_mm': [float(c[0]), float(c[1])]}
        if W is not None and T is not None:
            turns = []
            for (x0, y0), (x1, y1) in lines:
                L_ = math.hypot(x1 - x0, y1 - y0)
                if L_ < 0.5:
                    continue
                dist = abs(x0 * y1 - x1 * y0) / L_
                a = math.degrees(math.atan2(y1 - y0, x1 - x0))
                a = (a + 90.0) % 180.0 - 90.0              # the edge's direction from wd, -90 .. 90
                if abs(dist - 0.5 * T) <= SECTION_TOL_MM and abs(a) < 45.0:
                    turns.append(a)
                elif abs(dist - 0.5 * W) <= SECTION_TOL_MM and abs(a) > 45.0:
                    turns.append((a - 90.0 if a > 0 else a + 90.0))
            if turns:
                out['edge_turn_deg'] = max(turns, key=abs)
                out['edges_used'] = len(turns)
        return out
    return None


def _clear_of_ends(L, mod, FA, q, reach):
    """Is the ball of `reach` around q clear of the rotor end (pad, top, journal, stop) and of
    the landing plate? Then the plane section there holds the ribbon only."""
    zA = [FA[0][0][2], FA[0][1][2], FA[0][2][2]]
    pad_r = L['pad']['r']
    z_lo = mod['fused_top']['journal_z'][0]
    z_hi = (L['pad'].get('z') or [0.0, max(mod['pad_t'], mod['rotor_pad_t'])])[1]
    qa = G.world_to_frame(FA, q)
    radial = math.hypot(qa[0], qa[1]) - pad_r
    axial = max(z_lo - qa[2], qa[2] - z_hi)
    if not (radial >= reach or axial >= reach):
        return False
    pl = L['plate']
    zP = [pl['R'][0][2], pl['R'][1][2], pl['R'][2][2]]
    pc = G.v_add(pl['origin'], zP, 0.5 * (pl['z'][0] + pl['z'][1]))
    pr = max(math.hypot(x[0], x[1]) for x in pl['outline_xy']) if pl.get('outline_xy') else None
    if pr is None:
        pr = max(max(math.hypot(*s['p0'][:2]), math.hypot(*s['p1'][:2])) for s in pl['outline'])
    pr = math.hypot(pr, 0.5 * (pl['z'][1] - pl['z'][0]))
    return G.v_norm(G.v_sub(q, pc)) - pr >= reach


def section_frames(d, part, L, end_mm=0.05):
    """The ribbon's section measured on the built solid at every segment: at end_mm from its
    start, at its middle and at end_mm before its end, wherever the section there is clear of
    the rotor end and the plate. Each station: width, thickness, and the measured turn of the
    section from the CARRIED frame (deg, signed). Each junction: the step of the measured
    section across it (the turn just after minus just before), where both sides are clear."""
    s = part.shape
    mod = d['module']
    FA = part.meta['frame_a']
    W, T = L['section']['width'], L['section']['thickness']
    reach = 0.5 * math.hypot(W, T) + 0.01
    carried = part.meta.get('carried') or G.carried_normals(L['centre_line'])
    stations, by_seg = [], []
    for i, (seg, (n0, _n1)) in enumerate(zip(L['centre_line'], carried)):
        length = G.seg_length(seg)
        row = {}
        if length <= G.ZERO_SEG_MM:
            by_seg.append(row)
            continue
        e = min(end_mm, 0.25 * length) / length
        for nm, f in (('start', e), ('mid', 0.5), ('end', 1.0 - e)):
            q, dd, n = G.seg_point_frame(seg, f, n0)
            st = {'segment': i, 'type': seg['type'], 'at': nm, 'f': f}
            clear = _clear_of_ends(L, mod, FA, q, reach)
            wd = G.v_unit(G.v_cross(dd, n))
            sec = section_at(s, q, dd, wd, n, reach, W, T)
            if sec is None:
                st['not_measured'] = 'no loop of the section holds the centre line point'
                if clear:
                    st['error'] = 'no ribbon where the centre line runs clear of the rotor end and the plate'
            else:
                size_ok = abs(sec['width_mm'] - W) <= SECTION_TOL_MM and abs(sec['thickness_mm'] - T) <= SECTION_TOL_MM
                if clear or size_ok:
                    st.update(sec)
                    st['how'] = 'the section loop is the ribbon alone' if size_ok else 'clear of the ends, size measured'
                    st['width_err_mm'] = sec['width_mm'] - W
                    st['thickness_err_mm'] = sec['thickness_mm'] - T
                elif 'edge_turn_deg' in sec:
                    st['how'] = ('the loop takes in the rotor end or the plate (%.3f x %.3f mm): turn from the '
                                 'ribbon\'s own face edges, size not measured' % (sec['width_mm'], sec['thickness_mm']))
                    st['turn_from_carried_deg'] = sec['edge_turn_deg']
                    st['edges_used'] = sec['edges_used']
                else:
                    st['not_measured'] = ('the section loop here takes in the rotor end or the plate (%.3f x %.3f mm) '
                                          'and shows no ribbon face edge' % (sec['width_mm'], sec['thickness_mm']))
            stations.append(st)
            row[nm] = st
        by_seg.append(row)
    junctions = []
    for i in range(len(by_seg) - 1):
        a = by_seg[i].get('end')
        j = i + 1
        while j < len(by_seg) and not by_seg[j]:
            j += 1
        b = by_seg[j].get('start') if j < len(by_seg) else None
        if a is None or b is None:
            continue
        if 'turn_from_carried_deg' in a and 'turn_from_carried_deg' in b:
            step = b['turn_from_carried_deg'] - a['turn_from_carried_deg']
            step = (step + 90.0) % 180.0 - 90.0
            junctions.append({'after_segment': i, 'step_deg': abs(step)})
        else:
            junctions.append({'after_segment': i, 'not_measured': 'a side meets the rotor end or the plate'})
    meas = [x for x in stations if 'turn_from_carried_deg' in x]
    out = {'stations': stations, 'junctions': junctions, 'n_stations': len(stations), 'n_measured': len(meas),
           'errors': [x for x in stations if 'error' in x],
           'rule': 'plane sections normal to the centre line at %.2f mm from each segment end and at its '
                   'middle; the loop holding the centre line point, its minimum rectangle; measured where '
                   'the ball of the section half diagonal (%.2f mm) is clear of the rotor end and the plate, '
                   'or elsewhere when the loop is the W x T ribbon alone; turn = its long side from the carried '
                   'width direction' % (end_mm, reach)}
    sized = [x for x in meas if 'width_err_mm' in x]
    if sized:
        out['width_err_max_mm'] = max(abs(x['width_err_mm']) for x in sized)
        out['thickness_err_max_mm'] = max(abs(x['thickness_err_mm']) for x in sized)
    if meas:
        out['turn_from_carried_max_deg'] = max(abs(x['turn_from_carried_deg']) for x in meas)
    segs_with = set(x['segment'] for x in meas)
    segs_all = set(x['segment'] for x in stations)
    out['segments_measured'] = len(segs_with)
    out['segments'] = len(segs_all)
    out['segments_not_measured'] = sorted(segs_all - segs_with)
    jm = [x['step_deg'] for x in junctions if 'step_deg' in x]
    out['junctions_measured'] = len(jm)
    if jm:
        out['junction_step_max_deg'] = max(jm)
    return out


# ---------------- links ----------------

def end_radius(shape, FA, z_band, axis_tol_mm=1e-6):
    """The outer radius of the material in a z band of frame A: the largest cylindrical face
    coaxial with FA's z (axis line within axis_tol_mm) whose extent overlaps z_band. The journal
    or the pad rim measured where it is, whatever its radius; None when no such face."""
    best = None
    for g in coaxial_cylinders(shape, FA):
        if math.hypot(g['x'], g['y']) > axis_tol_mm:
            continue
        if min(g['z'][1], z_band[1]) - max(g['z'][0], z_band[0]) > 1e-6:
            if best is None or g['r'] > best[0]:
                best = (g['r'], g['z'])
    return best


def insert_intervals(L, FB, ins):
    """Per insert hole: where its axis (along module B's z, at the plan's x, y) meets the
    plate's own two faces, in frame B, with the tolerance the plate's tilt from B adds over the
    hole's radius. The dump's plate frame is not exactly module B's (up to 0.0117 deg on gen-v0
    Doosan), so a hole through a tilted plate runs a little off [plate_z0, plate_z1]."""
    pl = L['plate']
    zP = G.v_unit([pl['R'][0][2], pl['R'][1][2], pl['R'][2][2]])
    zB = G.v_unit([FB[0][0][2], FB[0][1][2], FB[0][2][2]])
    c = G.v_dot(zP, zB)
    tilt = math.acos(max(-1.0, min(1.0, abs(c))))
    out = []
    for x, y in ring(ins['radius'], ins['angles_deg']):
        P0 = G.frame_point(FB, [x, y, 0.0])
        zs = sorted((zp - G.v_dot(zP, G.v_sub(P0, pl['origin']))) / c for zp in pl['z'])
        out.append((zs[0], zs[1], HOLE_Z_TOL_MM + ins['hole_r'] * math.tan(tilt) / max(abs(c), 1e-9)))
    return out


def link_measures(d, part, L, M=None):
    """On the link solid at q = 0 (the frames it was planned in)."""
    s = part.shape
    mod = d['module']
    FA, FB = part.meta['frame_a'], part.meta['frame_b']
    out = {}
    ft = mod['fused_top']
    pz = part.meta.get('pad_z') or (L['pad'].get('z') or [0.0, max(mod['pad_t'], mod['rotor_pad_t'])])
    # the journal and the pad rim: coaxial with axis A, found by WHERE they are (z band), radius measured
    jr = end_radius(s, FA, (ft['journal_z'][0], ft['disk_z'][0]))
    out['journal_r_mm'] = jr[0] if jr else None
    out['journal_r_plan_mm'] = ft['journal_r']
    pr = end_radius(s, FA, (pz[0], pz[1]))
    out['pad_r_mm'] = pr[0] if pr else None
    out['pad_r_plan_mm'] = L['pad']['r']
    rh = mod['rotor_holes']
    want = ring(rh['radius'], rh['angles_deg'])
    out['rotor_holes'] = match_holes(s, FA, want, rh['hole_r'], (ft['journal_z'][0], rh['seat_z']))
    out['counterbores'] = match_holes(s, FA, want, rh['cbore_r'], (rh['seat_z'], pz[1]))
    ins = mod['inserts']
    out['insert_holes'] = match_holes(s, FB, ring(ins['radius'], ins['angles_deg']), ins['hole_r'],
                                      insert_intervals(L, FB, ins))
    # the plate's faces in the dump's plate frame (where the builder put it), and in module B's
    # frame (information: the dump's plate frame is not exactly module B's, by up to microns)
    pl = L['plate']
    FP = (pl['R'], pl['origin'])
    for nm, F, zz_plan in (('plate_faces_z_mm', FP, pl['z']), ('plate_faces_z_in_b_mm', FB, mod['plate_z'])):
        zF = [F[0][0][2], F[0][1][2], F[0][2][2]]
        zs = []
        for nrm, o, area, c in planes(s):
            if G.line_angle_deg(nrm, zF) < 1e-3 and area > 100.0:
                zz = G.v_dot(G.v_sub(c, F[1]), zF)
                if abs(zz - zz_plan[0]) < 0.6 or abs(zz - zz_plan[1]) < 0.6:
                    zs.append(zz)
        out[nm] = sorted(set(round(z, 6) for z in zs))
    out['plate_z_plan_mm'] = list(pl['z'])
    zP = [pl['R'][0][2], pl['R'][1][2], pl['R'][2][2]]
    out['dump_plate_tilt_from_module_b_deg'] = G.line_angle_deg(zP, [FB[0][0][2], FB[0][1][2], FB[0][2][2]])
    out['section'] = section_frames(d, part, L)
    return out


def end_link_measures(d, part, E):
    s = part.shape
    FA = part.meta['frame_a']
    out = {}
    mo = E['mount']
    z0, z1 = mo['z']
    holes = mo.get('holes') or []
    if holes:
        rr = holes[0]['r']
        out['flange_holes'] = match_holes(s, FA, [(h['x'], h['y']) for h in holes], rr, (z0, z1), depth='through')
        out['flange_holes']['pattern'] = (mo.get('pattern') or {}).get('text')
        found = [g for g in coaxial_cylinders(s, FA) if abs(g['r'] - rr) <= HOLE_R_TOL_MM]
        if found:
            out['flange_holes']['pcd_measured_mm'] = 2.0 * sum(math.hypot(g['x'], g['y']) for g in found) / len(found)
    pin = mo.get('pin')
    if pin:
        out['pin'] = match_holes(s, FA, [(pin['x'], pin['y'])], pin['r'], (z0, z1), depth='through')
    rh = d['module']['rotor_holes']
    ft = d['module']['fused_top']
    pz = part.meta.get('pad_z') or [0.0, max(d['module']['pad_t'], d['module']['rotor_pad_t'])]
    out['rotor_holes'] = match_holes(s, FA, ring(rh['radius'], rh['angles_deg']), rh['hole_r'],
                                     (ft['journal_z'][0], rh['seat_z']))
    zA = [FA[0][0][2], FA[0][1][2], FA[0][2][2]]
    tops = [G.v_dot(G.v_sub(o, FA[1]), zA) for nrm, o, area, c in planes(s)
            if G.line_angle_deg(nrm, zA) < 1e-3 and area > 50.0]
    out['mount_face_z_mm'] = max(tops) if tops else None
    out['mount_face_z_plan_mm'] = mo['z'][1]
    return out


# ---------------- interference ----------------

def _volume(shape_wrapped):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape_wrapped, g)
    return g.Mass()


def common(a, b):
    """(OCP shape, volume) of the boolean intersection of two shapes; (None, None) if the
    kernel fails."""
    try:
        op = BRepAlgoAPI_Common(a.wrapped if hasattr(a, 'wrapped') else a,
                                b.wrapped if hasattr(b, 'wrapped') else b)
        op.Build()
        if not op.IsDone():
            return None, None
        sh = op.Shape()
        return sh, _volume(sh)
    except Exception:
        return None, None


def overlap_volume(a, b):
    return common(a, b)[1]


def bearing_zone(d, F):
    """The fused top and journal room inside module F (r <= disk_r, journal_z0 .. 0): where a
    solid stand-in stator overlaps the link's rotor end by design (the planner's model)."""
    ft = d['module']['fused_top']
    return G.place(G.cylinder(ft['disk_r'] + 0.01, ft['journal_z'][0] - 0.01, 0.01), F)


def module_envelope(d, F):
    """The module's own space in frame F: the dump's module_profile bands (z0, z1, r) as one
    solid of revolution. Two bodies of one module may overlap inside it (bearing, actuator in
    the stator): the module's design; any overlap outside it is a finding."""
    from build123d import Solid
    bands = [b for b in d['module'].get('module_profile') or [] if b[1] > b[0] and b[2] > 0]
    if not bands:
        return None
    s = None
    for z0, z1, r in bands:
        c = G.cylinder(r + 0.01, z0 - 0.01, z1 + 0.01)
        s = c if s is None else s.fuse(c)
    return G.place(s.clean(), F)


def pair_zone(pa, pb):
    """Which design zone may hold an overlap of this pair, by geometry only: ('bearing room',
    module label, the part whose frame and body carry it) for a module body against the link
    its own rotor carries; ('module envelope', label, part) for two bodies of one module; None
    otherwise. The labels only say WHICH zone to measure; what is exempt is the part of the
    overlap inside it (EXO-713, Codex: a 27 mm3 overlap far from the bearing was exempt by
    its side labels)."""
    ja, jb = pa.meta.get('joint'), pb.meta.get('joint')
    sa, sb = pa.meta.get('side'), pb.meta.get('side')
    for p, q in ((pa, pb), (pb, pa)):
        if p.meta.get('side') and p.meta.get('frame') and q.kind in ('link', 'end_link') and q.meta.get('a') == p.meta.get('joint'):
            return 'bearing room', p.meta['joint'], p
    if ja and ja == jb and sa and sb and pa.meta.get('frame'):
        st = pa if sa == 'stator' else pb
        return 'module envelope', ja, st
    return None


def _zone_manifold(d, ms, kind, lab, part):
    key = (kind, lab)
    cache = ms.__dict__.setdefault('_zones', {})
    if key not in cache:
        F = part.meta['frame']
        shp = bearing_zone(d, F) if kind == 'bearing room' else module_envelope(d, F)
        cache[key] = (shp, MS.manifold_of(shp)[0] if shp is not None else None)
    return cache[key]


GAP_SEARCH = 2.0 * MS.TOL + 1e-6       # true surfaces lie within TOL of their meshes


def _pair(d, parts, M, ms, i, j, brep_check, min_report):
    """One pair at one pose: the row (or None when clear), and its state."""
    pa, pb = parts[i], parts[j]
    A, B = ms.posed(i, M[pa.body]), ms.posed(j, M[pb.body])
    inter = A ^ B
    vm = inter.volume()
    band = inter.surface_area() * MS.TOL if vm > 0 else 0.0
    if vm <= 0.0:
        gap = A.min_gap(B, GAP_SEARCH)
        if gap >= GAP_SEARCH:
            return None, 'clear'
    vb, cshape = None, None
    if brep_check:
        a = G.motion(pa.shape, M[pa.body])
        b = G.motion(pb.shape, M[pb.body])
        cshape, vb = common(a, b)
    row = {'a': pa.name, 'b': pb.name, 'mesh_mm3': vm, 'mesh_band_mm3': band, 'brep_mm3': vb}
    if vb is None:
        vol, method = vm, ('mesh boolean (B-rep not run)' if not brep_check else 'mesh boolean (B-rep boolean failed)')
        agree = None
    elif abs(vb - vm) <= max(band, 1e-6, 1e-3 * max(vm, vb)):
        vol, method, agree = vb, 'B-rep boolean (the mesh agrees within its band)', True
    else:
        agree = False
        if vm >= vb:
            vol, method = vm, 'mesh boolean (the B-rep boolean gave %.4g: kept, engines disagree)' % vb
        else:
            vol, method = vb, 'B-rep boolean (the mesh gave %.4g: kept, engines disagree)' % vm
    row.update(volume_mm3=vol, method=method, engines_agree=agree, uncertainty_mm3=band)
    zone = pair_zone(pa, pb) if d.get('module') else None
    in_zone = 0.0
    if zone is not None and vol > 0:
        kind, lab, st = zone
        zshape, zman = _zone_manifold(d, ms, kind, lab, st)
        if zman is not None:
            if method.startswith('B-rep') and cshape is not None:
                in_zone = common(Shape.cast(cshape), G.motion(zshape, M[st.body]))[1] or 0.0
            else:
                in_zone = (inter ^ zman.transform(MS.affine(M[st.body]))).volume()
        row['zone'] = '%s of %s' % (kind, lab)
        row['in_zone_mm3'] = in_zone
    rest = max(0.0, vol - in_zone)
    row['outside_zone_mm3'] = rest
    is_stop = zone is not None and zone[0] == 'bearing room' and zone[2].kind == 'joint_stop'
    # the threshold for 'nothing beyond contact': with the B-rep number (exact up to the kernel's
    # tolerance) the report line; with the mesh alone its band
    floor = min_report if vb is not None else max(min_report, band)
    if vb is None and vm <= 0:
        cls = 'contact within 2 x chord (not resolved: B-rep not run)'
    elif rest <= floor:
        if in_zone > min_report:
            cls = 'design (inside the %s)' % row['zone']
        elif vb is None:
            cls = 'contact or overlap within the mesh band (B-rep not run)'
        else:
            cls = 'contact (no overlap)'
    elif is_stop:
        cls = 'stop contact'
    elif rest >= CLASH_MM3:
        cls = 'CLASH' + (' outside the %s' % row['zone'] if zone else '')
    else:
        cls = 'sliver (< %g mm3)' % CLASH_MM3 + (' outside the %s' % row['zone'] if zone else '')
    row['class'] = cls
    return row, cls


def interference(d, parts, M, ms, pairs=None, min_report=REPORT_MM3, brep_check=True):
    """Every pair of posed parts, its overlap measured and classified (EXO-713).

    A pair is CHECKED when the boxes of both meshes, padded by 2 x chord, meet (the true
    surfaces lie within one chord of their meshes, so pairs farther apart cannot touch).
    A part whose mesh is not a closed manifold (or whose mesh volume is off its B-rep volume by
    more than area x chord) makes every pair with it NOT CHECKED (never 0, never no clash).
    Per checked pair: the mesh boolean (manifold3d) with its band (the overlap's surface area
    x chord), then where the meshes overlap or come within 2 x chord, OpenCascade's B-rep
    boolean. Agreeing within the band, the B-rep number is kept; disagreeing, the LARGER is
    kept and both are reported (the B-rep boolean misses near-coplanar overlaps, the mesh misses
    penetrations under the chord). The part of the overlap inside a design zone found by
    geometry (the bearing room of a module against the link its rotor carries, the module
    envelope for two bodies of one module) is the design; the rest is a finding.
    Pairs on one rigid body are pose-independent: measured once and reused at every pose."""
    n = len(parts)
    cand = pairs if pairs is not None else [(i, j) for i in range(n) for j in range(n) if i < j]
    pad = GAP_SEARCH
    boxes = []
    for i, p in enumerate(parts):
        boxes.append(ms.posed(i, M[p.body]).bounding_box() if ms.usable[i] else None)
    fixed = ms.__dict__.setdefault('_fixed', {})
    rows, checked, not_checked, counts, unresolved = [], [], [], {}, []
    n_apart = 0
    for i, j in cand:
        pa, pb = parts[i], parts[j]
        if not (ms.usable[i] and ms.usable[j]):
            bad = [parts[k].name for k in (i, j) if not ms.usable[k]]
            why = '; '.join('%s: mesh %s' % (parts[k].name, ms.status[k]) for k in (i, j) if not ms.usable[k])
            not_checked.append({'a': pa.name, 'b': pb.name, 'why': why})
            rows.append({'a': pa.name, 'b': pb.name, 'volume_mm3': None, 'class': 'NOT CHECKED', 'why': why,
                         'parts_without_mesh': bad})
            counts['NOT CHECKED'] = counts.get('NOT CHECKED', 0) + 1
            continue
        a, b = boxes[i], boxes[j]
        if not all(a[k] <= b[k + 3] + pad and b[k] <= a[k + 3] + pad for k in range(3)):
            n_apart += 1
            continue
        checked.append([i, j])
        if pa.body == pb.body and (i, j, brep_check) in fixed:
            row, cls = fixed[(i, j, brep_check)]
        else:
            row, cls = _pair(d, parts, M, ms, i, j, brep_check, min_report)
            if pa.body == pb.body:
                fixed[(i, j, brep_check)] = (row, cls)
        key = cls.split(' (')[0].split(' outside')[0].split(' within')[0]
        counts[key] = counts.get(key, 0) + 1
        if row is not None and 'not run' in cls and row['volume_mm3'] < min_report:
            unresolved.append([i, j])          # contacts the mesh alone cannot settle (B-rep off): listed by index
            continue
        if row is not None and (max(row['volume_mm3'], row['mesh_mm3'], row['brep_mm3'] or 0.0) >= min_report
                                or cls.startswith(('CLASH', 'sliver', 'stop', 'design', 'NOT')) or 'not run' in cls):
            rows.append(dict(row))
    rows.sort(key=lambda r: -(r['volume_mm3'] or 0.0))
    return {'pairs_total': len(cand), 'pairs_apart': n_apart, 'pairs_tested': len(checked),
            'pairs_skipped_same_module_same_side': 0,
            'pairs_checked': checked, 'not_checked': not_checked, 'counts': counts, 'rows': rows,
            'unresolved_contacts': unresolved,
            'brep_disagreements': sum(1 for r in rows if r.get('engines_agree') is False),
            'face_contacts_or_zero': counts.get('contact', 0) + counts.get('clear', 0),
            'engine': 'mesh boolean (manifold3d) on the kernel tessellation (chord %.3g mm), band = overlap '
                      'surface area x chord; OpenCascade BRepAlgoAPI_Common where the meshes overlap or '
                      'come within 2 x chord; the B-rep number when both agree within the band, else the '
                      'larger of the two, both kept' % MS.TOL,
            'clash_rule': 'CLASH: >= %g mm3 outside any design zone (beyond the band when the engines '
                          'agree); sliver: %g to %g mm3; design: inside the bearing room or the module '
                          'envelope, by geometry' % (CLASH_MM3, min_report, CLASH_MM3),
            'checked_rule': 'pairs whose mesh boxes, padded by 2 x chord (%.3g mm), meet; parts with a '
                            'mesh that is not a closed manifold make their pairs NOT CHECKED' % pad}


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
    outside (others at the reference pose). Inside should be 0, outside > 0. Mesh volumes;
    a pair whose mesh is unusable gives a row with `not_measured`."""
    out = []
    windows = d.get('planner_stop_windows_deg') or {}
    for m in d['modules']:
        lab = m['label']
        carrier = [p for p in parts if p.kind in ('link', 'end_link') and p.meta.get('a') == lab
                   and p.meta.get('stop')]
        js = [p for p in parts if p.kind == 'joint_stop' and p.meta.get('joint') == lab]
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
        ia, ib = parts.index(carrier[0]), parts.index(js[0])
        if not (ms.usable[ia] and ms.usable[ib]):
            row['not_measured'] = 'a mesh is not a closed manifold'
            row['pass'] = None
            out.append(row)
            continue
        for nm, q in (('lower_inside', lo + step), ('lower_outside', lo - step),
                      ('upper_inside', hi - step), ('upper_outside', hi + step)):
            qd = dict(ref_deg)
            qd[lab] = q
            M = kin.motions(qd)
            row[nm + '_mm3'] = (ms.posed(ia, M[carrier[0].body]) ^ ms.posed(ib, M[js[0].body])).volume()
            a = G.motion(carrier[0].shape, M[carrier[0].body])
            b = G.motion(js[0].shape, M[js[0].body])
            row[nm + '_brep_mm3'] = overlap_volume(a, b)
        row['pass'] = (row['lower_inside_mm3'] < 1e-3 and row['upper_inside_mm3'] < 1e-3
                       and row['lower_outside_mm3'] > 1e-3 and row['upper_outside_mm3'] > 1e-3)
        out.append(row)
    return out
