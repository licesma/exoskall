"""Checks MEASURED ON THE SOLIDS: validity, module axes against the robot URDF, link ends on
their module frames, the ribbon section at every segment and across every junction, holes (one
to one, on the axis, at the right depth, no web across them), end link pattern, stop brackets.

Features are recognised on the finished B-rep (cylindrical and planar faces after every
boolean, plane sections, OpenCascade's point classifier), never read back from the builder's
inputs. What is computed from the dump's own vectors (how far its stored section normals are
from the carried frame) is named `dump_...` and kept apart from the measurements. The pairwise
clash volumes are in clash.py (manifold3d, EXO-816).
"""
import math

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Pln, gp_Pnt, gp_Dir

from build123d import Shape, Vector

from . import geom as G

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
    radius: [{'x', 'y', 'r', 'z': [z0, z1] the longest run, 'runs': [[z0, z1], ...], 'area'}].
    Extents along the axis are joined only where they touch, or where the axis between them
    is AIR (a bore crossing a pocket): where the axis between two faces is in material (a web,
    two blind holes from opposite sides) the runs stay apart (EXO-816; EXO-787: two R2 blind
    holes 1 mm apart read as one clear 8 mm bore)."""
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
                g['ext'].append(zz)
                g['area'] += c['area']
                break
        else:
            groups.append({'x': q[0], 'y': q[1], 'r': c['r'], 'ext': [zz], 'area': c['area']})
    for g in groups:
        runs = []
        for z0, z1 in sorted(g['ext']):
            if runs and z0 <= runs[-1][1] + 1e-6:
                runs[-1][1] = max(runs[-1][1], z1)
            elif runs and not shape.is_inside(Vector(*G.frame_point(F, [g['x'], g['y'], 0.5 * (runs[-1][1] + z0)]))):
                runs[-1][1] = max(runs[-1][1], z1)          # air between: the same bore through a pocket
            else:
                runs.append([z0, z1])
        g['runs'] = runs
        g['z'] = max(runs, key=lambda r: r[1] - r[0])
        del g['ext']
    return groups


def match_holes(shape, F, want_xy, r_plan, z_plan, depth='exact'):
    """The plan's holes (x, y in F, radius r_plan, axial interval z_plan in F) against the
    solid's cylindrical faces parallel to F's z, ONE TO ONE: a found axis serves one hole.
    Radius and extent are measured. A hole is FOUND when an axis within HOLE_POS_TOL_MM carries
    a face of radius r_plan (HOLE_R_TOL_MM) with ONE run (no material across the bore) that
    covers z_plan (HOLE_Z_TOL_MM). With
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
        z0, z1, tol = (z_plan[i] if per_hole else (z_plan[0], z_plan[1], HOLE_Z_TOL_MM))
        cov = [r for r in g['runs'] if r[0] <= z0 + tol and r[1] >= z1 - tol]
        zr = cov[0] if cov else g['z']
        covers = bool(cov)
        exact = abs(zr[0] - z0) <= tol and abs(zr[1] - z1) <= tol
        rows[i] = {'pos_err_mm': math.hypot(g['x'] - w[0], g['y'] - w[1]), 'r_mm': g['r'],
                   'z_mm': zr, 'runs_mm': g['runs'], 'r_ok': abs(g['r'] - r_plan) <= HOLE_R_TOL_MM, 'covers': covers,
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
            'runs_measured_mm': [h['runs_mm'] if h else None for h in holes],
            'not_found': [i for i, h in enumerate(holes) if not (h and h['r_ok'] and h['covers'])],
            'blocked': ([i for i, h in enumerate(holes) if h and h['r_ok'] and h['longer']]
                        if depth == 'exact' else []),
            'extra_same_radius': len(extra)}


def ring(radius, angles):
    return [(radius * math.cos(math.radians(a)), radius * math.sin(math.radians(a))) for a in angles]


# ---------------- module axes against the URDF ----------------

def module_axes(d, parts, robot, q_deg, M):
    """Per module: the stator's cylinder axis (measured on the stator solid posed by the device
    motions M) against the ROBOT URDF's joint axis at the same pose (pinocchio on the robot's
    own URDF: the world Jacobian's column, the joint origin); the rotor face plane along it
    against the URDF origin (the slide). A module without a stand-in stator gives a row with
    `not_measured` (a real module STEP has no single stator cylinder of the dump's radius)."""
    out = []
    mods = dict((m['label'], m) for m in d['modules'])
    labels = [m['label'] for m in d['modules']]
    names = dict((m['label'], m['joint']) for m in d['modules'])
    axes = robot.axes(dict((names[lab], q_deg.get(lab, 0.0)) for lab in labels), [names[lab] for lab in labels])
    for lab in labels:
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
        ax_u, o_u = axes[names[lab]]
        ax_u, o_u = [float(x) for x in ax_u], [float(x) for x in o_u]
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
        row = {'joint': lab, 'urdf_joint': names[lab], 'axis_vs_urdf_deg': ang,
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
    that holds p, in the basis (wd, n) of that plane. Returns its minimum rectangle (width along
    its long side, thickness, the turn of the long side from wd, deg, signed about d, centre
    offset), the long side as a WORLD direction (`long_dir`), and `rectangle`: the loop's own
    area equals its minimum rectangle's (the ribbon alone: a loop that takes in the pad or the
    plate is no rectangle). From the loop's straight edges that are the ribbon's own faces (at
    T/2 from p within 45 deg of wd, or at W/2 within 45 deg of n): `edge_turn_deg`, the largest
    turn of those edges, and `edge_dir` in world. None when no loop of the section holds p."""
    from build123d import Face, Wire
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

    def world(a_deg):
        a = math.radians(a_deg)
        return G.v_add(G.v_scale(wd, math.cos(a)), n, math.sin(a))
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
        try:
            area = Face(w).area
        except Exception:
            area = None
        out = {'width_mm': long_, 'thickness_mm': short, 'turn_from_carried_deg': ang,
               'centre_off_mm': [float(c[0]), float(c[1])], 'long_dir': world(ang),
               'loop_area_mm2': area,
               'rectangle': area is not None and abs(area - long_ * short) <= 1e-4 * long_ * short}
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
                out['edge_dir'] = world(out['edge_turn_deg'])
                out['edges_used'] = len(turns)
        return out
    return None


def transport(seg, f_from, f_to, v):
    """A world direction carried along a segment of the dump's centre line from fraction f_from
    to f_to by the segment's OWN geometry: turned about an arc's axis by the arc angle between
    them, or about a straight's tangent by its roll_rad between them. Uses the plan's centre
    line only, never the builder's section frame."""
    if seg['type'] == 'arc':
        _c, _r, k, _e1, _e2, theta = G.arc_geom(seg)
        return G.rot_about(k, theta * (f_to - f_from), v)
    t = G.v_unit(G.v_sub(seg['p1'], seg['p0']))
    return G.rot_about(t, G.seg_roll(seg) * (f_to - f_from), v)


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


EXTRA_STATIONS = (0.15, 0.3, 0.7, 0.85)


def section_frames(d, part, L, end_mm=0.05):
    """The ribbon's section measured on the built solid. Stations: at end_mm from each segment's
    start, at its middle and end_mm before its end; where none of them on the whole link shows
    the ribbon alone, also at 15, 30, 70, 85 percent of each segment. A station is SIZED (W x T
    measured) where the section loop is the ribbon alone: a rectangle, or clear of the rotor end
    and the plate by the section's half diagonal. Elsewhere its turn is read from the ribbon's
    own face edges, size not measured. Each junction where both sides are sized: the angle
    between the section's long side measured just before and just after it, both carried to the
    junction by the centre line's own geometry (`transport`), in world: one frame across the
    junction (EXO-816; EXO-788: a 10 deg jump read 9.9e-14 when each side was measured from its
    own carried frame).
    `sized_stations` 0 means W x T NOT MEASURED on this link."""
    s = part.shape
    mod = d['module']
    FA = part.meta['frame_a']
    W, T = L['section']['width'], L['section']['thickness']
    reach = 0.5 * math.hypot(W, T) + 0.01
    carried = G.carried_normals(L['centre_line'])     # the plan's frame, not the one the builder kept
    cl = L['centre_line']

    def station(i, nm, f):
        seg, n0 = cl[i], carried[i][0]
        q, dd, n = G.seg_point_frame(seg, f, n0)
        st = {'segment': i, 'type': seg['type'], 'at': nm, 'f': f}
        clear = _clear_of_ends(L, mod, FA, q, reach)
        wd = G.v_unit(G.v_cross(dd, n))
        sec = section_at(s, q, dd, wd, n, reach, W, T)
        if sec is None:
            st['not_measured'] = 'no loop of the section holds the centre line point'
            if clear:
                st['error'] = 'no ribbon where the centre line runs clear of the rotor end and the plate'
        elif clear or sec['rectangle']:
            st.update(sec)
            st['how'] = 'the section loop is a rectangle (the ribbon alone)' if sec['rectangle'] else \
                'clear of the rotor end and the plate, size measured'
            st['width_err_mm'] = sec['width_mm'] - W
            st['thickness_err_mm'] = sec['thickness_mm'] - T
            st['dir'] = sec['long_dir']
        elif 'edge_turn_deg' in sec:
            st['how'] = ('the loop takes in the rotor end or the plate (%.3f x %.3f mm): turn from the '
                         'ribbon\'s own face edges, size not measured' % (sec['width_mm'], sec['thickness_mm']))
            st['turn_from_carried_deg'] = sec['edge_turn_deg']
            st['edges_used'] = sec['edges_used']
            st['dir'] = sec['edge_dir']
        else:
            st['not_measured'] = ('the section loop here takes in the rotor end or the plate (%.3f x %.3f mm) '
                                  'and shows no ribbon face edge' % (sec['width_mm'], sec['thickness_mm']))
        return st
    stations, by_seg = [], []
    for i, seg in enumerate(cl):
        length = G.seg_length(seg)
        row = {}
        if length > G.ZERO_SEG_MM:
            e = min(end_mm, 0.25 * length) / length
            for nm, f in (('start', e), ('mid', 0.5), ('end', 1.0 - e)):
                row[nm] = station(i, nm, f)
                stations.append(row[nm])
        by_seg.append(row)
    if not any('width_err_mm' in x for x in stations):
        for i, seg in enumerate(cl):
            if G.seg_length(seg) <= G.ZERO_SEG_MM:
                continue
            for f in EXTRA_STATIONS:
                st = station(i, 'extra', f)
                stations.append(st)
                if 'width_err_mm' in st:
                    break
            if any('width_err_mm' in x for x in stations):
                break
    junctions = []
    for i in range(len(by_seg) - 1):
        a = by_seg[i].get('end')
        j = i + 1
        while j < len(by_seg) and not by_seg[j]:
            j += 1
        b = by_seg[j].get('start') if j < len(by_seg) else None
        if a is None or b is None:
            continue
        if 'width_err_mm' in a and 'width_err_mm' in b:
            va = transport(cl[i], a['f'], 1.0, a['dir'])
            vb = transport(cl[j], b['f'], 0.0, b['dir'])
            junctions.append({'after_segment': i, 'step_deg': G.line_angle_deg(va, vb),
                              'rule': 'long side before and after, carried to the junction by the centre line'})
        else:
            junctions.append({'after_segment': i, 'not_measured': 'a side is not the ribbon alone (it meets the '
                                                                  'rotor end or the plate)'})
    meas = [x for x in stations if 'turn_from_carried_deg' in x]
    out = {'stations': stations, 'junctions': junctions, 'n_stations': len(stations), 'n_measured': len(meas),
           'errors': [x for x in stations if 'error' in x],
           'rule': 'plane sections normal to the centre line at %.2f mm from each segment end and at its '
                   'middle (and at 15, 30, 70, 85 percent where none of those shows the ribbon alone); the '
                   'loop holding the centre line point, its minimum rectangle; W x T measured where that loop '
                   'is a rectangle or the ball of the section half diagonal (%.2f mm) is clear of the rotor end '
                   'and the plate; turn = its long side from the carried width direction' % (end_mm, reach)}
    sized = [x for x in meas if 'width_err_mm' in x]
    out['sized_stations'] = len(sized)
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
        for run in g['runs']:
            if min(run[1], z_band[1]) - max(run[0], z_band[0]) > 1e-6:
                if best is None or g['r'] > best[0]:
                    best = (g['r'], run)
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


# ---------------- stops ----------------

def stop_brackets(d, parts, device, ref_deg, ms, step=0.25):
    """For every joint whose rotor carries a link stop: the overlap of that link (or end link)
    with the module's joint stop at each end of the planned window, `step` deg inside and
    outside (others at the reference pose), posed by the device URDF (pinocchio) and measured
    by manifold3d on the meshes. Inside should be 0, outside > 0. A pair whose mesh is
    unusable gives a row with `not_measured`."""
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
            P = device.placements(qd)
            row[nm + '_mm3'] = (ms.posed(ia, P[carrier[0].body]) ^ ms.posed(ib, P[js[0].body])).volume()
        row['pass'] = (row['lower_inside_mm3'] < 1e-3 and row['upper_inside_mm3'] < 1e-3
                       and row['lower_outside_mm3'] > 1e-3 and row['upper_outside_mm3'] > 1e-3)
        out.append(row)
    return out
