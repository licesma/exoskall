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

from . import constants as C
from . import geom as G

AXIS_TOL_DEG = 1e-6            # a module axis measured on the posed stator against the URDF
AXIS_TOL_MM = 1e-6             # ... its line, and the rotor face slide
HOLE_POS_TOL_MM = 0.05         # a hole axis this close to the plan's is that hole
HOLE_R_TOL_MM = 1e-4
HOLE_Z_TOL_MM = 1e-3
SECTION_TOL_MM = 1e-3          # width and thickness of the ribbon section
SECTION_TOL_DEG = 1e-3         # its orientation against the carried frame
REPORT_MM3 = 1e-3              # a screw gauge meeting less material than this is clear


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


GAUGE_CLEAR_MM = 0.05     # the screw gauge is this much smaller than the planned hole, ends inset as much


def gauge_volume(mesh, F, x, y, r, z0, z1, frame=None):
    """The part's material inside a gauge solid (a cylinder of r at (x, y) in frame F over z0..z1,
    GAUGE_CLEAR_MM smaller in radius and at each end), by manifold3d on the part's mesh `mesh`
    (expressed in `frame`, None: world). 0 for a clear bore."""
    from . import meshes as MS
    c = GAUGE_CLEAR_MM
    if r - c <= 0 or z1 - z0 <= 2 * c:
        return 0.0
    g, st, _v = MS.manifold_of(G.place(G.cylinder(r - c, z0 + c, z1 - c, x, y), F), frame=frame)
    if st != 'NoError':
        raise ValueError('screw gauge mesh %s' % st)
    return max(0.0, (mesh ^ g).volume())


def match_holes(shape, F, want_xy, r_plan, z_plan, depth='exact', mesh=None, frame=None):
    """The plan's holes (x, y in F, radius r_plan, axial interval z_plan in F) against the
    solid's cylindrical faces parallel to F's z, ONE TO ONE: a found axis serves one hole.
    Radius and extent are measured. A hole is FOUND when an axis within HOLE_POS_TOL_MM carries
    a face of radius r_plan (HOLE_R_TOL_MM) with ONE run (no material across the bore) that
    covers z_plan (HOLE_Z_TOL_MM), and a screw gauge over z_plan (`gauge_volume`, on the part's
    manifold3d mesh `mesh` in `frame`; the shape is meshed here when none is given) meets no
    material (EXO-876: an off-centre web, a web with a hole, a constriction read clear). With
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
    if mesh is None and any(h and h['r_ok'] and h['covers'] for h in holes):
        from . import meshes as MS
        mesh, st, _v = MS.manifold_of(shape, frame=frame)
        if st != 'NoError':
            raise ValueError('the part\'s mesh for the screw gauge: %s' % st)
    for i, h in enumerate(holes):
        if h and h['r_ok'] and h['covers']:
            z0, z1, tol = (z_plan[i] if per_hole else (z_plan[0], z_plan[1], HOLE_Z_TOL_MM))
            h['gauge_mm3'] = gauge_volume(mesh, F, want_xy[i][0], want_xy[i][1], r_plan, z0 + tol, z1 - tol, frame)
            h['covers'] = h['gauge_mm3'] < REPORT_MM3
    ok = [h for h in holes if h and h['r_ok'] and h['covers']]
    extra = [g for j, g in enumerate(groups) if j not in used_g and abs(g['r'] - r_plan) <= HOLE_R_TOL_MM]
    return {'n_plan': len(want_xy), 'r_plan_mm': r_plan, 'z_plan_mm': [list(z) for z in z_plan] if per_hole else list(z_plan),
            'depth_rule': depth,
            'found': len(ok), 'missing': len(want_xy) - len(ok),
            'max_pos_err_mm': max(h['pos_err_mm'] for h in ok) if ok else None,
            'r_measured_mm': sorted(set(round(h['r_mm'], 9) for h in holes if h)),
            'z_measured_mm': [h['z_mm'] if h else None for h in holes],
            'runs_measured_mm': [h['runs_mm'] if h else None for h in holes],
            'gauge_mm3': [h.get('gauge_mm3') if h else None for h in holes],
            'gauge_rule': 'a cylinder %g mm smaller in radius than the hole over its planned depth, inset %g mm at '
                          'each end: the part\'s material inside it (manifold3d), 0 for a clear bore'
                          % (GAUGE_CLEAR_MM, GAUGE_CLEAR_MM),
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

def _min_rect(P):
    """Minimum-area rectangle around 2D points (shapely's minimum_rotated_rectangle): (long side,
    short side, angle of the long side from +x in deg, -90 .. 90, centre); None when degenerate."""
    import shapely
    r = shapely.minimum_rotated_rectangle(shapely.MultiPoint([tuple(x) for x in P]))
    if r.geom_type != 'Polygon':
        return None
    c = np.asarray(r.exterior.coords)[:4]
    e1, e2 = c[1] - c[0], c[2] - c[1]
    la, lb = float(np.linalg.norm(e1)), float(np.linalg.norm(e2))
    u = e1 if la >= lb else e2
    ang = (math.degrees(math.atan2(u[1], u[0])) + 90.0) % 180.0 - 90.0
    return max(la, lb), min(la, lb), ang, c.mean(axis=0)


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
        r = _min_rect(pts)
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


# The plan's centre line and section frame, transported HERE from the plan's own points (numpy and
# scipy Rotation), not with the builder's frame rule (geom.carried_normals, geom.arc_geom): a fault
# shared by the builder and the check would read 0 (EXO-876; Codex: a 1 deg error in both read 0).

def _arc3(seg):
    """(centre, radius, unit axis k, sweep theta rad) of the arc through the plan's p0, pm, p1."""
    p0, pm, p1 = (np.asarray(seg[k], float) for k in ('p0', 'pm', 'p1'))
    k = np.cross(pm - p0, p1 - pm)
    k /= np.linalg.norm(k)
    u, v = p0 - pm, p1 - pm
    theta = 2.0 * math.pi - 2.0 * math.atan2(np.linalg.norm(np.cross(u, v)), u @ v)
    ch = p1 - p0
    r = np.linalg.norm(ch) / (2.0 * math.sin(0.5 * theta))
    c = 0.5 * (p0 + p1) + np.cross(k, ch / np.linalg.norm(ch)) * r * math.cos(0.5 * theta)
    return c, r, k, theta


def _turn(axis, ang, v):
    from scipy.spatial.transform import Rotation
    return Rotation.from_rotvec(np.multiply(ang, axis)).apply(v)


def _roll(seg):
    r = seg.get('roll_rad')
    return (float(r[1]) - float(r[0])) if r else 0.0


def plan_length(seg):
    if seg['type'] == 'line':
        return float(np.linalg.norm(np.subtract(seg['p1'], seg['p0'])))
    _c, r, _k, theta = _arc3(seg)
    return float(r * theta)


def plan_frame(seg, f, n_start):
    """(point, unit tangent, unit section normal) at fraction f of a segment whose transported
    normal at its start is n_start: made square to a straight and turned about it by its roll, or
    turned with the tangent about an arc's axis."""
    n_start = np.asarray(n_start, float)
    if seg['type'] == 'line':
        p0, p1 = np.asarray(seg['p0'], float), np.asarray(seg['p1'], float)
        t = (p1 - p0) / np.linalg.norm(p1 - p0)
        n = n_start - t * (n_start @ t)
        n = _turn(t, _roll(seg) * f, n / np.linalg.norm(n))
        return p0 + f * (p1 - p0), t, n
    c, _r, k, theta = _arc3(seg)
    p0 = np.asarray(seg['p0'], float)
    t0 = np.cross(k, p0 - c)
    t0 /= np.linalg.norm(t0)
    n0 = n_start - t0 * (n_start @ t0)
    n0 /= np.linalg.norm(n0)
    return c + _turn(k, theta * f, p0 - c), _turn(k, theta * f, t0), _turn(k, theta * f, n0)


def plan_normals(cl):
    """The section normal at the start of each segment: the first segment's n0 transported."""
    out, n = [], np.asarray(cl[0]['n0'], float)
    for seg in cl:
        out.append(n)
        if seg['type'] == 'arc' or plan_length(seg) > G.ZERO_SEG_MM:
            n = plan_frame(seg, 1.0, n)[2]
    return out


def transport(seg, f_from, f_to, v):
    """A world direction carried along a segment from fraction f_from to f_to by the segment's
    own geometry (an arc's turn, a straight's roll), as plan_frame turns the section."""
    if seg['type'] == 'arc':
        _c, _r, k, theta = _arc3(seg)
        return _turn(k, theta * (f_to - f_from), v)
    t = np.subtract(seg['p1'], seg['p0'])
    return _turn(t / np.linalg.norm(t), _roll(seg) * (f_to - f_from), v)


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
EDGE_TURN_MAX_DEG = 30.0          # a junction side read from face edges alone is trusted below this turn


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
    cl = L['centre_line']
    starts = plan_normals(cl)                        # transported here, not the builder's frame

    def station(i, nm, f):
        seg = cl[i]
        q, dd, n = (x.tolist() for x in plan_frame(seg, f, starts[i]))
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
        length = plan_length(seg)
        row = {}
        if length > G.ZERO_SEG_MM:
            e = min(end_mm, 0.25 * length) / length
            for nm, f in (('start', e), ('mid', 0.5), ('end', 1.0 - e)):
                row[nm] = station(i, nm, f)
                stations.append(row[nm])
        by_seg.append(row)
    if not any('width_err_mm' in x for x in stations):
        for i, seg in enumerate(cl):
            if plan_length(seg) <= G.ZERO_SEG_MM:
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
        sized = 'width_err_mm' in a and 'width_err_mm' in b
        if 'dir' in a and 'dir' in b and not sized and max(abs(a['turn_from_carried_deg']),
                                                          abs(b['turn_from_carried_deg'])) >= EDGE_TURN_MAX_DEG:
            junctions.append({'after_segment': i, 'not_performed': 'a side shows only face edges turned %.3g deg from the '
                                                                   'frame: past %g deg they cannot be told apart' % (
                max(abs(a['turn_from_carried_deg']), abs(b['turn_from_carried_deg'])), EDGE_TURN_MAX_DEG)})
        elif 'dir' in a and 'dir' in b:
            va = transport(cl[i], a['f'], 1.0, a['dir'])
            vb = transport(cl[j], b['f'], 0.0, b['dir'])
            junctions.append({'after_segment': i, 'step_deg': G.line_angle_deg(va, vb),
                              'from': 'sized sections' if sized else
                                      'the ribbon\'s own face edges on at least one side',
                              'rule': 'long side before and after, carried to the junction by the centre line'})
        else:
            junctions.append({'after_segment': i, 'not_applicable': 'a side shows no free ribbon face (the section '
                                                                    'there is inside the rotor end or the plate)'})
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


PROBE_F = (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9)
PROBE_STEP_MM = 0.05
PROBE_ACROSS_W = (-0.9, -0.5, 0.0, 0.5, 0.9)     # thickness lines, at these fractions of W/2 across
PROBE_ACROSS_T = (-0.75, 0.0, 0.75)              # width lines, at these fractions of T/2 across


def _run(shape, q, axis):
    """(extent along +axis, extent along -axis) of the shape's material that holds q, on the line
    through q (build123d: the solid intersected by the axis); None when q is not in material."""
    from build123d import Axis
    q, axis = np.asarray(q, float), np.asarray(axis, float)
    hit = shape.intersect(Axis(tuple(q), tuple(axis)))
    iv = sorted(sorted(float((np.array(tuple(e.position_at(k))) - q) @ axis) for k in (0.0, 1.0))
                for e in (hit.edges() if hit else []))
    runs = []
    for a, b in iv:
        if runs and a <= runs[-1][1] + 1e-7:
            runs[-1][1] = max(runs[-1][1], b)
        else:
            runs.append([a, b])
    for a, b in runs:
        if a <= 1e-9 and b >= -1e-9:
            return b, -a
    return None


def ribbon_probes(d, part, L):
    """W x T where no plane section shows the ribbon alone (EXO-876). At 9 stations per segment,
    on the lines through the centre line point along the section's width and thickness directions
    (transported here, `plan_frame`): where the material holding that point ends on each side.
    Thickness lines also at 0.5 and 0.9 of W/2 to each side, width lines at 0.75 of T/2 (a pad disc
    covers the centre and leaves the ribbon's corners free). Per side and line: at the planned half size (SECTION_TOL_MM), with no planned end feature
    just inside that face (else the face may be the feature's): a reading; shorter, where no
    planned cut is there, or longer, where no planned end feature (pad, stop block, fused top,
    journal, plate) is there: a FAULT reading; otherwise the side is covered (an end feature) or
    cut (a planned hole) there, no reading. A side with no reading on the whole link is NOT
    APPLICABLE: the ribbon has no free face there."""
    from build123d import Vector
    from . import parts as P
    s, mod = part.shape, d['module']
    FA, FB = part.meta['frame_a'], part.meta['frame_b']
    W, T = L['section']['width'], L['section']['thickness']
    pz = P.pad_z(mod, L['pad'])
    pl = L['plate']
    ends = P.rotor_adds(mod, FA, L['pad']['r'], L['pad'].get('outline'), L.get('stop_block'), pz) + [
        G.place(G.outline_prism(pl['outline'], pl['z'][0], pl['z'][1]), (pl['R'], pl['origin']))]
    cuts = P.rotor_cuts(mod, FA, pz) + P.stator_end_cuts(mod, FB)

    def inside(solids, x):
        return any(t.is_inside(Vector(*x)) for t in solids)
    cl = L['centre_line']
    starts = plan_normals(cl)
    sides = dict((k, {'readings': 0, 'faults': [], 'covered': 0, 'cut': 0, 'worst_mm': 0.0})
                 for k in ('W+', 'W-', 'T+', 'T-'))
    stations = 0
    for i, seg in enumerate(cl):
        if plan_length(seg) <= G.ZERO_SEG_MM:
            continue
        for f in PROBE_F:
            q0, t, n = plan_frame(seg, f, starts[i])
            wd = np.cross(t, n)
            wd /= np.linalg.norm(wd)
            lines = [('T', n, 0.5 * T, q0 + a * 0.5 * W * wd) for a in PROBE_ACROSS_W] + \
                    [('W', wd, 0.5 * W, q0 + a * 0.5 * T * n) for a in PROBE_ACROSS_T]
            for key, axis, half, q in lines:
                ext = _run(s, q, axis)
                if ext is None:
                    continue
                stations += 1
                for sign, e in ((1.0, ext[0]), (-1.0, ext[1])):
                    row = sides['%s%s' % (key, '+' if sign > 0 else '-')]
                    if abs(e - half) <= SECTION_TOL_MM and inside(ends, q + sign * (half - PROBE_STEP_MM) * axis):
                        row['covered'] += 1                 # an end feature's face there, not the ribbon's
                    elif abs(e - half) <= SECTION_TOL_MM:
                        row['readings'] += 1
                    elif e < half and inside(cuts, q + sign * (e + PROBE_STEP_MM) * axis):
                        row['cut'] += 1
                    elif e > half and inside(ends, q + sign * (half + min(PROBE_STEP_MM, 0.5 * (e - half))) * axis):
                        row['covered'] += 1
                    else:
                        row['readings'] += 1
                        row['faults'].append({'segment': i, 'f': f, 'at_mm': (q - q0).tolist(), 'half_mm': e,
                                              'plan_half_mm': half})
                        row['worst_mm'] = max(row['worst_mm'], abs(e - half))
    out = {'lines': stations, 'sides': sides,
           'rule': 'on lines along the thickness (at %s of W/2 across) and width (at %s of T/2 across) directions '
                   'through the centre line at %s of each segment: where the material holding the point ends on each '
                   'side, against T/2 and W/2 (%g mm); past it inside a planned end feature, short of it at a planned '
                   'cut, or at it with an end feature under the face: no reading'
                   % (PROBE_ACROSS_W, PROBE_ACROSS_T, ', '.join('%g' % f for f in PROBE_F), SECTION_TOL_MM)}
    for key in ('W', 'T'):
        rs = [sides[key + '+'], sides[key + '-']]
        if any(r['faults'] for r in rs):
            out[key] = 'FAIL'
        elif any(r['readings'] for r in rs):
            out[key] = 'MEASURED on %s' % ' and '.join(k for k, r in zip((key + '+', key + '-'), rs) if r['readings'])
        else:
            out[key] = 'NOT APPLICABLE'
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


def _mesh(shape):
    """The part's manifold3d mesh in world (the screw gauges are measured on it)."""
    from . import meshes as MS
    m, st, _v = MS.manifold_of(shape)
    if st != 'NoError':
        raise ValueError('the part\'s mesh for the screw gauges: %s' % st)
    return m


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
    st = L.get('stop_block')        # the stop block's own rim (r_out may exceed the pad's) is not the pad
    pr = end_radius(s, FA, (max(pz[0], st['z'][1] + C.JOIN_OVERLAP) if st else pz[0], pz[1]))
    out['pad_r_mm'] = pr[0] if pr else None
    out['pad_r_plan_mm'] = L['pad']['r']
    rh = mod['rotor_holes']
    want = ring(rh['radius'], rh['angles_deg'])
    mesh = _mesh(s)
    out['rotor_holes'] = match_holes(s, FA, want, rh['hole_r'], (ft['journal_z'][0], rh['seat_z']), mesh=mesh)
    out['counterbores'] = match_holes(s, FA, want, rh['cbore_r'], (rh['seat_z'], pz[1]), mesh=mesh)
    ins = mod['inserts']
    out['insert_holes'] = match_holes(s, FB, ring(ins['radius'], ins['angles_deg']), ins['hole_r'],
                                      insert_intervals(L, FB, ins), mesh=mesh)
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
    if not out['section'].get('sized_stations'):
        out['section']['probes'] = ribbon_probes(d, part, L)
    return out


def end_link_measures(d, part, E):
    s = part.shape
    FA = part.meta['frame_a']
    out = {}
    mo = E['mount']
    z0, z1 = mo['z']
    holes = mo.get('holes') or []
    mesh = _mesh(s)
    if holes:
        rr = holes[0]['r']
        out['flange_holes'] = match_holes(s, FA, [(h['x'], h['y']) for h in holes], rr, (z0, z1), depth='through',
                                          mesh=mesh)
        out['flange_holes']['pattern'] = (mo.get('pattern') or {}).get('text')
        found = [g for g in coaxial_cylinders(s, FA) if abs(g['r'] - rr) <= HOLE_R_TOL_MM]
        if found:
            out['flange_holes']['pcd_measured_mm'] = 2.0 * sum(math.hypot(g['x'], g['y']) for g in found) / len(found)
    pin = mo.get('pin')
    if pin:
        out['pin'] = match_holes(s, FA, [(pin['x'], pin['y'])], pin['r'], (z0, z1), depth='through', mesh=mesh)
    rh = d['module']['rotor_holes']
    ft = d['module']['fused_top']
    pz = part.meta.get('pad_z') or [0.0, max(d['module']['pad_t'], d['module']['rotor_pad_t'])]
    out['rotor_holes'] = match_holes(s, FA, ring(rh['radius'], rh['angles_deg']), rh['hole_r'],
                                     (ft['journal_z'][0], rh['seat_z']), mesh=mesh)
    out['counterbores'] = match_holes(s, FA, ring(rh['radius'], rh['angles_deg']), rh['cbore_r'],
                                      (rh['seat_z'], pz[1]), mesh=mesh)
    zA = [FA[0][0][2], FA[0][1][2], FA[0][2][2]]
    tops = [G.v_dot(G.v_sub(o, FA[1]), zA) for nrm, o, area, c in planes(s)
            if G.line_angle_deg(nrm, zA) < 1e-3 and area > 50.0]
    out['mount_face_z_mm'] = max(tops) if tops else None
    out['mount_face_z_plan_mm'] = mo['z'][1]
    return out


# ---------------- stops ----------------

def joint_stop_measures(part, record):
    """The built joint stop's arc and radii, measured on its B-rep (its two cylindrical faces about
    the module axis: radii and angular extent in the module frame; its planar faces square to the
    axis: z), against the module's own record (EXO-876, EXO-878: a 60 deg stop was drawn 15 deg)."""
    F = part.meta['frame']
    R = np.asarray(F[0], float)
    radii, arcs, zs = [], [], []
    for f in part.shape.faces():
        ad = BRepAdaptor_Surface(f.wrapped)
        if ad.GetType() == GeomAbs_Cylinder:
            cy = ad.Cylinder()
            x = cy.Position().XDirection()
            x0 = R.T @ np.array([x.X(), x.Y(), x.Z()])
            a0 = math.degrees(math.atan2(x0[1], x0[0]))
            u0, u1 = math.degrees(ad.FirstUParameter()), math.degrees(ad.LastUParameter())
            radii.append(cy.Radius())
            arcs.append(((a0 + u0) % 360.0, u1 - u0))
        elif ad.GetType() == GeomAbs_Plane:
            c = f.center()
            zs.append(float(R.T @ (np.array([c.X, c.Y, c.Z]) - np.asarray(F[1], float)) @ [0, 0, 1]))
    lo = (record['lo_deg']) % 360.0
    arc = record['hi_deg'] - record['lo_deg']
    out = {'r_mm': sorted(round(r, 9) for r in radii), 'r_plan_mm': [record['r_in'], record['r_out']],
           'arc_deg': [a[1] for a in arcs], 'arc_plan_deg': arc,
           'start_deg': [a[0] for a in arcs], 'start_plan_deg': lo,
           'z_mm': sorted(set(round(z, 9) for z in zs)), 'z_plan_mm': list(record['z'])}
    out['ok'] = (len(radii) == 2 and all(abs(a - b) <= 1e-6 for a, b in zip(sorted(radii), out['r_plan_mm']))
                 and all(abs(a[1] - arc) <= 1e-6 for a in arcs) and arcs
                 and all(min(abs(a[0] - lo), 360.0 - abs(a[0] - lo)) <= 1e-6 for a in arcs)
                 and all(any(abs(z - p) <= 1e-6 for z in zs) for p in record['z']))
    return out


def stop_brackets(d, parts, device, ref_deg, ms, windows, step=0.25):
    """For every joint: whether it has a stop on the device (the link or end link its rotor carries
    has a stop block), and where it does: the built joint stop against the module's own record
    (`joint_stop_measures`), and the overlap of the carrier with the joint stop at each end of the
    window `windows` gives (deg, from build.windows_deg), `step` deg inside and outside (others at
    the reference pose), posed by the device URDF (pinocchio) and measured by manifold3d on the
    meshes: inside 0, outside > 0, so first contact falls at the planned window ends. A joint
    with no stop is NOT APPLICABLE (`not_applicable`); a stop not measurable (a module STEP has no
    separate joint stop body, a mesh not usable) is `not_performed`."""
    from . import parts as P
    out = []
    for m in d['modules']:
        lab = m['label']
        carrier = [p for p in parts if p.kind in ('link', 'end_link') and p.meta.get('a') == lab
                   and p.meta.get('stop')]
        js = [p for p in parts if p.kind == 'joint_stop' and p.meta.get('joint') == lab]
        lo, hi, bound, src = windows[lab]
        row = {'joint': lab, 'window_deg': [lo, hi], 'window_is': bound, 'window_from': src}
        if not carrier:
            row['not_applicable'] = 'no stop on the device at %s: %s' % (lab, bound_why(d, lab))
            out.append(row)
            continue
        row['carrier'] = carrier[0].name
        if lo is None:
            row['not_performed'] = 'no window is stated for this stop (%s)' % src
            out.append(row)
            continue
        if not js:
            row['not_performed'] = 'the module has no separate joint stop body (a module STEP)'
            out.append(row)
            continue
        row['joint_stop'] = joint_stop_measures(js[0], P.joint_stop_of(d['module'], m))
        ia, ib = parts.index(carrier[0]), parts.index(js[0])
        if not (ms.usable[ia] and ms.usable[ib]):
            row['not_performed'] = 'a mesh is not a closed manifold'
            out.append(row)
            continue
        for nm, q in (('lower_inside', lo + step), ('lower_outside', lo - step),
                      ('upper_inside', hi - step), ('upper_outside', hi + step)):
            qd = dict(ref_deg)
            qd[lab] = q
            Pl = device.placements(qd)
            row[nm + '_mm3'] = (ms.posed(ia, Pl[carrier[0].body]) ^ ms.posed(ib, Pl[js[0].body])).volume()
        row['pass'] = bool(row['joint_stop']['ok'] and row['lower_inside_mm3'] < 1e-3 and row['upper_inside_mm3'] < 1e-3
                           and row['lower_outside_mm3'] > 1e-3 and row['upper_outside_mm3'] > 1e-3)
        out.append(row)
    return out


def bound_why(d, lab):
    """Why a joint has no stop on the device, from the dump."""
    for L in (d.get('links') or []) + ([d['end_link']] if d.get('end_link') else []):
        if L.get('a') == lab:
            if L.get('status') != 'planned':
                return '%s, which would carry its stop block, is refused by the planner' % L['name']
            if not L.get('stop_block'):
                return '%s carries no stop block (the planner plans none here)' % L['name']
            return '%s was not built' % L['name']
    return 'no link or end link leaves module %s (the dump plans none)' % lab
