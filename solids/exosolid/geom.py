"""Small B-rep helpers on build123d / OpenCascade: frames, outlines, prisms, sectors, sweeps.

Units are mm and degrees unless a name says _rad. A frame is (R, t): R a 3x3 list whose
COLUMNS are the frame's x, y, z axes in world, t its origin in world (mm), the convention of
the plan dump.
"""
import math

from build123d import Axis, Edge, Face, Location, Plane, Solid, Vector, Wire
from OCP.gp import gp_Trsf


# ---------------- vectors and frames ----------------

def v_sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def v_add(a, b, k=1.0):
    return [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]]


def v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def v_norm(a):
    return math.sqrt(v_dot(a, a))


def v_unit(a):
    n = v_norm(a)
    if n < 1e-15:
        raise ValueError('zero-length vector')
    return [x / n for x in a]


def v_scale(a, k):
    return [k * a[0], k * a[1], k * a[2]]


def rot_about(axis, ang_rad, v):
    """Rodrigues: v turned by ang about the unit axis."""
    c, s = math.cos(ang_rad), math.sin(ang_rad)
    kxv = v_cross(axis, v)
    kdv = v_dot(axis, v)
    return [v[i] * c + kxv[i] * s + axis[i] * kdv * (1.0 - c) for i in range(3)]


def angle_deg(a, b):
    """The angle between two vectors (atan2 of |a x b| and a.b: exact near 0 and 180 deg)."""
    a, b = v_unit(a), v_unit(b)
    return math.degrees(math.atan2(v_norm(v_cross(a, b)), v_dot(a, b)))


def columns(R):
    return ([R[0][0], R[1][0], R[2][0]], [R[0][1], R[1][1], R[2][1]], [R[0][2], R[1][2], R[2][2]])


def orthonormal(R):
    """The nearest right-handed frame: z kept, x made square to it, y = z x x. The dump's
    frames are orthonormal to ~1e-11; OpenCascade wants them exact."""
    x, _y, z = columns(R)
    z = v_unit(z)
    x = v_unit(v_sub(x, v_scale(z, v_dot(x, z))))
    y = v_cross(z, x)
    return [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]


def frame_point(F, p):
    """A point given in frame F (local mm) in world."""
    R, t = F
    return [t[i] + R[i][0] * p[0] + R[i][1] * p[1] + R[i][2] * p[2] for i in range(3)]


def frame_dir(F, d):
    R, _t = F
    return [R[i][0] * d[0] + R[i][1] * d[1] + R[i][2] * d[2] for i in range(3)]


def world_to_frame(F, p):
    R, t = F
    d = v_sub(p, t)
    return [R[0][i] * d[0] + R[1][i] * d[1] + R[2][i] * d[2] for i in range(3)]


def world_dir_to_frame(F, d):
    R, _t = F
    return [R[0][i] * d[0] + R[1][i] * d[1] + R[2][i] * d[2] for i in range(3)]


def trsf(R, t):
    """gp_Trsf of a rigid motion (R exact rotation, t mm)."""
    T = gp_Trsf()
    T.SetValues(R[0][0], R[0][1], R[0][2], t[0],
                R[1][0], R[1][1], R[1][2], t[1],
                R[2][0], R[2][1], R[2][2], t[2])
    return T


def place(shape, F):
    """A shape built in frame F's local coordinates, moved to world."""
    R, t = F
    return shape.moved(Location(trsf(orthonormal(R), t)))


def motion(shape, M):
    """Apply a rigid motion M = (R, t) (world to world)."""
    R, t = M
    return shape.moved(Location(trsf(R, t)))


# ---------------- planar outlines ----------------

def circle_arc(c, r, p0, pm, p1, z):
    """The arc of the circle (centre c, radius r) from p0 through pm to p1, as an exact circle
    (so it shares its surface with any cylinder of the same centre and radius)."""
    a0 = math.degrees(math.atan2(p0[1] - c[1], p0[0] - c[0]))
    am = math.degrees(math.atan2(pm[1] - c[1], pm[0] - c[0]))
    a1 = math.degrees(math.atan2(p1[1] - c[1], p1[0] - c[0]))
    ccw = ((am - a0) % 360.0) < ((a1 - a0) % 360.0)
    pl = Plane((c[0], c[1], z))
    if ccw:
        lo, hi = a0, a0 + ((a1 - a0) % 360.0)
        return Edge.make_circle(r, pl, lo, hi)
    lo, hi = a1, a1 + ((a0 - a1) % 360.0)
    return Edge.make_circle(r, pl, lo, hi).reversed()


def seg_edges(segs, z=0.0):
    """Edges of a 2D outline (dump segments {'type': 'line'|'arc', p0, p1, pm, c, r}) at z."""
    out = []
    for s in segs:
        p0 = Vector(s['p0'][0], s['p0'][1], z)
        p1 = Vector(s['p1'][0], s['p1'][1], z)
        if s['type'] == 'line':
            if (p1 - p0).length < 1e-9:
                continue
            out.append(Edge.make_line(p0, p1))
        elif s.get('c') is not None and s.get('r'):
            out.append(circle_arc(s['c'], s['r'], s['p0'], s['pm'], s['p1'], z))
        else:
            pm = Vector(s['pm'][0], s['pm'][1], z)
            out.append(Edge.make_three_point_arc(p0, pm, p1))
    return out


def outline_prism(segs, z0, z1):
    """A closed 2D outline (dump segments) extruded from z0 to z1, local coordinates."""
    w = Wire(seg_edges(segs, z0))
    if not w.is_closed:
        raise ValueError('outline does not close')
    return Solid.extrude(Face(w), (0.0, 0.0, z1 - z0))


def polygon_prism(pts, z0, z1):
    """A closed polygon [(x, y)] extruded from z0 to z1, local coordinates."""
    w = Wire.make_polygon([Vector(p[0], p[1], z0) for p in pts], close=True)
    return Solid.extrude(Face(w), (0.0, 0.0, z1 - z0))


def cylinder(r, z0, z1, x=0.0, y=0.0):
    return Solid.make_cylinder(r, z1 - z0).moved(Location((x, y, z0)))


def box(x0, x1, y0, y1, z0, z1):
    return Solid.make_box(x1 - x0, y1 - y0, z1 - z0).moved(Location((x0, y0, z0)))


def sector(a0_deg, a1_deg, r_in, r_out, z0, z1):
    """Ring sector, angles a0..a1 counter-clockwise about local z, radii r_in..r_out (exact
    circles, so the outer face shares its surface with a pad of the same radius)."""
    def p(r, a):
        return Vector(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), z0)
    pl = Plane((0.0, 0.0, z0))
    e = [Edge.make_circle(r_out, pl, a0_deg, a1_deg),
         Edge.make_line(p(r_out, a1_deg), p(r_in, a1_deg)),
         Edge.make_circle(r_in, pl, a0_deg, a1_deg).reversed(),
         Edge.make_line(p(r_in, a0_deg), p(r_out, a0_deg))]
    return Solid.extrude(Face(Wire(e)), (0.0, 0.0, z1 - z0))


def revolved_profile(pts_rz):
    """A closed (r, z) polygon revolved 360 deg about local z."""
    w = Wire.make_polygon([Vector(r, 0.0, z) for r, z in pts_rz], close=True)
    return Solid.revolve(Face(w), 360.0, Axis.Z)


# ---------------- the ribbon ----------------
#
# EXO-713: the section is the FIRST segment's n0 carried along the path, the rule of the
# scorer (tools/score_arm.transported, checker/common/ribbon.transported) and of the Fusion
# sweep (one rectangle swept from the path start, zero twist, plus a recorded roll): made
# square to each straight, turned about the tangent by the straight's roll_rad (r1 - r0),
# turned with the tangent about each arc's axis. The dump's per-segment n0 / n1 are the
# planner's own section model; where they differ from the carried frame the report says so
# (EXO-704 M1: six gen-v0 links were drawn 14 to 56 deg off by restarting on each n0).

ARC_AGREE_MM = 1e-6          # the declared c and r are used only when they fit p0, pm, p1
ARC_DEGENERATE_MM = 1e-9     # (the scorer's arc_info rule)
ZERO_SEG_MM = 1e-9           # a straight shorter than this draws nothing and turns nothing


def circumcircle(a, b, c):
    """(centre, radius) of the circle through three points, None when they are collinear."""
    ab, ac = v_sub(b, a), v_sub(c, a)
    n = v_cross(ab, ac)
    nn = v_dot(n, n)
    if nn <= ARC_DEGENERATE_MM ** 2:
        return None
    w = v_add(v_scale(v_cross(n, ab), v_dot(ac, ac)), v_cross(ac, n), v_dot(ab, ab))
    centre = v_add(a, w, 1.0 / (2.0 * nn))
    return centre, v_norm(v_sub(a, centre))


def arc_geom(seg):
    """(c, r, unit axis k, e1, e2, theta rad) of a dump arc: c + r (e1 cos f + e2 sin f), f in
    [0, theta], e2 = k x e1 the tangent at p0. The arc through p0, pm, p1; the declared c and
    r are used when they agree with it within ARC_AGREE_MM (scorer arc_info, the same arc
    bit for bit on every stored dump)."""
    p0, pm, p1 = seg['p0'], seg['pm'], seg['p1']
    declared = None
    if seg.get('c') is not None and seg.get('r'):
        c, r = list(seg['c']), float(seg['r'])
        k = v_cross(v_sub(p0, c), v_sub(pm, c))
        if v_norm(k) > 1e-12 and v_norm(v_sub(p0, c)) > 1e-12:
            e1 = v_unit(v_sub(p0, c))
            k = v_unit(k)
            e2 = v_cross(k, e1)
            vm = v_sub(pm, c)
            theta = 2.0 * math.atan2(v_dot(vm, e2), v_dot(vm, e1))
            declared = (c, r, k, e1, e2, theta)
    circ = circumcircle(p0, pm, p1)
    if declared is not None and circ is not None:
        c, r, k, e1, e2, theta = declared
        end = v_add(c, v_add(v_scale(e1, r * math.cos(theta)), v_scale(e2, r * math.sin(theta))))
        if (v_norm(v_sub(circ[0], c)) <= ARC_AGREE_MM and abs(circ[1] - r) <= ARC_AGREE_MM
                and v_norm(v_sub(end, p1)) <= ARC_AGREE_MM):
            return declared
    if circ is not None:
        c, r = circ
        e1 = v_unit(v_sub(p0, c))
        k = v_unit(v_cross(v_sub(p0, c), v_sub(pm, c)))
        e2 = v_cross(k, e1)

        def ang(p):
            v = v_sub(p, c)
            return math.atan2(v_dot(v, e2), v_dot(v, e1)) % (2.0 * math.pi)
        am, a1 = ang(pm), ang(p1)
        if a1 < am:
            k, e2 = v_scale(k, -1.0), v_scale(e2, -1.0)
            a1 = 2.0 * math.pi - a1
        return c, r, k, e1, e2, a1
    if declared is not None:
        return declared
    raise ValueError('degenerate arc: p0, pm, p1 and c fix no arc')


def seg_roll(seg):
    """The roll (rad) the section turns through along a straight: r1 - r0 of roll_rad."""
    r = seg.get('roll_rad')
    return (float(r[1]) - float(r[0])) if r else 0.0


def carried_normals(centre_line):
    """Per segment (n at its start, n at its end) of the section the ribbon is drawn with: the
    first segment's n0 carried along the path (scorer `transported`, same operations)."""
    out = []
    n = None
    for seg in centre_line:
        if n is None:
            n = list(seg['n0'])
        if seg['type'] == 'line':
            p0, p1 = seg['p0'], seg['p1']
            if v_norm(v_sub(p1, p0)) > 1e-12:
                tt = v_unit(v_sub(p1, p0))
                n = v_unit(v_sub(n, v_scale(tt, v_dot(n, tt))))
                da = seg_roll(seg)
                if da:
                    n1 = rot_about(tt, da, n)
                    out.append((n, n1))
                    n = n1
                    continue
            out.append((n, n))
        else:
            _c, _r, k, _e1, e2, theta = arc_geom(seg)
            n0 = v_unit(v_sub(n, v_scale(e2, v_dot(n, e2))))
            n1 = rot_about(k, theta, n0)
            out.append((n0, n1))
            n = n1
    return out


def seg_point_frame(seg, f, n_start):
    """(point, unit tangent, carried unit normal) at fraction f of a segment whose carried
    normal at its start is n_start."""
    if seg['type'] == 'line':
        p0, p1 = seg['p0'], seg['p1']
        d = v_unit(v_sub(p1, p0))
        n = v_unit(v_sub(n_start, v_scale(d, v_dot(n_start, d))))
        da = seg_roll(seg)
        if da:
            n = rot_about(d, da * f, n)
        return v_add(p0, v_sub(p1, p0), f), d, n
    c, r, k, e1, e2, theta = arc_geom(seg)
    a = theta * f
    p = v_add(c, v_add(v_scale(e1, r * math.cos(a)), v_scale(e2, r * math.sin(a))))
    d = v_unit(v_add(v_scale(e1, -math.sin(a)), v_scale(e2, math.cos(a))))
    n0 = v_unit(v_sub(n_start, v_scale(e2, v_dot(n_start, e2))))
    return p, d, rot_about(k, a, n0)


def seg_length(seg):
    if seg['type'] == 'line':
        return v_norm(v_sub(seg['p1'], seg['p0']))
    _c, r, _k, _e1, _e2, theta = arc_geom(seg)
    return r * theta


def section_face(p, d, n, half_w, half_t):
    """The ribbon section at p: width along d x n, thickness along n (world)."""
    wd = v_unit(v_cross(d, n))
    n = v_unit(n)
    pts = [v_add(v_add(p, wd, sw * half_w), n, st * half_t)
           for sw, st in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return Face(Wire.make_polygon([Vector(*q) for q in pts], close=True))


def section_wire(p, d, n, half_w, half_t):
    wd = v_unit(v_cross(d, n))
    n = v_unit(n)
    pts = [v_add(v_add(p, wd, sw * half_w), n, st * half_t)
           for sw, st in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return Wire.make_polygon([Vector(*q) for q in pts], close=True)


def arc_axis(seg):
    """(unit axis k, sweep angle rad) of a dump arc, oriented p0 -> pm -> p1."""
    a = v_sub(seg['p0'], seg['c'])
    m = v_sub(seg['pm'], seg['c'])
    k = v_unit(v_cross(a, m))
    half = math.atan2(v_dot(v_cross(a, m), k), v_dot(a, m))
    return k, 2.0 * half


def line_angle_deg(a, b):
    """The angle between two LINES (a and -a are one line): 0 .. 90 deg. A W x T section
    turned by 180 deg is the same solid, so section frames compare as lines."""
    x = angle_deg(a, b)
    return min(x, 180.0 - x)


def ribbon_segment(seg, half_w, half_t, n_start, twist_step_deg=2.0):
    """One centre-line segment swept with the CARRIED section frame (`carried_normals`),
    n_start the carried normal at the segment's start.

    line, no roll: the section at p0 (n_start made square to the line) extruded to p1;
    line with roll_rad (r0, r1): the section turned about the tangent linearly by (r1 - r0),
      lofted through sections every `twist_step_deg` (a helicoid to ~1e-3 mm);
    arc: the section at p0 revolved about the arc axis through c, so n turns with the
      tangent about that axis.
    Returns (solid or None for a zero-length straight, info). `info` holds the carried
    normals and, read from the dump's vectors (not measured), how far the dump's stored n0 and
    n1 are from them (`dump_n0_off_carried_deg`, `dump_n1_off_carried_deg`, as lines)."""
    p0, p1 = seg['p0'], seg['p1']
    info = {'type': seg['type']}
    if seg['type'] == 'line':
        if v_norm(v_sub(p1, p0)) <= ZERO_SEG_MM:
            info['zero_length'] = True
            info['n_start'] = info['n_end'] = list(n_start)
            info['dump_n0_off_carried_deg'] = line_angle_deg(seg['n0'], n_start)
            info['dump_n1_off_carried_deg'] = line_angle_deg(seg['n1'], n_start)
            return None, info
        _p, d, n0 = seg_point_frame(seg, 0.0, n_start)
        _p, _d, n1 = seg_point_frame(seg, 1.0, n_start)
        info.update(n_start=n0, n_end=n1, dump_n0_off_carried_deg=line_angle_deg(seg['n0'], n0),
                    dump_n1_off_carried_deg=line_angle_deg(seg['n1'], n1))
        dr = seg_roll(seg)
        if abs(dr) < 1e-12:
            return Solid.extrude(section_face(p0, d, n0, half_w, half_t), v_sub(p1, p0)), info
        n_sec = max(2, int(math.ceil(abs(math.degrees(dr)) / twist_step_deg)) + 1)
        wires = []
        for i in range(n_sec):
            f = i / (n_sec - 1.0)
            p, dd, nf = seg_point_frame(seg, f, n_start)
            wires.append(section_wire(p, dd, nf, half_w, half_t))
        info['twist_sections'] = n_sec
        return Solid.make_loft(wires, ruled=False), info
    c, r, k, _e1, e2, theta = arc_geom(seg)
    _p, d0, n0 = seg_point_frame(seg, 0.0, n_start)
    _p, _d, n1 = seg_point_frame(seg, 1.0, n_start)
    info.update(n_start=n0, n_end=n1, dump_n0_off_carried_deg=line_angle_deg(seg['n0'], n0),
                dump_n1_off_carried_deg=line_angle_deg(seg['n1'], n1))
    face = section_face(p0, d0, n0, half_w, half_t)
    sol = Solid.revolve(face, math.degrees(theta), Axis(tuple(c), tuple(k)))
    return sol, info


# ---------------- solids ----------------

def solids_of(shape):
    return list(shape.solids())


def fuse_all(shapes):
    """One boolean union of many shapes, then same-domain faces merged."""
    shapes = [s for s in shapes if s is not None]
    if len(shapes) == 1:
        return shapes[0]
    out = shapes[0].fuse(*shapes[1:])
    return out.clean()


def cut_all(shape, tools):
    tools = [t for t in tools if t is not None]
    if not tools:
        return shape
    return shape.cut(*tools).clean()


def single_solid(shape):
    """The shape as one Solid if it is one, else the shape (the caller reports the count)."""
    sl = solids_of(shape)
    return sl[0] if len(sl) == 1 else shape
