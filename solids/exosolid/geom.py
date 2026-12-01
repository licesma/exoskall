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


def ribbon_segment(seg, half_w, half_t, twist_step_deg=2.0):
    """One centre-line segment of the dump swept with the PLAN's section frame.

    line, no roll: the section at p0 (normal n0) extruded along p1 - p0;
    line with roll_rad (r0, r1): the section turned about the tangent linearly from n0 by
      (r1 - r0), lofted through sections every `twist_step_deg` (a helicoid to ~1e-3 mm);
    arc: the section at p0 revolved about the arc axis through c, so n turns with the
      tangent about that axis, the dump's stated convention.
    Returns (solid, checks) with checks the end-frame agreement with the dump's n1 (deg)."""
    p0, p1 = seg['p0'], seg['p1']
    checks = {}
    if seg['type'] == 'line':
        d = v_unit(v_sub(p1, p0))
        checks['n0_square_deg'] = abs(90.0 - angle_deg(d, seg['n0']))
        roll = seg.get('roll_rad') or [0.0, 0.0]
        dr = (roll[1] - roll[0]) if roll else 0.0
        if abs(dr) < 1e-12:
            checks['n1_vs_plan_deg'] = angle_deg(seg['n0'], seg['n1'])
            return Solid.extrude(section_face(p0, d, seg['n0'], half_w, half_t), v_sub(p1, p0)), checks
        n_sec = max(2, int(math.ceil(abs(math.degrees(dr)) / twist_step_deg)) + 1)
        wires = []
        for i in range(n_sec):
            f = i / (n_sec - 1.0)
            p = v_add(p0, v_sub(p1, p0), f)
            wires.append(section_wire(p, d, rot_about(d, dr * f, seg['n0']), half_w, half_t))
        checks['n1_vs_plan_deg'] = angle_deg(rot_about(d, dr, seg['n0']), seg['n1'])
        checks['twist_sections'] = n_sec
        return Solid.make_loft(wires, ruled=False), checks
    k, ang = arc_axis(seg)
    d0 = v_unit(v_cross(k, v_sub(p0, seg['c'])))
    checks['n0_square_deg'] = abs(90.0 - angle_deg(d0, seg['n0']))
    checks['n1_vs_plan_deg'] = angle_deg(rot_about(k, ang, seg['n0']), seg['n1'])
    checks['p1_vs_plan_mm'] = v_norm(v_sub(v_add(seg['c'], rot_about(k, ang, v_sub(p0, seg['c']))), p1))
    face = section_face(p0, d0, seg['n0'], half_w, half_t)
    sol = Solid.revolve(face, math.degrees(ang), Axis(tuple(seg['c']), tuple(k)))
    return sol, checks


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
