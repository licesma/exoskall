"""EXO-481 / EXO-526: the GENERAL PAIR SOLVER of the current planner. Pure Python, no Fusion.

TWO SOLVERS, ONE SWITCH. `sweepgen.sweep_route` keeps its own SQUARE solver for every pair whose
stator axis lies within AXIS_SQUARE_MAX (0.01 rad = 0.573 deg) of the rotor pad plane - the
plate drawn on that snapped axis, with its tongue, level-change orders and angled landing - and
hands every other pair to this module (axes 0.573 deg or more off square, parallel included).
Merging the two is a recorded follow-up (EXO-526), not done. G1 and Luna use neither: they run
on the frozen legacy copy in `legacy_g1luna` (EXO-526, deprecated).

ATTACHMENT FRAMES (the joint module fixes them; the joint-axis angle only enters through them)
  rotor end   the link leaves the rotor pad of joint N IN THE PAD PLANE, flush with both pad
              faces: centre line at z_A = PAD_T / 2, section depth along z_A.
  stator end, one of two (Esteban, 2026-11-30: both allowed, the solver picks by rule):
    FACE      it enters the landing plate under the stator of joint N+1 ALONG THE PLATE
              NORMAL and dies BURY inside it; its footprint lies on a tongue outside the
              actuator opening by LAND_WEB.
    EDGE      it enters the plate disk FROM ITS RIM IN THE PLATE'S OWN PLANE, flush, and runs
              to the plate centre, from module -Y (the connectors and the inserts stay plate).
  The plate is drawn on the TRUE stator axis (EXO-526: no snap), so it mates the stator and the
  opening and the inserts sit exactly where its web and rings are measured, on both faces.

CONSTRUCTION. The pad plane and the plate plane meet along the common line w ~ z_A x z_B.
  plan  in the pad plane, at most one plan turn onto the side plane (or, face entry only, the
        tongue takes the lateral offset);
  side  in the side plane (u, z_A): at most one level change S (two opposite bends), ONE bend
        about w, and the straight into the plate;
  roll  EDGE entry only (EXO-526): when u points at the plate (the 'toward' candidates) rather
        than square to the common line, the plate's tilt splits into a pitch (the bend) and a
        ROLL about the tangent, taken by a TWIST ZONE: a straight on which the section turns
        linearly, at most the section's twist rate (1 % fibre strain), at least TWIST_MIN_L
        long, just outside the flush strip the plate carries. Every other candidate has twist 0.
Square pair: face 0 / edge 90. Parallel: face 90 / edge 0 (a flat plate or one step).
Near parallel with a roll (Fable's probes): a flat plate with a twist.
FLAT_TOL (0.05 mm): a level step, or what is left of a tilt inside the plate, that moves the
strip less than this is absorbed: the link is drawn flat (EXO-526).

SOLVE. Closed form where it can be, a 1-D search where it cannot. Face entry: the bend vertex
interval from two linear relations (landing along the tongue >= y_min, straight into the plate
>= b_min), its shorter-spine end taken. Edge entry: the vertex where the pad-level line meets
the plate's mid line. When that does not land, the level change delta is SCANNED at DELTA_STEP
to DELTA_MAX both ways and its first crossing BISECTED to DELTA_TOL; a station that leaves the
ribbon too close to module A is pushed out PUSH_STEP at a time (as `sweepgen._flat_station`);
the plan turn's limit and the landing disk radius are bisected.

RULE. Candidates (attachment, plate-normal sense, tongue side or travel sense, departure sense,
departure mode) are proposed, the shortest feasible link is found by full checks in order of
spine (centre line + tongue reach), then EVERY complete route within SPINE_SLACK of it is
checked and ranked on its own numbers: the FEWEST ARCS (plan turn, level change and the
bend), then the SHORTEST SPINE, then the largest actual bend, the net bend, the roll and the
candidate order (EXO-578; no arc may exceed BEND_MAX_DEG, 135 deg). A spine over DETOUR_FACTOR x the
pad-to-plate distance + DETOUR_ADD is refused as a detour. With module B already placed
(`spin_free` False) only candidates its spin allows are proposed.

REFUSED, BY NAME (never drawn): every candidate failing; a rotor pad fouling module B (the
EXO-181 chord is square-solver only); a section not PAD_T deep or a pad whose link stop misses
the joint stop (EXO-526); link material ON a screw or its head; a bend over BEND_MAX_DEG; a link
ending behind axis A or coming back over its own pad. Not in this family (recorded follow-ups):
two bends in different planes, a finite keep-out under module A (the r 28 cylinder under it is
endless), the angled landing and the lateral / split level change. The straight screwdriver
path over each screw is REPORTED only (Esteban: an L-shaped hex key).

Module B's spin is the EXO-150 encoder rule in this frame: face entry +Y along the tongue,
edge entry +Y away from the link; both in the side plane, so EXO-186's quarter-turn snap is 0.
"""
import bisect
import math

import armgen as g
import sweepgen as s


# ---------------- defaults (stated, not measured) ----------------
PARALLEL_EPS = 1e-9             # |z_A x z_B| below this IS parallel: the bend line is free and
                                # u points at the plate. EXO-526: no other snap - the plate is
                                # drawn on the TRUE stator axis, so it mates the stator exactly
FLAT_TOL = 0.05                 # mm; EXO-526: a deviation from flush under this is flush - a
                                # level step, or a residual tilt or roll of the plate measured
                                # as the most it moves the strip inside the plate (defaults)
TWIST_MIN_L = 5.0               # mm; the shortest twist zone drawn (EXO-526)
STOP_OVERLAP_MIN = 1.0          # mm; the link stop must reach this far radially into the
                                # module's joint stop annulus (EXO-526: or the pair is refused)
HEAD_R = g.ROTOR_CBORE_R        # mm; a screw head's envelope (the O6.2 counterbore, M3 O5.5)
HEAD_H = 3.0                    # mm; ISO 4762 M3 head height above its seat
ROUTE_REACH_MAX = 1000.0        # mm; no bend vertex further out along u than this
DELTA_STEP = 0.25               # mm; a level change is scanned at this step ...
DELTA_MAX = 300.0               # ... up to this ...
DELTA_TOL = 1e-4                # ... and the first crossing bisected to this
PUSH_STEP = 0.1                 # mm; as sweepgen._flat_station pushes the level change out
PUSH_MAX = 600                  # pushes before refusing (60 mm)
RETREAT_STEPS = (1.0, 2.0, 5.0, 10.0, 20.0, 40.0, 80.0, 160.0)  # mm into the face vertex interval
RETREAT_ON = ('module B', 'collar')  # EXO-526: the failures a step into the interval can cure
WIDTH_STEP = 2.0                # mm between samples across the section for the module B check
Z0 = g.PAD_T / 2.0              # the link's centre plane in the pad
Z_MID = g.STATOR_UNDERSIDE_Z - g.PAD_T / 2.0     # -28.5: the plate mid-plane
ZETA_FREE = g.STATOR_UNDERSIDE_Z - g.PAD_T       # -32.5: the plate's free face (screw heads)
KEEP_B_TOP = max(g.PAD_T, g.ROTOR_PAD_T)         # module B's keep-out runs up through the NEXT
                                                 # link's rotor pad on B's rotor face
# Module B's keep-out, a solid of revolution about z_B: MODULE_PROFILE's stator shell and rotor
# face (its XL330 band is the actuator box, checked by `actuator_check`) plus the next link's
# rotor join on B's rotor (r ROTOR_PAD_R over the stop block and the pad).
KEEP_B = (g.MODULE_PROFILE[1], g.MODULE_PROFILE[2], (-g.STOP_H, KEEP_B_TOP, g.ROTOR_PAD_R))
EDGE_TONGUE = 10.0              # mm; how far past RIM_MARGIN the edge entry's plate outline
                                # carries the strip before the swept link takes over
DRIVER_R = 3.5                  # mm; the straight screwdriver path over each screw, REPORT
DRIVER_L = 30.0                 # mm; ONLY (Esteban, 2026-11-30: an L-shaped hex key is used)
TWIST_STRAIN_MAX = 0.01         # a twisted section's outer fibre may lengthen 1 % at most
SPIN_TOL = 1e-5                 # deg; a route sized for a placed module must need no spin
SPINE_SLACK = 100.0             # mm; the rule prefers the smaller bend only among links whose
                                # spine is within this of the shortest feasible link's (without
                                # it, a smaller bend could cost an 11x detour, EXO-481 sweep)
DETOUR_FACTOR, DETOUR_ADD = 3.0, 150.0   # a spine longer than 3 x the pad-to-plate distance
                                # + 150 mm is refused as a detour, not drawn (defaults)

ATTACH = ('face', 'edge')
SIGMAS = (1, -1)                # the plate normal's sense (face: which face it enters)
KAPPAS = (1, -1)                # the tongue side (face) or the travel sense (edge)
USIGNS = (1, -1)                # the departure sense along the side plane's line
BEND_MAX_DEG = 135.0            # EXO-578 (Fable EXO-583, a 177 deg hairpin was taken): no
                                # arc of a link - the bend, a plan turn or a level change arc -
                                # may turn more than this (a stated default, not a measurement)


class Section(object):
    """The link's cross-section: a SETTING (Esteban, 2026-11-30), flat W x T by default.

    Everything the solver asks of the section goes through here: its half extents along its
    width and depth axes, its support (extent toward a bend centre), the bend radius that
    leaves WALL_R_MIN on the inside, the twist bound and the perimeter the clearance checks
    walk. A different section (a box along the span, say) is a different subclass; nothing
    in the route needs rewriting. At the two attachments the section must still be the flat
    W x PAD_T ribbon the pads are flush with."""

    kind = 'flat'

    def __init__(self, width, depth):
        self.width, self.depth = float(width), float(depth)
        self.half_w, self.half_t = width / 2.0, depth / 2.0

    def support(self, a_w, a_t):
        """Extent from the centre line along a unit direction with components (a_w, a_t) on
        the section's width and depth axes."""
        return self.half_w * abs(a_w) + self.half_t * abs(a_t)

    def bend_r(self, a_w, a_t):
        """The smallest centre-line radius of a bend whose centre lies along (a_w, a_t):
        the section's support toward it plus WALL_R_MIN, never under BEND_R."""
        return max(s.BEND_R, self.support(a_w, a_t) + s.WALL_R_MIN)

    def twist_rate_max(self):
        """rad/mm: a twist lengthens the fibre at the section's half diagonal rho by
        sqrt(1 + (rho tau)^2) - 1; bounded by TWIST_STRAIN_MAX. The solver never twists
        (rate 0), so this is the bound the checks hold it to."""
        rho = math.hypot(self.half_w, self.half_t)
        return math.sqrt((1.0 + TWIST_STRAIN_MAX) ** 2 - 1.0) / rho

    def perimeter(self, step):
        """(k_t, k_w) in [-1, 1] round the section's boundary, at most `step` mm apart."""
        nw = max(2, int(math.ceil(2.0 * self.half_w / step)) + 1)
        nt = max(2, int(math.ceil(2.0 * self.half_t / step)) + 1)
        return ([(-1.0, -1.0 + 2.0 * k / (nw - 1.0)) for k in range(nw)]
                + [(1.0, -1.0 + 2.0 * k / (nw - 1.0)) for k in range(nw)]
                + [(-1.0 + 2.0 * k / (nt - 1.0), -1.0) for k in range(1, nt - 1)]
                + [(-1.0 + 2.0 * k / (nt - 1.0), 1.0) for k in range(1, nt - 1)])


def _v(a, k):
    return [x * k for x in a]


def _add(*vs):
    return [sum(v[i] for v in vs) for i in range(3)]


def _swz_a(u, w, p):
    """(s, w, z) of the side plane -> pad frame A."""
    return [u[i] * p[0] + w[i] * p[1] + (p[2] if i == 2 else 0.0) for i in range(3)]


def plate_axis(R_ab):
    """The plate normal the route is built on: the TRUE z_B (EXO-526: no snap), except that
    within PARALLEL_EPS of parallel it is taken as exactly +/- z_A. Returns (z_plate,
    parallel, residual_rad, axis_angle_deg)."""
    zb = [R_ab[i][2] for i in range(3)]
    ip = math.hypot(zb[0], zb[1])
    ang = math.degrees(math.acos(max(-1.0, min(1.0, zb[2]))))
    if ip <= PARALLEL_EPS:
        return [0.0, 0.0, 1.0 if zb[2] > 0 else -1.0], True, math.asin(min(1.0, ip)), ang
    return list(zb), False, 0.0, ang


def side_frame(t_ab, zp, parallel, sigma, usign=1, mode='common'):
    """u, w, e and the plate trace p for the plate normal sense `sigma` (t1 = sigma * zp) and
    the departure sense `usign`. `mode` 'common': u square to the plates' common line z_A x z_B
    (the twist-free bend axis; for parallel axes, at the plate). 'toward': u at the plate
    centre in plan (EXO-526, edge entry only: a bend plus a roll reaches the plate from there).
    e is the signed bend from u to t1 in the side plane, anywhere in (-180, 180) deg; it means
    something only for face entry in 'common' mode."""
    t1 = _v(zp, sigma)
    C = _add(t_ab, _v(zp, Z_MID))
    if parallel or mode == 'toward':
        h = math.hypot(C[0], C[1])
        if h < 1e-6:
            u, why = [1.0, 0.0, 0.0], ('DEFAULT +x_A: the plate centre stands on axis A, so no '
                                       'in-plane direction is preferred')
        else:
            u, why = [C[0] / h, C[1] / h, 0.0], ('%s: u points at the plate centre in plan'
                                                 % ('parallel axes leave the bend line free'
                                                    if parallel else 'bend plus roll'))
    else:
        h = math.hypot(zp[0], zp[1])
        u, why = [zp[0] / h, zp[1] / h, 0.0], ('square to the plates\' common line, z_A x z_B '
                                               '(the only twist-free bend axis)')
    u = _v(u, usign)
    if usign < 0:
        why += ', departing the other way'
    w = [-u[1], u[0], 0.0]
    e = math.atan2(t1[2], g.dot(t1, u))
    p = [-math.sin(e) * u[0], -math.sin(e) * u[1], math.cos(e)]
    return t1, u, w, e, p, why


def _bound(k, rhs, lo, hi, what, why):
    """Apply k * a >= rhs to the interval [lo, hi]."""
    if abs(k) < 1e-12:
        if rhs > 1e-9:
            why.append(what + ' (independent of the station, short by %.3f mm)' % rhs)
            return lo, -1e18
        return lo, hi
    if k > 0:
        if rhs / k > lo:
            lo = rhs / k
            why.append(what)
    elif rhs / k < hi:
        hi = rhs / k
        why.append(what)
    return lo, hi


def station(e, C_s, C_z, kappa, y_min, b_min, z_lev, a_lo):
    """FACE entry in closed form: the bend vertex interval [lo, hi] on the line z = z_lev.
    Returns (lo, hi, binding); lo > hi means no vertex lands."""
    se, ce = math.sin(e), math.cos(e)
    why = []
    lo, hi = a_lo, ROUTE_REACH_MAX
    lo, hi = _bound(-kappa * se, y_min - kappa * (C_s * se + (z_lev - C_z) * ce), lo, hi,
                    'the landing along the tongue', why)
    lo, hi = _bound(-ce, b_min - C_s * ce - (C_z - z_lev) * se, lo, hi,
                    'the straight into the plate', why)
    return lo, hi, why


def leg_b(e, C_s, C_z, z_lev, a):
    return (C_s - a) * math.cos(e) + (C_z - z_lev) * math.sin(e)


# ---------------- frame-true clearances ----------------

def solid_dist(q, bands):
    """SIGNED distance (mm) from a point in a module's own frame to its solid of revolution:
    the distance outside it, minus the depth inside it (EXO-526: it used to be a norm, >= 0,
    so a check asking for >= 0 could never fail)."""
    rho = math.hypot(q[0], q[1])
    best = None
    for z0, z1, rr in bands:
        dz = z0 - q[2] if q[2] < z0 else (q[2] - z1 if q[2] > z1 else 0.0)
        if dz == 0.0 and rho <= rr:
            v = -min(rr - rho, q[2] - z0, z1 - q[2])
        else:
            v = math.hypot(dz, max(rho - rr, 0.0))
        if best is None or v < best:
            best = v
    return best


def rolled_frame(sg, p, roll=(0.0, 0.0)):
    """The section frame (tangent d, depth axis n, width axis wd) at a point of a segment:
    sweepgen's `_seg_frame` (the transported frame of these routes) turned about the tangent
    by the segment's roll, linear along a straight (EXO-526)."""
    d, n = s._seg_frame(sg, p)
    r0, r1 = roll
    if r0 == 0.0 and r1 == 0.0:
        return d, n, g.cross(d, n)
    f = 0.0
    if sg[0] == 'line':
        L2 = sum((sg[2][k] - sg[1][k]) ** 2 for k in range(3))
        if L2 > 0.0:
            f = sum((p[k] - sg[1][k]) * (sg[2][k] - sg[1][k]) for k in range(3)) / L2
    a = r0 + (r1 - r0) * min(1.0, max(0.0, f))
    wd = g.cross(d, n)
    c, sn = math.cos(a), math.sin(a)
    n2 = [c * n[k] + sn * wd[k] for k in range(3)]
    return d, n2, g.cross(d, n2)


def section_points(segs, sec, step=0.5, wstep=WIDTH_STEP, grow_fn=None, skip_fn=None,
                   rolls=None):
    """The section PERIMETER walked along the centre line, as (grown, (s, w, z)), in the
    rolled frame of `rolled_frame`. `grow_fn(p)` > 0 grows the section there; `skip_fn(q)`
    drops a point (the part of an edge-entry link that is the plate)."""
    out = []
    ring = sec.perimeter(wstep)
    for i, sg in enumerate(segs):
        rr = rolls[i] if rolls else (0.0, 0.0)
        for p in s._sample(sg, step):
            d, n, wd = rolled_frame(sg, p, rr)
            gr = grow_fn(p) if grow_fn else 0.0
            h_t, h_w = sec.half_t + gr, sec.half_w + gr
            for kt, kw in ring:
                q = tuple(p[i2] + n[i2] * h_t * kt + wd[i2] * h_w * kw for i2 in range(3))
                if skip_fn is None or not skip_fn(q):
                    out.append((gr > 0.0, q))
    return out


def module_b_gap(num, pts):
    """Smallest distance from (s, w, z) points to module B's keep-out KEEP_B (true frame B)."""
    best, at = None, None
    for p in pts:
        d = solid_dist(s._to_b(num, _swz_a(num['u'], num['w'], p)), KEEP_B)
        if best is None or d < best:
            best, at = d, p
    return best, at


def rotor_join_gap(num, pad_r, n_theta=360, dz=0.5, dr=2.0):
    """Smallest distance between the link's rotor join - the r `pad_r` disk over z -STOP_H ..
    max(PAD_T, ROTOR_PAD_T) - and module B's own body (MODULE_PROFILE, true frame B). Rim and
    both faces are walked; frame-true, so any axis angle."""
    z_lo, z_hi = -g.STOP_H, max(g.PAD_T, g.ROTOR_PAD_T)
    nz = max(2, int(math.ceil((z_hi - z_lo) / dz)) + 1)
    best, at = None, None
    for i in range(n_theta):
        a = 2.0 * math.pi * i / n_theta
        c, sn = math.cos(a), math.sin(a)
        pts = [(pad_r * c, pad_r * sn, z_lo + (z_hi - z_lo) * k / (nz - 1.0)) for k in range(nz)]
        r = 0.0
        while r < pad_r:
            pts += [(r * c, r * sn, z_lo), (r * c, r * sn, z_hi)]
            r += dr
        for pa in pts:
            d = solid_dist(s._to_b(num, pa), g.MODULE_PROFILE)
            if best is None or d < best:
                best, at = d, pa
    return best, at


def _poly(flange, step=1.0):
    out = []
    for sg in flange:
        out += g._seg_points(sg, step)
    return out


def plate_points(num, R_t, flange, step=1.0, grid=2.0):
    """The landing plate as points in A: its outline on both faces plus its interior on a
    `grid` lattice, so a module axis passing THROUGH the plate is seen too."""
    t = num['t_ab']
    poly = _poly(flange, step)
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    flat = list(poly)
    # `sweepgen._inside_poly`'s even-odd rule, one row at a time: the edges' crossings of the
    # row are found once and a lattice point is inside when an odd number lie beyond it
    rows, y, y_hi = [], min(ys), max(ys)
    while y <= y_hi:
        cr = []
        for i in range(len(poly)):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
            if (y0 > y) != (y1 > y):
                cr.append(x0 + (y - y0) * (x1 - x0) / (y1 - y0))
        cr.sort()
        rows.append((y, cr))
        y += grid
    x, x_hi = min(xs), max(xs)
    while x <= x_hi:
        for y, cr in rows:
            if (len(cr) - bisect.bisect_right(cr, x)) % 2 == 1:
                flat.append((x, y))
        x += grid
    return [[t[i] + R_t[i][0] * x + R_t[i][1] * y + R_t[i][2] * z for i in range(3)]
            for (x, y) in flat for z in (ZETA_FREE, g.STATOR_UNDERSIDE_Z)]


def plate_vs_a(num, R_t, flange, pad_r):
    """The landing plate against module A: below CLEAR_Z the r CLEAR_R cylinder (module A and
    the previous link's plate, sweepgen's own bar, `_plate_radial_clearance`). Above it the
    plate may meet the rotor pad: both are this link's own body. Returns (worst margin,
    point A, what); margin < 0 is a refusal. Also returns the plate points for
    `rotor_driver_access`."""
    worst = None
    pts = plate_points(num, R_t, flange)
    for pa in pts:
        if s.CLEAR_Z_BOTTOM < pa[2] < s.CLEAR_Z:
            m = math.hypot(pa[0], pa[1]) - (s.CLEAR_R + g.MIN_CLEARANCE)
            if worst is None or m < worst[0]:
                worst = (m, pa, 'module A below z %.1f' % s.CLEAR_Z)
    return (worst if worst is not None else (None, None, None)), pts


def _plate_frame_pt(num, R_t, p_swz):
    pa = _swz_a(num['u'], num['w'], p_swz)
    d = [pa[i] - num['t_ab'][i] for i in range(3)]
    return tuple(g.dot(d, [R_t[i][k] for i in range(3)]) for k in range(3))


def in_plate_fn(num, R_t, flange, eps=FLAT_TOL + 1e-6):
    """Predicate: is an (s, w, z) point inside the landing plate's slab and outline?"""
    poly = _poly(flange)
    r_max = max(math.hypot(x, y) for x, y in poly) + 1e-6
    xs, ys = [x for x, _y in poly], [y for _x, y in poly]
    box = (min(xs), max(xs), min(ys), max(ys))

    def inside(p):
        x, y, z = _plate_frame_pt(num, R_t, p)
        return (ZETA_FREE - eps <= z <= g.STATOR_UNDERSIDE_Z + eps
                and box[0] <= x <= box[1] and box[2] <= y <= box[3]
                and math.hypot(x, y) <= r_max and s._inside_poly((x, y), poly))
    return inside


def ribbon_vs_own_plate(num, R_t, flange, segs, sec, rolls=None):
    """Does the link run through its OWN landing plate anywhere but where it joins it? Only
    the LAST segment may be inside the plate (a face entry's straight along the normal, an
    edge entry's flush run in the plate's plane); every other segment is checked, for both
    attachments (EXO-526: the edge entry used to skip every hit). Returns (depth, point) or
    (None, None)."""
    poly = _poly(flange)
    worst = None
    for _g, p in section_points(segs[:-1], sec, step=1.0, wstep=4.0,
                                rolls=rolls[:-1] if rolls else None):
        x, y, z = _plate_frame_pt(num, R_t, p)
        # strictly inside (0.01 mm from the outline): where the link meets the outline is the
        # intended junction, not a crossing (EXO-526: rounding flipped it at 0.01 rad)
        if (ZETA_FREE + 1e-6 < z < g.STATOR_UNDERSIDE_Z - 1e-6 and s._inside_poly((x, y), poly)
                and g.outline_point_dist((x, y), flange) > 0.01):
            dep = min(z - ZETA_FREE, g.STATOR_UNDERSIDE_Z - z)
            if worst is None or dep > worst[0]:
                worst = (dep, p)
    return worst if worst is not None else (None, None)


def screw_axes(num, pad_r=None):
    """Every screw the link's two ends carry, as (what, angle, point on the axis in A, unit
    axis pointing OUT of the seat (the way the head and the key come), seat height along it):
    the rotor pad's M3s (heads on the pad's outer face) and the stator inserts' M3s (heads on
    the plate's free face, along the TRUE stator axis)."""
    out = []
    for a in g.ROTOR_HOLE_ANGLES:
        x = g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a))
        y = g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a))
        out.append(('rotor pad', a, [x, y, 0.0], [0.0, 0.0, 1.0], g.ROTOR_PAD_T))
    t, xb, yb, zb = num['t_ab'], num['x_b'], num['y_b'], num['z_b']
    for a in g.INSERT_ANGLES:
        bx = g.INSERT_RADIUS * math.cos(math.radians(a))
        by = g.INSERT_RADIUS * math.sin(math.radians(a))
        pa = [t[i] + xb[i] * bx + yb[i] * by for i in range(3)]
        out.append(('stator insert', a, pa, [-v for v in zb], -ZETA_FREE))
    return out


def screw_clash(num, pts_a, radius, height, base=0.0, plate_a=()):
    """The deepest intrusion of points (frame A) into a cylinder of `radius` about each screw
    axis, from `base` above its seat face out to `height` above it. Returns (depth, what,
    angle) or (None, None, None). Points are first culled to the band a screw can be in.
    `plate_a`, the link's own landing plate, is tested against the rotor pad screws only: it
    IS the stator insert screws' seat (their holes are cut through it in the true frame B), and
    a plate drawn square to a snapped axis stands up to 0.01 rad off that seat."""
    worst = (None, None, None)
    s.add_work(s.WORK_SCREW * len(pts_a), 'screw', len(pts_a))
    axes = screw_axes(num)
    t, xb, yb, zb = num['t_ab'], num['x_b'], num['y_b'], num['z_b']
    rot_lo, rot_hi = g.ROTOR_PAD_T + base, g.ROTOR_PAD_T + height
    r_lo, r_hi = g.ROTOR_HOLE_RADIUS - radius, g.ROTOR_HOLE_RADIUS + radius
    i_lo, i_hi = g.INSERT_RADIUS - radius, g.INSERT_RADIUS + radius
    near_rot, near_ins = [], []
    for q in plate_a:
        if rot_lo < q[2] <= rot_hi and r_lo <= math.hypot(q[0], q[1]) <= r_hi:
            near_rot.append(q)
    for q in pts_a:
        if rot_lo < q[2] <= rot_hi and r_lo <= math.hypot(q[0], q[1]) <= r_hi:
            near_rot.append(q)
        d = (q[0] - t[0], q[1] - t[1], q[2] - t[2])
        bx = d[0] * xb[0] + d[1] * xb[1] + d[2] * xb[2]
        by = d[0] * yb[0] + d[1] * yb[1] + d[2] * yb[2]
        bz = d[0] * zb[0] + d[1] * zb[1] + d[2] * zb[2]
        if ZETA_FREE - height <= bz < ZETA_FREE - base and i_lo <= math.hypot(bx, by) <= i_hi:
            near_ins.append(q)
    for what, ang, p0, ax, seat in axes:
        for q in (near_rot if what == 'rotor pad' else near_ins):
            d = [q[i] - p0[i] for i in range(3)]
            along = g.dot(d, ax) - seat
            if not (base < along <= height):
                continue
            perp = math.sqrt(max(0.0, g.dot(d, d) - g.dot(d, ax) ** 2))
            if perp < radius and (worst[0] is None or radius - perp > worst[0]):
                worst = (radius - perp, what, ang)
    return worst


def head_clash(num, pts_a, plate_a=()):
    """EXO-526: link material ON a screw or its head - inside HEAD_R of its axis, from
    FLAT_TOL above its seat face (a level step under it is flat) to the head's top plus
    MIN_CLEARANCE. A refusal (YAM link_Y12's plate
    stood on two rotor pad screws). `plate_a` as in `screw_clash`."""
    return screw_clash(num, pts_a, HEAD_R, HEAD_H + g.MIN_CLEARANCE, FLAT_TOL + 1e-6, plate_a)


def head_volume_clash(route):
    """EXO-578 (Codex EXO-575: both sampled checks read the plate's faces and missed the
    material between): link material ON a screw head as a VOLUME test - every convex piece
    of the ribbon (`rangegate`'s pieces, the swept section) and every wedge of the landing
    plate, by GJK, against each head's cylinder (r HEAD_R, from FLAT_TOL over its seat to
    HEAD_H + MIN_CLEARANCE over it). The rotor pad's four M3s are tested against the ribbon
    and the plate; the three insert heads under the plate's free face against the ribbon only
    (the plate IS their seat). Returns (what, angle, piece) of the first clash, or None."""
    import rangegate as RG
    F = ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], (0.0, 0.0, 0.0))
    rib = RG._ribbon_pieces('link', F, route)
    plate = RG._plate_wedges('link', F, route)
    num = route['numbers']
    heads = []
    for what, ang, p0, ax, seat in screw_axes(num):
        cyl = RG.Cyl('head', tuple(p0), tuple(ax), seat + FLAT_TOL + 1e-6,
                     seat + HEAD_H + g.MIN_CLEARANCE, HEAD_R)
        heads.append((what, ang, cyl))
    for what, ang, cyl in heads:
        for kind, pieces in (('ribbon', rib), ('plate', plate)):
            if kind == 'plate' and what != 'rotor pad':
                continue
            for pc in pieces:
                if RG.intersect(cyl, RG.IDENT, pc, RG.IDENT):
                    return what, ang, kind
    return None


def driver_path(num, pts_a, plate_a=()):
    """The straight screwdriver path over each screw, DRIVER_R x DRIVER_L: REPORT ONLY
    (Esteban, 2026-11-30: an L-shaped hex key is used). Returns (depth, what, angle)."""
    return screw_clash(num, pts_a, DRIVER_R, DRIVER_L, FLAT_TOL + 1e-6, plate_a)


# ---------------- the landing plate's own radius (EXO-186's solve, frame-general) ----------

def land_radius(num, land, web):
    """The smallest disk radius from STATOR_PAD_R whose outline covers the actuator opening
    with `web` of plate all round it: sweepgen's EXO-186 solve for this frame (the opening and
    inserts in the true frame B, the outline in the tongue frame). Returns (land_r, edges,
    flange, y_blend, walk)."""
    def draw(r, coarse=True):
        eds = g.flange_edges(land['y_wall'], land['x_off'], land['half_w_t'], r,
                             overhang='crown')
        fl, yb_, _tp = g.flange_outline(land['y_wall'], land['half_w_t'], r,
                                        x_off=land['x_off'], edges=eds,
                                        end_pts=land['end_pts'])
        bo, wmin, _wat = s.opening_in_plate(num, land['R_t'], fl,
                                            step=s.LAND_R_STEP if coarse else s.ACT_RING_STEP,
                                            poly_step=s.LAND_R_STEP if coarse else None)
        return eds, fl, yb_, bo, wmin

    land_r, walk = g.STATOR_PAD_R, []
    eds, fl, yb_, bo, wmin = draw(land_r)
    walk.append((land_r, wmin))
    if bo is None and wmin >= web:
        eds, fl, yb_, bo, wmin = draw(land_r, coarse=False)
        if bo is None and wmin >= web:
            return land_r, eds, fl, yb_, walk
    lo, hi, ok = land_r, land_r, None
    for _ in range(s.LAND_R_ROUNDS):
        lo = hi
        hi += max(web - wmin, s.LAND_R_TOL) * s.LAND_R_GAIN + s.LAND_R_TOL
        eds, fl, yb_, bo, wmin = draw(hi)
        walk.append((hi, wmin))
        if bo is None and wmin >= web:
            ok = (hi, eds, fl, yb_)
            break
    if ok is None:
        raise ValueError('the landing plate cannot be grown to cover the actuator opening '
                         '(%s)' % ', '.join('r %.3f -> %.3f' % x for x in walk))
    while ok[0] - lo > s.LAND_R_TOL:
        mid = (lo + ok[0]) / 2.0
        eds, fl, yb_, bo, wmin = draw(mid)
        if bo is None and wmin >= web:
            ok = (mid, eds, fl, yb_)
        else:
            lo = mid
    land_r, eds, fl, yb_ = ok
    walk.append((land_r, web))
    for _ in range(s.LAND_R_ROUNDS):
        eds, fl, yb_, bo, wmin = draw(land_r, coarse=False)
        walk.append((land_r, wmin))
        if bo is None and wmin >= web:
            return land_r, eds, fl, yb_, walk
        land_r += max(web - wmin, s.LAND_R_TOL) * s.LAND_R_GAIN + s.LAND_R_TOL
    raise ValueError('the landing plate cannot be grown to cover the actuator opening at full '
                     'resolution (%s)' % ', '.join('r %.3f -> %.3f' % x for x in walk))


# ---------------- one candidate ----------------

class _Cand(object):
    """One attachment, one plate-normal sense, one tongue side (face) or travel sense (edge):
    everything fixed before the route is chosen."""

    def __init__(self, R_ab, t_ab, pad_r, sec, web, attach, sigma, kappa, usign=1,
                 mode='common'):
        self.attach, self.sigma, self.kappa, self.usign = attach, sigma, kappa, usign
        self.mode = mode
        self.pad_r, self.sec, self.web = pad_r, sec, web
        zp, self.parallel, self.snap, self.axis_deg = plate_axis(R_ab)
        self.zp = zp
        t1, self.u, self.w, e_face, p, self.u_why = side_frame(t_ab, zp, self.parallel, sigma,
                                                               usign, mode)
        self.p = p
        self.roll, self.L_tw, self.absorbed = 0.0, 0.0, 0.0
        if attach == 'face':
            self.t_end = t1                         # along the plate normal
            self.y_t = _v(p, kappa)                 # the tongue
            self.e = e_face
        else:
            # EDGE: the end tangent is the side plane's own direction in the plate plane; the
            # bend about w turns the section normal z_A to n1, and a ROLL about the tangent
            # takes n1 onto the plate normal (0 when u is square to the common line, EXO-526)
            zA = [0.0, 0.0, 1.0]
            tv = [g.dot(zp, zA) * self.u[i] - g.dot(zp, self.u) * zA[i] for i in range(3)]
            n_tv = math.sqrt(g.dot(tv, tv))
            tv = [v / n_tv for v in tv] if n_tv > 1e-9 else list(self.u)
            self.t_end = _v(tv, kappa)              # in the plate plane, toward the centre
            self.e = math.atan2(self.t_end[2], g.dot(self.t_end, self.u))
            n1 = [-math.sin(self.e) * self.u[i] + (math.cos(self.e) if i == 2 else 0.0)
                  for i in range(3)]
            zt = zp if g.dot(n1, zp) >= 0.0 else _v(zp, -1.0)
            rho = math.atan2(g.dot(g.cross(n1, zt), self.t_end), g.dot(n1, zt))
            # EXO-526 (FLAT_TOL): what is left of the plate's tilt inside the plate - the
            # pitch over the disk and the strip it carries, the roll across the strip - is
            # absorbed when it moves the strip less than FLAT_TOL; otherwise the pitch is the
            # bend and the roll is a twist zone of at most the section's twist rate
            r_in = g.STATOR_PAD_R + s.RIM_MARGIN + EDGE_TONGUE
            if abs(self.e) * r_in + abs(rho) * sec.half_w <= FLAT_TOL:
                self.absorbed = abs(self.e) * r_in + abs(rho) * sec.half_w
                self.e, rho = 0.0, 0.0
                fwd = 1.0 if g.dot(self.t_end, self.u) >= 0.0 else -1.0
                self.t_end = [fwd * self.u[i] for i in range(3)]   # the same travel sense
            elif abs(rho) * sec.half_w <= FLAT_TOL:
                self.absorbed = abs(rho) * sec.half_w
                rho = 0.0
            self.roll = rho
            if abs(rho) > 0.0:
                self.L_tw = max(TWIST_MIN_L, abs(rho) / sec.twist_rate_max())
            # the strip runs out toward the link; EXO-578 (Fable EXO-583): with a tilt absorbed
            # the strip is flat in the pad plane and NOT in the plate plane, so the plate's
            # tongue axis is the strip direction projected into the plate plane - the plate
            # frame stays orthonormal on the true plate (it was skewed by the absorbed tilt and
            # the web read 2.963 mm on a 3.0 bar)
            yt = _v(self.t_end, -1.0)
            yt = [yt[i] - g.dot(yt, zp) * zp[i] for i in range(3)]
            self.y_t = g.unit(yt)
        self.x_t = g.cross(self.y_t, zp)
        self.R_t = [[self.x_t[i], self.y_t[i], zp[i]] for i in range(3)]
        # EXO-150 in this frame: face entry +Y along the tongue (toward the link), edge entry
        # +Y away from the link, so the connectors and their cable face the free side
        y_enc = self.y_t if attach == 'face' else self.t_end
        xb = [R_ab[i][0] for i in range(3)]
        yb = [R_ab[i][1] for i in range(3)]
        self.spin = math.degrees(math.atan2(-g.dot(y_enc, xb), g.dot(y_enc, yb))) % 360.0
        self.R_sp = g.spin_frame(R_ab, self.spin)
        y_new = [self.R_sp[i][1] for i in range(3)]
        self.spin_residual = math.degrees(math.acos(max(-1.0, min(1.0, g.dot(y_new, y_enc)))))
        self.t_ab = list(t_ab)
        self.C = _add(t_ab, _v(zp, Z_MID))
        self.C_s, self.C_w, self.C_z = g.dot(self.C, self.u), g.dot(self.C, self.w), self.C[2]
        if attach == 'face':
            zeta_near = ZETA_FREE if sigma > 0 else g.STATOR_UNDERSIDE_Z
            self.near_pt = _add(t_ab, _v(zp, zeta_near))
            self.far_pt = _add(t_ab, _v(zp, ZETA_FREE + g.STATOR_UNDERSIDE_Z - zeta_near))
        else:
            self.near_pt = self.far_pt = None
        xs = [self.R_sp[i][0] for i in range(3)]
        ys = [self.R_sp[i][1] for i in range(3)]
        zs = [self.R_sp[i][2] for i in range(3)]
        self.num = {
            'general': True, 'attach': attach, 't_ab': list(t_ab),
            'x_b': xs, 'y_b': ys, 'z_b': zs, 'u': self.u, 'w': self.w,
            'x_s': self.x_t, 'y_s': self.y_t, 'z_s': zp, 'R_b': self.R_t,
            'axial': t_ab[2], 'axis_angle_deg': self.axis_deg, 'snap_axis_rad': self.snap,
            'e_deg': math.degrees(self.e), 'sigma': sigma, 'kappa': kappa,
            'w_off': self.C_w, 'plate_centre_a': self.C, 'y_sign': kappa, 'u_sign': sigma,
        }
        self.cut_clear = g._cutout_reach(xs, ys, self.y_t, g.ACT_OPEN_MARGIN)
        self.cut_raw = g._cutout_reach(xs, ys, self.y_t)
        self.num.update({'cut_reach': self.cut_raw, 'cut_reach_clear': self.cut_clear})
        ht = sec.half_t
        # EXO-526: the plate is drawn on the true axis (no snap), so the opening and the inserts
        # project onto both of its faces exactly where the web and the rings are measured; the
        # only residual is the PARALLEL_EPS tolerance, bounded here (<= 4e-8 mm)
        zb_true = [R_ab[i][2] for i in range(3)]
        dz = math.sqrt(sum((zb_true[i] - zp[i]) ** 2 for i in range(3)))
        self.snap_off = (abs(ZETA_FREE) + 100.0) * dz
        # EXO-578 (Fable EXO-583): what FLAT_TOL absorbed (<= 0.05 mm) is added to the web and
        # the stator rings' bars, so a flat strip on a slightly tilted plate still keeps them
        self.snap_off += self.absorbed
        self.web_eff = web + self.snap_off + s.LAND_WEB_SOLVE_MARGIN
        self.y_min = self.cut_clear + self.web_eff + ht
        self.y_why = ('the actuator opening reaches %.3f mm along the tongue, + LAND_WEB %.1f '
                      '+ T/2' % (self.cut_clear, web))
        if attach == 'face' and sigma < 0:
            # entering from the stator side, the last straight runs ALONGSIDE the stator: the
            # bare link at r CLEAR_R + MIN_CLEARANCE, its EXO-183 collar at r CLEAR_R
            y_st = max(s.CLEAR_R + g.MIN_CLEARANCE, s.CLEAR_R + s.ELBOW_R_IN) + ht
            if y_st > self.y_min:
                self.y_min = y_st
                self.y_why = ('it enters from the stator side: the link and its EXO-183 collar '
                              'pass outside the r %.1f stator' % s.CLEAR_R)
        # the side bends are about the width axis: their centre lies along the depth axis
        self.r_side = sec.bend_r(0.0, 1.0)
        self.r_plan = sec.bend_r(1.0, 0.0)
        self.tan_h = math.tan(abs(self.e) / 2.0)
        self.b_min = s.BURY + s.MIN_RUN + self.r_side * self.tan_h
        self.s_flat = max(pad_r + s.RIM_MARGIN, g.rotor_flat_needed(self.u))
        self.back = max(0.0, math.sqrt(max(0.0, pad_r ** 2 - sec.half_w ** 2)) - 1.0)
        self.label = '%s %s%s%s/%s' % (attach, 'u+ ' if usign > 0 else 'u- ',
                                       'at plate ' if mode == 'toward' and not self.parallel
                                       else '',
                                       ('free' if sigma > 0 else 'stator')
                                       if attach == 'face' else ('n+' if sigma > 0 else 'n-'),
                                       '+' if kappa > 0 else '-')

    def usable(self):
        """None, or why this candidate is not a route at all (a half turn has no arc)."""
        if abs(self.e) > math.radians(BEND_MAX_DEG):
            return ('it would need a %.1f deg bend, a half turn (more than %.1f deg)'
                    % (math.degrees(abs(self.e)), BEND_MAX_DEG))
        return None

    def key(self):
        """A duplicate of another candidate has the same u, end direction, tongue and roll."""
        return tuple(round(v, 9) for v in (self.u + self.t_end + self.y_t + [self.roll])) + (
            self.attach,)

    # -- plan: who takes the lateral offset --
    def plan(self, w_route, s_limit):
        alpha = s._plan_alpha(w_route, self.r_plan, s_limit)
        run0 = abs(w_route) / math.sin(alpha) - self.r_plan * math.tan(alpha / 2.0)
        if run0 < s.MIN_RUN:
            raise ValueError('the departure straight would be %.2f mm (need %.1f)'
                             % (run0, s.MIN_RUN))
        return alpha

    def plan_need(self, w_route):
        """The smallest s_limit at which ONE plan turn takes `w_route` (monotone)."""
        def ok(x):
            try:
                self.plan(w_route, x)
                return True
            except ValueError:
                return False
        lo, hi = self.r_plan * (1.0 - 1e-9), ROUTE_REACH_MAX
        if not ok(hi):
            return None
        if ok(lo):
            return lo
        for _ in range(80):
            mid = (lo + hi) / 2.0
            if ok(mid):
                hi = mid
            else:
                lo = mid
        return hi

    # -- the side plane --
    def pick(self, lo, hi):
        """FACE: the vertex in [lo, hi] with the SHORTEST SPINE (centre line + tongue reach).
        Both are linear in a - the centre line grows as (1 - cos e) a, the tongue as
        -kappa sin(e) a - so it is an end of the interval; on a tie, the shorter tongue.
        For |e| <= 90 deg this IS the shortest tongue, since |sin e| >= 1 - cos e."""
        slope = (1.0 - math.cos(self.e)) - self.kappa * math.sin(self.e)
        if abs(slope) < 1e-12:
            return hi if -self.kappa * math.sin(self.e) < 0.0 else lo
        return lo if slope > 0.0 else hi

    def _scan_delta(self, feasible, what):
        """The smallest |delta| != 0 with `feasible(delta)` -> (ok, ...), scanned then bisected."""
        best = None
        for sg in (1.0, -1.0):
            prev, k = 0.0, 1
            while k * DELTA_STEP <= DELTA_MAX + 1e-9:
                d = sg * k * DELTA_STEP
                if feasible(d)[0]:
                    a_, b_ = prev, d
                    while abs(b_ - a_) > DELTA_TOL:
                        m = (a_ + b_) / 2.0
                        if feasible(m)[0]:
                            b_ = m
                        else:
                            a_ = m
                    if best is None or (abs(b_), -sg) < (abs(best), -math.copysign(1, best)):
                        best = b_
                    break
                prev = d
                k += 1
        if best is None:
            raise ValueError('%s; and no level change up to %.0f mm either way lets it'
                             % (what, DELTA_MAX))
        return best

    def side(self, s_lo, in_r):
        """The side route from the station `s_lo` on. Returns (family, a, delta, s_b, at_lo,
        binding) or raises naming what refuses it. `in_r` (edge entry) is how far from the
        plate centre the bend must have ended: the disk radius plus RIM_MARGIN."""
        if self.attach == 'face':
            return self._side_face(s_lo)
        return self._side_edge(s_lo, in_r)

    def _retreat(self, lo, hi):
        """The vertex `pick` takes, moved `self.retreat` mm into the interval (EXO-526: when
        the shortest end fails a solid check, the solver steps in); refused past its far end."""
        a = self.pick(lo, hi)
        r = getattr(self, 'retreat', 0.0)
        if r <= 0.0:
            return a
        if r > hi - lo + 1e-9:
            raise ValueError('the vertex interval is %.3f mm long, no room to step %.1f mm in'
                             % (hi - lo, r))
        return lo + r if a == lo else hi - r

    def _side_face(self, s_lo):
        th = self.r_side * self.tan_h
        lo, hi, why = station(self.e, self.C_s, self.C_z, self.kappa, self.y_min, self.b_min,
                              Z0, s_lo + th)
        if lo <= hi:
            a = self._retreat(lo, hi)
            return 'bend', a, 0.0, None, a == lo, why
        f1 = ('a lone bend cannot land: %s bound the vertex to %.3f .. %.3f mm'
              % (' and '.join(why) or 'nothing', lo, hi))

        def f2(delta):
            adv = s._level_advance(delta, self.r_side)
            l2, h2, w2 = station(self.e, self.C_s, self.C_z, self.kappa, self.y_min, self.b_min,
                                 Z0 + delta, max(s_lo + th, s_lo + adv + s.MIN_RUN + th))
            return l2 <= h2, l2, h2, w2
        d = self._scan_delta(f2, f1)
        _ok, l3, h3, w3 = f2(d)
        return 'level+bend', self._retreat(l3, h3), d, s_lo, True, w3

    def _edge_vertex(self, z_lev):
        """EDGE entry: where the line z = z_lev meets the plate's mid line. (a, b)."""
        ts, tz = g.dot(self.t_end, self.u), self.t_end[2]
        lam = (z_lev - self.C_z) / tz
        return self.C_s + lam * ts, -lam

    def _side_edge(self, s_lo, in_r):
        th = self.r_side * self.tan_h
        # EXO-526: a twist zone sits on the straight into the plate, outside the flush strip the
        # plate outline carries (EDGE_TONGUE past the rim): everything else must end before it
        self.in_r_cur = in_r
        if self.L_tw > 0.0:
            in_r = in_r + EDGE_TONGUE + self.L_tw
        self.step_absorbed = 0.0
        if abs(self.e) < 1e-9:
            # the link already runs in the plate's plane direction: a flat plate if the two
            # planes coincide (to FLAT_TOL), else ONE step (the level change) before the rim
            delta = self.C_z - Z0
            room = (self.C_s - in_r) - s_lo
            if abs(delta) <= FLAT_TOL:
                self.step_absorbed = delta
                if room < s.MIN_RUN - 1e-9:
                    raise ValueError('the plate rim (r %.2f + %.1f) reaches back past the rotor '
                                     'pad flat at s %.2f' % (in_r - s.RIM_MARGIN, s.RIM_MARGIN,
                                                             s_lo))
                return 'flat', self.C_s, 0.0, None, False, ['coplanar planes']
            adv = s._level_advance(delta, self.r_side)
            if room < adv + s.MIN_RUN - 1e-9:
                raise ValueError('the %.3f mm step between the pad plane and the plate plane '
                                 'needs %.3f mm of straight and only %.3f mm lie between the '
                                 'pad flat and the plate rim' % (delta, adv + s.MIN_RUN,
                                                                 max(room, 0.0)))
            return 'step', self.C_s, delta, s_lo, True, ['the two planes are %.3f mm apart'
                                                          % delta]

        def check(z_lev, a_lo):
            a, b = self._edge_vertex(z_lev)
            why = []
            if a < a_lo - 1e-9:
                why.append('the arc would start at s %.3f, before s %.3f' % (a - th, a_lo - th))
            if b - th < in_r - 1e-9:
                why.append('the arc would end %.3f mm from the plate centre, inside r %.3f'
                           % (b - th, in_r))
            return not why, a, b, why
        ok, a, b, why = check(Z0, s_lo + th)
        if ok:
            return 'bend', a, 0.0, None, False, ['the plate\'s mid line meets the pad plane']
        f1 = 'a lone bend cannot land: %s' % '; '.join(why)

        def f2(delta):
            adv = s._level_advance(delta, self.r_side)
            return check(Z0 + delta, max(s_lo + th, s_lo + adv + s.MIN_RUN + th))
        d = self._scan_delta(f2, f1)
        _ok, a, b, _w = f2(d)
        return 'level+bend', a, d, s_lo, True, ['the smallest level change that lets it']


def _segments(c, alpha, w_route, s_b, delta, a, fam):
    """The centre line, and the ROLL of the section on each segment (EXO-526): sweepgen's
    `centre_line` for the plan turn and the level change, then the bend about w and the
    straight into the plate, split for a twist zone when the candidate has a roll.
    Returns (segs, nums, end point (s, w, z), rolls) - rolls[i] = (roll at the start, roll at
    the end) of segment i, radians, linear along it."""
    segs, nums, E = _segments_bare(c, alpha, w_route, s_b, delta, a, fam)
    rolls = [(0.0, 0.0)] * len(segs)
    if c.attach != 'edge' or c.L_tw <= 0.0:
        return segs, nums, E, rolls
    # the twist zone: [in_r + EDGE_TONGUE + L_tw, in_r + EDGE_TONGUE] from the plate centre,
    # on the last straight (which runs along t_end into the centre)
    last = segs[-1]
    p0, p1 = last[1], last[2]
    L = math.sqrt(sum((p1[k] - p0[k]) ** 2 for k in range(3)))
    d_end = c.in_r_cur + EDGE_TONGUE
    d_start = d_end + c.L_tw
    if L < d_start - 1e-9:
        raise ValueError('internal: the last straight (%.3f mm) cannot hold the %.3f mm twist'
                         % (L, c.L_tw))
    def at(dist):                                  # the point `dist` before the end
        return tuple(p1[k] + (p0[k] - p1[k]) * dist / L for k in range(3))
    q0, q1 = at(d_start), at(d_end)
    new = []
    if L - d_start > 1e-9:
        new.append(('line', p0, q0))
    new += [('line', q0, q1), ('line', q1, p1)]
    segs = segs[:-1] + new
    rolls = ([(0.0, 0.0)] * (len(segs) - 2) + [(0.0, c.roll), (c.roll, c.roll)])
    nums['twist'] = {'roll_deg': math.degrees(c.roll), 'length': c.L_tw,
                     'from_centre': (d_start, d_end),
                     'rate': abs(c.roll) / c.L_tw}
    return segs, nums, E, rolls


def _segments_bare(c, alpha, w_route, s_b, delta, a, fam):
    """The centre line without the twist split. Returns (segs, nums, end point)."""
    r = c.r_side
    th = c.tan_h * r
    if fam in ('flat', 'step'):
        s_end = c.C_s
        segs, nums = s.centre_line(alpha, w_route, c.r_plan, s_b if s_b is not None else s_end,
                                   delta, r, s_end, c.back, c.sec.half_w, c.sec.half_t)
        E = (s_end, w_route, Z0 + delta)
        nums.update({'bend_vertex': None, 'bend_b': None, 'bend_s': None, 'bend_r': r,
                     'bend_e_deg': 0.0})
        return segs, nums, E
    s_arc = a - th
    segs, nums = s.centre_line(alpha, w_route, c.r_plan, s_b if s_b is not None else s_arc,
                               delta, r, s_arc, c.back, c.sec.half_w, c.sec.half_t)
    z_lev = Z0 + delta
    ts, tz = g.dot(c.t_end, c.u), c.t_end[2]
    if c.attach == 'face':
        b = leg_b(c.e, c.C_s, c.C_z, z_lev, a)
    else:
        b = c._edge_vertex(z_lev)[1]
    E = (a + b * ts, w_route, z_lev + b * tz)
    if abs(c.e) < 1e-12:
        # no bend at all (a square pair asked of this solver for comparison): one straight
        segs.append(('line', (s_arc, w_route, z_lev), E))
        nums.update({'bend_vertex': (a, w_route, z_lev), 'bend_b': b, 'bend_s': s_arc,
                     'bend_r': r, 'bend_e_deg': 0.0})
        return segs, nums, E
    P1 = (s_arc, w_route, z_lev)
    P2 = (a + th * ts, w_route, z_lev + th * tz)
    cen = (s_arc, w_route, z_lev + (r if c.e > 0 else -r))
    segs.append(('arc', P1, s._arc_mid(P1, P2, cen, r), P2, cen, r))
    segs.append(('line', P2, E))
    nums.update({'bend_vertex': (a, w_route, z_lev), 'bend_b': b, 'bend_s': s_arc,
                 'bend_r': r, 'bend_e_deg': math.degrees(c.e)})
    return segs, nums, E


def arc_angles(segs):
    """The angle of every arc of a centre line, degrees."""
    out = []
    for sg in segs:
        if sg[0] == 'arc':
            _, p0, _pm, p1, c, r = sg
            a0 = [p0[k] - c[k] for k in range(3)]
            a1 = [p1[k] - c[k] for k in range(3)]
            out.append(math.degrees(math.atan2(math.sqrt(g.dot(g.cross(a0, a1),
                                                               g.cross(a0, a1))),
                                               g.dot(a0, a1))))
    return out


def _n_bends(fam):
    return {'flat': 0, 'step': 2, 'bend': 1, 'level+bend': 3}[fam]


def _propose(c, in_r):
    """The candidate's route in CLOSED FORM: plan, side, the push for module A. No solid check
    yet. Returns a proposal dict or raises naming what refuses it."""
    why = c.usable()
    if why:
        raise ValueError(why)
    if c.sec.half_w > c.pad_r:
        raise ValueError('a %.1f mm link is wider than the r %.1f rotor pad'
                         % (c.sec.width, c.pad_r))
    w_off = c.C_w
    plans = []
    if abs(w_off) >= 1e-9:
        need = c.plan_need(w_off)
        if need is not None:
            plans.append(('route', w_off, need + s.PLAN_MARGIN))
        if c.attach == 'edge':
            if need is None:
                raise ValueError('an edge entry needs the plan turn to take the %.3f mm lateral '
                                 'offset and no single turn does' % w_off)
        else:
            plans.append(('plate', 0.0, c.s_flat))
    else:
        plans.append(('nobody', 0.0, c.s_flat))
    attempts = []
    for who, w_route, s_need in plans:
        s_lo = max(c.s_flat, s_need)
        try:
            for _push in range(PUSH_MAX):
                fam, a, delta, s_b, at_lo, bind = c.side(s_lo, in_r)
                if fam in ('flat', 'step'):
                    first_out = (s_b if fam == 'step' else
                                 c.C_s - in_r - (EDGE_TONGUE + c.L_tw if c.L_tw > 0.0 else 0.0))
                elif fam == 'level+bend':
                    first_out = s_b
                else:
                    first_out = a - c.r_side * c.tan_h
                alpha = 0.0
                if who == 'route':
                    alpha = c.plan(w_route, first_out - s.PLAN_MARGIN)
                    why_off = ('the route: one %.2f deg plan turn, r %.1f, before the link '
                               'leaves the pad plane at s %.2f' % (math.degrees(alpha),
                                                                   c.r_plan, first_out))
                elif who == 'plate':
                    why_off = ('the plate: the tongue is offset %.3f mm (no plan turn fits)'
                               % w_off)
                else:
                    why_off = 'no lateral offset (%s)' % c.u_why
                segs, nums, E, rolls = _segments(c, alpha, w_route, s_b, delta, a, fam)
                clear, _at = s._body_radial_clearance(segs, w_route, c.sec.half_w,
                                                      c.sec.half_t)
                if clear is None or clear >= s.CLEAR_R + g.MIN_CLEARANCE:
                    break
                if not at_lo:
                    raise ValueError('the link comes %.2f mm from axis A below the pad (need '
                                     '%.1f outside r %.1f) and its station is fixed by the '
                                     'plate, not by the pad' % (clear, g.MIN_CLEARANCE,
                                                                s.CLEAR_R))
                s_lo = first_out + PUSH_STEP      # as sweepgen._flat_station
            else:
                raise ValueError('no station within %.0f mm keeps the link clear of the r %.1f '
                                 'cylinder under the pad' % (PUSH_MAX * PUSH_STEP, s.CLEAR_R))
            if E[0] < -1e-6:
                raise ValueError('it would end %.3f mm behind axis A along u: the link departs '
                                 'away from where it lands' % -E[0])
            L = s.path_length({'path': segs})
            E_a = _swz_a(c.u, c.w, E)
            dE = [E_a[i] - c.C[i] for i in range(3)]
            y_land = g.dot(dE, c.y_t) if c.attach == 'face' else 0.0
            net = abs(math.degrees(c.e))
            reach = math.sqrt(c.C[0] ** 2 + c.C[1] ** 2 + (c.C[2] - Z0) ** 2)
            # EXO-966: a shape variant (never the default link) may be a detour: the repair
            # takes it only where its coverage and contacts make it the better plan
            if (not getattr(c, 'allow_detour', False)
                    and L + y_land > DETOUR_FACTOR * reach + DETOUR_ADD):
                raise ValueError('a %.0f mm detour for plates %.0f mm apart (more than %.0f x + '
                                 '%.0f mm)' % (L + y_land, reach, DETOUR_FACTOR, DETOUR_ADD))
            bends = arc_angles(segs)
            if bends and max(bends) > BEND_MAX_DEG + 1e-9:
                raise ValueError('a %.1f deg arc, over the %.1f deg bend cap'
                                 % (max(bends), BEND_MAX_DEG))
            return {'cand': c, 'fam': fam, 'a': a, 'delta': delta, 's_b': s_b, 'alpha': alpha,
                    'w_route': w_route, 'why_off': why_off, 'bind': bind, 'segs': segs,
                    'nums': nums, 'E': E, 'L': L, 'spine': L + y_land, 'rolls': rolls,
                    'bends': bends,
                    # EXO-578 (Codex EXO-574: (87, 180, 0, 60) took 162.6 mm over a feasible
                    # 158.0 with the same three arcs): the FEWEST arcs (plan turn and level
                    # change included), then the SHORTEST spine, then the largest actual bend,
                    # the net bend and the roll; hairpins are refused by BEND_MAX_DEG
                    'rank': (len(bends), round(L + y_land, 6), round(max(bends or [0.0]), 6),
                             round(net, 6), round(abs(math.degrees(c.roll)), 6))}
        except ValueError as e:
            attempts.append('%s: %s' % ('no lateral offset' if who == 'nobody'
                                        else who + ' takes the offset', e))
    raise ValueError('; '.join(attempts))


def _finish(pr, stop_kw, plate_check, land):
    """Every solid check, and the route dict in sweepgen's own keys (so `link_samples`,
    `actuator_check`, `hole_rings`, `plate_opening`, `route_fits` and the builder read it)."""
    c = pr['cand']
    num, sec = c.num, c.sec
    segs, nums, E = pr['segs'], pr['nums'], pr['E']
    half_w, half_t = sec.half_w, sec.half_t
    for i, sg in enumerate(segs):
        if sg[0] == 'line':
            L = math.sqrt(sum((sg[2][k] - sg[1][k]) ** 2 for k in range(3)))
            if L < s.MIN_RUN - 1e-9:
                raise ValueError('route run %d is only %.3f mm long (need %.1f)'
                                 % (i, L, s.MIN_RUN))
    rolls = pr.get('rolls') or [(0.0, 0.0)] * len(segs)
    E_a = _swz_a(c.u, c.w, E)
    dE = [E_a[i] - c.C[i] for i in range(3)]
    off_mid = g.dot(dE, c.zp)
    if abs(off_mid) > abs(getattr(c, 'step_absorbed', 0.0)) + 1e-6:
        raise ValueError('internal: the route ends %.3e mm off the plate mid-plane' % off_mid)
    x_off = g.dot(dE, c.x_t)
    land_r, walk, edges, flange, y_blend = land
    if c.attach == 'face':
        y_land = g.dot(dE, c.y_t)
        y_end = y_land + half_t
        foot_box = (x_off - half_w, x_off + half_w, y_land - half_t, y_end)
        cut_web = (y_land - half_t) - c.cut_clear
        if cut_web < c.web_eff - 1e-9:
            raise ValueError('only %.3f mm of plate between the actuator opening and the link '
                             '(need %.1f)' % (cut_web, c.web))
        tongue_why = ('EXO-481 FACE entry: the link enters the plate along its normal after one '
                      '%+.3f deg bend about the plates\' common line; the tongue runs along the '
                      'plate\'s trace of the bend plane and reaches %.3f mm (%s)'
                      % (math.degrees(c.e), y_land, c.y_why))
    else:
        y_land, y_end, foot_box, cut_web = 0.0, pr['y_wall'], None, None
        tongue_why = ('EXO-481 EDGE entry: the link enters the plate disk from its rim in the '
                      'plate\'s own plane, flush, %s%s, and runs to the plate centre; module +Y '
                      'faces away from it'
                      % ('with no bend' if pr['fam'] in ('flat', 'step')
                         else 'after one %+.3f deg bend' % math.degrees(c.e),
                         '' if not c.roll else ', rolled %+.3f deg over %.1f mm (EXO-526)'
                         % (math.degrees(c.roll), c.L_tw)))
    in_plate = in_plate_fn(num, c.R_t, flange) if c.attach == 'edge' else None
    allp = section_points(segs, sec, rolls=rolls)
    pts = [q for _g, q in allp if in_plate is None or not in_plate(q)]
    pts_a = [_swz_a(c.u, c.w, q) for q in pts]
    # module A (and the previous link's plate): the r CLEAR_R + MIN_CLEARANCE cylinder below
    # CLEAR_Z, measured on the rolled section (EXO-526)
    clear_a, at_a = None, None
    for q in pts_a:
        if s.CLEAR_Z_BOTTOM < q[2] < s.CLEAR_Z:
            r = math.hypot(q[0], q[1])
            if clear_a is None or r < clear_a:
                clear_a, at_a = r, q
    if clear_a is not None and clear_a < s.CLEAR_R + g.MIN_CLEARANCE - 1e-9:
        raise ValueError('the link comes %.2f mm from axis A below the pad' % clear_a)
    (m_p, at_p, what_p), plate_pa = plate_vs_a(num, c.R_t, flange, c.pad_r)
    if m_p is not None and m_p < -1e-9:
        raise ValueError('the landing plate comes %.3f mm inside %s (+%.1f) at A (%.2f, %.2f, '
                         '%.2f)' % (-m_p, what_p, g.MIN_CLEARANCE, at_p[0], at_p[1], at_p[2]))
    clear_b, at_b = module_b_gap(num, pts)
    if clear_b is not None and clear_b < g.MIN_CLEARANCE - 1e-9:
        raise ValueError('the link comes %.3f mm from module B\'s body (need %.1f)'
                         % (clear_b, g.MIN_CLEARANCE))
    clear_c, at_c = None, None
    if c.attach == 'face':
        def depth(p):
            pa = _swz_a(c.u, c.w, p)
            return g.dot([pa[i] - c.near_pt[i] for i in range(3)], c.t_end)
        cpts = section_points(segs, sec, rolls=rolls, grow_fn=lambda p: s.ELBOW_R_IN
                              if abs(depth(p)) <= s.ELBOW_R_IN else 0.0)
        clear_c, at_c = module_b_gap(num, [q for gr, q in cpts if gr])
        if clear_c is not None and clear_c < -1e-9:
            raise ValueError('the EXO-183 collar where the link enters the plate reaches %.3f '
                             'mm into module B\'s keep-out' % -clear_c)
    gap_j, _at_j = rotor_join_gap(num, c.pad_r)
    if gap_j < g.MIN_CLEARANCE - 1e-9:
        raise ValueError('the rotor pad comes %.3f mm from module B\'s body (need %.1f); the '
                         'EXO-181 chord is solved for square pairs only'
                         % (gap_j, g.MIN_CLEARANCE))
    own, _at_own = ribbon_vs_own_plate(num, c.R_t, flange, segs, sec, rolls)
    if own is not None:
        raise ValueError('the link runs %.3f mm into its own landing plate before it joins it'
                         % own)
    # the link never comes back over its own rotor pad: off the pad plane, nothing of it is
    # within the rim margin of axis A in plan (the pad's top stays open, EXO-481)
    back = None
    for k, sg in enumerate(segs):
        ends = (sg[1], sg[2]) if sg[0] == 'line' else (sg[1], sg[2], sg[3])
        if all(abs(q[2] - Z0) < 1e-9 for q in ends) and rolls[k] == (0.0, 0.0):
            continue                      # in the pad plane: the departure and the plan turn
        for _g, q in section_points([sg], sec, step=1.0, wstep=4.0, rolls=[rolls[k]]):
            r = math.hypot(*_swz_a(c.u, c.w, q)[:2])
            if back is None or r < back:
                back = r
    if back is not None and back < c.pad_r + s.RIM_MARGIN - 1e-6:
        raise ValueError('the link comes back over its own rotor pad, %.3f mm from axis A in '
                         'plan (need %.1f + %.1f)' % (back, c.pad_r, s.RIM_MARGIN))
    # EXO-526: nothing ON a screw or its head (refusal); the straight driver path is reported
    hd, hd_what, hd_ang = head_clash(num, pts_a, plate_pa)
    if hd is not None:
        raise ValueError('the link stands on the %s screw at %.0f deg, %.3f mm inside its head '
                         '(r %.1f, %.1f mm over the seat)'
                         % (hd_what, hd_ang, hd, HEAD_R, HEAD_H + g.MIN_CLEARANCE))
    drv = driver_path(num, pts_a, plate_pa)
    stop_angle = stop_kw.get('stop_angle')
    route = {
        'general': True, 'attach': c.attach, 'path': segs, 'width': sec.width,
        'thickness': sec.depth, 'section': sec, 'pad_r': c.pad_r, 'u': c.u, 'w': c.w,
        'numbers': num, 'flange': flange, 'y_end': y_end, 'y_blend': y_blend, 'edges': edges,
        'y_land': y_land, 'z_arr': None, 's_near': None, 's_far': None, 's_land': None,
        'w_off': c.C_w, 'w_route': pr['w_route'], 'x_off': x_off,
        'share': 0.0 if abs(c.C_w) < 1e-9 else (c.C_w - pr['w_route']) / c.C_w,
        'offset_taken_by': pr['why_off'], 'drop': pr['delta'], 'cut_web': cut_web,
        'cut_reach': c.cut_clear, 'cut_reach_act': c.cut_raw,
        's_b': pr['s_b'], 's_flat': c.s_flat, 's_end': None, 'back': c.back,
        'l_b': None, 'l_flat': None, 'drop_lat': 0.0, 'drop_fin': pr['delta'],
        'level_order': 'final', 'level_need': s._level_advance(pr['delta'], c.r_side),
        'clearance_a': clear_a, 'clearance_at': at_a, 'clearance_b': clear_b,
        'clearance_b_collar': clear_c, 'clearance_b_collar_at': at_c,
        'R_b': c.R_t, 'bury': s.BURY if c.attach == 'face' else None,
        'blend_r': tuple(ed['r'] for ed in edges),
        'stop_angle': s.STOP_ANGLE if stop_angle is None else stop_angle,
        'stop_half': stop_kw.get('stop_half', 10.0), 'stop_h': stop_kw.get('stop_h', g.STOP_H),
        'stop_chord_margins': (),
        'stop_why': stop_kw.get('stop_why') or ('placement only, %.0f deg = the module joint '
                                                'stop + 180 (no joint limit designed)'
                                                % s.STOP_ANGLE),
        'landing': c.attach, 'tongue_deg': 0.0, 'R_t': c.R_t, 'x_t': c.x_t, 'y_t': c.y_t,
        'tongue_half_w': half_w, 'r_land': y_land, 'foot_box': foot_box,
        'tongue_why': tongue_why,
        'tongue_end': [(x_off + half_w, y_end), (x_off - half_w, y_end)],
        'y_round': y_end, 'y_wall': y_end, 'land_r': land_r, 'land_r_walk': walk,
        'clearance_plate': None if m_p is None else m_p + s.CLEAR_R + g.MIN_CLEARANCE,
        'clearance_plate_at': at_p, 'clearance_plate_margin': m_p,
        'clearance_plate_what': what_p,
        'pad_trim': None, 'pad_outline': None, 'pad_trim_depth': 0.0,
        'clearance_pad': gap_j, 'clearance_pad_0': gap_j,
        'pad_trim_why': ('the rotor pad clears module B by %.3f mm (need %.1f, measured in the '
                         'true frame B): no chord' % (gap_j, g.MIN_CLEARANCE)),
        'rotor_join_gap': gap_j,
        'family': pr['fam'], 'sigma': c.sigma, 'kappa': c.kappa, 'e_deg': math.degrees(c.e),
        'axis_angle_deg': c.axis_deg, 'parallel': c.parallel, 'snap_rad': c.snap,
        'u_why': c.u_why, 't1': c.t_end, 'near_pt': c.near_pt, 'far_pt': c.far_pt,
        'plate_centre': c.C, 'end_point': E, 'spin_deg': c.spin,
        'spin_residual_deg': c.spin_residual, 'candidate': c.label, 'y_min': c.y_min,
        'y_min_why': c.y_why, 'station_bound': pr['bind'], 'spine': pr['spine'],
        'rank': pr['rank'], 'twist_rate_max': sec.twist_rate_max(),
        'driver_r': DRIVER_R, 'driver_l': DRIVER_L, 'in_plate': in_plate,
        # EXO-526: report-only driver path; the roll; what FLAT_TOL absorbed
        'driver_path': drv, 'roll': rolls, 'roll_deg': math.degrees(c.roll),
        'twist_len': c.L_tw, 'twist_rate': (abs(c.roll) / c.L_tw) if c.L_tw else 0.0,
        'absorbed_tilt_mm': c.absorbed, 'absorbed_step_mm': getattr(c, 'step_absorbed', 0.0),
        'max_bend_deg': max(pr.get('bends') or [0.0]), 'n_bends': len(pr.get('bends') or []),
        'u_mode': c.mode,
        'snap_offset': c.snap_off,
    }
    route.update(nums)
    route['level_taken_by'] = {
        'bend': 'no level change: the lone bend lands',
        'flat': 'none: the pad plane and the plate plane coincide (a flat plate)',
        'step': 'a %+.3f mm step between the pad plane and the plate plane' % pr['delta'],
        'level+bend': ('the leg before the bend: %+.3f mm, the smallest that lets the bend '
                       'land' % pr['delta'])}[pr['fam']]
    act = s.actuator_check(route)
    route.update({'act_clear': act['clear'], 'act_clear_at': act['at'],
                  'act_part': act['part'], 'act_gap': act['gap'],
                  'act_gap_part': act['gap_part'], 'act_collar_gap': act['collar_gap'],
                  'act_margin': act['m'], 'cable_exit': act['cable_exit'],
                  'cable_exit_part': act['cable_exit_part']})
    route.update(s.plate_opening(route))
    if c.attach == 'face':
        route['cut_gap'] = s.cut_gap(route)
    else:
        route['cut_gap'] = route['act_web_min']
        route['cut_web'] = route['act_web_min']
        if route['act_web_min'] < c.web_eff - 1e-9:
            raise ValueError('only %.3f mm of plate round the actuator opening (need %.3f)'
                             % (route['act_web_min'], c.web_eff))
    if plate_check and not route['act_opening_in_plate']:
        bx, by = route['act_breakout_at']
        raise ValueError('the actuator opening breaks out of the landing plate\'s outline at '
                         'module B (x %.2f, y %.2f)' % (bx, by))
    if act['clear'] < -1e-9:
        raise ValueError('the %s has material inside the actuator volume, %.3f mm deep'
                         % (act['part'], -act['clear']))
    route['rings'] = s.hole_rings(route)
    bad = [h for h in route['rings']
           if h['ring'] < g.HOLE_FLAT_RING + (c.snap_off if h['pad'] == 'stator' else 0.0) - 1e-9]
    if bad:
        raise ValueError('a screw head would not seat flat: %s'
                         % '; '.join('the %s hole at %.0f deg has %.3f mm (%s)'
                                     % (h['pad'], h['angle'], h['ring'], h['bound'])
                                     for h in bad))
    hv = head_volume_clash(route)
    if hv is not None:
        raise ValueError('the link\'s %s stands on the %s screw head at %.0f deg (volume test, '
                         'EXO-578)' % (hv[2], hv[0], hv[1]))
    return route


def _land(pr, web):
    """The plate outline of one proposal: the face entry's tongue to the footprint, or the edge
    entry's strip to EDGE_TONGUE past the rim (or to where the link leaves the plate's plane)."""
    c = pr['cand']
    E_a = _swz_a(c.u, c.w, pr['E'])
    dE = [E_a[i] - c.C[i] for i in range(3)]
    x_off = g.dot(dE, c.x_t)
    if c.attach == 'face':
        y_land = g.dot(dE, c.y_t)
        y_wall = y_land + c.sec.half_t
    else:
        y_wall = pr['y_wall']
    land = {'R_t': c.R_t, 'x_off': x_off, 'half_w_t': c.sec.half_w, 'y_wall': y_wall,
            'end_pts': None}
    land_r, edges, flange, y_blend, walk = land_radius(c.num, land, c.web_eff)
    return land_r, walk, edges, flange, y_blend


def _edge_leave(pr):
    """How far from the plate centre an edge-entry link leaves the plate's plane."""
    c, n = pr['cand'], pr['nums']
    if n.get('twist'):
        return n['twist']['from_centre'][1]          # the flush strip ends where the roll does
    if pr['fam'] == 'flat':
        return c.C_s - (c.s_flat if not n.get('plan_s_out') else n['plan_s_out'])
    if pr['fam'] == 'step':
        return c.C_s - n['side_s'][1]
    return n['bend_b'] - c.r_side * c.tan_h


_MEMO = {}
MEMO_MAX = 256                  # routes kept per process (the arm solve re-asks a few pairs many times)


def _memo_key(R_ab, t_ab, pad_r, sec, web, kw):
    return (tuple(tuple(r) for r in R_ab), tuple(t_ab), pad_r, sec.kind, sec.width, sec.depth,
            web, tuple(sorted((k, v) for k, v in kw.items() if not isinstance(v, (list, dict)))))


def general_route(R_ab, t_ab, pad_r, width, thickness=None, web=None, stop_angle=None,
                  stop_half=10.0, stop_h=g.STOP_H, stop_why=None, plate_check=True,
                  spin_free=False, section=None, attach=ATTACH, variant=0, **_ignored):
    """Size the general route for one pair (see the module docstring for the rule).

    `spin_free` False (what `sweepgen.sweep_route` passes): module B is already placed, so the
    chosen route must need no further spin, or it is refused by name (it would be drawn
    against an actuator that is not where it is). `spin_check` passes True and applies the
    spin. `attach` restricts the stator attachments (tests). Raises ValueError naming every
    candidate's refusal.

    EXO-966: `variant` 0 is the rule's link (unchanged); variant k >= 1 is the k-th other
    candidate of the pair (`shape_variants`: every attachment, plate-normal sense, tongue side
    or travel sense and departure sense, at ITS OWN spin of module B, detours admitted), sized
    and checked in full like the rule's own, so the plan may take any of them where the
    coverage repair finds it better (the other landing side, the other way round); one that
    does not route is refused by name. `route['variants']` counts the candidates (the rule's
    link among them)."""
    sec = section if section is not None else Section(width, s.RIBBON_T if thickness is None
                                                      else thickness)
    attachment_check(pad_r, sec)
    web = s.LAND_WEB if web is None else web
    stop_kw = {'stop_angle': stop_angle, 'stop_half': stop_half, 'stop_h': stop_h,
               'stop_why': stop_why}
    vk = max(int(variant or 0), 0)
    mk = _memo_key(R_ab, t_ab, pad_r, sec, web, dict(stop_kw, plate_check=plate_check,
                                                     attach=tuple(attach),
                                                     spin_free=bool(spin_free), variant=vk))
    hit = _MEMO.get(mk)
    if hit is None:
        s.add_work(s.WORK_GENERAL_SOLVE, 'general_solve')     # EXO-672 (work units)
        if vk == 0:
            hit = _solve(R_ab, t_ab, pad_r, sec, web, stop_kw, plate_check, attach,
                         fixed_spin=not spin_free)
        else:
            hit = _solve_variant(R_ab, t_ab, pad_r, sec, web, stop_kw, plate_check, attach,
                                 vk, fixed_spin=not spin_free)
        if hit[0] is not None:
            hit[0]['variant'] = vk
            hit[0]['variants'] = len(_candidates(R_ab, t_ab, pad_r, sec, web, attach))
        if len(_MEMO) >= MEMO_MAX:
            _MEMO.clear()
        _MEMO[mk] = hit
    route, err = hit
    if route is None:
        raise ValueError(err)
    return dict(route)


_CANDS = {}


def _candidates(R_ab, t_ab, pad_r, sec, web, attach):
    """EXO-966: every distinct candidate of the pair (attachment, plate-normal sense, tongue
    side or travel sense, departure sense and mode), each at its own spin of module B, in the
    rule's enumeration order. Built, not proposed: cheap."""
    key = _memo_key(R_ab, t_ab, pad_r, sec, web, {'attach': tuple(attach)})
    hit = _CANDS.get(key)
    if hit is not None:
        return hit
    out, seen = [], set()
    parallel = plate_axis(R_ab)[1]
    for att in ATTACH:
        if att not in attach:
            continue
        modes = ('common',) if att == 'face' or parallel else ('common', 'toward')
        for mode, usign, sigma, kappa in ((md, us, sg, kp) for md in modes for us in USIGNS
                                          for sg in SIGMAS for kp in KAPPAS):
            c = _Cand(R_ab, t_ab, pad_r, sec, web, att, sigma, kappa, usign, mode)
            k = c.key()
            if k in seen:
                continue
            seen.add(k)
            out.append(c)
    if len(_CANDS) >= MEMO_MAX:
        _CANDS.clear()
    _CANDS[key] = out
    return out


def _default_label(R_ab, t_ab, pad_r, sec, web, stop_kw, plate_check, attach):
    """The candidate label of the rule's own link at a free spin (None when refused)."""
    try:
        return general_route(R_ab, t_ab, pad_r, sec.width, thickness=sec.depth, web=web,
                             plate_check=plate_check, spin_free=True, section=sec,
                             attach=attach, **stop_kw)['candidate']
    except ValueError:
        return None


def shape_variants(R_ab, t_ab, pad_r, sec, web, attach, default_label):
    """EXO-966: the pair's other shapes, variant 1, 2, ...: every candidate but the rule's own
    link's, in the rule's enumeration order."""
    return [c for c in _candidates(R_ab, t_ab, pad_r, sec, web, attach)
            if c.label != default_label]


def _check_proposal(pr, web, stop_kw, plate_check):
    """Every solid check of one proposal (the rule's `full`): (route, None) or (None, why)."""
    c = pr['cand']
    try:
        q = pr
        if c.attach == 'edge':
            q['y_wall'] = g.STATOR_PAD_R + s.RIM_MARGIN + EDGE_TONGUE
            land = _land(q, web)
            if land[0] > g.STATOR_PAD_R + 1e-9:
                q2 = _propose(c, land[0] + s.RIM_MARGIN)
                q2['order'] = q['order']
                q = q2
            q['y_wall'] = min(land[0] + s.RIM_MARGIN + EDGE_TONGUE, _edge_leave(q))
            land = _land(q, web)
        else:
            land = _land(q, web)
        r = _finish(q, stop_kw, plate_check, land)
        r['_order'] = pr['order']
        return r, None
    except ValueError as e:
        if c.attach == 'face' and any(k in str(e) for k in RETREAT_ON):
            r = _retreat_face(pr, stop_kw, plate_check, web, str(e))
            if r is not None:
                return r, None
        return None, str(e)


def _solve_variant(R_ab, t_ab, pad_r, sec, web, stop_kw, plate_check, attach, vk,
                   fixed_spin=False):
    """EXO-966: the pair's shape variant `vk` (>= 1; past the last, the last), proposed with
    detours admitted and checked in full like the rule's own. With `fixed_spin`, module B must
    already stand at the spin this candidate needs (the chain spins it when it takes the
    variant, `sweepgen.solve_spins`)."""
    others = shape_variants(R_ab, t_ab, pad_r, sec, web, attach,
                            _default_label(R_ab, t_ab, pad_r, sec, web, stop_kw, plate_check,
                                           attach))
    if not others:
        return None, ('EXO-966: the pair has no shape but the rule\'s own link (variant %d '
                      'asked)' % vk)
    c = others[min(vk, len(others)) - 1]
    if fixed_spin:
        off = ((c.spin + 180.0) % 360.0) - 180.0
        if abs(off) > SPIN_TOL:
            return None, ('EXO-966 shape variant %d (%s): module B is placed %.6f deg off the '
                          'spin it needs' % (vk, c.label, off))
    c.allow_detour = True
    try:
        pr = _propose(c, (g.STATOR_PAD_R if c.attach == 'edge' else 0.0) + s.RIM_MARGIN)
    except ValueError as e:
        return None, 'EXO-966 shape variant %d (%s): %s' % (vk, c.label, e)
    finally:
        c.allow_detour = False
    pr['order'] = 0
    r, why = _check_proposal(pr, web, stop_kw, plate_check)
    if r is None:
        return None, 'EXO-966 shape variant %d (%s): %s' % (vk, c.label, why)
    r['landing_tried'] = [(c.label, pr['fam'], pr['L'], None)]
    r['level_tried'] = [(c.label, pr['L'], None)]
    r['landing_taken_by'] = ('EXO-966 shape variant %d: %s' % (vk, r['tongue_why']))
    return r, None


def attachment_check(pad_r, sec):
    """EXO-526: what the two attachments need of the pad radius and the section, or a refusal
    by name. The section must be the pads' own thickness (flush with the rotor pad and the
    landing plate, both PAD_T); the link stop, r STOP_R_IN..pad_r under the pad, must reach
    STOP_OVERLAP_MIN into the module's joint stop annulus, r JOINT_STOP_R_IN..MODULE_R, or the
    joint has no stop."""
    if abs(sec.depth - g.PAD_T) > 1e-9 or abs(sec.depth - g.ROTOR_PAD_T) > 1e-9:
        # EXO-578 (Codex EXO-574): read the ROTOR pad's own thickness too - a variant build
        # with ROTOR_PAD_T 9 let an 8 mm ribbon end at z 8 against a pad ending at z 9
        raise ValueError('the section is %.3f mm deep, the rotor pad %.1f and the landing plate '
                         '%.1f: the link would not be flush with both (EXO-526)'
                         % (sec.depth, g.ROTOR_PAD_T, g.PAD_T))
    ov = min(pad_r, g.MODULE_R) - max(g.STOP_R_IN, g.JOINT_STOP_R_IN)
    if ov < STOP_OVERLAP_MIN - 1e-9:
        raise ValueError('the r %.2f rotor pad carries a link stop that reaches %.3f mm into the '
                         'joint stop (r %.2f..%.1f), need %.1f: the joint would have no stop '
                         '(EXO-526)' % (pad_r, ov, g.JOINT_STOP_R_IN, g.MODULE_R,
                                        STOP_OVERLAP_MIN))


def _retreat_face(pr, stop_kw, plate_check, web, why0):
    """EXO-526: a FACE proposal whose shortest-spine vertex fails against module B (the link or
    its collar) is stepped into its vertex interval, RETREAT_STEPS mm at a time, and the first
    vertex that passes every check is taken (the interval's other end is the last). None if
    none does. The pick at the interval's end is the closed form; this is a 1-D search."""
    c = pr['cand']
    in_r = s.RIM_MARGIN
    try:
        for step in RETREAT_STEPS:
            c.retreat = step
            try:
                q = _propose(c, in_r)
            except ValueError:
                return None
            q['order'] = pr['order']
            try:
                r = _finish(q, stop_kw, plate_check, _land(q, web))
            except ValueError:
                continue
            r['_order'] = pr['order']
            r['retreat'] = step
            r['retreat_why'] = why0
            return r
        return None
    finally:
        c.retreat = 0.0


def _solve(R_ab, t_ab, pad_r, sec, web, stop_kw, plate_check, attach, fixed_spin=False):
    """Propose every candidate in closed form, rank, check in rank order. (route, None) or
    (None, why). `fixed_spin`: module B is already placed, so only candidates whose encoder
    rule needs no further spin are proposed - before ranking (EXO-526)."""
    tried, props, seen = [], [], set()
    order = 0
    parallel = plate_axis(R_ab)[1]
    for att in ATTACH:
        if att not in attach:
            continue
        modes = ('common',) if att == 'face' or parallel else ('common', 'toward')
        for mode, usign, sigma, kappa in ((md, us, sg, kp) for md in modes for us in USIGNS
                                          for sg in SIGMAS for kp in KAPPAS):
            c = _Cand(R_ab, t_ab, pad_r, sec, web, att, sigma, kappa, usign, mode)
            k = c.key()
            if k in seen:
                continue
            seen.add(k)
            if fixed_spin:
                off = ((c.spin + 180.0) % 360.0) - 180.0
                if abs(off) > SPIN_TOL:
                    tried.append((c.label, '-', None, 'not proposed: module B is placed %.6f '
                                  'deg off the spin this candidate needs' % off))
                    continue
            in_r = (g.STATOR_PAD_R if att == 'edge' else 0.0) + s.RIM_MARGIN
            try:
                pr = _propose(c, in_r)
                pr['order'] = order
                props.append(pr)
            except ValueError as e:
                tried.append((c.label, '-', None, 'refused: %s' % e))
            order += 1
    done = {}

    def full(pr):
        """Every solid check of one proposal, once: (route, None) or (None, why)."""
        if id(pr) in done:
            return done[id(pr)]
        c = pr['cand']
        try:
            q = pr
            if c.attach == 'edge':
                # the disk radius first (the opening's bulge), then the bend must end outside
                # it; re-proposed if the disk grew past the STATOR_PAD_R the proposal assumed
                q['y_wall'] = g.STATOR_PAD_R + s.RIM_MARGIN + EDGE_TONGUE
                land = _land(q, web)
                if land[0] > g.STATOR_PAD_R + 1e-9:
                    q2 = _propose(c, land[0] + s.RIM_MARGIN)
                    q2['order'] = q['order']
                    q = q2
                q['y_wall'] = min(land[0] + s.RIM_MARGIN + EDGE_TONGUE, _edge_leave(q))
                land = _land(q, web)
            else:
                land = _land(q, web)
            r = _finish(q, stop_kw, plate_check, land)
            r['_order'] = pr['order']
            done[id(pr)] = (r, None)
        except ValueError as e:
            done[id(pr)] = (None, str(e))
            if c.attach == 'face' and any(k in str(e) for k in RETREAT_ON):
                r = _retreat_face(pr, stop_kw, plate_check, web, str(e))
                if r is not None:
                    done[id(pr)] = (r, None)
        return done[id(pr)]

    # 1. the SHORTEST feasible link: proposals in spine order, checked in full until one passes
    by_spine = sorted(props, key=lambda pr: (round(pr['spine'], 6), pr['order']))
    shortest = None
    for pr in by_spine:
        if full(pr)[0] is not None:
            shortest = full(pr)[0]['spine']
            break
    route, taken = None, None
    if shortest is not None:
        # 2. EXO-526: the COMPLETE routes within SPINE_SLACK of it are all checked and ranked
        # on their own numbers: largest actual bend, net bend, number of bends, roll, spine
        limit = shortest + SPINE_SLACK
        done_ok = []
        for pr in props:
            if pr['spine'] <= limit + 1e-9:
                r, _why = full(pr)
                if r is not None and r['spine'] <= limit + 1e-9:
                    done_ok.append((r['rank'] + (pr['order'],), pr, r))
        done_ok.sort(key=lambda x: x[0])
        route, taken = done_ok[0][2], done_ok[0][1]
    for pr in sorted(props, key=lambda pr: pr['rank'] + (pr['order'],)):
        c = pr['cand']
        if route is not None and pr is taken:
            tried.append((c.label, pr['fam'], pr['L'], None))
        elif id(pr) in done and done[id(pr)][0] is None:
            tried.append((c.label, pr['fam'], pr['L'], 'refused: %s' % done[id(pr)][1]))
        elif route is not None and pr['spine'] > shortest + SPINE_SLACK + 1e-9:
            tried.append((c.label, pr['fam'], pr['L'], 'not taken: its spine %.1f mm is more than '
                          '%.0f mm over the shortest feasible link\'s %.1f'
                          % (pr['spine'], SPINE_SLACK, shortest)))
        elif id(pr) in done:
            tried.append((c.label, pr['fam'], pr['L'], 'passes, ranked below the link taken'))
        else:
            tried.append((c.label, pr['fam'], pr['L'], 'not checked: longer than the slack'))
    if route is None:
        return None, ('EXO-481 general pair (axes %.3f deg apart): no candidate routes: %s'
                      % (plate_axis(R_ab)[3], '; '.join('%s: %s' % (lb, e)
                                                        for lb, _f, _L, e in tried)))
    route['landing_tried'] = list(tried)
    route['level_tried'] = [(lb, L, e) for lb, f, L, e in tried]
    route['landing_taken_by'] = route['tongue_why']
    return route, None


def spin_check(R_ab, t_ab, pad_r, width, **kw):
    """`sweepgen.spin_check` for a general pair: every candidate is sized at its own encoder
    spin; returns (route, fit) with fit['spin'] = module B's turn about its own axis, in the
    keys the square path returns."""
    kw = dict(kw)
    kw.pop('quarter', None)
    kw.pop('tol', None)
    route = general_route(R_ab, t_ab, pad_r, width, spin_free=True, **kw)
    rings = route['rings']
    fit = {
        'spin': round(route['spin_deg'], 6), 'arrival_sign': route['kappa'],
        'residual_deg': route['spin_residual_deg'], 'axial': t_ab[2], 'pad_plane_z': Z0,
        'tongue_deg': 0.0, 'tongue_solved_deg': 0.0, 'spin_snap_deg': 0.0,
        'why': ('EXO-481/150: +Y (the encoder side) runs %s, in the bend plane (%s, axes '
                '%.3f deg apart, bend %+.3f deg)'
                % ('ALONG THE TONGUE' if route['attach'] == 'face' else 'AWAY FROM THE LINK',
                   route['candidate'], route['axis_angle_deg'], route['e_deg'])),
        'encoder_link_deg': (math.degrees(math.atan2(route['x_off'], route['y_land']))
                             if route['attach'] == 'face' else 180.0),
        'margin': min(h['ring'] for h in rings if h['pad'] == 'stator'),
        'rotor_ring': min(h['ring'] for h in rings if h['pad'] == 'rotor'),
        'web': route['cut_web'], 'path': s.path_length(route), 'drop': route['drop'],
        'y_land': route['y_land'], 'x_off': route['x_off'], 'cut_reach': route['cut_reach'],
        'landing': route['landing'], 'cut_gap': route['cut_gap'], 'act_gap': route['act_gap'],
        'act_part': route['act_gap_part'], 'act_collar_gap': route['act_collar_gap'],
        'land_r': route['land_r'], 'spin_walk': [], 'general': True,
    }
    return route, fit


def describe(route):
    """`sweepgen.describe` for a general route."""
    b = route
    out = ['link %.0f x %.1f mm (%s section), %d path segments'
           % (b['width'], b['thickness'], b['section'].kind, len(b['path'])),
           'EXO-481 general pair: axes %.3f deg apart%s; %s entry, candidate %s, family %s'
           % (b['axis_angle_deg'], ' (snapped parallel, %.2e rad)' % b['snap_rad']
              if b['parallel'] else '', b['attach'].upper(), b['candidate'], b['family'])]
    if b['bend_vertex'] is not None:
        out.append('one bend %+.3f deg about the plates\' common line, r %.1f, arc from s %.3f; '
                   'vertex at s %.3f, %.3f mm on to the plate %s'
                   % (b['bend_e_deg'], b['bend_r'], b['bend_s'], b['bend_vertex'][0],
                      b['bend_b'], 'mid-plane' if b['attach'] == 'face' else 'centre'))
    else:
        out.append('no bend: the link runs in the plate\'s plane direction')
    out.append('u: %s; the side route is bound by: %s' % (b['u_why'],
                                                        ', '.join(b['station_bound']) or '-'))
    if b['plan_alpha_deg']:
        out.append('plan turn %.2f deg, r %.1f, s %.2f -> %.2f (%+.2f mm of the %+.2f mm lateral '
                   'offset)' % (b['plan_alpha_deg'], b['plan_r'], b['plan_s_in'],
                                b['plan_s_out'], b['w_route'], b['w_off']))
    else:
        out.append('no plan turn (lateral offset %.3f mm; %s)' % (b['w_off'], b['offset_taken_by']))
    out.append('level change: %s' % b['level_taken_by'])
    if b['side_theta_deg']:
        out.append('side S %+.2f mm at %.2f deg, r %.1f, riser %.2f mm, s %.2f -> %.2f'
                   % (b['side_drop'], b['side_theta_deg'], b['side_r'], b['side_mid'],
                      b['side_s'][0], b['side_s'][1]))
    out.append('landing: %s' % b['tongue_why'])
    for ln, f, L, e in b['landing_tried']:
        out.append('  %-14s %-10s %s' % (ln, f, 'route %.3f mm long' % L if e is None
                                         else ('%.3f mm, ' % L if L else '') + e))
    if b['attach'] == 'face':
        out.append('tongue %.2f mm wide, reaching %.2f mm from the plate axis (the link lands '
                   '%.2f mm out, x off %.3f), cutout web %.3f mm (true planar gap %.3f), '
                   'buried %.1f mm' % (2.0 * b['tongue_half_w'], b['y_end'], b['y_land'],
                                       b['x_off'], b['cut_web'], b['cut_gap'], b['bury']))
    else:
        out.append('strip %.2f mm wide drawn %.2f mm out from the plate centre (x off %.3f); '
                   'the thinnest plate round the actuator opening %.3f mm (need %.1f)'
                   % (2.0 * b['tongue_half_w'], b['y_end'], b['x_off'], b['act_web_min'],
                      s.LAND_WEB))
    out.append('landing plate disk r %.4f (%s)' % (b['land_r'], 'not grown'
                                                    if len(b['land_r_walk']) == 1 else
                                                    'grown from r %.1f for the opening, EXO-186'
                                                    % g.STATOR_PAD_R))
    out.append('module B spun %.6f deg (+Y %s, residual %.2e deg); rotor pad to module B %.3f '
               'mm; link to module B %.3f mm%s; plate vs module A margin %s'
               % (b['spin_deg'], 'along the tongue' if b['attach'] == 'face'
                  else 'away from the link', b['spin_residual_deg'], b['rotor_join_gap'],
                  b['clearance_b'], '' if b['clearance_b_collar'] is None
                  else ' (collar %.3f)' % b['clearance_b_collar'],
                  'n/a' if b['clearance_plate_margin'] is None
                  else '%+.3f mm (%s)' % (b['clearance_plate_margin'],
                                          b['clearance_plate_what'])))
    out.append('actuator: nearest BODY the %s %.3f mm from the XL330 (need %.1f)%s; cable exit '
               'along +Y below the plate: %s; screwdriver paths r %.1f x %.0f mm over the '
               'inserts: clear (plan check)'
               % (b['act_gap_part'], b['act_gap'], g.MIN_CLEARANCE,
                  '' if b['act_collar_gap'] is None else ', collar %.3f' % b['act_collar_gap'],
                  'nothing there' if b['cable_exit'] is None
                  else '%.3f mm to the %s' % (b['cable_exit'], b['cable_exit_part']),
                  DRIVER_R, DRIVER_L))
    rings = b['rings']
    out.append('smallest flat ring: rotor %.3f mm, stator %.3f mm (need %.1f); twist rate 0 '
               '(bound %.4f rad/mm)'
               % (min(h['ring'] for h in rings if h['pad'] == 'rotor'),
                  min(h['ring'] for h in rings if h['pad'] == 'stator'), g.HOLE_FLAT_RING,
                  b['twist_rate_max']))
    if b['clearance_a'] is not None:
        out.append('nearest approach to axis A below z %.1f: %.2f mm (r %.1f + %.1f needed)'
                   % (s.CLEAR_Z, b['clearance_a'], s.CLEAR_R, g.MIN_CLEARANCE))
    return out
