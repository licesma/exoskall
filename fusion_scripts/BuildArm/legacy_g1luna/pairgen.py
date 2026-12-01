"""EXO-481: the GENERAL PAIR SOLVER. One link route for ANY angle between two consecutive
joint axes, 0 to 180 deg, any offset. Pure Python, no Fusion.

ATTACHMENT FRAMES (the joint module fixes them; the joint-axis angle only enters through them)
  rotor end   the link leaves the rotor pad of joint N IN THE PAD PLANE, flush with both pad
              faces: centre line at z_A = PAD_T / 2, section depth along z_A.
  stator end, one of two (Esteban, 2026-11-30: both allowed, the solver picks by rule):
    FACE      it enters the landing plate under the stator of joint N+1 ALONG THE PLATE
              NORMAL and dies BURY inside it; its footprint lies on a tongue outside the
              actuator opening by LAND_WEB (EXO-144, what every G1 / Luna link does).
    EDGE      it enters the plate disk FROM ITS RIM IN THE PLATE'S OWN PLANE, flush, the way
              it leaves the rotor pad, and runs to the plate centre; it comes in on the side
              away from the connectors (module +Y faces away from it), so the actuator
              opening, the connector side and the three insert seats stay plate.

CONSTRUCTION. The pad plane and the plate plane meet along a line of direction w ~ z_A x z_B.
A flat link turns from lying in the pad plane to EITHER attachment with ONE bend about an axis
parallel to that line, and no twist: the width axis is w all the way, so the section frame is
the parallel-transported one and the twist rate is 0. So the route is:
  plan  in the pad plane, the existing single plan turn onto the SIDE PLANE w = w_route (or,
        face entry only, the plate's tongue takes the lateral offset), unchanged;
  side  in the side plane (u, z_A): an optional level change S (the existing primitive, net
        turn 0), ONE bend about w and the straight into the plate. The bend is e (the
        elevation of the plate normal over the pad plane) for FACE entry and e -/+ 90 deg for
        EDGE entry. Square pair: face 0, edge 90. Parallel pair: face 90, edge 0 - a flat
        plate, with a step S when the two planes are not coincident.
For parallel axes w is not fixed by the pair; u is taken along the line from axis A to axis B
in plan, which makes the lateral offset 0. Otherwise u is fixed up to its sense, and both
senses are sized; a link never ends behind axis A along u (it departs toward where it
lands). The bend may exceed
90 deg (a pair a degree off parallel needs 91), up to BEND_MAX_DEG, but the link may never
come back over its own rotor pad.

SOLVE (closed form in the side plane; C = the plate centre, p = -sin(e) u + cos(e) z_A the
plate's trace, V = (a, z0 + delta) the bend vertex):
  face  y = kappa [(C_s - a) sin e + (z0 + delta - C_z) cos e]  >= y_min   (tongue reach)
        b = (C_s - a) cos e + (C_z - z0 - delta) sin e           >= b_min   (leg into plate)
        both linear in a: the feasible vertices are an interval; the link takes the end with
        the shortest spine (centre line + tongue reach, also linear in a), which for
        |e| <= 90 deg is the shortest tongue (|sin e| >= 1 - cos e).
  edge  V is where the line z = z0 + delta meets the plate's mid line, so a and b follow from
        delta; the arc must start past the pad flat and end RIM_MARGIN outside the disk.
RULE (deterministic): first the shortest feasible link (proposals checked IN FULL in order of
spine, centre line plus tongue reach); then, among the proposals whose spine is within
SPINE_SLACK of it, lexicographically: the smallest bend angle (this is what picks face for
near-square and edge for near-parallel pairs), the fewest bends (no level change when the lone
bend lands), the smallest |delta|, the shortest spine, the candidate order - checked in full
in that order, the first that passes is the link. Every refusal is carried by name.

SECTION. `Section` is a setting (Esteban, 2026-11-30): the route, the bend radius rule, the
twist bound and every clearance read its width and depth; the default stays the flat
52 x 8 ribbon (RIBBON_W_DERIVED x RIBBON_T).

Module B's spin is the EXO-150 encoder rule in this frame: face entry +Y along the tongue,
edge entry +Y away from the link; both lie in the side plane, so EXO-186's quarter-turn snap
is 0 by construction.

NOT done here (refused by name, never drawn): a rotor pad that fouls module B (the EXO-181
chord is solved for square pairs only), the angled landing (EXO-176), the lateral / split
level change (EXO-158), an edge entry with a lateral offset the plan turn cannot take.
"""
import math

from . import armgen as g
from . import sweepgen as s


# ---------------- defaults (stated, not measured) ----------------
AXIS_TOL = s.AXIS_SQUARE_MAX    # rad; within this of parallel the plate normal is SNAPPED onto
                                # +/- z_A, the same tolerance and EXO-63 rule as the square snap
ROUTE_REACH_MAX = 1000.0        # mm; no bend vertex further out along u than this
DELTA_STEP = 0.25               # mm; a level change is scanned at this step ...
DELTA_MAX = 300.0               # ... up to this ...
DELTA_TOL = 1e-4                # ... and the first crossing bisected to this
PUSH_STEP = 0.1                 # mm; as sweepgen._flat_station pushes the level change out
PUSH_MAX = 600                  # pushes before refusing (60 mm)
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
DRIVER_R = 3.5                  # mm; the screwdriver path over each insert, from the free face
DRIVER_L = 30.0                 # mm; ... this far out (plan check only, see EXO-481)
TWIST_STRAIN_MAX = 0.01         # a twisted section's outer fibre may lengthen 1 % at most
SPIN_TOL = 1e-5                 # deg; a route sized for a placed module must need no spin
SPINE_SLACK = 100.0             # mm; the rule prefers the smaller bend only among links whose
                                # spine is within this of the shortest feasible link's (without
                                # it, a smaller bend could cost an 11x detour, EXO-481 sweep)
DETOUR_FACTOR, DETOUR_ADD = 3.0, 150.0   # a spine longer than 3 x the pad-to-plate distance
                                # + 150 mm is refused as a detour, not drawn (defaults)
SNAP_RHO = 100.0                # mm; how far out the snap's tilt is bounded for the web and rings

ATTACH = ('face', 'edge')
SIGMAS = (1, -1)                # the plate normal's sense (face: which face it enters)
KAPPAS = (1, -1)                # the tongue side (face) or the travel sense (edge)
USIGNS = (1, -1)                # the departure sense along the side plane's line
BEND_MAX_DEG = 179.5            # a bend this close to a half turn has no usable arc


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
    """The plate normal the route is built on: the true z_B, or z_B SNAPPED onto +/- z_A when
    the two axes are within AXIS_TOL of parallel. Returns (z_plate, parallel, snap_rad,
    axis_angle_deg)."""
    zb = [R_ab[i][2] for i in range(3)]
    ip = math.hypot(zb[0], zb[1])
    ang = math.degrees(math.acos(max(-1.0, min(1.0, zb[2]))))
    if ip <= math.sin(AXIS_TOL):
        return [0.0, 0.0, 1.0 if zb[2] > 0 else -1.0], True, math.asin(min(1.0, ip)), ang
    return list(zb), False, 0.0, ang


def side_frame(t_ab, zp, parallel, sigma, usign=1):
    """u, w, e and the plate trace p for the plate normal sense `sigma` (t1 = sigma * zp) and
    the departure sense `usign` along the side plane's own line. e is the signed bend from u
    to t1 in the side plane, anywhere in (-180, 180) deg."""
    t1 = _v(zp, sigma)
    if parallel:
        h = math.hypot(t_ab[0], t_ab[1])
        if h < 1e-6:
            u, why = [1.0, 0.0, 0.0], ('DEFAULT +x_A: axis B stands on axis A, so no in-plane '
                                       'direction is preferred')
        else:
            u, why = [t_ab[0] / h, t_ab[1] / h, 0.0], ('parallel axes leave the bend line '
                                                       'free: u points at axis B in plan')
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
    """Distance (mm) from a point in a module's own frame to its solid of revolution."""
    rho = math.hypot(q[0], q[1])
    best = None
    for z0, z1, rr in bands:
        dz = z0 - q[2] if q[2] < z0 else (q[2] - z1 if q[2] > z1 else 0.0)
        v = math.hypot(dz, max(rho - rr, 0.0))
        if best is None or v < best:
            best = v
    return best


def section_points(segs, sec, step=0.5, wstep=WIDTH_STEP, grow_fn=None, skip_fn=None):
    """The section PERIMETER walked along the centre line, as (grown, (s, w, z)). The frame is
    sweepgen's `_seg_frame` (width axis kept square to the side plane), which for these routes
    IS the transported frame. `grow_fn(p)` > 0 grows the section there; `skip_fn(q)` drops a
    point (the part of an edge-entry link that is the plate)."""
    out = []
    ring = sec.perimeter(wstep)
    for sg in segs:
        for p in s._sample(sg, step):
            d, n = s._seg_frame(sg, p)
            wd = g.cross(d, n)
            gr = grow_fn(p) if grow_fn else 0.0
            h_t, h_w = sec.half_t + gr, sec.half_w + gr
            for kt, kw in ring:
                q = tuple(p[i] + n[i] * h_t * kt + wd[i] * h_w * kw for i in range(3))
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
    x = min(xs)
    while x <= max(xs):
        y = min(ys)
        while y <= max(ys):
            if s._inside_poly((x, y), poly):
                flat.append((x, y))
            y += grid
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
        if pa[2] < s.CLEAR_Z:
            m = math.hypot(pa[0], pa[1]) - (s.CLEAR_R + g.MIN_CLEARANCE)
            if worst is None or m < worst[0]:
                worst = (m, pa, 'module A below z %.1f' % s.CLEAR_Z)
    return (worst if worst is not None else (None, None, None)), pts


def rotor_driver_access(pts_a):
    """EXO-481 plan check: the screwdriver path over each rotor pad M3 hole - a DRIVER_R
    cylinder on the hole axis from the pad's outer face DRIVER_L up - holds none of these
    points (frame A). Returns (worst intrusion, hole angle) or (None, None)."""
    worst = None
    z0 = g.ROTOR_PAD_T + 1e-6
    for a in g.ROTOR_HOLE_ANGLES:
        hx = g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a))
        hy = g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a))
        for p in pts_a:
            if z0 < p[2] <= g.ROTOR_PAD_T + DRIVER_L:
                r = math.hypot(p[0] - hx, p[1] - hy)
                if r < DRIVER_R and (worst is None or DRIVER_R - r > worst[0]):
                    worst = (DRIVER_R - r, a)
    return worst if worst is not None else (None, None)


def _plate_frame_pt(num, R_t, p_swz):
    pa = _swz_a(num['u'], num['w'], p_swz)
    d = [pa[i] - num['t_ab'][i] for i in range(3)]
    return tuple(g.dot(d, [R_t[i][k] for i in range(3)]) for k in range(3))


def in_plate_fn(num, R_t, flange, eps=1e-6):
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


def ribbon_vs_own_plate(num, R_t, flange, segs, sec, skip_last):
    """Does the link run through its OWN landing plate anywhere but where it joins it? For a
    face entry the last segment (the straight into the plate) is skipped; for an edge entry
    the points inside the outline AT the plate's own level are the plate. Returns (depth,
    point) or (None, None)."""
    poly = _poly(flange)
    worst = None
    for _g, p in section_points(segs[:-1] if skip_last else segs, sec, step=1.0, wstep=4.0):
        x, y, z = _plate_frame_pt(num, R_t, p)
        if ZETA_FREE + 1e-6 < z < g.STATOR_UNDERSIDE_Z - 1e-6 and s._inside_poly((x, y), poly):
            if not skip_last:
                continue        # edge entry: coplanar with the plate IS the plate
            dep = min(z - ZETA_FREE, g.STATOR_UNDERSIDE_Z - z)
            if worst is None or dep > worst[0]:
                worst = (dep, p)
    return worst if worst is not None else (None, None)


def driver_access(num, pts):
    """EXO-481 plan check: the screwdriver path over each stator insert - a DRIVER_R cylinder
    on the hole axis from the plate's free face DRIVER_L out - holds none of the link's
    points. Returns (worst intrusion depth, insert angle) or (None, None)."""
    worst = None
    qs = [q for q in (s._to_b(num, _swz_a(num['u'], num['w'], p)) for p in pts)
          if ZETA_FREE - DRIVER_L <= q[2] < ZETA_FREE - 1e-6
          and math.hypot(q[0], q[1]) < g.INSERT_RADIUS + DRIVER_R]
    for a in g.INSERT_ANGLES:
        hx = g.INSERT_RADIUS * math.cos(math.radians(a))
        hy = g.INSERT_RADIUS * math.sin(math.radians(a))
        for q in qs:
            r = math.hypot(q[0] - hx, q[1] - hy)
            if r < DRIVER_R and (worst is None or DRIVER_R - r > worst[0]):
                worst = (DRIVER_R - r, a)
    return worst if worst is not None else (None, None)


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

    def __init__(self, R_ab, t_ab, pad_r, sec, web, attach, sigma, kappa, usign=1):
        self.attach, self.sigma, self.kappa, self.usign = attach, sigma, kappa, usign
        self.pad_r, self.sec, self.web = pad_r, sec, web
        zp, self.parallel, self.snap, self.axis_deg = plate_axis(R_ab)
        self.zp = zp
        t1, self.u, self.w, e_face, p, self.u_why = side_frame(t_ab, zp, self.parallel, sigma,
                                                               usign)
        self.p = p
        if attach == 'face':
            self.t_end = t1                         # along the plate normal
            self.y_t = _v(p, kappa)                 # the tongue
            self.e = e_face
        else:
            self.t_end = _v(p, kappa)               # in the plate plane, toward the centre
            self.y_t = _v(self.t_end, -1.0)         # the strip runs out toward the link
            self.e = math.atan2(self.t_end[2], g.dot(self.t_end, self.u))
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
        # EXO-63's snap draws the plate square to the SNAPPED axis while the opening and the
        # inserts are cut in the true frame B: at the plate's mid-plane the two are offset by
        # |Z_MID| |z_B - z_plate| (0.149 mm at 0.3 deg). Every web and ring bar is held that
        # much higher, so what is built keeps its full LAND_WEB and HOLE_FLAT_RING.
        zb_true = [R_ab[i][2] for i in range(3)]
        dz = math.sqrt(sum((zb_true[i] - zp[i]) ** 2 for i in range(3)))
        # the shift of the centre, plus the tilt's second-order shift out to SNAP_RHO
        self.snap_off = abs(Z_MID) * dz + SNAP_RHO * (dz * dz / 2.0)
        self.web_eff = web + self.snap_off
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
        self.label = '%s %s%s/%s' % (attach, 'u+ ' if usign > 0 else 'u- ',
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
        """A duplicate of another candidate has the same u, end direction and tongue."""
        return tuple(round(v, 9) for v in (self.u + self.t_end + self.y_t)) + (self.attach,)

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

    def _side_face(self, s_lo):
        th = self.r_side * self.tan_h
        lo, hi, why = station(self.e, self.C_s, self.C_z, self.kappa, self.y_min, self.b_min,
                              Z0, s_lo + th)
        if lo <= hi:
            a = self.pick(lo, hi)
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
        return 'level+bend', self.pick(l3, h3), d, s_lo, True, w3

    def _edge_vertex(self, z_lev):
        """EDGE entry: where the line z = z_lev meets the plate's mid line. (a, b)."""
        ts, tz = g.dot(self.t_end, self.u), self.t_end[2]
        lam = (z_lev - self.C_z) / tz
        return self.C_s + lam * ts, -lam

    def _side_edge(self, s_lo, in_r):
        th = self.r_side * self.tan_h
        if abs(self.e) < 1e-9:
            # the link already runs in the plate's plane direction: a flat plate if the two
            # planes coincide, else ONE step (the level change) between the pad and the rim
            delta = self.C_z - Z0
            room = (self.C_s - in_r) - s_lo
            if abs(delta) < 1e-9:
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
    """The centre line: sweepgen's `centre_line` for the plan turn and the level change (the
    existing primitives, unchanged) up to the bend's arc, then the bend about w and the
    straight into the plate. Returns (segs, nums, end point (s, w, z))."""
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
                    first_out = s_b if fam == 'step' else c.C_s - in_r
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
                segs, nums, E = _segments(c, alpha, w_route, s_b, delta, a, fam)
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
            if L + y_land > DETOUR_FACTOR * reach + DETOUR_ADD:
                raise ValueError('a %.0f mm detour for plates %.0f mm apart (more than %.0f x + '
                                 '%.0f mm)' % (L + y_land, reach, DETOUR_FACTOR, DETOUR_ADD))
            return {'cand': c, 'fam': fam, 'a': a, 'delta': delta, 's_b': s_b, 'alpha': alpha,
                    'w_route': w_route, 'why_off': why_off, 'bind': bind, 'segs': segs,
                    'nums': nums, 'E': E, 'L': L, 'spine': L + y_land,
                    'rank': (round(net, 6), _n_bends(fam), round(abs(delta), 6),
                             round(L + y_land, 6))}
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
    E_a = _swz_a(c.u, c.w, E)
    dE = [E_a[i] - c.C[i] for i in range(3)]
    if abs(g.dot(dE, c.zp)) > 1e-6:
        raise ValueError('internal: the route ends %.3e mm off the plate mid-plane'
                         % g.dot(dE, c.zp))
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
                      'plate\'s own plane, flush, %s, and runs to the plate centre; module +Y '
                      'faces away from it' % ('with no bend' if pr['fam'] in ('flat', 'step')
                                              else 'after one %+.3f deg bend'
                                              % math.degrees(c.e)))
    in_plate = in_plate_fn(num, c.R_t, flange) if c.attach == 'edge' else None
    clear_a, at_a = s._body_radial_clearance(segs, pr['w_route'], half_w, half_t)
    if clear_a is not None and clear_a < s.CLEAR_R + g.MIN_CLEARANCE - 1e-9:
        raise ValueError('the link comes %.2f mm from axis A below the pad' % clear_a)
    (m_p, at_p, what_p), plate_pa = plate_vs_a(num, c.R_t, flange, c.pad_r)
    if m_p is not None and m_p < -1e-9:
        raise ValueError('the landing plate comes %.3f mm inside %s (+%.1f) at A (%.2f, %.2f, '
                         '%.2f)' % (-m_p, what_p, g.MIN_CLEARANCE, at_p[0], at_p[1], at_p[2]))
    pts = [q for _g, q in section_points(segs, sec, skip_fn=in_plate)]
    clear_b, at_b = module_b_gap(num, pts)
    if clear_b is not None and clear_b < g.MIN_CLEARANCE - 1e-9:
        raise ValueError('the link comes %.3f mm from module B\'s body (need %.1f)'
                         % (clear_b, g.MIN_CLEARANCE))
    clear_c, at_c = None, None
    if c.attach == 'face':
        def depth(p):
            pa = _swz_a(c.u, c.w, p)
            return g.dot([pa[i] - c.near_pt[i] for i in range(3)], c.t_end)
        cpts = section_points(segs, sec, grow_fn=lambda p: s.ELBOW_R_IN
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
    own, _at_own = ribbon_vs_own_plate(num, c.R_t, flange, segs, sec, c.attach == 'face')
    if own is not None:
        raise ValueError('the link runs %.3f mm into its own landing plate before it joins it'
                         % own)
    # the link never comes back over its own rotor pad: off the pad plane, nothing of it is
    # within the rim margin of axis A in plan (the pad's top stays open, EXO-481)
    back = None
    for sg in segs:
        ends = (sg[1], sg[2]) if sg[0] == 'line' else (sg[1], sg[2], sg[3])
        if all(abs(q[2] - Z0) < 1e-9 for q in ends):
            continue                      # in the pad plane: the departure and the plan turn
        for _g, q in section_points([sg], sec, step=1.0, wstep=4.0):
            r = math.hypot(*_swz_a(c.u, c.w, q)[:2])
            if back is None or r < back:
                back = r
    if back is not None and back < c.pad_r + s.RIM_MARGIN - 1e-6:
        raise ValueError('the link comes back over its own rotor pad, %.3f mm from axis A in '
                         'plan (need %.1f + %.1f)' % (back, c.pad_r, s.RIM_MARGIN))
    rdrv, rdrv_at = rotor_driver_access(plate_pa + [_swz_a(c.u, c.w, q) for q in pts])
    if rdrv is not None:
        raise ValueError('the link stands %.3f mm inside the screwdriver path (r %.1f, %.0f mm '
                         'up) over the rotor pad hole at %.0f deg' % (rdrv, DRIVER_R, DRIVER_L,
                                                                     rdrv_at))
    drv, drv_at = driver_access(num, pts)
    if drv is not None:
        raise ValueError('the link stands %.3f mm inside the screwdriver path (r %.1f, %.0f mm '
                         'out) over the insert at %.0f deg' % (drv, DRIVER_R, DRIVER_L, drv_at))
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
        'rank': pr['rank'], 'twist_rate': 0.0, 'twist_rate_max': sec.twist_rate_max(),
        'driver_r': DRIVER_R, 'driver_l': DRIVER_L, 'in_plate': in_plate,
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
                  spin_free=False, section=None, attach=ATTACH, **_ignored):
    """Size the general route for one pair (see the module docstring for the rule).

    `spin_free` False (what `sweepgen.sweep_route` passes): module B is already placed, so the
    chosen route must need no further spin, or it is refused by name (it would be drawn
    against an actuator that is not where it is). `spin_check` passes True and applies the
    spin. `attach` restricts the stator attachments (tests). Raises ValueError naming every
    candidate's refusal."""
    sec = section if section is not None else Section(width, s.RIBBON_T if thickness is None
                                                      else thickness)
    web = s.LAND_WEB if web is None else web
    stop_kw = {'stop_angle': stop_angle, 'stop_half': stop_half, 'stop_h': stop_h,
               'stop_why': stop_why}
    mk = _memo_key(R_ab, t_ab, pad_r, sec, web, dict(stop_kw, plate_check=plate_check,
                                                     attach=tuple(attach)))
    hit = _MEMO.get(mk)
    if hit is None:
        hit = _solve(R_ab, t_ab, pad_r, sec, web, stop_kw, plate_check, attach)
        if len(_MEMO) >= MEMO_MAX:
            _MEMO.clear()
        _MEMO[mk] = hit
    route, err = hit
    if route is None:
        raise ValueError(err)
    route = dict(route)
    if not spin_free:
        off = ((route['spin_deg'] + 180.0) % 360.0) - 180.0
        if abs(off) > SPIN_TOL:
            raise ValueError('EXO-481: module B sits %.6f deg off the spin this route needs '
                             '(%s); size it through spin_check' % (off, route['candidate']))
    return route


def _solve(R_ab, t_ab, pad_r, sec, web, stop_kw, plate_check, attach):
    """Propose every candidate in closed form, rank, check in rank order. (route, None) or
    (None, why)."""
    tried, props, seen = [], [], set()
    order = 0
    for att in ATTACH:
        if att not in attach:
            continue
        for usign, sigma, kappa in ((us, sg, kp) for us in USIGNS for sg in SIGMAS
                                    for kp in KAPPAS):
            c = _Cand(R_ab, t_ab, pad_r, sec, web, att, sigma, kappa, usign)
            k = c.key()
            if k in seen:
                continue
            seen.add(k)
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
            done[id(pr)] = (_finish(q, stop_kw, plate_check, land), None)
        except ValueError as e:
            done[id(pr)] = (None, str(e))
        return done[id(pr)]

    # 1. the SHORTEST feasible link: proposals in spine order, checked in full until one passes
    by_spine = sorted(props, key=lambda pr: (round(pr['spine'], 6), pr['order']))
    shortest = None
    for pr in by_spine:
        if full(pr)[0] is not None:
            shortest = pr
            break
    route = None
    if shortest is not None:
        # 2. the RULE among the links within SPINE_SLACK of it: smallest bend, fewest bends,
        # smallest level change, shortest spine. The shortest one is in the set and passes,
        # so this always ends with a link.
        limit = shortest['spine'] + SPINE_SLACK
        allowed = sorted([pr for pr in props if pr['spine'] <= limit + 1e-9],
                         key=lambda pr: pr['rank'] + (pr['order'],))
        for pr in allowed:
            r, _why = full(pr)
            if r is not None:
                route, taken = r, pr
                break
    for pr in sorted(props, key=lambda pr: pr['rank'] + (pr['order'],)):
        c = pr['cand']
        if route is not None and pr is taken:
            tried.append((c.label, pr['fam'], pr['L'], None))
        elif id(pr) in done and done[id(pr)][0] is None:
            tried.append((c.label, pr['fam'], pr['L'], 'refused: %s' % done[id(pr)][1]))
        elif route is not None and pr['spine'] > shortest['spine'] + SPINE_SLACK + 1e-9:
            tried.append((c.label, pr['fam'], pr['L'], 'not taken: its spine %.1f mm is more than '
                          '%.0f mm over the shortest feasible link\'s %.1f'
                          % (pr['spine'], SPINE_SLACK, shortest['spine'])))
        else:
            tried.append((c.label, pr['fam'], pr['L'], 'not checked: ranked below the link taken'))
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
