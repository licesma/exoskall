"""EXO-481: property test of the pair solver, with a checker that shares no code with it.

    python3 tools/pair_property_test.py            # full sweep (about 2000 cases, 15 min on 9)
    python3 tools/pair_property_test.py --quick    # a coarse sweep
    python3 tools/pair_property_test.py --jobs 4 --out /tmp/pairs.json
    python3 tools/pair_property_test.py --arm yam  # one arm: own FK + every planned link
    python3 tools/pair_property_test.py --arm yam --at '{"combo": {"Y1": 1}, "slides": {...}}'

What is swept, for each case `sweepgen.spin_check` (the solver the arm uses: the square
solver for square pairs, `pairgen` for every other) is asked for a link and the answer is
classified:
  PASS     a route came back and the independent checker below accepts every property;
  REFUSED  the solver refused, with its reason (acceptable);
  BAD      a route came back and the checker rejects it (a silent bad link: must be 0);
  ERROR    the solver or the checker raised anything but a refusal (a bug: must be 0).
  The command exits 1 on any BAD, ERROR, missed known-feasible case, missed must-pass case
  from outside the family, or impossible case not refused (EXO-526).

  1. FORWARD grid: the angle between the two axes 0..180 deg, the tilt's azimuth, the
     offset along axis A and across it. Cases whose two module bodies overlap are tagged
     (that is the slide solve's job, not the pair's) and reported apart.
  2. BACKWARD (known feasible): a valid link is BUILT first (face or edge entry, random
     bend, stations and landing with slack), checked, then module B is placed where that
     link lands and the link is hidden; the solver must find A valid link (recall).
  3. KNOWN IMPOSSIBLE: module B placed so that its body fouls the rotor pad itself; no link
     can exist, so the solver must refuse (a route here is BAD by construction).

THE CHECKER is written from the geometry alone: the URDF-free pair (R_ab, t_ab), the route's
centre line segments, its plate outline and the module dimensions from `armgen` (constants
only). It transports the section frame itself (rotation-minimising: a line keeps it, an arc
turns it about its own axis), samples the section with that frame, and measures every
clearance with its own distance functions. It does NOT call sweepgen, pairgen or any armgen
function.
"""
import json
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '_adsk_stub'))
sys.path.insert(0, os.path.join(HERE, '..', 'fusion_scripts', 'BuildArm'))

import armgen as G                 # noqa: E402  (constants only, in the checker)

# ---------------- module dimensions (inputs, from armgen's constants) ----------------
PAD_T = G.PAD_T
HALF = PAD_T / 2.0
Z_UNDER = G.STATOR_UNDERSIDE_Z                  # -24.5
Z_FREE = Z_UNDER - PAD_T                        # -32.5
Z_MID = Z_UNDER - PAD_T / 2.0                   # -28.5
MIN_CL = G.MIN_CLEARANCE
R_MOD = G.MODULE_R                              # 27
CLEAR_Z = G.MODULE_STOP_Z_TOP                   # -0.4
CLEAR_Z_BOTTOM = min(G.ACT_Z[0], G.MODULE_PROFILE[0][0]) - G.MIN_CLEARANCE   # EXO-578: finite
HOLE_R, RING = G.HOLE_R, G.HOLE_FLAT_RING
INS_R, INS_ANG = G.INSERT_RADIUS, G.INSERT_ANGLES
OPEN = (G.CUTOUT_X[0] - G.ACT_OPEN_MARGIN, G.CUTOUT_X[1] + G.ACT_OPEN_MARGIN,
        G.CUTOUT_Y[0] - G.ACT_OPEN_MARGIN, G.CUTOUT_Y[1] + G.ACT_OPEN_MARGIN)
XL330 = (G.CUTOUT_X[0], G.CUTOUT_X[1], G.CUTOUT_Y[0], G.CUTOUT_Y[1], G.ACT_Z[0], Z_UNDER)
# module B as a solid of revolution (its stator shell and rotor face, MODULE_PROFILE), plus
# the next link's rotor join on its rotor (r 26 over the stop block and the pad)
MOD_B = ((-24.501, -0.400, 27.001), (-0.400, 0.000, 18.000), (-3.6, 8.0, 26.0))
MOD_FULL = ((-35.000, -24.501, 26.101), (-24.501, -0.400, 27.001), (-0.400, 0.000, 18.000))
LAND_WEB, RIM_MARGIN, MIN_RUN, BEND_R, WALL_R_MIN = 3.0, 1.0, 1.0, 15.0, 5.0
DRIVER_R, DRIVER_L = 3.5, 30.0       # straight screwdriver path: REPORT ONLY (EXO-526)
HEAD_R, HEAD_H = G.ROTOR_CBORE_R, 3.0  # a screw head's envelope: O6.2, 3.0 over its seat
FLAT_TOL = 0.05                      # mm: a step or tilt under this is flat (the solver's rule)
MIN_SECTION_W = 10.0                 # EXO-608: the narrowest section the checker accepts (mm)
BEND_CAP_DEG = 135.0                 # EXO-578: no arc may turn more (the solver's stated default)
ELBOW_R_IN = 3.0                     # mm: the EXO-151/183 inside round where a face entry meets
                                     # its plate (the collar), a stated default
TOL = 1e-9


# ---------------- tiny linear algebra (own) ----------------
def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def add(a, b, k=1.0):
    return tuple(a[i] + k * b[i] for i in range(3))


def sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return tuple(x / n for x in a)


def angle(a, b):
    """The angle between two vectors, accurate near 0 (atan2, not acos)."""
    return math.atan2(norm(cross(a, b)), dot(a, b))


def rot(v, axis, ang):
    """Rodrigues."""
    k = unit(axis)
    c, s = math.cos(ang), math.sin(ang)
    kv = cross(k, v)
    kd = dot(k, v)
    return tuple(v[i] * c + kv[i] * s + k[i] * kd * (1 - c) for i in range(3))


def col(R, j):
    return (R[0][j], R[1][j], R[2][j])


def spin_z(R, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    x, y, z = col(R, 0), col(R, 1), col(R, 2)
    nx = tuple(c * x[i] + s * y[i] for i in range(3))
    ny = tuple(-s * x[i] + c * y[i] for i in range(3))
    return [[nx[i], ny[i], z[i]] for i in range(3)]


def to_frame(R, t, p):
    """A point of A in the frame (R columns, origin t)."""
    d = sub(p, t)
    return (dot(d, col(R, 0)), dot(d, col(R, 1)), dot(d, col(R, 2)))


# ---------------- 2D outline helpers (own) ----------------
def poly_of(segs, step=0.5):
    """A closed outline of ('line', a, b) / ('arc', p0, pm, p1, c, r) as a point list."""
    out = []
    for sg in segs:
        if sg[0] == 'line':
            a, b = sg[1], sg[2]
            n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
            out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                    for k in range(n)]
        else:
            _, p0, pm, p1, c, r = sg
            a0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
            am = math.atan2(pm[1] - c[1], pm[0] - c[0])
            a1 = math.atan2(p1[1] - c[1], p1[0] - c[0])
            span = (a1 - a0) % (2 * math.pi)
            if (am - a0) % (2 * math.pi) > span:          # clockwise
                span -= 2 * math.pi
            n = max(1, int(math.ceil(abs(span) * r / step)))
            out += [(c[0] + r * math.cos(a0 + span * k / n), c[1] + r * math.sin(a0 + span * k / n))
                    for k in range(n)]
    return out


def inside(pt, poly):
    x, y = pt
    c = False
    for i in range(len(poly)):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
        if (y0 > y) != (y1 > y) and x0 + (y - y0) * (x1 - x0) / (y1 - y0) > x:
            c = not c
    return c


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def poly_dist(p, poly):
    return min(seg_dist(p, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def outline_dist(p, segs):
    """Exact distance from p to an outline of ('line', a, b) / ('arc', p0, pm, p1, c, r)
    segments - the true arcs, not their chords (own code)."""
    best = None
    for sg in segs:
        if sg[0] == 'line':
            d = seg_dist(p, sg[1], sg[2])
        else:
            _, p0, pm, p1, c, r = sg
            a0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
            am = math.atan2(pm[1] - c[1], pm[0] - c[0])
            a1 = math.atan2(p1[1] - c[1], p1[0] - c[0])
            ap = math.atan2(p[1] - c[1], p[0] - c[0])
            span = (a1 - a0) % (2 * math.pi)
            ccw = (am - a0) % (2 * math.pi) <= span
            if not ccw:
                span = (a0 - a1) % (2 * math.pi)
                off = (a0 - ap) % (2 * math.pi)
            else:
                off = (ap - a0) % (2 * math.pi)
            if off <= span:
                d = abs(math.hypot(p[0] - c[0], p[1] - c[1]) - r)
            else:
                d = min(math.hypot(p[0] - p0[0], p[1] - p0[1]),
                        math.hypot(p[0] - p1[0], p[1] - p1[1]))
        best = d if best is None or d < best else best
    return best


def rect_poly(x0, x1, y0, y1, step=0.5):
    return poly_of([('line', (x0, y0), (x1, y0)), ('line', (x1, y0), (x1, y1)),
                    ('line', (x1, y1), (x0, y1)), ('line', (x0, y1), (x0, y0))], step)


def rect_dist(p, x0, x1, y0, y1):
    dx, dy = max(x0 - p[0], 0.0, p[0] - x1), max(y0 - p[1], 0.0, p[1] - y1)
    if dx == 0.0 and dy == 0.0:
        return -min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1])
    return math.hypot(dx, dy)


def box_dist(q, box):
    x0, x1, y0, y1, z0, z1 = box
    d = (max(x0 - q[0], 0.0, q[0] - x1), max(y0 - q[1], 0.0, q[1] - y1),
         max(z0 - q[2], 0.0, q[2] - z1))
    n = norm(d)
    if n > 0:
        return n
    return -min(q[0] - x0, x1 - q[0], q[1] - y0, y1 - q[1], q[2] - z0, z1 - q[2])


def rev_sdist(q, bands):
    """SIGNED distance to a solid of revolution given as bands: negative inside, by the depth."""
    rho = math.hypot(q[0], q[1])
    best = None
    for z0, z1, rr in bands:
        if z0 <= q[2] <= z1 and rho <= rr:
            v = -min(rr - rho, q[2] - z0, z1 - q[2])
        else:
            dz = z0 - q[2] if q[2] < z0 else (q[2] - z1 if q[2] > z1 else 0.0)
            v = math.hypot(dz, max(rho - rr, 0.0))
        best = v if best is None or v < best else best
    return best


def rev_dist(q, bands):
    rho = math.hypot(q[0], q[1])
    best = None
    for z0, z1, rr in bands:
        dz = z0 - q[2] if q[2] < z0 else (q[2] - z1 if q[2] > z1 else 0.0)
        v = math.hypot(dz, max(rho - rr, 0.0))
        best = v if best is None or v < best else best
    return best


# ---------------- the checker ----------------
def path_a(route):
    """The centre line in frame A: [(kind, data)] with (s, w, z) mapped through u, w, z_A."""
    u, w = route['u'], route['w']

    def m(p):
        return tuple(u[i] * p[0] + w[i] * p[1] + (p[2] if i == 2 else 0.0) for i in range(3))
    out = []
    for sg in route['path']:
        if sg[0] == 'line':
            out.append(('line', m(sg[1]), m(sg[2])))
        else:
            out.append(('arc', m(sg[1]), m(sg[2]), m(sg[3]), m(sg[4]), sg[5]))
    return out


def transport(segs, step=0.5, rolls=None):
    """Samples (p, t, b, n) along the centre line with the ROTATION-MINIMISING frame, started
    flush with the pad (n = z_A, b = z_A x t), then turned about the tangent by the route's
    declared roll (EXO-526: a twist zone; linear along the segment). Also returns per-joint
    continuity errors, the arcs and the end frame (rolled). The roll is the route's own
    definition, like its centre line; the checker applies it and bounds its rate."""
    t0 = unit(sub(segs[0][2], segs[0][1])) if segs[0][0] == 'line' else None
    if t0 is None:
        p0, c = segs[0][1], segs[0][4]
        mx = cross(sub(p0, c), sub(segs[0][3], c))
        t0 = unit(cross(mx, sub(p0, c)))
    n = (0.0, 0.0, 1.0)
    b = cross(n, t0)
    t = t0
    samples, joints, arcs = [], [], []
    prev_end = None
    last_roll = 0.0

    def rolled(tt, bb, nn, r):
        return (tt, rot(bb, tt, r), rot(nn, tt, r)) if r else (tt, bb, nn)
    for k_sg, sg in enumerate(segs):
        r0, r1 = rolls[k_sg] if rolls else (0.0, 0.0)
        if sg[0] == 'line':
            a, e = sg[1], sg[2]
            L = norm(sub(e, a))
            d = unit(sub(e, a))
            if prev_end is not None:
                joints.append((norm(sub(a, prev_end)), angle(d, t)))
            t = d
            k = max(1, int(math.ceil(L / step)))
            for i in range(k + 1):
                tt, bb, nn = rolled(t, b, n, r0 + (r1 - r0) * i / k)
                samples.append((add(a, d, L * i / k), tt, bb, nn))
            prev_end = e
        else:
            _, p0, pm, p1, c, r = sg
            r0v, r1v, rm = sub(p0, c), sub(p1, c), sub(pm, c)
            ang = math.acos(max(-1.0, min(1.0, dot(r0v, r1v) / (norm(r0v) * norm(r1v)))))
            mx = unit(cross(r0v, r1v)) if norm(cross(r0v, r1v)) > 1e-12 else unit(cross(r0v, t))
            tan0 = unit(cross(mx, r0v))
            if prev_end is not None:
                joints.append((norm(sub(p0, prev_end)), angle(tan0, t)))
            # centre-direction support of the (rolled) section at the arc start
            k_in = unit(sub(c, p0))
            _tt, bb0, nn0 = rolled(tan0, b, n, r0)
            arcs.append({'r': r, 'ang_deg': math.degrees(ang),
                         'r_err': max(abs(norm(r0v) - r), abs(norm(r1v) - r),
                                              abs(norm(rm) - r)),
                         'k_b': dot(bb0, k_in), 'k_n': dot(nn0, k_in), 'ang': ang})
            k = max(2, int(math.ceil(r * ang / step)))
            for i in range(k + 1):
                th = ang * i / k
                tt, bb, nn = rolled(rot(tan0, mx, th), rot(b, mx, th), rot(n, mx, th),
                                    r0 + (r1 - r0) * i / k)
                samples.append((add(c, rot(r0v, mx, th)), tt, bb, nn))
            t, b, n = rot(tan0, mx, ang), rot(b, mx, ang), rot(n, mx, ang)
            prev_end = p1
        last_roll = r1
    t_e, b_e, n_e = rolled(t, b, n, last_roll)
    return samples, joints, arcs, (t_e, b_e, n_e)


def twist_rate_bound(hw, ht, strain=0.01):
    """Own bound: a twist rate tau lengthens the fibre at the section's half diagonal rho by
    sqrt(1 + (rho tau)^2) - 1; held to `strain` (1 %, the solver's stated default)."""
    rho = math.hypot(hw, ht)
    return math.sqrt((1.0 + strain) ** 2 - 1.0) / rho


def section(sample, hw, ht, wstep=1.0):
    p, _t, b, n = sample
    nw = max(2, int(math.ceil(2 * hw / wstep)) + 1)
    nt = max(2, int(math.ceil(2 * ht / wstep)) + 1)
    ring = ([(-1.0, -1 + 2.0 * k / (nw - 1)) for k in range(nw)]
            + [(1.0, -1 + 2.0 * k / (nw - 1)) for k in range(nw)]
            + [(-1 + 2.0 * k / (nt - 1), -1.0) for k in range(1, nt - 1)]
            + [(-1 + 2.0 * k / (nt - 1), 1.0) for k in range(1, nt - 1)])
    return [tuple(p[i] + n[i] * ht * kt + b[i] * hw * kw for i in range(3)) for kt, kw in ring]


def face_xy(Rt, t_ab, Rb, bx, by, zeta):
    """Where the TRUE stator line through module-B point (bx, by) (along z_B, as the opening
    and the insert holes are cut) crosses the drawn plate's face at height `zeta` in the
    plate frame (Rt, origin t_ab). Returns plate (x, y)."""
    zP, zB = col(Rt, 2), col(Rb, 2)
    p0 = add(add(t_ab, col(Rb, 0), bx), col(Rb, 1), by)
    den = dot(zB, zP)
    lam = (zeta - dot(sub(p0, t_ab), zP)) / den
    q = add(p0, zB, lam)
    d = sub(q, t_ab)
    return (dot(d, col(Rt, 0)), dot(d, col(Rt, 1)))


def screw_axes_own(Rb, t_ab):
    """(what, angle, point, outward axis, seat distance along it) of every screw: the rotor
    pad's M3s (heads on z = ROTOR_PAD_T) and the stator inserts' M3s (heads on the plate's free
    face, along the true z_B)."""
    out = []
    for a in G.ROTOR_HOLE_ANGLES:
        out.append(('rotor pad', a, (G.ROTOR_HOLE_RADIUS * math.cos(math.radians(a)),
                                     G.ROTOR_HOLE_RADIUS * math.sin(math.radians(a)), 0.0),
                    (0.0, 0.0, 1.0), G.ROTOR_PAD_T))
    zB = col(Rb, 2)
    for a in INS_ANG:
        p0 = add(add(t_ab, col(Rb, 0), INS_R * math.cos(math.radians(a))), col(Rb, 1),
                 INS_R * math.sin(math.radians(a)))
        out.append(('stator insert', a, p0, tuple(-v for v in zB), -Z_FREE))
    return out


def screw_hits(axes, pts, radius, height, plate=()):
    """Samples inside `radius` of a screw axis, from FLAT_TOL over its seat to `height`.
    The link's own plate is the inserts' seat, so `plate` is tested on the rotor screws only."""
    n, worst = 0, 0.0
    for w, _a, p0, ax, seat in axes:
        for q in (pts + plate if w == 'rotor pad' else pts):
            d = sub(q, p0)
            al = dot(d, ax) - seat
            if FLAT_TOL + 1e-6 < al <= height:
                perp = math.sqrt(max(0.0, dot(d, d) - dot(d, ax) ** 2))
                if perp < radius:
                    n += 1
                    worst = max(worst, radius - perp)
    return n, worst


def check(R_ab, t_ab, pad_r, route, spin_deg):
    """Every property, measured from geometry. Returns (ok, [failures], numbers)."""
    bad, num = [], {}
    hw, ht = route['width'] / 2.0, route['thickness'] / 2.0
    Rb = spin_z(R_ab, spin_deg)               # module B as placed
    zB = col(Rb, 2)
    Rt = route.get('R_t') or route['R_b']     # the plate's drawing frame
    zP = col(Rt, 2)
    attach = route.get('attach', 'face')
    segs = path_a(route)
    rolls = route.get('roll')
    samples, joints, arcs, end_frame = transport(segs, rolls=rolls)
    # 0. EXO-608 (Codex EXO-574 mutations): the route's own claims about itself
    det = (Rt[0][0] * (Rt[1][1] * Rt[2][2] - Rt[1][2] * Rt[2][1])
           - Rt[0][1] * (Rt[1][0] * Rt[2][2] - Rt[1][2] * Rt[2][0])
           + Rt[0][2] * (Rt[1][0] * Rt[2][1] - Rt[1][1] * Rt[2][0]))
    if det < 0.0:
        bad.append('the plate frame is left-handed (a reflected plate)')
    if abs(route.get('pad_r', pad_r) - pad_r) > TOL:
        bad.append('the route\'s rotor pad is r %.3f, the pair\'s is r %.3f'
                   % (route.get('pad_r'), pad_r))
    if route['width'] < MIN_SECTION_W - TOL:
        bad.append('a %.3f mm wide section, under the %.1f mm minimum' % (route['width'],
                                                                         MIN_SECTION_W))
    if rolls:
        for k_sg in range(len(rolls) - 1):
            if abs(rolls[k_sg][1] - rolls[k_sg + 1][0]) > 1e-9:
                bad.append('the section turns %.1f deg at a join (a roll jump between '
                           'segments %d and %d)' % (math.degrees(abs(rolls[k_sg][1]
                                                                   - rolls[k_sg + 1][0])),
                                                    k_sg, k_sg + 1))
                break
        if abs(rolls[0][0]) > 1e-9:
            bad.append('the section starts rolled %.1f deg off the pad plane'
                       % math.degrees(rolls[0][0]))
    # 1. the section is the pad's own thickness and starts flush in the pad plane
    if abs(route['thickness'] - PAD_T) > TOL:
        bad.append('section depth %.3f is not the pad thickness' % route['thickness'])
    p_start, t_start = samples[0][0], samples[0][1]
    num['start_z_err'] = abs(p_start[2] - HALF)
    num['start_tz'] = abs(t_start[2])
    if num['start_z_err'] > 1e-9 or num['start_tz'] > 1e-9:
        bad.append('start not flush in the pad plane (z err %.2e, t_z %.2e)'
                   % (num['start_z_err'], num['start_tz']))
    if math.hypot(p_start[0], p_start[1]) > pad_r + 1e-9:
        bad.append('the link starts outside the rotor pad')
    # 2. no out-of-plane (or rolled) material within the rim margin of axis A
    worst_flat = None
    for smp in samples:
        p, t, _b, n = smp
        if abs(p[2] - HALF) > 1e-9 or abs(t[2]) > 1e-9 or abs(abs(n[2]) - 1.0) > 1e-9:
            r = min(math.hypot(q[0], q[1]) for q in section(smp, hw, ht, 2.0))
            worst_flat = r if worst_flat is None or r < worst_flat else worst_flat
    num['first_out_of_plane_r'] = worst_flat
    if worst_flat is not None and worst_flat < pad_r + RIM_MARGIN - 1e-6:
        bad.append('the link leaves the pad plane %.3f mm from axis A, inside r %.1f + %.1f'
                   % (worst_flat, pad_r, RIM_MARGIN))
    # 3. G1 continuity
    num['joint_gap'] = max([j[0] for j in joints] or [0.0])
    num['joint_kink_rad'] = max([j[1] for j in joints] or [0.0])
    if num['joint_gap'] > 1e-9 or num['joint_kink_rad'] > 1e-9:
        bad.append('the centre line is not tangent-continuous (gap %.2e, kink %.2e rad)'
                   % (num['joint_gap'], num['joint_kink_rad']))
    # 4. bend radii against the section; the twist rate against an own bound
    num['arc_r_err'] = max([a['r_err'] for a in arcs] or [0.0])
    worst_wall = None
    for a in arcs:
        need = hw * abs(a['k_b']) + ht * abs(a['k_n']) + WALL_R_MIN
        wall = a['r'] - need + WALL_R_MIN
        worst_wall = wall if worst_wall is None or wall < worst_wall else worst_wall
        if a['r'] < max(BEND_R, need) - 1e-9:
            bad.append('a bend of r %.3f leaves %.3f mm inside the section (need %.1f)'
                       % (a['r'], a['r'] - need + WALL_R_MIN, WALL_R_MIN))
    num['inner_wall_r_min'] = worst_wall
    # EXO-578: the bend cap (no arc over BEND_CAP_DEG, a stated default)
    num['max_arc_deg'] = max([a['ang_deg'] for a in arcs] or [0.0])
    if num['max_arc_deg'] > BEND_CAP_DEG + 1e-6:
        bad.append('a %.1f deg arc, over the %.0f deg bend cap' % (num['max_arc_deg'],
                                                                 BEND_CAP_DEG))
    if num['arc_r_err'] > 1e-9:
        bad.append('an arc point is %.2e off its radius' % num['arc_r_err'])
    rate = 0.0
    for k_sg, sg in enumerate(segs):
        r0, r1 = rolls[k_sg] if rolls else (0.0, 0.0)
        if r0 != r1:
            if sg[0] != 'line':
                bad.append('a roll on an arc (only straights twist)')
                continue
            rate = max(rate, abs(r1 - r0) / norm(sub(sg[2], sg[1])))
    num['twist_rate'] = rate
    if rate > twist_rate_bound(hw, ht) + 1e-12:
        bad.append('twist rate %.5f rad/mm over the 1 %% fibre bound %.5f'
                   % (rate, twist_rate_bound(hw, ht)))
    # 5. the end: attachment frame and connection (the link reaches its plate)
    t_end, b_end, n_end = end_frame
    p_end = segs[-1][2] if segs[-1][0] == 'line' else segs[-1][3]
    qe = to_frame(Rt, t_ab, p_end)
    num['end_mid_err'] = abs(qe[2] - Z_MID)
    num['plate_vs_true_axis_rad'] = math.acos(max(-1.0, min(1.0, abs(dot(zP, zB)))))
    poly = poly_of(route['flange'])
    if not inside((qe[0], qe[1]), poly) or num['end_mid_err'] > HALF:
        bad.append('the link does not reach its plate: its end is outside the plate '
                   '(plate x %.2f y %.2f, %.3f mm off the mid-plane)'
                   % (qe[0], qe[1], num['end_mid_err']))
    if num['plate_vs_true_axis_rad'] > 1e-2 + 1e-12:
        bad.append('the plate is drawn %.4f rad off the true stator axis'
                   % num['plate_vs_true_axis_rad'])
    if attach == 'face':
        num['end_t_err'] = norm(cross(t_end, zP))
        if num['end_mid_err'] > 1e-9:
            bad.append('the link ends %.2e mm off the plate mid-plane' % num['end_mid_err'])
        if num['end_t_err'] > 1e-9:
            bad.append('face entry not along the plate normal (%.2e)' % num['end_t_err'])
        last = segs[-1]
        q0 = to_frame(Rt, t_ab, last[1])
        num['outside_run'] = abs(q0[2] - Z_MID) - HALF
        if num['outside_run'] < MIN_RUN - 1e-9:
            bad.append('the bend ends %.3f mm from the plate face (need %.1f)'
                       % (num['outside_run'], MIN_RUN))
    else:
        num['end_t_err'] = abs(dot(t_end, zP))
        last = segs[-1]
        q0 = to_frame(Rt, t_ab, last[1])
        num['in_plane_run_from_centre'] = math.hypot(q0[0], q0[1])
        # flush: the strip - the link's final straight run, every sample on its line - inside
        # the plate outline stays inside the plate's slab to FLAT_TOL (EXO-526: a step or tilt
        # under FLAT_TOL is flat; otherwise it is exact). Material elsewhere over or under the
        # disk is not the strip (the own-plate check below sees it passing through the plate)
        d_last = unit(sub(last[2], last[1]))
        dev = 0.0
        for smp in samples:
            w_ = sub(smp[0], last[2])
            if (norm(sub(w_, tuple(v * dot(w_, d_last) for v in d_last))) > 1e-6
                    or abs(dot(smp[1], d_last)) < 1.0 - 1e-9):
                continue
            for q in section(smp, hw, ht, 2.0):
                x, y, z = to_frame(Rt, t_ab, q)
                if math.hypot(x, y) <= route['land_r'] - 1e-6 and inside((x, y), poly):
                    dev = max(dev, Z_FREE - z, z - Z_UNDER)
        num['flush_dev'] = dev
        if dev > FLAT_TOL + 1e-9:
            bad.append('edge entry not flush in the plate: the strip stands %.4f mm out of the '
                       'plate slab inside the disk (FLAT_TOL %.2f)' % (dev, FLAT_TOL))
        if num['in_plane_run_from_centre'] < route['land_r'] + RIM_MARGIN - 1e-6:
            bad.append('the link turns into the plate plane %.3f mm from its centre, inside the '
                       'disk r %.3f + %.1f' % (num['in_plane_run_from_centre'], route['land_r'],
                                               RIM_MARGIN))
        d_out = unit(sub(last[1], last[2]))
        num['edge_out_dot_yB'] = dot(d_out, col(Rb, 1))
        if num['edge_out_dot_yB'] > -0.9:
            bad.append('the edge entry comes in %.3f along module +Y (connector side)'
                       % num['edge_out_dot_yB'])
    # 6. the plate: opening web and insert rings on BOTH faces, the TRUE stator lines crossing
    # each face of the plate as drawn (EXO-526); the footprint on a face entry
    web, out_open, ring_min = None, False, None
    fb = None
    if attach == 'face':
        corners = [add(add(p_end, b_end, hw * sb), n_end, ht * sn)
                   for sb, sn in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        foot = [to_frame(Rt, t_ab, c)[:2] for c in corners]
        fx = [p[0] for p in foot]
        fy = [p[1] for p in foot]
        fb = (min(fx), max(fx), min(fy), max(fy))
        fc = (sum(p[0] for p in foot) / 4.0, sum(p[1] for p in foot) / 4.0)
        if any(not inside((p[0] + (fc[0] - p[0]) * 1e-6, p[1] + (fc[1] - p[1]) * 1e-6), poly)
               for p in foot):
            bad.append('the footprint is not inside the plate outline')
    for zeta in (Z_FREE, Z_UNDER):
        op = [face_xy(Rt, t_ab, Rb, x, y, zeta) for x, y in
              rect_poly(OPEN[0], OPEN[1], OPEN[2], OPEN[3])]
        wf = min(outline_dist(q, route['flange']) for q in op)
        web = wf if web is None else min(web, wf)
        out_open = out_open or any(not inside(q, poly) for q in op)
        op_poly = [face_xy(Rt, t_ab, Rb, x, y, zeta) for x, y in
                   ((OPEN[0], OPEN[2]), (OPEN[1], OPEN[2]), (OPEN[1], OPEN[3]), (OPEN[0], OPEN[3]))]
        if fb is not None:
            fd = min(min(poly_dist(q, op_poly + [op_poly[0]]) for q in rect_poly(*fb)),
                     min(rect_dist(q, *fb) for q in op))
            num['footprint_to_opening'] = min(num.get('footprint_to_opening', 1e9), fd)
        for a in INS_ANG:
            hp = face_xy(Rt, t_ab, Rb, INS_R * math.cos(math.radians(a)),
                         INS_R * math.sin(math.radians(a)), zeta)
            d = min(outline_dist(hp, route['flange']), poly_dist(hp, op_poly + [op_poly[0]]))
            if fb is not None:
                d = min(d, rect_dist(hp, *fb))
            ring = d - HOLE_R
            ring_min = ring if ring_min is None or ring < ring_min else ring_min
    num['opening_web'] = web
    num['insert_ring_min'] = ring_min
    if out_open or web < LAND_WEB - 1e-6:
        bad.append('the actuator opening has %.4f mm of plate round it on a face (need %.1f)%s'
                   % (web, LAND_WEB, ' and breaks out' if out_open else ''))
    if fb is not None and num['footprint_to_opening'] < LAND_WEB - 1e-6:
        bad.append('the footprint is %.4f mm from the actuator opening on a face (need %.1f)'
                   % (num['footprint_to_opening'], LAND_WEB))
    if ring_min < RING - 1e-6:
        bad.append('an insert has %.3f mm of flat ring on a face (need %.1f)' % (ring_min, RING))

    # which link points are the plate itself (an edge entry's flush end), or buried in it
    def in_plate(q):
        x, y, z = to_frame(Rt, t_ab, q)
        return (Z_FREE - FLAT_TOL - 1e-6 <= z <= Z_UNDER + FLAT_TOL + 1e-6
                and inside((x, y), poly))
    pts = []
    for smp in samples:
        for q in section(smp, hw, ht, 1.0):
            if not in_plate(q):
                pts.append(q)
    # 7. clearances
    worst_a = None
    for q in pts:
        if CLEAR_Z_BOTTOM < q[2] < CLEAR_Z:
            m = math.hypot(q[0], q[1]) - (R_MOD + MIN_CL)
            worst_a = m if worst_a is None or m < worst_a else worst_a
    num['margin_module_a'] = worst_a
    if worst_a is not None and worst_a < -1e-6:
        bad.append('the link is %.3f mm inside module A\'s r %.0f + %.0f cylinder'
                   % (-worst_a, R_MOD, MIN_CL))
    gb = min(rev_dist(to_frame(Rb, t_ab, q), MOD_B) for q in pts) if pts else None
    ga = min(box_dist(to_frame(Rb, t_ab, q), XL330) for q in pts) if pts else None
    num['gap_module_b'], num['gap_xl330_b'] = gb, ga
    if gb is not None and gb < MIN_CL - 1e-6:
        bad.append('the link is %.3f mm from module B (need %.1f)' % (gb, MIN_CL))
    if ga is not None and ga < MIN_CL - 1e-6:
        bad.append('the link is %.3f mm from module B\'s XL330 (need %.1f)' % (ga, MIN_CL))
    # the EXO-183 collar of a face entry: the section grown by ELBOW_R_IN within ELBOW_R_IN of
    # the face it enters through, signed against module B (touching allowed, the solver's bar)
    gc = None
    if attach == 'face':
        q_in = to_frame(Rt, t_ab, segs[-1][1])
        z_face = Z_FREE if q_in[2] < Z_MID else Z_UNDER
        for smp in samples:
            if abs(to_frame(Rt, t_ab, smp[0])[2] - z_face) <= ELBOW_R_IN + 1e-9:
                for q in section(smp, hw + ELBOW_R_IN, ht + ELBOW_R_IN, 1.0):
                    v = rev_sdist(to_frame(Rb, t_ab, q), MOD_B)
                    gc = v if gc is None or v < gc else gc
    num['gap_collar_b'] = gc
    if gc is not None and gc < -1e-6:
        bad.append('the face entry\'s collar (r %.1f) is %.4f mm inside module B'
                   % (ELBOW_R_IN, -gc))
    # the rotor pad against module B
    gp = None
    for i in range(240):
        th = 2 * math.pi * i / 240
        for k in range(12):
            z = -3.6 + (8.0 + 3.6) * k / 11.0
            for rr in (pad_r, pad_r * 0.5, 0.0):
                d = rev_dist(to_frame(Rb, t_ab, (rr * math.cos(th), rr * math.sin(th), z)),
                             MOD_FULL)
                gp = d if gp is None or d < gp else gp
    num['gap_pad_module_b'] = gp
    if gp < MIN_CL - 1e-6:
        bad.append('the rotor pad is %.3f mm from module B (need %.1f)' % (gp, MIN_CL))
    # the plate against module A below its rotor face (r 27 + 1, the previous link's plate
    # too); above it the plate may meet the rotor pad, which is the same body
    worst_p = None
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    grid = list(poly)
    x = min(xs)
    while x <= max(xs):
        y = min(ys)
        while y <= max(ys):
            if inside((x, y), poly):
                grid.append((x, y))
            y += 2.0
        x += 2.0
    plate_a = []
    for (x, y) in grid:
        for z in (Z_FREE, Z_UNDER):
            pa = add(add(add(t_ab, col(Rt, 0), x), col(Rt, 1), y), zP, z)
            plate_a.append(pa)
            if CLEAR_Z_BOTTOM < pa[2] < CLEAR_Z:
                m = math.hypot(pa[0], pa[1]) - (R_MOD + MIN_CL)
                worst_p = m if worst_p is None or m < worst_p else worst_p
    num['margin_plate_module_a'] = worst_p
    if worst_p is not None and worst_p < -1e-6:
        bad.append('the landing plate is %.3f mm inside module A\'s keep-out' % -worst_p)
    # the link through its own plate (anywhere but its last segment)
    own = 0
    own_samples = transport(segs[:-1], rolls=rolls[:-1] if rolls else None)[0] \
        if len(segs) > 1 else []
    for smp in own_samples:
        for q in section(smp, hw, ht, 2.0):
            x, y, z = to_frame(Rt, t_ab, q)
            # strictly inside (0.01 mm): touching the outline is the intended junction
            if (Z_FREE + 1e-6 < z < Z_UNDER - 1e-6 and inside((x, y), poly)
                    and outline_dist((x, y), route['flange']) > 0.01):
                own += 1
    num['own_plate_hits'] = own
    if own:
        bad.append('the link passes through its own plate at %d samples' % own)
    # 8. screws: nothing ON a screw or its head (r HEAD_R, from the seat to the head's top
    # + 1 mm); the straight driver path (r 3.5 x 30 mm) is REPORTED only (EXO-526)
    axes = screw_axes_own(Rb, t_ab)
    hn, hdep = screw_hits(axes, pts, HEAD_R, HEAD_H + MIN_CL, plate_a)
    num['head_hits'] = hn
    if hn:
        bad.append('the link stands on a screw or its head at %d samples (%.3f mm in)'
                   % (hn, hdep))
    # EXO-578: the same as a VOLUME test - points filling each head's cylinder, inside the
    # swept section (own frames) or, for the rotor pad's screws, inside the plate's slab
    def in_plate(q):
        x, y, z = to_frame(Rt, t_ab, q)
        return Z_FREE - 1e-9 <= z <= Z_UNDER + 1e-9 and inside((x, y), poly)
    hv = head_volume_hits(axes, samples, hw, ht, in_plate)
    num['head_volume_hits'] = hv
    if hv:
        bad.append('link material fills %d points of a screw head\'s volume' % hv)
    dn, _ddep = screw_hits(axes, pts, DRIVER_R, DRIVER_L, plate_a)
    num['driver_path_hits'] = dn
    return not bad, bad, num


def head_volume_hits(axes, samples, hw, ht, in_plate, grid=0.5):
    """Points on a `grid` filling every screw head's cylinder (r HEAD_R, from FLAT_TOL over
    its seat to HEAD_H + MIN_CL over it) that lie inside link material: inside the section at
    the nearest centre line sample (|n| <= T/2, |b| <= W/2, within half a sample step along
    the tangent) or, for a rotor pad screw, inside the landing plate's slab and outline."""
    hits = 0
    for what, _a, p0, ax, seat in axes:
        e1 = unit(cross(ax, (1.0, 0.0, 0.0) if abs(ax[0]) < 0.9 else (0.0, 1.0, 0.0)))
        e2 = cross(ax, e1)
        c = add(p0, ax, seat + (FLAT_TOL + HEAD_H + MIN_CL) / 2.0)
        reach = HEAD_R + HEAD_H + MIN_CL + math.hypot(hw, ht) + 1.0
        near = [smp for smp in samples if norm(sub(smp[0], c)) < reach]
        k = int(math.ceil(HEAD_R / grid))
        hs = [seat + FLAT_TOL + 1e-6 + (HEAD_H + MIN_CL - FLAT_TOL) * i / 6.0 for i in range(7)]
        for i in range(-k, k + 1):
            for j in range(-k, k + 1):
                if math.hypot(i * grid, j * grid) > HEAD_R:
                    continue
                for h in hs:
                    q = add(add(add(p0, ax, h), e1, i * grid), e2, j * grid)
                    if what == 'rotor pad' and in_plate(q):
                        hits += 1
                        continue
                    for pp, tt, bb, nn in near:
                        d = sub(q, pp)
                        if (abs(dot(d, tt)) <= 0.26 and abs(dot(d, nn)) <= ht - 1e-6
                                and abs(dot(d, bb)) <= hw - 1e-6):
                            hits += 1
                            break
    return hits


# ---------------- cases ----------------
def pair(theta_deg, phi_deg, along, across, spin_b=37.0):
    """Module B in A: its axis tilted theta from z_A toward azimuth phi, its origin `across`
    mm out along +x_A and `along` mm up z_A, and spun `spin_b` about its own axis."""
    th, ph = math.radians(theta_deg), math.radians(phi_deg)
    z = (math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th))
    ref = (0.0, 0.0, 1.0) if abs(z[2]) < 0.9 else (1.0, 0.0, 0.0)
    x = unit(cross(ref, z))
    y = cross(z, x)
    R = [[x[i], y[i], z[i]] for i in range(3)]
    return spin_z(R, spin_b), [across, 0.0, along]


def module_gap(R, t):
    """Own module-to-module gap: B's full solid sampled against A's solid of revolution."""
    best = None
    for k in range(48):
        th = 2 * math.pi * k / 48
        for zi in range(25):
            zz = -35.0 + 35.0 * zi / 24.0
            rr = 27.001 if zz > -24.501 else 26.101
            pb = (rr * math.cos(th), rr * math.sin(th), zz)
            pa = add(add(add(t, col(R, 0), pb[0]), col(R, 1), pb[1]), col(R, 2), pb[2])
            d = rev_dist(pa, MOD_FULL)
            best = d if best is None or d < best else best
    return best


def run_case(case):
    import sweepgen
    R, t, pad_r, width = case['R'], case['t'], case.get('pad_r', 26.0), case.get('width', 52.0)
    out = dict((k, v) for k, v in case.items() if k not in ('R', 't'))
    t0 = time.time()
    try:
        route, fit = sweepgen.spin_check(R, t, pad_r, width)
    except ValueError as e:                     # a refusal by name
        out.update(status='REFUSED', why=str(e)[:400], secs=time.time() - t0)
        return out
    except Exception as e:                      # noqa: BLE001  EXO-526: anything else is a BUG
        import traceback
        out.update(status='ERROR', why='%s: %s' % (type(e).__name__, e),
                   trace=traceback.format_exc()[-1500:], secs=time.time() - t0)
        return out
    try:
        ok, bad, num = check(R, t, pad_r, route, fit['spin'])
    except Exception as e:                      # noqa: BLE001  the checker crashing is a bug too
        import traceback
        out.update(status='ERROR', why='checker %s: %s' % (type(e).__name__, e),
                   trace=traceback.format_exc()[-1500:], secs=time.time() - t0)
        return out
    out.update(status='PASS' if ok else 'BAD', bad=bad, secs=time.time() - t0,
               attach=route.get('attach', 'face'), family=route.get('family', 'square'),
               general=bool(route.get('general')), length=sweepgen.path_length(route),
               num=dict((k, v) for k, v in num.items() if isinstance(v, (int, float))))
    return out


def forward_cases(quick):
    thetas = ([0.0, 1.0, 30.0, 60.0, 89.0, 90.0, 91.0, 120.0, 150.0, 179.0, 180.0] if quick else
              sorted(set([0.0, 0.3, 1.0, 3.0, 87.0, 89.0, 89.7, 90.0, 90.3, 91.0, 93.0, 177.0,
                          179.0, 179.7] + [10.0 * k for k in range(19)])))
    phis = [0.0, 90.0, 180.0] if not quick else [0.0, 180.0]
    alongs = [-120.0, -40.0, 0.0, 40.0, 120.0] if not quick else [-80.0, 0.0, 80.0]
    acrosses = [0.0, 60.0, 150.0, 300.0] if not quick else [0.0, 80.0, 300.0]
    out = []
    for th in thetas:
        for ph in (phis if 0.0 < th < 180.0 else [0.0]):
            for al in alongs:
                for ac in acrosses:
                    R, t = pair(th, ph, al, ac)
                    out.append({'set': 'forward', 'theta': th, 'phi': ph, 'along': al,
                                'across': ac, 'R': R, 't': t})
    return out


def backward_cases(n, seed=481):
    """Known-feasible problems: a link is BUILT, checked, then hidden."""
    import armgen
    rnd = random.Random(seed)
    out = []
    tries = 0
    while len(out) < n and tries < 40 * n:
        tries += 1
        attach = rnd.choice(('face', 'edge'))
        psi = rnd.uniform(-math.pi, math.pi)
        u = (math.cos(psi), math.sin(psi), 0.0)
        wv = (-u[1], u[0], 0.0)
        e = math.radians(rnd.choice([rnd.uniform(-90, 90), 90.0, -90.0, 0.0]))
        r = 15.0
        th = r * math.tan(abs(e) / 2.0)
        a = 28.0 + th + rnd.uniform(5.0, 150.0)
        t1 = (math.cos(e) * u[0], math.cos(e) * u[1], math.sin(e))
        V = (a * u[0], a * u[1], HALF)
        if attach == 'face':
            b = th + HALF + MIN_RUN + rnd.uniform(3.0, 120.0)
            E = add(V, t1, b)
            sigma = rnd.choice((1, -1))
            zB = tuple(sigma * v for v in t1)
            p = (-math.sin(e) * u[0], -math.sin(e) * u[1], math.cos(e))
            kappa = rnd.choice((1, -1))
            yt = tuple(kappa * v for v in p)
            y_land = (34.0 if sigma < 0 else 31.6) + rnd.uniform(1.0, 30.0)
            O = add(add(E, zB, -Z_MID), yt, -y_land)
            y_enc = yt
            segs = []
            if e == 0.0:
                segs = [('line', (0.0, 0.0, HALF), (a + b, 0.0, HALF))]
            pathdesc = ('face', e, a, b, sigma, kappa, y_land)
        else:
            if abs(e) < 1e-12:
                continue
            # edge entry: the bend turns the link INTO the plate plane, travelling t_end
            t_end = t1
            land_r = 30.0
            b = th + land_r + RIM_MARGIN + rnd.uniform(3.0, 100.0)
            E = add(V, t_end, b)
            # the plate normal is square to t_end inside the side plane
            n_pl = (-math.sin(e) * u[0], -math.sin(e) * u[1], math.cos(e))
            zB = tuple(rnd.choice((1, -1)) * v for v in n_pl)
            O = add(E, zB, -Z_MID)
            y_enc = t_end
            pathdesc = ('edge', e, a, b)
        # B's frame: z = zB, +Y = y_enc (the encoder rule), then a random extra spin is
        # what the solver gets (it must find the spin itself)
        yv = unit(sub(y_enc, tuple(dot(y_enc, zB) * v for v in zB)))
        xv = cross(yv, zB)
        Rb = [[xv[i], yv[i], zB[i]] for i in range(3)]
        R_given = spin_z(Rb, rnd.uniform(0, 360))
        # the witness route in sweepgen's (s, w, z) with u, w as above
        if attach == 'face' and e != 0.0 or attach == 'edge':
            s_arc = a - th
            P1 = (s_arc, 0.0, HALF)
            P2 = (a + th * math.cos(e), 0.0, HALF + th * math.sin(e))
            c = (s_arc, 0.0, HALF + (r if e > 0 else -r))
            ang = abs(e)
            r0 = sub(P1, c)
            mx = (0.0, -1.0, 0.0) if e > 0 else (0.0, 1.0, 0.0)
            pm = add(c, rot(r0, mx, ang / 2.0))
            Es = (a + b * math.cos(e), 0.0, HALF + b * math.sin(e))
            segs = [('line', (0.0, 0.0, HALF), P1), ('arc', P1, pm, P2, c, r),
                    ('line', P2, Es)]
        Rt = [[0.0] * 3 for _ in range(3)]
        if attach == 'face':
            ytv = yt
            y_wall = y_land + HALF
        else:
            ytv = tuple(-v for v in t_end)
            y_wall = land_r + RIM_MARGIN + 10.0
        xt = cross(ytv, zB)
        Rt = [[xt[i], ytv[i], zB[i]] for i in range(3)]
        try:
            eds = armgen.flange_edges(y_wall, 0.0, 26.0, 30.0, overhang='crown')
            fl, _yb, _tp = armgen.flange_outline(y_wall, 26.0, 30.0, x_off=0.0, edges=eds)
        except ValueError:
            continue
        witness = {'path': segs, 'u': u, 'w': wv, 'width': 52.0, 'thickness': PAD_T,
                   'R_t': Rt, 'flange': fl, 'attach': attach, 'land_r': 30.0}
        ok, bad, _num = check(Rb, O, 26.0, witness, 0.0)
        if not ok:
            continue
        out.append({'set': 'backward', 'witness': pathdesc, 'R': R_given, 't': list(O),
                    'witness_attach': attach})
    return out


def pad_overlaps_b(R, t, pad_r=26.0):
    """Does module B's solid reach INTO the rotor pad (r pad_r, z -3.6..8)? Then no link can
    exist: every link carries that pad. Measured from module B's side: its surface samples
    inside the pad's cylinder."""
    for k in range(72):
        th = 2 * math.pi * k / 72
        for zi in range(36):
            zz = -35.0 + 35.0 * zi / 35.0
            for rr in (0.0, 9.0, 18.0, 27.001 if zz > -24.501 else 26.101):
                if zz > -0.4 and rr > 18.0:
                    continue
                pa = add(add(add(t, col(R, 0), rr * math.cos(th)), col(R, 1), rr * math.sin(th)),
                         col(R, 2), zz)
                if math.hypot(pa[0], pa[1]) < pad_r and -3.6 < pa[2] < 8.0:
                    return True
    return False


def outside_cases():
    """EXO-526: known-feasible problems from OUTSIDE the solver's own family, with the outcome
    stated in advance. 'pass': a link must be found and checked. 'gap': a feasible link exists
    (shown by construction in EXO-517 / EXO-525) that this family cannot draw; a refusal is
    the expected, honest answer, and a pass is reported as news."""
    out = []

    def rot(axis, a):
        x, y, z = axis
        c, sn = math.cos(a), math.sin(a)
        C = 1 - c
        return [[c + x * x * C, x * y * C - z * sn, x * z * C + y * sn],
                [y * x * C + z * sn, c + y * y * C, y * z * C - x * sn],
                [z * x * C - y * sn, z * y * C + x * sn, c + z * z * C]]

    def mm(A, B):
        return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    # Fable's 20 roll probes (near_parallel.py): parallel, plates coplanar, rolled about the
    # line joining the modules by 0.6 to 10 deg, both senses, 120 and 265 mm (EXO-525 item 1)
    for sense in (1, -1):
        for across in (120.0, 265.0):
            for d in (0.6, 1.0, 2.0, 5.0, 10.0):
                Rb = ([[1, 0, 0], [0, 1, 0], [0, 0, 1]] if sense > 0
                      else [[1, 0, 0], [0, -1, 0], [0, 0, -1]])
                Rb = mm(Rb, rot((0, 0, 1), math.radians(37.0)))
                R = mm(rot((1, 0, 0), math.radians(d)), Rb)
                zb = [R[i][2] for i in range(3)]
                out.append({'set': 'outside', 'expect': 'pass',
                            'what': 'roll probe %+d %.0f mm %.1f deg' % (sense, across, d),
                            'R': R, 't': [across + 28.5 * zb[0], 28.5 * zb[1],
                                          4.0 + 28.5 * zb[2]]})
    for what, args, expect in (
            ('Codex roll construction (1 deg across, EXO-517)', (1.0, 90.0, 40.0, 150.0),
             'pass'),
            ('square link tilted 1 deg along the displacement', (89.0, 0.0, 0.0, 150.0), 'pass'),
            ('square link tilted 1 deg across the displacement (needs a skew bend)',
             (89.0, 90.0, 0.0, 150.0), 'gap'),
            ('Codex two-bend construction (110 deg, EXO-517)', (110.0, 0.0, 40.0, 60.0),
             'gap')):
        R, t = pair(*args)
        out.append({'set': 'outside', 'expect': expect, 'what': what, 'R': R, 't': t})
    return out


def impossible_cases(n, seed=4810):
    """Module B's body reaches INTO the rotor pad itself (checked, not assumed): no link can
    exist."""
    rnd = random.Random(seed)
    out = []
    while len(out) < n:
        th = rnd.uniform(0, 180)
        ph = rnd.uniform(0, 360)
        R, t = pair(th, ph, rnd.uniform(-20, 30), rnd.uniform(0, 20), rnd.uniform(0, 360))
        if pad_overlaps_b(R, t):
            out.append({'set': 'impossible', 'theta': th, 'R': R, 't': t})
    return out


# ---------------- one arm, planned as BuildArmGen.build_arm plans it ----------------
def own_fk(urdf):
    """Joint origin (m) and unit axis of every joint at q = 0, from the URDF text alone."""
    import xml.etree.ElementTree as ET

    def rpy(r, p_, y):
        cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p_), math.sin(p_),
                                  math.cos(y), math.sin(y))
        Rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
        Ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
        Rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]

        def mm(A, B):
            return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        return mm(Rz, mm(Ry, Rx))
    root = ET.parse(urdf).getroot()
    J = dict((j.get('name'), j) for j in root.findall('joint'))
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
        out[name] = (tt, unit(tuple(sum(R[i][k] * av[k] for k in range(3)) for i in range(3))))
    return out


def compare_square(R_ab, t_ab, pad_r, width, route, stop_kw):
    """EXO-481: what the GENERAL solver would give a pair the square solver takes, beside what
    the square solver gives (G1 and Luna keep the square solver; this is the evidence for
    whether one path could replace the other)."""
    try:
        import pairgen
    except ImportError:
        return                          # a tree without EXO-481 (run against an old HEAD)
    import sweepgen
    try:
        gr = pairgen.general_route(R_ab, t_ab, pad_r, width, spin_free=True, **dict(stop_kw))
    except ValueError as e:
        print('      general solver on this square pair: REFUSED - %s' % str(e)[:240])
        return
    same = (len(gr['path']) == len(route['path']) and gr['attach'] == 'face' and all(
        sg1[0] == sg2[0] and max(abs(a_ - b_) for p1, p2 in zip(sg1[1:], sg2[1:])
                                 if isinstance(p1, tuple) for a_, b_ in zip(p1, p2)) < 1e-9
        for sg1, sg2 in zip(gr['path'], route['path'])))
    print('      general solver on this square pair: %s entry, %s, centre line %.3f mm (square '
          'solver %.3f), landing y %.3f (%.3f), level change %+.3f (%+.3f), module B spin it '
          'needs %.3f deg, %s'
          % (gr['attach'], gr['family'], sweepgen.path_length(gr), sweepgen.path_length(route),
             gr['y_land'], route['y_land'], gr['drop'], route['drop'],
             ((gr['spin_deg'] + 180.0) % 360.0) - 180.0,
             'SAME centre line to 1e-9' if same else 'a DIFFERENT link'))


def arm_check(key, at=None):
    """Plan one arm exactly as `BuildArmGen.build_arm` does up to the Fusion document (G1 and
    Luna on their frozen legacy planner, EXO-526), then check every module axis against
    `own_fk` and every planned link with `check`. `at` = {'combo': {label: +/-1}, 'slides':
    {label: mm}} skips the axis-sign and slide solve and checks the arm at that answer."""
    import BuildArmGen
    spec = {'g1': BuildArmGen.G1_SPEC, 'luna': BuildArmGen.LUNA_SPEC,
            'yam': BuildArmGen.YAM_SPEC}[key]
    if spec.get('planner') == 'legacy':
        import legacy_g1luna.armgen as armgen
        import legacy_g1luna.sweepgen as sweepgen
    else:
        import armgen
        import sweepgen
    joints, by_child = armgen.parse_urdf(spec['urdf'])
    origin, _a = armgen.joint_world_pose(spec['origin_at'], joints, by_child)
    off = spec.get('offset', (0.0, 0.0, 0.0))
    shift = [origin[i] - off[i] for i in range(3)]
    links = sweepgen.spec_links(spec)
    order = [j['label'] for j in sweepgen.spec_joints(spec)]
    _seed, _labels, table = sweepgen.seed_frames(spec, joints, by_child, shift)
    if at is not None:
        slides = dict(at['slides'])
        seed = sweepgen.seed_frames(spec, joints, by_child, shift, signs=at['combo'],
                                    slides=slides)[0]
    else:
        seed, _combo, slides, _rows = sweepgen.solve_axis_signs(
            spec, joints, by_child, shift, links, table, lambda x: None, order)
    signs = {}
    for j in sweepgen.spec_joints(spec):
        _t, ax = armgen.joint_world_pose(j['name'], joints, by_child)
        z = [seed[j['label']][0][i][2] for i in range(3)]
        signs[j['label']] = 1 if armgen.dot(z, ax) > 0 else -1
    stops = sweepgen.joint_stops(spec, joints, links, signs)
    frames, spins = sweepgen.solve_spins(seed, links, stops=stops)
    fk = own_fk(spec['urdf'])
    names = dict((j['label'], j['name']) for j in sweepgen.spec_joints(spec))
    print('ARM %s: slides %s' % (key, dict((k, round(v, 3)) for k, v in slides.items() if abs(v) > 1e-9)))
    worst_ang, worst_perp = 0.0, 0.0
    for lab in order:
        R, tm = frames[lab]
        z = col(R, 2)
        tw, aw = fk[names[lab]]
        ang = angle(z, tuple(signs[lab] * v for v in aw))
        d = tuple((tm[i] + shift[i] - tw[i]) * 1000.0 for i in range(3))
        along = dot(d, z)
        perp = math.sqrt(max(0.0, dot(d, d) - along * along))
        orth = max(abs(dot(col(R, a_), col(R, b_)) - (1.0 if a_ == b_ else 0.0))
                   for a_ in range(3) for b_ in range(3))
        worst_ang, worst_perp = max(worst_ang, ang), max(worst_perp, perp)
        print('  %-3s axis vs own FK %.2e rad, origin off the axis line %.2e mm, slide %+.3f mm, '
              'frame orthonormal to %.1e, spin %.4f deg' % (lab, ang, perp, along, orth,
                                                            spins[lab]['spin']))
    n_ok = 0
    for name, a, b, pad_r, width in links:
        R_ab, t_ab = armgen.relative_frame(frames[a][0], frames[a][1], frames[b][0], frames[b][1])
        try:
            route = sweepgen.sweep_route(R_ab, t_ab, pad_r, width, **dict(stops.get(a, {})))
        except ValueError as e:
            print('  %s REFUSED: %s' % (name, str(e)[:300]))
            continue
        ok, bad, num = check(R_ab, t_ab, pad_r, route, 0.0)
        n_ok += ok
        print('  %s %s->%s: %s, %s, %s; centre line %.3f mm, modules %.3f mm apart; checker %s%s'
              % (name, a, b, 'general' if route.get('general') else 'square solver',
                 route.get('attach', 'face'), route.get('family', route.get('landing')),
                 sweepgen.path_length(route), norm(t_ab), 'PASS' if ok else 'FAIL',
                 '' if ok else ': ' + '; '.join(bad)))
        print('      ' + ', '.join('%s %s' % (k, ('%.4g' % v) if isinstance(v, float) else v)
                                   for k, v in sorted(num.items())))
        if not route.get('general'):
            compare_square(R_ab, t_ab, pad_r, width, route, stops.get(a, {}))
    print('  %d of %d links planned and accepted by the checker; worst axis %.2e rad, worst '
          'origin off axis %.2e mm' % (n_ok, len(links), worst_ang, worst_perp))
    return n_ok == len(links)


def main():
    a = sys.argv[1:]
    if '--arm' in a:
        at = json.loads(a[a.index('--at') + 1]) if '--at' in a else None
        ok = arm_check(a[a.index('--arm') + 1], at)
        sys.exit(0 if ok else 1)
    quick = '--quick' in a
    jobs = int(a[a.index('--jobs') + 1]) if '--jobs' in a else 8
    outp = a[a.index('--out') + 1] if '--out' in a else '/tmp/exo481_pairs.json'
    n_back = 40 if quick else 200
    cases = forward_cases(quick)
    for c in cases:
        c['modules_overlap'] = module_gap(c['R'], c['t']) < MIN_CL
    cases += backward_cases(n_back) + impossible_cases(10 if quick else 40) + outside_cases()
    t0 = time.time()
    if jobs > 1:
        import multiprocessing
        with multiprocessing.Pool(jobs) as pool:
            res = pool.map(run_case, cases, chunksize=4)
    else:
        res = [run_case(c) for c in cases]
    for r, c in zip(res, cases):
        r['modules_overlap'] = c.get('modules_overlap', False)
    with open(outp, 'w') as f:
        json.dump(res, f, indent=0, default=str)
    print('%d cases in %.0f s -> %s' % (len(res), time.time() - t0, outp))
    report(res)
    bad = [r for r in res if r['status'] == 'BAD']
    err = [r for r in res if r['status'] == 'ERROR']
    imp = [r for r in res if r['set'] == 'impossible' and r['status'] != 'REFUSED']
    back = [r for r in res if r['set'] == 'backward']
    miss = [r for r in back if r['status'] != 'PASS']
    outs = [r for r in res if r['set'] == 'outside']
    must = [r for r in outs if r['expect'] == 'pass' and r['status'] != 'PASS']
    print('\nOUTSIDE THE FAMILY (EXO-526):')
    for r in outs:
        print('  %-72s expected %-4s got %s%s' % (r['what'], r['expect'], r['status'],
                                                 ' (NEWS: a gap case passes)'
                                                 if r['expect'] == 'gap' and r['status'] == 'PASS'
                                                 else ''))
    for r in err:
        print('  ERROR %s: %s' % (dict((k, r.get(k)) for k in ('set', 'theta', 'phi', 'along',
                                                              'across', 'what')), r['why']))
    print('\nSILENT BAD LINKS: %d (general solver %d, square solver %d)   unexpected errors: %d   '
          'impossible cases not refused: %d   known-feasible missed: %d / %d (pairgen took %d '
          'of them)   must-pass outside cases missed: %d'
          % (len(bad), sum(1 for r in bad if r.get('general')),
             sum(1 for r in bad if not r.get('general')), len(err), len(imp), len(miss),
             len(back), sum(1 for r in back if r.get('general')), len(must)))
    # EXO-526: the run FAILS on any silent bad link, any unexpected exception, any missed
    # known-feasible case and any impossible case not refused
    sys.exit(1 if bad or err or imp or miss or must else 0)


def report(res):
    def band(th):
        d = min(th, 180.0 - th)
        return ('parallel (0-1 deg off)' if d <= 1.0 else 'near parallel (1-15)' if d < 15
                else 'oblique (15-75)' if d <= 75 else 'near square (75-89.9)' if d < 89.99
                else 'square (90)')
    fw = [r for r in res if r['set'] == 'forward']
    print('\nFORWARD grid: %d cases (%d with the two module bodies overlapping)'
          % (len(fw), sum(1 for r in fw if r['modules_overlap'])))
    rows = {}
    for r in fw:
        k = (band(r['theta']), r['modules_overlap'])
        rows.setdefault(k, {'PASS': 0, 'REFUSED': 0, 'BAD': 0, 'ERROR': 0})[r['status']] += 1
    for k in sorted(rows):
        v = rows[k]
        n = sum(v.values())
        print('  %-24s %-15s %4d cases: PASS %4d (%5.1f %%)  REFUSED %4d  BAD %d  ERROR %d'
              % (k[0], 'modules overlap' if k[1] else 'modules clear', n, v['PASS'],
                 100.0 * v['PASS'] / n, v['REFUSED'], v['BAD'], v['ERROR']))
    clear = [r for r in fw if not r['modules_overlap']]
    if clear:
        print('  PASS rate with the module bodies clear: %d / %d = %.1f %%'
              % (sum(1 for r in clear if r['status'] == 'PASS'), len(clear),
                 100.0 * sum(1 for r in clear if r['status'] == 'PASS') / len(clear)))
    att = {}
    for r in fw:
        if r['status'] == 'PASS':
            att[(band(r['theta']), r['attach'], r['family'])] = att.get(
                (band(r['theta']), r['attach'], r['family']), 0) + 1
    print('  what passed, by band / attachment / family:')
    for k in sorted(att):
        print('    %-24s %-5s %-11s %d' % (k[0], k[1], k[2], att[k]))
    reasons = {}
    for r in clear:
        if r['status'] == 'REFUSED':
            w = r['why']
            key = (band(r['theta']), _reason(w))
            reasons.setdefault(key, []).append((r['theta'], r['phi'], r['along'], r['across']))
    print('  refusals with the module bodies clear, by band and first reason:')
    for k in sorted(reasons, key=lambda k: -len(reasons[k])):
        ex = reasons[k][:4]
        print('    %-24s %3d  %s   e.g. %s' % (k[0], len(reasons[k]), k[1],
                                              ', '.join('(th %g, phi %g, along %g, across %g)' % e
                                                        for e in ex)))
    for r in res:
        if r['status'] == 'BAD':
            print('  BAD: %s' % json.dumps(dict((k, r[k]) for k in r if k in
                                                ('set', 'theta', 'phi', 'along', 'across',
                                                 'witness', 'bad', 'attach', 'family'))))
    back = [r for r in res if r['set'] == 'backward']
    if back:
        print('\nBACKWARD (known feasible): %d cases, PASS %d, REFUSED %d, BAD %d'
              % (len(back), sum(1 for r in back if r['status'] == 'PASS'),
                 sum(1 for r in back if r['status'] == 'REFUSED'),
                 sum(1 for r in back if r['status'] == 'BAD')))
        for r in back:
            if r['status'] == 'REFUSED':
                print('  missed: witness %s -> %s' % (r['witness'], _reason(r['why'])))
    imp = [r for r in res if r['set'] == 'impossible']
    if imp:
        print('\nIMPOSSIBLE (module B fouls the rotor pad): %d cases, REFUSED %d, PASS %d, BAD %d'
              % (len(imp), sum(1 for r in imp if r['status'] == 'REFUSED'),
                 sum(1 for r in imp if r['status'] == 'PASS'),
                 sum(1 for r in imp if r['status'] == 'BAD')))


def _reason(w):
    """A short class for a refusal string."""
    w = w.lower()
    for key, label in (('behind axis a along u', 'ends behind axis A (departs away)'),
                       ('comes back over its own rotor pad', 'returns over the rotor pad'),
                       ('detour for plates', 'only a detour (> 3 x + 150 mm)'),
                       ('rotor pad comes', 'rotor pad fouls module B'),
                       ('rotor pad fouls', 'rotor pad fouls module B'),
                       ('pad fouls module b', 'rotor pad fouls module B'),
                       ('chord', 'rotor pad chord (square solver)'),
                       ('landing plate comes', 'plate in module A keep-out'),
                       ('module b\'s body', 'link vs module B'),
                       ('from axis b', 'link vs module B'),
                       ('from axis a below', 'link vs module A'),
                       ('cylinder under the pad', 'link vs module A'),
                       ('actuator volume', 'link in the actuator volume'),
                       ('breaks out', 'actuator opening breaks out'),
                       ('screw head', 'screw ring'),
                       ('screwdriver', 'screwdriver path'),
                       ('own landing plate', 'through its own plate'),
                       ('cannot land', 'no station lands'),
                       ('step between', 'step has no room'),
                       ('plate rim', 'plate rim past the pad flat'),
                       ('lateral offset', 'lateral offset'),
                       ('no landing and no placement', 'square solver: no placement')):
        if key in w:
            return label
    return w[:60]


if __name__ == '__main__':
    main()
