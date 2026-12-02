"""The general link method (EXO-144): ONE body primitive and ONE landing primitive.

A link is a **ribbon** - a rectangle `width` x `thickness` - swept along a **3D centre
line** made of straight runs joined by tangent bends in ANY plane, from inside the rotor
pad disk of joint N to inside the stator landing plate of joint N+1.

There are no named shapes here. `sweep_route` sizes the same route for every pair; the
'bar', 'L' and 'ramp' of `armgen` are three answers this one route gives when the pair's
own numbers differ. Nothing branches on a pattern name, and nothing is copied from a
hand-built link: every radius, thickness and margin below is a DEFAULT, stated as such.

Frames (all of `armgen`'s, unchanged):
  A   the rotor-pad module frame of joint N. The route is computed in A's (s, w, z):
      s along `u` (the stator axis projected into the pad plane, pointing at the landing),
      w = z_A x u, z along the pad axis.
  B   the stator module frame of joint N+1. The landing plate lies on its underside.

The three things that are non-negotiable and how each is met:
  * module origin + axis = the URDF joint          - untouched, `armgen.module_frame`
  * every screw hole keeps `HOLE_FLAT_RING`        - BY CONSTRUCTION on three of the four
      seating faces (see `hole_rings`), measured on the fourth
  * the actuator cutout is cleared                 - `LAND_WEB` is solved into the landing
      height, not asserted afterwards
"""
import json
import math
import os
import time

import armgen as g


# ---------------- EXO-578: the planning budget ----------------
class BudgetExceeded(Exception):
    """The any-time search's CPU deadline passed inside a step (`plan_arm` catches it and keeps
    the best complete plan it already has)."""


_DEADLINE = [None]        # WORK units (below), set by `plan_arm` for the length of one search
# EXO-608: the budget is counted in WORK, not in clock time, so the same budget gives the same
# plan on any machine and on a repeat. EXO-672: one unit is one CPU second of this laptop's
# Python 3.9 (EXO-608's weights overcounted 0.45 to 2.4 times, by arm): every costly operation
# is COUNTED where it runs (`add_work(units, kind, count)`, totals in WORK_COUNTS) and weighed
# by a least squares fit of CPU on the counts over 44 pieces of planning (windows, quick
# answers, full solves, plan_at, coverage, repair, gate) on Panda, SO-101, UR5e and YAM
# (/tmp/exo672/calib.py and fit.py): whole-arm totals within -17 to +6 percent.
WORK = [0.0]
WORK_SQUARE_ROUTE = 0.0134    # one square-solver sizing (a memo miss), beyond what it counts
WORK_GENERAL_ROUTE = 0.584    # one general-solver sizing (a memo miss of sweep_route)
WORK_GENERAL_SOLVE = 0.440    # one general-solver solve (a memo miss of pairgen)
WORK_POSE = 0.0               # one whole-arm contact test, beyond its proxies:
WORK_PROXY_MOVE = 2.82e-6     # per proxy moved,
WORK_PROXY_PAIR = 2.42e-7     # per proxy pair walked,
WORK_BOX = 1.16e-6            # per home box compared,
WORK_GJK = 4.02e-5            # per GJK run (rangegate.contacts)
WORK_GAP = 0.00496            # one module-to-module body gap (module_gap)
WORK_IK_STEP = 6.66e-5        # one damped least squares step or pool pose (rangegate.ik_solve)
WORK_IK_SCAN = 0.0117         # one nearest-seed scan of the inverse kinematics pool
WORK_MBC = 1.06e-5            # per ribbon point measured against module B
WORK_SAMPLE = 0.0             # per link surface sample made (`link_samples`)
WORK_ACT = 0.0                # per sample measured against the actuator (`actuator_check`)
WORK_RJC = 0.0                # per rotor join point measured (`rotor_join_clearance`)
WORK_ROUTE_HIT = 0.0          # per route asked for (memo hit or miss)
WORK_SPINS = 0.00852          # per link walked by `solve_spins`
WORK_SCREW = 6.84e-6          # per point tested against the screw heads (`pairgen.screw_clash`)
# (counted at weight 0: the fit puts their cost on the counts they move with)


WORK_COUNTS = {}   # EXO-672: how many of each counted operation (calibration, the search record)


def add_work(units, kind=None, count=1):
    WORK[0] += units
    if kind is not None:
        WORK_COUNTS[kind] = WORK_COUNTS.get(kind, 0) + count


def out_of_budget():
    return _DEADLINE[0] is not None and WORK[0] > _DEADLINE[0]


def check_deadline():
    if out_of_budget():
        raise BudgetExceeded('the planning budget is spent')


# ---------------- defaults (not measured constants) ----------------
# The ribbon is the pad's own thickness, so where it leaves the rotor pad it is FLUSH with
# both pad faces and the join needs no ledge, no round and no relief: the pad disk and the
# ribbon are the same 8 mm plate. That is what makes the rotor pad's two seating faces flat
# out to the rim by construction.
RIBBON_T = g.PAD_T              # 8.0 mm
# EXO-456: the ribbon WIDTH the derived mode gives every link (BuildArmGen.WIDTH_MODE). Every
# joint is the same actuator module and every link leaves it through the same rotor pad, the
# fused rotor top since EXO-370, so the width is that pad's diameter: the two ribbon walls run
# tangent to the rim (Link 1 R's construction) and the ribbon is the widest the `sweep_route`
# check `width / 2 <= pad_r` lets leave a pad of the module's radius. 2 x 26.0 = 52.0 mm.
# Note: ROTOR_PAD_R's 26 was itself measured off Link 1 R, and the PER-LINK pad_r (26 / 27) is
# still a manual input (EXO-455 item 1); 2 x MODULE_R (54) is refused by the r 26 pads.
RIBBON_W_DERIVED = 2.0 * g.ROTOR_PAD_R
BEND_R = 15.0                   # default centre-line radius of every bend
WALL_R_MIN = 5.0                # the tightest radius any boundary of a bend may be left at
LAND_WEB = 3.0                  # slab left between the actuator cutout and the ribbon
RIM_MARGIN = 1.0                # the ribbon stays in the pad plane this far past the pad rim
PLAN_MARGIN = 1.0               # straight left between the plan bend and whatever follows
MIN_RUN = 1.0                   # shortest straight run the route may contain
BURY = g.PAD_T / 2.0            # how deep the ribbon dies inside the landing plate
AXIS_SQUARE_MAX = 1e-2          # rad; the landing plate's normal must lie in the pad plane
SWITCH_BAND = 0.5               # EXO-578: the share of AXIS_SQUARE_MAX past which a refused
                                # square pair is also offered to the general solver
SQUARE_TO_GENERAL = False       # EXO-966: True offers every square pair the square family
                                # refuses to the general family (its spin re-solved by it).
                                # Off: in the refusal census (12 arms, single slides and every
                                # sign combination's quick answer) it and the collar together
                                # cleared 6 of 255 refused plans, and a general solve per refusal
                                # inside the slide scans cost Panda its repair at 450 units
AXIS_SWITCH_TOL = 1e-9          # rad; EXO-578 (Codex EXO-574): a pair AT the switch must not
                                # change solver under a rigid rotation (floating point)
CLEAR_R = max(g.MODULE_R, g.STATOR_PAD_R)       # 27: module A's stator / the previous slab
CLEAR_Z = g.MODULE_STOP_Z_TOP                   # -0.4: below this the r 27 cylinder is there
# EXO-578: ... down to here, not endlessly: module A's lowest part is its XL330 box (and the
# previous link's plate sits above it); what lies further down is another link, which the
# all-body interference check and the pose coverage judge (an endless keep-out refused YAM's
# wrist link, whose plate passes 30 mm under module Y5's body)
CLEAR_Z_BOTTOM = min(g.ACT_Z[0], g.MODULE_PROFILE[0][0]) - g.MIN_CLEARANCE
LAND_WEB_SOLVE_MARGIN = 0.01    # mm over LAND_WEB the landing is solved to (EXO-578)
# The link's own stop block sits diametrically opposite the module's stator stop block
# (158..178 deg in the module frame, exo-joint.md), which is the block it collides with:
# 168 + 180. Joint limits are deferred (EXO-41), so this is placement, not a limit.
STOP_ANGLE = 348.0
# EXO-214, kept by EXO-218: how far the EXO-181 pad chord has to stay off the link stop. The
# chord takes a straight slice off the rotor pad; the stop is what the joint stop actually
# meets, so a chord that reaches it takes the joint's own limit with it. 1.0 mm is
# MIN_CLEARANCE, the same bar every other body-to-body number in this generator is held to;
# it is a default, stated here, and there is no per-joint version of it. Only the MARGIN is
# EXO-214's - what it is measured to went back to the one solid block (EXO-218).
STOP_CHORD_MARGIN = g.MIN_CLEARANCE


def _pairgen():
    """EXO-481: the general pair solver, imported on first use (it imports this module)."""
    import pairgen
    return pairgen


def is_square(R_ab, t_ab):
    """EXO-481: does `sweep_route`'s own (square) solver take this pair? Exactly the two
    conditions it used to refuse on; everything else goes to `pairgen`."""
    num = g.landing_numbers(R_ab, t_ab)
    return 'u' in num and num['snap_axis_rad'] <= AXIS_SQUARE_MAX + AXIS_SWITCH_TOL


def _plate_depth_fn(route):
    """EXO-481: for a general route, the signed distance of an (s, w, z) point past the
    landing plate's near face along the arrival direction; None for a square route, whose
    plate is square to s and whose callers keep reading `p[0] - s_near`."""
    if not route.get('general'):
        return None
    if route.get('attach') == 'edge':
        # an EDGE entry joins the plate flush, in its plane: no face to enter, no EXO-183
        # collar (the blends are in the plate's own plane, inside its outline)
        return lambda p: float('inf')
    u, w, t1, q = route['u'], route['w'], route['t1'], route['near_pt']

    def depth(p):
        pa = [u[i] * p[0] + w[i] * p[1] + (p[2] if i == 2 else 0.0) for i in range(3)]
        return sum((pa[i] - q[i]) * t1[i] for i in range(3))
    return depth


# ---------------- small geometry helpers ----------------

def _rot2(p, a):
    c, s = math.cos(a), math.sin(a)
    return (p[0] * c - p[1] * s, p[0] * s + p[1] * c)


def _add(p, q):
    return tuple(p[i] + q[i] for i in range(len(p)))


def _mul(p, k):
    return tuple(v * k for v in p)


def _arc_mid(p0, p1, c, r):
    """A point on the minor arc from p0 to p1 about centre c (3D, radius r)."""
    m = tuple((p0[i] + p1[i]) / 2.0 for i in range(3))
    d = tuple(m[i] - c[i] for i in range(3))
    n = math.sqrt(sum(v * v for v in d))
    if n < 1e-12:
        raise ValueError('arc of %.3f mm is a half turn: no unique mid point' % r)
    return tuple(c[i] + d[i] * r / n for i in range(3))


# ---------------- the route ----------------
# EXO-158: the ORDER of the moves is not fixed. The level change may be taken on the final
# leg (the run between the pad and the plate), on the LATERAL departure leg, or split across
# the two; `sweep_route` sizes each placement and picks by rule. Nothing about the primitives
# changes - it is the same two tangent bends in the same vertical plane, on a different leg.
LEVEL_ORDERS = ('final', 'lateral', 'split')

# EXO-176: the two LANDING primitives, tried in this order. `square` is EXO-144's - the
# tongue is a strip parallel to the plate frame's own +Y, which `landing_numbers` pins to the
# rotor pad axis. `angled` frees the tongue's direction inside the plate plane and aims it
# from the disk centre at the point where the ribbon enters that plane; theta = 0 IS the
# square landing, so the two are one family and the square one is tried first.
LANDINGS = ('square', 'angled')
LAND_SHARE_STEP = 0.02      # the angled landing's plate share is scanned at this fraction
LAND_SHARE_TOL = 1e-4       # ... of the pair's lateral offset, then bisected to this
SOLVE_MARGIN = 1.0          # mm asked for BEYOND every clearance bar by the two solves that
                            # had none (EXO-182/EXO-186): the angled landing's plate share and
                            # the EXO-181 rotor-pad chord. A refusal is still at the true bar;
                            # this only keeps a SOLVED answer off the line, as SLIDE_MARGIN
                            # does for EXO-170's slide.
LAND_R_ROUNDS = 24          # how many times the landing disk may be grown to cover the
LAND_R_TOL = 1e-3           # actuator opening (EXO-186), and the mm it is solved to
LAND_R_GAIN = 1.6           # ... the growth overshoots by this, because moving the rim out by
                            # d buys only ~0.65 d of web: the tongue's blends follow the rim
LAND_R_STEP = 3.0           # mm; how coarsely the SEARCH walks (the answer is confirmed at
                            # `ACT_RING_STEP`, and grown again if the coarse walk flattered it)


def _level_advance(drop, r):
    """How much STRAIGHT RUN a level change of `drop` costs along the leg it is taken on.

    Two opposite tangent bends of radius `r`: when |drop| <= 2r they are two partial bends
    turning through `theta` and the run they need is `2 r sin theta`; beyond that they are
    two quarter turns with a VERTICAL riser between, which costs no run at all, so the cap is
    `2 r`. This is the number every placement is judged against."""
    if abs(drop) < 1e-9:
        return 0.0
    if abs(drop) <= 2.0 * r:
        th = math.acos(max(-1.0, min(1.0, 1.0 - abs(drop) / (2.0 * r))))
        return 2.0 * r * math.sin(th)
    return 2.0 * r


def _level_change(segs, p0, dh, drop, r):
    """Append one level change to `segs`: two opposite tangent bends of radius `r` in the
    vertical plane through the horizontal direction `dh`, from `p0` to `p0 + dh * adv` and
    `drop` higher. Returns (end point, advance, theta, riser length).

    `dh` is a unit vector in the (s, w) plane, so the same arithmetic serves the final leg
    (dh = +u) and the lateral departure leg (dh = the departure direction) - that is the
    whole of EXO-158's change to the primitive."""
    ds = 1.0 if drop >= 0 else -1.0
    if abs(drop) <= 2.0 * r:
        th = math.acos(max(-1.0, min(1.0, 1.0 - abs(drop) / (2.0 * r))))
        mid = 0.0
    else:
        th = math.pi / 2.0
        mid = abs(drop) - 2.0 * r
    adv = 2.0 * r * math.sin(th) + mid * math.cos(th)
    c1 = (p0[0], p0[1], p0[2] + ds * r)
    e1 = (p0[0] + dh[0] * r * math.sin(th), p0[1] + dh[1] * r * math.sin(th),
          p0[2] + ds * r * (1 - math.cos(th)))
    segs.append(('arc', p0, _arc_mid(p0, e1, c1, r), e1, c1, r))
    if mid > 0.0:
        e1 = (e1[0] + dh[0] * mid * math.cos(th), e1[1] + dh[1] * mid * math.cos(th),
              e1[2] + ds * mid * math.sin(th))
        segs.append(('line', segs[-1][3], e1))
        # EXO-608 (Codex: a 60 deg section-normal jump on a vertical riser): the riser's
        # vertical plane is the level change's own, through `dh`
        _riser_plane(segs[-1], dh)
    c2 = (e1[0] + dh[0] * r * math.sin(th), e1[1] + dh[1] * r * math.sin(th),
          e1[2] - ds * r * math.cos(th))
    e2 = (p0[0] + dh[0] * adv, p0[1] + dh[1] * adv, p0[2] + drop)
    segs.append(('arc', e1, _arc_mid(e1, e2, c2, r), e2, c2, r))
    return e2, adv, th, mid


def centre_line(alpha, w_off, r_plan, s_b, drop, r_side, s_end, back, half_w, half_t,
                l_b=None, drop_lat=0.0):
    """The route's centre line in the pad frame's (s, w, z), as a list of segments.

    Three moves, each of which may be absent when the pair does not need it:
      1. the PLAN turn - the ribbon leaves the pad disk along a straight through the pad
         axis at `alpha` to u and turns once, in a horizontal plane, onto the line
         w = `w_off` that the landing plate's axis stands on. One bend, so ANY lateral
         offset is reachable: alpha -> 90 deg puts the whole offset in the departure.
      2. the LEVEL CHANGE - two opposite tangent bends taking the ribbon from the pad plane
         down (or up) to the landing's height. `drop_lat` of it is taken on the LATERAL
         departure leg, starting `l_b` mm from the pad axis along that leg; the rest is
         taken on the final leg at `s_b`, which is where all of it used to go (EXO-158).
         Either part may be zero. The plan turn is drawn at whatever height the lateral
         part left the ribbon at.
      3. the straight run into the landing plate, ending `BURY` mm inside it.

    Returns (segments, numbers). Segments are ('line', p0, p1) and
    ('arc', p0, p_mid, p1, centre, r) with 3D points in (s, w, z).
    """
    sgn = 1.0 if w_off >= 0 else -1.0
    segs, num = [], {}
    z0 = g.PAD_T / 2.0
    drop_fin = drop - drop_lat
    z_lat = z0 + drop_lat
    if abs(alpha) > 1e-12:
        d0 = (math.cos(alpha), sgn * math.sin(alpha))
        t = r_plan * math.tan(alpha / 2.0)
        v1 = (abs(w_off) / math.tan(alpha) * 1.0, w_off)
        p_in = (v1[0] - d0[0] * t, v1[1] - d0[1] * t)
        p_out = (v1[0] + t, w_off)
        start = (-back * d0[0], -back * d0[1])
        run0 = math.hypot(p_in[0] - start[0], p_in[1] - start[1])
        # the bend's centre is r_plan to the ribbon's turning side of the incoming line
        nrm = (-sgn * d0[1], sgn * d0[0])       # left of travel when sgn>0 is +w... turn is
        cen = (p_in[0] - nrm[0] * r_plan, p_in[1] - nrm[1] * r_plan)
        if abs(drop_lat) > 1e-9:
            # EXO-158: the level change is taken HERE, on the lateral departure leg, which
            # runs out from the pad axis along d0 and is `run0` mm long before the turn.
            a0 = (d0[0] * l_b, d0[1] * l_b, z0)
            segs.append(('line', (start[0], start[1], z0), a0))
            e2, adv_l, th_l, mid_l = _level_change(segs, a0, d0, drop_lat, r_side)
            segs.append(('line', e2, (p_in[0], p_in[1], z_lat)))
            num.update(lat_l=(l_b, l_b + adv_l), lat_advance=adv_l, lat_drop=drop_lat,
                       lat_theta_deg=math.degrees(th_l), lat_mid=mid_l, lat_r=r_side)
        else:
            segs.append(('line', (start[0], start[1], z0), (p_in[0], p_in[1], z0)))
            num.update(lat_l=None, lat_advance=0.0, lat_drop=0.0, lat_theta_deg=0.0,
                       lat_mid=0.0, lat_r=None)
        p0 = (p_in[0], p_in[1], z_lat)
        p1 = (p_out[0], p_out[1], z_lat)
        c3 = (cen[0], cen[1], z_lat)
        segs.append(('arc', p0, _arc_mid(p0, p1, c3, r_plan), p1, c3, r_plan))
        num.update(plan_alpha_deg=math.degrees(alpha), plan_r=r_plan, plan_run=run0,
                   plan_s_in=p_in[0], plan_s_out=p_out[0], plan_start=start)
        s_here = p_out[0]
    else:
        if abs(drop_lat) > 1e-9:
            raise ValueError('there is no lateral leg to take the level change on: the '
                             'plate takes the offset and the route leaves straight along u')
        start = (-back, w_off)
        s_here = -back
        num.update(plan_alpha_deg=0.0, plan_r=None, plan_run=None, plan_s_in=None,
                   plan_s_out=None, plan_start=start, lat_l=None, lat_advance=0.0,
                   lat_drop=0.0, lat_theta_deg=0.0, lat_mid=0.0, lat_r=None)
    if abs(drop_fin) > 1e-9:
        segs.append(('line', (s_here, w_off, z_lat), (s_b, w_off, z_lat)))
        p0 = (s_b, w_off, z_lat)
        e2, adv, th, mid = _level_change(segs, p0, (1.0, 0.0), drop_fin, r_side)
        num.update(side_theta_deg=math.degrees(th), side_r=r_side, side_mid=mid,
                   side_s=(s_b, s_b + adv), side_advance=adv, side_drop=drop_fin)
        s_here = s_b + adv
        z_here = z_lat + drop_fin
    else:
        z_here = z_lat
        num.update(side_theta_deg=0.0, side_r=None, side_mid=0.0, side_s=None,
                   side_advance=0.0, side_drop=0.0)
    segs.append(('line', (s_here, w_off, z_here), (s_end, w_off, z_here)))
    num['final_run'] = s_end - s_here
    num['start'] = segs[0][1]
    return segs, num


def _plan_alpha(w_off, r_plan, s_limit):
    """The GENTLEST single plan turn that is finished by s = `s_limit`.

    `f(alpha) = |w_off| / tan(alpha) + r_plan tan(alpha/2)` is where the turn ends; it falls
    from +inf at alpha -> 0 to `r_plan` at 90 deg, so the smallest feasible alpha is one
    bisection. A pair whose offset cannot be taken even by a quarter turn is refused by
    name - that is the only lateral limit this method has, and it is `r_plan` mm of reach,
    not the S-bend's `2 r sin theta`."""
    if abs(w_off) < 1e-9:
        return 0.0
    if r_plan > s_limit:
        raise ValueError('the plan turn needs r %.2f mm of reach to take the %.2f mm lateral '
                         'offset and only %.2f mm are free before the next feature'
                         % (r_plan, w_off, s_limit))

    def f(a):
        return abs(w_off) / math.tan(a) + r_plan * math.tan(a / 2.0)

    lo, hi = 1e-6, math.pi / 2.0
    if f(hi) > s_limit:
        raise ValueError('impossible: f(90 deg) = %.3f > %.3f' % (f(hi), s_limit))
    for _ in range(200):
        mid = (lo + hi) / 2.0
        if f(mid) > s_limit:
            lo = mid
        else:
            hi = mid
    return hi


_RISER_H = {}


def _riser_plane(sg, dh):
    """Remember the horizontal direction of the vertical plane a vertical straight lies in."""
    if len(_RISER_H) > 20000:
        _RISER_H.clear()
    n = math.hypot(dh[0], dh[1])
    _RISER_H[_riser_key(sg)] = (dh[0] / n, dh[1] / n, 0.0)


def _riser_key(sg):
    return (tuple(round(v, 9) for v in sg[1]), tuple(round(v, 9) for v in sg[2]))


def _seg_frame(sg, p):
    """(tangent d, section depth axis n) of a path segment at a sampled point, in (s, w, z).

    EXO-578: n is the section normal the builder's sweep carries (`build_ribbon`: the profile
    starts flush in the pad plane, n = z, and is swept perpendicular to the path, rotation
    minimising). Every route of both solvers bends only in the pad plane (plan turns, about
    z) and in VERTICAL planes (level changes, the bend about w), so that frame keeps n in the
    vertical plane through the tangent, square to it, pointing up: n = unit(z - (z.d) d). The
    old rule took that vertical plane to be (s, z) always, which is right only before any plan
    turn - after one it turned the planner's section away from the swept ribbon (14.7 deg on
    Panda link_45, EXO-576). On a vertical tangent the plane's horizontal direction comes from
    the arc it lies on (or s, the side plane's own, on a straight)."""
    if sg[0] == 'line':
        d = [sg[2][k] - sg[1][k] for k in range(3)]
        npl = None
    else:
        _, p0, pm, p1, c, r = sg
        a = [p0[i] - c[i] for i in range(3)]
        b = [p1[i] - c[i] for i in range(3)]
        npl = g.cross(a, b)
        d = g.cross(npl, [p[i] - c[i] for i in range(3)])
    nn = math.sqrt(sum(v * v for v in d))
    d = [v / nn for v in d] if nn > 1e-12 else [1.0, 0.0, 0.0]
    dz = d[2]
    if abs(dz) < 1.0 - 1e-9:
        n = [-dz * d[0], -dz * d[1], 1.0 - dz * dz]
        nn = math.sqrt(sum(v * v for v in n))
        return d, [v / nn for v in n]
    h = list(_RISER_H.get(_riser_key(sg), (1.0, 0.0, 0.0))) if npl is None else [1.0, 0.0, 0.0]
    if npl is not None:
        for q in (sg[1], sg[3]):
            dq = g.cross(npl, [q[i] - sg[4][i] for i in range(3)])
            hh = math.hypot(dq[0], dq[1])
            if hh > 1e-6 * math.sqrt(g.dot(dq, dq)):
                h = [dq[0] / hh, dq[1] / hh, 0.0]
                break
    return d, [-dz * h[0], -dz * h[1], 0.0]


def _body_radial_clearance(segs, w_off, half_w, half_t, z_top=CLEAR_Z, step=0.25):
    """Smallest distance from axis A to the ribbon, over the part of it BELOW `z_top` - the
    plane under which module A's stator (and the previous link's landing plate) fill the
    r `CLEAR_R` cylinder. Returns (distance, point) or (None, None) when nothing is down
    there. The ribbon's width band is continuous, so the nearest w is 0 when the band
    straddles the axis and the nearer edge otherwise."""
    # EXO-578: measured on the section the sweep builds (`_seg_frame`), whose width need not
    # lie along w after a plan turn: each sample's width band is a segment, and its nearest
    # point to axis A in plan is found exactly. `w_off` is kept for the callers (unused).
    best, at = None, None
    for sg in segs:
        for p in _sample(sg, step):
            d, n = _seg_frame(sg, p)
            wd = g.cross(d, n)
            for k in (-1.0, 0.0, 1.0):
                c = [p[i] + n[i] * half_t * k for i in range(3)]
                ea = [c[i] - wd[i] * half_w for i in range(3)]
                eb = [c[i] + wd[i] * half_w for i in range(3)]
                if (min(ea[2], eb[2]) >= z_top or max(ea[2], eb[2]) <= CLEAR_Z_BOTTOM):
                    continue
                vx, vy = eb[0] - ea[0], eb[1] - ea[1]
                L2 = vx * vx + vy * vy
                f = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, -(ea[0] * vx + ea[1] * vy) / L2))
                q = tuple(ea[i] + (eb[i] - ea[i]) * f for i in range(3))
                if q[2] >= z_top or q[2] <= CLEAR_Z_BOTTOM:
                    continue
                r = math.hypot(q[0], q[1])
                if best is None or r < best:
                    best, at = r, q
    return best, at


def _sample(sg, step):
    if sg[0] == 'line':
        p0, p1 = sg[1], sg[2]
        L = math.sqrt(sum((p1[i] - p0[i]) ** 2 for i in range(3)))
        n = max(2, int(L / step) + 1)
        return [tuple(p0[i] + (p1[i] - p0[i]) * k / (n - 1.0) for i in range(3))
                for k in range(n)]
    _, p0, pm, p1, c, r = sg
    a0 = [p0[i] - c[i] for i in range(3)]
    a1 = [p1[i] - c[i] for i in range(3)]
    dotv = sum(a0[i] * a1[i] for i in range(3)) / (r * r)
    ang = math.acos(max(-1.0, min(1.0, dotv)))
    n = max(3, int(r * ang / step) + 1)
    out = []
    for k in range(n):
        t = k / (n - 1.0)
        if ang < 1e-12:
            out.append(p0)
            continue
        s0 = math.sin((1 - t) * ang) / math.sin(ang)
        s1 = math.sin(t * ang) / math.sin(ang)
        out.append(tuple(c[i] + a0[i] * s0 + a1[i] * s1 for i in range(3)))
    return out


def _module_b_clearance(segs, num, half_w, half_t, step=0.5, collar=0.0, s_near=None):
    """Smallest gap between the ribbon and module B's own body - the r `CLEAR_R` cylinder
    about axis B over the stator's own z range. The landing plate sits BELOW that range, so
    the buried end of the ribbon is not a false positive. Returns (gap, point) or (None, None)
    when the ribbon never comes alongside module B.

    `collar` is EXO-183: the EXO-151 inside fillet puts a collar of that radius all the way
    round the ribbon where it enters the landing plate, and the collar is material like any
    other. It only exists within `collar` mm of the plate's near face, so the section is
    grown there and nowhere else - measuring the body that actually gets built, instead of
    the bare swept ribbon."""
    u, w, t_ab, z_s = num['u'], num['w'], num['t_ab'], num['z_s']
    lo, hi = g.STATOR_UNDERSIDE_Z, 0.0
    best, at = None, None
    n_pts = 0
    for sg in segs:
        pts_ = _sample(sg, step)
        n_pts += len(pts_)
        for p in pts_:
            d, n = _seg_frame(sg, p)
            wd = g.cross(d, n)
            grow = (collar if (collar > 0.0 and s_near is not None
                               and abs(p[0] - s_near) <= collar) else 0.0)
            h_t, h_w = half_t + grow, half_w + grow
            for kt in (-1.0, 0.0, 1.0):
                for kw in (-1.0, 0.0, 1.0):
                    q = [p[i] + n[i] * h_t * kt + wd[i] * h_w * kw for i in range(3)]
                    pa = [u[i] * q[0] + w[i] * q[1] + (q[2] if i == 2 else 0.0)
                          for i in range(3)]
                    dv = [pa[i] - t_ab[i] for i in range(3)]
                    along = g.dot(dv, z_s)
                    if not (lo <= along <= hi):
                        continue
                    perp = math.sqrt(max(0.0, g.dot(dv, dv) - along ** 2))
                    if best is None or perp < best:
                        best, at = perp, q
    add_work(WORK_MBC * n_pts, 'mbc', n_pts)
    return best, at


_ROUTE_MEMO = {}
ROUTE_MEMO_MAX = 4096           # square routes kept per process (EXO-526: the slide and range
                                # solves re-ask the same pairs many times; pairgen has its own)


def sweep_route(R_ab, t_ab, pad_r, width, thickness=RIBBON_T, web=LAND_WEB,
                stop_angle=None, stop_half=10.0, stop_h=g.STOP_H, stop_why=None,
                landings=LANDINGS, plate_check=True, share=None, window=None,
                joint_stop_arc=None, stop_r_out=None, joint_stop_r_out=None, stop_shape=None,
                stop_r_in=None, variant=0, **stop_info):
    """`_sweep_route`, remembered: the same pair asked again (to the last bit) returns a
    shallow copy of the same answer, or raises the same refusal (EXO-526). `window` (the
    joint's travel the stop was sized for, EXO-608), `joint_stop_arc` (the stator's block,
    EXO-672) and the strong stop's outer radii and shape (EXO-672: the lug outside the pad,
    which the range gate's proxies carry) do not change the route; nor do the other fields of
    a stop (EXO-916 2, `stop_info`: its lane, roots, buttress, pad ear and strength)."""
    key = (tuple(tuple(round(v, 12) for v in r) for r in R_ab),
           tuple(round(v, 9) for v in t_ab), pad_r, width, thickness, web,
           stop_angle, stop_half, stop_h, stop_why, tuple(landings), plate_check, share,
           variant)
    hit = _ROUTE_MEMO.get(key)
    if hit is None:
        sq_ = is_square(R_ab, t_ab)
        add_work(WORK_SQUARE_ROUTE if sq_ else WORK_GENERAL_ROUTE,
                 'route_square' if sq_ else 'route_general')
        try:
            hit = (_sweep_route(R_ab, t_ab, pad_r, width, thickness, web, stop_angle,
                                stop_half, stop_h, stop_why, landings, plate_check, share,
                                variant),
                   None)
        except ValueError as e:
            hit = (None, str(e))
            _n = g.landing_numbers(R_ab, t_ab)
            if (share is None and is_square(R_ab, t_ab)
                    and (SQUARE_TO_GENERAL
                         or _n['snap_axis_rad'] > AXIS_SQUARE_MAX * SWITCH_BAND)):
                # EXO-578: a pair NEAR the switch (snapped by more than half of what the square
                # solver allows) that the square solver refuses is offered to the general
                # solver too, so the verdict does not jump where the two families meet.
                # EXO-966: every square pair the square family refuses is (SQUARE_TO_GENERAL):
                # the general family's other attachments, senses and the edge entry are links
                # too, and a refusal costs the plan the whole arm
                try:
                    r2 = _pairgen().general_route(R_ab, t_ab, pad_r, width, thickness=thickness,
                                                  web=web, stop_angle=stop_angle,
                                                  stop_half=stop_half, stop_h=stop_h,
                                                  stop_why=stop_why, plate_check=plate_check,
                                                  variant=variant)
                    r2['square_refused'] = str(e)
                    hit = (r2, None)
                except ValueError as e2:
                    hit = (None, '%s; the general solver too: %s' % (e, e2))
        if len(_ROUTE_MEMO) >= ROUTE_MEMO_MAX:
            _ROUTE_MEMO.clear()
        _ROUTE_MEMO[key] = hit
    add_work(WORK_ROUTE_HIT, 'route_call')
    if hit[0] is None:
        raise ValueError(hit[1])
    return dict(hit[0])


def _sweep_route(R_ab, t_ab, pad_r, width, thickness=RIBBON_T, web=LAND_WEB,
                 stop_angle=None, stop_half=10.0, stop_h=g.STOP_H, stop_why=None,
                 landings=LANDINGS, plate_check=True, share=None, variant=0):
    """Size the one route for one joint pair. Raises ValueError naming the number that fails.

    `plate_check=False` only REPORTS an actuator opening that breaks out of the plate outline
    instead of refusing it (EXO-187). It exists so that a refused pair can still be sized and
    measured as evidence (tests); `BuildArmGen` never passes it and builds nothing refused.

    `share` FORCES the angled landing's plate share instead of solving for it, so that the
    claim 'the share is the smallest one that routes' can be checked by sizing at a hair less
    and watching it refuse (EXO-186). The builder never passes it either.

    Returns a dict with the 3D centre line (`path`, in the pad frame's (s, w, z)), the
    ribbon's cross section, the landing plate's outline and every number the report needs.
    """
    num = g.landing_numbers(R_ab, t_ab)
    if 'u' not in num or num['snap_axis_rad'] > AXIS_SQUARE_MAX + AXIS_SWITCH_TOL:
        # EXO-481: the pair is NOT square (parallel or oblique axes). These two conditions
        # used to refuse it (EXO-471); the general pair solver routes it instead - the same
        # ribbon, attachments and checks plus ONE bend about the plates' common line. A
        # square pair never reaches this line, so G1 and Luna size exactly as before.
        return _pairgen().general_route(R_ab, t_ab, pad_r, width, thickness=thickness,
                                        web=web, stop_angle=stop_angle, stop_half=stop_half,
                                        stop_h=stop_h, stop_why=stop_why,
                                        plate_check=plate_check, variant=variant)
    P = _pairgen()
    # EXO-526: the section must be flush with both pads and the link stop must overlap the
    # joint stop, or the pair is refused by name (the same rule as the general solver)
    P.attachment_check(pad_r, P.Section(width, thickness))
    # EXO-526 (EXO-513 item 2): the plate is drawn on the SNAPPED axis (up to AXIS_SQUARE_MAX
    # off) while the opening and the inserts are cut along the true one, so on the plate's
    # faces they shift by up to |ZETA_FREE| |z_B - z_s| plus the tilt's second order. Every
    # web and stator ring bar is raised by that bound, so what is built keeps LAND_WEB and
    # HOLE_FLAT_RING on both faces (the legacy planner keeps the old bars)
    _zb = num['z_b']
    _dz = math.sqrt(sum((_zb[i] - num['z_s'][i]) ** 2 for i in range(3)))
    snap_bound = (abs(g.STATOR_UNDERSIDE_Z - g.PAD_T) + 100.0) * _dz
    # EXO-578: the web is SOLVED a hair over the bar, so a measurement of a link solved exactly
    # to 3.0 cannot read it as 2.99999 (xArm 6/7 link_56, gen-v0)
    web = web + snap_bound + LAND_WEB_SOLVE_MARGIN
    half_w, half_t = width / 2.0, thickness / 2.0
    u, w = num['u'], num['w']
    axial, y_sign = num['axial'], num['y_sign']
    w_off = num['w_off']
    # EXO-181: the link's own rotor join, measured against module B's body and cut back by one
    # chord when it has to be. Solved once - it depends on the pair and the pad radius and on
    # nothing the route chooses - and refused by name when no chord works.
    pad_trim, pad_info = solve_pad_trim(num, pad_r)
    stop_margins = []
    if pad_trim is not None:
        # the chord takes material off the pad, so the two features that live ON the pad have
        # to survive it whole: the link's own stop, and the fused rotor top under the pad
        # (EXO-370, r 18). A chord that would cut either is a refusal, by name.
        _ang = STOP_ANGLE if stop_angle is None else stop_angle
        # EXO-208: the stop is no longer always a thin +/-5 deg sliver - the rule hands J4
        # 165 deg of arc - so the chord is checked against the WHOLE outline, not against
        # two edges and a centre line. EXO-218: that outline is the ONE solid block again,
        # and the chord has to MISS it by `STOP_CHORD_MARGIN`, not merely graze it.
        # `stop_block_points` is the same discretisation `link_samples` uses.
        _checks = [('the link\'s stop block at %.3f +/- %.3f deg' % (_ang, stop_half),
                    g.stop_block_points(_ang, stop_half, pad_r), STOP_CHORD_MARGIN)]
        _checks.append(('the fused rotor top (r %.0f)' % g.TOP_DISK_R, g.top_rim_points(), 0.0))
        for _what, _pts, _need in _checks:
            _d = min(px * pad_trim[0] + py * pad_trim[1] - pad_trim[2] for px, py in _pts)
            if _need > 0.0:
                stop_margins.append((_what, _d))
            if _d < _need - 1e-9:
                raise ValueError('the %.3f mm chord the rotor pad needs to clear module B '
                                 '(EXO-181) %s %s'
                                 % (pad_info['depth'],
                                    'would cut %.3f mm into' % -_d if _d < 0.0
                                    else 'comes %.3f mm of (need %.1f)' % (_d, _need),
                                    _what))
    # The ribbon travels along +u, so it meets the plate's NEARER face first whichever way
    # round the stator sits; the far one is the face it never reaches.
    s_near, s_far = num['s_slab']
    if half_w > pad_r:
        raise ValueError('a %.1f mm ribbon is wider than the r %.1f rotor pad it leaves '
                         '(%.2f mm per side)' % (width, pad_r, half_w - pad_r))

    # ---- 1. how high the ribbon arrives, and therefore how long the tongue is.
    # The landing sits `web` past the actuator OPENING's reach, measured in the TRUE stator
    # frame where the actuator is, so the module's rotation moves it. The opening is the
    # XL330's footprint grown by `ACT_OPEN_MARGIN` (0.1 since EXO-419, 0.2 in EXO-415, 0 in EXO-193), so
    # `cut_reach_clear` is the opening's edge and the web is plate between the OPENING and
    # the ribbon. The ribbon stays in the rotor pad's
    # plane when the opening lets
    # it and moves exactly as far as it must otherwise: the ONE rule that makes link_12/34
    # flat plates and link_23/45 bars.
    cut_clear = num['cut_reach_clear']
    y_min = cut_clear + web + half_t
    z_pref = g.PAD_T / 2.0
    z_arr = min(z_pref, axial - y_min) if y_sign < 0 else max(z_pref, axial + y_min)
    y_land = y_sign * (z_arr - axial)
    y_end = y_land + half_t
    cut_web = (y_land - half_t) - cut_clear
    drop = z_arr - z_pref

    # ---- 2. where the ribbon may leave the pad plane: past the rim, past the flat every
    # screw head needs, and far enough out that nothing below the stator stop block's top
    # face enters the r 27 cylinder. Solved, not assumed. `s_flat` is a DISTANCE FROM THE
    # PAD AXIS, measured along whichever leg the ribbon leaves the plane on.
    s_flat = max(pad_r + RIM_MARGIN, g.rotor_flat_needed(u))
    r_side = max(BEND_R, half_t + WALL_R_MIN)
    r_plan = max(BEND_R, half_w + WALL_R_MIN)
    s_end = s_near + BURY
    back = max(0.0, math.sqrt(max(0.0, pad_r ** 2 - half_w ** 2)) - 1.0)
    need_adv = _level_advance(drop, r_side)
    x_sign = y_sign * num['u_sign']

    # ---- 3. THE ORDER OF THE MOVES (EXO-158). The route has two moves to make - a plan
    # turn for the lateral offset and a level change for the landing's height - and used to
    # take them in ONE fixed order: turn first, then change level on the run between the pad
    # and the plate. That run is the SHORTEST leg the route has, so a pair whose plate stands
    # close to the pad was refused however much room its departure had (EXO-148). The order
    # is now free: the level change goes on the final leg, on the LATERAL departure leg, or
    # split across the two, and each placement is sized in full and checked in full.
    #
    # ---- and THE DIRECTION OF THE TONGUE (EXO-176). All of the above still assumes the
    # landing is SQUARE: the plate's tongue is a strip parallel to the plate frame's own +Y,
    # which `landing_numbers` pins to the rotor pad axis, so the only way to reach past the
    # actuator cutout is to arrive HIGHER or LOWER. The plate is a flat disk and its plane
    # carries two free directions, not one; the second landing primitive lets the tongue run
    # along any of them, AIMED FROM THE DISK CENTRE AT THE POINT WHERE THE RIBBON ENTERS THE
    # PLANE. A pair that has lateral offset to spare then spends it INSIDE the plate plane,
    # where it costs no straight run at all, instead of climbing (EXO-173's 25.45 mm).
    # theta = 0 is the square landing exactly, so the two primitives are one family and the
    # chooser tries the square one first.

    def _plan(w_route, s_limit):
        """The one plan turn that takes `w_route` of lateral before `s_limit`, or raise."""
        alpha = _plan_alpha(w_route, r_plan, s_limit)
        run0 = abs(w_route) / math.sin(alpha) - r_plan * math.tan(alpha / 2.0)
        if run0 < MIN_RUN:
            raise ValueError('the departure straight would be %.2f mm (need %.1f)'
                             % (run0, MIN_RUN))
        return alpha, run0

    def _flat_station(drop_v, s_from):
        """Push the level change's start station out along the final leg until nothing below
        the pad plane enters the r CLEAR_R cylinder. Returns (s_b, clearance, point)."""
        s_b, clear, at = s_from, None, None
        for _ in range(400):
            probe, _n = centre_line(0.0, 0.0, r_plan, s_b, drop_v, r_side, s_end,
                                    back, half_w, half_t)
            clear, at = _body_radial_clearance(probe, 0.0, half_w, half_t)
            if clear is None or clear >= CLEAR_R + g.MIN_CLEARANCE:
                return s_b, clear, at
            s_b += 0.1
        raise ValueError('no start station keeps the ribbon %.1f mm clear of the r %.1f '
                         'cylinder under the pad' % (g.MIN_CLEARANCE, CLEAR_R))

    def _finish(order, land, alpha, w_route, why_off, drop_lat, l_b, l_flat, s_b,
                clear, at, slack=0.0):
        """Every check the route has to pass, and the route dict. Shared by both landings:
        the two primitives differ ONLY in where the tongue points and how far it reaches.

        `slack` raises every clearance bar by that much (EXO-186/EXO-182). It is what the
        angled landing SOLVES its plate share against, so the share it settles on is never the
        one that clears by a micron - the same thing `SLIDE_MARGIN` does for EXO-170's slide.
        The square landing has no share to solve, so it is sized at slack 0 and the five
        square links do not move."""
        drop = land['drop']
        # EXO-186: the landing plate's own disk is not `STATOR_PAD_R` by assumption. The
        # actuator opening is fixed in the TRUE frame B and the tongue is not, so wherever
        # the spin puts the two relative to each other the plate has to COVER the opening
        # with `web` of plate all round it. The disk radius is therefore SOLVED, the same
        # shape of solve as the angled share: grow until it passes, then bisect back to the
        # smallest radius that still does. A landing whose tongue already covers the opening
        # - link_12/23/45/56 - passes at `STATOR_PAD_R` on the first draw and does not move.
        def _draw(r, coarse=True):
            eds = g.flange_edges(land['y_wall'], land['x_off'], land['half_w_t'], r,
                                 overhang='crown')
            fl, yb_, _tp = g.flange_outline(land['y_wall'], land['half_w_t'], r,
                                            x_off=land['x_off'], edges=eds,
                                            end_pts=land['end_pts'])
            # the SEARCH walks the opening and the outline coarsely - it is looking for a
            # radius, and the corners (where the web is thinnest) are walked either way; the
            # radius it settles on is then confirmed at full resolution below.
            bo, wmin, _wat = opening_in_plate(num, land['R_t'], fl,
                                              step=LAND_R_STEP if coarse else ACT_RING_STEP,
                                              poly_step=LAND_R_STEP if coarse else None)
            return eds, fl, yb_, bo, wmin

        land_r, land_r_walk = g.STATOR_PAD_R, []
        edges, flange, y_blend, _bo, _wmin = _draw(land_r)
        land_r_walk.append((land_r, _wmin))
        if _bo is not None or _wmin < web:
            lo, hi, ok = land_r, land_r, None
            for _ in range(LAND_R_ROUNDS):
                lo = hi
                hi += max(web - _wmin, LAND_R_TOL) * LAND_R_GAIN + LAND_R_TOL
                eds, fl, yb_, _bo, _wmin = _draw(hi)
                land_r_walk.append((hi, _wmin))
                if _bo is None and _wmin >= web:
                    ok = (hi, eds, fl, yb_)
                    break
            if ok is None:
                raise ValueError('the landing plate cannot be grown to cover the actuator '
                                 'opening: %d rounds from r %.1f (%s) and the thinnest plate '
                                 'round the opening is still under %.1f mm'
                                 % (LAND_R_ROUNDS, g.STATOR_PAD_R,
                                    ', '.join('r %.3f -> %.3f' % w for w in land_r_walk),
                                    web))
            # the SMALLEST radius that covers it, to LAND_R_TOL - bracketed, never assumed
            while ok[0] - lo > LAND_R_TOL:
                mid = (lo + ok[0]) / 2.0
                eds, fl, yb_, _bo, _wmin = _draw(mid)
                if _bo is None and _wmin >= web:
                    ok = (mid, eds, fl, yb_)
                else:
                    lo = mid
            land_r, edges, flange, y_blend = ok
            land_r_walk.append((land_r, web))
            # confirm at full resolution, and grow again if the coarse walk flattered it
            for _ in range(LAND_R_ROUNDS):
                eds, fl, yb_, _bo, _wmin = _draw(land_r, coarse=False)
                land_r_walk.append((land_r, _wmin))
                if _bo is None and _wmin >= web:
                    land_r, edges, flange, y_blend = land_r, eds, fl, yb_
                    break
                land_r += max(web - _wmin, LAND_R_TOL) * LAND_R_GAIN + LAND_R_TOL
            else:
                raise ValueError('the landing plate cannot be grown to cover the actuator '
                                 'opening: from r %.1f (%s) the thinnest plate round the '
                                 'opening is still under %.1f mm'
                                 % (g.STATOR_PAD_R,
                                    ', '.join('r %.3f -> %.3f' % w for w in land_r_walk),
                                    web))
        segs, nums = centre_line(alpha, w_route, r_plan, s_b, drop, r_side, s_end, back,
                                 half_w, half_t, l_b=l_b, drop_lat=drop_lat)
        if abs(drop) > 1e-9:
            clear, at = _body_radial_clearance(segs, w_route, half_w, half_t)
            if clear is not None and clear < CLEAR_R + g.MIN_CLEARANCE + slack:
                raise ValueError('the ribbon comes %.2f mm from axis A at (s %.2f, z %.2f), '
                                 'inside the r %.1f cylinder plus %.1f mm'
                                 % (clear, at[0], at[2], CLEAR_R, g.MIN_CLEARANCE))
        clear_p, at_p = _plate_radial_clearance(num, land, flange)
        if clear_p is not None and clear_p < CLEAR_R + g.MIN_CLEARANCE + slack:
            raise ValueError('the landing plate itself comes %.2f mm from axis A at '
                             '(s %.2f, w %.2f, z %.2f), below z %.1f where module A\'s own '
                             'body fills the r %.1f cylinder (need %.1f mm outside it)'
                             % (clear_p, at_p[0], at_p[1], at_p[2], CLEAR_Z, CLEAR_R,
                                g.MIN_CLEARANCE))
        # EXO-481: `_plate_radial_clearance` reads the plate's w off the A-frame y components
        # (right only when u = +x_A) and walks only the outline, never the cut at CLEAR_Z, so it
        # let YAM's link_Y45 plate through module A (20 mm inside it at 13df77e). The same bar,
        # measured frame-true over the plate's whole area, refuses what it misses; the number
        # it reports above is left as it was.
        (m_true, at_true, _w), plate_pa = _pairgen().plate_vs_a(num, land['R_t'], flange, pad_r)
        if m_true is not None and m_true < slack - 1e-9:
            raise ValueError('the landing plate comes %.3f mm inside the r %.1f + %.1f cylinder '
                             'under module A at A (%.2f, %.2f, %.2f), measured frame-true over '
                             'its whole area (EXO-481)'
                             % (-m_true, CLEAR_R, g.MIN_CLEARANCE, at_true[0], at_true[1],
                                at_true[2]))
        clear_b, at_b = _module_b_clearance(segs, num, half_w, half_t)
        if clear_b is not None and clear_b < CLEAR_R + g.MIN_CLEARANCE + slack:
            raise ValueError('the ribbon passes %.2f mm from axis B alongside module B\'s '
                             'own body (need %.1f mm outside r %.1f)'
                             % (clear_b, g.MIN_CLEARANCE, CLEAR_R))
        # EXO-183: the EXO-151 inside fillet puts a collar of `ELBOW_R_IN` all the way round
        # the ribbon where it enters the plate, and that collar is material. It is a BLEND,
        # not body, so what it has to do is not enter module B - `CLEAR_R`, not
        # `CLEAR_R + MIN_CLEARANCE`, which is the ribbon's own bar above. The number is
        # carried and reported either way.
        clear_c, at_c = _module_b_clearance(segs, num, half_w, half_t,
                                            collar=ELBOW_R_IN, s_near=s_near)
        if clear_c is not None and clear_c < CLEAR_R + slack - 1e-9:
            raise ValueError('the EXO-151 collar the ribbon carries where it enters the '
                             'plate reaches %.3f mm from axis B, %.3f mm inside module B\'s '
                             'own r %.1f body' % (clear_c, CLEAR_R - clear_c, CLEAR_R))
        for i, sg in enumerate(segs):
            if sg[0] != 'line':
                continue
            L = math.sqrt(sum((sg[2][k] - sg[1][k]) ** 2 for k in range(3)))
            if L < MIN_RUN:
                raise ValueError('route run %d is only %.3f mm long (need %.1f): the pair has '
                                 'no room between the pad, the bend and the landing plate'
                                 % (i, L, MIN_RUN))

        route = {
            'path': segs, 'width': width, 'thickness': thickness, 'pad_r': pad_r,
            'u': u, 'w': w, 'numbers': num, 'flange': flange, 'y_end': land['y_end'],
            'y_blend': y_blend, 'edges': edges, 'y_land': land['y_land'],
            'z_arr': land['z_arr'],
            's_near': s_near, 's_far': s_far, 's_land': num['s_land'],
            'w_off': w_off, 'w_route': w_route, 'x_off': land['x_off'],
            # the plate's share of the lateral offset: 0-or-1 for the square landing (x_off),
            # any fraction for the angled one (the tongue's aim); w_route takes the rest
            'share': 0.0 if abs(w_off) < 1e-9 else (w_off - w_route) / w_off,
            'offset_taken_by': why_off,
            'drop': drop, 'cut_web': land['cut_web'], 'cut_reach': land['cut_reach'],
            'cut_reach_act': land['cut_reach_act'],
            's_b': s_b, 's_flat': s_flat, 's_end': s_end, 'back': back,
            'l_b': l_b, 'l_flat': l_flat, 'drop_lat': drop_lat, 'drop_fin': drop - drop_lat,
            'level_order': order, 'level_need': _level_advance(drop, r_side),
            'clearance_a': clear, 'clearance_at': at, 'clearance_b': clear_b,
            'clearance_b_collar': clear_c, 'clearance_b_collar_at': at_c,
            'R_b': num['R_b'], 'bury': BURY, 'blend_r': tuple(e['r'] for e in edges),
            'stop_angle': STOP_ANGLE if stop_angle is None else stop_angle,
            'stop_half': stop_half, 'stop_h': stop_h,
            # EXO-214/EXO-218: how far the EXO-181 chord - when there is one - stayed off
            # the stop block. Empty when no chord was cut.
            'stop_chord_margins': tuple(stop_margins),
            # EXO-204: where the three numbers above came from. None = the placement-only
            # default at the top of this file (diametrically opposite the module's joint
            # stop), which limits nothing; `armgen.limited_joint` fills this in with the
            # joint whose URDF limits it sized the block from.
            'stop_why': stop_why or ('placement only, %.0f deg = the module joint stop + 180 '
                                     '(no joint limit designed)' % STOP_ANGLE),
            # EXO-176: the landing primitive and where its tongue points
            'landing': land['kind'], 'tongue_deg': math.degrees(land['theta']),
            'R_t': land['R_t'], 'x_t': land['x_t'], 'y_t': land['y_t'],
            'tongue_half_w': land['half_w_t'], 'r_land': land['r_land'],
            'foot_box': land['foot_box'], 'tongue_why': land['why'],
            'tongue_end': land['end_pts'] or [(land['x_off'] + land['half_w_t'],
                                               land['y_end']),
                                              (land['x_off'] - land['half_w_t'],
                                               land['y_end'])],
            'y_round': land['y_round'], 'y_wall': land['y_wall'],
            # EXO-186: the landing disk the outline was actually drawn on, and the walk
            'land_r': land_r, 'land_r_walk': land_r_walk,
            'clearance_plate': clear_p, 'clearance_plate_at': at_p,
            # EXO-181: the rotor pad's chord, and the gap it buys
            'pad_trim': pad_trim, 'pad_outline': g.pad_outline(pad_r, pad_trim),
            'pad_trim_depth': g.pad_trim_depth(pad_r, pad_trim),
            'clearance_pad': pad_info['gap'], 'clearance_pad_0': pad_info['gap0'],
            'pad_trim_why': pad_info['why'],
        }
        route.update(nums)
        route['cut_gap'] = cut_gap(route)
        # EXO-187: nothing the builder makes for this route, other than the landing plate
        # the opening is cut through, may sit inside the actuator's exclusion volume.
        act = actuator_check(route)
        route.update({'act_clear': act['clear'], 'act_clear_at': act['at'],
                      'act_part': act['part'], 'act_gap': act['gap'],
                      'act_gap_part': act['gap_part'],
                      'act_collar_gap': act['collar_gap'],
                      'act_margin': act['m'], 'cable_exit': act['cable_exit'],
                      'cable_exit_part': act['cable_exit_part']})
        route.update(plate_opening(route))
        if plate_check and not route['act_opening_in_plate']:
            bx, by = route['act_breakout_at']
            raise ValueError('the actuator opening (the XL330 grown by %.1f mm) breaks out of '
                             'the landing plate\'s outline at module B (x %.2f, y %.2f): the '
                             'plate has no web there and the plate beyond that edge would be '
                             'cut loose (EXO-187; the outline is EXO-186\'s to grow)'
                             % (act['m'], bx, by))
        if act['clear'] < -1e-9:
            raise ValueError('the %s has material inside the actuator volume - the XL330 '
                             'grown by %.1f mm - %.3f mm deep at module B (x %.2f, y %.2f, '
                             'z %.2f); EXO-187 refuses it rather than cut it'
                             % (act['part'],
                                0.0 if act['part'] == COLLAR_PART else act['m'],
                                -act['clear'], act['at'][0], act['at'][1], act['at'][2]))
        # EXO-526: nothing of the link may stand ON a screw or its head (YAM link_Y12's plate
        # stood on two rotor pad screws); the straight driver path is reported only
        _rib = [p for part, p in link_samples(route) if part in ('ribbon', COLLAR_PART)]
        hd, hd_what, hd_ang = P.head_clash(num, _rib, plate_pa)
        if hd is not None and COLLAR_YIELDS:
            # EXO-966: a blend never stands on a screw head. Where the EXO-151 collar alone
            # meets one (the plate stands over the rotor pad, its fillet over a head), the
            # link is drawn without it: a plain inside corner there, the section unchanged
            _bare = [p for part, p in link_samples(route, collar=0.0) if part == 'ribbon']
            if P.head_clash(num, _bare, plate_pa)[0] is None:
                route['collar_r'] = 0.0
                route['collar_why'] = ('EXO-966: no collar: the %.1f mm fillet would stand %.3f '
                                       'mm inside the %s screw head at %.0f deg'
                                       % (ELBOW_R_IN, hd, hd_what, hd_ang))
                _rib, hd = _bare, None
        if hd is not None:
            raise ValueError('the link stands on the %s screw at %.0f deg, %.3f mm inside its '
                             'head (r %.1f, %.1f mm over the seat), EXO-526'
                             % (hd_what, hd_ang, hd, P.HEAD_R, P.HEAD_H + g.MIN_CLEARANCE))
        route['driver_path'] = P.driver_path(num, _rib, plate_pa)
        hv = P.head_volume_clash(dict(route, numbers=num, flange=flange, R_t=land['R_t']))
        if hv is not None:
            raise ValueError('the link\'s %s stands on the %s screw head at %.0f deg (volume '
                             'test, EXO-578)' % (hv[2], hv[0], hv[1]))
        route['rings'] = hole_rings(route)
        route['snap_bound'] = snap_bound
        bad = [h for h in route['rings']
               if h['ring'] < g.HOLE_FLAT_RING + (snap_bound if h['pad'] == 'stator' else 0.0)
               - 1e-9]
        if bad:
            raise ValueError('a screw head would not seat flat: %s'
                             % '; '.join('the %s pad hole at %.0f deg has %.3f mm of flat '
                                         'ring on its %s face, taken by %s'
                                         % (h['pad'], h['angle'], h['ring'], h['face'],
                                            h['bound']) for h in bad))
        if land['cut_web'] < web + slack - 1e-9:
            raise ValueError('only %.3f mm of plate between the actuator cutout and the '
                             'ribbon (need %.1f)' % (land['cut_web'], web))
        return route

    def _sized(order):
        """The SQUARE landing (EXO-144/158), unchanged: the tongue is a strip parallel to the
        plate frame's +Y and the level change is placed by `order`. Raises ValueError naming
        the number that refuses it."""
        # (a) WHO TAKES THE LATERAL OFFSET. One solved split, not two shapes: the route's
        # single plan turn takes it when the leg before the next feature is long enough for
        # the turn a ribbon this wide has to make (r_plan = width/2 + WALL_R_MIN), and the
        # plate's tongue takes it when it is not. A 52 mm ribbon needs 31 mm of reach and
        # link_12's plate is 24.5 mm from the pad axis, so there the plate takes it.
        # Where the turn has to be FINISHED depends on the order: with the level change on
        # the final leg it must be over before that starts, as it always had to be; with the
        # level change on the lateral leg the turn only has to be over before the landing.
        if order == 'final':
            s_limit = (s_flat if abs(drop) > 1e-9 else s_near) - PLAN_MARGIN
        else:
            # EXO-526 (EXO-513 item 4): finished MIN_RUN before the plate's near face, not up
            # to BURY - MIN_RUN inside the plate (the G1 / Luna legacy planner keeps the old)
            s_limit = s_near - MIN_RUN
        alpha, w_route, why_off = 0.0, 0.0, 'no lateral offset'
        if abs(w_off) >= 1e-9:
            try:
                alpha, _run0 = _plan(w_off, s_limit)
                w_route, why_off = w_off, 'the route: one %.2f deg plan turn, r %.1f' % (
                    math.degrees(alpha), r_plan)
            except ValueError as e:
                alpha, w_route = 0.0, 0.0
                why_off = 'the plate: the route cannot turn here (%s)' % e
        if order != 'final' and abs(w_route) < 1e-9:
            raise ValueError('there is no lateral leg: the plate takes the whole %.2f mm '
                             'offset and the route leaves straight along u' % w_off)

        # (b) WHERE THE LEVEL CHANGE GOES. `need_adv` mm of straight run, on the leg this
        # order names, starting no closer to the pad axis than `s_flat` along that leg.
        drop_lat, l_b, l_flat, s_b = 0.0, None, None, s_flat
        clear, at = None, None
        if abs(drop) > 1e-9:
            if order == 'final':
                # as it always was: start at the flat limit on the final leg and push the
                # station out until nothing below the pad plane enters the r CLEAR_R cylinder
                s_b, clear, at = _flat_station(drop, s_flat)
                room = s_near - MIN_RUN - s_b           # EXO-526: done before the near face
                if room < need_adv - 1e-9:
                    raise ValueError('the final leg holds %.2f mm of straight between s %.2f '
                                     '(the rotor pad flat) and the plate, and the %.2f mm '
                                     'level change needs %.2f mm at r %.1f'
                                     % (max(room, 0.0), s_b, drop, need_adv, r_side))
            else:
                sgn_w = 1.0 if w_route >= 0 else -1.0
                d0 = (math.cos(alpha), sgn_w * math.sin(alpha))
                d0_a = [d0[0] * u[i] + d0[1] * w[i] for i in range(3)]
                l_flat = max(pad_r + RIM_MARGIN, g.rotor_flat_needed(d0_a))
                run0 = abs(w_route) / math.sin(alpha) - r_plan * math.tan(alpha / 2.0)
                room = run0 - l_flat - MIN_RUN
                if order == 'lateral':
                    if room < need_adv - 1e-9:
                        raise ValueError('the lateral leg holds %.2f mm of straight between '
                                         'l %.2f (the rotor pad flat) and the plan turn, and '
                                         'the %.2f mm level change needs %.2f mm at r %.1f'
                                         % (max(room, 0.0), l_flat, drop, need_adv, r_side))
                    drop_lat, l_b = drop, l_flat
                else:
                    # split: the lateral leg takes as much as it holds, the final leg the rest
                    ds = 1.0 if drop >= 0 else -1.0
                    th = math.asin(max(0.0, min(1.0, max(room, 0.0) / (2.0 * r_side))))
                    take = min(abs(drop), 2.0 * r_side * (1.0 - math.cos(th)))
                    if take < 1e-9:
                        raise ValueError('the lateral leg holds %.2f mm of straight past '
                                         'l %.2f and can take none of the %.2f mm level '
                                         'change' % (max(room, 0.0), l_flat, drop))
                    drop_lat, l_b = ds * take, l_flat
                    rest = drop - drop_lat
                    if abs(rest) > 1e-9:
                        s_b = (abs(w_route) / math.tan(alpha)
                               + r_plan * math.tan(alpha / 2.0) + MIN_RUN)
                        room_f = s_near - MIN_RUN - s_b     # EXO-526
                        need_f = _level_advance(rest, r_side)
                        if room_f < need_f - 1e-9:
                            raise ValueError('the lateral leg took %.2f mm of the %.2f mm '
                                             'level change and the final leg holds %.2f mm '
                                             'of straight for the remaining %.2f mm, which '
                                             'needs %.2f mm at r %.1f'
                                             % (drop_lat, drop, max(room_f, 0.0), rest,
                                                need_f, r_side))
                    else:
                        drop_lat = drop

        x_off = (w_route - w_off) * x_sign
        land = {
            'kind': 'square', 'theta': 0.0, 'R_t': num['R_b'],
            'x_t': num['x_s'], 'y_t': num['y_s'], 'x_off': x_off,
            'y_land': y_land, 'y_end': y_end, 'half_w_t': half_w, 'r_land': y_land,
            'cut_reach': cut_clear, 'cut_reach_act': num['cut_reach'],
            'cut_web': cut_web, 'z_arr': z_arr, 'drop': drop,
            'foot_box': (x_off - half_w, x_off + half_w, y_land - half_t, y_end),
            'end_pts': None, 'y_wall': y_end, 'y_round': y_end,
            'why': 'the tongue runs along the plate frame\'s own +Y, the rotor pad axis '
                   '(EXO-144); the %.2f mm of level change is what reaching past the '
                   'actuator cutout costs' % drop,
        }
        return _finish(order, land, alpha, w_route, why_off, drop_lat, l_b, l_flat, s_b,
                       clear, at)

    # ---- the ANGLED landing (EXO-176) ----------------------------------------------------
    # The plate's share of the lateral offset is no longer 0-or-all: the tongue is aimed at
    # wherever the ribbon enters the plate plane, so ANY share is a drawable landing, and the
    # share is what buys the reach past the actuator cutout. The rule takes the SMALLEST
    # share that reaches - the same rule the square landing has, where the route's plan turn
    # takes the offset whenever it can and the plate only takes what is left.
    x_full = -w_off * x_sign        # the plate's share when the route takes none of it
    y_reach0 = y_sign * (z_pref - axial)     # plate-frame +Y of the entry point at drop 0

    def _angled_land(k, y_reach):
        """The angled landing's numbers at plate share `k` of the lateral offset and entry
        `y_reach` along the plate frame's +Y."""
        x_e, y_e = k * x_full, y_reach
        theta = g.tongue_angle(x_e, y_e)
        ext_t, ext_n = g.footprint_extent(half_w, half_t, theta)
        r_e = math.hypot(x_e, y_e)
        x_t, y_t, _z = g.tongue_frame(num, theta)
        cut_t = g.cutout_reach(num, y_t, g.ACT_OPEN_MARGIN)    # the OPENING (EXO-193)
        z_arr_a = axial + y_sign * y_e
        # EXO-177: the tongue stops ON the ribbon, so its two walls end where the footprint
        # is widest and the outline follows the ribbon's own edges between them.
        end_pts, y_p, y_m, half_w_t = g.tongue_end(half_w, half_t, theta, r_e)
        return {
            'kind': 'angled', 'theta': theta, 'R_t': g.tongue_R(num, theta),
            'x_t': x_t, 'y_t': y_t, 'x_off': 0.0,
            'y_land': r_e, 'y_end': r_e + ext_t, 'half_w_t': half_w_t, 'r_land': r_e,
            'end_pts': end_pts, 'y_wall': min(y_p, y_m),
            'y_round': min(p[1] for p in end_pts),
            'cut_reach': cut_t, 'cut_reach_act': g.cutout_reach(num, y_t),
            'cut_web': (r_e - ext_t) - cut_t,
            'z_arr': z_arr_a, 'drop': z_arr_a - z_pref, 'share': k,
            'foot_box': (-ext_n, ext_n, r_e - ext_t, r_e + ext_t),
            'why': 'the tongue is aimed from the disk centre at where the ribbon enters the '
                   'plate plane, %.2f deg off the pad axis; the plate takes %.2f mm of the '
                   '%.2f mm lateral offset and the route turns the rest'
                   % (math.degrees(theta), abs(x_e), abs(w_off)),
        }

    def _angled_route(k, y_reach, order, slack=0.0):
        """The whole route at one plate share and one entry reach, or a ValueError naming the
        number that refuses it."""
        land = _angled_land(k, y_reach)
        if land['cut_web'] < web + slack - 1e-9:
            raise ValueError('the tongue aimed %.2f deg off the pad axis reaches %.3f mm past '
                             'the actuator cutout (need %.1f)'
                             % (math.degrees(land['theta']), land['cut_web'], web))
        drop_a = land['drop']
        w_route = w_off * (1.0 - k)
        alpha = 0.0
        if abs(w_route) >= 1e-9:
            s_limit = (s_flat if abs(drop_a) > 1e-9 else s_near) - PLAN_MARGIN
            alpha, _run0 = _plan(w_route, s_limit)
            why_off = ('both: the plate takes %.2f mm of the lateral offset as the tongue\'s '
                       'aim and the route turns the other %.2f mm (one %.2f deg plan turn, '
                       'r %.1f)' % (abs(k * x_full), abs(w_route), math.degrees(alpha),
                                    r_plan))
        else:
            why_off = ('the plate: the tongue is aimed %.2f deg off the pad axis and takes '
                       'the whole %.2f mm' % (math.degrees(land['theta']), abs(w_off)))
        s_b, clear, at = s_flat, None, None
        if abs(drop_a) > 1e-9:
            s_b, clear, at = _flat_station(drop_a, s_flat)
            need_a = _level_advance(drop_a, r_side)
            room = s_near - MIN_RUN - s_b               # EXO-526: done before the near face
            if room < need_a - 1e-9:
                raise ValueError('the angled landing still needs %.2f mm of level change and '
                                 'the final leg holds %.2f mm of straight for the %.2f mm it '
                                 'costs at r %.1f' % (drop_a, max(room, 0.0), need_a, r_side))
        return _finish(order, land, alpha, w_route, why_off, 0.0, None, None, s_b, clear,
                       at, slack)

    def _sized_angled(order, share=share):
        """The ANGLED landing (EXO-176). The tongue points at the entry; the lateral offset is
        split continuously between the route's plan turn and the tongue's aim, and the level
        change is only spent when the plate plane has run out of lateral to spend.

        The rule is the square landing's own: the route takes what it can and the plate takes
        what is left - so the SMALLEST plate share whose whole route passes every check is the
        answer. `ok` sizes the route IN FULL at each trial share, so the share is solved
        against the actuator cutout, the screw rings, module B's body and the plan turn
        together, and nothing is asserted afterwards."""
        if abs(x_full) < 1e-9:
            raise ValueError('the pair has no lateral offset (%.3f mm), so aiming the tongue '
                             'changes nothing: this IS the square landing' % w_off)

        def ok(k, y_reach=None):
            try:
                return _angled_route(k, y_reach0 if y_reach is None else y_reach, order,
                                    SOLVE_MARGIN)
            except ValueError as e:
                ok.why = str(e)
                return None
        ok.why = ''

        if share is not None:
            r = ok(share)
            if r is None:
                raise ValueError('the plate share %.6f does not route: %s' % (share, ok.why))
            return r

        # The smallest share that works: scan, then bisect the first crossing. Nothing here is
        # monotone - the cutout turns under the tongue as the tongue turns - so the crossing is
        # bracketed rather than assumed.
        lo, found = 0.0, None
        steps = int(round(1.0 / LAND_SHARE_STEP))
        for i in range(steps + 1):
            k = min(1.0, i * LAND_SHARE_STEP)
            if ok(k) is not None:
                hi = k
                while hi - lo > LAND_SHARE_TOL:
                    mid = (lo + hi) / 2.0
                    if ok(mid) is not None:
                        hi = mid
                    else:
                        lo = mid
                found = ok(hi)
                break
            lo = k
        if found is not None:
            return found

        # The whole lateral offset is not enough on its own: spend height as well, exactly as
        # the square landing does, but measured along the tongue.
        why_flat = ok.why
        land = _angled_land(1.0, y_reach0)
        short = web - land['cut_web']
        if short > 0:
            sg = 1.0 if y_reach0 >= 0 else -1.0
            lo2 = abs(y_reach0)
            hi2 = lo2 + short + abs(x_full) + 2.0 * (half_w + half_t)
            for _ in range(200):
                mid = (lo2 + hi2) / 2.0
                if _angled_land(1.0, sg * mid)['cut_web'] >= web:
                    hi2 = mid
                else:
                    lo2 = mid
            r = ok(1.0, sg * hi2)
            if r is not None:
                return r
            raise ValueError('with the plate taking the whole %.2f mm lateral offset the '
                             'tongue still has to climb %.2f mm, and %s'
                             % (abs(x_full), sg * hi2 - y_reach0, ok.why))
        raise ValueError('no share of the %.2f mm lateral offset gives the tongue a landing: '
                         'at the largest, %s' % (abs(w_off), why_flat))

    # ---- 4. pick the landing and the order BY RULE: the FIRST placement that is feasible.
    # `LANDINGS` runs square first, so a pair the square landing can take keeps exactly the
    # route it had and no number of link_12..56 moves; `LEVEL_ORDERS` runs from the least to
    # the most disturbance within a landing. Every combination is sized IN FULL either way
    # and its path length - or its refusal, by name - is carried on the route and reported,
    # so both the choice and what it cost are visible.
    sizers = {'square': _sized, 'angled': _sized_angled}
    tried, feasible = [], []
    for landing in landings:
        for order in LEVEL_ORDERS:
            if landing == 'angled' and order != 'final':
                continue        # the angled landing spends lateral, not height: one leg
            try:
                r = sizers[landing](order)
                tried.append((landing, order, r, None))
                feasible.append((landing, order, r))
            except ValueError as e:
                tried.append((landing, order, None, str(e)))
    if not feasible:
        raise ValueError('no landing and no placement of the level change fits this pair: %s'
                         % '; '.join('%s landing, %s leg: %s' % (ln, o, e)
                                     for ln, o, _r, e in tried))
    # EXO-916 5: every feasible placement is a shape the plan may take (`variant`, by the
    # rule's own order; past the last, the last); the first stays the default
    vk = min(max(int(variant or 0), 0), len(feasible) - 1)
    landing, order, route = feasible[vk]
    route['variant'], route['variants'] = vk, len(feasible)
    route['level_tried'] = [(o, None if r is None else path_length(r), e)
                            for ln, o, r, e in tried if ln == 'square']
    route['landing_tried'] = [(ln, o, None if r is None else path_length(r), e)
                              for ln, o, r, e in tried]
    route['level_taken_by'] = (
        'the final leg (the run between the pad and the plate)' if order == 'final' else
        'the lateral departure leg' if order == 'lateral' else
        'both legs: %.3f mm on the lateral leg, %.3f mm on the final leg'
        % (route['drop_lat'], route['drop_fin']))
    route['landing_taken_by'] = route['tongue_why']
    return route

# ---------------- the flat seating ring, three faces of four by construction ----------------

# ---------------- the rotor pad against the NEXT module's body (EXO-181) ----------------
# The ribbon has been measured against module B since EXO-144 and the landing plate since
# EXO-178. The link's own ROTOR JOIN - the pad disk and the stop block (EXO-370: the fused top
# under the pad is r 18, inside module A, and is not part of this), all of
# them inside r `pad_r` about axis A - never has been. It did not show on G1's first five
# links because module B stands 38 to 45 mm clear of every one of them. On J6->J7 it does:
# the two axes are 46.00 mm apart and perpendicular, so J6's r 27 pad reaches straight into
# J7's r 27 body. That is not the route's doing and no landing can dodge it.
ROTOR_JOIN_N_THETA = 721        # how the pad rim is sampled for the gap (0.5 deg = 0.24 mm)
PAD_TRIM_TOL = 1e-3             # mm; the bisection when the closed form is not enough


def _module_b_solid_dist(num, s_v, w_v, z_v, prof=None):
    """Distance from one point of the pad plane's (s, w, z) to module B's solid of
    revolution - `armgen.MODULE_PROFILE` about axis B, the same body `module_gap` uses."""
    prof = g.MODULE_PROFILE if prof is None else prof
    u_sign = num['u_sign']
    s_tab = num['s_land'] - (g.STATOR_UNDERSIDE_Z - g.PAD_T) * u_sign
    along = (s_v - s_tab) * u_sign
    perp = math.hypot(w_v - num['w_off'], z_v - num['axial'])
    best = None
    for z0, z1, rr in prof:
        dz = z0 - along if along < z0 else (along - z1 if along > z1 else 0.0)
        dr = perp - rr
        if dr < 0.0:
            dr = 0.0
        v = dz * dz + dr * dr
        if best is None or v < best:
            best = v
    return math.sqrt(best), along, perp


def rotor_join_clearance(num, pad_r, trim=None, z_lo=None, n_theta=ROTOR_JOIN_N_THETA):
    """Smallest gap between the link's ROTOR JOIN and module B's own body, mm, with the
    point it happens at. 0.0 means they share space.

    The join is everything inside r `pad_r` about axis A over the pad's own z band, from the
    bottom of the stop block up to the top of the pad or the ribbon over it, whichever is
    higher (max(PAD_T, ROTOR_PAD_T), EXO-375). Its distance to module B is
    attained on its BOUNDARY - the pad rim, and the chord face when there is one - and only
    the z nearest module B's axis can be the nearest, so that z is solved rather than scanned.
    """
    z_lo = -g.STOP_H if z_lo is None else z_lo
    z_star = max(z_lo, min(max(g.PAD_T, g.ROTOR_PAD_T), num['axial']))
    best, at = None, None
    add_work(WORK_RJC * n_theta * (1 if trim is None else 2), 'rjc',
             n_theta * (1 if trim is None else 2))

    def take(s_v, w_v):
        d, along, perp = _module_b_solid_dist(num, s_v, w_v, z_star)
        return d, (s_v, w_v, z_star, along, perp)

    for i in range(n_theta):
        ang = 2.0 * math.pi * i / n_theta
        s_v, w_v = pad_r * math.cos(ang), pad_r * math.sin(ang)
        if trim is not None and (s_v * trim[0] + w_v * trim[1]) < trim[2]:
            continue
        d, where = take(s_v, w_v)
        if best is None or d < best:
            best, at = d, where
    if trim is not None:
        nx, ny, c = trim
        half = math.sqrt(max(0.0, pad_r ** 2 - c * c))
        for i in range(n_theta):
            f = -half + 2.0 * half * i / (n_theta - 1.0)
            d, where = take(c * nx - f * ny, c * ny + f * nx)
            if best is None or d < best:
                best, at = d, where
    return best, at


def solve_pad_trim(num, pad_r, ring=None, margin=None):
    """EXO-181: the ONE straight chord off the rotor pad that keeps the link's rotor join
    `MIN_CLEARANCE` clear of module B's body. Returns (trim, info); `trim` is None when the
    pad already clears, which is every link on G1 but J6->J7.

    The chord is solved, not chosen. The join's nearest z to module B's axis fixes how wide
    the forbidden band of `w` is, `w_off +/- sqrt(need^2 - dz^2)`, and the chord is laid on
    whichever edge of that band keeps the pad's own centre - so the rule is a closed form,
    checked against the real profile of revolution and bisected only if the closed form is
    not enough. Raises, naming the number, when no chord works: when module B's axis passes
    over the pad itself there is nothing to cut back to, and when the chord would take a
    screw head's flat ring the pad cannot be cut that far.

    A chord is cut only when the pad does NOT already clear by `MIN_CLEARANCE` - nobody cuts
    a pad that does not need it - but when one IS cut it is cut to `MIN_CLEARANCE + margin`
    (EXO-186; EXO-182 caught link_67's opening to exactly 1.000, a solved answer on the
    line). The REFUSAL is still at `MIN_CLEARANCE`.
    """
    margin = SOLVE_MARGIN if margin is None else margin
    target = g.MIN_CLEARANCE + margin
    need = max(rr for _a, _b, rr in g.MODULE_PROFILE) + target
    gap0, at0 = rotor_join_clearance(num, pad_r)
    info = {'gap0': gap0, 'at0': at0, 'need': g.MIN_CLEARANCE, 'target': target,
            'trim': None,
            'gap': gap0, 'depth': 0.0, 'why': ''}
    if gap0 >= g.MIN_CLEARANCE - 1e-9:
        info['why'] = ('the rotor pad already clears module B by %.3f mm (need %.1f): '
                       'no chord' % (gap0, g.MIN_CLEARANCE))
        return None, info
    w_off, axial = num['w_off'], num['axial']
    z_lo = -g.STOP_H
    z_star = max(z_lo, min(max(g.PAD_T, g.ROTOR_PAD_T), axial))
    d2 = need ** 2 - (z_star - axial) ** 2
    if d2 <= 0.0:
        raise ValueError('the rotor pad fouls module B (%.3f mm, need %.1f) and no chord can '
                         'help: the pad plane never comes within %.2f mm of axis B'
                         % (gap0, target, need))
    d = math.sqrt(d2)
    if abs(w_off) <= d:
        raise ValueError('module B\'s axis passes %.3f mm from the rotor pad axis, inside the '
                         '%.2f mm the pad must keep clear: a chord would take the whole pad'
                         % (abs(w_off), d))
    side = 1.0 if w_off < 0 else -1.0
    c = side * (w_off + side * d)
    n_w = num['w']
    trim = (side * n_w[0], side * n_w[1], c)
    gap, at = rotor_join_clearance(num, pad_r, trim)
    if gap < target - 1e-9:
        lo, hi = c, pad_r - 1e-3
        for _ in range(60):
            if hi - lo <= PAD_TRIM_TOL:
                break
            mid = (lo + hi) / 2.0
            t2 = (trim[0], trim[1], mid)
            if rotor_join_clearance(num, pad_r, t2)[0] >= target:
                hi = mid
            else:
                lo = mid
        c = hi
        trim = (trim[0], trim[1], c)
        gap, at = rotor_join_clearance(num, pad_r, trim)
        if gap < g.MIN_CLEARANCE - 1e-9:
            raise ValueError('no chord off the r %.1f rotor pad opens it to %.1f mm of '
                             'module B (best %.3f mm)' % (pad_r, g.MIN_CLEARANCE, gap))
    depth = g.pad_trim_depth(pad_r, trim)
    if depth >= 2.0 * pad_r - 1e-9:
        raise ValueError('the chord would take the whole r %.1f rotor pad' % pad_r)
    info.update({'trim': trim, 'gap': gap, 'at': at, 'depth': depth,
                 'why': 'the rotor pad came %.3f mm of module B at (s %.2f, w %.2f, z %.2f) '
                        'and needs %.1f (solved to %.1f, EXO-186); one chord %.3f mm deep, '
                        '%.2f mm of pad left across it, opens it to %.3f mm'
                        % (gap0, at0[0], at0[1], at0[2], g.MIN_CLEARANCE, target, depth,
                           2.0 * pad_r - depth, gap)})
    return trim, info


def _plate_radial_clearance(num, land, flange, step=0.5):
    """Smallest distance from axis A to the LANDING PLATE, over the part of it below
    `CLEAR_Z` - the plane under which module A's own body (and the previous link's landing
    plate) fill the r `CLEAR_R` cylinder. Returns (distance, (s, w, z)) or (None, None).

    EXO-178: the ribbon has been measured against that cylinder since EXO-144
    (`_body_radial_clearance`), but the PLATE never was, because a square tongue cannot reach
    there: its tip sits at `z_arr - half_t`, which is the bottom of the ribbon, and the ribbon
    is in the pad plane. An angled tongue leans out of that plane and can, so the plate is
    measured too. The plate is the outline swept between its two faces, so both faces are
    walked; `s` is the only coordinate that differs between them."""
    x_t = land['x_t']
    y_t = land['y_t']
    sc = num['slab_centre']
    s_lo, s_hi = num['s_slab']
    best, at = None, None
    for sg in flange:
        for px, py in g._seg_points(sg, step):
            w_p = sc[1] + px * x_t[1] + py * y_t[1]
            z_p = sc[2] + px * x_t[2] + py * y_t[2]
            if z_p >= CLEAR_Z or z_p <= CLEAR_Z_BOTTOM:
                continue
            for s_p in (s_lo, s_hi):
                r = math.hypot(s_p, w_p)
                if best is None or r < best:
                    best, at = r, (s_p, w_p, z_p)
    return best, at


def cut_gap(route, step=0.25, margin=None):
    """The TRUE gap, in the plate's own plane, between the actuator OPENING and the ribbon's
    footprint - measured, not solved (EXO-176 evidence). `margin` grows the XL330's footprint
    to the opening: `ACT_OPEN_MARGIN` by default, the rectangle `cut_web` is solved on.

    `cut_web` is the number the landing is SOLVED on: the cutout's own reach ALONG the tongue,
    subtracted from how far out the ribbon lands. That is the support function of the cutout
    in one direction, so it is a lower bound on the real clearance and never flatters it. This
    walks the cutout's outline in the tongue frame and measures the real planar distance, so
    the two numbers together say how much of the web is the direction and how much is real.
    """
    num = route['numbers']
    R_s = route.get('R_t') or route['R_b']
    x_t = [R_s[i][0] for i in range(3)]
    y_t = [R_s[i][1] for i in range(3)]
    z_t = [R_s[i][2] for i in range(3)]
    t_ab, z_mid = num['t_ab'], g.STATOR_UNDERSIDE_Z - g.PAD_T / 2.0
    xb, yb, zb = num['x_b'], num['y_b'], num['z_b']
    origin = [t_ab[i] + z_mid * z_t[i] for i in range(3)]
    # measured against the SAME rectangle `cut_web` is solved on, or the two numbers are
    # not comparable and the 'gap >= web' evidence check is meaningless (EXO-187).
    margin = g.ACT_OPEN_MARGIN if margin is None else margin
    ax0, ax1, ay0, ay1 = g.actuator_rect(margin)
    corners = [(ax0, ay0), (ax1, ay0), (ax1, ay1), (ax0, ay1)]
    best = None
    for k in range(4):
        a, b = corners[k], corners[(k + 1) % 4]
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step) + 1)
        for i in range(n):
            f = i / (n - 1.0)
            bx, by = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
            pa = [t_ab[j] + xb[j] * bx + yb[j] * by + zb[j] * z_mid for j in range(3)]
            p = [pa[j] - origin[j] for j in range(3)]
            d = g._rect_point_dist((g.dot(p, x_t), g.dot(p, y_t)), *route['foot_box'])
            if best is None or d < best:
                best = d
    return best

# ---------------- the actuator is an EXCLUSION VOLUME (EXO-187) ----------------
# The XL330 is not a body in `sensor module 2`, so `check_interference` never saw a link
# sitting in it, and the plate's opening used to be cut to the actuator's own footprint (zero
# clearance) and to the plate's own depth only. The rule: `armgen.actuator_volume` - the
# footprint, from the actuator's back up to the stator underside - is the actuator's, and
# NON-plate material owes it MIN_CLEARANCE on top (`actuator_check` passes that margin
# explicitly; the mating OPENING itself grows by `ACT_OPEN_MARGIN` = 0, EXO-193). The
# landing plate is the one part the opening is cut THROUGH; every other
# solid the builder makes (ribbon, its EXO-151 collar, rotor pad, stop block, fused top) is
# sampled here, in pure Python, before anything is built, and refused BY NAME if it is inside.
COLLAR_YIELDS = True            # EXO-966: the collar is left off a link where it alone would
                                # stand on a screw head (route['collar_r'] 0, collar_why)
COLLAR_PART = 'fillet collar'   # the EXO-151/EXO-183 blend; a tangent to the plate, not
                                # a body, so `actuator_check` bars it against the XL330's
                                # own box and every body against the grown volume
ACT_STEP = 0.5              # mm; how the link's surfaces are sampled against the volume
ACT_RING_EPS = 0.25         # mm; the ring outside the opening that must still be plate
ACT_RING_STEP = 1.0         # mm; how that ring and the opening's edge are walked
ACT_POLY_STEP = 1.0         # mm; how the plate outline is polygonised for the inside test


def _to_b(num, pa):
    """A frame-A point (mm) in the TRUE stator frame B, where the actuator is."""
    d = [pa[i] - num['t_ab'][i] for i in range(3)]
    return (g.dot(d, num['x_b']), g.dot(d, num['y_b']), g.dot(d, num['z_b']))


def _swz_to_a(num, p):
    u, w = num['u'], num['w']
    return [u[i] * p[0] + w[i] * p[1] + (p[2] if i == 2 else 0.0) for i in range(3)]


def _inside_poly(p, poly):
    """Even-odd point-in-polygon on a closed polyline (list of (x, y))."""
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
        if (y0 > y) != (y1 > y):
            if x0 + (y - y0) * (x1 - x0) / (y1 - y0) > x:
                inside = not inside
    return inside


def link_samples(route, step=ACT_STEP, collar=None):
    """Surface samples of every solid the builder makes for this route EXCEPT the landing
    plate, as (part, point) with the point in the rotor pad frame A (mm).

    The ribbon is its W x T section walked along the centre line, grown by the EXO-151 /
    EXO-183 collar within `collar` of the plate's near face; the rotor join is the pad's
    outline (the EXO-181 chord included) over its thickness, the stop block and the index
    tab over theirs. Surfaces only: against a convex box the nearest material is on one."""
    num = route['numbers']
    half_w, half_t = route['width'] / 2.0, route['thickness'] / 2.0
    # EXO-966: a route drawn without its collar (it would stand on a screw head) says so
    collar = route.get('collar_r', ELBOW_R_IN) if collar is None else collar
    s_near = route['s_near']
    depth = _plate_depth_fn(route)      # EXO-481: None on a square route
    owned = route.get('in_plate')       # EXO-481: an edge entry's flush end IS the plate
    rolls = route.get('roll')           # EXO-526: a twist zone rolls the section
    ks = (-1.0, -0.5, 0.0, 0.5, 1.0)
    out = []
    for i_sg, sg in enumerate(route['path']):
        for p in _sample(sg, step):
            if rolls:
                d, n, wd = _pairgen().rolled_frame(sg, p, rolls[i_sg])
            else:
                d, n = _seg_frame(sg, p)
                wd = g.cross(d, n)
            dep = (p[0] - s_near) if depth is None else depth(p)
            grow = collar if abs(dep) <= collar else 0.0
            h_t, h_w = half_t + grow, half_w + grow
            part = 'ribbon' if grow == 0.0 else COLLAR_PART
            for kt in ks:
                for kw in ks:
                    if abs(kt) < 1.0 and abs(kw) < 1.0:
                        continue
                    q = [p[i] + n[i] * h_t * kt + wd[i] * h_w * kw for i in range(3)]
                    if owned is not None and owned(q):
                        continue
                    out.append((part, _swz_to_a(num, q)))
    pad_r = route['pad_r']
    rim = []
    if route.get('pad_outline'):
        for sg in route['pad_outline']:
            rim += g._seg_points(sg, step)
    else:
        n_th = max(8, int(2.0 * math.pi * pad_r / step) + 1)
        rim = [(pad_r * math.cos(2.0 * math.pi * k / n_th),
                pad_r * math.sin(2.0 * math.pi * k / n_th)) for k in range(n_th)]
    for (x, y) in rim:
        for z in (0.0, g.ROTOR_PAD_T / 2.0, g.ROTOR_PAD_T, max(g.PAD_T, g.ROTOR_PAD_T)):
            out.append(('rotor pad', [x, y, z]))
    # EXO-218: the stop is one solid sector of arc `b`, so that is the solid the actuator
    # volume and the interference check see.
    for (x, y) in g.stop_block_points(route['stop_angle'], route['stop_half'], pad_r,
                                      step=step):
        for z in (-g.STOP_H, 0.0):
            out.append(('stop block', [x, y, z]))
    # EXO-370: the fused rotor top under the pad (disk r 18 to the shoulder, journal to the
    # joint face, pegs to z -9.2), inside module A
    for (x, y) in g.top_rim_points(step):
        for z in (g.TOP_SHOULDER_Z, 0.0):
            out.append(('fused rotor top', [x, y, z]))
    for (x, y) in g.top_rim_points(step):
        k = g.TOP_JOURNAL_R / g.TOP_DISK_R
        for z in (g.TOP_JOINT_Z, g.TOP_SHOULDER_Z):
            out.append(('fused rotor top', [x * k, y * k, z]))
    add_work(WORK_SAMPLE * len(out), 'sample', len(out))
    return out


def actuator_check(route, m=None, step=ACT_STEP):
    """Every non-plate solid of the route against the actuator's exclusion volume (EXO-187).

    `m` defaults to MIN_CLEARANCE and stays there for every BODY the builder makes - the
    ribbon, the rotor pad, the stop block, the fused top: none of them mates with the
    actuator, so each owes it a real 1 mm.

    The EXO-151/EXO-183 COLLAR is the exception, and its bar is the XL330's own box
    (EXO-193). The collar is not a body, it is the blend between the ribbon and the landing
    PLATE, and it is TANGENT to the plate's near face: its nearest approach to the actuator
    is the point where it meets that face, which is the plate's own opening edge. With the
    opening cut to the footprint the plate stands there at 0.000 by Esteban's decision, and
    nothing the collar does can be closer than the plate it is tangent to - measured on
    link_23, `LAND_WEB` 3.0 and `ELBOW_R_IN` 3.0: the fillet's tangent line lands exactly on
    the opening edge and the arc runs AWAY from the actuator from there (at 2.62 mm below the
    face the true fillet stands 2.976 mm off; `link_samples` models it as its bounding box,
    which reads 0.000 all the way down that band). It is the same call EXO-183 made against
    module B, where a blend's bar is `CLEAR_R` and a body's is `CLEAR_R + MIN_CLEARANCE`.

    Returns a dict: `clear` is the smallest signed distance to the volume grown by each
    part's OWN bar (negative = inside, and `sweep_route` refuses the route by `part`), `at`
    that point in the TRUE stator frame B, `gap` the smallest distance from a BODY to the
    XL330's own box (need MIN_CLEARANCE), `collar_gap` the same for the collar (need 0), and
    `cable_exit` how far along +Y from the connector face the nearest
    material stands, BELOW the plate's far face and within the opening's x band - the room a
    cable leaving the two connectors has; None when nothing is down there. No cable or
    connector dimension is recorded in the repo, so that one is measured and reported, not
    enforced (EXO-192)."""
    m = g.MIN_CLEARANCE if m is None else m
    num = route['numbers']
    x0, x1, y0, y1, z0, z1 = g.actuator_volume(m)
    z_far = g.STATOR_UNDERSIDE_Z - g.PAD_T
    best, at, part, gap = None, None, None, None
    collar_gap, gap_part = None, None
    cable, cable_part = None, None
    samples_ = link_samples(route, step)
    add_work(WORK_ACT * len(samples_), 'act', len(samples_))
    for name, pa in samples_:
        q = _to_b(num, pa)
        blend = (name == COLLAR_PART)
        d = g.actuator_box_dist(q, 0.0 if blend else m)
        if best is None or d < best:
            best, at, part = d, q, name
        d0 = g.actuator_box_dist(q, 0.0)
        if blend:
            if collar_gap is None or d0 < collar_gap:
                collar_gap = d0
        elif gap is None or d0 < gap:
            gap, gap_part = d0, name
        if x0 <= q[0] <= x1 and z0 <= q[2] <= z_far and q[1] > g.CUTOUT_Y[1]:
            free = q[1] - g.CUTOUT_Y[1]
            if cable is None or free < cable:
                cable, cable_part = free, name
    return {'clear': best, 'at': at, 'part': part, 'gap': gap, 'gap_part': gap_part,
            'collar_gap': collar_gap, 'm': m,
            'cable_exit': cable, 'cable_exit_part': cable_part}


def opening_in_plate(num, R_t, flange, m=None, eps=ACT_RING_EPS, step=ACT_RING_STEP,
                     poly_step=None):
    """(break-out point or None, thinnest plate round the opening, where) for one outline.

    The opening is fixed in the TRUE frame B and the plate is drawn in the tongue frame, so
    every point is carried B -> tongue frame. Split out of `plate_opening` because the
    landing plate's own radius is SOLVED against these two numbers (EXO-186)."""
    m = g.ACT_OPEN_MARGIN if m is None else m
    x_t = [R_t[i][0] for i in range(3)]
    y_t = [R_t[i][1] for i in range(3)]
    x0, x1, y0, y1 = g.actuator_rect(m)
    poly = []
    for sg in flange:
        poly += g._seg_points(sg, ACT_POLY_STEP if poly_step is None else poly_step)

    def tongue_xy(bx, by):
        d = [num['x_b'][k] * bx + num['y_b'][k] * by for k in range(3)]
        return (g.dot(d, x_t), g.dot(d, y_t))

    def walk(ax0, ax1, ay0, ay1):
        corners = [(ax0, ay0), (ax1, ay0), (ax1, ay1), (ax0, ay1)]
        for k in range(4):
            a, b = corners[k], corners[(k + 1) % 4]
            n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step) + 1)
            for i in range(n):
                f = i / (n - 1.0)
                yield (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)

    breakout = None
    for bx, by in walk(x0 - eps, x1 + eps, y0 - eps, y1 + eps):
        if not _inside_poly(tongue_xy(bx, by), poly):
            breakout = (bx, by)
            break
    web, web_at = None, None
    for bx, by in walk(x0, x1, y0, y1):
        d = g.outline_point_dist(tongue_xy(bx, by), flange)
        if web is None or d < web:
            web, web_at = d, (bx, by)
    return breakout, web, web_at


def plate_opening(route, m=None, eps=ACT_RING_EPS, step=ACT_RING_STEP):
    """What the actuator opening does to the landing plate (EXO-187). The opening is the
    footprint grown by `m` (`ACT_OPEN_MARGIN`, 0 - EXO-193), in the TRUE frame B; the plate
    is drawn in the tongue frame, so every point is carried B -> A -> tongue frame.

    `act_opening_in_plate`: a ring `eps` outside the opening lies wholly inside the plate's
    outline - the opening is cut through plate on all four sides and cuts nothing loose. When
    it does not, the opening BREAKS OUT of the outline at `act_breakout_at` (frame B): the
    plate has no web there and whatever plate lies beyond that edge is cut off - on link_67
    the +Y edge crosses the r 27 rim at x +-8.87 and the 66.7 deg tongue does not cover the
    cap, so the cut left a loose sliver (Fusion: 2 bodies). `sweep_route` refuses it by name.
    `act_cut_mm3` is then exactly the opening's area x PAD_T. `act_web_min` is the thinnest
    plate anywhere round the opening (the tongue-side walls of a 25 mm tongue are 1.5 mm),
    measured and reported; the web ALONG the tongue is `cut_web` and is enforced."""
    m = g.ACT_OPEN_MARGIN if m is None else m
    x0, x1, y0, y1 = g.actuator_rect(m)
    breakout, web, web_at = opening_in_plate(route['numbers'], route['R_t'], route['flange'],
                                             m, eps, step)
    return {'act_cut_mm3': (x1 - x0) * (y1 - y0) * g.PAD_T if breakout is None else None,
            'act_opening_in_plate': breakout is None, 'act_breakout_at': breakout,
            'act_web_min': web, 'act_web_at': web_at}


def stop_ribbon_overlap(route, spec, step=0.25):
    """EXO-204: does the generated link stop sit under the ribbon's ROOT on the rotor pad?

    REPORT ONLY. The block's angle is fixed by the joint's URDF limits and the ribbon's
    direction is fixed by the pair, so the only free variable that could separate them is
    the module's spin about its own axis - which is solved for other reasons (EXO-150) and
    is not touched here.

    The ribbon root is the ribbon's own surface where it crosses the pad disk: the
    `link_samples` points of the ribbon (and of the EXO-183 collar) that lie inside r
    `pad_r` and within the pad's thickness. Returns the shortest arc that covers them, the
    stop's sector, and `gap_deg` - how far the nearer edge of the block is from that arc,
    0.0 when they overlap.

    EXO-213 item 3 / EXO-216: it is measured over the block's OWN ANNULUS `r_in`..`pad_r`,
    not over the whole disk. A ribbon that crosses the pad centre covers every angle seen
    from that centre, so a whole-disk version answers 0.000 deg by arithmetic on any joint
    whose ribbon reaches in that far, which says nothing about the block. The block is back
    to one solid sector of arc `b` (EXO-218), so that is the sector measured to."""
    pad_r = route['pad_r']
    lo = math.degrees(spec['centre'] - spec['half']) % 360.0
    hi = math.degrees(spec['centre'] + spec['half']) % 360.0
    r_in = spec.get('r_in', g.STOP_R_IN)
    angs = []
    for part, p in link_samples(route, step=step):
        if part not in ('ribbon', COLLAR_PART):
            continue
        if not (-1e-6 <= p[2] <= g.PAD_T + 1e-6):
            continue
        rho = math.hypot(p[0], p[1])
        # EXO-216: only ribbon that crosses the block's own annulus r_in..pad_r can be over
        # the block. Measured over the whole disk the check said nothing on any joint but
        # J1 - a ribbon that crosses the pad centre covers every angle from that centre, so
        # the answer was 0.000 deg by construction (EXO-213 item 3).
        if rho > pad_r + 1e-6 or rho < r_in - 1e-6:
            continue
        angs.append(math.degrees(math.atan2(p[1], p[0])) % 360.0)
    if not angs:
        return {'clear': True, 'gap_deg': 360.0, 'band_deg': None,
                'stop_sector_deg': (lo, hi), 'n': 0}
    angs.sort()
    # the shortest arc covering every sample = the circle less its largest empty gap
    gaps = [(angs[(k + 1) % len(angs)] - angs[k]) % 360.0 for k in range(len(angs))]
    k = max(range(len(gaps)), key=lambda i: gaps[i])
    band = (angs[(k + 1) % len(angs)], angs[k])          # (start, end) going CCW

    def sep(a):
        """Angular distance from one sample angle to the stop block's sector."""
        d = (a - lo) % 360.0
        w = (hi - lo) % 360.0
        if d <= w:
            return 0.0
        return min(d - w, 360.0 - d)

    gap = min(sep(a) for a in angs)
    return {'clear': gap > 0.0, 'gap_deg': gap, 'band_deg': band,
            'stop_sector_deg': (lo, hi), 'n': len(angs)}


def hole_rings(route, ring=None):
    """The flat ring every screw hole has, in mm beyond its edge.

    Why three of the four seating faces need no solve at all in this method:
      * rotor pad, OUTER face and ROTOR-SIDE face - the ribbon is the pad's own thickness
        and leaves the pad IN ITS PLANE, and it is not allowed to turn out of that plane
        before `s_flat` (past the rim). Both faces are therefore flat over the whole disk,
        and the only things that bound them are the rim, the other holes and the link's own
        stop block. EXO-370: the rotor pad is the fused rotor top, so its ROTOR-SIDE face at
        the M3 holes is the top's joint face z -8.0, which bears on the bottom (no head or
        nut seats there) and is bounded by the O16 centre hole (1.4 mm ring by design):
        only the OUTER face z ROTOR_PAD_T, where the M3 heads seat, is a seating face.
      * landing plate, FAR face (the one that bolts to module B) - the ribbon dies `BURY`
        mm inside the plate and never reaches it, so that face is flat over the whole
        outline; the rim, the actuator cutout and the other inserts bound it.
    The one face that is measured rather than guaranteed is the plate's NEAR face, which
    the ribbon enters through: there its own W x T footprint blocks a strip.
    """
    need = g.HOLE_FLAT_RING if ring is None else ring
    pad_r, u, w = route['pad_r'], route['u'], route['w']
    stop_ang, stop_half = route['stop_angle'], route['stop_half']
    out = []
    holes = [(a, g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a)),
              g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a))) for a in g.ROTOR_HOLE_ANGLES]
    for face in ('outer',):
        for a, x, y in holes:
            r_h = math.hypot(x, y)
            bounds = [('the r %.1f pad rim' % pad_r, pad_r - r_h)]
            if g.ROTOR_PAD_T < g.PAD_T:
                # EXO-375: the ribbon is cut down to the pad face only inside the head flat
                bounds.append(('the r %.0f head flat (ribbon step)' % g.TOP_DISK_R,
                               g.TOP_DISK_R - r_h))
            trim = route.get('pad_trim')
            if trim is not None:
                bounds.append(('the EXO-181 chord %.3f mm into the pad'
                               % g.pad_trim_depth(pad_r, trim),
                               x * trim[0] + y * trim[1] - trim[2]))
            for b, ox, oy in holes:
                if b != a:
                    bounds.append(('the hole at %.0f deg' % b,
                                   math.hypot(ox - x, oy - y) - g.HOLE_R))
            if face == 'rotor-side':
                bounds.append(('the stop block at %.0f +/- %.0f deg' % (stop_ang, stop_half),
                               g._sector_point_dist((x, y), g.STOP_R_IN, pad_r, stop_ang,
                                                    stop_half)))
            why, d = min(bounds, key=lambda b: b[1])
            out.append({'pad': 'rotor', 'angle': a, 'face': face, 'ring': d - g.HOLE_R,
                        'need': need, 'bound': why})

    num = route['numbers']
    # EXO-176: the plate is drawn in the TONGUE's own frame - the snapped frame turned until
    # its +Y is the tongue. For the square landing that IS the snapped frame (theta = 0), so
    # every number below is unchanged there; for the angled one the inserts, the outline and
    # the ribbon's footprint are all read in the frame the tongue is straight in.
    R_s = route.get('R_t') or route['R_b']
    xs = [R_s[i][0] for i in range(3)]
    ys = [R_s[i][1] for i in range(3)]
    zs = [R_s[i][2] for i in range(3)]
    inserts = g.insert_slab_points(num, xs, ys, zs)
    if route['foot_box'] is not None:       # EXO-481: None for an edge entry
        fx0, fx1, fy0, fy1 = route['foot_box']
    for ins in inserts:
        x_h, y_h = ins['slab']
        bx, by = ins['b']
        others = [('the insert at %.0f deg' % o['angle'],
                   math.hypot(o['slab'][0] - x_h, o['slab'][1] - y_h) - g.HOLE_R)
                  for o in inserts if o is not ins]
        common = others + [
            ('the plate outline', g.outline_point_dist((x_h, y_h), route['flange'])),
            ('the actuator opening',
             g._rect_point_dist((bx, by), *g.actuator_rect(g.ACT_OPEN_MARGIN)))]
        for face in ('untouched', 'entered'):
            bounds = list(common)
            # EXO-481: an edge entry has no footprint on either face (foot_box None)
            if face == 'entered' and route['foot_box'] is not None:
                bounds.append(('the ribbon footprint',
                               g._rect_point_dist((x_h, y_h), fx0, fx1, fy0, fy1)))
            why, d = min(bounds, key=lambda b: b[1])
            out.append({'pad': 'stator', 'angle': ins['angle'], 'face': face,
                        'ring': d - g.HOLE_R, 'need': need, 'bound': why})
    return out


# ---------------- the module's rotation about its own axis: FIXED by the link (EXO-150) ----
# EXO-144 left the spin free and SEARCHED it (largest smallest stator ring, then the shortest
# path), which put the encoders anywhere: J2 +248.5, J3 +238.5, J4 +174.5, J5 +238.5 deg. The
# encoder / connector block is nearly as wide as the r 27 pad and overhangs its rim whatever
# the spin is, so the spin is not free: it decides WHERE that overhang sticks out. EXO-150
# fixes it by rule and turns the hole / cutout solve into a CHECK.


def _stator_margin(route):
    return min(h['ring'] for h in route['rings'] if h['pad'] == 'stator')


def path_length(route):
    """How much ribbon the route sweeps: the centre line's own length, mm."""
    L = 0.0
    for sg in route['path']:
        if sg[0] == 'line':
            L += math.sqrt(sum((sg[2][i] - sg[1][i]) ** 2 for i in range(3)))
        else:
            _, p0, pm, p1, c, r = sg
            a = [p0[i] - c[i] for i in range(3)]
            b = [p1[i] - c[i] for i in range(3)]
            L += r * math.acos(max(-1.0, min(1.0, g.dot(a, b) / (r * r))))
    return L


def arrival_sign(num):
    """Which side of module B's own axis the link ARRIVES FROM, as a sign along the rotor pad
    axis z_A of frame A.

    The ribbon is the rotor pad's own thickness and leaves it IN the pad plane (z = PAD_T / 2),
    and it only ever leaves that plane because the landing forces it to. So the side of module
    B's axis the link comes in on is simply the side the rotor pad plane is on: `+1` when the
    pad plane is above B's axis, `-1` when it is below. `landing_numbers` calls the same number
    `y_sign` once the module is spun, and this is the rule that CHOOSES it instead of reading it
    off whatever pose the seed happened to carry."""
    return 1.0 if g.PAD_T / 2.0 > num['axial'] else -1.0


def encoder_spin(R_ab, t_ab, tongue_deg=0.0):
    """EXO-150, generalised by EXO-176: module B's rotation about its own axis, FIXED BY THE
    LINK, never searched.

    **The rule.** Spin the module so its **+Y** - the encoder / connector side, whose block is
    nearly as wide as the r 27 pad and overhangs the rim at any spin - faces ALONG THE TONGUE
    of the landing plate, which is the direction the link arrives from across the pad. The
    plate already wraps the actuator cutout and reaches the three inserts, so it then extends
    the pad outward exactly where the encoder overhangs it.

    EXO-150 could say `Y_B = arrival_sign * z_A` because the tongue was pinned to the rotor
    pad axis. EXO-176 frees the tongue's direction inside the plate plane, so the rule is
    stated on the tongue itself:

        Y_B = the tongue, = sin(tongue) * x_s + cos(tongue) * y_s,   y_s = arrival_sign * z_A

    and `tongue_deg` 0 gives EXO-150's own number back, exactly. `tongue_deg` is not an input:
    `spin_check` solves it as the fixpoint of 'spin the module along the tongue the route then
    draws'.

    Only solvable because both arms put every stator axis IN the rotor pad plane (EXO-88):
    that is what puts the whole plate plane in the span of X_B and Y_B, so some rotation about
    Z_B reaches any direction in it. Raises ValueError naming the number when it does not.

    Returns (spin_deg in [0, 360), info).
    """
    num = g.landing_numbers(R_ab, t_ab)
    xb = [R_ab[i][0] for i in range(3)]
    yb = [R_ab[i][1] for i in range(3)]
    zb = [R_ab[i][2] for i in range(3)]
    if abs(zb[2]) > AXIS_SQUARE_MAX + AXIS_SWITCH_TOL:
        raise ValueError('the stator axis is %.4f out of the rotor pad plane, so no rotation '
                         'about it can point the encoder along the pad axis (max %.0e)'
                         % (abs(zb[2]), AXIS_SQUARE_MAX))
    sgn = arrival_sign(num)
    th = math.radians(tongue_deg)
    y_s = [0.0, 0.0, sgn]
    x_s = g.cross(y_s, num['z_s'])
    d = [math.sin(th) * x_s[i] + math.cos(th) * y_s[i] for i in range(3)]
    spin = math.degrees(math.atan2(-g.dot(d, xb), g.dot(d, yb))) % 360.0
    R_spun = g.spin_frame(R_ab, spin)
    y_new = [R_spun[i][1] for i in range(3)]
    got = g.dot(y_new, d)
    residual = math.degrees(math.acos(max(-1.0, min(1.0, abs(got)))))
    if got < 0.999:
        raise ValueError('the encoder rule left +Y %.4f deg off the tongue (Y . tongue '
                         '%+.6f, wanted +1)' % (residual, got))
    return spin, {
        'arrival_sign': sgn, 'residual_deg': residual, 'seed_y_axial': yb[2],
        'axial': num['axial'], 'pad_plane_z': g.PAD_T / 2.0, 'tongue_deg': tongue_deg,
        'why': 'EXO-150/176: +Y (the encoder side) runs ALONG THE TONGUE, %.3f deg off the '
               'rotor pad axis - the rotor pad plane is %s module B\'s axis (z %.2f vs '
               '%.2f), so the tongue and the encoder both lean %s z_A'
               % (tongue_deg, 'above' if sgn > 0 else 'below', g.PAD_T / 2.0, num['axial'],
                  '+' if sgn > 0 else '-'),
    }


SPIN_QUARTER = 90.0         # deg; the module's spin is a multiple of this off the pad axis
SPIN_TOL = 1e-6             # deg; below this the snapped tongue IS the pad axis


def spin_check(R_ab, t_ab, pad_r, width, quarter=SPIN_QUARTER, tol=SPIN_TOL, **kw):
    """Size the route at the spin the rule fixes and CHECK it (EXO-150, EXO-176, EXO-186).

    Nothing is searched and nothing is nudged: `sweep_route` already refuses by name when a
    screw head would not seat (`HOLE_FLAT_RING`), when the plate keeps less than `LAND_WEB` of
    web past the actuator cutout, or when the ribbon fouls either module, so calling it at the
    fixed spin IS the check.

    **The spin is AXIS-ALIGNED** (EXO-186). Spin about the module's own axis is kinematically
    free (EXO-171), so what it decides is how the encoder / connector block LOOKS and where
    the cable leaves: the module is turned to the multiple of `quarter` - +Y in or normal to
    the arriving link's pad plane - NEAREST the tongue. EXO-176/180 pointed +Y along the
    tongue itself, which on link_67's 66.736 deg landing left J7 visibly crooked; hand-made
    Link 6 R keeps it square and widens the plate instead, which is what `land_r` now does.

    So: the tongue is solved ONCE, at the EXO-150 spin, the spin is snapped ONCE to the
    nearest quarter turn, and the route is sized there. No fixpoint, nothing to fail to
    settle (EXO-192's J5 2-cycle cannot happen). A square landing draws its tongue at 0, its
    nearest quarter turn IS 0, and every EXO-150 number is unchanged - to the bit.

    Returns (route, fit); `spin_walk` is [(tongue asked, tongue drawn)] per sizing.

    EXO-481: a pair that is not square goes to `pairgen.spin_check`, which sizes each of its
    candidates at that candidate's own encoder spin (+Y along its tongue) and returns the
    same (route, fit)."""
    if not is_square(R_ab, t_ab):
        return _pairgen().spin_check(R_ab, t_ab, pad_r, width, **kw)
    spin, info = encoder_spin(R_ab, t_ab, 0.0)
    route = sweep_route(g.spin_frame(R_ab, spin), t_ab, pad_r, width, **kw)
    th, walk = route['tongue_deg'], [(0.0, route['tongue_deg'])]
    th_snap = quarter * round(th / quarter)
    if abs(th_snap) > tol:
        spin, info = encoder_spin(R_ab, t_ab, th_snap)
        route = sweep_route(g.spin_frame(R_ab, spin), t_ab, pad_r, width, **kw)
        walk.append((th_snap, route['tongue_deg']))
    info['tongue_solved_deg'] = th
    info['spin_snap_deg'] = th_snap
    rings = route['rings']
    fit = dict(info)
    # the angle between the encoder (+Y, = the tongue by the rule) and the direction from
    # module B's axis to where the ribbon actually lands on the plate. 0 by construction once
    # the fixpoint has settled; it is reported so that the rule is visibly a CHECK.
    fit.update({
        'spin': round(spin, 6),
        'encoder_link_deg': math.degrees(math.atan2(route['x_off'], route['y_land'])),
        'margin': _stator_margin(route),
        'rotor_ring': min(h['ring'] for h in rings if h['pad'] == 'rotor'),
        'web': route['cut_web'], 'path': path_length(route),
        'drop': route['drop'], 'y_land': route['y_land'], 'x_off': route['x_off'],
        'cut_reach': route['cut_reach'], 'landing': route['landing'],
        'tongue_deg': route['tongue_deg'], 'cut_gap': route['cut_gap'],
        'act_gap': route['act_gap'], 'act_part': route['act_gap_part'],
        'act_collar_gap': route['act_collar_gap'],
        'land_r': route['land_r'], 'spin_walk': walk,
    })
    return route, fit


# ---------------- the module's own axis direction: the URDF fixes the LINE, not the way
# it points (EXO-158). `axis_sign` flips the module end for end - which side of the joint the
# stator body hangs on, and therefore which side the landing plate bolts to. It is not taste
# and it is not copied off the hand-built arm: it is derived where the pair's own geometry
# decides it, and SOLVED where the pair says nothing.
AXIS_SIGN_MIN = 1e-3            # |axis . step| below this and the step decides nothing


def axis_sign_rule(axis_w, t_prev, t_joint):
    """Which way a module's +Z (its rotor-face normal) points, from the URDF alone.

    The link arrives from the previous joint and lands on THIS module's underside, so the
    rotor face wants to point on down the arm, away from where the link came from:

        axis_sign = sign(axis . (t_joint - t_prev))

    On G1 that decides J3 (+0.1032) and J5 (-0.1000) and it agrees with the poses EXO-103 /
    EXO-114 measured in the exo STEP. It decides NOTHING when the axis is square to the step,
    which is G1's J2, J4, J6 and J7 (|axis . step| <= 1e-16): there the two signs put the
    module body on opposite sides of a joint the link reaches sideways, and the rule returns
    None so the caller SOLVES the sign the way the spin is solved - keep the ones whose link
    routes, then the shortest route.

    Returns (+1 / -1 / None, why)."""
    d = [t_joint[i] - t_prev[i] for i in range(3)]
    n = math.sqrt(g.dot(d, d))
    if n < 1e-12:
        return None, 'the two joints share an origin: the step decides nothing'
    k = g.dot(axis_w, d) / n
    if abs(k) > AXIS_SIGN_MIN:
        return (1 if k > 0 else -1), ('the rotor face points on down the arm '
                                      '(axis . step %+.4f)' % k)
    return None, ('the axis is square to the step from the previous joint '
                  '(axis . step %+.2e): the sign is free and is solved by the link' % k)


# ---------------- the module's position ALONG its own axis: `slide` (EXO-170) ----------
# A revolute joint fixes a module's AXIS LINE, not where the module sits on it. `axis_sign`
# flips the module end for end; nothing translated it, so two modules whose joints are closer
# together than the bodies are wide simply overlapped (EXO-163: J6 and J7 are 46.00 mm apart
# and 533.5 mm3 of the two stators share space). `slide` is that missing degree of freedom:
# the module's position along its own Z, in mm, measured from the URDF joint origin. It moves
# nothing kinematic.
#
# It is NEVER an input and there is no per-joint override. `solve_slides` reads the module
# BODIES - `armgen.MODULE_PROFILE`, the real solid of revolution, not EXO-163's infinite
# cylinder - and solves the smallest slide that clears every pair.
SLIDE_MARGIN = 1.0          # mm of gap asked for BEYOND `MIN_CLEARANCE`, so the solved slide
                            # does not sit exactly on the threshold. A default, stated.
SLIDE_MAX = 120.0           # mm; past this a slide is not the fix and the pair is reported
SLIDE_STEP = 2.0            # mm; the coarse scan that brackets the first clearing slide
SLIDE_TOL = 1e-3            # mm; the bisection inside that bracket
SLIDE_N_THETA = 120         # how the module surface is sampled for the gap (EXO-166 used
SLIDE_N_Z = 71              # 180 x 71 and 360 x 141; 120 x 71 reproduces it to 1e-3 mm)

_SAMPLE_CACHE = {}


def module_samples(prof=None, n_theta=SLIDE_N_THETA, n_z=SLIDE_N_Z):
    """The module's outer surface as points in its own frame: the lateral surface of every
    band of `armgen.MODULE_PROFILE`, at `n_z` axial stations and `n_theta` angles. Cached -
    every module in the arm is the same `sensor module 2`."""
    prof = g.MODULE_PROFILE if prof is None else prof
    key = (prof, n_theta, n_z)
    if key in _SAMPLE_CACHE:
        return _SAMPLE_CACHE[key]
    z_lo, z_hi = prof[0][0], prof[-1][1]
    pts = []
    for i in range(n_z):
        zi = z_lo + i * (z_hi - z_lo) / (n_z - 1.0)
        r = max(rr for a, b, rr in prof if a - 1e-9 <= zi <= b + 1e-9)
        for k in range(n_theta):
            ang = 2.0 * math.pi * k / n_theta
            pts.append((r * math.cos(ang), r * math.sin(ang), zi))
    _SAMPLE_CACHE[key] = pts
    return pts


def module_gap(R_ab, t_ab, prof=None, pts=None):
    """Smallest distance between two module bodies, mm. `R_ab`, `t_ab` place module B in
    module A's frame. 0.0 means they interfere - no negative depth is produced.

    Module A's surface is sampled (`module_samples`) and every sample is measured against
    module B's profile of revolution. This is EXO-166's `module_gap`, moved here so the
    generator owns it: it reproduces the numbers that issue reports (3.221 mm at the hand
    arm's 23.000 mm slide) to 1e-2 mm."""
    prof = g.MODULE_PROFILE if prof is None else prof
    pts = module_samples(prof) if pts is None else pts
    add_work(WORK_GAP, 'gap')
    r0 = (R_ab[0][0], R_ab[1][0], R_ab[2][0])
    r1 = (R_ab[0][1], R_ab[1][1], R_ab[2][1])
    r2 = (R_ab[0][2], R_ab[1][2], R_ab[2][2])
    tx, ty, tz = t_ab[0], t_ab[1], t_ab[2]
    best = 1e18
    for p in pts:
        d0 = p[0] - tx
        d1 = p[1] - ty
        d2 = p[2] - tz
        qx = r0[0] * d0 + r0[1] * d1 + r0[2] * d2
        qy = r1[0] * d0 + r1[1] * d1 + r1[2] * d2
        qz = r2[0] * d0 + r2[1] * d1 + r2[2] * d2
        rho = math.sqrt(qx * qx + qy * qy)
        for z0, z1, rr in prof:
            dz = z0 - qz
            if dz < 0.0:
                dz = qz - z1
                if dz < 0.0:
                    dz = 0.0
            dr = rho - rr
            if dr < 0.0:
                dr = 0.0
            v = dz * dz + dr * dr
            if v < best:
                best = v
        if best <= 0.0:
            return 0.0
    return math.sqrt(best)


def slid_offset(R_ab, t_ab, slide_a=0.0, slide_b=0.0):
    """`t_ab` after module A is slid `slide_a` mm along its own Z and B `slide_b` along its.

    A's own Z is frame A's e_z, so sliding A subtracts from `t_ab`'s third component; B's own
    Z is the third COLUMN of `R_ab` expressed in A. `R_ab` itself never changes - a slide is
    a translation along an axis that is already a column of the rotation."""
    zb = (R_ab[0][2], R_ab[1][2], R_ab[2][2])
    return [t_ab[0] + slide_b * zb[0],
            t_ab[1] + slide_b * zb[1],
            t_ab[2] + slide_b * zb[2] - slide_a]


def pair_gap(RA, tA, RB, tB, slide_a=0.0, slide_b=0.0):
    """`module_gap` for two module frames as the chain carries them (`t` in METRES)."""
    R_ab, t_ab = g.relative_frame(RA, tA, RB, tB)
    return module_gap(R_ab, slid_offset(R_ab, t_ab, slide_a, slide_b))


def clearing_slide(R_ab, t_ab, which, sign, target, base_a=0.0, base_b=0.0, fits=None):
    """The SMALLEST extra slide of one module of a pair, in one direction, that makes the
    pair FIT. Returns (slide, gap) or (None, why).

    Fitting is two things and the second one is optional (EXO-214):

      * the two module BODIES open to `target` mm - EXO-171's rule, and all there was;
      * `fits(s)` - whatever else the caller needs the pair to satisfy at that slide. The
        builder passes the whole-pair test: the link between the two modules routes, with
        its own link stop, and any pad chord it still needs misses the stop block.

    Neither is monotone - a module leaving one neighbour can swing past a shoulder of the
    other, and a route can refuse on either side of a slide that works - so the first
    crossing is bracketed by a coarse scan at `SLIDE_STEP` and bisected to `SLIDE_TOL`. The
    FIRST crossing is the answer, by the rule: the smallest."""

    def gp(s):
        sa = base_a + (sign * s if which == 'a' else 0.0)
        sb = base_b + (sign * s if which == 'b' else 0.0)
        return module_gap(R_ab, slid_offset(R_ab, t_ab, sa, sb))

    def ok(s):
        # the body gap is the cheap half and a necessary condition, so it is asked first
        # and `fits` - which sizes routes - is only ever called where it can pass.
        if gp(s) < target:
            return False
        return True if fits is None else fits(s)

    lo = 0.0
    if ok(0.0):
        return 0.0, gp(0.0)
    s = SLIDE_STEP
    while s <= SLIDE_MAX + 1e-9:
        check_deadline()
        if ok(s):
            hi = s
            while hi - lo > SLIDE_TOL:
                mid = (lo + hi) / 2.0
                if ok(mid):
                    hi = mid
                else:
                    lo = mid
            return hi, gp(hi)
        lo = s
        s += SLIDE_STEP
    return None, ('no slide up to %.0f mm %s' % (SLIDE_MAX,
                  'opens this pair to %.2f mm' % target if fits is None
                  else 'opens this pair to %.2f mm AND makes it fit' % target))


def module_pairs(frames, order, slides=None):
    """Every module pair in the chain with its body-to-body gap, nearest first."""
    slides = {} if slides is None else slides
    out = []
    for i in range(len(order)):
        for j in range(i + 1, len(order)):
            a, b = order[i], order[j]
            RA, tA = frames[a]
            RB, tB = frames[b]
            out.append((a, b, pair_gap(RA, tA, RB, tB, slides.get(a, 0.0),
                                       slides.get(b, 0.0))))
    out.sort(key=lambda r: r[2])
    return out


def route_fits(frames, links, stops=None, target=None):
    """EXO-214: does the WHOLE PAIR fit at these frames - not just the two module bodies?

    Walks the chain exactly as `BuildArmGen` builds it - `solve_spins` fixes every module's
    rotation by the EXO-150 rule, then each link is sized at its own joint's LINK STOP - and
    returns (ok, why, pair, per_pair). `pair` is the two joint labels of the first link that
    does not fit, which is the pair a slide has to answer for; `per_pair` is
    {(a, b): (ok, why)} for EVERY link.

    EXO-218: every link is answered, not just the first that fails. The rule is about the
    PAIR - "the slide is the minimum that makes the whole pair fit" (EXO-215) - and on an
    arm where more than one pair starts out refused, an all-or-nothing answer makes the
    slide for pair 1 wait on pair 3, which no slide of pair 1's modules can do anything
    about. Luna starts with five of six links refused, so `solve_slides` asks whether THIS
    pair fits and whether any pair that already fitted stopped fitting.

    Three things have to hold for every link, and each of them is a rule that already
    existed; what is new is that the SLIDE is solved against them and not only against the
    module bodies:

      * the route sizes at all (`sweep_route` refuses by name: screw rings, the actuator
        web, either module);
      * whatever pad chord EXO-181 still needs misses the link stop block by
        `STOP_CHORD_MARGIN` - `sweep_route` raises when it does not;
      * the link's ROTOR JOIN clears module B by `target`, which defaults to the same
        `MIN_CLEARANCE + SLIDE_MARGIN` the bodies are asked for and is exactly what
        `solve_pad_trim` opens a chord to. Without it the solve would stop the instant the
        join reached `MIN_CLEARANCE`, i.e. with its answer sitting on the refusal threshold
        (EXO-182); with it, the slide buys the same margin everywhere.
    """
    target = g.MIN_CLEARANCE + SLIDE_MARGIN if target is None else target
    stops = {} if stops is None else stops
    _spun, table = solve_spins(frames, links, stops=stops)
    per, first = {}, None
    for name, a, b, pad_r, width in links:
        if table[b]['refused'] is not None:
            per[(a, b)] = (False, '%s: %s' % (name, table[b]['refused']))
        else:
            route = table[b]['route']
            if route.get('general'):
                # EXO-481: measured in the true frame B (any axis angle) by the general solver
                gap = route['rotor_join_gap']
            else:
                gap, _at = rotor_join_clearance(route['numbers'], pad_r, route['pad_trim'])
            if gap < target - 1e-6:
                per[(a, b)] = (False, ('%s: the rotor join clears module B by %.3f mm, '
                                       'under the %.2f mm this solve asks for'
                                       % (name, gap, target)))
            else:
                per[(a, b)] = (True, '')
        # EXO-471: a pair that is not square is refused whatever the slides are, so it is
        # reported in `per` but never handed to the slide solve as the pair to fix.
        if table[b].get('unslidable'):
            continue
        if first is None and not per[(a, b)][0]:
            first = (a, b)
    if first is None:
        return True, '', None, per
    return False, per[first][1], first, per


def solve_slides(frames, order, target=None, max_rounds=8, fits=None, init=None,
                 slide_max=None, fixed=None):
    """EXO-170, generalised by EXO-214: solve every module's position along its own axis.

    **The rule.**

    1. `slide` is 0 everywhere the pair already fits. Nothing moves that does not have to.
    2. A pair is slid when its module BODIES come closer than `armgen.MIN_CLEARANCE`
       (EXO-171) or when `fits` says the pair does not fit for any other reason - on this
       arm, that the link between the two modules cannot be routed with its own link stop
       (EXO-214). Either way ONE of the two modules slides along its OWN axis. There are
       four candidates - each module, each direction - and each is solved for the SMALLEST
       slide that opens the pair to `MIN_CLEARANCE + SLIDE_MARGIN` **and** satisfies `fits`.
       A candidate that no slide up to `SLIDE_MAX` fixes, or that makes some OTHER pair
       WORSE than it already is while leaving it under `MIN_CLEARANCE`, is dropped
       (EXO-218: comparative, because several pairs can start out bad at once).
    3. The rule takes the smallest solved slide; an exact tie goes to the module nearer the
       base, so the choice is a function of the chain and nothing else. Every candidate is
       returned, so the margin the choice was made by is visible.
    4. Slides accumulate and the whole set of pairs is re-checked, until nothing is closer
       than `MIN_CLEARANCE`, `fits` passes, or nothing more can be done.

    `fits(slides) -> (ok, why, pair)` is the caller's, because it needs the URDF and the
    joint limits to re-seed the chain; `sweepgen.route_fits` is the one the builder passes.
    With `fits=None` this is EXO-170's body-only solve, unchanged to the bit.

    The axis LINE is untouched at every step, so the kinematics stay the URDF's exactly.

    Returns (slides, rows): `slides[label]` in mm along that module's own Z, and one row per
    pair the solve had to fix, carrying every candidate it sized."""
    target = g.MIN_CLEARANCE + SLIDE_MARGIN if target is None else target
    slides = dict((lab, 0.0) for lab in order)
    # EXO-578: a module may start off 0 (the last one, under its end link) and may have a
    # most positive slide it can take (the end link's mount face must stay over the pad)
    slides.update(init or {})
    slide_max = slide_max or {}
    rows = []
    for _round in range(max_rounds):
        check_deadline()
        pairs = module_pairs(frames, order, slides)
        # EXO-218: one `fits` call per round, so the round knows which pairs fitted BEFORE
        # anything moved. That is what the guard below compares against.
        state = fits(slides) if fits is not None else None
        per_before = (state[3] if state is not None and len(state) > 3 else None) or {}
        bad = [p for p in pairs if p[2] < g.MIN_CLEARANCE - 1e-9]
        if bad:
            a, b, gap0 = bad[0]
            trigger = ('the two module bodies are %.3f mm apart, under MIN_CLEARANCE %.1f'
                       % (gap0, g.MIN_CLEARANCE))
        elif fits is None:
            break
        else:
            ok_fit, why_fit, pair = state[0], state[1], state[2]
            if ok_fit:
                break
            if pair is None or pair[0] not in slides or pair[1] not in slides:
                rows.append({'pair': pair, 'gap0': None, 'taken': None, 'candidates': [],
                             'trigger': why_fit,
                             'why': 'the pair that does not fit is not a module pair'})
                break
            a, b = pair
            if order.index(b) < order.index(a):
                a, b = b, a
            gap0 = dict(((p[0], p[1]), p[2]) for p in pairs)[(a, b)]
            trigger = ('the bodies clear by %.3f mm but the pair does not fit: %s'
                       % (gap0, why_fit))
        RA, tA = frames[a]
        RB, tB = frames[b]
        R_ab, t_ab = g.relative_frame(RA, tA, RB, tB)
        # every pair's gap BEFORE this round, so the guard below can ask whether a candidate
        # made a pair worse rather than whether it is under the bar (EXO-218).
        before = dict(((p[0], p[1]), p[2]) for p in pairs)
        cands = []
        for lab, which in ((a, 'a'), (b, 'b')):
            for sign in (+1, -1):
                if fixed and lab in fixed:
                    # EXO-966: a module held where its end link puts the tool face
                    cands.append({'module': lab, 'sign': sign, 'slide': None, 'gap': None,
                                  'why': 'held at the tool face (EXO-966)'})
                    continue
                if sign > 0 and lab in slide_max and slides[lab] >= slide_max[lab] - SLIDE_TOL:
                    cands.append({'module': lab, 'sign': sign, 'slide': None, 'gap': None,
                                  'why': 'its end link needs it at %+.3f mm or below (EXO-578)'
                                         % slide_max[lab]})
                    continue

                def _fits_s(_lab=lab, _sign=sign, _a=a, _b=b, _before=per_before):
                    if fits is None:
                        return None

                    def f(s):
                        trial = dict(slides)
                        trial[_lab] = trial[_lab] + _sign * s
                        r = fits(trial)
                        per = r[3] if len(r) > 3 else None
                        if per is None:
                            return r[0]
                        key = (_a, _b) if (_a, _b) in per else (_b, _a)
                        if not per.get(key, (True, ''))[0]:
                            return False
                        # EXO-218, the same comparative guard the bodies get: this slide has
                        # to make THIS pair fit and must not stop any pair that already
                        # fitted from fitting. A pair that was already refused is left where
                        # it was - it gets its own round.
                        for k, st in per.items():
                            if k != key and not st[0] and _before.get(k, (False, ''))[0]:
                                return False
                        return True
                    return f
                s, got = clearing_slide(R_ab, t_ab, which, sign, target,
                                        slides[a], slides[b], fits=_fits_s())
                if s is None:
                    cands.append({'module': lab, 'sign': sign, 'slide': None,
                                  'gap': None, 'why': got})
                    continue
                trial = dict(slides)
                trial[lab] = trial[lab] + sign * s
                if lab in slide_max and trial[lab] > slide_max[lab] + 1e-9:
                    cands.append({'module': lab, 'sign': sign, 'slide': None, 'gap': None,
                                  'why': 'its end link needs it at %+.3f mm or below (EXO-578)'
                                         % slide_max[lab]})
                    continue
                after = dict(((p[0], p[1]), p[2])
                             for p in module_pairs(frames, order, trial))
                worst = min(after.values())
                # EXO-218: the guard is COMPARATIVE. EXO-171 wrote it as "a candidate that
                # closes some other pair below MIN_CLEARANCE is dropped" and implemented it
                # as `min(all gaps) >= MIN_CLEARANCE`, which is the same thing only while
                # exactly one pair is bad at a time - true on G1. Luna has three coincident
                # modules, so several pairs are at 0.000 mm before anything moves, and the
                # absolute form dropped EVERY candidate for a pair it had not reached yet:
                # no slide can open R1-R2 AND R5-R6 at once, and R5-R6 has its own turn.
                # So a candidate is dropped when it makes another pair WORSE than it
                # already is - never for leaving an already-bad pair where it found it.
                spoilt = [(k, after[k], before[k]) for k in after
                          if k != (a, b)
                          and after[k] < min(g.MIN_CLEARANCE, before[k]) - 1e-9]
                cands.append({'module': lab, 'sign': sign, 'slide': s, 'gap': got,
                              'worst_other': worst, 'spoilt': spoilt,
                              'why': ('' if not spoilt else
                                      'it closes %s <-> %s to %.3f mm (it was %.3f)'
                                      % (spoilt[0][0][0], spoilt[0][0][1], spoilt[0][1],
                                         spoilt[0][2]))})
        ok = [c for c in cands if c['slide'] is not None and not c['why']]
        if not ok:
            rows.append({'pair': (a, b), 'gap0': gap0, 'taken': None,
                         'candidates': cands, 'trigger': trigger,
                         'why': 'no slide of either module makes this pair fit'})
            break
        ok.sort(key=lambda c: (round(c['slide'], 6), order.index(c['module']),
                               -c['sign']))
        take = ok[0]
        slides[take['module']] += take['sign'] * take['slide']
        rows.append({'pair': (a, b), 'gap0': gap0, 'taken': take, 'candidates': cands,
                     'trigger': trigger, 'why': ''})
    return slides, rows


def flatten_steps(remake, links, order, slides, stops=None, target=None, slide_max=None,
                  fixed=None):
    """EXO-481 (Esteban, 2026-11-30): a link that joins the next stator by an EDGE entry between
    PARALLEL planes is one flat plate when the rotor pad plane and the landing plate plane
    coincide, and a STEP (a level change) when they do not. A module's slide along its own
    axis moves one of the two planes, so every such step left after `solve_slides` is offered
    the slide that removes it: module B by the step (its landing module), else module A.

    A candidate is taken only if, at it, every link that routed still routes and still fits
    (`route_fits`), the stepped link comes out flat, no link that was flat gets a step, and
    no module pair closes below min(its gap before, MIN_CLEARANCE + SLIDE_MARGIN) - the same
    comparative guard as EXO-218. Links in chain order; nothing else moves.

    `remake(slides)` returns the seed frames at those slides. Returns (slides, rows) with rows
    in `solve_slides`' shape. An arm with no non-square pair returns at once, untouched."""
    target = g.MIN_CLEARANCE + SLIDE_MARGIN if target is None else target
    slides = dict(slides)
    frames = remake(slides)
    if all(is_square(*g.relative_frame(frames[a][0], frames[a][1], frames[b][0], frames[b][1]))
           for _n, a, b, _p, _w in links):
        return slides, []
    rows = []

    def state(sl):
        fr = remake(sl)
        _spun, table = solve_spins(fr, links, stops=stops)
        fam = {}
        for name, a, b, pad_r, width in links:
            rt = table[b].get('route')
            fam[name] = (None if rt is None else
                         (rt.get('family') if rt.get('attach') == 'edge' else 'face'),
                         None if rt is None else rt.get('drop', 0.0))
        fits = route_fits(fr, links, stops)
        gaps = dict(((p[0], p[1]), p[2]) for p in module_pairs(fr, order, {}))
        return fr, fam, fits, gaps

    P = _pairgen()
    for name, a, b, pad_r, width in links:
        fr, fam, fits, gaps = state(slides)
        R_ab, t_ab = g.relative_frame(fr[a][0], fr[a][1], fr[b][0], fr[b][1])
        zz = R_ab[2][2]                          # B's own axis . A's axis, +/- 1 if parallel
        # EXO-526: offered to EVERY parallel pair whose two planes are apart, whichever
        # attachment the pair took (a face elbow can become a flat plate too); the step is
        # read off the geometry: the plate mid-plane's height over the pad's centre plane
        if abs(zz) < 1.0 - 1e-3:
            continue
        drop = (t_ab[2] + P.Z_MID * zz) - P.Z0
        if abs(drop) <= P.FLAT_TOL or fam[name][0] == 'flat':
            continue
        kind = fam[name][0]
        cands = []
        for lab, sl in ((b, -drop / zz), (a, drop)):
            if fixed and lab in fixed:
                cands.append({'module': lab, 'sign': 1 if sl >= 0 else -1, 'slide': abs(sl),
                              'gap': None, 'value': sl, 'why': 'held at the tool face (EXO-966)'})
                continue
            trial = dict(slides)
            trial[lab] = trial[lab] + sl
            if slide_max and lab in slide_max and trial[lab] > slide_max[lab] + 1e-9:
                cands.append({'module': lab, 'sign': 1 if sl >= 0 else -1, 'slide': abs(sl),
                              'gap': None, 'value': sl,
                              'why': 'its end link needs it at %+.3f mm or below (EXO-578)'
                                     % slide_max[lab]})
                continue
            _f2, fam2, fits2, gaps2 = state(trial)
            why = ''
            if fam2[name][0] != 'flat':
                why = 'the link is still a %s (%+.3f mm)' % (fam2[name][0], fam2[name][1] or 0.0)
            for nm, (k0, _d0) in fam.items():
                if not why and k0 == 'flat' and fam2[nm][0] != 'flat':
                    why = '%s was flat and gets a %s' % (nm, fam2[nm][0])
            per0, per2 = fits[3], fits2[3]
            for key, st in per2.items():
                if not why and per0.get(key, (False, ''))[0] and not st[0]:
                    why = '%s <-> %s stops fitting: %s' % (key[0], key[1], st[1])
            spoilt = [k for k in gaps2 if gaps2[k] < min(target, gaps[k]) - 1e-9]
            if not why and spoilt:
                why = 'it closes %s <-> %s to %.3f mm (it was %.3f)' % (
                    spoilt[0][0], spoilt[0][1], gaps2[spoilt[0]], gaps[spoilt[0]])
            pair_gap_after = gaps2.get((a, b), gaps2.get((b, a)))
            cands.append({'module': lab, 'sign': 1 if sl >= 0 else -1, 'slide': abs(sl),
                          'gap': pair_gap_after, 'why': why, 'value': sl})
            if not why:
                break
        ok = [c for c in cands if not c['why']]
        take = ok[0] if ok else None
        if take is not None:
            slides[take['module']] += take['value']
        rows.append({'pair': (a, b), 'gap0': gaps.get((a, b), gaps.get((b, a))),
                     'taken': take, 'candidates': cands, 'why': '' if take else
                     'no slide flattens %s without a cost elsewhere: it keeps its step' % name,
                     'trigger': ('EXO-481: %s joins %s across a %+.3f mm step between two '
                                 'parallel planes (it is a %s now); the slide that makes them '
                                 'one plane is offered (EXO-526: to every parallel pair)'
                                 % (name, b, drop, kind))})
    return slides, rows


def solve_spins(frames, links, stops=None, variants=None, **kw):
    """Fix the whole chain's spins by the EXO-150 rule and check each link at its own.

    `stops` (EXO-214) is {rotor joint label: the `stop_angle / stop_half / stop_h / stop_why`
    that joint's own URDF limits give it}, merged into `kw` for that link alone. It changes
    no spin: the spin comes from `encoder_spin` and the tongue, and the link stop enters
    `sweep_route` only as a CHECK (the EXO-181 chord against the block, and the screw
    rings). A link the stop refuses is therefore sized a second time without it, purely to
    get the same spin the chain had before there were link stops, and the refusal is carried
    on the row. Each row also carries the `route` it was sized from, so a caller that builds
    does not size it again.

    A joint is the stator end of one link and the rotor end of the next, so the links are
    walked in order and each one's stator joint is turned before the next is sized. The first
    joint is nobody's stator end: it keeps its measured pose (EXO-150 says so in as many
    words), which is spin 0 off the `y_hint` seed.

    Returns (frames, table). `table[label]` carries the spin AND the check numbers, so a
    caller that reports can report the check without sizing the route again; `refused` is
    the ValueError `sweep_route` raised, or None."""
    add_work(WORK_SPINS * len(links), 'spins', len(links))
    frames = dict(frames)
    table, routes = {}, {}
    for name, a, b, pad_r, width in links:
        RA, tA = frames[a]
        RB, tB = frames[b]
        R_ab, t_ab = g.relative_frame(RA, tA, RB, tB)
        # The spin is fixed by `encoder_spin` alone, so a pair whose ROUTE refuses still
        # turns its module and the chain walks on; the refusal is carried on the row and
        # reported by name. A link nobody can draw is still a link nobody builds (EXO-82) -
        # `sweep_route` is the thing that raised, and the caller decides what to do about it.
        general = not is_square(R_ab, t_ab)
        try:
            if general:
                # EXO-481: not square - the general pair solver fixes the spin together with
                # the route (`spin_check` below dispatches to it); there is no route-free
                # spin to read first, so a refused general pair keeps its seed spin (0).
                spin, info = 0.0, {'residual_deg': None, 'why': (
                    'EXO-481: not square, so the spin is the general route\'s own')}
            else:
                spin, info = encoder_spin(R_ab, t_ab)
        except ValueError as e:
            # EXO-471's refusal, kept as a guard. Since EXO-481 it is unreachable: `is_square`
            # passes only |z_B . z_A| <= sin(AXIS_SQUARE_MAX), inside `encoder_spin`'s own
            # bound, and every other pair takes the general branch above. Module B keeps its
            # seed spin and the chain walks on.
            frames[b] = (RB, tB)
            table[b] = {'spin': 0.0, 'margin': None, 'residual_deg': None,
                        'encoder_link_deg': None, 'route': None, 'unslidable': True,
                        'refused': 'NOT SQUARE (EXO-471): %s' % e,
                        'why': ('no link spins it: the pair is not square, so the seed pose '
                                'is kept (EXO-471)')}
            routes[name] = None
            continue
        per = dict(kw)
        per.update((stops or {}).get(a, {}))
        # EXO-966: a general pair's shape variant needs module B at ITS spin, so the chain
        # spins B for the variant the plan takes (a square pair's variants keep the rule's)
        vk = int((variants or {}).get(name, 0) or 0)
        if general and vk:
            per['variant'] = vk
        try:
            try:
                route, fit = spin_check(R_ab, t_ab, pad_r, width, **per)
            except ValueError as e_sq:
                if general or not SQUARE_TO_GENERAL:
                    raise
                # EXO-966: the square family refuses the pair; the general family is asked at
                # its own spin (sweep_route then finds it at the spin placed here)
                try:
                    route, fit = _pairgen().spin_check(R_ab, t_ab, pad_r, width,
                                                       variant=vk, **per)
                except ValueError:
                    raise e_sq
            fit['refused'] = None
            routes[name] = route
        except ValueError as e:
            routes[name] = None
            fit = None
            if per != kw:
                # refused WITH this joint's link stop: size it again without, so the module
                # still turns by the rule and the chain walks on unchanged.
                try:
                    _r2, fit = spin_check(R_ab, t_ab, pad_r, width, **kw)
                    fit['refused'] = str(e)
                except ValueError:
                    fit = None
            if fit is None:
                fit = dict(info, spin=round(spin, 6), margin=None, encoder_link_deg=None,
                           refused=str(e))
        fit['route'] = routes[name]
        frames[b] = (g.frame_spun(RB, fit['spin']), tB)
        table[b] = fit
    for name, a, b, pad_r, width in links:
        table.setdefault(a, {'spin': 0.0, 'margin': None, 'residual_deg': None,
                             'encoder_link_deg': None, 'refused': None, 'route': None,
                             'why': "nobody's stator end: the measured pose is kept (EXO-150)"})
    return frames, table


# ---------------- the chain solve (EXO-218) ----------------
# These four used to live in `BuildArmGen`, which imports Fusion and so could only ever be
# run inside Fusion. Nothing in them touches Fusion - they are the URDF, the module frames
# and the router - and the solve they do (2^n axis-sign combinations, each with its own
# slide solve) is the expensive part of a build. Moving them here makes the WHOLE answer
# reproducible and testable outside Fusion, which is what `BuildArmGen.LUNA_SPEC`'s
# precomputed `solved` block is verified against.
#
# An ARM SPEC is a dict; `BuildArmGen` holds the two (G1 and Gento Luna) and nothing here
# reads a joint or a link name.


def spec_joints(spec):
    """Every joint of an arm, base first."""
    return list(spec['fixed']) + list(spec['derived'])


def spec_links(spec):
    """The link table in the (name, a, b, pad_r, width) tuples the solvers take."""
    return [(L['name'], L['a'], L['b'], L['pad_r'], L['width']) for L in spec['links']]


def off_axis_seed(cands, axis):
    """The first candidate direction with at least 0.2 of itself off `axis` (twice the margin
    `armgen.module_frame` refuses below), or world +X / +Y / +Z if none: a +Y seed that never
    makes `module_frame` raise (EXO-578)."""
    for c in list(cands) + [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]:
        n = math.sqrt(g.dot(c, c))
        if n < 1e-12:
            continue
        d = g.dot(c, axis)
        off = math.sqrt(max(0.0, n * n - d * d))
        if off >= 0.2 * n:
            return list(c)
    raise ValueError('no seed direction is off the axis %r' % (axis,))


def next_joint(spec, label):
    """The URDF joint name of the module after `label` in the chain, or None."""
    js = spec_joints(spec)
    for i, j in enumerate(js[:-1]):
        if j['label'] == label:
            return js[i + 1]['name']
    return None


def first_hint(spec, label, name, joints, by_child):
    """The +Y seed for a module that NO link arrives at - the first joint of the chain.

    EXO-150 fixes a module's spin by pointing its encoder at the direction the link arrives
    from, and `solve_spins` says in as many words that the first joint is nobody's stator
    end: it keeps the pose its `y_hint` seeds. On G1 that seed is the pose measured in the
    exo STEP. Without a measured pose the seed is taken from the URDF: +Y points along the
    arm, at the first joint DOWN THE CHAIN whose origin lies off this joint's axis.
    EXO-578: where every later origin lies on the axis (a vertical first joint with the next
    joints straight above it, 15 corpus arms), the next joint's own axis seeds it, else
    world +X / +Y / +Z, whichever is off the axis; it never falls back to a direction along
    the axis (that made `module_frame` raise). A DEFAULT, reported at every run."""
    t, ax = g.joint_world_pose(name, joints, by_child)
    later = [j for j in spec_joints(spec) if j['label'] != label]
    for j in later:
        t2, _a = g.joint_world_pose(j['name'], joints, by_child)
        d = [t2[i] - t[i] for i in range(3)]
        if math.sqrt(g.dot(d, d)) > 1e-9 and abs(g.dot(g.unit(d), ax)) <= 0.9:
            return d, ('DEFAULT (EXO-218): no link arrives at %s, so its +Y seeds along '
                       'the arm, at %s - the first joint down the chain with an origin '
                       'off its axis' % (label, j['label']))
    axes = [g.joint_world_pose(j['name'], joints, by_child)[1] for j in later[:1]]
    seed = off_axis_seed(axes, ax)
    return seed, ('DEFAULT (EXO-578): no link arrives at %s and the arm leaves it along its '
                  'own axis, so its +Y seeds on %s' % (
                      label, 'the next joint\'s axis' if axes and seed == list(axes[0])
                      else 'world %r' % (seed,)))


def seed_frames(spec, joints, by_child, shift, rep=None, signs=None, slides=None):
    """Every module frame one arm needs, as a seed for the spin solve.

    A `fixed` joint keeps the (axis_sign, y_hint) its spec carries - on G1 that is J1..J5,
    the poses EXO-103 and EXO-114 confirmed against the exo STEP. A `derived` joint has no
    counterpart to confirm against: its axis_sign comes from `axis_sign_rule` where
    the pair decides it and is SOLVED where it does not, and its +Y seed is the previous
    module's axis reversed - or, for a joint with no previous module at all (Luna's R1),
    `first_hint`. `signs` overrides the free axis signs; `slides` is the EXO-170 position of
    each module along its own axis, 0 everywhere by default.
    Returns (frames, labels, table)."""
    signs = {} if signs is None else signs
    slides = {} if slides is None else slides
    frames, labels, table = {}, [], {}
    for j in spec['fixed']:
        R, t = g.module_frame(j['name'], joints, by_child, j['axis_sign'], j['y_hint'],
                                   slide=slides.get(j['label'], 0.0))
        frames[j['label']] = (R, [t[i] - shift[i] for i in range(3)])
        labels.append((j['label'], j['name'], j['axis_sign']))
        table[j['label']] = {'axis_sign': j['axis_sign'], 'solved': False,
                             'why': 'the pose measured in the exo STEP (EXO-103 / EXO-114)'}
    prev = spec['fixed'][-1]['name'] if spec['fixed'] else None
    for j in spec['derived']:
        t_j, axis = g.joint_world_pose(j['name'], joints, by_child)
        if prev is None:
            sign, why = None, ('the first joint of the chain: no previous joint, so no link '
                               'arrives and the step decides nothing - the sign is free and '
                               'is solved by the links (EXO-160)')
            hint, hint_why = first_hint(spec, j['label'], j['name'], joints, by_child)
        else:
            t_prev, _a = g.joint_world_pose(prev, joints, by_child)
            sign, why = axis_sign_rule(axis, t_prev, t_j)
            # EXO-578: the rotor face also carries the OUTGOING link: where the step to the next
            # joint says the other way (a wrist folding back, YAM joint5), the sign is free and
            # solved by the links and the pose coverage like any other
            nxt = next_joint(spec, j['label'])
            if sign is not None and nxt is not None:
                t_n, _an = g.joint_world_pose(nxt, joints, by_child)
                dn = [t_n[i] - t_j[i] for i in range(3)]
                ln = math.sqrt(g.dot(dn, dn))
                if ln > 1e-9 and abs(g.dot(axis, dn)) / ln > AXIS_SIGN_MIN:
                    s_next = 1 if g.dot(axis, dn) > 0 else -1
                    if s_next != sign:
                        sign, why = None, ('%s; the step to the next joint says %+d (axis . '
                                           'step %+.4f): free, solved by the links (EXO-578)'
                                           % (why, s_next, g.dot(axis, dn) / ln))
            z_prev = [frames[labels[-1][0]][0][i][2] for i in range(3)]
            hint = [-v for v in z_prev]
            hint_why = 'the previous module\'s axis, reversed (EXO-160)'
            if abs(g.dot(g.unit(hint), axis)) > 0.9:
                hint = off_axis_seed([[0.0, 0.0, 1.0]], axis)
                hint_why = ('the previous module\'s axis is parallel to this one, so the '
                            'seed falls back to world %r (EXO-578: never along the axis)'
                            % (hint,))
        table[j['label']] = {'axis_sign': sign, 'solved': sign is None, 'why': why,
                             'y_hint': hint, 'y_hint_why': hint_why, 'name': j['name']}
        use = signs.get(j['label'], sign or 1)
        R, t = g.module_frame(j['name'], joints, by_child, use, hint,
                                   slide=slides.get(j['label'], 0.0))
        frames[j['label']] = (R, [t[i] - shift[i] for i in range(3)])
        labels.append((j['label'], j['name'], sign))
        prev = j['name']
    return frames, labels, table


def joint_stops(spec, joints, links, signs):
    """`solve_spins`' `stops`: the link stop every LIMITED joint's own URDF limits
    give it, keyed by the joint that carries the rotor pad. `signs[label]` is that module's
    axis sign, the only other thing the rule reads."""
    by_label = dict((j['label'], j) for j in spec_joints(spec))
    out = {}
    if spec.get('tip_link'):
        # EXO-578: the end link carries the last joint's stop like any link
        links = list(links) + [('end', spec_joints(spec)[-1]['label'], None, g.ROTOR_PAD_R,
                                None)]
    windows = spec.get('stop_windows') or {}
    levers = _stop_levers(spec, joints)
    for name, a, b, pad_r, width in links:
        if a not in spec['limited'] or a not in by_label:
            continue
        jd = by_label[a]
        jw = dict(joints[jd['name']], name=jd['name'])
        if a in windows:
            # EXO-608: the module's travel placed where it costs least (`place_windows`).
            # EXO-672 (rule 3, gen-v3 UR5e elbow at -120 .. +210 against +-180): the window
            # must lie inside the URDF limits on some turn; it is kept on that turn
            jw['lower'], jw['upper'] = window_in_limits(windows[a], jw['lower'], jw['upper'],
                                                        jd['name'])
        lj = g.limited_joint(jw, signs[a], pad_r)
        # EXO-916 2: both blocks sized by load: the lane (spec 'stop_lanes', from
        # `choose_stops`) and roots moved out to the owner's 3 mm chord (`stop_geometry`)
        lane = (spec.get('stop_lanes') or {}).get(a)
        geo = stop_geometry(math.degrees(lj['joint_stop_arc']), 2.0 * lj['stop_half'], pad_r,
                            lane)
        lever = levers.get(a, 0.0)
        demand = stop_demand_nm(lever)
        out[a] = {'stop_angle': lj['stop_angle'], 'stop_half': lj['stop_half'],
                  'stop_h': lj['stop_h'], 'window': (lj['lower'], lj['upper']),
                  'joint_stop_arc': lj['joint_stop_arc'],      # EXO-672: per joint
                  'stop_shape': 'plain',
                  'stop_r_in': geo['link'][0], 'stop_r_out': geo['link'][1],
                  'joint_stop_r_in': geo['joint'][0], 'joint_stop_r_out': geo['joint'][1],
                  'stop_lane': lane, 'joint_stop_buttress': geo['buttress'],
                  'stop_pad_ear': geo['ear'], 'lever_mm': lever, 'demand_nm': demand,
                  'break_nm': geo['break_nm'], 'chord_mm': geo['chord_mm'],
                  'stop_why': ('EXO-204/EXO-208: sized from %s\'s URDF limits %+.4f .. '
                               '%+.4f rad (range %.4f rad = %.3f deg) beside the module\'s '
                               '%.3f deg joint stop, axis_sign %+d; built as ONE block of '
                               'arc %.5f deg centred %.5f deg (EXO-218)%s'
                               % (jd['name'], lj['lower'], lj['upper'], lj['range'],
                                  math.degrees(lj['range']),
                                  math.degrees(lj['joint_stop_arc']), lj['axis_sign'],
                                  math.degrees(lj['arc']), lj['stop_angle'],
                                  '' if not lj['capped'] else ' - RANGE CAPPED, see LIMITS'))}
    return out


WINDOW_TOL = 1e-9     # rad


def window_in_limits(window, lower, upper, name='?'):
    """EXO-672: a stop window (lo, hi) rad moved by whole turns so that it lies INSIDE the URDF
    limits [lower, upper] (rule 3: the device never passes a limit the robot has), or a
    ValueError when no turn of it does. A joint without limits takes any window."""
    lo, hi = window
    if lower is None or upper is None:
        return lo, hi
    turn = 2.0 * math.pi
    k = math.ceil((lower - WINDOW_TOL - lo) / turn)
    if hi + k * turn <= upper + WINDOW_TOL:
        return lo + k * turn, hi + k * turn
    raise ValueError('%s: the stop window %.3f .. %.3f deg lies inside the URDF limits %.3f .. '
                     '%.3f deg on no turn (rule 3)' % (name, math.degrees(lo), math.degrees(hi),
                                                       math.degrees(lower),
                                                       math.degrees(upper)))


# ---------------- EXO-916 2: stops sized by load and coverage together ----------------
# The load (EXO-550, Fable; Codex EXO-914 re-ran it): 20 N at the flange on the joint's longest
# lever (the chain length to the mount frame, an upper bound on the moment arm) plus 1.5 N m.
STOP_FORCE_N = 20.0
STOP_TORQUE_NM = 1.5
STOP_SAFETY = 2.0        # a stop is strong enough when its LOWEST break torque is this times
                         # the demand
# The strength of one block, a cantilever standing STOP_ARM_MM of pressure-centroid height on
# its root (the two blocks engage over z -3.6 .. -0.4, 2.0 mm from either root), its root an
# annular sector (Codex stop_loads.py: I about the radial axis, the load tangential): it breaks
# at the lower of bending (STOP_SIGMA_MPA) and root shear (STOP_TAU_MPA), each a (lowest,
# highest) pair. The pairs are fitted to Fable's plain-block table (EXO-550, PLA-CF, the plain
# lane r 20..26 with the 1.8 mm chord root): it gives the table's (lowest, highest) at 5, 7,
# 10, 14 and 15 deg within 6 percent (STOP_BREAK_PLAIN, tested), and unlike the table it does
# not stop at 15 deg (gen-v4 read every wider block as 15: Codex EXO-914). A model, not a
# measurement: print coupons and proof loads are the owner's (EXO-914).
STOP_SIGMA_MPA = (29.0, 55.0)
STOP_TAU_MPA = (13.2, 15.0)
STOP_ARM_MM = 2.0
STOP_BREAK_PLAIN = ((5.0, 1.2, 2.3), (7.0, 2.4, 4.6), (10.0, 5.0, 8.5), (14.0, 9.7, 11.9),
                    (15.0, 11.2, 12.7))      # Fable's table (EXO-550): the calibration data
# The lanes a joint's two blocks may stand in, same bearing (owner: the module is an output):
# None the plain lane (the stator block r JOINT_STOP_R_IN .. MODULE_R 27 on the stator's top
# face, the link block r STOP_R_IN .. the pad radius under the pad); a number, both blocks out
# to that radius (Codex EXO-914: 14 deg to r 33 on the Interbotix waists, 15 deg to r 38 on the
# UR5e and Panda bases), the stator block's overhang past r 27 carried by a 45 deg buttress down
# the stator wall (self-supporting in print: as deep as it stands out), the link block's by an
# ear of its pad over the block's arc. Every part of a lane is drawn in the planner's bodies,
# so its contacts are screened over the whole range, never at the reference pose only.
STOP_LANES = (None, 33.0, 38.0)
STOP_DEPTH_MIN_MM = 1.5          # radial engagement kept by a root moved out (checker: 1.0)
STOP_FOOT_MM = 1.5               # a root moved out for its chord stays this far inside the part
                                 # it stands on (the stator's r 27 top face, the link's pad): a
                                 # lug's buttress and ear add to the root, they never replace it
                                 # (UR10e A5 at 6 deg put both roots at r 29.1, off both parts)
STOP_TRAVEL_STEP_DEG = 0.5       # travels tried per joint
STOP_COV_TARGET = 0.99           # rule 4's mark 0.95 with margin: the stops-only bound
                                 # (rangegate.kinematic_coverage) a choice keeps with strong
                                 # stops; never above the strong lanes' own bound less
                                 # (short of it, no joint is narrowed below what the strong
                                 # lanes keep). The margin is measured: WidowX's 0.980 gave the
                                 # planner 0.973 and the checker 0.958 (062d016)
STOP_COV_FLOOR = 0.97            # only where the strong lanes cannot keep this bound does a
                                 # joint open past its safety factor (said: under_safety)
STOP_CHOOSER = 'load_and_coverage'   # EXO-916 2; 'travels' is gen-v4's choose_travels


def stop_demand_nm(lever_mm):
    """The demand on a stop (N m) for a lever of `lever_mm`: STOP_FORCE_N on it plus
    STOP_TORQUE_NM."""
    return STOP_FORCE_N * lever_mm / 1000.0 + STOP_TORQUE_NM


def block_break_nm(arc_deg, r_in, r_out, r_c):
    """(lowest, highest) torque (N m) at which one stop block breaks: a load at radius r_c,
    the lower of root bending and root shear (STOP_SIGMA_MPA, STOP_TAU_MPA). A half width over
    90 deg is taken as 90 (conservative: the far part of a wide block is not counted)."""
    if r_out <= r_in or arc_deg <= 0.0:
        return 0.0, 0.0
    h = min(math.radians(arc_deg) / 2.0, math.pi / 2.0)
    inertia = (r_out ** 4 - r_in ** 4) / 4.0 * (h - math.sin(2.0 * h) / 2.0)
    z_mod = inertia / (r_out * math.sin(h))
    area = h * (r_out ** 2 - r_in ** 2)
    return tuple(min(sig * z_mod / STOP_ARM_MM, tau * area) * r_c / 1000.0
                 for sig, tau in zip(STOP_SIGMA_MPA, STOP_TAU_MPA))


def stop_root_for(arc_deg, r_min):
    """A block's root radius: r_min, moved out until its chord 2 r sin(arc / 2) is the owner's
    wall (armgen.STOP_MIN_CHORD_MM)."""
    s_ = math.sin(math.radians(min(arc_deg, 180.0)) / 2.0)
    return r_min if s_ <= 0.0 else max(r_min, g.STOP_MIN_CHORD_MM / (2.0 * s_))


def stop_geometry(a_deg, b_deg, pad_r, lane):
    """EXO-916 2: both blocks of one joint stop in a lane (STOP_LANES): {'joint': (r_in, r_out),
    'link': (r_in, r_out), 'buttress', 'ear' (None in the plain lane), 'chord_mm' (joint, link:
    2 r_in sin(arc / 2), the checker's rule 5 root), 'engage_mm' (radial overlap), 'break_nm'
    (lowest, highest: the weaker block), 'ok' (both chords at the wall and the engagement at
    STOP_DEPTH_MIN_MM)}."""
    rj = (stop_root_for(a_deg, g.JOINT_STOP_R_IN), lane or g.MODULE_R)
    rl = (stop_root_for(b_deg, g.STOP_R_IN), lane or pad_r)
    lo, hi = max(rj[0], rl[0]), min(rj[1], rl[1])
    engage = hi - lo
    ok = (engage >= STOP_DEPTH_MIN_MM - 1e-9 and rj[0] <= g.MODULE_R - STOP_FOOT_MM + 1e-9
          and rl[0] <= pad_r - STOP_FOOT_MM + 1e-9)
    r_c = (lo + hi) / 2.0
    brk = (0.0, 0.0)
    if ok:
        bj, bl = block_break_nm(a_deg, rj[0], rj[1], r_c), block_break_nm(b_deg, rl[0], rl[1],
                                                                            r_c)
        brk = (min(bj[0], bl[0]), min(bj[1], bl[1]))
    buttress = None if rj[1] <= g.MODULE_R + 1e-9 else {
        'r_in': g.MODULE_R, 'r_out': rj[1], 'arc_deg': a_deg,
        'z': [g.JOINT_STOP_Z[0] - (rj[1] - g.MODULE_R), g.JOINT_STOP_Z[0]],
        'why': '45 deg buttress under the block\'s overhang past the stator wall'}
    ear = None if rl[1] <= pad_r + 1e-9 else {
        'r_in': pad_r, 'r_out': rl[1], 'arc_deg': b_deg, 'z': [0.0, g.ROTOR_PAD_T],
        'why': 'the pad grown over the block\'s arc to carry its root'}
    return {'joint': rj, 'link': rl, 'buttress': buttress, 'ear': ear, 'engage_mm': engage,
            'chord_mm': (2.0 * rj[0] * math.sin(math.radians(min(a_deg, 180.0)) / 2.0),
                         2.0 * rl[0] * math.sin(math.radians(min(b_deg, 180.0)) / 2.0)),
            'break_nm': brk, 'ok': ok, 'lane': lane}


def _travel_break(travel_deg, lane, pad_r=g.ROTOR_PAD_R):
    """The lowest break torque of a joint stop of `travel_deg` in `lane`, equal arcs (0 when
    the lane cannot hold the chord and the engagement)."""
    a, b = g.stop_arcs(math.radians(travel_deg))
    geo = stop_geometry(math.degrees(a), math.degrees(b), pad_r, lane)
    return geo['break_nm'][0] if geo['ok'] else 0.0


def _stop_drawable(travel_deg, lane, pad_r=g.ROTOR_PAD_R):
    """Can a joint stop of `travel_deg` (equal arcs) be drawn in `lane`: both roots at the
    owner's chord on their parts, the engagement kept?"""
    a, b = g.stop_arcs(math.radians(travel_deg))
    return stop_geometry(math.degrees(a), math.degrees(b), pad_r, lane)['ok']


def choose_stops(spec, joints, by_child, shift):
    """EXO-916 2 (EXO-914, EXO-738): every limited joint's travel and stop lane, chosen by load
    and coverage together. Per joint, for each lane of STOP_LANES, the widest travel (inside the
    URDF range, at most one turn's maximum, STOP_TRAVEL_STEP_DEG steps) whose two equal blocks
    break at STOP_SAFETY times the demand or more. A joint whose whole URDF range already holds
    in the plain lane keeps it. The others are opened lane by lane, all together (level 0 the
    plain lane's travels, 1 and 2 the lugs'), to the first level whose stops-only bound (rule
    4's upper bound, other inverse kinematics branches included) reaches STOP_COV_TARGET, or the
    strong lanes' own bound when that is lower; a last level (the widest drawable travel in the
    widest lane, under the safety factor and said so) is used only where the strong lanes keep
    less than STOP_COV_FLOOR. Then, most loaded joint first, each is closed back level by level
    while the bound holds: the smallest travel that keeps rule 4 above its mark, in the weakest
    lane that is strong enough. Windows centred on the URDF range.
    Returns (spec with 'stop_windows' and 'stop_lanes', record)."""
    import rangegate
    rows = _joint_rows(spec, joints, by_child, shift)
    levers = _stop_levers(spec, joints)
    lim = [r for r in rows if r['lower'] is not None and r['label'] in spec['limited']]
    tip = spec.get('mount_link') or spec.get('tip_link')
    pseudo = {'joints': rows, 'shift': shift, 'end_link': None, 'key': spec.get('key'),
              'urdf': spec['urdf'], 'order': [r['label'] for r in rows],
              'names': dict((r['label'], r['name']) for r in rows)}
    if tip:
        _R, t_tip = link_world_frame(tip, joints, by_child)
        pseudo['end_link'] = {'end_mount': {'t': [v * 1000.0 for v in t_tip]}}
    cap = math.degrees(g.max_limited_range())
    plan_j = {}
    for r in lim:
        lab = r['label']
        rng = math.degrees(r['upper'] - r['lower'])
        top = min(rng, cap)
        demand = stop_demand_nm(levers.get(lab, 0.0))
        need = STOP_SAFETY * demand
        cands = [top] + [k * STOP_TRAVEL_STEP_DEG for k in range(
            int(math.floor(top / STOP_TRAVEL_STEP_DEG - 1e-9)), 0, -1)]
        widest = dict((lane, next((w for w in cands if _travel_break(w, lane) >= need), None))
                      for lane in STOP_LANES)
        levels = []
        for lane in STOP_LANES:
            if widest[lane] is not None:
                levels.append((widest[lane], lane, True))
        # the widest travel the blocks can be drawn at (both 3 mm roots on their parts), in the
        # widest lane: under the safety factor where the strong levels stop short of it
        drawable = next((w for w in cands if _stop_drawable(w, STOP_LANES[-1])), None)
        if drawable is not None and (not levels or levels[-1][0] < drawable - 1e-9):
            levels.append((drawable, STOP_LANES[-1], False))
        # the same travel in a weaker lane is never kept: drop levels that open nothing
        lev2 = []
        for lv in levels:
            if not lev2 or lv[0] > lev2[-1][0] + 1e-9:
                lev2.append(lv)
        plan_j[lab] = {'row': r, 'range': rng, 'top': top, 'demand': demand,
                       'lever': levers.get(lab, 0.0), 'widest': widest, 'levels': lev2}

    def centred(r, wdeg):
        mid = (r['lower'] + r['upper']) / 2.0
        w = math.radians(wdeg)
        return (mid - w / 2.0, mid + w / 2.0)

    def windows_at(state):
        win = dict((r['label'], rangegate._device_range(r)) for r in rows)
        for lab, k in state.items():
            pj = plan_j[lab]
            lv = pj['levels'][min(k, len(pj['levels']) - 1)]
            win[lab] = centred(pj['row'], lv[0])
        return win

    def kin(state):
        add_work(WORK_KIN_COV * rangegate.COV_SAMPLES)
        return rangegate.kinematic_coverage(pseudo, windows_at(state))
    nmax = max([len(p['levels']) for p in plan_j.values()] or [1])
    full_state = dict((lab, len(p['levels']) - 1) for lab, p in plan_j.items())
    full = kin(full_state) if plan_j else 1.0
    # EXO-916 2: strong stops first: the bound every joint's strongest strong level keeps;
    # the levels past the safety factor only where that bound is under STOP_COV_FLOOR
    strong_state = dict((lab, max([i for i, lv in enumerate(p['levels']) if lv[2]] or [0]))
                        for lab, p in plan_j.items())
    strong = kin(strong_state) if plan_j else 1.0
    if strong >= STOP_COV_FLOOR - 1e-12 and any(strong_state[l_] < full_state[l_]
                                                 for l_ in plan_j):
        target = min(STOP_COV_TARGET, strong)
        nmax = max([strong_state[l_] + 1 for l_ in plan_j] or [1])
        for l_, p_ in plan_j.items():
            p_['levels'] = p_['levels'][:strong_state[l_] + 1]
        full_state, full_used = strong_state, strong
    else:
        target = min(STOP_COV_TARGET, full)
        full_used = full
    state, bound = None, None
    for k in range(nmax):
        check_deadline()
        st_ = dict((lab, min(k, len(p['levels']) - 1)) for lab, p in plan_j.items())
        b_ = kin(st_) if k < nmax - 1 else full_used
        if b_ >= target - 1e-12 or k == nmax - 1:
            state, bound = st_, b_
            break
    for lab in sorted(plan_j, key=lambda l_: (-plan_j[l_]['lever'], l_)):
        while state[lab] > 0:
            check_deadline()
            trial = dict(state)
            trial[lab] -= 1
            b_ = kin(trial)
            if b_ < target - 1e-12:
                break
            state, bound = trial, b_
    rec = {'stop_only_full': full, 'stop_only_strong': strong, 'target': target,
           'stop_only': bound, 'safety': STOP_SAFETY, 'joints': []}
    windows, lanes = {}, {}
    for r in lim:
        lab = r['label']
        pj = plan_j[lab]
        wdeg, lane, strong = pj['levels'][state[lab]]
        if wdeg < pj['range'] - 1e-9:
            windows[lab] = centred(r, wdeg)
        lanes[lab] = lane
        a, _b = g.stop_arcs(math.radians(wdeg))
        rec['joints'].append({
            'joint': lab, 'lever_mm': pj['lever'], 'demand_nm': pj['demand'],
            'urdf_range_deg': pj['range'], 'travel_deg': wdeg, 'lane_r_out': lane,
            'block_arc_deg': math.degrees(a), 'break_low_nm': _travel_break(wdeg, lane),
            'safety_met': strong,
            'widest_travel_by_lane': dict(('plain' if k_ is None else 'r%.0f' % k_, v_)
                                          for k_, v_ in pj['widest'].items())})
    sized = [lab for lab, pj in plan_j.items() if len(pj['levels']) > 1]
    return dict(spec, stop_windows=windows, stop_lanes=lanes, stop_load_sized=sized), rec


def upgrade_lanes(spec, plan):
    """EXO-916 2: 'then the strongest block that fits'. On the plan the search returned, each
    joint whose travel the load limits (`choose_stops`' stop_load_sized), most loaded first,
    is moved to the next wider lane while that costs nothing on the screening configurations
    (`rangegate.quality`: no part refused, no more device contacts at the reference pose, no
    lower device coverage, the tool box no worse): its lug is screened over the whole range,
    not at the reference pose. Returns (plan, spec, record)."""
    import rangegate
    lanes = dict(spec.get('stop_lanes') or {})
    sized = [lab for lab in spec.get('stop_load_sized') or [] if lab in plan['stops']]
    rec = []
    if not sized:
        return plan, spec, rec
    cur, q0 = plan, rangegate.quality(plan)

    def nref(p):
        return (sum(1 for L in p['links'] if L['route'] is None),
                int(bool(p.get('end_link') and p['end_link'].get('refused'))))
    for lab in sorted(sized, key=lambda l_: (-plan['stops'][l_].get('lever_mm', 0.0), l_)):
        i0 = STOP_LANES.index(lanes.get(lab))
        for lane in STOP_LANES[i0 + 1:]:
            check_deadline()
            sp2 = dict(spec, stop_lanes=dict(lanes, **{lab: lane}),
                       route_variants=dict(cur.get('route_variants') or {}))
            trial = plan_at(sp2, cur['combo'], cur['slides'])
            qt = rangegate.quality(trial)
            fits = (nref(trial) <= nref(cur) and len(qt['home']) <= len(q0['home'])
                    and qt['cov_device'] >= q0['cov_device'] - 1e-12
                    and len(qt['tool']) <= len(q0['tool']))
            rec.append({'joint': lab, 'lane_r_out': lane, 'taken': fits,
                        'home': len(qt['home']), 'cov_device': qt['cov_device'],
                        'cov_device_before': q0['cov_device']})
            if not fits:
                break
            lanes[lab] = lane
            spec, cur, q0 = sp2, trial, qt
    return cur, spec, rec


def _stop_levers(spec, joints):
    """{label: mm} the chain length from each arm joint's origin through the later ones to
    the mount link's origin at q = 0: an upper bound on the lever a push at the flange has
    about that joint (EXO-550's demand)."""
    by_child = dict((jd['child'], nm) for nm, jd in joints.items() if jd.get('child'))
    js = spec_joints(spec)
    pts = [g.joint_world_pose(j['name'], joints, by_child)[0] for j in js]
    tip = spec.get('mount_link') or spec.get('tip_link')
    if tip:
        pts.append(link_world_frame(tip, joints, by_child)[1])
    out = {}
    for k, j in enumerate(js):
        out[j['label']] = 1000.0 * sum(math.sqrt(sum((pts[i + 1][c] - pts[i][c]) ** 2
                                                     for c in range(3)))
                                       for i in range(k, len(pts) - 1))
    return out


def stop_strength(plan):
    """EXO-916 2 (information, written into the plan): per joint with a stop, its lane, both
    blocks' arcs, radii and root chords, the buttress and the pad ear of a lug, the lever and
    the demand (STOP_FORCE_N on the chain length to the mount frame plus STOP_TORQUE_NM), the
    break torque of the weaker block (`block_break_nm`, lowest and highest) and the safety
    factor range; `under_safety` when the lowest factor is under STOP_SAFETY (no lane holds the
    travel rule 4 needs: a floating ring or a narrower travel, the owner's call)."""
    out = []
    for j in plan['joints']:
        st = (plan.get('stops') or {}).get(j['label'])
        if not st:
            continue
        demand = st.get('demand_nm') or stop_demand_nm(st.get('lever_mm') or 0.0)
        brk = st.get('break_nm') or (0.0, 0.0)
        chord = st.get('chord_mm') or (None, None)
        out.append({'joint': j['label'], 'name': j.get('name'), 'shape': 'plain',
                    'lane_r_out': st.get('stop_lane'),
                    'travel_deg': math.degrees(st['window'][1] - st['window'][0]),
                    'joint_stop_arc_deg': math.degrees(st['joint_stop_arc']),
                    'link_stop_arc_deg': 2.0 * st['stop_half'],
                    'joint_stop_r': [st.get('joint_stop_r_in'), st.get('joint_stop_r_out')],
                    'link_stop_r': [st.get('stop_r_in'), st.get('stop_r_out')],
                    'root_chord_mm': list(chord), 'buttress': st.get('joint_stop_buttress'),
                    'pad_ear': st.get('stop_pad_ear'),
                    'lever_mm': st.get('lever_mm'), 'demand_nm': demand,
                    'break_nm': list(brk), 'sf': [brk[0] / demand, brk[1] / demand],
                    'under_safety': brk[0] < STOP_SAFETY * demand - 1e-9,
                    'model': 'root bending (sigma %s MPa) and shear (tau %s MPa) at %.1f mm '
                             'pressure height, fitted to EXO-550\'s table' % (
                                 list(STOP_SIGMA_MPA), list(STOP_TAU_MPA), STOP_ARM_MM)})
    return out


def axis_signs_of(spec, combo, table):
    """Every module's axis sign at one combination of the free ones."""
    out = dict((j['label'], j['axis_sign']) for j in spec['fixed'])
    for j in spec['derived']:
        lab = j['label']
        out[lab] = combo.get(lab, table[lab]['axis_sign'] or 1)
    return out


def axis_sign_key(ok, total, slides, side_rank, k, lost=0.0):
    """The order `solve_axis_signs` ranks combinations by, smallest wins: most links routed,
    then (EXO-526) the least joint range lost to the range gate (to 0.1 deg), shortest total
    centre line (to 1e-6 mm), least total slide, then (EXO-444, 0 for an arm without the wrist
    side rule) the wrist side rank, then the lowest combination."""
    return (-ok, round(lost, 1), round(total, 6), round(sum(abs(v) for v in slides.values()), 6),
            side_rank, k)


def solve_axis_signs(spec, joints, by_child, shift, links, table, rep, order,
                     only=None, scores=None, fixed=None):
    """Solve every axis sign `axis_sign_rule` left free AND the EXO-170 slides, together.

    Free signs are enumerated (2^n, n = 2 on G1). At EACH combination the slides are solved
    first - `solve_slides` - because which way a module faces decides which way its
    body hangs off the joint and therefore what a slide has to clear. Then the whole chain
    is spun by the EXO-150 rule and every link is sized. The rule: keep the combinations
    whose links all route; among those take the shortest total centre line; then the least
    total slide; then the lowest combination.

    EXO-214: the slide solve is no longer body-only. It is handed `route_fits` -
    the whole-pair test, which re-seeds the chain at a trial slide, spins it and sizes every
    link with that joint's own link stop - so a slide is the minimum that makes the pair FIT
    and not merely the minimum that opens the two bodies.

    EXO-218: `spec['solved']` short-circuits the ENUMERATION, not the rule. The solve is
    pure Python and deterministic, and on Gento Luna it is 2^5 combinations each of which
    slides four candidates against the router - tens of minutes per combination, hours in
    total, which is not something to spend inside a Fusion session holding a document. So
    the answer may be computed ahead of time by these same functions and handed back here,
    where it is VERIFIED rather than re-derived: every pair must fit at it, every module
    pair must clear `MIN_CLEARANCE`, and every non-zero slide must be MINIMAL - a hair less
    and its own pair stops fitting. A verification that fails raises, by name.

    Returns (frames, combo, slides, slide_rows)."""
    if spec.get('solved'):
        return verify_solved(spec, joints, by_child, shift, links, table, rep, order)
    free = [lab for lab, f in table.items() if f['solved']]
    free.sort()
    best = None
    rule = wrist_side_rule(spec, joints, by_child)
    # `only` / `scores` (EXO-218) are how the enumeration is spread over processes: `only`
    # restricts it to a subset of the 2^n combinations and `scores` collects
    # (key, combo, slides) for every one tried, so the runs can be merged and the SAME rule
    # applied to the whole set. Neither changes what any one combination computes.
    for k in (range(2 ** len(free)) if only is None else only):
        combo = dict((lab, 1 if (k >> i) & 1 == 0 else -1) for i, lab in enumerate(free))
        frames, _labels, _tbl = seed_frames(spec, joints, by_child, shift, signs=combo)
        stops = joint_stops(spec, joints, links, axis_signs_of(spec, combo, table))

        def fits(slides, _combo=combo, _stops=stops):
            trial, _l, _t = seed_frames(spec, joints, by_child, shift, signs=_combo,
                                        slides=slides)
            return route_fits(trial, links, _stops)

        # EXO-578: an arm with an end link starts its last module where the mount face holds
        # the tip frame, and never lets it slide past that
        smax = end_slide_max(spec, joints, by_child, axis_signs_of(spec, combo, table)) or {}
        slides, srows = solve_slides(frames, order, fits=fits, init=smax, slide_max=smax,
                                     fixed=fixed)
        # EXO-481: a stepped edge entry between parallel planes is offered the slide that
        # makes it one flat plate. Returns at once on an arm whose pairs are all square.
        slides, frows = flatten_steps(
            lambda sl, _combo=combo: seed_frames(spec, joints, by_child, shift, signs=_combo,
                                                 slides=sl)[0],
            links, order, slides, stops, slide_max=smax, fixed=fixed)
        srows = srows + frows
        # EXO-526's range repair ran here once PER SIGN COMBINATION (65 % of YAM's plan time,
        # Fable EXO-582). EXO-578: `plan_arm` improves the chosen combination once, by pose
        # coverage; a spec asks for the old per-combination repair with 'range_repair':
        # 'per_combo'.
        lost = 0.0
        if spec.get('range_repair') == 'per_combo':
            slides, rrows, lost = range_repair_slides(spec, joints, by_child, shift, links,
                                                      order, slides, stops, combo, rep,
                                                      slide_max=smax)
            srows = srows + rrows
        frames, _labels, _tbl = seed_frames(spec, joints, by_child, shift, signs=combo,
                                            slides=slides)
        ok, total, why = 0, 0.0, []
        spun = dict(frames)
        for name, a, b, pad_r, width in links:
            RA, tA = spun[a]
            RB, tB = spun[b]
            R_ab, t_ab = g.relative_frame(RA, tA, RB, tB)
            # EXO-186: the tongue is solved once and the spin is SNAPPED once to the
            # nearest quarter turn, so the chain is walked with `spin_check`, not with
            # `encoder_spin` alone. A pair whose ROUTE refuses still turns its module by
            # the square rule and the walk goes on.
            try:
                route, fit = spin_check(R_ab, t_ab, pad_r, width)
                spun[b] = (g.frame_spun(RB, fit['spin']), tB)
                ok += 1
                total += path_length(route)
            except ValueError as e:
                why.append('%s: %s' % (name, e))
                try:
                    spin, _info = encoder_spin(R_ab, t_ab)
                except ValueError:
                    # not square and the general route refused it too (EXO-471/481): keep the
                    # seed pose and walk on, as `solve_spins` does. Never reached on G1 or Luna.
                    continue
                spun[b] = (g.frame_spun(RB, spin), tB)
        # EXO-444: the wrist side rule (G1 right arm only, `spec['wrist_side']`): a TIE-BREAK
        # after links, centre line and slide - before the lowest combination. 0 everywhere
        # for an arm without the rule, so its answer is what it always was.
        side_rank, side_off = 0, None
        if rule is not None:
            side_rank, side_off = g.wrist_side_rank(rule, frames)
        key = axis_sign_key(ok, total, slides, side_rank, k, lost)
        if scores is not None:
            scores.append({'k': k, 'key': list(key), 'combo': dict(combo),
                           'slides': dict(slides), 'ok': ok, 'total': total,
                           'why': list(why), 'side_rank': side_rank,
                           'side_offset_mm': side_off})
        if best is None or key < best[0]:
            best = (key, combo, frames, why, slides, srows)
    if best is None:
        raise ValueError('no axis-sign combination was tried')
    key, combo, frames, why, slides, srows = best
    if rule is not None:
        rep(wrist_side_line(rule, frames, key[4]))
    rep('Module axis direction, the one thing the URDF does not fix (EXO-158):')
    for lab in sorted(table):
        f = table[lab]
        if f['solved']:
            rep('  %-3s %+d - SOLVED from the link: %s. %d of %d links route at this '
                'combination, total centre line %.3f mm%s'
                % (lab, combo[lab], f['why'], -key[0], len(links), key[2],
                   '' if not why else '; refused: %s' % why[0].split(':')[0]))
        else:
            rep('  %-3s %+d - %s' % (lab, f['axis_sign'], f['why']))
    return frames, combo, slides, srows


# ---------------- EXO-444: the wrist side rule and its reach check ----------------
# The rule and its reasons are in armgen (`WRIST_OUTER_MAX_MM` and the comment above it): it is
# specific to the G1 right arm's wrist, carried by `spec['wrist_side']`, and an arm without that
# key (Gento Luna) is solved exactly as before.

def wrist_side_rule(spec, joints, by_child):
    """The spec's 'wrist_side' rule with its world `outer` direction derived from the URDF
    (`armgen.outer_direction` at the rule's joint), or None for an arm without the rule."""
    r = spec.get('wrist_side')
    if not r:
        return None
    jname = dict((j['label'], j['name']) for j in spec_joints(spec))[r['joint']]
    t_w, ax_w = g.joint_world_pose(jname, joints, by_child)
    out = dict(r)
    out['outer'] = g.outer_direction(t_w, ax_w)
    out['joint_world'] = t_w
    return out


def wrist_side_line(rule, frames, rank):
    """One report line for the tie-break, with the numbers it read."""
    _r, off = g.wrist_side_rank(rule, frames)
    return ('Wrist side rule (EXO-444, %s only): outer = world (%+.3f, %+.3f, %+.3f), derived '
            'from %s\'s world y %+.4f m (away from the sagittal midplane), square to its axis; '
            '%s origin %+.3f mm to the outer side of the %s axis -> %s (want %s)%s'
            % (rule.get('arm', 'this arm'), rule['outer'][0], rule['outer'][1], rule['outer'][2],
               rule['joint'], rule['joint_world'][1], rule['module'], off, rule['joint'],
               'INNER' if off < 0 else 'OUTER', rule.get('side', 'inner'),
               '' if not rank else ' - the rule could not be met by any tied combination'))


def link_points(route, step=ACT_STEP):
    """Surface samples of the WHOLE link in its rotor-pad frame A (mm): `link_samples` (ribbon,
    collar, pad, stop block, fused top) plus the landing plate's outline on both its faces."""
    pts = [p for _part, p in link_samples(route, step=step)]
    num = route['numbers']
    Rt = route.get('R_t') or route['R_b']
    t = num['t_ab']
    for sg in route['flange']:
        for (x, y) in g._seg_points(sg, step):
            for z in (g.STATOR_UNDERSIDE_Z - g.PAD_T, g.STATOR_UNDERSIDE_Z):
                pts.append([t[i] + Rt[i][0] * x + Rt[i][1] * y + Rt[i][2] * z
                            for i in range(3)])
    return pts


def wrist_outer_reach(rule, frames, routes):
    """EXO-444 check: how far every module in rule['reach_modules'] and every link in
    rule['reach_links'] reaches to the outer side of the rule's joint axis, mm.
    `routes` {link name: (a, route)}. Returns rows [(what, reach_mm)], farthest first."""
    R7, t7 = frames[rule['joint']]
    t7m = [v * 1000.0 for v in t7]
    o = rule['outer']
    rows = []
    for lab in rule['reach_modules']:
        R, t = frames[lab]
        rows.append(('%s module' % lab,
                     g.module_support(R, [v * 1000.0 for v in t], o) - g.dot(t7m, o)))
    for name in rule['reach_links']:
        if name not in routes:
            rows.append((name, None))
            continue
        a, route = routes[name]
        RA, tA = frames[a]
        best = -1e18
        for p in link_points(route):
            w = [g.dot([RA[i][k] for k in range(3)], p) + tA[i] * 1000.0 for i in range(3)]
            best = max(best, g.outer_offset(w, t7m, o))
        rows.append((name, best))
    rows.sort(key=lambda r: -1e18 if r[1] is None else -r[1])
    return rows


def wrist_outer_check(rule, frames, routes):
    """`wrist_outer_reach` against rule['max_outer_mm']: returns (rows, report line) and RAISES
    ValueError, by name and number, if anything reaches farther or a named link is missing."""
    rows = wrist_outer_reach(rule, frames, routes)
    lim = rule['max_outer_mm']
    R7 = frames[rule['joint']][0]
    loc = [g.dot(rule['outer'], [R7[i][k] for i in range(3)]) for k in range(3)]
    line = ('Wrist outer-side check (EXO-444): outer = %s module (%+.3f, %+.3f, %+.3f) on the spun '
            'frames; reach to the outer side of the %s axis, need <= %.1f mm: %s'
            % (rule['joint'], loc[0], loc[1], loc[2], rule['joint'], lim, ', '.join(
                '%s %s' % (w, 'NOT SIZED' if v is None else '%.3f' % v) for w, v in rows)))
    bad = [(w, v) for w, v in rows if v is None or v > lim + 1e-9]
    if bad:
        raise ValueError('EXO-444 wrist outer-side check FAILED: %s (limit %.1f mm to the outer '
                         'side of the %s axis, where the cuff and the operator\'s forearm go)'
                         % (', '.join('%s %s' % (w, 'not sized' if v is None else '%.3f mm' % v)
                                      for w, v in bad), lim, rule['joint']))
    return rows, line


# ---------------- default rounding (EXO-151) ----------------
# EXO-144's builder leaves every elbow sharp. These are DEFAULTS, stated as inputs with a
# default, not measured off any Link N R - although the hand-made and the old generated links
# happen to draw the same two numbers (`armgen.L_FILLET_IN` 3.0, `armgen.L_ROUND_OUT` 10.0).
ELBOW_R_IN = 3.0                # concave: the ribbon meets a plate on the inside of an elbow
ELBOW_R_OUT = 10.0              # convex: the outer corner of that elbow


def verify_solved(spec, joints, by_child, shift, links, table, rep, order):
    """Check a precomputed `spec['solved']` = {'signs': .., 'slides': .., 'why': ..} and
    report every number it was checked on (EXO-218). Same signature and same return as
    `solve_axis_signs`; raises ValueError, by name, on anything that does not hold."""
    pre = spec['solved']
    free = sorted(lab for lab, f in table.items() if f['solved'])
    combo = dict((lab, pre['signs'][lab]) for lab in free)
    slides = dict((lab, float(pre['slides'].get(lab, 0.0))) for lab in order)
    stops = joint_stops(spec, joints, links, axis_signs_of(spec, combo, table))

    def fits(sl):
        trial, _l, _t = seed_frames(spec, joints, by_child, shift, signs=combo, slides=sl)
        return route_fits(trial, links, stops)

    frames, _labels, _tbl = seed_frames(spec, joints, by_child, shift, signs=combo,
                                        slides=slides)
    rep('')
    rep('Axis signs and slides: PRECOMPUTED and VERIFIED here, not enumerated (EXO-218). '
        'The solve is `sweepgen.solve_axis_signs` - pure Python, deterministic, no Fusion - '
        'and on this arm it is 2^%d combinations x four slide candidates each, hours of '
        'router calls. It was run by that function outside Fusion; this build checks the '
        'answer. %s' % (len(free), pre.get('why', '')))
    ok, why, pair, per = fits(slides)
    for (a, b), (good, w) in sorted(per.items(), key=lambda kv: order.index(kv[0][0])):
        rep('  VERIFY %s <-> %s: %s' % (a, b, 'fits' if good else 'DOES NOT FIT - %s' % w))
    gaps = module_pairs(frames, order, {})
    rep('  VERIFY closest module pair %s <-> %s at %.3f mm (need MIN_CLEARANCE %.1f)'
        % (gaps[0][0], gaps[0][1], gaps[0][2], g.MIN_CLEARANCE))
    if gaps[0][2] < g.MIN_CLEARANCE - 1e-9:
        raise ValueError('the precomputed slides leave %s <-> %s at %.3f mm, under '
                         'MIN_CLEARANCE %.1f' % (gaps[0][0], gaps[0][1], gaps[0][2],
                                                 g.MIN_CLEARANCE))
    if not ok:
        raise ValueError('the precomputed axis signs / slides do not fit: %s' % why)
    # Tightness, REPORTED and not raised on. `solve_slides` takes one slide per ROUND and
    # each is the minimum at the round it was taken; it is not a property of the FINAL set.
    # A later round that moves a module's neighbour can leave an earlier slide with room to
    # spare - Luna's R1 is solved before R2 slides +29.501 mm, and afterwards a hair less of
    # R1 still fits. That is the rule working, not a broken answer, so the line says which
    # slides are still tight and which a later round loosened. The two things that ARE
    # invariants of the answer - every pair fits, no module pair under MIN_CLEARANCE - raise.
    for lab in order:
        v = slides[lab]
        if abs(v) < 1e-9:
            continue
        less = dict(slides)
        less[lab] = v - (SLIDE_TOL * 4.0) * (1.0 if v > 0 else -1.0)
        r = fits(less)
        rep('  VERIFY %s slide %+.4f mm: at %+.4f mm the chain %s'
            % (lab, v, less[lab],
               'STILL FITS - tight at its own round, loosened by a later one'
               if r[0] else 'stops fitting (%s) - still TIGHT' % (r[1].split(':')[0])))
    # no candidate rows: the four candidates per pair were sized by `solve_slides` in the
    # run that produced `spec['solved']`, not here. What this build can say about them is
    # the VERIFY lines above - every pair fits and every slide is minimal - so the slide
    # table is left to report the slides themselves.
    rows = []
    rule = wrist_side_rule(spec, joints, by_child)
    if rule is not None:
        rank, _off = g.wrist_side_rank(rule, frames)
        rep(wrist_side_line(rule, frames, rank))
        if rank:
            raise ValueError('the precomputed axis signs put %s on the wrong side of the %s '
                             'axis (EXO-444 wrist side rule)' % (rule['module'], rule['joint']))
    rep('Module axis direction, the one thing the URDF does not fix (EXO-158):')
    for lab in sorted(table):
        f = table[lab]
        if f['solved']:
            rep('  %-3s %+d - SOLVED from the link (verified here): %s'
                % (lab, combo[lab], f['why']))
        else:
            rep('  %-3s %+d - %s' % (lab, f['axis_sign'], f['why']))
    return frames, combo, slides, rows


def elbow_radii(route, r_in=None, r_out=None):
    """The two default rounds, and what each recorded guard leaves of them.

    Guard EXO-79 is the one that bites: the landing plate's FAR face is the face that bolts to
    module B, so it has to stay flat where it crosses the r `STATOR_PAD_R` rim, and a convex
    round on it may start no closer than `RIM_MARGIN` past that rim. The elbow's outer round
    starts `r_out` back from the tongue end, so `r_out <= y_end - (STATOR_PAD_R + RIM_MARGIN)`.

    Guard EXO-124/128 caps the inner round: it grows the ribbon's footprint on the plate's
    near face by `r_in`, and every insert there still has to keep `HOLE_FLAT_RING`.

    Returns both radii, both caps, and why each was reduced. A reduction is a number, never a
    silent clamp."""
    ri = ELBOW_R_IN if r_in is None else r_in
    ro = ELBOW_R_OUT if r_out is None else r_out
    # EXO-177: the round runs along the tongue's END, which is not one plane square to
    # the tongue any more; `y_round` is the nearest that end gets to the plate axis.
    cap_rim = route.get('y_round', route['y_end']) - (g.STATOR_PAD_R + RIM_MARGIN)
    num = route['numbers']
    R_s = route.get('R_t') or route['R_b']
    inserts = g.insert_slab_points(num, [R_s[i][0] for i in range(3)],
                                   [R_s[i][1] for i in range(3)],
                                   [R_s[i][2] for i in range(3)])
    if route['foot_box'] is None:
        # EXO-481: an edge entry has no footprint on the plate's faces; its inside round is
        # where the strip meets the rim, held to the inserts' rings by the outline itself
        d_rib = min(g.outline_point_dist(i['slab'], route['flange']) for i in inserts)
    else:
        d_rib = min(g._rect_point_dist(i['slab'], *route['foot_box']) for i in inserts)
    cap_seat = d_rib - g.HOLE_R - g.HOLE_FLAT_RING
    out = {'r_in_asked': ri, 'r_out_asked': ro,
           'r_in': min(ri, cap_seat), 'r_out': min(ro, cap_rim),
           'cap_rim': cap_rim, 'cap_seat': cap_seat}
    out['why_in'] = ('' if out['r_in'] >= ri - 1e-9 else
                     'reduced to %.3f by EXO-124/128: the nearest insert is %.3f mm from the '
                     'ribbon footprint and needs %.2f mm of flat ring'
                     % (out['r_in'], d_rib, g.HOLE_FLAT_RING))
    out['why_out'] = ('' if out['r_out'] >= ro - 1e-9 else
                      'reduced to %.3f by EXO-79: the tongue ends %.3f mm out and the plate\'s '
                      'far face must stay flat to r %.1f + %.1f'
                      % (out['r_out'], route['y_end'], g.STATOR_PAD_R, RIM_MARGIN))
    return out


# ---------------- report ----------------

def describe(route):
    n = route
    if n.get('general'):
        return _pairgen().describe(n)                # EXO-481: its own report
    out = ['ribbon %.0f x %.1f mm, %d path segments' % (n['width'], n['thickness'],
                                                        len(n['path']))]
    if n['plan_alpha_deg']:
        out.append('plan turn %.2f deg, r %.1f, s %.2f -> %.2f (%+.2f mm of the pair\'s '
                   '%+.2f mm lateral offset taken here)'
                   % (n['plan_alpha_deg'], n['plan_r'], n['plan_s_in'], n['plan_s_out'],
                      n['w_route'], n['w_off']))
    else:
        out.append('no plan turn (lateral offset %.3f mm)' % n['w_off'])
    if abs(n['drop']) > 1e-9:
        out.append('level change %+.3f mm taken on %s (EXO-158; it needs %.3f mm of straight '
                   'run at r %.1f)' % (n['drop'], n['level_taken_by'], n['level_need'],
                                       max(BEND_R, n['thickness'] / 2.0 + WALL_R_MIN)))
        for o, L, e in n['level_tried']:
            out.append('  %-7s leg: %s' % (o, 'route %.3f mm long' % L if L else e))
    if n['lat_advance']:
        out.append('lateral S %+.2f mm at %.2f deg, r %.1f, riser %.2f mm, l %.2f -> %.2f'
                   % (n['lat_drop'], n['lat_theta_deg'], n['lat_r'], n['lat_mid'],
                      n['lat_l'][0], n['lat_l'][1]))
    if n['side_theta_deg']:
        out.append('side S %+.2f mm at %.2f deg, r %.1f, riser %.2f mm, s %.2f -> %.2f'
                   % (n['side_drop'], n['side_theta_deg'], n['side_r'], n['side_mid'],
                      n['side_s'][0], n['side_s'][1]))
    elif abs(n['drop']) < 1e-9:
        out.append('no side S: the landing is level with the pad plane')
    out.append('landing: the %s primitive - %s' % (n['landing'], n['tongue_why']))
    for ln, o, L, e in n.get('landing_tried', []):
        out.append('  %-6s landing, %-7s leg: %s'
                   % (ln, o, 'route %.3f mm long' % L if L else e))
    out.append('tongue %+.3f deg off the pad axis, %.2f mm wide, reaching %.2f mm from the '
               'plate axis (the ribbon lands %.2f mm out), plate blends r %s'
               % (n['tongue_deg'], 2.0 * n['tongue_half_w'], n['y_end'], n['r_land'],
                  '/'.join('%.1f' % r for r in n['blend_r'])))
    out.append('landing y %.2f (tongue to %.2f), cutout web %.3f mm along the tongue (the '
               'true planar gap is %.3f mm), buried %.1f mm'
               % (n['y_land'], n['y_end'], n['cut_web'], n['cut_gap'], n['bury']))
    out.append('landing plate disk r %.4f (EXO-186: grown from r %.1f until the opening has '
               '%.1f mm of plate all round it wherever the snapped spin puts it; %s)'
               % (n['land_r'], g.STATOR_PAD_R, LAND_WEB,
                  'it already had it' if len(n['land_r_walk']) == 1 else
                  ' -> '.join('r %.3f gives %.3f' % w for w in n['land_r_walk'])))
    out.append('actuator (EXO-187/EXO-193): the opening is the XL330 grown by %.1f mm - its '
               'own footprint - cut through the whole exclusion volume; it takes %.0f mm3 '
               'off the plate (%s); nearest BODY is the %s, %.3f mm from the XL330 (need '
               '%.1f), and the EXO-183 collar - a blend tangent to the plate - stands '
               '%.3f mm off it; cable exit along +Y below the plate: %s'
               % (g.ACT_OPEN_MARGIN, n.get('act_cut_mm3') or 0.0,
                  'all inside the plate outline, thinnest plate round it %.3f mm at module-B '
                  '(x %.2f, y %.2f)%s' % (n['act_web_min'], n['act_web_at'][0],
                                          n['act_web_at'][1],
                                          '' if n['act_web_min'] >= LAND_WEB - 1e-9
                                          else ' - under LAND_WEB %.1f, EXO-186' % LAND_WEB)
                  if n.get('act_opening_in_plate')
                  else 'BREAKS OUT of the plate outline',
                  n['act_gap_part'], n['act_gap'], g.MIN_CLEARANCE,
                  -1.0 if n['act_collar_gap'] is None else n['act_collar_gap'],
                  'nothing there' if n['cable_exit'] is None
                  else '%.3f mm to the %s' % (n['cable_exit'], n['cable_exit_part'])))
    rings = n['rings']
    out.append('smallest flat ring: rotor %.3f mm, stator %.3f mm (need %.1f)'
               % (min(h['ring'] for h in rings if h['pad'] == 'rotor'),
                  min(h['ring'] for h in rings if h['pad'] == 'stator'),
                  g.HOLE_FLAT_RING))
    if n['clearance_a'] is not None:
        out.append('nearest approach to axis A below z %.1f: %.2f mm (r %.1f + %.1f needed)'
                   % (CLEAR_Z, n['clearance_a'], CLEAR_R, g.MIN_CLEARANCE))
    return out


# ---------------- EXO-578: the arm spec, built from a URDF and a corpus entry ----------------
def spec_from_urdf(urdf, arm_joints, tip_link=None, key=None, prefix='A', base_link=None,
                   width=None, pad_r=None, mount_link=None, mount_pattern=None,
                   mount_why=None):
    """The arm spec every planner entry point takes, from a URDF and the ordered revolute arm
    joints alone (EXO-578: no spec is written by hand per robot). One `derived` module per
    arm joint, labels `prefix` + 1.. (zero-padded past 9), all axis signs and spins solved;
    one link per consecutive pair, `RIBBON_W_DERIVED` wide on the module's r ROTOR_PAD_R pad
    (EXO-456's derived width); every joint with URDF limits is `limited`; origin at the first
    arm joint, no display offset; an end link on the last rotor when `tip_link` is given,
    whose mount face holds `mount_link`'s frame (the robot's tool flange; `tip_link` when
    None) and carries `mount_pattern` (the flange's bolt pattern, data only)."""
    joints, _bc = g.parse_urdf(urdf)
    for n in arm_joints:
        if n not in joints:
            raise ValueError('%s is not a joint of %s' % (n, urdf))
    w = 3 if len(arm_joints) >= 10 else 1
    labels = ['%s%0*d' % (prefix, w, k + 1) for k in range(len(arm_joints))]
    width = RIBBON_W_DERIVED if width is None else width
    pad_r = g.ROTOR_PAD_R if pad_r is None else pad_r
    links = [{'a': labels[k], 'b': labels[k + 1],
              'name': 'link_%s%s' % (labels[k], labels[k + 1][len(prefix):]),
              'width': width, 'pad_r': pad_r,
              'width_why': 'DERIVED (EXO-456) - 2 x the module rotor pad r %.1f' % pad_r}
             for k in range(len(labels) - 1)]
    return {'key': key, 'name': 'generated_%s' % (key or 'arm'), 'urdf': urdf,
            'origin_at': arm_joints[0], 'offset': (0.0, 0.0, 0.0), 'fixed': [],
            'derived': [{'label': lab, 'name': n} for lab, n in zip(labels, arm_joints)],
            'links': links,
            'limited': tuple(lab for lab, n in zip(labels, arm_joints)
                             if joints[n]['lower'] is not None
                             and joints[n]['upper'] is not None),
            'report': None, 'solved': None, 'tip_link': tip_link, 'base_link': base_link,
            'mount_link': mount_link or tip_link,
            'mount_link_why': mount_why or ('the tip link\'s own frame' if tip_link else None),
            'end_mount_pattern': mount_pattern}


def spec_from_entry(entry, corpus_path, prefix='A'):
    """`spec_from_urdf` for an `arms/corpus.json` entry (its URDF path is relative to the
    repository the corpus sits in)."""
    root = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(corpus_path)), '..'))
    # EXO-578 (owner decision, 2026-12-01): the end mount holds the robot's TOOL FLANGE, where
    # the gripper bolts on - the corpus `flange_link` (EXO-527, 771e2ca) - and the tip link's
    # own frame only where the corpus says the tip IS the flange (flange_link null)
    fl = entry.get('flange_link')
    spec = spec_from_urdf(os.path.join(root, entry['urdf']), list(entry['arm_joints']),
                          tip_link=entry.get('tip_link'), key=entry['key'], prefix=prefix,
                          base_link=entry.get('base_link'), mount_link=fl or entry.get('tip_link'),
                          mount_pattern=entry.get('flange_pattern'),
                          mount_why=('the tool flange %s (corpus flange_link: %s)'
                                     % (fl, entry.get('flange_basis') or '')) if fl else
                          'the tip link %s, which the corpus names as the flange'
                          % entry.get('tip_link'))
    # EXO-672 (EXO-822, EXO-842): the flange as the maker draws it, when the corpus has it: the
    # locating pin's direction in the flange frame, the bolt circle, the bolt count, the thread.
    # EXO-916 1 (Codex EXO-913): nothing is invented - a field the corpus leaves out is not
    # filled with 50 mm or M6; the face is then not drilled and the spec says which is missing
    need = ('flange_pin_direction', 'flange_bolt_circle_mm', 'flange_bolt_count', 'flange_thread')
    have = [k for k in need if entry.get(k)]
    if len(have) == len(need):
        th = str(entry['flange_thread']).upper()
        if not (th.startswith('M') and th[1:].isdigit() and int(th[1:]) in INSERT_BORE_R):
            spec['end_mount_flange_why'] = ('the corpus thread %r has no heat-set insert bore '
                                            'here (INSERT_BORE_R): not drilled'
                                            % entry['flange_thread'])
        else:
            spec['end_mount_flange'] = {
                'pin_direction': [float(v) for v in entry['flange_pin_direction']],
                'bolt_circle_mm': float(entry['flange_bolt_circle_mm']),
                'bolt_count': int(entry['flange_bolt_count']),
                'thread': th,
                'source': 'corpus flange_pin_direction, flange_bolt_circle_mm, '
                          'flange_bolt_count, flange_thread'}
    elif have:
        spec['end_mount_flange_why'] = ('the corpus gives %s but not %s: the pattern is not '
                                        'drilled (nothing is assumed)'
                                        % (', '.join(have),
                                           ', '.join(k for k in need if k not in have)))
    # EXO-916 4 (EXO-917): the arm side of the real tool interface, where the corpus has it
    ti = entry.get('tool_interface')
    if isinstance(ti, dict) and isinstance(ti.get('frame'), dict):
        spec['tool_interface'] = ti
    spec['end_h_min'] = end_h_min(spec)
    return spec


def corpus_entry(key, corpus_path):
    with open(corpus_path) as fh:
        for a in json.load(fh)['arms']:
            if a['key'] == key:
                return a
    raise KeyError('%s is not in %s' % (key, corpus_path))


# ---------------- EXO-578 / EXO-608: the END LINK ----------------
# Every arm ends in a generated end link on the LAST joint's rotor: the same rotor pad as
# every link (ROTOR_PAD_T thick, bolted by the four rotor M3s), carrying that joint's link
# stop sized from its URDF limits (the joint's stop and encoder zero reference like every
# other; an INDEX MARK where the joint has no stop), and a MOUNT BLOCK on top of the pad whose
# top face holds the robot's tool flange frame (spec `mount_link`). EXO-608: over each rotor
# screw a CHANNEL of half width END_SLOT_HALF runs from just behind the screw out through the
# rim (the head, a straight driver and the flat seating ring stay clear: ring = END_SLOT_HALF -
# HOLE_R >= HOLE_FLAT_RING by construction); the channels are radial unless the flange's bolt
# pattern needs them turned. Where the corpus gives the flange's pattern (ISO 9409-1) the
# block and the pad grow to carry it as real holes plus the dowel pin hole that clocks the tool.
END_MOUNT_T = 8.0           # mm; the least height of the mount block over the pad top
END_SLOT_CLEAR = 0.4        # mm; radial clearance round a rotor screw head in its channel
END_RING_MARGIN = 0.1       # mm over HOLE_FLAT_RING every seating ring is built to
END_MOUNT_R = g.ROTOR_PAD_R
END_SLOT_HALF = max(g.ROTOR_CBORE_R + END_SLOT_CLEAR,
                    g.HOLE_R + g.HOLE_FLAT_RING) + END_RING_MARGIN    # 3.7: ring 2.1
END_HUB = g.ROTOR_HOLE_RADIUS - END_SLOT_HALF                          # 7.3
END_H_MIN = g.ROTOR_PAD_T + END_MOUNT_T                                # 16: face over the rotor face
TOOL_BOX = (60.0, 80.0, 100.0)   # EXO-608: the default tool on the mount (mm: along the flange's
                                 # reference axis, across it, out along the tool axis), a stand-in
                                 # for the gripper; spec 'tool_box' overrides, None for no tool
END_CHANNEL_TURNS = tuple([0.0] + [sg * 2.5 * k for k in range(1, 49) for sg in (1.0, -1.0)])
                            # deg tried per channel, smallest turn first (to +-120; EXO-672: the
                            # corpus pin of a 4-hole flange sits over a rotor screw on Panda and
                            # UR5e, and that screw's channel needs about 100 deg)
# ISO 9409-1 flange sizes (pitch circle d1 -> holes, thread, dowel pin diameter d3), the rows
# this corpus needs; thread holes sit 180/n deg off the pin, which is on the pitch circle at
# the flange frame's +x (a stated default, to be checked against the standard's figure); each
# thread is a heat-set insert bore of INSERT_BORE_R
ISO9409 = {31.5: (4, 5, 5.0), 40.0: (4, 6, 6.0), 50.0: (4, 6, 6.0), 63.0: (4, 6, 6.0),
           80.0: (6, 8, 8.0), 100.0: (6, 8, 8.0), 125.0: (6, 10, 10.0)}
# EXO-916 4: thread -> (bore, hole depth, least wall), mm, of a standard heat-set insert
# (CNC Kitchen's insert sheet, standard lengths 3.0, 5.7, 8.1, 9.5, 12.7 mm; the M6 bore 8.1 and
# its 13.7 x 3.3 the checker's and Codex EXO-912's; the walls scaled from M6's 3.3 / 8.1).
# Provisional until a printed test piece; a thread not here is not drilled, and said. A wall is
# never under HOLE_FLAT_RING (the project's 2.0 mm seating ring: Z1's M3 at 1.67 failed rule 5).
INSERTS = {2: (3.2, 4.0, 1.3), 3: (4.0, 6.7, 1.6), 4: (5.6, 9.1, 2.3), 5: (6.4, 10.5, 2.6),
           6: (8.1, 13.7, 3.3)}
INSERT_BORE_R = dict((d_, v_[0] / 2.0) for d_, v_ in INSERTS.items())


def flange_pattern(text):
    """An ISO 9409-1 designation ('...9409-1-50-4-M6...' or '...9409-1-A50...') as a
    pattern: {pcd, n, thread, hole_r, pin_r, text}; None for no text or a text that names no
    ISO 9409-1 size (the face is then blank and says why)."""
    import re
    if not text:
        return None
    m = re.search(r'9409-1-A?(\d+(?:\.\d+)?)(?:-(\d+)-M(\d+))?', text)
    if not m:
        return None
    d1 = float(m.group(1))
    row = ISO9409.get(d1)
    # EXO-916 1: a size whose pin the table does not hold, or a thread without a known insert
    # bore, is not drilled (no 6 mm pin or 0.7 x thread bore invented)
    if row is None:
        return None
    n = int(m.group(2)) if m.group(2) else row[0]
    th = int(m.group(3)) if m.group(3) else row[1]
    if th not in INSERT_BORE_R:
        return None
    return {'pcd': d1, 'n': n, 'thread': 'M%d' % th, 'hole_r': INSERT_BORE_R[th],
            'pin_r': row[2] / 2.0, 'text': text}


FLANGE_PIN_D = 6.0      # EXO-672: the locating pin hole, 6 mm (H7 on the robot's flange)


def flange_from_corpus(fl):
    """EXO-672: the corpus flange fields as a pattern (`flange_pattern`'s shape)."""
    th = int(str(fl['thread']).upper().lstrip('M'))
    return {'pcd': fl['bolt_circle_mm'], 'n': fl['bolt_count'], 'thread': 'M%d' % th,
            'hole_r': INSERT_BORE_R[th], 'pin_r': FLANGE_PIN_D / 2.0,
            'text': '%s: %.0f mm circle, %d x M%d, 6 mm pin' % (fl['source'], fl['bolt_circle_mm'],
                                                               fl['bolt_count'], th)}


def flange_hole_angles(n, pin_deg):
    """EXO-672 (EXO-842): where the n bolt holes sit, from the pin (deg). An even count is the
    ISO 9409-1 layout, the pin halfway between two holes: pin + 180/n + 360 k/n (four holes at
    +-45 and +-135 deg). An odd count takes n of n + 1 equal places, the pin the last: pin +
    360 k/(n + 1), k = 1..n (seven holes every 45 deg, the pin in the eighth)."""
    if n % 2 == 0:
        return [pin_deg + 180.0 / n + 360.0 * k / n for k in range(n)]
    return [pin_deg + 360.0 * k / (n + 1) for k in range(1, n + 1)]


def _corpus_mount_layout(pat, pin_deg, centre):
    """The mount block for a corpus flange (EXO-672): pin and holes FIXED by the robot (rule 2),
    about the flange origin `centre` (x, y in module a); the channels to the rotor screws turn
    (END_CHANNEL_TURNS, up to 120 deg) clear of every hole with HOLE_FLAT_RING round it, or the
    layout raises ValueError. (R, ring, pieces, channels, holes, pin)."""
    rp = pat['pcd'] / 2.0
    off = math.hypot(centre[0], centre[1])
    R = max(END_MOUNT_R, off + rp + max(pat['hole_r'], pat['pin_r']) + g.HOLE_FLAT_RING
            + END_RING_MARGIN)
    holes = [(centre[0] + rp * math.cos(math.radians(a)), centre[1] + rp * math.sin(math.radians(a)),
              pat['hole_r']) for a in flange_hole_angles(pat['n'], pin_deg)]
    pin = (centre[0] + rp * math.cos(math.radians(pin_deg)),
           centre[1] + rp * math.sin(math.radians(pin_deg)), pat['pin_r'])
    try:
        ring, pieces, chans = end_mount_outline(features=holes + [pin], R=R)
    except ValueError as e:
        raise ValueError('the flange pattern (%s, pin at %.1f deg) leaves no channel to the rotor '
                         'screws: %s' % (pat['text'], pin_deg, e))
    return R, ring, pieces, chans, holes, (pin, 0.0)


def _seg_dist(p, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    L2 = vx * vx + vy * vy
    f = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / L2))
    return math.hypot(p[0] - a[0] - f * vx, p[1] - a[1] - f * vy)


def _ring_dist(p, ring):
    """Distance from p to a closed polyline."""
    return min(_seg_dist(p, ring[i], ring[(i + 1) % len(ring)]) for i in range(len(ring)))


def _channel(screw_deg, turn_deg, a=None, R=None):
    """One channel over the rotor screw at `screw_deg`: (centre, u, v, corners) - it runs
    along u from `a` behind the screw centre out through the rim, half width `a`."""
    a = END_SLOT_HALF if a is None else a
    R = END_MOUNT_R if R is None else R
    c = (g.ROTOR_HOLE_RADIUS * math.cos(math.radians(screw_deg)),
         g.ROTOR_HOLE_RADIUS * math.sin(math.radians(screw_deg)))
    ps = math.radians(screw_deg + turn_deg)
    u = (math.cos(ps), math.sin(ps))
    v = (-u[1], u[0])

    def rim(side):
        q = (c[0] + v[0] * a * side, c[1] + v[1] * a * side)
        b = q[0] * u[0] + q[1] * u[1]
        cc = q[0] * q[0] + q[1] * q[1] - R * R
        tt = -b + math.sqrt(max(0.0, b * b - cc))
        return (q[0] + u[0] * tt, q[1] + u[1] * tt)
    inner = [(c[0] - v[0] * a - u[0] * a, c[1] - v[1] * a - u[1] * a),
             (c[0] + v[0] * a - u[0] * a, c[1] + v[1] * a - u[1] * a)]
    return {'screw_deg': screw_deg, 'turn_deg': turn_deg, 'c': c, 'u': u, 'v': v,
            'rim_right': rim(-1.0), 'rim_left': rim(1.0), 'inner': inner}


def _in_channel(p, ch, a=None):
    a = END_SLOT_HALF if a is None else a
    d = (p[0] - ch['c'][0], p[1] - ch['c'][1])
    return (abs(d[0] * ch['v'][0] + d[1] * ch['v'][1]) < a
            and d[0] * ch['u'][0] + d[1] * ch['u'][1] > -a)


def _channel_clear(p, r, ch, a=None):
    """How far a disk (p, r) stays outside a channel (negative: inside)."""
    a = END_SLOT_HALF if a is None else a
    d = (p[0] - ch['c'][0], p[1] - ch['c'][1])
    w = abs(d[0] * ch['v'][0] + d[1] * ch['v'][1])
    s = d[0] * ch['u'][0] + d[1] * ch['u'][1]
    if s >= -a:
        return w - a - r
    return math.hypot(max(0.0, w - a), -a - s) - r


def end_mount_outline(step_deg=5.0, features=(), R=None):
    """The mount block in the module frame: (ring [(x, y)] counter-clockwise, convex pieces,
    channels). `features` [(x, y, r)] are the flange's holes (and pin) the channels must keep
    HOLE_FLAT_RING + END_RING_MARGIN away from; each channel takes the first of
    END_CHANNEL_TURNS that does and crosses no other channel. Raises ValueError when none."""
    R = END_MOUNT_R if R is None else R
    need = g.HOLE_FLAT_RING + END_RING_MARGIN
    order0 = sorted(g.ROTOR_HOLE_ANGLES)
    why = None
    # EXO-672: the screws take their channels in turn; each of the cyclic orders is tried (the
    # first is the original), so a screw that needs a long turn can go before its neighbours
    # take the room (UR5e's corpus pin at -90 deg failed with the screw at 270 deg last)
    for st in range(len(order0)):
        chans = []
        for sdeg in order0[st:] + order0[:st]:
            took = None
            for tdeg in END_CHANNEL_TURNS:
                ch = _channel(sdeg, tdeg, R=R)
                if any(_channel_clear((x, y), r, ch) < need for x, y, r in features):
                    continue
                if any(_channels_cross(ch, o) for o in chans):
                    continue
                took = ch
                break
            if took is None:
                why = ('the flange pattern leaves the rotor screw at %.0f deg no channel to the '
                       'rim (turns %s tried)' % (sdeg, list(END_CHANNEL_TURNS)))
                chans = None
                break
            chans.append(took)
        if chans is not None:
            break
    if chans is None:
        raise ValueError(why)
    chans.sort(key=lambda ch: math.atan2(ch['rim_right'][1], ch['rim_right'][0]) % (2 * math.pi))
    ring = []
    for k, ch in enumerate(chans):
        nxt = chans[(k + 1) % len(chans)]
        ring += [ch['inner'][0], ch['inner'][1], ch['rim_left']]
        a0 = math.atan2(ch['rim_left'][1], ch['rim_left'][0])
        a1 = math.atan2(nxt['rim_right'][1], nxt['rim_right'][0])
        while a1 <= a0:
            a1 += 2.0 * math.pi
        n = max(1, int(math.ceil(math.degrees(a1 - a0) / step_deg)))
        ring += [(R * math.cos(a0 + (a1 - a0) * i / n), R * math.sin(a0 + (a1 - a0) * i / n))
                 for i in range(1, n)]
        ring.append(nxt['rim_right'])
    return ring, convex_pieces(ring), chans


def _channels_cross(a, b):
    """Do two channels (rectangles to past the rim) overlap?"""
    far = 3.0 * END_MOUNT_R

    def corners(ch):
        c, u, v, h = ch['c'], ch['u'], ch['v'], END_SLOT_HALF
        return [(c[0] + u[0] * s + v[0] * w, c[1] + u[1] * s + v[1] * w)
                for s, w in ((-h, -h), (far, -h), (far, h), (-h, h))]
    pa, pb = corners(a), corners(b)
    for poly, other in ((pa, pb), (pb, pa)):
        for i in range(4):
            e = (poly[(i + 1) % 4][0] - poly[i][0], poly[(i + 1) % 4][1] - poly[i][1])
            nrm = (-e[1], e[0])
            d0 = [nrm[0] * (p[0] - poly[i][0]) + nrm[1] * (p[1] - poly[i][1]) for p in poly]
            d1 = [nrm[0] * (p[0] - poly[i][0]) + nrm[1] * (p[1] - poly[i][1]) for p in other]
            if (max(d0) <= 0 and min(d1) >= 0) or (min(d0) >= 0 and max(d1) <= 0):
                return False
    return True


def convex_pieces(ring):
    """A simple counter-clockwise polygon as convex pieces: ear-clipped triangles merged
    greedily while the union stays convex (Hertel-Mehlhorn)."""
    pts = [tuple(p) for p in ring]
    idx = list(range(len(pts)))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def inside_tri(p, a, b, c):
        return (cross(a, b, p) > 1e-12 and cross(b, c, p) > 1e-12 and cross(c, a, p) > 1e-12)
    tris = []
    guard = 0
    while len(idx) > 3 and guard < 100000:
        guard += 1
        n = len(idx)
        for k in range(n):
            i0, i1, i2 = idx[(k - 1) % n], idx[k], idx[(k + 1) % n]
            a, b, c = pts[i0], pts[i1], pts[i2]
            if cross(a, b, c) <= 1e-12:
                continue
            if any(inside_tri(pts[j], a, b, c) for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append([i0, i1, i2])
            idx.pop(k)
            break
        else:
            break
    if len(idx) == 3:
        tris.append(idx[:])
    polys = [list(tr) for tr in tris]

    def convex(poly):
        m = len(poly)
        return all(cross(pts[poly[k]], pts[poly[(k + 1) % m]], pts[poly[(k + 2) % m]]) >= -1e-12
                   for k in range(m))
    merged = True
    while merged:
        merged = False
        for i in range(len(polys)):
            for j in range(i + 1, len(polys)):
                A, B = polys[i], polys[j]
                shared = [(A[k], A[(k + 1) % len(A)]) for k in range(len(A))
                          if (A[(k + 1) % len(A)], A[k]) in
                          [(B[m], B[(m + 1) % len(B)]) for m in range(len(B))]]
                if not shared:
                    continue
                e0, e1 = shared[0]
                ka = A.index(e0)
                kb = B.index(e0)
                # A runs ... e0 e1 ...; B runs ... e1 e0 ...: B from e0 forward ends at e1, and
                # its vertices between them go into A between e0 and e1
                rot_b = B[kb:] + B[:kb]                 # e0, ..., e1
                union = A[:ka + 1] + rot_b[1:-1] + A[ka + 1:]
                if convex(union):
                    polys[i] = union
                    polys.pop(j)
                    merged = True
                    break
            if merged:
                break
    return [[pts[k] for k in poly] for poly in polys]


def link_world_frame(link, joints, by_child):
    """World (R, t m) of a URDF link at q = 0: its parent joints' origins composed from the root
    (fixed and moving joints alike; the joint angles are 0)."""
    chain, lk = [], link
    while lk in by_child:
        j = joints[by_child[lk]]
        chain.append(j)
        lk = j['parent']
    chain.reverse()
    R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    t = [0.0, 0.0, 0.0]
    for j in chain:
        t = [t[i] + sum(R[i][k] * j['xyz'][k] for k in range(3)) for i in range(3)]
        R = g.matmul(R, g._rpy_to_R(*j['rpy']))
    return R, t


def end_slide_max(spec, joints, by_child, signs):
    """{last label: the most positive slide its module may take} for an arm with an end link
    (None otherwise): the tip frame's origin must lie END_H_MIN or more above the rotor face
    along the module's own +Z. The slide solvers start the module there."""
    tip = spec.get('mount_link') or spec.get('tip_link')
    if not tip:
        return None
    last = spec_joints(spec)[-1]
    t_j, ax = g.joint_world_pose(last['name'], joints, by_child)
    _R, t_tip = face_frame(spec, joints, by_child)      # EXO-916 4: the tool interface's face
    z = [signs.get(last['label'], 1) * v for v in ax]
    along = g.dot([(t_tip[i] - t_j[i]) * 1000.0 for i in range(3)], z)
    return {last['label']: along - spec.get('end_h_min', END_H_MIN)}


def _point_in_poly(p, poly):
    x, y = p
    inside = False
    for i in range(len(poly)):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
        if (y0 > y) != (y1 > y) and x0 + (y - y0) * (x1 - x0) / (y1 - y0) > x:
            inside = not inside
    return inside


def _flange_reference_deg(RA, R_tip):
    """The angle, in the module frame's xy plane, of the flange frame's reference axis: the
    flange axis after the one along the module's +Z (z -> x, x -> y, y -> z), which is the
    0 deg of an ISO 9409-1 pattern."""
    zA = [RA[i][2] for i in range(3)]
    cols = [[R_tip[i][k] for i in range(3)] for k in range(3)]
    k_tool = max(range(3), key=lambda k: abs(g.dot(cols[k], zA)))
    ref = cols[(k_tool + 1) % 3]
    x = g.dot(ref, [RA[i][0] for i in range(3)])
    y = g.dot(ref, [RA[i][1] for i in range(3)])
    return math.degrees(math.atan2(y, x))


def _mount_layout(pat, phi):
    """The mount block for a flange pattern at clocking `phi` (deg, module frame): the pin at
    its ISO place (the flange's reference axis) when the channels allow, else the first of
    the half-way places between threads that they do. Returns (R, ring, pieces, channels,
    holes, pin, pin_iso) or raises ValueError."""
    R = max(END_MOUNT_R, pat['pcd'] / 2.0 + max(pat['hole_r'], pat['pin_r'])
            + g.HOLE_FLAT_RING + END_RING_MARGIN)
    rp = pat['pcd'] / 2.0
    holes = [(rp * math.cos(math.radians(phi + 180.0 / pat['n'] + 360.0 * k / pat['n'])),
              rp * math.sin(math.radians(phi + 180.0 / pat['n'] + 360.0 * k / pat['n'])),
              pat['hole_r']) for k in range(pat['n'])]
    step = 360.0 / pat['n']
    offs = [0.0] + [sg * (step / 4.0 + step / 2.0 * m) for m in range(pat['n']) for sg in (1, -1)]
    why = None
    for off in offs:
        pin = (rp * math.cos(math.radians(phi + off)), rp * math.sin(math.radians(phi + off)),
               pat['pin_r'])
        try:
            ring, pieces, chans = end_mount_outline(features=holes + [pin], R=R)
            return R, ring, pieces, chans, holes, (pin, off), off == 0.0
        except ValueError as e:
            why = str(e)
    raise ValueError('the %s pattern leaves no channel to the rotor screws at this clocking '
                     '(%.1f deg): %s' % (pat['text'], phi, why))


# ---------------- EXO-916 4: the end link as the robot's real tool interface ----------------
# The owner (EXO-916, coordinator 2026-12-01): the corpus `flange_link` stays the frame rule 4
# is measured at; the end link's mount is generated at the tool interface's FACE frame (the
# corpus `tool_interface` of EXO-917: link, outward normal, x axis, origin), from its fields
# only: every hole drilled along the normal as a heat-set insert bore for its thread, deeper
# than the insert, with the insert's wall; the pin hole; a recess at its diameter and depth or
# a boss at the face origin; a face at least `face_diameter_mm` across. A part the corpus gives
# as null or at low confidence, a hole whose thread has no insert here, a radial hole: nothing
# is built for it and the plan says so (`tool_notes`). Without a tool_interface the flange
# fields of EXO-822 drill the pattern as before (at the mount link). A face whose holes leave
# a rotor screw no channel (KUKA's seven M6 and the pin take every 45 deg place; a servo horn's
# M2 circle inside the rotor screws) is a TWO-PIECE mount, Codex EXO-914's cup kept printable:
# the end link's pad, screwed to the rotor first, then a printed cup carrying the interface,
# clocked by a dowel and held by its own four M3s into heat-set inserts in the pad, its
# underside pocketed over the rotor screw heads. A machined metal cup would add tapped threads
# (no inserts: a cup about 6 mm shorter), a true H7 register and pin bore, and stiffness; it
# costs a machined part per arm.
TI_BUILD = ('high', 'medium')   # a corpus interface part is built at these confidences only
INSERT_FLOOR_MM = 1.0        # material left under an insert bore
CUP_INSERT_D = 3             # the cup's own screws: M3 into heat-set inserts in the pad
CUP_GROW_MM, CUP_GROW_STEPS = 2.0, 8   # EXO-966: the cup grown for its screws, at most 16 mm
CUP_SCREW_RADII = (11.0, 9.0, 8.0, 13.0, 15.0, 17.0, 19.0, 21.0, 23.0, 25.0, 27.0, 29.0, 31.0,
                   33.0, 35.0)        # tried in turn, four at
CUP_SCREW_STEP_DEG = 7.5     # 90 deg spacing turned in these steps (45 deg first)
CUP_FLOOR_MM = 1.5           # the cup's material under its deepest bore and its screw seats
CUP_HEAD_CLEAR = 1.0         # a cup screw head stays this far under the face
CUP_ENGAGE_MIN_MM = 4.0      # EXO-966: a cup screw runs at least this far into its pad insert
                             # (an ISO 4032 M3 nut is 2.4 mm; the insert 5.7 long)
HEAD_POCKET_CLEAR = 0.4      # the cup's pockets over the rotor heads (top z 9), radial and up
DOWEL_D, DOWEL_DEPTH = 3.0, 4.0   # the dowel that clocks the cup (Codex: 3 mm)
M3_HEAD_H = 3.0
M3_LENGTHS = (6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 25.0, 30.0)


def _thread_d(text):
    t = str(text or '').upper()
    return int(t[1:]) if t.startswith('M') and t[1:].isdigit() else None


def interface_spec(spec):
    """The tool interface the end link reproduces, in its FACE frame (mm; z out of the face):
    {'kind', 'holes': [(x, y, thread d)], 'pin': (x, y, d, depth) or None, 'register': {kind
    recess or boss, shape, d, depth, fit} or None, 'face_d', 'frame' (the corpus face frame, or
    None: the mount link's, the pin on +x), 'notes' (what is not built and why), 'source'}, or
    None when nothing can be built from the corpus. Nothing is invented."""
    ti = spec.get('tool_interface')
    if ti:
        conf = ti.get('confidence') or {}
        notes = []
        fr = ti.get('frame') or {}
        if conf.get('frame') not in TI_BUILD or not fr.get('link') or not fr.get('normal') \
                or not fr.get('x_axis'):
            return None
        holes = []
        if ti.get('holes') and conf.get('holes') in TI_BUILD:
            for h in ti['holes']:
                th = _thread_d(h.get('thread'))
                if h.get('axis', 'normal') != 'normal':
                    notes.append('a %s hole at (%.2f, %.2f): not built (only holes along the '
                                 'normal are)' % (h.get('axis'), h['x'], h['y']))
                elif th is None and h.get('kind') == 'pin_hole' and h.get('diameter_mm'):
                    # a plain locating hole (PiPER's three 4 mm, a key hole): drilled as is
                    holes.append((float(h['x']), float(h['y']), None,
                                  float(h['diameter_mm']), h.get('depth_mm')))
                elif th is None or th not in INSERTS:
                    notes.append('a hole at (%.2f, %.2f), thread %s: not built (no insert '
                                 'for it here)' % (h['x'], h['y'], h.get('thread')))
                else:
                    holes.append((float(h['x']), float(h['y']), th, None, None))
        elif ti.get('holes'):
            notes.append('holes: confidence %s, none built' % conf.get('holes'))
        pin = None
        p = ti.get('pin')
        if p and p.get('kind') == 'hole' and conf.get('pin') in TI_BUILD:
            pin = (float(p['x']), float(p['y']), float(p['diameter_mm']), p.get('depth_mm'))
        elif p and p.get('kind') not in (None, 'none'):
            notes.append('pin (%s, confidence %s): not built' % (p.get('kind'),
                                                                 conf.get('pin')))
        reg = None
        r = ti.get('register')
        if r and r.get('kind') in ('recess', 'boss') and conf.get('register') in TI_BUILD \
                and r.get('diameter_mm'):
            reg = {'kind': r['kind'], 'shape': r.get('shape') or 'round',
                   'd': float(r['diameter_mm']), 'depth': r.get('depth_mm'), 'fit': r.get('fit')}
        elif r and r.get('kind') not in (None, 'none'):
            notes.append('register (%s, confidence %s): not built' % (r.get('kind'),
                                                                      conf.get('register')))
        face_d = ti.get('face_diameter_mm') if conf.get('face') in TI_BUILD else None
        return {'kind': ti.get('kind'), 'holes': holes, 'pin': pin, 'register': reg,
                'face_d': face_d, 'frame': fr, 'notes': notes,
                'source': 'corpus tool_interface (EXO-917, %s)' % ti.get('kind')}
    fl = spec.get('end_mount_flange')
    if fl:
        th = _thread_d(fl['thread'])
        if th not in INSERTS:
            return None
        rp = fl['bolt_circle_mm'] / 2.0
        holes = [(rp * math.cos(math.radians(a)), rp * math.sin(math.radians(a)), th, None,
                  None) for a in flange_hole_angles(fl['bolt_count'], 0.0)]
        return {'kind': 'iso9409_flange', 'holes': holes,
                'pin': (rp, 0.0, FLANGE_PIN_D, None), 'register': None, 'face_d': None,
                'frame': None, 'notes': ['no corpus tool_interface: no register, no face size'],
                'source': fl['source']}
    return None


def face_frame(spec, joints, by_child):
    """(R, t m) in the world at q = 0 of the plane the end link's face holds: the corpus tool
    interface's face frame (R's columns its x, y and outward normal), else the mount link's
    frame."""
    iface = interface_spec(spec)
    if iface is not None and iface['frame'] is not None:
        fr = iface['frame']
        RL, tL = link_world_frame(fr['link'], joints, by_child)
        x = [float(v) for v in fr['x_axis']]
        z = [float(v) for v in fr['normal']]
        y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
        o = [float(v) / 1000.0 for v in fr.get('origin_mm') or (0.0, 0.0, 0.0)]
        R = [[sum(RL[i][k] * c[k] for k in range(3)) for c in (x, y, z)] for i in range(3)]
        t = [tL[i] + sum(RL[i][k] * o[k] for k in range(3)) for i in range(3)]
        return R, t
    return link_world_frame(spec.get('mount_link') or spec.get('tip_link'), joints, by_child)


def interface_in_a(spec, iface, RA, R_face, loc):
    """The interface's features in module a's frame (loc: the face origin there): (holes [(x, y,
    bore r, thread d, wall, depth)], pin (x, y, r, depth) or None, register {kind, shape, x, y,
    r, depth, fit} or None, the face x axis angle). The face normal must lie along module a's
    axis (ValueError otherwise)."""
    def to_a(v_world):
        return [g.dot(v_world, [RA[i][c] for i in range(3)]) for c in range(3)]
    if iface['frame'] is None:
        # the flange fields: x on the corpus pin direction in the mount link (EXO-672's rule)
        fl = spec['end_mount_flange']
        xa = to_a([sum(R_face[i][k] * fl['pin_direction'][k] for k in range(3))
                   for i in range(3)])
        if abs(xa[2]) > 1e-6:
            raise ValueError('the corpus pin direction is %.3f out of the mount face' % xa[2])
        ya = [-xa[1], xa[0], 0.0]
    else:
        xa = to_a([R_face[i][0] for i in range(3)])
        ya = to_a([R_face[i][1] for i in range(3)])
        za = to_a([R_face[i][2] for i in range(3)])
        if abs(za[2]) < 1.0 - 1e-6:
            raise ValueError('the tool interface\'s face normal is %.1f deg off the last axis'
                             % math.degrees(math.acos(max(-1.0, min(1.0, abs(za[2]))))))
    cx, cy = loc[0], loc[1]

    def place(px, py):
        return cx + px * xa[0] + py * ya[0], cy + px * xa[1] + py * ya[1]
    holes = []
    for px, py, th, plain_d, plain_depth in iface['holes']:
        hx, hy = place(px, py)
        if th is None:
            holes.append((hx, hy, plain_d / 2.0, None, g.HOLE_FLAT_RING, plain_depth))
        else:
            bore, depth, wall = INSERTS[th]
            wall = max(wall, g.HOLE_FLAT_RING)      # never under the seating ring rule
            holes.append((hx, hy, bore / 2.0, th, wall, depth))
    pin = None
    if iface['pin']:
        px, py, pd, pdep = iface['pin']
        hx, hy = place(px, py)
        pin = (hx, hy, pd / 2.0, pdep)
    reg = None
    if iface['register']:
        rr = iface['register']
        reg = dict(rr, x=cx, y=cy, r=rr['d'] / 2.0,
                   stands=('proud of the face' if rr['kind'] == 'boss' and iface['face_d']
                           and iface['face_d'] > rr['d'] + 1e-6 else
                           'the face\'s own top' if rr['kind'] == 'boss' else 'into the face'))
        if reg['stands'] == 'proud of the face':
            reg['scallops'] = boss_scallops(reg, holes, pin)
    return holes, pin, reg, math.degrees(math.atan2(xa[1], xa[0]))


def boss_scallops(reg, holes, pin):
    """EXO-966: a register boss standing proud of the face never covers a hole: round every
    hole (and the pin hole) whose bore with its wall reaches under the boss, the boss is cut
    back to a circle of the bore's radius plus that wall (the insert maker's and the 2 mm ring,
    END_RING_MARGIN over), as the robot's own boss is scalloped. [{x, y, r}] in module a,
    mm; [] when no hole reaches it."""
    r_out = reg['d'] / 2.0 / (math.cos(math.radians(30.0)) if reg.get('shape') == 'hex'
                              else 1.0)
    feats = [(h[0], h[1], h[2] + max(h[4], g.HOLE_FLAT_RING)) for h in holes]
    if pin:
        feats.append((pin[0], pin[1], pin[2] + g.HOLE_FLAT_RING))
    out = []
    for x, y, rr in feats:
        if math.hypot(x - reg['x'], y - reg['y']) - rr < r_out + 1e-9:
            out.append({'x': x, 'y': y, 'r': rr + END_RING_MARGIN})
    return out


def _feature_reach(holes, pin, face_r):
    """The radius (mm, about the module axis) the face reaches to hold every hole and the pin
    with its wall, and the maker's face size."""
    rr = [math.hypot(h[0], h[1]) + h[2] + h[4] for h in holes]
    if pin:
        rr.append(math.hypot(pin[0], pin[1]) + pin[2] + g.HOLE_FLAT_RING)
    return max(rr + [END_MOUNT_R - END_RING_MARGIN, face_r or 0.0]) + END_RING_MARGIN


def one_piece_layout(holes, pin, face_r=None):
    """The one-piece mount (gen-v4's channels, now with the inserts' walls): (R, ring, pieces,
    channels) or ValueError."""
    need = g.HOLE_FLAT_RING + END_RING_MARGIN
    feats = [(h[0], h[1], h[2] + max(0.0, h[4] - need)) for h in holes]
    if pin:
        feats.append((pin[0], pin[1], pin[2]))
    R = _feature_reach(holes, pin, face_r)
    ring, pieces, chans = end_mount_outline(features=feats, R=R)
    # EXO-966: the tool bears on the robot's whole face, and the channels cut through the rim:
    # the block grows until what is printed (its convex hull) reaches the face's radius
    for _k in range(FACE_GROW_STEPS):
        if not face_r or hull_reach(pieces) >= face_r + FACE_REACH_MARGIN - 1e-9:
            break
        R += FACE_GROW_MM
        ring, pieces, chans = end_mount_outline(features=feats, R=R)
    else:
        raise ValueError('the channels leave the block short of the %.1f mm face however it '
                         'grows' % (2.0 * face_r))
    return R, ring, pieces, chans


FACE_REACH_MARGIN = 0.1      # EXO-966: mm the printed face reaches past the robot's face radius
FACE_GROW_MM = 0.25          # ... the block grown this much at a time,
FACE_GROW_STEPS = 80         # ... at most this many times


def hull_reach(pieces, cx=0.0, cy=0.0):
    """EXO-966: how far the convex hull of the pieces reaches round (cx, cy) in every
    direction (the checker's face size: the distance to the hull's boundary), 0 outside it."""
    pts = sorted(set((round(x, 9), round(y, 9)) for pc in pieces for x, y in pc))
    if len(pts) < 3:
        return 0.0

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p_ in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p_) <= 0.0:
            lo.pop()
        lo.append(p_)
    for p_ in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p_) <= 0.0:
            hi.pop()
        hi.append(p_)
    hull = lo[:-1] + hi[:-1]
    best = None
    for i in range(len(hull)):
        a, b = hull[i], hull[(i + 1) % len(hull)]
        c = cross(a, b, (cx, cy))
        if c < 0.0:
            return 0.0
        d = c / math.hypot(b[0] - a[0], b[1] - a[1])
        best = d if best is None else min(best, d)
    return best or 0.0


MOUNT_STYLE = 'bore'         # EXO-916 4: the mount tried first where the interface has a
                             # recess: 'bore' (one printed piece, the register a bore down to
                             # the pad: Codex EXO-914's recess-as-access, no channels, full
                             # insert walls), 'cup' (the same split in two: the pad, then a
                             # printed cup bolted on after the rotor screws, the owner's first
                             # ask for the iiwa), 'channels' (gen-v4's). Then channels, then
                             # the cup, whichever fits first.
DRIVER_R = 3.5               # a straight driver down the bore to a rotor screw (Codex: dia 7)
BORE_PIECES = 24             # the bored mount's ring in this many convex pieces


def bore_layout(holes, pin, reg, face_r=None):
    """EXO-916 4: the bored one-piece mount: a tube on the pad, its bore the register recess
    carried down to the pad's top, through which a straight driver reaches the four rotor
    screws; every hole and the pin in the tube wall with its wall to the bore and the rim.
    (R, outer ring, pieces, bore record) or ValueError."""
    if not reg or reg['kind'] != 'recess':
        raise ValueError('no recess to bore')
    rb, cx, cy = reg['r'], reg['x'], reg['y']
    for a in g.ROTOR_HOLE_ANGLES:
        sx = g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a))
        sy = g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a))
        if math.hypot(sx - cx, sy - cy) + max(DRIVER_R, g.ROTOR_CBORE_R) > rb + 1e-9:
            raise ValueError('a rotor screw at %.0f deg is not reachable down the %.1f mm bore'
                             % (a, 2.0 * rb))
    for h in holes:
        if math.hypot(h[0] - cx, h[1] - cy) - h[2] - h[4] < rb - 1e-9:
            raise ValueError('a hole is closer to the bore than its insert\'s wall')
    if pin and math.hypot(pin[0] - cx, pin[1] - cy) - pin[2] - g.HOLE_FLAT_RING < rb - 1e-9:
        raise ValueError('the pin hole is too close to the bore')
    R = _feature_reach(holes, pin, face_r)
    # the pieces' seams turned off every feature's centre (a hole on a seam lies in no piece
    # for a point-in-piece test: the checker read iiwa 14's hole at 0 deg as off the material)
    span = 2.0 * math.pi / BORE_PIECES
    feats = [(h[0], h[1]) for h in holes] + ([(pin[0], pin[1])] if pin else [])

    def seam_gap(off):
        return min([abs(((math.atan2(fy - cy, fx - cx) - off) % span + span / 2.0) % span
                        - span / 2.0) for fx, fy in feats] or [span / 2.0])
    off = max((span * i / 30.0 for i in range(30)), key=lambda o_: (round(seam_gap(o_), 9), -o_))
    pieces = []
    for k in range(BORE_PIECES):
        a0 = off + 2.0 * math.pi * k / BORE_PIECES
        a1 = off + 2.0 * math.pi * (k + 1) / BORE_PIECES
        outer = [(R * math.cos(a0 + (a1 - a0) * i / 3.0), R * math.sin(a0 + (a1 - a0) * i / 3.0))
                 for i in range(4)]
        # the inner edge a chord of the bore circle pushed out by its sagitta, so no piece
        # reaches into the bore
        rr = rb / math.cos((a1 - a0) / 2.0)
        inner = [(cx + rr * math.cos(a1), cy + rr * math.sin(a1)),
                 (cx + rr * math.cos(a0), cy + rr * math.sin(a0))]
        pieces.append(outer + inner)
    return R, _circle(R), pieces, {'x': cx, 'y': cy, 'r': rb, 'z': [g.ROTOR_PAD_T, None],
                                   'inner_xy': [(cx + rb * math.cos(2.0 * math.pi * k / 72.0),
                                                 cy + rb * math.sin(2.0 * math.pi * k / 72.0))
                                                for k in range(72)],
                                   'why': 'the register recess carried down to the pad: the '
                                          'rotor screws are driven down it'}


def _circle(R, step_deg=5.0):
    n = int(round(360.0 / step_deg))
    return [(R * math.cos(2.0 * math.pi * k / n), R * math.sin(2.0 * math.pi * k / n))
            for k in range(n)]


def two_piece_layout(holes, pin, reg, face_z, face_r=None):
    """EXO-916 4: the cup on the pad (see above): its record, or ValueError naming the number
    that fails."""
    R = _feature_reach(holes, pin, face_r)
    deep = max([h[5] or 0.0 for h in holes] + [0.0])
    if reg and reg['kind'] == 'recess' and reg.get('depth'):
        deep = max(deep, reg['depth'])
    if face_z - deep < g.ROTOR_PAD_T + CUP_FLOOR_MM - 1e-9:
        raise ValueError('the cup needs its face %.1f mm over the rotor face (pad %.1f, bores '
                         '%.1f deep, floor %.1f); it is %.1f'
                         % (g.ROTOR_PAD_T + deep + CUP_FLOOR_MM, g.ROTOR_PAD_T, deep,
                            CUP_FLOOR_MM, face_z))
    cb = g.ROTOR_CBORE_R
    keep = [(h[0], h[1], h[2] + h[4]) for h in holes]
    if pin:
        keep.append((pin[0], pin[1], pin[2] + g.HOLE_FLAT_RING))
    rot = [(g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a)),
            g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a))) for a in g.ROTOR_HOLE_ANGLES]
    pocket_r = cb + HEAD_POCKET_CLEAR
    ins_bore, ins_depth, ins_wall = INSERTS[CUP_INSERT_D]
    # EXO-966: a pad insert keeps the most of the insert maker's wall and the 2 mm ring to every
    # edge of the pad's material: its centre hole, the rotor screws' counterbores, its rim
    ins_ring = max(ins_wall, g.HOLE_FLAT_RING) + END_RING_MARGIN
    screws = None
    # EXO-966: where the interface leaves no room for the cup's screws inside its own face (its
    # holes with the inserts' walls, the rotor heads, the pad's centre hole), the cup and its
    # pad grow, CUP_GROW_MM at a time, so the screws stand outside the interface's ring
    R0 = R
    for R in [R0 + CUP_GROW_MM * k_ for k_ in range(CUP_GROW_STEPS + 1)]:
        for count in (4, 3):          # three at 120 deg where four at 90 cannot (a 60 deg pattern)
            for rs in CUP_SCREW_RADII:
                if rs + cb + g.HOLE_FLAT_RING > R + 1e-9:
                    continue
                if rs - ins_bore / 2.0 - ins_ring < g.TOP_CENTRE_R - 1e-9 or \
                        rs + ins_bore / 2.0 + ins_ring > R + 1e-9:
                    continue
                sp_ = 360.0 / count
                for k in range(int(round(sp_ / CUP_SCREW_STEP_DEG))):
                    a0 = sp_ / 2.0 + CUP_SCREW_STEP_DEG * ((k + 1) // 2) * (1 if k % 2 else -1)
                    cand = [(rs * math.cos(math.radians(a0 + sp_ * m)),
                             rs * math.sin(math.radians(a0 + sp_ * m))) for m in range(count)]
                    if all(math.hypot(sx - fx, sy - fy) >= cb + fr - 1e-9
                           for sx, sy in cand for fx, fy, fr in keep) and all(
                            math.hypot(sx - rx, sy - ry) >= max(cb, ins_bore / 2.0 + ins_wall)
                            + pocket_r - 1e-9 and math.hypot(sx - rx, sy - ry)
                            >= ins_bore / 2.0 + ins_ring + cb - 1e-9
                            for sx, sy in cand for rx, ry in rot):
                        screws = cand
                        break
                if screws:
                    break
            if screws:
                break
        if screws:
            break
    if screws is None:
        raise ValueError('no place for the cup\'s four (or three) M3 screws clear of the '
                         'interface and the rotor heads')
    top = face_z
    if reg and reg['kind'] == 'recess' and reg.get('depth'):
        if all(math.hypot(sx - reg['x'], sy - reg['y']) + cb <= reg['r'] + 1e-9
               for sx, sy in screws):
            top = face_z - reg['depth']
    seat = min(top, face_z - CUP_HEAD_CLEAR - M3_HEAD_H)
    if seat - g.ROTOR_PAD_T < CUP_FLOOR_MM - 1e-9:
        raise ValueError('the cup screws\' seat at z %.1f leaves %.1f mm of floor (need %.1f)'
                         % (seat, seat - g.ROTOR_PAD_T, CUP_FLOOR_MM))
    everything = keep + [(rx, ry, pocket_r) for rx, ry in rot] + [(sx, sy, cb)
                                                                    for sx, sy in screws]
    dowel = None
    dw_ring = max(1.5, g.HOLE_FLAT_RING) + END_RING_MARGIN     # EXO-966: the 2 mm ring
    for rd in (19.0, 17.0, 21.0, 15.0, 23.0):
        if rd + DOWEL_D / 2.0 + dw_ring > R or rd - DOWEL_D / 2.0 - dw_ring < g.TOP_CENTRE_R:
            continue
        for k in range(48):
            a = math.radians(22.5 + 7.5 * k)
            p = (rd * math.cos(a), rd * math.sin(a))
            if all(math.hypot(p[0] - fx, p[1] - fy) >= fr + DOWEL_D / 2.0 + dw_ring - 1e-9
                   for fx, fy, fr in everything):
                dowel = p
                break
        if dowel:
            break
    if dowel is None:
        raise ValueError('no place for the cup\'s %.0f mm dowel' % DOWEL_D)
    length = seat - (g.ROTOR_PAD_T - (ins_depth - 1.0))
    std = [L for L in M3_LENGTHS if L <= length + 1e-9]
    if not std or seat - std[-1] > g.ROTOR_PAD_T - CUP_ENGAGE_MIN_MM + 1e-9:
        # EXO-966: a tall cup (its face far over the pad): no standard screw from a seat under
        # the face reaches its insert, so the counterbore runs down to a seat the shortest
        # screw with the cup's floor under it reaches with the insert's whole length
        tip = g.ROTOR_PAD_T - (ins_depth - 1.0)
        std = [L for L in M3_LENGTHS if tip + L - g.ROTOR_PAD_T >= CUP_FLOOR_MM - 1e-9][:1]
        seat = tip + std[0]
    ring = _circle(R)
    return {'R': R, 'ring': ring, 'pieces': [ring], 'z': [g.ROTOR_PAD_T, face_z],
            'screws': [{'x': x, 'y': y, 'thread': 'M3', 'through_r': g.HOLE_R, 'cbore_r': cb,
                        'seat_z': seat, 'length_mm': std[-1] if std else None}
                       for x, y in screws],
            'pad_inserts': [{'x': x, 'y': y, 'thread': 'M3', 'bore_r': ins_bore / 2.0,
                             'depth': ins_depth} for x, y in screws],
            'head_pockets': [{'x': x, 'y': y, 'r': pocket_r,
                              'z': [g.ROTOR_PAD_T, g.rotor_head_seat_z() + M3_HEAD_H
                                    + HEAD_POCKET_CLEAR]} for x, y in rot],
            'dowel': {'x': dowel[0], 'y': dowel[1], 'd': DOWEL_D, 'depth_each': DOWEL_DEPTH},
            'assembly': ['the end link\'s pad on the last rotor, its four rotor M3 x 18',
                         'the cup on the pad, clocked by the %.0f mm dowel' % DOWEL_D,
                         'the cup\'s %d M3 x %s through its floor into the pad\'s inserts'
                         % (len(screws), '%.0f' % std[-1] if std else '?'),
                         'the tool on the face: its register, its pin, its screws into the '
                         'cup\'s inserts']}


def _features_at(iface, deg):
    """The interface's holes and pin about the module axis, its face x turned to `deg`."""
    c, sn = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    holes = []
    for x, y, th, plain_d, plain_depth in iface['holes']:
        if th is None:
            holes.append((x * c - y * sn, x * sn + y * c, plain_d / 2.0, None,
                          g.HOLE_FLAT_RING, plain_depth))
        else:
            bore, depth, wall = INSERTS[th]
            wall = max(wall, g.HOLE_FLAT_RING)
            holes.append((x * c - y * sn, x * sn + y * c, bore / 2.0, th, wall, depth))
    pin = None
    if iface['pin']:
        x, y, d, dep = iface['pin']
        pin = (x * c - y * sn, x * sn + y * c, d / 2.0, dep)
    return holes, pin


def end_h_min(spec):
    """EXO-916 4: the least height of the face over the last rotor face: END_H_MIN and an
    insert bore with its floor (one piece), or the pad, the cup's deepest bore and its floor
    where the interface leaves a rotor screw no channel at some clocking (two pieces)."""
    iface = interface_spec(spec)
    h = END_H_MIN
    if iface is None:
        return h
    deep = max([INSERTS[h[2]][1] for h in iface['holes'] if h[2] is not None] + [0.0])
    reg = iface['register']
    rdeep = reg['depth'] if reg and reg['kind'] == 'recess' and reg.get('depth') else 0.0
    h = max(h, deep + INSERT_FLOOR_MM)
    face_r = (iface['face_d'] or 0.0) / 2.0
    cup_h = max(h, g.ROTOR_PAD_T + max(deep, rdeep) + CUP_FLOOR_MM,
                g.ROTOR_PAD_T + CUP_FLOOR_MM + CUP_HEAD_CLEAR + M3_HEAD_H)
    styles = mount_styles(reg)
    if styles[0] == 'cup':
        return cup_h
    for k in range(18):
        holes, pin = _features_at(iface, 5.0 * k)
        reg_k = None if not reg else dict(reg, x=0.0, y=0.0, r=reg['d'] / 2.0)
        ok_ = False
        for style in styles:
            try:
                if style == 'bore':
                    bore_layout(holes, pin, reg_k, face_r)
                elif style == 'channels':
                    one_piece_layout(holes, pin, face_r)
                else:
                    break
                ok_ = True
                break
            except ValueError:
                continue
        if not ok_:
            return cup_h
    return h


def mount_styles(reg):
    """The mount styles tried, in order (MOUNT_STYLE first where it applies)."""
    order = ['bore', 'channels', 'cup'] if MOUNT_STYLE == 'bore' else \
        ['cup', 'channels'] if MOUNT_STYLE == 'cup' else ['channels', 'cup']
    if not reg or reg.get('kind') != 'recess':
        order = [st for st in order if st != 'bore']
    return order


def end_link_rings(E):
    """EXO-608: the flat seating ring (mm beyond the hole edge) of every rotor screw hole on the
    end link's outer pad face, measured as `hole_rings` measures any link's: to the pad rim,
    the other holes and the mount block rising from that face (its channel walls); and of every
    flange pattern hole and the pin on the mount face, to the block's outline and each other.
    One dict per hole: what, angle, ring, bound."""
    out = []
    holes = [(a, (g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a)),
                  g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a))))
             for a in g.ROTOR_HOLE_ANGLES]
    ring = E['mount_ring']
    for a, c in holes:
        bounds = [('the r %.2f pad rim' % E['pad_r'], E['pad_r'] - math.hypot(*c) - g.HOLE_R)]
        for b, c2 in holes:
            if b != a:
                bounds.append(('the hole at %.0f deg' % b,
                               math.hypot(c[0] - c2[0], c[1] - c2[1]) - 2.0 * g.HOLE_R))
        dm = _ring_dist(c, ring) - g.HOLE_R
        if E.get('mount_kind') == 'bore':
            # EXO-916 4: the screw stands in the bore; its wall bounds the seating ring
            b_ = E['bore']
            bounds.append(('the bore wall', b_['r'] - math.hypot(c[0] - b_['x'], c[1] - b_['y'])
                           - g.HOLE_R))
        elif E.get('mount_kind') != 'cup':
            # (a cup goes on after the rotor screws, pocketed over their heads: EXO-916 4)
            bounds.append(('the mount block (its channel wall)',
                           -dm if _point_in_poly(c, ring) else dm))
        bnd, val = min(bounds, key=lambda b_: b_[1])
        out.append({'what': 'rotor M3', 'angle': a, 'ring': val, 'bound': bnd})
    walls = [h['insert_wall'] for h in E.get('hole_inserts') or []]
    feats = [('flange %s' % E['pattern']['thread'], (x, y), r,
              walls[i] if i < len(walls) else g.HOLE_FLAT_RING)
             for i, (x, y, r) in enumerate(E['holes'])]
    if E.get('pin'):
        (px, py, pr), _off = E['pin']
        feats.append(('dowel pin', (px, py), pr, g.HOLE_FLAT_RING))
    for ph in E.get('pin_holes') or []:
        feats.append(('locating hole', (ph['x'], ph['y']), ph['r'], g.HOLE_FLAT_RING))
    for nm, c, r, need in feats:
        bounds = [('the mount block outline', _ring_dist(c, ring) - r)]
        for nm2, c2, r2, _n2 in feats:
            if c2 != c:
                bounds.append((nm2, math.hypot(c[0] - c2[0], c[1] - c2[1]) - r - r2))
        bnd, val = min(bounds, key=lambda b_: b_[1])
        # EXO-916 4: an insert bore needs its insert's wall (3.3 mm for M6), not 2.0
        out.append({'what': nm, 'angle': math.degrees(math.atan2(c[1], c[0])), 'ring': val,
                    'bound': bnd, 'need': need})
    return out


# ---------------- EXO-916 3: the zero reference of a joint without a stop ----------------
# A joint the URDF types continuous gets no stop (no limit to hold; the owner: no free joint,
# but a continuous joint has nothing to stop) and still needs one physical zero (rule 2b): an
# INDEX NOTCH cut through the rim of the pad of the part on its rotor, read against a matching
# mark cut in the stator's rim at the same module angle when the joint is at the URDF zero (the
# link is drawn at q = 0). Drawn as geometry, so the checker measures it (EXO-845 W4: a record
# of kind and angle alone is no zero reference).
INDEX_KIND = ('a notch on the pad rim, read against the stator\'s mark at the URDF zero; the '
              'pad is keyed to the rotor (EXO-370)')
INDEX_WIDTH = 2.0         # mm across the notch
INDEX_DEPTH = 1.5         # mm into the pad from its rim
INDEX_PAST = 0.5          # mm the cut runs past the rim
INDEX_STEP_DEG = 5.0      # the notch turns off the ribbon's back by this until its rim is whole


def index_notch(angle_deg, pad_r, pad_z):
    """The index notch record (module a frame, at q = 0): angle_deg, kind (begins with 'a notch
    on the pad rim', the checker's INDEX_FEATURE), r_in < pad_r <= r_out, width, z through the
    pad, and the stator's matching mark (`stator_mark`, same angle, cut in the stator rim's top
    face)."""
    return {'angle_deg': angle_deg, 'kind': INDEX_KIND, 'r_in': pad_r - INDEX_DEPTH,
            'r_out': pad_r + INDEX_PAST, 'width': INDEX_WIDTH, 'z': [pad_z[0], pad_z[1]],
            'stator_mark': {'angle_deg': angle_deg, 'r_in': g.MODULE_R - INDEX_DEPTH,
                            'r_out': g.MODULE_R + INDEX_PAST, 'width': INDEX_WIDTH,
                            'z': [g.MODULE_Z_TOP - 2.0, g.MODULE_Z_TOP]},
            'frame': 'module a at q = 0'}


def notch_angle(route, pad_r):
    """Where a link's index notch goes (deg, module a): on the pad rim behind the ribbon's
    departure (-u), turned by INDEX_STEP_DEG until the rim there is whole (the pad's chord trim
    keeps dot(p, n) >= c) and stays behind the pad centre along u; None when no place is."""
    u = route['u']
    base = math.degrees(math.atan2(-u[1], -u[0]))
    trim = route.get('pad_trim')
    half = math.degrees(INDEX_WIDTH / 2.0 / pad_r)
    for k in range(0, 19):
        for sg in ((1.0, -1.0) if k else (1.0,)):
            a = base + sg * INDEX_STEP_DEG * k
            ok_ = True
            for da in (-half, 0.0, half):
                th = math.radians(a + da)
                p = (pad_r * math.cos(th), pad_r * math.sin(th))
                if p[0] * u[0] + p[1] * u[1] > -1.0:
                    ok_ = False
                if trim is not None:
                    n = math.hypot(trim[0], trim[1])
                    if (p[0] * trim[0] + p[1] * trim[1]) / n < trim[2] + 1e-6:
                        ok_ = False
            if ok_:
                return (a + 180.0) % 360.0 - 180.0
    return None


def end_link(spec, joints, by_child, shift, frames, signs, stops):
    """The end link of a plan (None for a spec without a mount link): everything in the last
    module's frame (mm) except `end_mount`, which is the mount link's frame in the world (URDF
    root frame at q = 0, R columns, t mm). `refused` names what cannot be built.

    EXO-608: the channels give every rotor screw ring >= HOLE_FLAT_RING by construction and
    `rings` measures them; a corpus flange pattern becomes real `holes` and a dowel `pin`
    on a block and pad grown to carry them (`pin_iso` False when the ISO place falls over a
    rotor screw and the pin moved to the next free place); the face must face OUTWARD (away
    from the previous joint along the last axis) or the end link is refused; a joint with no
    stop gets an `index` mark as its zero reference."""
    tip = spec.get('mount_link') or spec.get('tip_link')
    if not tip:
        return None
    js = spec_joints(spec)
    last = js[-1]
    lab = last['label']
    RA, tA = frames[lab]
    R_tip, t_tip = link_world_frame(tip, joints, by_child)
    # EXO-916 4: the face holds the tool interface's face frame (the mount link's without one)
    R_face, t_face = face_frame(spec, joints, by_child)
    tA_w = [(tA[i] + shift[i]) * 1000.0 for i in range(3)]
    d = [t_face[i] * 1000.0 - tA_w[i] for i in range(3)]
    loc = [sum(RA[k][i] * d[k] for k in range(3)) for i in range(3)]   # face origin, module A
    st = (stops or {}).get(lab)
    fl = spec.get('end_mount_flange')
    iface = interface_spec(spec)
    pat = flange_from_corpus(fl) if fl else flange_pattern(spec.get('end_mount_pattern'))
    phi = _flange_reference_deg(RA, R_tip)
    refused = None
    holes, pin, pin_iso, R = [], None, None, END_MOUNT_R
    pin_dir_a = None
    flange_refused = None
    kind, reg, cup, bore, hole_rec, tool_notes = 'channels', None, None, None, [], []
    pin_holes = []
    h_need = spec.get('end_h_min', END_H_MIN)
    try:
        if iface is not None:
            tool_notes = list(iface['notes'])
            ih, ipin, reg, phi = interface_in_a(spec, iface, RA, R_face, loc)
            pin_dir_a = [math.cos(math.radians(phi)), math.sin(math.radians(phi)), 0.0]
            pat = {'pcd': round(2.0 * max([math.hypot(h[0] - loc[0], h[1] - loc[1])
                                           for h in ih] or [0.0]), 6) or None,
                   'n': len([h for h in ih if h[3] is not None]),
                   'thread': '/'.join(sorted(set('M%d' % h[3] for h in ih
                                                 if h[3] is not None))),
                   'hole_r': max([h[2] for h in ih] or [0.0]),
                   'pin_r': ipin[2] if ipin else None, 'text': iface['source']}
            face_r = (iface['face_d'] or 0.0) / 2.0
            tried_ = []
            for style in mount_styles(reg):
                try:
                    if style == 'bore':
                        R, ring, pieces, bore = bore_layout(ih, ipin, reg, face_r)
                        bore['z'][1] = loc[2]
                        chans = []
                    elif style == 'channels':
                        R, ring, pieces, chans = one_piece_layout(ih, ipin, face_r)
                    else:
                        cup = two_piece_layout(ih, ipin, reg, loc[2], face_r)
                        cup['other_styles_refused'] = list(tried_)
                        R, ring, pieces, chans = cup['R'], cup['ring'], cup['pieces'], []
                    kind = style
                    break
                except ValueError as e_st:
                    tried_.append('%s: %s' % (style, e_st))
            else:
                ring, pieces, chans = end_mount_outline()
                flange_refused = '; '.join(tried_)
                ih, ipin, kind = [], None, 'channels'
            holes = [(h[0], h[1], h[2]) for h in ih if h[3] is not None]
            hole_rec = [{'x': h[0], 'y': h[1], 'r': h[2], 'thread': 'M%d' % h[3],
                         'insert_depth': h[5], 'insert_wall': h[4]} for h in ih
                        if h[3] is not None]
            pin_holes = [{'x': h[0], 'y': h[1], 'r': h[2], 'depth': h[5]} for h in ih
                         if h[3] is None]
            pin = None if not ipin else ((ipin[0], ipin[1], ipin[2]), 0.0)
            pin_iso = True if ipin else None
            if reg and reg['kind'] == 'recess' and reg.get('depth'):
                reg['depth'] = min(reg['depth'], loc[2] - g.ROTOR_PAD_T)
        elif pat is None:
            ring, pieces, chans = end_mount_outline()
        elif fl:
            # EXO-672: the pin on the corpus direction (flange frame -> world -> module a)
            pw = [sum(R_tip[i][k] * fl['pin_direction'][k] for k in range(3)) for i in range(3)]
            pin_dir_a = [g.dot(pw, [RA[i][c] for i in range(3)]) for c in range(3)]
            if abs(pin_dir_a[2]) > 1e-6:
                raise ValueError('the corpus pin direction is %.3f out of the mount face'
                                 % pin_dir_a[2])
            pin_deg = math.degrees(math.atan2(pin_dir_a[1], pin_dir_a[0]))
            try:
                R, ring, pieces, chans, holes, pin = _corpus_mount_layout(pat, pin_deg,
                                                                         (loc[0], loc[1]))
                pin_iso = True
            except ValueError as e_fl:
                # no channel to a rotor screw passes the bolt circle (seven holes and the pin
                # take every 45 deg place): the face stays BLANK rather than drilled wrong,
                # and the end link is kept (it needs a two-level mount: channels below a
                # solid plate that carries the pattern)
                ring, pieces, chans = end_mount_outline()
                flange_refused = str(e_fl)
        else:
            R, ring, pieces, chans, holes, pin, pin_iso = _mount_layout(pat, phi)
    except ValueError as e:
        ring, pieces, chans = end_mount_outline()
        refused = str(e)
    zA = [RA[i][2] for i in range(3)]
    # outward: from the previous joint toward the mount, along the last axis
    t_prev = g.joint_world_pose(js[-2]['name'], joints, by_child)[0] if len(js) > 1 else None
    ax = g.joint_world_pose(last['name'], joints, by_child)[1]
    out_dir, out_why = None, None
    if t_prev is not None:
        s_out = g.dot([t_tip[i] - t_prev[i] for i in range(3)], ax) * 1000.0
        if abs(s_out) > 1.0:
            out_dir = [v * (1.0 if s_out > 0 else -1.0) for v in ax]
            out_why = 'the mount lies %.1f mm along the last axis from the previous joint' % s_out
    if out_dir is None:
        cols = [[R_tip[i][k] for i in range(3)] for k in range(3)]
        k_tool = max(range(3), key=lambda k: abs(g.dot(cols[k], ax)))
        out_dir = cols[k_tool]
        out_why = 'the mount frame\'s own axis along the last axis'
    out = {'name': 'end_%s' % lab, 'a': lab, 'joint': last['name'], 'tip_link': tip,
           'mount_link': tip, 'mount_link_why': spec.get('mount_link_why'),
           'pad_r': R, 'pad_z': [0.0, g.ROTOR_PAD_T],
           'stop': None if st is None else dict(st),     # EXO-916 2: every stop field
           # EXO-916 3: drawn as geometry (at module +X: the mount block stands above the pad)
           'index': None if st is not None else index_notch(0.0, R, [0.0, g.ROTOR_PAD_T]),
           'mount_z': [g.ROTOR_PAD_T, loc[2]], 'mount_ring': ring, 'mount_pieces': pieces,
           'channels': [{'screw_deg': c['screw_deg'], 'turn_deg': c['turn_deg']} for c in chans],
           'pattern': pat, 'holes': holes, 'pin': pin, 'pin_iso': pin_iso,
           'pin_direction_a': pin_dir_a, 'flange_source': (iface or {}).get('source') or (
               fl and fl['source']),
           'flange_refused': flange_refused,
           # EXO-916 4: one piece or pad and cup; the register; every insert's depth and wall;
           # what the corpus gives that is not built, and why
           'mount_kind': kind, 'register': reg, 'cup': cup, 'bore': bore,
           'hole_inserts': hole_rec, 'pin_holes': pin_holes,
           'pin_depth': None if not (iface and iface.get('pin')) else iface['pin'][3],
           'tool_notes': tool_notes, 'tool_kind': (iface or {}).get('kind'),
           'face_frame': {'R': [list(r) for r in R_face],
                          't': [t_face[i] * 1000.0 for i in range(3)]},
           'clocking_deg': phi, 'outward': out_dir, 'outward_why': out_why,
           'tip_local': loc, 'face_h': loc[2],
           'end_mount': {'joint': lab, 'link': tip, 'R': [list(r) for r in R_tip],
                         't': [t_tip[i] * 1000.0 for i in range(3)],
                         'face_normal_world': zA,
                         'pattern': spec.get('end_mount_pattern'),
                         'pattern_why': (('blank: %s' % spec['end_mount_flange_why'])
                                         if pat is None and spec.get('end_mount_flange_why')
                                         else 'blank: the corpus gives no flange bolt pattern'
                                         if pat is None else
                                         '%d x %s on a %.1f mm pitch circle and a %.0f mm dowel '
                                         'pin hole%s, drilled in the plan (holes, pin)'
                                         % (pat['n'], pat['thread'], pat['pcd'] or 0.0,
                                            2.0 * (pat['pin_r'] or 0.0),
                                            '' if pin_iso else ' moved off the ISO place over '
                                            'a rotor screw'))},
           'refused': refused}
    out['rings'] = end_link_rings(out)
    if flange_refused:
        out['end_mount']['pattern_why'] = ('BLANK, not drilled: %s (the corpus flange: %s)'
                                           % (flange_refused, pat['text']))
    elif iface is not None:
        out['end_mount']['pattern_why'] = (
            'the corpus tool interface (%s, %s) at its face frame, a %s mount: %d hole(s) %s as '
            'heat-set insert bores, %s, %s%s' % (
                iface['kind'], iface['source'], kind, len(holes), pat['thread'] or '-',
                'the pin hole' if pin else 'no pin hole',
                'the %s %s' % (reg['kind'], reg.get('shape')) if reg else 'no register',
                ('; not built: ' + '; '.join(tool_notes)) if tool_notes else ''))
    elif fl:
        out['end_mount']['pattern_why'] = (
            '%d x %s on a %.1f mm circle about the flange origin and the %.0f mm pin hole on the '
            'corpus flange_pin_direction %s, %.1f mm out; holes placed from the pin '
            '(flange_hole_angles), drilled in the plan (holes, pin)'
            % (pat['n'], pat['thread'], pat['pcd'], 2.0 * pat['pin_r'], fl['pin_direction'],
               pat['pcd'] / 2.0))
    tb = spec.get('tool_box', TOOL_BOX)
    if tb:
        # the tool stand-in: a box on the face, out along +Z, turned to the flange's clocking
        bx, by, bz = tb
        c, sn = math.cos(math.radians(phi)), math.sin(math.radians(phi))
        corners = []
        for sx in (-0.5, 0.5):
            for sy in (-0.5, 0.5):
                for z in (loc[2], loc[2] + bz):
                    x, y = sx * bx, sy * by
                    corners.append((loc[0] + c * x - sn * y, loc[1] + sn * x + c * y, z))
        out['tool'] = {'size': list(tb), 'corners': corners,
                       'why': 'spec tool_box' if 'tool_box' in spec else 'TOOL_BOX default'}
    else:
        out['tool'] = None
    bad = [r for r in out['rings'] if r['ring'] < r.get('need', g.HOLE_FLAT_RING) - 1e-9]
    if out['refused']:
        pass
    elif st is None and lab in spec.get('limited', ()):
        out['refused'] = 'the last joint is limited but no stop was sized for it'
    elif g.dot(zA, out_dir) <= 0.0 or (
            iface is not None and iface['frame'] is not None
            and g.dot(zA, [R_face[i][2] for i in range(3)]) <= 0.0):
        out['refused'] = ('the mount faces back into the arm (its face normal is %.0f deg from '
                          'outward: %s); the tool would enter its own block'
                          % (math.degrees(math.acos(max(-1.0, min(1.0, g.dot(zA, out_dir))))),
                             out_why))
    elif loc[2] < h_need - 1e-6:
        out['refused'] = ('the face lies %.3f mm over the last rotor face; the end link needs '
                          '%.1f (pad %.1f, its mount and inserts: end_h_min)'
                          % (loc[2], h_need, g.ROTOR_PAD_T))
    elif not _point_in_poly((loc[0], loc[1]), ring):
        out['refused'] = ('the mount frame is %.3f mm off the last axis, outside the mount face'
                          % math.hypot(loc[0], loc[1]))
    elif bad:
        out['refused'] = ('a seating ring is %.3f mm (need %.1f): %s at %.0f deg, bounded by %s'
                          % (bad[0]['ring'], bad[0].get('need', g.HOLE_FLAT_RING),
                             bad[0]['what'], bad[0]['angle'], bad[0]['bound']))
    return out


# ---------------- EXO-526: the arm plan as data ----------------

def _joint_rows(spec, joints, by_child, shift):
    rows = []
    for j in spec_joints(spec):
        t_w, ax = g.joint_world_pose(j['name'], joints, by_child)
        jd = joints[j['name']]
        rows.append({'label': j['label'], 'name': j['name'],
                     'origin': [(t_w[i] - shift[i]) * 1000.0 for i in range(3)], 'axis': ax,
                     'lower': jd['lower'], 'upper': jd['upper']})
    return rows


def _signs_of(spec, joints, by_child, seed):
    """Every module's axis sign read off seeded frames (+1: module Z along the URDF axis)."""
    out = {}
    for j in spec_joints(spec):
        _t, ax = g.joint_world_pose(j['name'], joints, by_child)
        out[j['label']] = 1 if g.dot([seed[j['label']][0][i][2] for i in range(3)], ax) > 0 else -1
    return out


def range_repair_slides(spec, joints, by_child, shift, links, order, slides, stops, combo,
                        rep=None, slide_max=None):
    """EXO-526: hand the plan at these slides to `rangegate.range_repair`, which takes a
    module slide that frees lost joint range when one does (every link still routed, no
    module pair closer). Returns (slides, rows in `solve_slides`' shape, degrees still lost).
    A spec with 'range_repair': False is planned without it."""
    import rangegate
    base = {'key': spec.get('key'), 'order': order, 'stops': stops,
            'joints': _joint_rows(spec, joints, by_child, shift)}

    def make(sl):
        seed = seed_frames(spec, joints, by_child, shift, signs=combo, slides=sl)[0]
        pl = _plan_links(base, seed, links, sl)
        pl['end_link'] = end_link(spec, joints, by_child, shift, pl['frames'],
                                  _signs_of(spec, joints, by_child, seed), stops)
        return pl
    if spec.get('range_repair') is False:
        return slides, [], rangegate.lost_total(rangegate.range_gate(make(slides), step=5.0,
                                                                     pairs=False))
    slides2, rounds, lost = rangegate.range_repair(make, slides, rep=rep, slide_max=slide_max)
    rows = [{'pair': (r['module'], r['module']), 'gap0': None, 'why': '', 'candidates': [],
             'taken': {'module': r['module'], 'slide': r['slide']}, 'range': r,
             'trigger': ('EXO-526: the range gate loses %.1f deg of single-joint range; sliding '
                         '%s %+.1f mm more along its own axis frees %.1f deg of it (%.1f deg '
                         'still lost); every link still routes and no module pair comes closer'
                         % (r['lost_before'], r['module'], r['slide'],
                            r['lost_before'] - r['lost_after'], r['lost_after']))}
            for r in rounds]
    return slides2, rows, lost


IMPROVE_SHARE = 0.25     # EXO-578: the share of plan_arm's budget kept for the coverage repair


def quick_answer(spec, joints, by_child, shift, table, combo):
    """EXO-578: a COMPLETE answer for one sign combination in seconds - the body-only slide
    solve (EXO-170, no routing inside the scan) from the end link's start, then one sizing
    pass. Its key is `axis_sign_key`'s. Returns (key, slides, plan)."""
    order = [j['label'] for j in spec_joints(spec)]
    frames = seed_frames(spec, joints, by_child, shift, signs=combo)[0]
    smax = end_slide_max(spec, joints, by_child, axis_signs_of(spec, combo, table)) or {}
    slides, _rows = solve_slides(frames, order, init=smax, slide_max=smax)
    plan = plan_at(spec, combo, slides)
    return plan_rank(plan), slides, plan


def plan_rank(plan, k=0):
    """EXO-578: how `plan_arm` ranks plans, smallest wins: most links (and the end link)
    planned; EXO-672: then the FEWEST device contacts at the reference pose (one makes rule 4
    zero, so a plan with one never wins over a plan without), the HIGHEST device pose
    coverage, the tool box free at the reference pose, the highest coverage with the tool
    (`rangegate.quality` on the screening configurations, shares to 0.001); then the shortest
    total centre line, the least total slide, the lowest combination. Single-joint range lost
    is information only."""
    import rangegate
    ok = sum(1 for L in plan['links'] if L['route'] is not None)
    E = plan.get('end_link')
    # EXO-916 1 (Codex EXO-913): an end link whose corpus flange pattern could not be drilled
    # is not a planned end link (it fails rule 2c): it neither ranks as one nor stops the search
    ok += 1 if end_link_planned(E) else 0
    total = sum(path_length(L['route']) for L in plan['links'] if L['route'] is not None)
    qd = rangegate.quality(plan)
    plan['quality_screen'] = rangegate.quality_record(qd)
    return ((-ok,) + rangegate.quality_key(qd)
            + (round(total, 6), round(sum(abs(v) for v in plan['slides'].values()), 6), k))


FACE_PIN = True          # EXO-966: a combination whose last module the solve set FACE_PIN_MM or
FACE_PIN_MM = 30.0       # more behind the tool face, meeting itself at the reference pose, is
                         # solved again with that module held at the face
SETBACKS = (20.0, 40.0, 60.0, 80.0, 100.0)   # EXO-608: mm further back the last module is tried
                                            # when a link at it or the end link is refused


def setback(spec, combo, slides, plan):
    """EXO-608 (item 4; SO-101's link_A45): when the plan is incomplete at the last module
    (a link landing on it, or its end link, refused), slide that module further back from the
    flange - its mount block grows by the same - SETBACKS mm at a time, and return the first
    complete plan, or None. The slide bound (the face at least END_H_MIN under the flange)
    only ever allows going back."""
    import rangegate
    last = plan['order'][-1]
    E = plan.get('end_link')
    stuck = [L for L in plan['links'] if L['route'] is None and last in (L['a'], L['b'])]
    if not stuck and not (E is not None and E.get('refused')):
        return None
    for d in SETBACKS:
        check_deadline()
        sl = dict(slides)
        sl[last] = sl.get(last, 0.0) - d
        p2 = plan_at(spec, combo, sl)
        if rangegate.plan_complete(p2):
            return p2
    return None


WINDOW_PLACE = False         # EXO-672: place capped windows by the stop-only bound before the
                             # search (place_windows); False: centred on the URDF range (Codex
                             # EXO-739: at 350 deg placing buys at most 0.15 points, and a
                             # window chosen before the links can put a stop in a ribbon)
WEDGE_STEP_DEG = 10.0        # EXO-672: a joint of a full turn or more: where its 330 deg window
                             # may start, every this many degrees round the turn
WEDGE_SLACK_STEP_DEG = 5.0   # ... a joint between 330 and 360 deg: its window slides inside the
                             # URDF range in steps of at most this
WEDGE_ROUNDS = 2             # coordinate rounds over the capped joints
WORK_KIN_COV = 2e-6          # work per configuration of one stop-only coverage evaluation


TRAVEL_STEPS_DEG = (330.0, 340.0)   # EXO-672 (Fable EXO-737): the narrower travels a joint over
TRAVEL_TOL = 0.005                  # 330 deg is tried at, and the stop-only bound it may cost


def choose_travels(spec, joints, by_child, shift):
    """EXO-672 (Fable, EXO-737): open a joint past 330 deg only as far as rule 4 needs. Every
    joint over 330 starts at its full travel (the URDF range, at most one turn's maximum,
    centred on the URDF range); then, longest lever first (the most loaded stop), each is
    narrowed to the first of TRAVEL_STEPS_DEG that keeps the stop-only bound
    (`rangegate.kinematic_coverage`, other IK branches included) within TRAVEL_TOL of the
    full-travel bound. A narrower travel means wider, stronger equal blocks. Windows centred
    on the URDF range, inside it. Returns (spec with 'stop_windows', record)."""
    import rangegate
    rows = _joint_rows(spec, joints, by_child, shift)
    over = [r for r in rows if r['lower'] is not None and r['label'] in spec['limited']
            and r['upper'] - r['lower'] > math.radians(330.0) + 1e-9]
    if not over:
        return spec, None
    tip = spec.get('mount_link') or spec.get('tip_link')
    pseudo = {'joints': rows, 'shift': shift, 'end_link': None, 'key': spec.get('key'),
              'urdf': spec['urdf'], 'order': [r['label'] for r in rows],
              'names': dict((r['label'], r['name']) for r in rows)}
    if tip:
        _R, t_tip = link_world_frame(tip, joints, by_child)
        pseudo['end_link'] = {'end_mount': {'t': [v * 1000.0 for v in t_tip]}}
    windows = dict((r['label'], rangegate._device_range(r)) for r in rows)

    def centred(r, w):
        mid = (r['lower'] + r['upper']) / 2.0
        return (mid - w / 2.0, mid + w / 2.0)

    def kin(w):
        add_work(WORK_KIN_COV * rangegate.COV_SAMPLES)
        return rangegate.kinematic_coverage(pseudo, w)
    full = kin(windows)
    levers = _stop_levers(spec, joints)
    rec = {'stop_only_full': full, 'joints': []}
    for r in sorted(over, key=lambda r_: -levers.get(r_['label'], 0.0)):
        lab = r['label']
        w_full = windows[lab][1] - windows[lab][0]
        for wd in TRAVEL_STEPS_DEG:
            check_deadline()
            w = math.radians(wd)
            if w >= w_full - 1e-9:
                break
            trial = dict(windows)
            trial[lab] = centred(r, w)
            cv = kin(trial)
            if cv >= full - TRAVEL_TOL:
                windows = trial
                break
        rec['joints'].append({'joint': lab, 'lever_mm': levers.get(lab),
                              'travel_deg': math.degrees(windows[lab][1] - windows[lab][0]),
                              'window_deg': [math.degrees(windows[lab][0]),
                                             math.degrees(windows[lab][1])]})
    rec['stop_only'] = kin(windows)
    return dict(spec, stop_windows=dict((r['label'], windows[r['label']]) for r in over)), rec


def place_windows(spec, joints, by_child, shift):
    """EXO-672 (EXO-608 item 6, redone): where a joint's URDF range is over the 330 deg the
    module can stop (the cap itself is an owner decision, EXO-530, left as it is), its window
    of travel is PLACED, before the search, where the STOP-ONLY bound of rule 4 is highest:
    the share of the robot's flange poses (`rangegate.kinematic_coverage`, the coverage
    configurations) that some configuration inside every window reaches, other inverse
    kinematics branches included. All capped joints together, by coordinate rounds from the
    symmetric windows (the URDF midpoint, kept on a tie); a window always lies inside the
    URDF range (rule 3), a joint of a full turn or more anywhere round the turn. The device's
    own collisions do not enter (they depend on the links, solved after). Returns (spec with
    'stop_windows', record) or (spec, None) when no joint is capped."""
    import rangegate
    rows = _joint_rows(spec, joints, by_child, shift)
    capped = [r for r in rows if r['lower'] is not None and r['label'] in spec['limited']
              and r['upper'] - r['lower'] > g.max_limited_range() + 1e-9]
    if not capped:
        return spec, None
    tip = spec.get('mount_link') or spec.get('tip_link')
    pseudo = {'joints': rows, 'shift': shift, 'end_link': None, 'key': spec.get('key'),
              'urdf': spec['urdf'], 'order': [r['label'] for r in rows],
              'names': dict((r['label'], r['name']) for r in rows)}
    if tip:
        _R, t_tip = link_world_frame(tip, joints, by_child)
        pseudo['end_link'] = {'end_mount': {'t': [v * 1000.0 for v in t_tip]}}
    span = g.max_limited_range()
    turn = 2.0 * math.pi
    windows = dict((r['label'], rangegate._device_range(r)) for r in rows)
    sym = dict(windows)

    def starts(r):
        lo, hi = r['lower'], r['upper']
        s_mid = (lo + hi - span) / 2.0
        free = hi - lo - span
        out = []
        if free >= turn - 1e-9:
            m = int(round(360.0 / WEDGE_STEP_DEG))
            for i in range(m):
                s0 = s_mid + turn * i / m
                s0 -= turn * math.floor((s0 - lo) / turn + 1e-12)
                if s0 <= hi - span + 1e-9:
                    out.append(s0)
        else:
            k = max(1, int(math.ceil(math.degrees(free) / WEDGE_SLACK_STEP_DEG)))
            out = [lo + free * i / k for i in range(k + 1)]
        return [s for s in out if abs(s - s_mid) > 1e-9]

    def kin(w):
        add_work(WORK_KIN_COV * rangegate.COV_SAMPLES)
        return rangegate.kinematic_coverage(pseudo, w)
    base = kin(windows)
    best = base
    for _round in range(WEDGE_ROUNDS):
        moved = False
        for r in capped:
            lab = r['label']
            for s0 in starts(r):
                check_deadline()
                if abs(s0 - windows[lab][0]) < 1e-9:
                    continue
                trial = dict(windows)
                trial[lab] = (s0, s0 + span)
                cv = kin(trial)
                if cv > best + 1e-9:
                    best, windows, moved = cv, trial, True
        if not moved:
            break
    rec = {'stop_only_symmetric': base, 'stop_only_placed': best,
           'samples': rangegate.COV_SAMPLES,
           'joints': [{'joint': r['label'],
                       'window_deg': [math.degrees(windows[r['label']][0]),
                                      math.degrees(windows[r['label']][1])],
                       'symmetric_deg': [math.degrees(sym[r['label']][0]),
                                         math.degrees(sym[r['label']][1])]} for r in capped]}
    if best <= base + 1e-9:
        return spec, rec
    return dict(spec, stop_windows=dict((r['label'], windows[r['label']]) for r in capped)), rec


def place_wedges(spec, combo, plan, steps=12):
    """EXO-608 (item 6): where a joint's URDF range is over what the module can stop (330 deg,
    an owner decision left as it is), its window of travel is PLACED where the pose coverage
    is highest instead of on the URDF midpoint: `steps` positions across the range (for a
    full turn or more, around the turn), screened on `rangegate.coverage`'s configurations
    one joint at a time. Returns (spec with 'stop_windows', record)."""
    import rangegate
    windows, rec = dict(spec.get('stop_windows') or {}), []
    cur = dict(plan)
    cur['stops'] = dict((k, dict(v)) for k, v in plan['stops'].items())
    for j in plan['joints']:
        lab, lo, hi = j['label'], j.get('lower'), j.get('upper')
        if lo is None or lab not in cur['stops'] or hi - lo <= g.max_limited_range() + 1e-9:
            continue
        span = g.max_limited_range()
        if hi - lo >= 2.0 * math.pi:
            starts = [lo + 2.0 * math.pi * i / steps for i in range(steps)]
        else:
            starts = [lo + (hi - lo - span) * i / (steps - 1) for i in range(steps)]
        best = None
        for s0 in starts:
            check_deadline()
            cur['stops'][lab]['window'] = (s0, s0 + span)
            cv, _st = rangegate.coverage(cur, n=rangegate.COV_SCREEN)
            mid_off = abs((s0 + span / 2.0) - (lo + hi) / 2.0)
            if best is None or (cv, -mid_off) > (best[0], -best[2]):
                best = (cv, s0, mid_off)
        cur['stops'][lab]['window'] = (best[1], best[1] + span)
        windows[lab] = (best[1], best[1] + span)
        rec.append({'joint': lab, 'window_deg': [math.degrees(best[1]),
                                                 math.degrees(best[1] + span)],
                    'coverage_screen': best[0]})
    return dict(spec, stop_windows=windows), rec


EARLY_STOP_COV = 0.99    # EXO-672: the search stops at the first plan with every part, nothing
                         # touching at home and this device coverage on the screening set
GATE_RESERVE = 0.15      # EXO-608: the share of plan_arm's budget kept for the final coverage
                         # and range gate, which run INSIDE the budget


def end_link_planned(E):
    """EXO-916 1: an end link that is built AND carries the tool interface the corpus gives
    (a refused flange pattern leaves a blank face: rule 2c fails)."""
    return E is not None and not E.get('refused') and not E.get('flange_refused')


def plan_status(plan):
    """EXO-608: (status, refused, joints_without_stop). 'complete' only when every link and
    the end link planned and every limited joint has a stop on a planned carrier (a joint
    without limits counts when an index mark gives its zero). EXO-916 1: an end link whose
    corpus flange could not be drilled is refused here (named with the flange)."""
    refused = [L['name'] for L in plan['links'] if L['route'] is None]
    E = plan.get('end_link')
    if E is not None and E.get('refused'):
        refused.append(E['name'])
    elif E is not None and E.get('flange_refused'):
        refused.append('%s (its flange pattern)' % E['name'])
    carriers = set(L['a'] for L in plan['links'] if L['route'] is not None)
    if E is not None and not E.get('refused'):
        carriers.add(E['a'])
    # EXO-916 3: a joint without a stop (continuous) needs the index notch on its carrier
    notched = set(L['a'] for L in plan['links'] if L['route'] is not None and L.get('index'))
    if E is not None and not E.get('refused') and E.get('index'):
        notched.add(E['a'])
    nostop = [j['label'] for j in plan['joints']
              if j['label'] not in carriers or (not plan['stops'].get(j['label'])
                                                 and j['label'] not in notched)]
    return ('complete' if not refused and not nostop else 'partial'), refused, nostop


def plan_arm(spec, rep=None, gate=True, budget_s=None, improve=True):
    """THE ENTRY POINT for planning one arm from a spec, without Fusion (EXO-526; any-time
    since EXO-578; EXO-608: honest, monotone, budgeted by work).

    `budget_s` is counted in WORK units (about CPU seconds on the reference laptop, see
    WORK_*), so the same budget returns the same plan anywhere. The schedule is FIXED and a
    budget only cuts it short; every plan evaluated on the way is kept and the best by
    `plan_rank` is returned, so more budget never returns a worse plan:

      1. one sign combination (the first) is solved IN FULL (`solve_axis_signs`: slides against
         the routes, flatten slides), whatever the budget - never nothing - then improved by
         pose coverage (`rangegate.coverage_repair`; improvements found when the budget ends
         are kept);
      2. every combination gets a quick answer (body-only slides, one sizing pass), in order;
      3. the others are solved in full and improved, in the quick ranking's order;
      4. the last GATE_RESERVE of the budget: the best plan's pose coverage and range gate
         (the gate stops at the budget and says so).

    The returned plan is NOT necessarily complete: `plan['status']` is 'complete' only when
    every link and the end link planned and every limited joint has a stop (`plan_status`),
    with `plan['refused']` and `plan['joints_without_stop']` naming what is missing; `search`
    records the work done (finished: every combination solved in full and improved).
    A spec with planner 'legacy' (G1, Luna) is refused."""
    if spec.get('planner') == 'legacy':
        raise ValueError('%s is planned by the frozen legacy planner (legacy_g1luna, through '
                         'BuildArmGen.build_arm), not by plan_arm' % spec.get('key'))
    import rangegate
    rep = rep or (lambda line: None)
    # EXO-672: every memo starts empty, so a plan depends on its spec and budget only, not on
    # what the process planned before (a memo hit costs no work units)
    _ROUTE_MEMO.clear()
    _pairgen()._MEMO.clear()
    rangegate._IK_CACHE.clear()
    rangegate._TARGETS.clear()
    c0, w0 = time.process_time(), WORK[0]
    counts0 = dict(WORK_COUNTS)
    deadline = None if budget_s is None else w0 + budget_s
    search_deadline = None if budget_s is None else w0 + budget_s * (1.0 - GATE_RESERVE)
    joints, by_child = g.parse_urdf(spec['urdf'])
    origin, _a = g.joint_world_pose(spec['origin_at'], joints, by_child)
    off = spec.get('offset', (0.0, 0.0, 0.0))
    shift = [origin[i] - off[i] for i in range(3)]
    links = spec_links(spec)
    order = [j['label'] for j in spec_joints(spec)]
    _seed, _labels, table = seed_frames(spec, joints, by_child, shift)
    free = sorted(lab for lab, f in table.items() if f['solved'])
    n = 2 ** len(free)
    search = {'budget_s': budget_s, 'budget_unit': 'work (see sweepgen.WORK_*)',
              'combos_total': n, 'quick': [], 'full': [], 'improved': [],
              'stopped_by_budget': False, 'phase_cpu_s': {}, 'phase_work': {}}
    # EXO-672: the capped joints' windows are placed first, on the stop-only bound (other
    # inverse kinematics branches included), and every combination is solved with them
    _DEADLINE[0] = search_deadline
    spec0 = spec
    try:
        if WINDOW_PLACE:
            spec, search['wedges'] = place_windows(spec, joints, by_child, shift)
        elif STOP_CHOOSER == 'load_and_coverage':
            spec, search['wedges'] = choose_stops(spec, joints, by_child, shift)
        else:
            spec, search['wedges'] = choose_travels(spec, joints, by_child, shift)
    except BudgetExceeded:
        search['wedges'] = {'stopped': 'budget: the symmetric windows are kept'}
    finally:
        _DEADLINE[0] = None
    search['phase_work']['windows'] = WORK[0] - w0
    search['phase_cpu_s']['windows'] = time.process_time() - c0
    best = [None]          # (key, plan, rows, k, source)

    def combo_of(k):
        return dict((lab, 1 if (k >> i) & 1 == 0 else -1) for i, lab in enumerate(free))

    def consider(plan, rows, k, source):
        key = tuple(plan_rank(plan, k)[:-1]) + (k,)
        if best[0] is None or key < best[0][0]:
            best[0] = (key, plan, rows, k, source)
        return key

    def full_and_improve(k, solve_cut, improve_cut):
        """One combination in full (cut at `solve_cut`), then improved (cut at `improve_cut`,
        keeping what it found); returns False when the budget cut either."""
        _DEADLINE[0] = solve_cut
        try:
            _f, combo, slides, rows = solve_axis_signs(spec, joints, by_child, shift, links,
                                                       table, lambda line: None, order,
                                                       only=[k], scores=[])
        except BudgetExceeded:
            _DEADLINE[0] = None
            return False
        plan = plan_at(spec, combo, slides)
        search['full'].append([k, list(consider(plan, rows, k, 'full'))])
        _DEADLINE[0] = improve_cut
        try:
            p2 = setback(spec, combo, slides, plan)
        except BudgetExceeded:
            p2 = None
        _DEADLINE[0] = None
        if p2 is not None:
            plan, slides = p2, p2['slides']
            search.setdefault('setback', []).append([k, slides.get(order[-1])])
            consider(plan, rows, k, 'setback')
        starts = [(plan, rows, 'improved')]
        # EXO-966: the end at the face. When the solve put the last module FACE_PIN_MM or
        # more behind where its end link holds the tool face (a tall mount block) AND the
        # plan meets itself at the reference pose, the combination is solved again with that
        # module held at the face and the others sliding; both answers are improved, each on
        # its share of the budget, and ranked
        smax_ = end_slide_max(spec, joints, by_child, axis_signs_of(spec, combo, table)) or {}
        last_ = order[-1]
        home_ = None
        if (FACE_PIN and last_ in smax_
                and plan['slides'].get(last_, 0.0) < smax_[last_] - FACE_PIN_MM
                and rangegate.plan_complete(plan)):
            home_ = rangegate.rest_contacts(plan)[0]
        if home_:
            _DEADLINE[0] = improve_cut
            try:
                _f, _c, slF, rowsF = solve_axis_signs(spec, joints, by_child, shift, links,
                                                      table, lambda line: None, order,
                                                      only=[k], scores=[], fixed=(last_,))
                pF = plan_at(spec, combo, slF)
                search.setdefault('face_pin', []).append(
                    [k, plan['slides'].get(last_), len(home_), slF.get(last_),
                     list(consider(pF, rowsF, k, 'face'))])
                # EXO-966: improved only when every part builds at the face; a part refused
                # there (the setback was what built it: Koch v1.1's end link) is ranked and left,
                # so the set-back answer keeps the whole improvement budget
                if rangegate.plan_complete(pF):
                    starts.append((pF, rowsF, 'face improved'))
            except BudgetExceeded:
                pass
            finally:
                _DEADLINE[0] = None
        if improve:
            def make_variant(cur, name, vk, sl=None, combo=combo):
                # EXO-916 5: a plan at these slides with one link's shape changed (or none)
                var = dict(cur.get('route_variants') or {})
                if name is not None:
                    var[name] = vk
                return plan_at(dict(spec, route_variants=var), combo,
                               cur['slides'] if sl is None else sl)
            stopped = None
            for i_, (p0, rows0, src) in enumerate(starts):
                cut = improve_cut
                if improve_cut is not None and i_ < len(starts) - 1:
                    cut = WORK[0] + (improve_cut - WORK[0]) / float(len(starts) - i_)
                _DEADLINE[0] = cut
                try:
                    plan2, imp = rangegate.coverage_repair(
                        lambda sl: plan_at(spec, combo, sl), p0, rep=rep, slide_max=smax_,
                        make_variant=make_variant)
                finally:
                    _DEADLINE[0] = None
                if imp.get('rounds'):
                    search['improved'].append([k, list(consider(plan2, rows0 + imp.get('rows', []),
                                                                k, src)),
                                               imp.get('stopped')])
                stopped = imp.get('stopped')
            if stopped == 'budget':
                return False
        _DEADLINE[0] = None
        return True
    # 1. the first combination in full - never nothing
    done = set()
    w0f, c0f = WORK[0], time.process_time()
    if not full_and_improve(0, None, search_deadline):
        search['stopped_by_budget'] = True
    done.add(0)
    search['phase_work']['first_full'] = WORK[0] - w0f
    search['phase_cpu_s']['first_full'] = time.process_time() - c0f
    c1 = time.process_time()
    # 2. quick answers for every combination
    quick = []
    w1 = WORK[0]
    for k in range(n):
        if search_deadline is not None and WORK[0] > search_deadline:
            search['stopped_by_budget'] = True
            break
        qkey, sl, qplan = quick_answer(spec, joints, by_child, shift, table, combo_of(k))
        qkey = tuple(qkey[:-1]) + (k,)
        quick.append((qkey, k))
        search['quick'].append([k, list(qkey)])
        consider(qplan, [], k, 'quick')
    search['phase_work']['quick'] = WORK[0] - w1
    search['phase_cpu_s']['quick'] = time.process_time() - c1
    c2 = time.process_time()
    # 3. the others in full, in the quick ranking's order
    w2 = WORK[0]
    if not search['stopped_by_budget']:
        for _qk, k in sorted(quick):
            if k in done:
                continue
            if search_deadline is not None and WORK[0] > search_deadline:
                search['stopped_by_budget'] = True
                break
            bk = best[0][0]
            if (-bk[0] == len(links) + (1 if spec.get('tip_link') else 0) and bk[1] == 0
                    and -bk[2] >= EARLY_STOP_COV):
                # EXO-672 (Fable): every part planned, nothing touching at home, the device
                # covering EARLY_STOP_COV of the screening set: the search stops here
                search['early_stop'] = ('combination %d: every part, nothing at home, device '
                                        'coverage %.3f' % (best[0][3], -bk[2]))
                break
            if not full_and_improve(k, search_deadline, search_deadline):
                search['stopped_by_budget'] = True
                break
            done.add(k)
    search['phase_work']['full'] = WORK[0] - w2
    search['phase_cpu_s']['full'] = time.process_time() - c2
    # EXO-672 (Codex, EXO-734): the windows were placed before any link existed; the best
    # answer is judged again with the symmetric windows, and the better of the two is kept
    if WINDOW_PLACE and spec is not spec0 and best[0] is not None:
        # (not after choose_travels: its narrower travels are chosen for stronger blocks at a
        # stop-only cost under TRAVEL_TOL, and the full travels would win on coverage alone)
        _key, bplan, brows, bk, _src = best[0]
        consider(plan_at(spec0, bplan['combo'], bplan['slides']), brows, bk, 'symmetric_windows')
    search['finished'] = len(done) == n and not search['stopped_by_budget']
    key, plan, rows, k, source = best[0]
    search['taken_k'], search['taken_from'], search['taken_key'] = k, source, list(key)
    # EXO-916 2: the strongest stop lane that fits, screened over the whole range
    if STOP_CHOOSER == 'load_and_coverage' and spec.get('stop_load_sized'):
        w4, c4 = WORK[0], time.process_time()
        _DEADLINE[0] = deadline
        try:
            plan, spec, search['lanes'] = upgrade_lanes(spec, plan)
        except BudgetExceeded:
            search['lanes'] = 'stopped by the budget: the searched lanes are kept'
        finally:
            _DEADLINE[0] = None
        search['phase_work']['lanes'] = WORK[0] - w4
        search['phase_cpu_s']['lanes'] = time.process_time() - c4
    plan['stop_lanes'] = dict(spec.get('stop_lanes') or {})
    plan['slide_rows'] = rows
    # 4. the reserve: coverage and gate of the plan returned, inside the budget
    w3, c3 = WORK[0], time.process_time()
    _DEADLINE[0] = deadline
    try:
        home, tool = rangegate.rest_contacts(plan)
        plan['home_contacts'], plan['tool_contacts'] = home, tool
        plan['face_blocked'] = rangegate.face_blocked(plan)
        plan['ledger'] = rangegate.ledger(plan) if rangegate.plan_complete(plan) else None
        if plan['ledger'] is not None:
            plan['ledger']['robot_self_share'] = rangegate.robot_self_share(plan)
        # EXO-916 1: whether the robot self-collision filter was on, and why (never silent)
        import robotself
        plan['robot_model'] = robotself.status_of(plan)
        if plan['ledger'] is not None:
            plan['ledger']['robot_model'] = plan['robot_model']
        plan['stop_strength'] = stop_strength(plan)
        cov, st = rangegate.coverage(plan)
        plan['coverage'] = {'share': cov, 'stats': st,
                            'share_device': st.get('share_device', 0.0),
                            'what': 'robot configurations inside the URDF limits whose flange '
                                    'pose the device takes - the same joints modulo a turn, '
                                    'else another inverse kinematics branch, inside its stops '
                                    '- with nothing touching but the stops (rangegate.coverage);'
                                    ' share with the tool box on the mount, share_device '
                                    'without it; 0 for an incomplete plan'}
        if gate:
            plan['range'] = rangegate.range_gate(plan)
    finally:
        _DEADLINE[0] = None
    search['phase_work']['gate'] = WORK[0] - w3
    search['phase_cpu_s']['gate'] = time.process_time() - c3
    search['cpu_s'] = time.process_time() - c0
    search['work'] = WORK[0] - w0
    search['work_counts'] = dict((k, v - counts0.get(k, 0)) for k, v in WORK_COUNTS.items()
                                 if v != counts0.get(k, 0))
    plan['search'] = search
    plan['status'], plan['refused'], plan['joints_without_stop'] = plan_status(plan)
    return plan


def pad_ear_for(st, pad_r):
    """EXO-966: the stop's pad ear on a part whose pad is `pad_r`, or None where that pad
    already covers the block (an end link's pad grown for a large tool face: the ear would
    carry no overhang, and a record of one is read as invalid)."""
    ear = st.get('stop_pad_ear')
    if ear and (st.get('stop_r_out') or 0.0) <= pad_r + 1e-9:
        return None
    return ear


PLAN_DATA_FORMAT = 'exo-gen-v2-plan/1'


def _jf(x):
    """JSON-safe copy: tuples to lists, floats finite, anything else unchanged."""
    if isinstance(x, (list, tuple)):
        return [_jf(v) for v in x]
    if isinstance(x, dict):
        return dict((str(k), _jf(v)) for k, v in x.items())
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    return x


def plan_data(plan):
    """EXO-578, item 7: a plan as PLAIN DATA - dicts, lists, numbers, strings, nothing else
    (json.dumps takes it as is). World = the URDF root frame at q = 0, mm and deg unless a key
    says otherwise. Fields:

      format, key, urdf, arm_joints, search (plan_arm's any-time record), coverage {share,
        samples, touching}, interference (contact pairs at the reference pose: static
        interference between any two bodies), range (the range gate: per joint free / lost /
        witnesses, information only), reference_pose_deg;
      modules [{label, joint, axis_sign, slide, spin, R (columns = module X Y Z), t,
        stop_carrier (the link or end link carrying its stop, None if none),
        zero_reference ('the lower stop contact of <carrier>' or None)}];
      links [{name, a, b, status 'planned' | 'refused', reason, solver 'square' | 'general',
        attach, family, centre_line [{type 'line' | 'arc', p0, p1, (pm, c, r for an arc),
        n0, n1 (section depth axis, the swept section's own), roll_rad [r0, r1]}],
        section {width, thickness}, pad {r, z [0, T], frame 'module a'}, stop_block
        {centre_deg, half_deg, r_in, r_out, z, frame 'module a at q = 0'} or None,
        plate {R, origin, z [free, mating], outline_xy (plate frame)}, rings_min, web_min,
        length}];
      end_link {name, a, joint, status, reason, frame_a {R, t}, pad, stop_block,
        mount {outline_xy, pieces_xy, z [pad top, face], frame 'module a'}} or None;
      end_mount {joint, link, R, t, face_normal, pattern, pattern_why, carrier} or None:
        the frame the end mount face holds (the robot's tool flange);
      EXO-608: status 'complete' | 'partial', refused [names], joints_without_stop [labels],
        stop_windows_deg {label: [lo, hi]} (where a capped joint's travel was placed), and in
        end_link: mount.holes / pin / pattern / clocking_deg / channels, rings, index (the
        zero reference of a joint with no stop), outward, tool {size, corners}."""
    shift = plan['shift']
    out = {'format': PLAN_DATA_FORMAT, 'key': plan.get('key'), 'urdf': plan.get('urdf'),
           'units': 'mm and deg unless a key says otherwise',
           'world': 'the URDF root frame at q = 0',
           'arm_joints': [plan['names'][lab] for lab in plan['order']]}

    def wt(lab):
        R, t = plan['frames'][lab]
        return [(t[i] + shift[i]) * 1000.0 for i in range(3)]
    carriers = {}
    for L in plan['links']:
        if L['route'] is not None and plan['stops'].get(L['a']):
            carriers[L['a']] = L['name']
    E = plan.get('end_link')
    if E is not None and not E.get('refused') and E.get('stop'):
        carriers[E['a']] = E['name']
    notched = dict((L['a'], L['name']) for L in plan['links']
                   if L['route'] is not None and L.get('index'))
    if E is not None and not E.get('refused') and E.get('index'):
        notched[E['a']] = E['name']

    def jstop(lab):
        # EXO-672: the stator's own joint stop, per module (its arc is per joint now)
        st_ = plan['stops'].get(lab) or {}
        a_ = st_.get('joint_stop_arc', g.JOINT_STOP_ARC)
        mid = math.degrees(g.JOINT_STOP_MID)
        return {'centre_deg': mid, 'arc_deg': math.degrees(a_),
                'lo_deg': mid - math.degrees(a_) / 2.0, 'hi_deg': mid + math.degrees(a_) / 2.0,
                'r_in': st_.get('joint_stop_r_in', g.JOINT_STOP_R_IN),
                'r_out': st_.get('joint_stop_r_out', g.MODULE_R),
                'shape': st_.get('stop_shape', 'plain'), 'z': list(g.JOINT_STOP_Z),
                # EXO-916 2: the lane, and a lug's buttress down the stator wall (a part of
                # the printed stator the checker does not read yet)
                'lane_r_out': st_.get('stop_lane'), 'buttress': st_.get('joint_stop_buttress'),
                'frame': 'module (stator side), at q = 0'}
    out['modules'] = [{'label': lab, 'joint': plan['names'][lab],
                       'joint_stop': jstop(lab),
                       'axis_sign': plan['signs'][lab],
                       'slide': float(plan['slides'].get(lab, 0.0)),
                       'spin': plan['spins'].get(lab),
                       'R': [list(r) for r in plan['frames'][lab][0]], 't': wt(lab),
                       'stop_carrier': carriers.get(lab),
                       'zero_reference': ('the lower stop contact of %s' % carriers[lab])
                       if lab in carriers else
                       ('the index notch of %s' % notched[lab]) if lab in notched else None}
                      for lab in plan['order']]
    links = []
    for L in plan['links']:
        row = {'name': L['name'], 'a': L['a'], 'b': L['b'], 'pad_r': L['pad_r'],
               'width': L['width']}
        r = L['route']
        if r is None:
            row.update(status='refused', reason=L.get('refused'))
            links.append(row)
            continue
        RA = plan['frames'][L['a']][0]
        tA = wt(L['a'])
        u, w = r['u'], r['w']

        def a_of(p):
            return [u[i] * p[0] + w[i] * p[1] + (p[2] if i == 2 else 0.0) for i in range(3)]

        def w_pt(pa):
            return [sum(RA[i][k] * pa[k] for k in range(3)) + tA[i] for i in range(3)]

        def w_dir(da):
            return [sum(RA[i][k] * da[k] for k in range(3)) for i in range(3)]
        rolls = r.get('roll') or [(0.0, 0.0)] * len(r['path'])
        cl = []
        for sg, rl in zip(r['path'], rolls):
            P = _pairgen()
            n0 = P.rolled_frame(sg, sg[1], rl)[1]
            pe = sg[2] if sg[0] == 'line' else sg[3]
            n1 = P.rolled_frame(sg, pe, rl)[1]
            seg = {'type': sg[0], 'p0': w_pt(a_of(sg[1])), 'p1': w_pt(a_of(pe)),
                   'n0': w_dir(a_of(n0)), 'n1': w_dir(a_of(n1)),
                   'roll_rad': [float(rl[0]), float(rl[1])]}
            if sg[0] == 'arc':
                seg.update(pm=w_pt(a_of(sg[2])), c=w_pt(a_of(sg[4])), r=sg[5])
            cl.append(seg)
        Rt = r.get('R_t') or r['R_b']
        plate_R = [[sum(RA[i][k] * Rt[k][j] for k in range(3)) for j in range(3)]
                   for i in range(3)]
        poly = []
        for sg in r['flange']:
            poly += [list(p) for p in g._seg_points(sg, 0.25)]
        st = plan['stops'].get(L['a'])
        rings = r.get('rings') or []
        row.update(status='planned', reason=None,
                   solver='general' if r.get('general') else 'square',
                   attach=r.get('attach', 'face'), family=r.get('family', r.get('landing')),
                   centre_line=cl, section={'width': r['width'], 'thickness': r['thickness']},
                   pad={'r': r['pad_r'], 'z': [0.0, max(g.PAD_T, g.ROTOR_PAD_T)],
                        'frame': 'module a'},
                   stop_block=None if not st else {
                       'centre_deg': st['stop_angle'], 'half_deg': st['stop_half'],
                       'r_in': st.get('stop_r_in', g.STOP_R_IN),
                       'r_out': st.get('stop_r_out') or r['pad_r'],
                       'shape': st.get('stop_shape', 'plain'), 'z': [-st['stop_h'], 0.0],
                       'pad_ear': pad_ear_for(st, r['pad_r']),
                       'frame': 'module a at q = 0'},
                   plate={'R': plate_R, 'origin': w_pt(r['numbers']['t_ab']),
                          'z': [g.STATOR_UNDERSIDE_Z - g.PAD_T, g.STATOR_UNDERSIDE_Z],
                          'outline_xy': poly},
                   rings_min=min([h['ring'] for h in rings] or [None]) if rings else None,
                   web_min=r.get('act_web_min'), length=path_length(r),
                   index=L.get('index'))
        links.append(row)
    out['links'] = links
    out['end_link'] = out['end_mount'] = None
    if E is not None:
        RA = plan['frames'][E['a']][0]
        st = E.get('stop')
        out['end_link'] = {
            'name': E['name'], 'a': E['a'], 'joint': E['joint'],
            'status': 'refused' if E['refused'] else 'planned', 'reason': E['refused'],
            'frame_a': {'R': [list(x) for x in RA], 't': wt(E['a'])},
            'pad': {'r': E['pad_r'], 'z': list(E['pad_z']), 'frame': 'module a'},
            'stop_block': None if not st else {
                'centre_deg': st['stop_angle'], 'half_deg': st['stop_half'],
                'r_in': st.get('stop_r_in', g.STOP_R_IN), 'r_out': st.get('stop_r_out') or E['pad_r'],
                'shape': st.get('stop_shape', 'plain'), 'z': [-st['stop_h'], 0.0],
                'pad_ear': pad_ear_for(st, E['pad_r']),
                'frame': 'module a at q = 0'},
            'mount': {'outline_xy': [list(p) for p in E['mount_ring']],
                      'pieces_xy': [[list(p) for p in pc] for pc in E['mount_pieces']],
                      'z': list(E['mount_z']), 'frame': 'module a',
                      # EXO-608: real holes on the face (x, y, r in module a, through the
                      # block), the dowel pin that clocks the tool, the channel turns
                      'holes': [dict({'x': x, 'y': y, 'r': r,
                                       'kind': '%s heat-set insert bore'
                                       % ((hi_ or {}).get('thread')
                                          or (E['pattern'] or {}).get('thread', ''))},
                                      **(dict(depth=hi_['insert_depth'],
                                              wall=hi_['insert_wall']) if hi_ else {}))
                                for (x, y, r), hi_ in zip(
                                    E.get('holes') or [],
                                    (E.get('hole_inserts') or []) + [None] * len(
                                        E.get('holes') or []))],
                      # EXO-916 4: one piece or pad and cup; the register (a recess cut into
                      # the face or a boss on it); the cup with its screws, pad inserts,
                      # pockets, dowel and assembly order; what is not built and why
                      'kind': E.get('mount_kind', 'channels'), 'register': E.get('register'),
                      'bore': E.get('bore'),
                      'second_body': None if not E.get('cup') else dict(
                          (k_, v_) for k_, v_ in E['cup'].items()
                          if k_ not in ('ring', 'pieces')),
                      'pin_depth': E.get('pin_depth'), 'tool_kind': E.get('tool_kind'),
                      'pin_holes': E.get('pin_holes'),
                      'tool_notes': E.get('tool_notes'), 'face_frame': E.get('face_frame'),
                      'pin': None if not E.get('pin') else {
                          'x': E['pin'][0][0], 'y': E['pin'][0][1], 'r': E['pin'][0][2],
                          'iso_place': E.get('pin_iso'),
                          'offset_deg': E['pin'][1]},
                      'pattern': None if not E.get('pattern') else {
                          k: E['pattern'][k] for k in ('text', 'pcd', 'n', 'thread')},
                      'clocking_deg': E.get('clocking_deg'),
                      'channels': E.get('channels')},
            'rings': E.get('rings'), 'index': E.get('index'),
            'pin_direction_a': E.get('pin_direction_a'), 'flange_source': E.get('flange_source'),
            'flange_refused': E.get('flange_refused'),
            'outward': E.get('outward'), 'outward_why': E.get('outward_why')}
        if not E['refused']:
            em = E['end_mount']
            out['end_mount'] = {'joint': em['joint'], 'link': em['link'], 'R': em['R'],
                                't': em['t'], 'face_normal': em['face_normal_world'],
                                'pattern': em['pattern'], 'pattern_why': em['pattern_why'],
                                'carrier': E['name']}
    rg = plan.get('range')
    out['range'] = None if rg is None else _jf(rg)
    # EXO-672: the device's own contacts only; the tool box's are `tool_contacts`
    out['interference'] = None if rg is None else _jf(
        [p for p in rg.get('home') or [] if not any(x.endswith('.tool') for x in p)])
    out['tool_contacts'] = _jf(plan.get('tool_contacts'))
    out['face_blocked'] = _jf(plan.get('face_blocked'))
    out['ledger'] = _jf(plan.get('ledger'))
    out['robot_model'] = _jf(plan.get('robot_model'))
    out['stop_strength'] = _jf(plan.get('stop_strength') or stop_strength(plan))
    out['reference_pose_deg'] = None if rg is None else _jf(rg.get('reference_deg'))
    cov = plan.get('coverage')
    out['coverage'] = None if cov is None else {
        'share': cov['share'], 'samples': cov['stats']['samples'],
        'touching': _jf(cov['stats']['touching']), 'what': cov['what'],
        'share_device': cov['stats'].get('share_device'),
        'branch': cov['stats'].get('branch'),
        'outside_stops': cov['stats'].get('outside_stops')}
    out['search'] = _jf(plan.get('search'))
    # EXO-608: the top-level verdict of the plan itself
    st, refused, nostop = plan_status(plan)
    out['status'], out['refused'], out['joints_without_stop'] = st, refused, nostop
    out['stop_windows_deg'] = dict((lab, [math.degrees(v['window'][0]), math.degrees(v['window'][1])])
                                   for lab, v in plan['stops'].items() if v.get('window'))
    if out.get('end_link') is not None and E is not None:
        out['end_link']['tool'] = None if not E.get('tool') else {
            'size': E['tool']['size'], 'corners': [list(c) for c in E['tool']['corners']],
            'frame': 'module a', 'why': E['tool']['why']}
    return _jf(out)


def plan_robot(urdf, arm_joints, tip_link=None, key=None, budget_s=None, rep=None):
    """EXO-578, item 7: THE planning entry point for any arm - a URDF and its ordered revolute
    arm joints (and the tip link the end mount holds) in, the whole plan out as plain data
    (`plan_data`). No Fusion, no hand-written spec: `spec_from_urdf` builds it; `plan_arm`
    plans it any-time within `budget_s` CPU seconds."""
    spec = spec_from_urdf(urdf, list(arm_joints), tip_link=tip_link, key=key)
    return plan_data(plan_arm(spec, rep=rep, budget_s=budget_s))


def plan_at(spec, combo, slides, gate=False):
    """`plan_arm`'s dict for a GIVEN answer - the free axis signs `combo` {label: +/-1} and the
    `slides` {label: mm} - without solving for them (seconds, not minutes): the spins and every
    link's route are sized exactly as `plan_arm` sizes them (EXO-526). `slide_rows` is empty."""
    joints, by_child = g.parse_urdf(spec['urdf'])
    origin, _a = g.joint_world_pose(spec['origin_at'], joints, by_child)
    off = spec.get('offset', (0.0, 0.0, 0.0))
    shift = [origin[i] - off[i] for i in range(3)]
    links = spec_links(spec)
    order = [j['label'] for j in spec_joints(spec)]
    seed = seed_frames(spec, joints, by_child, shift, signs=combo, slides=slides)[0]
    signs, names = {}, {}
    for j in spec_joints(spec):
        t_w, ax = g.joint_world_pose(j['name'], joints, by_child)
        z = [seed[j['label']][0][i][2] for i in range(3)]
        signs[j['label']] = 1 if g.dot(z, ax) > 0 else -1
        names[j['label']] = j['name']
    jrows = _joint_rows(spec, joints, by_child, shift)
    stops = joint_stops(spec, joints, links, signs)
    plan = _plan_links({'key': spec.get('key'), 'urdf': spec['urdf'], 'order': order,
                        'names': names, 'shift': shift, 'signs': signs, 'joints': jrows,
                        'stops': stops, 'slide_rows': [], 'combo': dict(combo),
                        'route_variants': dict(spec.get('route_variants') or {})},
                       seed, links, slides)
    plan['end_link'] = end_link(spec, joints, by_child, shift, plan['frames'], signs, stops)
    # EXO-916 3: a link on the rotor of a joint without a stop carries its index notch
    for L in plan['links']:
        L['index'] = None
        if L['route'] is not None and L['a'] not in stops:
            ang = notch_angle(L['route'], L['pad_r'])
            L['index'] = None if ang is None else index_notch(
                ang, L['pad_r'], [0.0, max(g.PAD_T, g.ROTOR_PAD_T)])
    # EXO-916 2: a lug is never dropped for a contact at the reference pose alone (gen-v4's
    # fallback): its parts are in the bodies, so the search, the repair and `upgrade_lanes`
    # see what it touches over the whole range
    # EXO-672: the tool box no longer refuses the end link (EXO-608 did, and on Panda that
    # refused every placement: no plan was complete, coverage was 0 for all and the search
    # lost its signal). What it meets at the reference pose is ranked (`plan_rank`), repaired
    # (`rangegate.coverage_repair`) and reported (`plan_arm`: plan['tool_contacts']).
    if gate:
        import rangegate
        plan['range'] = rangegate.range_gate(plan)
    return plan


def _plan_links(base, seed, links, slides):
    """The spun frames and the routes of a plan at these seed frames and slides."""
    frames, spins = solve_spins(seed, links, stops=base['stops'],
                                variants=base.get('route_variants'))
    out = dict(base)
    out.update({'slides': dict(slides), 'frames': frames,
                'spins': dict((k, v.get('spin')) for k, v in spins.items()), 'links': []})
    for name, a, b, pad_r, width in links:
        R_ab, t_ab = g.relative_frame(frames[a][0], frames[a][1], frames[b][0], frames[b][1])
        row = {'name': name, 'a': a, 'b': b, 'pad_r': pad_r, 'width': width,
               'R_ab': R_ab, 't_ab': t_ab, 'route': None, 'refused': None}
        try:
            row['route'] = sweep_route(R_ab, t_ab, pad_r, width,
                                       variant=(base.get('route_variants') or {}).get(name, 0),
                                       **dict(base['stops'].get(a, {})))
        except ValueError as e:
            row['refused'] = str(e)
        out['links'].append(row)
    return out
