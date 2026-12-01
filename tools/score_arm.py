"""EXO-535: criteria v0, plan-level, for one arm.

Reads ONLY a plan dump written by `tools/plan_dump.py`, the arm's URDF and its corpus entry,
and writes one JSON scorecard and one table row. It shares no code with fusion_scripts/:
its URDF parser, forward kinematics, proxies, convex collision test and every check are its
own (stdlib Python only).

    python3 -I tools/score_arm.py --dump yam.plan.json --corpus arms/corpus.json --arm yam \
        --out yam.json [--timeout-s 4050]

CRITERIA v0 (owner approved, EXO-528), all judged on the PLAN, not on CAD or a print:
  1. Every link plans: no refusal, no crash, within the time budget; every planned link is one
     connected body that reaches both of its pads.
  2. Axes, encoder zero, end mount (three sub-checks): every module axis line on its URDF axis;
     a defined map from each encoder angle to the URDF angle; an end mount on the last rotor
     carrying the URDF tip frame.
  3. Every joint reaches its full URDF range with a stop at each limit (limits from the URDF
     through this file's own parser, never from the planner).
  4. Nothing touches through the joint ranges except the stops (own sampled sweep; a pass is
     "no collision found in N poses", never a certificate).
  5. Print and assembly: web >= 3.0, screw rings >= 2.0, bend radius rule, no plate or wall
     on a screw or its head. Bed fit (256 mm) is reported as information.
REPRODUCED only if all five pass.

Every tolerance, proxy, margin and sample count is a module constant below and is written
into each scorecard under `parameters`.
"""
import argparse
import hashlib
import json
import math
import os
import random
import sys
import time
import xml.etree.ElementTree as ET

FORMAT = 'exo-scorecard/1'
SCORER_VERSION = 'scorer-3'   # scorer-1: gen-v0 baseline of cd647a8; scorer-2: Codex audit EXO-579
                              # fixed; scorer-3: Fable audit EXO-580 fixed
CRITERIA = 'criteria-v0'

# ---------------- criteria constants (stated in every scorecard) ----------------
AXIS_ANG_TOL_RAD = 1e-6       # rule 2: module axis direction vs the URDF axis
AXIS_POS_TOL_MM = 1e-3        # rule 2: module origin off the URDF axis line
FK_CHECK_POSES = 25           # rule 2: random poses where exo and URDF axes are re-compared
STOP_TOL_DEG = 0.01           # rule 3: stop contact vs the URDF limit
STOP_ENGAGE_MIN_MM = 1.0      # rule 3: radial and axial overlap of the two stop blocks
CAP_DEG = 330.0               # rule 3: today's single-turn cap (reported class boundary)
HYPOTHETICAL_CAPS = (340.0, 350.0)
CONNECT_TOL_MM = 1e-3         # rule 1: consecutive centre line segments must meet
PLATE_SEAT_TOL_MM = 0.1       # rule 1: plate mating face vs stator underside at the inserts
MEAS_TOL_MM = 1e-6            # rule 5: numerical tolerance on every threshold
FLUSH_TOL_MM = 0.01           # rule 5: a ribbon face this close to a plate face lies in its plane
                              # (gen-v2 absorbs tilts of 7e-5 mm: an edge entry stays flush)
WEB_MIN_MM = 3.0              # rule 5
RING_MIN_MM = 2.0             # rule 5
BEND_R_MIN_MM = 15.0          # rule 5: centre line radius of any bend
BEND_WALL_MIN_MM = 5.0        # rule 5: radius left on the inside wall of any bend
SECTION_MIN_W_MM = 25.0       # rule 5: ribbon section at least this wide and ...
SECTION_MIN_T_MM = 7.8        # ... this thick: the smallest printed link body in
                              # .knuth/docs/exo-link.md (Link 23's 25 x 7.8 bar)
M3_HEAD_R = 2.75              # ISO 4762 M3 head O5.5 x 3.0 (.knuth/docs/exo-joint.md)
M3_HEAD_H = 3.0
INSERT_HEAD_CLEAR = 0.25      # rule 5: radial clearance asked round an insert screw head
BEDS = {'P1S': (256.0, 256.0, 256.0),   # information only: Bambu P1S
        'H2S': (340.0, 320.0, 340.0)}   # Bambu H2S (Bambu's H2S FAQ); --bed adds or replaces
SWEEP_MARGIN_DEG = 0.5        # rule 4: stay this far inside each limit
SINGLE_STEP_DEG = 2.0         # rule 4: one joint alone
PAIR_STEP_DEG = 10.0          # rule 4: neighbouring joints jointly, on a grid
RANDOM_POSES = 2000           # rule 4: whole-arm poses
RANDOM_SEED = 535
COLLISION_TOL_MM = 0.1        # rule 4/5: overlaps shallower than this are not counted
ARC_PIECE_DEG = 3.0           # proxy: a bend is boxes of at most this much turn
LINE_PIECE_MM = 40.0          # proxy: a straight is boxes of at most this length
SECTOR_PIECE_DEG = 10.0       # proxy: stop blocks are convex pieces of at most this arc
OUTLINE_TOL_MM = 0.05         # proxy: plate and pad outlines simplified to this
C_POSE_SAMPLES = 500          # coverage: rule 4 targets per batch; batches are added until the
C_POSE_MAX = 4000             # ... 95 % Wilson interval of C_pose_cf clears the pass mark, or this
C_POSE_Z = 1.96
C_POS_ROBOT_SAMPLES = 4000    # coverage: R shapes whose tool points make the C_pos voxels
C_POS_VOXEL_DIV = 40.0        # coverage: C_pos voxel edge = reach / this (EXO-549)
C_POS_IK_SEEDS = 3            # coverage: least squares seeds for a voxel not yet reached
C_DEVICE_SAMPLES = 60000      # coverage: G shapes (inside the stops and the URDF limits)
C_TASK_SAMPLES = 300          # coverage: R shapes inside the task region, by rejection
C_TASK_MAX_DRAWS = 60000
C_SEED = 5352
C_POSE_TOL_MM = 1.0           # coverage: same tip pose within this (EXO-549) ...
C_POSE_TOL_DEG = 0.5          # ... and this
C_IK_SEEDS = 20               # coverage: seeds per C_pose / C_task sample (EXO-549: 20)
C_IK_ITERS = 40               # coverage: damped least squares steps per seed
C_CF_TRIES = 40               # coverage: distinct witnesses checked for device collisions per target
C_IK_SEEDS2 = 20              # coverage: further seeds for a target still open
C_IK_ITERS2 = 80              # coverage: ... at this many steps
C_DEDUPE_DEG = 0.5            # coverage: witnesses this close (every joint) count once
C_PATH_STEP_DEG = 5.0         # coverage: a path from home is checked every this many degrees
C_ROADMAP_TRIES = 3           # coverage: ... from home or from this many nearest reached shapes
C_REACH_STEP_DEG = 0.25       # coverage: each joint turned from home in these steps until its two
                              # bodies touch (that contact depends on this joint alone)
C_HASH_MM = 20.0              # coverage: hash cell of the device tool points (search only)
C_ROT_SCALE_MM = 100.0        # coverage: orientation error weighted as this many mm per rad
PLA_G_CM3 = 1.24              # mass estimate, printed parts 100 % solid (upper bound)
XL330_G = 18.0                # mass estimate: ROBOTIS XL330 (datasheet, not measured here)
BEARING_G = 26.0              # mass estimate: 30 x 42 x 7 ball bearing (catalogue typical)
STATOR_CM3 = 25.6851          # .knuth/docs/exo-joint.md: stator after the 15 deg stop cut
BOTTOM_CM3 = 3.865869         # .knuth/docs/exo-joint.md: rotor bottom

# The module as documented (.knuth/docs/exo-joint.md); the dump's numbers are checked
# against these and every difference is listed on the scorecard.
DOC_MODULE = {
    'stator_r': 27.0, 'stator_z': [-24.5, -4.0],
    'actuator_box': {'x': [-10.0, 10.0], 'y': [-9.5, 24.5], 'z': [-36.5, -10.5]},
    'opening_margin': 0.1,
    'joint_stop': {'lo_deg': 168.00225 - 7.5, 'hi_deg': 168.00225 + 7.5, 'r_in': 21.05,
                   'r_out': 27.0, 'z': [-4.0, -0.4]},
    'link_stop': {'r_in': 20.0, 'z': [-3.6, 0.0]},
    'inserts': {'radius': 19.25, 'angles_deg': [0.0, 180.0, 270.0], 'hole_r': 1.6},
    'rotor_holes': {'radius': 11.0, 'angles_deg': [0.0, 90.0, 180.0, 270.0], 'hole_r': 1.6,
                    'cbore_r': 3.1, 'seat_z': 6.0},
    'rotor_pad_t': 8.0, 'plate_z': [-32.5, -24.5],
    'fused_top': {'disk_r': 18.0, 'disk_z': [-5.001, 0.0], 'journal_r': 15.05,
                  'journal_z': [-8.0, -5.001]},
}
# Not in the dump, from the same doc: the O13.8 centre hole through rotor pad and fused top,
# the r 8.0 underside recess (to z -5.4), the pad's outer face z 8.0.
DOC_BORE_R = 6.9
DOC_RECESS_R = 8.0
DOC_PAD_FACE_Z = 8.0
PAD_PIECE_DEG = 15.0          # proxy: the pad and the fused top are annular pieces of this arc


# ---------------- vectors and frames ----------------

def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    if n < 1e-15:
        raise ValueError('zero vector')
    return (a[0] / n, a[1] / n, a[2] / n)


def mv(R, v):
    return (R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2])


def mtv(R, v):
    return (R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2],
            R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2],
            R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2])


def mm(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))


def col(R, j):
    return (R[0][j], R[1][j], R[2][j])


def from_cols(x, y, z):
    return ((x[0], y[0], z[0]), (x[1], y[1], z[1]), (x[2], y[2], z[2]))


I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def rod(axis, ang):
    """Rotation matrix about a unit axis."""
    x, y, z = axis
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def rpy(r, p, y):
    """URDF rpy: R = Rz(y) Ry(p) Rx(r)."""
    return mm(mm(rod((0.0, 0.0, 1.0), y), rod((0.0, 1.0, 0.0), p)), rod((1.0, 0.0, 0.0), r))


def compose(A, B):
    """(R, t) o (R, t)."""
    return (mm(A[0], B[0]), add(mv(A[0], B[1]), A[1]))


def xf(T, p):
    return add(mv(T[0], p), T[1])


def rot_about_line(axis, point, ang):
    R = rod(axis, ang)
    return (R, sub(point, mv(R, point)))


def wrap180(a):
    a = math.fmod(a + 180.0, 360.0)
    if a < 0:
        a += 360.0
    return a - 180.0


# ---------------- URDF (own parser and forward kinematics, metres -> mm) ----------------

class Urdf(object):
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.joints, self.parent_joint = {}, {}
        for j in root.findall('joint'):
            o = j.find('origin')
            xyz, rr = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
            if o is not None:
                if o.get('xyz'):
                    xyz = tuple(float(v) * 1000.0 for v in o.get('xyz').split())
                if o.get('rpy'):
                    rr = tuple(float(v) for v in o.get('rpy').split())
            ax = j.find('axis')
            axis = (1.0, 0.0, 0.0)
            if ax is not None and ax.get('xyz'):
                v = tuple(float(x) for x in ax.get('xyz').split())
                axis = unit(v) if norm(v) > 1e-12 else (0.0, 0.0, 0.0)   # fixed joints
            lim = j.find('limit')
            lo = hi = None
            jtype = j.get('type')
            if jtype in ('revolute', 'prismatic') and lim is not None \
                    and lim.get('lower') is not None and lim.get('upper') is not None:
                lo, hi = float(lim.get('lower')), float(lim.get('upper'))
            name = j.get('name')
            child = j.find('child').get('link')
            self.joints[name] = {'name': name, 'type': jtype, 'xyz': xyz, 'rpy': rr,
                                 'axis': axis, 'lower': lo, 'upper': hi,
                                 'parent': j.find('parent').get('link'), 'child': child,
                                 'origin': (rpy(*rr), xyz)}
            self.parent_joint[child] = name
        self.links = dict((l.get('name'), l) for l in root.findall('link'))

    def chain(self, link):
        out = []
        while link in self.parent_joint:
            jn = self.parent_joint[link]
            out.append(jn)
            link = self.joints[jn]['parent']
        out.reverse()
        return out

    def joint_frame(self, name, q):
        """World frame of joint `name` (after its origin, before its own motion) at q
        {joint: rad}, and its world axis."""
        T = (I3, (0.0, 0.0, 0.0))
        for jn in self.chain(self.joints[name]['parent']):
            T = compose(T, self.joints[jn]['origin'])
            T = compose(T, self.motion(jn, q.get(jn, 0.0)))
        T = compose(T, self.joints[name]['origin'])
        return T, mv(T[0], self.joints[name]['axis'])

    def motion(self, jn, v):
        j = self.joints[jn]
        if j['type'] in ('revolute', 'continuous'):
            return (rod(j['axis'], v), (0.0, 0.0, 0.0))
        if j['type'] == 'prismatic':
            return (I3, mul(j['axis'], v * 1000.0))
        return (I3, (0.0, 0.0, 0.0))

    def link_frame(self, link, q):
        T = (I3, (0.0, 0.0, 0.0))
        for jn in self.chain(link):
            T = compose(T, self.joints[jn]['origin'])
            T = compose(T, self.motion(jn, q.get(jn, 0.0)))
        return T


# ---------------- convex proxies and GJK ----------------

class Prim(object):
    """A convex primitive: kind 'box' (half extents), 'cyl' (r, z0, z1, about local z),
    'prism' (convex CCW polygon, z0, z1) or 'sphere' (r); pose (R, t) in its body's home
    world frame. `ero` is the same primitive eroded by COLLISION_TOL_MM / 2, used for every
    collision test, so an overlap shallower than the tolerance is not counted."""
    __slots__ = ('kind', 'dims', 'R', 't', 'c', 'r', 'ero', 'part')

    def __init__(self, kind, dims, R, t, part=None, erode=True):
        self.kind, self.dims, self.R, self.t, self.part = kind, dims, R, t, part
        lc, lr = local_sphere(kind, dims)
        self.c, self.r = xf((R, t), lc), lr
        self.ero = None
        if erode:
            ed = erode_dims(kind, dims, COLLISION_TOL_MM / 2.0)
            if ed is not None:
                self.ero = Prim(kind, ed, R, t, part, erode=False)


def local_sphere(kind, d):
    if kind == 'box':
        return (0.0, 0.0, 0.0), norm(d)
    if kind == 'cyl':
        r, z0, z1 = d
        return (0.0, 0.0, (z0 + z1) / 2.0), math.hypot(r, (z1 - z0) / 2.0)
    if kind == 'prism':
        poly, z0, z1 = d
        cx = sum(p[0] for p in poly) / len(poly)
        cy = sum(p[1] for p in poly) / len(poly)
        rr = max(math.hypot(p[0] - cx, p[1] - cy) for p in poly)
        return (cx, cy, (z0 + z1) / 2.0), math.hypot(rr, (z1 - z0) / 2.0)
    if kind == 'sphere':
        return (0.0, 0.0, 0.0), d[0]
    if kind == 'hull':
        pts = d[0]
        c = mul((sum(p[0] for p in pts), sum(p[1] for p in pts), sum(p[2] for p in pts)),
                1.0 / len(pts))
        return c, max(norm(sub(p, c)) for p in pts)
    raise ValueError(kind)


def erode_dims(kind, d, e):
    if e <= 0:
        return d
    if kind == 'box':
        h = tuple(v - e for v in d)
        return h if min(h) > 0 else None
    if kind == 'cyl':
        r, z0, z1 = d
        return (r - e, z0 + e, z1 - e) if r > e and z1 - z0 > 2 * e else None
    if kind == 'sphere':
        return (d[0] - e,) if d[0] > e else None
    if kind == 'prism':
        poly, z0, z1 = d
        if z1 - z0 <= 2 * e:
            return None
        off = offset_convex(poly, e)
        return None if off is None else (off, z0 + e, z1 - e)
    if kind == 'hull':
        # approximate: every extreme point moved e toward the piece centroid
        c, _r = local_sphere('hull', d)
        out = []
        for p in d[0]:
            v = sub(p, c)
            n = norm(v)
            if n <= e:
                continue
            out.append(add(c, mul(v, (n - e) / n)))
        return (tuple(out),) if len(out) >= 4 else None
    raise ValueError(kind)


def offset_convex(poly, e):
    """Inward offset of a convex CCW polygon by e; None if it collapses."""
    n = len(poly)
    lines = []
    for i in range(n):
        p, q = poly[i], poly[(i + 1) % n]
        dx, dy = q[0] - p[0], q[1] - p[1]
        L = math.hypot(dx, dy)
        if L < 1e-12:
            continue
        nx, ny = -dy / L, dx / L                  # inward normal of a CCW polygon
        lines.append((nx, ny, nx * p[0] + ny * p[1] + e))
    out = []
    m = len(lines)
    for i in range(m):
        a1, b1, c1 = lines[i - 1]
        a2, b2, c2 = lines[i]
        det = a1 * b2 - a2 * b1
        if abs(det) < 1e-12:
            continue
        out.append(((c1 * b2 - c2 * b1) / det, (a1 * c2 - a2 * c1) / det))
    if len(out) < 3:
        return None
    # collapse test: every original constraint still satisfied and orientation kept
    area = poly_area(out)
    if area <= 1e-9:
        return None
    for (a, b, c) in lines:
        for p in out:
            if a * p[0] + b * p[1] < c - 1e-6:
                return None
    return out


def poly_area(poly):
    s = 0.0
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        s += x0 * y1 - x1 * y0
    return s / 2.0


def local_support(kind, d, v):
    if kind == 'box':
        return (d[0] if v[0] >= 0 else -d[0], d[1] if v[1] >= 0 else -d[1],
                d[2] if v[2] >= 0 else -d[2])
    if kind == 'cyl':
        r, z0, z1 = d
        rho = math.hypot(v[0], v[1])
        z = z1 if v[2] >= 0 else z0
        if rho < 1e-15:
            return (0.0, 0.0, z)
        return (r * v[0] / rho, r * v[1] / rho, z)
    if kind == 'prism':
        poly, z0, z1 = d
        best, bp = None, None
        for p in poly:
            s = p[0] * v[0] + p[1] * v[1]
            if best is None or s > best:
                best, bp = s, p
        return (bp[0], bp[1], z1 if v[2] >= 0 else z0)
    if kind == 'sphere':
        n = norm(v)
        if n < 1e-15:
            return (d[0], 0.0, 0.0)
        return mul(v, d[0] / n)
    if kind == 'hull':
        return max(d[0], key=lambda p: p[0] * v[0] + p[1] * v[1] + p[2] * v[2])
    raise ValueError(kind)


class Placed(object):
    """A primitive at a pose: world support function."""
    __slots__ = ('kind', 'dims', 'R', 't')

    def __init__(self, prim, T):
        self.kind, self.dims = prim.kind, prim.dims
        self.R = mm(T[0], prim.R)
        self.t = xf(T, prim.t)

    def support(self, v):
        return add(mv(self.R, local_support(self.kind, self.dims, mtv(self.R, v))), self.t)


def gjk(A, B, max_iter=80):
    """Boolean GJK: do the convex shapes A and B (with .support) overlap?"""
    d = sub(A.t, B.t)
    if dot(d, d) < 1e-18:
        d = (1.0, 0.0, 0.0)
    a = sub(A.support(d), B.support(mul(d, -1.0)))
    simplex = [a]
    d = mul(a, -1.0)
    for _ in range(max_iter):
        if dot(d, d) < 1e-20:
            return True
        a = sub(A.support(d), B.support(mul(d, -1.0)))
        if dot(a, d) < 0.0:
            return False
        simplex.append(a)
        hit, simplex, d = _do_simplex(simplex)
        if hit:
            return True
    return True                                   # undecided: counted as touching


def _do_simplex(s):
    if len(s) == 2:
        b, a = s
        ab, ao = sub(b, a), mul(a, -1.0)
        if dot(ab, ao) > 0:
            return False, [b, a], cross(cross(ab, ao), ab)
        return False, [a], ao
    if len(s) == 3:
        c, b, a = s
        ab, ac, ao = sub(b, a), sub(c, a), mul(a, -1.0)
        abc = cross(ab, ac)
        if dot(cross(abc, ac), ao) > 0:
            if dot(ac, ao) > 0:
                return False, [c, a], cross(cross(ac, ao), ac)
            return _do_simplex([b, a])
        if dot(cross(ab, abc), ao) > 0:
            return _do_simplex([b, a])
        if dot(abc, ao) > 0:
            return False, [c, b, a], abc
        return False, [b, c, a], mul(abc, -1.0)
    d, c, b, a = s
    ab, ac, ad, ao = sub(b, a), sub(c, a), sub(d, a), mul(a, -1.0)
    abc, acd, adb = cross(ab, ac), cross(ac, ad), cross(ad, ab)
    # orient the face normals outward (away from the opposite vertex)
    if dot(abc, ad) > 0:
        abc = mul(abc, -1.0)
    if dot(acd, ab) > 0:
        acd = mul(acd, -1.0)
    if dot(adb, ac) > 0:
        adb = mul(adb, -1.0)
    if dot(abc, ao) > 0:
        return _do_simplex([c, b, a])
    if dot(acd, ao) > 0:
        return _do_simplex([d, c, a])
    if dot(adb, ao) > 0:
        return _do_simplex([b, d, a])
    return True, s, (0.0, 0.0, 0.0)


def prims_overlap(pa, Ta, pb, Tb, eroded=True):
    a = pa.ero if eroded else pa
    b = pb.ero if eroded else pb
    if a is None or b is None:
        return False
    return gjk(Placed(a, Ta), Placed(b, Tb))


def overlap_depth(pa, Ta, pb, Tb):
    """Twice the uniform erosion at which two overlapping proxies separate, mm (bisection)."""
    lo, hi = 0.0, None
    for p in (pa, pb):
        k, d = p.kind, p.dims
        cap = {'box': lambda: min(d), 'cyl': lambda: min(d[0], (d[2] - d[1]) / 2.0),
               'sphere': lambda: d[0],
               'prism': lambda: min((d[2] - d[1]) / 2.0, inradius(d[0]))}[k]()
        hi = cap if hi is None else min(hi, cap)
    if not gjk(Placed(pa, Ta), Placed(pb, Tb)):
        return 0.0
    for _ in range(14):
        e = (lo + hi) / 2.0
        da, db = erode_dims(pa.kind, pa.dims, e), erode_dims(pb.kind, pb.dims, e)
        if da is None or db is None:
            hi = e
            continue
        A = Prim(pa.kind, da, pa.R, pa.t, erode=False)
        B = Prim(pb.kind, db, pb.R, pb.t, erode=False)
        if gjk(Placed(A, Ta), Placed(B, Tb)):
            lo = e
        else:
            hi = e
    return 2.0 * lo


def inradius(poly):
    cx = sum(p[0] for p in poly) / len(poly)
    cy = sum(p[1] for p in poly) / len(poly)
    best = None
    n = len(poly)
    for i in range(n):
        p, q = poly[i], poly[(i + 1) % n]
        L = math.hypot(q[0] - p[0], q[1] - p[1])
        if L < 1e-12:
            continue
        dist = abs((q[0] - p[0]) * (p[1] - cy) - (q[1] - p[1]) * (p[0] - cx)) / L
        best = dist if best is None else min(best, dist)
    return best or 0.0


# ---------------- 2D polygon tools (plate and pad outlines) ----------------

def simplify_ring(poly, tol):
    """Douglas-Peucker on a closed ring."""
    n = len(poly)
    if n <= 4:
        return list(poly)
    # split at the two points farthest apart (first and the farthest from it)
    i0 = 0
    i1 = max(range(n), key=lambda k: (poly[k][0] - poly[0][0]) ** 2
             + (poly[k][1] - poly[0][1]) ** 2)

    def dp(pts):
        if len(pts) <= 2:
            return list(pts)
        a, b = pts[0], pts[-1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        best, bi = -1.0, 0
        for k in range(1, len(pts) - 1):
            p = pts[k]
            if L < 1e-12:
                dd = math.hypot(p[0] - a[0], p[1] - a[1])
            else:
                dd = abs(dx * (a[1] - p[1]) - dy * (a[0] - p[0])) / L
            if dd > best:
                best, bi = dd, k
        if best <= tol:
            return [a, b]
        left = dp(pts[:bi + 1])
        right = dp(pts[bi:])
        return left[:-1] + right
    first = dp(poly[i0:i1 + 1])
    second = dp(poly[i1:] + [poly[0]])
    out = first[:-1] + second[:-1]
    # drop duplicates
    res = []
    for p in out:
        if not res or math.hypot(p[0] - res[-1][0], p[1] - res[-1][1]) > 1e-9:
            res.append(p)
    return res


def ensure_ccw(poly):
    return list(poly) if poly_area(poly) > 0 else list(reversed(poly))


def _is_convex_ccw(poly):
    n = len(poly)
    for i in range(n):
        a, b, c = poly[i - 1], poly[i], poly[(i + 1) % n]
        if (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) < -1e-9:
            return False
    return True


def _point_in_tri(p, a, b, c):
    def s(p1, p2, p3):
        return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])
    d1, d2, d3 = s(p, a, b), s(p, b, c), s(p, c, a)
    neg = d1 < -1e-12 or d2 < -1e-12 or d3 < -1e-12
    pos = d1 > 1e-12 or d2 > 1e-12 or d3 > 1e-12
    return not (neg and pos)


def convex_pieces(poly, max_vertices=24):
    """Ear clipping, then Hertel-Mehlhorn merging into convex pieces (CCW)."""
    poly = ensure_ccw(poly)
    idx = list(range(len(poly)))
    tris = []
    guard = 0
    while len(idx) > 3 and guard < 100000:
        guard += 1
        n = len(idx)
        clipped = False
        for k in range(n):
            ia, ib, ic = idx[k - 1], idx[k], idx[(k + 1) % n]
            a, b, c = poly[ia], poly[ib], poly[ic]
            cr = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            if cr <= 1e-12:
                continue
            if any(_point_in_tri(poly[j], a, b, c) for j in idx if j not in (ia, ib, ic)):
                continue
            tris.append([ia, ib, ic])
            del idx[k]
            clipped = True
            break
        if not clipped:                     # degenerate remainder: drop a collinear vertex
            k = min(range(n), key=lambda k: abs(
                (poly[idx[k]][0] - poly[idx[k - 1]][0])
                * (poly[idx[(k + 1) % n]][1] - poly[idx[k - 1]][1])
                - (poly[idx[k]][1] - poly[idx[k - 1]][1])
                * (poly[idx[(k + 1) % n]][0] - poly[idx[k - 1]][0])))
            del idx[k]
    if len(idx) == 3:
        tris.append(list(idx))
    pieces = [t for t in tris]
    merged = True
    while merged:
        merged = False
        for i in range(len(pieces)):
            for j in range(i + 1, len(pieces)):
                m = _merge(pieces[i], pieces[j])
                if m is None or len(m) > max_vertices:
                    continue
                if _is_convex_ccw([poly[k] for k in m]):
                    pieces[i] = m
                    del pieces[j]
                    merged = True
                    break
            if merged:
                break
    return [[poly[k] for k in p] for p in pieces]


def _merge(p, q):
    """Merge two index polygons sharing exactly one edge (u, v) in p and (v, u) in q."""
    n, m = len(p), len(q)
    for i in range(n):
        u, v = p[i], p[(i + 1) % n]
        for j in range(m):
            if q[j] == v and q[(j + 1) % m] == u:
                out = [p[(i + 1 + k) % n] for k in range(n)]      # v ... u
                rest = [q[(j + 2 + k) % m] for k in range(m - 2)]  # after u, back to before v
                return out + rest
    return None


def point_in_poly(p, poly):
    """Non-zero winding number of a closed polygon around p (own implementation)."""
    x, y = p
    wn = 0
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        side = (x1 - x0) * (y - y0) - (x - x0) * (y1 - y0)
        if y0 <= y < y1 and side > 0:
            wn += 1
        elif y1 <= y < y0 and side < 0:
            wn -= 1
    return wn != 0


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-24 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def poly_boundary_dist(p, poly):
    n = len(poly)
    return min(seg_dist(p, poly[i], poly[(i + 1) % n]) for i in range(n))


def seg2d_dist(p, sg):
    """Distance from a 2D point to one dumped outline segment (line, or arc through pm)."""
    if sg['type'] == 'line':
        return seg_dist(p, tuple(sg['p0']), tuple(sg['p1']))
    c, r = tuple(sg['c']), float(sg['r'])
    a0 = math.atan2(sg['p0'][1] - c[1], sg['p0'][0] - c[0])
    am = math.atan2(sg['pm'][1] - c[1], sg['pm'][0] - c[0])
    a1 = math.atan2(sg['p1'][1] - c[1], sg['p1'][0] - c[0])
    span = (a1 - a0) % (2 * math.pi)
    sgn = 1.0
    if (am - a0) % (2 * math.pi) > span:            # the arc runs clockwise
        sgn, span = -1.0, (a0 - a1) % (2 * math.pi)
    ap = math.atan2(p[1] - c[1], p[0] - c[0])
    if (sgn * (ap - a0)) % (2 * math.pi) <= span:
        return abs(math.hypot(p[0] - c[0], p[1] - c[1]) - r)
    return min(math.hypot(p[0] - sg['p0'][0], p[1] - sg['p0'][1]),
               math.hypot(p[0] - sg['p1'][0], p[1] - sg['p1'][1]))


def outline_dist(p, segs, poly):
    """Exact distance to the dumped outline segments when present, else to the polygon."""
    if segs:
        return min(seg2d_dist(p, sg) for sg in segs)
    return poly_boundary_dist(p, poly)


def rect_dist(p, x0, x1, y0, y1):
    dx = max(x0 - p[0], 0.0, p[0] - x1)
    dy = max(y0 - p[1], 0.0, p[1] - y1)
    return math.hypot(dx, dy)


# ---------------- the plan model ----------------

class Part(object):
    def __init__(self, name, body, prims, joint=None, role=None):
        self.name, self.body, self.prims = name, body, prims
        self.joint, self.role = joint, role
        self.sym_axis = None      # module index whose axis this part is round (turning it there
        for p in prims:           # changes nothing), else None
            p.part = self
        if prims:
            c = (sum(p.c[0] for p in prims) / len(prims), sum(p.c[1] for p in prims) / len(prims),
                 sum(p.c[2] for p in prims) / len(prims))
            self.c = c
            self.r = max(norm(sub(p.c, c)) + p.r for p in prims)
        else:
            self.c, self.r = (0.0, 0.0, 0.0), 0.0


def frame_of(m):
    R = tuple(tuple(float(v) for v in row) for row in m['R'])
    return (R, tuple(float(v) for v in m['t']))


def sector_pieces(ang_c, half, r_in, r_out, z0, z1, piece_deg=SECTOR_PIECE_DEG):
    """Convex polygon pieces of an annular sector (deg)."""
    total = 2.0 * half
    n = max(1, int(math.ceil(total / piece_deg - 1e-9)))
    out = []
    for k in range(n):
        a0 = math.radians(ang_c - half + total * k / n)
        a1 = math.radians(ang_c - half + total * (k + 1) / n)
        am = (a0 + a1) / 2.0
        poly = [(r_in * math.cos(a0), r_in * math.sin(a0)),
                (r_out * math.cos(a0), r_out * math.sin(a0)),
                (r_out * math.cos(am), r_out * math.sin(am)),
                (r_out * math.cos(a1), r_out * math.sin(a1)),
                (r_in * math.cos(a1), r_in * math.sin(a1))]
        out.append((ensure_ccw(poly), z0, z1))
    return out


def clip_halfplane(poly, a, b, c):
    """The part of a polygon where a x + b y >= c (Sutherland-Hodgman, one edge)."""
    out = []
    n = len(poly)
    for i in range(n):
        p, q = poly[i], poly[(i + 1) % n]
        fp, fq = a * p[0] + b * p[1] - c, a * q[0] + b * q[1] - c
        if fp >= 0:
            out.append(p)
        if (fp >= 0) != (fq >= 0):
            s = fp / (fp - fq)
            out.append((p[0] + (q[0] - p[0]) * s, p[1] + (q[1] - p[1]) * s))
    res = []
    for p in out:
        if not res or math.hypot(p[0] - res[-1][0], p[1] - res[-1][1]) > 1e-9:
            res.append(p)
    if len(res) > 2 and math.hypot(res[0][0] - res[-1][0], res[0][1] - res[-1][1]) <= 1e-9:
        res.pop()
    return res if len(res) >= 3 and abs(poly_area(res)) > 1e-9 else []


def annulus_pieces(r_in, r_out, z0, z1, clip=None, piece_deg=PAD_PIECE_DEG):
    """Convex pieces of an annulus r_in..r_out (a disk with a through hole), optionally cut
    by one chord: keep n . p >= c for clip = (nx, ny, c)."""
    out = []
    n = int(round(360.0 / piece_deg))
    for k in range(n):
        a0, a1 = math.radians(k * piece_deg), math.radians((k + 1) * piece_deg)
        m_ = 4
        poly = [(r_in * math.cos(a0), r_in * math.sin(a0))]
        poly += [(r_out * math.cos(a0 + (a1 - a0) * s / m_),
                  r_out * math.sin(a0 + (a1 - a0) * s / m_)) for s in range(m_ + 1)]
        poly.append((r_in * math.cos(a1), r_in * math.sin(a1)))
        poly = ensure_ccw(poly)
        if clip is not None:
            nn = math.hypot(clip[0], clip[1])
            poly = clip_halfplane(poly, clip[0] / nn, clip[1] / nn, clip[2])
            if not poly:
                continue
        out.append((ensure_ccw(poly), z0, z1))
    return out


def plate_pieces(outline, quad):
    """Convex pieces of a plate outline less the actuator opening `quad` (convex, plate
    frame): the outline is cut into the four regions outside the quad's edges, each by
    half-planes, then each region into convex pieces. Returns (pieces, area check)."""
    q = ensure_ccw(list(quad))
    lines = []
    for k in range(4):
        a, b = q[k], q[(k + 1) % 4]
        nx, ny = -(b[1] - a[1]), b[0] - a[0]          # inward normal of a CCW quad
        lines.append((nx, ny, nx * a[0] + ny * a[1]))
    pieces = []
    for k in range(4):
        reg = list(outline)
        for m in range(k):                             # inside the earlier edges
            reg = clip_halfplane(reg, *lines[m]) if reg else []
        if reg:                                        # outside edge k
            nx, ny, c = lines[k]
            reg = clip_halfplane(reg, -nx, -ny, -c)
        if reg:
            pieces.extend(convex_pieces(reg))
    a_out = abs(poly_area(outline))
    a_q = 0.0
    inside = list(q)
    for m in range(4):
        pass
    a_cut = sum(abs(poly_area(pc)) for pc in pieces)
    hole = outline
    for (nx, ny, c) in lines:
        hole = clip_halfplane(hole, nx, ny, c) if hole else []
    a_q = abs(poly_area(hole)) if hole else 0.0
    return pieces, abs(a_cut - (a_out - a_q)) <= 1e-3 * max(1.0, a_out)


def transported(link):
    """Per segment (n at its start, n at its end, the planner's own n0 and n1). The builder
    sweeps ONE W x T rectangle from the path start with Fusion's perpendicular orientation
    (BuildArmGen.build_ribbon at gen-v0): zero twist. So the section is the first segment's
    n0 carried along the path: constant on a straight, turned with the tangent about the
    axis of an arc. The dumped per-segment normals are the planner's own section model,
    kept only to report how far it departs from the swept section."""
    out = []
    n = None
    for sg in link['centre_line']:
        if n is None:
            n = tuple(sg['n0'])
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            if norm(sub(p1, p0)) > 1e-12:
                tt = unit(sub(p1, p0))
                n = unit(sub(n, mul(tt, dot(n, tt))))
                da = seg_roll(sg)
                if da:
                    # a twist zone: the section turns about the tangent along the straight
                    n1 = mv(rod(tt, da), n)
                    out.append((n, n1))
                    n = n1
                    continue
            out.append((n, n))
        else:
            c, r, kax, e1, e2, theta = arc_info(sg)
            n0 = unit(sub(n, mul(e2, dot(n, e2))))
            n1 = mv(rod(kax, theta), n0)
            out.append((n0, n1))
            n = n1
    return out


def seg_roll(sg):
    """The roll (rad) the section turns through along a straight: r1 - r0 of `roll_rad`."""
    r = sg.get('roll_rad')
    return (float(r[1]) - float(r[0])) if r else 0.0


def section_model_twist(link):
    """Largest angle (deg) between the swept section and the planner's own per-segment
    section model at a segment end (information)."""
    worst = 0.0
    for (a, b), sg in zip(transported(link), link['centre_line']):
        for u, v in ((a, sg['n0']), (b, sg['n1'])):
            worst = max(worst, math.degrees(math.acos(max(-1.0, min(1.0, abs(dot(u, tuple(v))))))))
    return worst


def bore_skip(link, FA):
    """How much of the first straight lies over the pad's centre bore (r DOC_BORE_R): the
    builder cuts that hole through pad, top and ribbon, so the proxy ribbon starts where its
    centre line leaves the bore (the pad around it is modelled with the hole)."""
    if not link['centre_line'] or link['centre_line'][0]['type'] != 'line':
        return 0.0
    sg = link['centre_line'][0]
    p0 = mtv(FA[0], sub(tuple(sg['p0']), FA[1]))
    p1 = mtv(FA[0], sub(tuple(sg['p1']), FA[1]))
    if math.hypot(p0[0], p0[1]) >= DOC_BORE_R:
        return 0.0
    L = norm(sub(p1, p0))
    if L < 1e-9:
        return 0.0
    d = mul(sub(p1, p0), 1.0 / L)
    a = d[0] ** 2 + d[1] ** 2
    if a < 1e-12:
        return 0.0
    b = 2.0 * (p0[0] * d[0] + p0[1] * d[1])
    c = p0[0] ** 2 + p0[1] ** 2 - DOC_BORE_R ** 2
    s = (-b + math.sqrt(max(0.0, b * b - 4 * a * c))) / (2 * a)
    return max(0.0, min(L, s))


def ribbon_pieces(link, skip_start=0.0):
    """Boxes covering the swept W x T section: (centre, R cols (t, wd, n), half, seg index).
    `skip_start` mm of the first straight are left out (the bore)."""
    W = float(link['section']['width'])
    T = float(link['section']['thickness'])
    out = []
    frames = transported(link)
    for si, sg in enumerate(link['centre_line']):
        n_start = frames[si][0]
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            if si == 0 and skip_start > 0.0:
                Lr = norm(sub(p1, p0))
                if skip_start >= Lr - 1e-9:
                    continue
                p0 = add(p0, mul(sub(p1, p0), skip_start / Lr))
            L = norm(sub(p1, p0))
            if L < 1e-9:
                continue
            t = unit(sub(p1, p0))
            da = seg_roll(sg)
            k = max(1, int(math.ceil(L / LINE_PIECE_MM)),
                    int(math.ceil(abs(math.degrees(da)) / 1.0)))
            for j in range(k):
                a = add(p0, mul(sub(p1, p0), j / float(k)))
                b = add(p0, mul(sub(p1, p0), (j + 1) / float(k)))
                n = mv(rod(t, da * (j + 0.5) / k), n_start) if da else n_start
                wd = cross(t, n)
                # a twisting piece: its section turns by da / k; the box at the middle
                # section is grown to cover the corners at both ends
                hd = abs(da) / k / 2.0
                gt = W / 2.0 * math.sin(hd)
                gw = T / 2.0 * math.sin(hd)
                out.append((mul(add(a, b), 0.5), from_cols(t, wd, n),
                            (L / k / 2.0, W / 2.0 + gw, T / 2.0 + gt), si))
        else:
            c, r, kax, e1, e2, theta = arc_info(sg)
            n0 = n_start
            m = max(1, int(math.ceil(math.degrees(theta) / ARC_PIECE_DEG - 1e-9)))
            dlt = theta / m
            for j in range(m):
                fa, fb = j * dlt, (j + 1) * dlt
                fm = (fa + fb) / 2.0
                Pa = add(c, add(mul(e1, r * math.cos(fa)), mul(e2, r * math.sin(fa))))
                Pb = add(c, add(mul(e1, r * math.cos(fb)), mul(e2, r * math.sin(fb))))
                radial = add(mul(e1, math.cos(fm)), mul(e2, math.sin(fm)))
                tan = add(mul(e1, -math.sin(fm)), mul(e2, math.cos(fm)))
                n = mv(rod(kax, fm), n0)
                n = unit(sub(n, mul(tan, dot(n, tan))))
                wd = cross(tan, n)
                sag = r * (1.0 - math.cos(dlt / 2.0))
                h_rad = T / 2.0 * abs(dot(radial, n)) + W / 2.0 * abs(dot(radial, wd))
                ext = h_rad * math.tan(dlt / 2.0)
                chord = norm(sub(Pb, Pa))
                centre = add(mul(add(Pa, Pb), 0.5), mul(radial, sag / 2.0))
                out.append((centre, from_cols(tan, wd, n),
                            (chord / 2.0 + ext, W / 2.0 + sag / 2.0, T / 2.0 + sag / 2.0), si))
    return out


def section_walk(link, step):
    """(point, tangent, n, wd) of the swept section every `step` mm along the path."""
    out = []
    frames = transported(link)
    for si, sg in enumerate(link['centre_line']):
        n0 = frames[si][0]
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            Ln = norm(sub(p1, p0))
            if Ln < 1e-12:
                continue
            tt = unit(sub(p1, p0))
            da = seg_roll(sg)
            k = max(1, int(math.ceil(Ln / step)))
            for j in range(k + 1):
                n = mv(rod(tt, da * j / float(k)), n0) if da else n0
                out.append((add(p0, mul(sub(p1, p0), j / float(k))), tt, n, cross(tt, n)))
        else:
            c, r, kax, e1, e2, theta = arc_info(sg)
            k = max(1, int(math.ceil(r * theta / step)))
            for j in range(k + 1):
                f = theta * j / k
                pt = add(c, add(mul(e1, r * math.cos(f)), mul(e2, r * math.sin(f))))
                tt = add(mul(e1, -math.sin(f)), mul(e2, math.cos(f)))
                n = mv(rod(kax, f), n0)
                out.append((pt, tt, n, cross(tt, n)))
    return out


def centre_samples(L, step):
    """(point, length it stands for) along the centre line, about `step` mm apart."""
    out = []
    for sg in L['centre_line']:
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            Ln = norm(sub(p1, p0))
            k = max(1, int(math.ceil(Ln / step)))
            for j in range(k):
                out.append((add(p0, mul(sub(p1, p0), (j + 0.5) / k)), Ln / k))
        else:
            c, r, _kax, e1, e2, theta = arc_info(sg)
            k = max(1, int(math.ceil(r * theta / step)))
            for j in range(k):
                f = theta * (j + 0.5) / k
                out.append((add(c, add(mul(e1, r * math.cos(f)), mul(e2, r * math.sin(f)))),
                            r * theta / k))
    return out


def arc_info(sg):
    c, r = tuple(sg['c']), float(sg['r'])
    p0, pm, p1 = tuple(sg['p0']), tuple(sg['pm']), tuple(sg['p1'])
    e1 = unit(sub(p0, c))
    kax = unit(cross(sub(p0, c), sub(pm, c)))
    e2 = cross(kax, e1)
    vm = sub(pm, c)
    theta = 2.0 * math.atan2(dot(vm, e2), dot(vm, e1))
    return c, r, kax, e1, e2, theta


class Model(object):
    """Bodies, parts and primitives of one plan at its home pose (world mm).

    Module dimensions are this file's own (DOC_MODULE, from .knuth/docs/exo-joint.md); the
    dump's module record is only cross-checked. A link is placed by its measured geometry,
    not by its labels: its pad on the module whose frame its `frame_a` coincides with, its
    plate under the module whose origin and axis its plate frame coincides with. Axis signs
    are measured (module z against the URDF axis of the corpus joint in the same place)."""

    def __init__(self, dump, urdf, entry):
        self.dump, self.urdf, self.entry = dump, urdf, entry
        self.M = DOC_MODULE
        self.mods = dump['modules']
        self.n = len(self.mods)
        self.frames = [frame_of(m) for m in self.mods]
        names = list(entry['arm_joints'])
        self.axis = []
        for i, F in enumerate(self.frames):
            zt = col(F[0], 2)
            if i < len(names) and names[i] in urdf.joints:
                _T, ua = urdf.joint_frame(names[i], {})
                sgn = 1.0 if dot(zt, ua) >= 0.0 else -1.0
            else:
                sgn = float(self.mods[i]['axis_sign'])
            self.axis.append(mul(zt, sgn))
        self.links = dump['links']
        self.link_parts = {}
        self.attach = {}
        self.notes = []
        self.parts = []
        self.body_parts = [[] for _ in range(self.n + 1)]
        self.exempt = set()
        self._build()

    def _add(self, part):
        if part.prims:
            self.parts.append(part)
            self.body_parts[part.body].append(part)
        return part

    def locate(self, L):
        """(module index of the pad, module index of the plate), each None when the link's
        geometry does not sit on a module. Measured; the labels a and b are not read."""
        ia = ib = None
        fa = L.get('frame_a')
        if fa:
            R = tuple(tuple(float(v) for v in r) for r in fa['R'])
            tt = tuple(float(v) for v in fa['t'])
            for i, F in enumerate(self.frames):
                if norm(sub(tt, F[1])) <= CONNECT_TOL_MM and all(
                        dot(col(R, k), col(F[0], k)) >= 1.0 - 1e-9 for k in range(3)):
                    ia = i
                    break
        P = L.get('plate')
        if P and P.get('R') is not None and P.get('origin') is not None:
            PR = tuple(tuple(float(v) for v in r) for r in P['R'])
            PO = tuple(float(v) for v in P['origin'])
            for j, F in enumerate(self.frames):
                if norm(sub(PO, F[1])) <= CONNECT_TOL_MM and \
                        dot(col(PR, 2), col(F[0], 2)) >= math.cos(math.radians(1.0)):
                    ib = j
                    break
        return ia, ib

    def opening_quad(self, FB, PR, PO, z):
        box = self.M['actuator_box']
        mo = self.M['opening_margin']
        ox = (box['x'][0] - mo, box['x'][1] + mo)
        oy = (box['y'][0] - mo, box['y'][1] + mo)
        return [face_point(FB, PR, PO, (x, y), z) for x, y in
                ((ox[0], oy[0]), (ox[1], oy[0]), (ox[1], oy[1]), (ox[0], oy[1]))]

    def _build(self):
        M = self.M
        sz0, sz1 = M['stator_z']
        box = M['actuator_box']
        js = M['joint_stop']
        tops = {}
        for i, m in enumerate(self.mods):
            F = self.frames[i]
            lab = m['label']
            body = i
            st_part = self._add(Part('%s.stator' % lab, body, [Prim(
                'cyl', (M['stator_r'], sz0, sz1), F[0], F[1])], i, 'stator'))
            st_part.sym_axis = i
            cx = ((box['x'][0] + box['x'][1]) / 2.0, (box['y'][0] + box['y'][1]) / 2.0,
                  (box['z'][0] + box['z'][1]) / 2.0)
            hx = ((box['x'][1] - box['x'][0]) / 2.0, (box['y'][1] - box['y'][0]) / 2.0,
                  (box['z'][1] - box['z'][0]) / 2.0)
            self._add(Part('%s.xl330' % lab, body, [Prim('box', hx, F[0], xf(F, cx))], i,
                           'xl330'))
            mid = (js['lo_deg'] + js['hi_deg']) / 2.0
            half = (js['hi_deg'] - js['lo_deg']) / 2.0
            self._add(Part('%s.joint_stop' % lab, body, [
                Prim('prism', pc, F[0], F[1]) for pc in
                sector_pieces(mid, half, js['r_in'], js['r_out'], js['z'][0], js['z'][1])],
                i, 'joint_stop'))
        rh = M['rotor_holes']
        ins = M['inserts']
        ft = M['fused_top']
        used = set()
        for L in self.links:
            if L['status'] != 'planned':
                continue
            ia, ib = self.locate(L)
            if ia is None and L.get('frame_a') is None:
                # an old dump without frame_a: the label is all there is (stated)
                ia = self._label_index(L['a'])
                self.notes.append('%s placed by its label: no frame_a in the dump' % L['name'])
            self.attach[id(L)] = (ia, ib)
            if ia is None:
                self.notes.append('%s is on no module rotor: not modelled' % L['name'])
                continue
            body = ia + 1
            FA = self.frames[ia]
            FB = self.frames[ib] if ib is not None else None
            name = L['name']
            if name in used:
                name = '%s#%d' % (name, len(used))
            used.add(name)
            first_part = len(self.parts)
            tops[ia] = self._rotor_side(name, ia, body, L, FA)
            rib = [Prim('box', h, R, c) for (c, R, h, _si) in
                   ribbon_pieces(L, skip_start=bore_skip(L, FA))]
            self._add(Part('%s.ribbon' % name, body, rib, ia, 'ribbon'))
            P = L['plate']
            PR = tuple(tuple(float(v) for v in row) for row in P['R'])
            PO = tuple(float(v) for v in P['origin'])
            poly = ensure_ccw(simplify_ring([tuple(p) for p in P['outline_xy']],
                                            OUTLINE_TOL_MM))
            pieces = None
            if FB is not None:
                zm = (P['z'][0] + P['z'][1]) / 2.0
                pieces, ok = plate_pieces(poly, self.opening_quad(FB, PR, PO, zm))
                if not ok:
                    self.notes.append('%s: the opening could not be cut from the plate '
                                      'outline; plate kept solid' % name)
                    pieces = None
            if pieces is None:
                pieces = convex_pieces(poly)
            self._add(Part('%s.plate' % name, body,
                           [Prim('prism', (pc, P['z'][0], P['z'][1]), PR, PO)
                            for pc in pieces], ib, 'plate'))
            if FB is not None:
                ih = []
                fz = min(P['z'])
                for a in ins['angles_deg']:
                    hc = (ins['radius'] * math.cos(math.radians(a)),
                          ins['radius'] * math.sin(math.radians(a)), 0.0)
                    ih.append(Prim('cyl', (M3_HEAD_R, fz - M3_HEAD_H, fz), FB[0], xf(FB, hc)))
                self._add(Part('%s.insert_heads' % name, body, ih, ib, 'insert_heads'))
            self.link_parts[id(L)] = self.parts[first_part:]
        self._end_link(tops)
        # joint-internal pairs that are MEANT to touch, listed explicitly (nothing else is
        # exempt, and nothing is exempted for touching at the home pose):
        #   the rotor's fused top / journal inside its own stator, actuator and stop rim
        #   (the bearing seat; the proxies model the stator as a solid cylinder), and
        #   the link stop against the joint stop of the same joint (the designated stop).
        for i, m in enumerate(self.mods):
            lab = m['label']
            top = tops.get(i)
            if top is not None:
                for role in ('stator', 'xl330', 'joint_stop'):
                    self.exempt.add(frozenset((top.name, '%s.%s' % (lab, role))))
                self.exempt.add(frozenset((top.name.replace('.top', '.stop'),
                                           '%s.joint_stop' % lab)))
        self.exempt_list = sorted(' x '.join(sorted(e)) for e in self.exempt)
        self.p_names = [p.name for p in self.parts]
        self.body_sphere = []
        for parts in self.body_parts:
            if not parts:
                self.body_sphere.append(None)
                continue
            c = (sum(p.c[0] for p in parts) / len(parts), sum(p.c[1] for p in parts) / len(parts),
                 sum(p.c[2] for p in parts) / len(parts))
            self.body_sphere.append((c, max(norm(sub(p.c, c)) + p.r for p in parts)))

    def _rotor_side(self, name, ia, body, L, FA):
        """The parts a link (or the end link) puts on module ia's rotor: the pad (annular
        pieces round the bore, cut by its chord), the fused top, the link stop, the four
        rotor M3 heads. Returns the top."""
        M = self.M
        rh, ft = M['rotor_holes'], M['fused_top']
        pz0, pz1 = L['pad']['z']
        clip_poly = None
        if L['pad'].get('outline_xy'):
            clip_poly = ensure_ccw(simplify_ring([tuple(p) for p in L['pad']['outline_xy']],
                                                 OUTLINE_TOL_MM))
        pad = []
        for pc, z0, z1 in annulus_pieces(DOC_BORE_R, float(L['pad']['r']) + (
                0.5 if clip_poly else 0.0), pz0, pz1):
            if clip_poly:
                for k in range(len(clip_poly)):
                    a, b = clip_poly[k], clip_poly[(k + 1) % len(clip_poly)]
                    nx, ny = -(b[1] - a[1]), b[0] - a[0]
                    pc = clip_halfplane(pc, nx, ny, nx * a[0] + ny * a[1]) if pc else []
                if not pc:
                    continue
            pad.append(Prim('prism', (ensure_ccw(pc), z0, z1), FA[0], FA[1]))
        pp = self._add(Part('%s.pad' % name, body, pad, ia, 'pad'))
        if not clip_poly:
            pp.sym_axis = ia
        top = [Prim('prism', pc, FA[0], FA[1]) for pc in
               annulus_pieces(DOC_BORE_R, ft['disk_r'], ft['disk_z'][0], ft['disk_z'][1])]
        top += [Prim('prism', pc, FA[0], FA[1]) for pc in
                annulus_pieces(DOC_RECESS_R, ft['journal_r'], ft['journal_z'][0],
                               ft['journal_z'][1])]
        tp = self._add(Part('%s.top' % name, body, top, ia, 'top'))
        tp.sym_axis = ia
        sb = L.get('stop_block')
        if sb:
            self._add(Part('%s.stop' % name, body, [
                Prim('prism', pc, FA[0], FA[1]) for pc in
                sector_pieces(sb['centre_deg'], sb['half_deg'], sb['r_in'], sb['r_out'],
                              sb['z'][0], sb['z'][1])], ia, 'link_stop'))
        heads = []
        for a in rh['angles_deg']:
            hc = (rh['radius'] * math.cos(math.radians(a)),
                  rh['radius'] * math.sin(math.radians(a)), 0.0)
            heads.append(Prim('cyl', (M3_HEAD_R, rh['seat_z'], rh['seat_z'] + M3_HEAD_H),
                              FA[0], xf(FA, hc)))
        self._add(Part('%s.rotor_heads' % name, body, heads, ia, 'rotor_heads'))
        return tp

    def _end_link(self, tops):
        """The end link (gen-v2 on): on the rotor its frame_a sits on, by measured geometry,
        the rotor side of a link plus its mount block (prism pieces in that module's frame).
        Its stop is the last joint's stop for rules 2b and 3a; the block is rule 2c's mount."""
        E = self.dump.get('end_link')
        self.end_link, self.end_attach = None, None
        if not E or E.get('status') != 'planned':
            return
        ia, _ib = self.locate(dict(E, plate=None))
        if ia is None:
            self.notes.append('%s is on no module rotor: not modelled' % E.get('name'))
            return
        self.end_link, self.end_attach = E, ia
        FA = self.frames[ia]
        name = E.get('name') or 'end_link'
        first = len(self.parts)
        tops[ia] = self._rotor_side(name, ia, ia + 1, E, FA)
        mo = E.get('mount') or {}
        if mo.get('pieces_xy'):
            z0, z1 = min(mo['z']), max(mo['z'])
            self._add(Part('%s.mount' % name, ia + 1, [
                Prim('prism', (ensure_ccw([tuple(p) for p in pc]), z0, z1), FA[0], FA[1])
                for pc in mo['pieces_xy'] if len(pc) >= 3], ia, 'mount'))
        self.link_parts[id(E)] = self.parts[first:]

    def link_module(self, L):
        """The measured (pad module, plate module) of a link, or (None, None)."""
        return self.attach.get(id(L), (None, None))

    def _label_index(self, lab):
        for i, m in enumerate(self.mods):
            if m['label'] == lab:
                return i
        raise KeyError(lab)

    # -- kinematics of the exo: product of exponentials on its own module axes --
    def body_T(self, q):
        """q: URDF angles (rad), one per module. Returns the transform of every body."""
        T = (I3, (0.0, 0.0, 0.0))
        out = [T]
        for i in range(self.n):
            T = compose(T, rot_about_line(self.axis[i], self.frames[i][1], q[i]))
            out.append(T)
        return out

    def pair_hits(self, bi, bj, Ts, first_only=False):
        """Colliding part pairs between bodies bi and bj at body transforms Ts."""
        sa, sb = self.body_sphere[bi], self.body_sphere[bj]
        if sa is None or sb is None:
            return []
        Ti, Tj = Ts[bi], Ts[bj]
        ca, cb = xf(Ti, sa[0]), xf(Tj, sb[0])
        if norm(sub(ca, cb)) > sa[1] + sb[1]:
            return []
        hits = []
        pcs_b = [(p, xf(Tj, p.c)) for p in self.body_parts[bj]]
        for pa in self.body_parts[bi]:
            ca = xf(Ti, pa.c)
            for pb, cb in pcs_b:
                if norm(sub(ca, cb)) > pa.r + pb.r:
                    continue
                if frozenset((pa.name, pb.name)) in self.exempt:
                    continue
                hit = self._part_hit(pa, Ti, pb, Tj)
                if hit is not None:
                    hits.append((pa, pb, hit))
                    if first_only:
                        return hits
        return hits

    @staticmethod
    def _part_hit(pa, Ti, pb, Tj):
        cbs = [(q, xf(Tj, q.c)) for q in pb.prims]
        for p in pa.prims:
            cp = xf(Ti, p.c)
            for q, cq in cbs:
                if norm(sub(cp, cq)) > p.r + q.r:
                    continue
                if prims_overlap(p, Ti, q, Tj):
                    return (p, q)
        return None


class RobotModel(object):
    """The robot's own collision geometry, used only to say whether a rule 4 witness is a
    pose the robot itself cannot take (robot self-collision is NOT subtracted from rule 4).
    Usable only when every link of the base-to-tip chain carries <collision> geometry made
    of boxes, cylinders and spheres; a URDF with meshes (most of the corpus) cannot tell."""

    def __init__(self, urdf, entry):
        self.urdf = urdf
        self.names = list(entry['arm_joints'])
        chain = [entry['base_link']] + [urdf.joints[jn]['child'] for jn in self.names]
        self.links = chain
        self.prims = {}
        self.why = None
        for ln in chain:
            el = urdf.links.get(ln)
            cols = [] if el is None else el.findall('collision')
            if not cols:
                self.why = 'link %s has no collision geometry' % ln
                break
            ps = []
            for c in cols:
                o = c.find('origin')
                xyz, rr = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
                if o is not None:
                    if o.get('xyz'):
                        xyz = tuple(float(v) * 1000.0 for v in o.get('xyz').split())
                    if o.get('rpy'):
                        rr = tuple(float(v) for v in o.get('rpy').split())
                g = c.find('geometry')
                kind = None if g is None else g[0].tag
                R = rpy(*rr)
                if kind == 'box':
                    s = tuple(float(v) * 500.0 for v in g[0].get('size').split())
                    ps.append(Prim('box', s, R, xyz))
                elif kind == 'cylinder':
                    r = float(g[0].get('radius')) * 1000.0
                    h = float(g[0].get('length')) * 500.0
                    ps.append(Prim('cyl', (r, -h, h), R, xyz))
                elif kind == 'sphere':
                    ps.append(Prim('sphere', (float(g[0].get('radius')) * 1000.0,), R, xyz))
                else:
                    self.why = 'link %s has %s collision geometry' % (ln, kind)
                    break
            if self.why:
                break
            self.prims[ln] = ps
        self.usable = self.why is None

    def collides(self, qdeg):
        q = dict(zip(self.names, [math.radians(v) for v in qdeg]))
        T = dict((ln, self.urdf.link_frame(ln, q)) for ln in self.links)
        for i in range(len(self.links)):
            for j in range(i + 2, len(self.links)):
                a, b = self.links[i], self.links[j]
                for pa in self.prims[a]:
                    for pb in self.prims[b]:
                        if norm(sub(xf(T[a], pa.c), xf(T[b], pb.c))) > pa.r + pb.r:
                            continue
                        if prims_overlap(pa, T[a], pb, T[b]):
                            return True
        return False


# ---------------- the checks ----------------

CLASS_NAMES = {
    'stop': 'within the 330 deg cap',
    'over_cap': 'over the 330 deg cap and under 360 deg',
    'turns': '360 deg or more, or continuous',
}


def urdf_class(j):
    """Information for rule 3, from the URDF only: 'stop' (range <= 330 deg), 'over_cap'
    (330 < range < 360) or 'turns' (range >= 360, or continuous / no limit)."""
    if j['type'] == 'continuous' or j['lower'] is None:
        return 'turns', None
    rng = math.degrees(j['upper'] - j['lower'])
    if rng >= 360.0 - 1e-9:
        return 'turns', rng
    if rng > CAP_DEG + 1e-6:
        return 'over_cap', rng
    return 'stop', rng


def sweep_interval(j, dev=None):
    """(a, b, reference, full_turn) in deg for rule 4: the part of the URDF range the device
    can move through, less SWEEP_MARGIN_DEG at each end. `dev` is the device's stop interval
    (rule 3's contacts) or None for a joint the plan gives no stop. A joint of 360 deg or more,
    or continuous, with no stop is swept over one full turn (the geometry repeats). Collisions
    beyond a stop the plan puts inside the URDF range are not swept: that lost range is rule
    3's. The reference pose is the URDF zero, or the nearest swept angle to it."""
    cls, _rng = urdf_class(j)
    if dev is None:
        if cls == 'turns':
            return -180.0, 180.0, 0.0, True
        lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
    elif cls == 'turns':
        lo, hi = dev
    else:
        lo = max(math.degrees(j['lower']), dev[0])
        hi = min(math.degrees(j['upper']), dev[1])
        if hi - lo < 2.0 * SWEEP_MARGIN_DEG:
            lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
    a, b = lo + SWEEP_MARGIN_DEG, hi - SWEEP_MARGIN_DEG
    return a, b, min(max(0.0, a), b), False


def check_module_dims(M):
    diffs = []

    def walk(doc, got, path):
        if isinstance(doc, dict):
            for k, v in doc.items():
                if not isinstance(got, dict) or k not in got:
                    diffs.append('%s%s missing in the dump' % (path, k))
                    continue
                walk(v, got[k], path + k + '.')
        elif isinstance(doc, list):
            if not isinstance(got, list) or len(got) != len(doc):
                diffs.append('%s: doc %r, dump %r' % (path[:-1], doc, got))
                return
            for k, (a, b) in enumerate(zip(doc, got)):
                walk(a, b, path + '%d.' % k)
        else:
            if got is None or abs(float(doc) - float(got)) > 1e-3:
                diffs.append('%s: doc %r, dump %r' % (path[:-1], doc, got))
    walk(DOC_MODULE, M, '')
    return diffs


CONNECT_OVERLAP_MM = 0.5      # rule 1: two pieces of one link share material if they overlap by this
SECTION_TOL_DEG = 0.1         # rule 1: the planned section vs the swept one at every segment end
TANGENT_TOL_DEG = 0.5         # rule 1: the centre line turns at most this much where segments meet


def provenance(dump):
    """Where the scored candidate came from, from the solve and seed records (not from the
    failure list): native or rescued by the adapter's seed (the unmodified generator crashed),
    search finished or stopped by the budget (information: the plan is what the generator
    returns within the common budget)."""
    solve = dump.get('solve') or {}
    seed = dump.get('seed') or {}
    tried, total = solve.get('combos_tried'), solve.get('combos_total')
    cut = (tried is None or total is None or tried < total or
           dump.get('status') == 'partial' or bool(solve.get('stopped_by_budget')))
    rescued = bool(seed.get('crash_without_seed') or seed.get('events'))
    crashed = (dump.get('status') == 'crash' or bool(solve.get('crashes')) or
               any(f.get('kind') == 'crash' and f.get('where') != 'first module seed'
                   for f in dump.get('failures', [])))
    if dump.get('status') not in ('complete', 'partial') or not dump.get('modules'):
        label = 'no plan'
    else:
        label = '%s, %s' % ('rescued' if rescued else 'native',
                            'stopped by budget' if cut else 'finished')
    return {'label': label, 'rescued': rescued, 'cut_short': cut, 'crashed': crashed,
            'combos_tried': tried, 'combos_total': total,
            'search': {'combos_fully_solved': tried, 'combos_total': total,
                       'cpu_s': dump.get('cpu_s'), 'budget_s': solve.get('budget_s'),
                       'stopped_by_budget': cut},
            'counts_in_headline': label != 'no plan' and not rescued and not crashed}


def rule1(dump, model, timeout):
    reasons, codes, links_out = [], [], []
    prov = provenance(dump)
    if prov['rescued']:
        reasons.append('crash: the unmodified planner raises in first_hint on this arm (EXO-524);'
                       ' the plan scored was made with the adapter\'s seed')
        codes.append('R1 crash: first-joint seed (first_hint, EXO-524)')
    if prov['crashed']:
        msgs = [f['message'][:200] for f in dump.get('failures', []) if f.get('kind') == 'crash'
                and f.get('where') != 'first module seed'] or ['status %s' % dump.get('status')]
        reasons.append('crash: %s' % '; '.join(msgs))
        codes.append('R1 crash')
    if timeout:
        reasons.append('timeout: the planner was stopped at %.0f s (hard limit); the plan '
                       'scored is the best one written before that' % timeout)
        codes.append('R1 timeout')
    if prov['label'] == 'no plan':
        reasons.append('no plan (status %s)' % dump.get('status'))
        codes.append('R1 no plan')
    if dump.get('modules'):
        dims = check_module_dims(dump['module']) if dump.get('module') else \
            ['the dump gives no module dimensions']
        if dims:
            reasons.append('the module the plan was made for is not the documented module '
                           '(.knuth/docs/exo-joint.md): %s' % '; '.join(dims[:6]))
            codes.append('R1 module dimensions differ from the doc')
    if dump.get('_urdf_mismatch'):
        reasons.append(dump['_urdf_mismatch'])
        codes.append('R1 plan made for another URDF')
    names = list(model.entry['arm_joints']) if model is not None else \
        list(dump.get('arm_joints', []))
    need = max(0, len(names) - 1)
    planned = 0
    if model is not None:
        if model.n != len(names):
            reasons.append('%d modules for %d arm joints' % (model.n, len(names)))
            codes.append('R1 modules do not match the arm joints')
        pairs = dict(((i, i + 1), []) for i in range(len(names) - 1))
        for L in dump.get('links') or []:
            row = {'name': L['name'], 'status': L['status']}
            if L['status'] != 'planned':
                row['reason'] = L.get('reason', '')[:300]
                links_out.append(row)
                continue
            ia, ib = model.link_module(L)
            row['modules'] = [ia, ib]
            if ia is None or ib is None or ib != ia + 1:
                why = ('its pad sits on no module rotor' if ia is None else
                       'its plate sits under no module stator' if ib is None else
                       'it joins module %d to module %d, not consecutive' % (ia + 1, ib + 1))
                reasons.append('%s: %s' % (L['name'], why))
                codes.append('R1 link not between consecutive modules')
                row['connected'] = False
                links_out.append(row)
                continue
            pairs[(ia, ib)].append(L['name'])
            bad = connectivity(L, model, ia, ib) + own_module_hits(L, model, ib)
            row['connected'] = not bad
            row['problems'] = bad
            if bad:
                reasons.append('%s not one connected body reaching both pads: %s'
                               % (L['name'], '; '.join(bad)))
                codes.append('R1 link not one connected body')
            links_out.append(row)
        for (i, j), got in sorted(pairs.items()):
            if not got:
                refused = [L for L in dump.get('links') or [] if L['status'] != 'planned']
                reasons.append('no link between module %d and module %d%s'
                               % (i + 1, j + 1, ' (a link was refused)' if refused else ''))
                codes.append('R1 link refused' if refused else 'R1 link missing')
            elif len(got) > 1:
                reasons.append('%d links between module %d and module %d: %s'
                               % (len(got), i + 1, j + 1, ', '.join(got)))
                codes.append('R1 extra link')
        planned = sum(1 for (i, j), got in pairs.items() if len(got) == 1)
        why = end_link_problem(dump, model)
        if why:
            reasons.append(why[1])
            codes.append(why[0])
    return {'pass': not reasons, 'reasons': reasons, 'codes': codes, 'links_planned': planned,
            'links_needed': need, 'links': links_out, 'provenance': prov,
            'end_link': ('none planned (rule 2c)' if not dump.get('end_link') else
                         'invalid' if (model is None or end_link_problem(dump, model)) else
                         'planned and valid'),
            'rule': RULE1_TEXT}


RULE1_TEXT = ('rule 1 (owner, 2026-12-01): the plan the generator returns within the common '
              'budget must be complete and valid: every link between joints present, each one '
              'connected body reaching its interfaces, none refused; a crash (the unmodified '
              'generator, so an adapter-rescued plan fails), a refusal, a missing or '
              'disconnected link, or no complete plan within the budget fails it; an end link a '
              'version plans must be valid too (refused, disconnected or off its rotor fails '
              'rule 1), a version that plans none fails only rule 2c and what follows from the '
              'missing stop (2b, 3a); the search status is information')


def end_link_problem(dump, model):
    """(code, text) when a planned end link is refused, disconnected or off its rotor, else
    None. A version that plans no end link is judged by rule 2 alone (owner, 2026-12-01)."""
    E = dump.get('end_link')
    if not E:
        return None
    if E.get('status') != 'planned':
        return ('R1 end link refused', 'end link refused: %s' % (E.get('reason') or '?'))
    if model.end_link is None or model.end_attach != model.n - 1:
        return ('R1 link not between consecutive modules',
                'the end link\'s pad sits on no rotor or not on the last joint\'s')
    mo = E.get('mount') or {}
    pz1 = max(E['pad']['z'])
    if not mo.get('pieces_xy') or min(mo['z']) > pz1 + CONNECT_TOL_MM or any(
            math.hypot(x, y) > float(E['pad']['r']) + CONNECT_TOL_MM
            for pc in mo['pieces_xy'] for x, y in pc):
        return ('R1 link not one connected body',
                'the end link\'s mount block does not stand on its pad')
    return None


def stops_only_bound(dump, urdf_path, entry, robot_meshes=None):
    """Information beside rule 4: what the stops alone allow, with no links and nothing to
    collide (Fable EXO-603 computed it with its own code; this is the scorer's own). The
    plan's own joint axes and stop intervals, the same targets as rule 4 (robot shapes, robot
    self-collisions removed where a robot model exists, the flange as the tool frame), the
    same search, no collision test. None without a plan."""
    urdf = Urdf(urdf_path)
    dump.setdefault('arm_joints', list(entry['arm_joints']))
    if not (dump.get('modules') and dump.get('links') is not None):
        return None
    model = Model(dump, urdf, entry)
    r3 = rule3(dump, model, urdf)
    rob = robot_model(urdf, entry, robot_meshes)
    out = Workspace(model, urdf, entry, r3, robot=rob[0]).run(with_collisions=False,
                                                              pose_only=True)
    out['what'] = ('C_pose with the stops alone: no links, no collisions (information beside '
                   'rule 4)')
    return out


def rederive_rule1(card, v1, dump, urdf_path, entry, timeout=None):
    """Stored cards (criteria v0 and v1 of one run) brought to the current rules 1, 2 and 5
    without re-running rules 3 and 4: rules 1 (owner, 2026-12-01), 2 (the end link's full
    mount pose) and 5 (flat rings on both rotor pad faces, end link included) are recomputed
    from the dump in seconds, then the verdicts, those rules' reasons and codes and the
    provenance. Changes both cards in place."""
    urdf = Urdf(urdf_path)
    dump.setdefault('arm_joints', list(entry['arm_joints']))
    with open(urdf_path, 'rb') as fh:
        sha = hashlib.sha256(fh.read()).hexdigest()
    model = None
    if dump.get('urdf_sha256') and dump['urdf_sha256'] != sha:
        dump['_urdf_mismatch'] = ('the plan was made for a URDF of sha256 %s..., the file scored '
                                  'is %s...: scored as no plan' % (dump['urdf_sha256'][:12],
                                                                   sha[:12]))
    elif dump.get('modules') and dump.get('links') is not None:
        model = Model(dump, urdf, entry)
    r1 = rule1(dump, model, timeout)
    r2 = rule2(dump, model, urdf, entry)
    r5 = rule5(dump, model)
    new_reasons, new_codes = ['rule 1: ' + w for w in r1['reasons']], list(r1['codes'])
    if model is None:
        new_reasons.append('rule 2: no plan')
        new_codes.append('R2 no plan')
    else:
        for sk, code in (('axes', 'R2 axis off the URDF axis'),
                         ('encoder', 'R2 encoder zero undefined (joint without a stop)'),
                         ('end_mount', 'R2 no end mount')):
            for why in r2[sk]['reasons']:
                new_reasons.append('rule 2 %s: %s' % (sk, why))
                new_codes.append(code)
    r5_reasons = ['rule 5: ' + w for w in r5['reasons']]
    for c in (card, v1):
        if c is None or c.get('scorer_failed'):
            continue
        c['rules']['1'] = r1
        if c is v1:
            c['rules']['2'] = {'pass': r2['pass'],
                               'pass_without_end_mount': bool(r2.get('axes', {}).get('pass') and
                                                              r2.get('encoder', {}).get('pass')),
                               'axes': r2.get('axes'), 'encoder': r2.get('encoder'),
                               'end_mount': r2.get('end_mount')}
        else:
            c['rules']['2'] = r2
        c['rules']['5'] = r5
        c['provenance'] = r1['provenance']
        rest = [x for x in c['reasons'] if not (x.startswith('rule 1: ') or
                                                x.startswith('rule 2') or
                                                x.startswith('rule 5: '))]
        r3_ = [x for x in rest if x.startswith('rule 3')]
        r4_ = [x for x in rest if x.startswith('rule 4')]
        other = [x for x in rest if x not in r3_ and x not in r4_]
        c['reasons'] = new_reasons + r3_ + r4_ + r5_reasons + other
        cnt = dict((k, v) for k, v in c.get('reason_code_counts', {}).items()
                   if not k[:2] in ('R1', 'R2', 'R5'))
        for code in new_codes + list(r5.get('codes', [])):
            cnt[code] = cnt.get(code, 0) + 1
        c['reason_code_counts'] = dict(sorted(cnt.items()))
        c['reason_codes'] = sorted(cnt)
        c['rederived'] = ('rules 1, 2 and 5 recomputed from the dump by %s (owner rule 1 of '
                          '2026-12-01, end link pose and rings); rules 3 and 4 as scored'
                          % SCORER_VERSION)
    if card is not None and not card.get('scorer_failed'):
        card['verdict'] = 'REPRODUCED' if all(card['rules'][k]['pass'] for k in '12345') \
            else 'FAILED'
    if v1 is not None and not v1.get('scorer_failed'):
        r = v1['rules']
        placeholder = r['4'].get('scoreable') is False
        v1['verdict'] = ('REPRODUCED' if all(r[k]['pass'] for k in '12345') else
                         'NOT SCOREABLE (rule 4)' if (placeholder and all(
                             r[k]['pass'] for k in '1235')) else 'FAILED')
        v1['passes_1_2noend_3a_5'] = bool(r['1']['pass'] and r['2']['pass_without_end_mount']
                                          and r['3']['pass'] and r['5']['pass'])
    return card, v1


def link_material(L, model, ia, ib):
    """(pad pieces, ribbon pieces, plate pieces) of one link as primitives at home, the
    ribbon whole (no bore cut) - for the connection test."""
    FA = model.frames[ia]
    pz0, pz1 = L['pad']['z']
    clip_poly = None
    if L['pad'].get('outline_xy'):
        clip_poly = ensure_ccw(simplify_ring([tuple(p) for p in L['pad']['outline_xy']],
                                             OUTLINE_TOL_MM))
    pad = []
    for pc, z0, z1 in annulus_pieces(DOC_BORE_R, float(L['pad']['r']) + (
            0.5 if clip_poly else 0.0), pz0, pz1):
        if clip_poly:
            for k in range(len(clip_poly)):
                a, b = clip_poly[k], clip_poly[(k + 1) % len(clip_poly)]
                nx, ny = -(b[1] - a[1]), b[0] - a[0]
                pc = clip_halfplane(pc, nx, ny, nx * a[0] + ny * a[1]) if pc else []
            if not pc:
                continue
        pad.append(Prim('prism', (ensure_ccw(pc), z0, z1), FA[0], FA[1], erode=False))
    rib = [Prim('box', h, R, c, erode=False) for (c, R, h, _si) in ribbon_pieces(L)]
    P = L['plate']
    PR = tuple(tuple(float(v) for v in row) for row in P['R'])
    PO = tuple(float(v) for v in P['origin'])
    poly = ensure_ccw(simplify_ring([tuple(p) for p in P['outline_xy']], OUTLINE_TOL_MM))
    plate = [Prim('prism', (pc, P['z'][0], P['z'][1]), PR, PO, erode=False)
             for pc in convex_pieces(poly)]
    return pad, rib, plate


def _share_material(A, B):
    I = (I3, (0.0, 0.0, 0.0))
    e = CONNECT_OVERLAP_MM / 2.0
    for a in A:
        for b in B:
            if norm(sub(a.c, b.c)) > a.r + b.r:
                continue
            da, db = erode_dims(a.kind, a.dims, e), erode_dims(b.kind, b.dims, e)
            if da is None or db is None:
                continue
            if gjk(Placed(Prim(a.kind, da, a.R, a.t, erode=False), I),
                   Placed(Prim(b.kind, db, b.R, b.t, erode=False), I)):
                return True
    return False


def connectivity(L, model, ia, ib):
    """Problems that keep a planned link from being one body joining module ia's rotor pad to
    module ib's stator: a broken centre line, an exported section that turns on a straight
    without a recorded roll, material that does not connect pad and plate (overlap of at
    least CONNECT_OVERLAP_MM between pad, ribbon and plate), a plate off the stator."""
    bad = []
    segs = L['centre_line']
    for k in range(1, len(segs)):
        gap = norm(sub(tuple(segs[k]['p0']), tuple(segs[k - 1]['p1'])))
        if gap > CONNECT_TOL_MM:
            bad.append('centre line breaks %.3f mm between segments %d and %d' % (gap, k - 1, k))
    for k, sg in enumerate(segs):
        if sg['type'] == 'arc':
            c, r = tuple(sg['c']), float(sg['r'])
            for key in ('p0', 'pm', 'p1'):
                e = abs(norm(sub(tuple(sg[key]), c)) - r)
                if e > CONNECT_TOL_MM:
                    bad.append('arc %d: %s is %.4f mm off its radius' % (k, key, e))
    for k in range(1, len(segs)):
        ta, tb = seg_tangent(segs[k - 1], 1), seg_tangent(segs[k], 0)
        if ta is not None and tb is not None:
            ang = math.degrees(math.acos(max(-1.0, min(1.0, dot(ta, tb)))))
            if ang > TANGENT_TOL_DEG:
                bad.append('sharp corner: the centre line turns %.2f deg between segments %d and '
                           '%d (a bend must be an arc)' % (ang, k - 1, k))
    if segs:
        for k, ((n0, n1), sg) in enumerate(zip(transported(L), segs)):
            a0 = math.degrees(math.acos(max(-1.0, min(1.0, abs(dot(n0, unit(tuple(
                sg['n0']))))))))
            a1 = math.degrees(math.acos(max(-1.0, min(1.0, abs(dot(n1, unit(tuple(
                sg['n1']))))))))
            if sg['type'] == 'line' and a1 - a0 > SECTION_TOL_DEG:
                bad.append('straight %d: the exported section turns %.2f deg with no recorded '
                           'roll' % (k, a1 - a0))
            elif max(a0, a1) > SECTION_TOL_DEG:
                bad.append('%s %d: the swept section stands %.2f deg from the planned one at its '
                           '%s (the planner checked a section the builder does not make)'
                           % ('straight' if sg['type'] == 'line' else 'arc', k, max(a0, a1),
                              'start' if a0 >= a1 else 'end'))
    pad, rib, plate = link_material(L, model, ia, ib)
    comps = [{'pad'}, {'plate'}]
    if rib:
        comps.append({'ribbon'})

    def join(a, b):
        ca = [c for c in comps if a in c][0]
        cb = [c for c in comps if b in c][0]
        if ca is not cb:
            comps.remove(cb)
            ca |= cb
    if rib and _share_material(pad, rib):
        join('pad', 'ribbon')
    if rib and _share_material(rib, plate):
        join('ribbon', 'plate')
    if _share_material(pad, plate):
        join('pad', 'plate')
    if [c for c in comps if 'pad' in c][0] is not [c for c in comps if 'plate' in c][0]:
        bad.append('no material joins the rotor pad to the landing plate (pieces must overlap by '
                   '%.1f mm)' % CONNECT_OVERLAP_MM)
    # the plate seats on module ib's stator underside: its face nearer the stator
    P = L['plate']
    FB = model.frames[ib]
    PR = tuple(tuple(float(v) for v in row) for row in P['R'])
    PO = tuple(float(v) for v in P['origin'])
    mating = max(P['z'])
    ins = model.M['inserts']
    under = model.M['stator_z'][0]
    worst = 0.0
    for a in ins['angles_deg']:
        hb = (ins['radius'] * math.cos(math.radians(a)), ins['radius'] * math.sin(math.radians(a)),
              under)
        pz = mtv(PR, sub(xf(FB, hb), PO))[2]
        worst = max(worst, abs(pz - mating))
    if worst > PLATE_SEAT_TOL_MM:
        bad.append('the plate mating face stands %.3f mm off the stator underside at an insert '
                   '(need %.1f)' % (worst, PLATE_SEAT_TOL_MM))
    if abs(min(L['pad']['z'])) > CONNECT_TOL_MM:
        bad.append('the rotor pad does not sit on the rotor face (z %.3f)' % min(L['pad']['z']))
    return bad


def seg_tangent(sg, end):
    """Unit tangent of a centre line segment at its start (end 0) or its end (end 1)."""
    p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
    if sg['type'] == 'line':
        d = sub(p1, p0)
        return unit(d) if norm(d) > 1e-12 else None
    c, pm = tuple(sg['c']), tuple(sg['pm'])
    nrm = cross(sub(p0, c), sub(pm, c))
    if norm(nrm) < 1e-12:
        return None
    nrm = unit(nrm)
    return unit(cross(nrm, sub(p1 if end else p0, c)))


def own_module_hits(L, model, ib):
    """A link and the module it lands on are one rigid body, so no pose tests them against
    each other. Every part of the link (pad, top, stop, screw heads, ribbon, plate) against
    that module's stator and joint stop, and every part but the plate against the actuator
    where it stands below the plate (x, y the opening, z from the actuator's back to the
    plate's free face), at home, with no exemption. The builder cuts the opening through all
    link material from the actuator's back to the stator underside (BuildArmGen at gen-v0,
    EXO-187): inside the plate slab that cut is the plate's own opening, measured by rule 5's
    web; below the plate it would sever whatever runs there."""
    if ib is None:
        return []
    lab = model.mods[ib]['label']
    FB = model.frames[ib]
    M = model.M
    box, mo = M['actuator_box'], M['opening_margin']
    P = L['plate']
    plate_t = abs(float(P['z'][1]) - float(P['z'][0]))
    z0, z1 = box['z'][0] - mo, M['stator_z'][0] - plate_t
    targets = [p for p in model.parts if p.name in ('%s.stator' % lab, '%s.joint_stop' % lab)]
    below = None
    if z1 > z0:
        x0, x1 = box['x'][0] - mo, box['x'][1] + mo
        y0, y1 = box['y'][0] - mo, box['y'][1] + mo
        below = Part('%s.actuator below the plate' % lab, ib, [Prim(
            'box', ((x1 - x0) / 2.0, (y1 - y0) / 2.0, (z1 - z0) / 2.0), FB[0],
            xf(FB, ((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0)))], ib, 'xl330')
    I = (I3, (0.0, 0.0, 0.0))
    bad = []
    for pa in model.link_parts.get(id(L), []):
        for pb in targets + ([below] if below is not None and pa.role != 'plate' else []):
            if norm(sub(pa.c, pb.c)) > pa.r + pb.r:
                continue
            if model._part_hit(pa, I, pb, I) is not None:
                bad.append('%s runs into %s, the module it lands on' % (pa.name, pb.name))
    return bad


def rule2(dump, model, urdf, entry):
    out = {'axes': {'pass': True, 'reasons': [], 'joints': []},
           'encoder': {'pass': True, 'reasons': [], 'joints': []},
           'end_mount': {'pass': True, 'reasons': []}}
    if model is None:
        for k in list(out):
            out[k] = {'pass': False, 'reasons': ['no plan']}
        out['pass'] = False
        return out
    ax = out['axes']
    names = list(model.entry['arm_joints'])
    for i, m in enumerate(model.mods):
        jn = names[i]
        if m['joint'] != jn:
            ax['pass'] = False
            ax['reasons'].append('module %s sits on %s, the corpus says %s'
                                 % (m['label'], m['joint'], jn))
        F, ua = urdf.joint_frame(jn, {})
        zt = col(model.frames[i][0], 2)
        sgn = 1 if dot(zt, ua) > 0 else -1
        ang = math.acos(max(-1.0, min(1.0, abs(dot(zt, ua)))))
        d = sub(model.frames[i][1], F[1])
        off = norm(sub(d, mul(ua, dot(d, ua))))
        row = {'module': m['label'], 'joint': jn, 'angle_rad': ang, 'off_line_mm': off,
               'slide_mm': dot(d, ua), 'axis_sign': sgn}
        ax['joints'].append(row)
        if ang > AXIS_ANG_TOL_RAD or off > AXIS_POS_TOL_MM:
            ax['pass'] = False
            ax['reasons'].append('module %s axis %.2e rad off %s, origin %.4f mm off its axis '
                                 'line' % (m['label'], ang, jn, off))
        if sgn != int(m['axis_sign']):
            ax['pass'] = False
            ax['reasons'].append('module %s: the dumped axis sign %+d disagrees with its frame '
                                 '(%+d)' % (m['label'], m['axis_sign'], sgn))
    # product of exponentials on the exo's own axes against the URDF, at random poses
    rnd = random.Random(RANDOM_SEED + 1)
    worst_a, worst_p = 0.0, 0.0
    for _ in range(FK_CHECK_POSES):
        q = []
        for jn in names:
            a, b, _r, _t = sweep_interval(urdf.joints[jn])
            q.append(math.radians(rnd.uniform(a, b)))
        Ts = model.body_T(q)
        qd = dict(zip(names, q))
        for i, jn in enumerate(names):
            F, ua = urdf.joint_frame(jn, qd)
            pe = xf(Ts[i], model.frames[i][1])
            ae = mv(Ts[i][0], model.axis[i])
            worst_a = max(worst_a, math.acos(max(-1.0, min(1.0, dot(ae, ua)))))
            d = sub(pe, F[1])
            worst_p = max(worst_p, norm(sub(d, mul(ua, dot(d, ua)))))
    ax['fk_poses'] = FK_CHECK_POSES
    ax['fk_worst_angle_rad'] = worst_a
    ax['fk_worst_off_line_mm'] = worst_p
    if worst_a > AXIS_ANG_TOL_RAD * 10 or worst_p > AXIS_POS_TOL_MM * 10:
        ax['pass'] = False
        ax['reasons'].append('posed, the exo axes leave the URDF axes by %.2e rad / %.4f mm '
                             '(%d random poses)' % (worst_a, worst_p, FK_CHECK_POSES))
    # encoder zero: a physical reference, measured - a stop on this joint's rotor that
    # engages the joint stop radially and axially and meets it at a known URDF angle (or,
    # for a later dump, a keyed zero exported as geometry; gen-v0 and gen-v1 export none)
    enc = out['encoder']
    js = model.M['joint_stop']
    for i, m in enumerate(model.mods):
        lab = m['label']
        row = {'module': lab, 'sign': int(round(dot(model.axis[i], col(model.frames[i][0],
                                                                            2))))}
        L, sb = stop_of(model, i)
        why = None
        idx = (L or {}).get('index') if (L is not None and L is model.end_link) else None
        if sb is None and idx:
            # an index notch on a planned body keyed to this rotor: a physical zero reference
            # (the encoder offset is read against the stator's mark); no stop is needed for it
            row['zero_reference'] = 'the index notch of %s at %+.1f deg (%s)' % (
                L['name'], float(idx.get('angle_deg', 0.0)), idx.get('kind', ''))
        elif sb is None:
            why = ('no stop on this joint\'s rotor: the link goes on the rotor in any of four '
                   'positions (EXO-370), so nothing physical fixes the encoder offset')
        else:
            rad, axl = stop_engagement(sb, js)
            dn, up, _g = stop_contacts(sb['centre_deg'], sb['half_deg'],
                                       int(row['sign']), js, 0.0)
            row['engagement_mm'] = {'radial': rad, 'axial': axl}
            if rad < STOP_ENGAGE_MIN_MM or axl < STOP_ENGAGE_MIN_MM:
                why = ('its stop on %s engages the joint stop %.2f mm radially and %.2f mm '
                       'axially (need %.1f each): no physical zero'
                       % (L['name'], rad, axl, STOP_ENGAGE_MIN_MM))
            elif dn is None and up is None:
                lo = urdf.joints[names[i]]['lower']
                ref = 0.0 if lo is None else (math.degrees(lo) + math.degrees(
                    urdf.joints[names[i]]['upper'])) / 2.0
                dn, up, _g = stop_contacts(sb['centre_deg'], sb['half_deg'], int(row['sign']),
                                           js, ref)
                if dn is None and up is None:
                    why = 'its stop blocks overlap inside the range: no contact angle'
            if why is None:
                row['zero_reference'] = 'the stop contact of %s at %+.3f deg' % (L['name'], dn)
        row['pass'] = why is None
        if why:
            row['why'] = why
            enc['pass'] = False
            enc['reasons'].append('%s (%s): %s' % (lab, names[i], why))
        enc['joints'].append(row)
    out['end_mount'] = end_mount_check(dump, model, urdf, entry)
    out['pass'] = all(v['pass'] for v in out.values() if isinstance(v, dict))
    return out


def stop_contacts(c, h, s, js, ref):
    """URDF angles (deg) where the link stop (centre c, half h at q = 0, module frame, turning
    by s * q) meets the joint stop js, going down and up from `ref`. Returns (down, up,
    gap at ref); (None, None, gap) when the blocks already overlap at `ref`."""
    m = (js['lo_deg'] + js['hi_deg']) / 2.0
    half_sum = (js['hi_deg'] - js['lo_deg']) / 2.0 + h

    def gap(q):
        return abs(wrap180(c + s * q - m)) - half_sum
    if gap(ref) < 0:
        return None, None, gap(ref)

    def walk(sign):
        prev = ref
        q = ref
        for _ in range(int(360.0 / 0.25) + 2):
            q = q + sign * 0.25
            if gap(q) < 0:
                a, b = prev, q
                for _k in range(60):
                    mid = (a + b) / 2.0
                    if gap(mid) < 0:
                        b = mid
                    else:
                        a = mid
                return a
            prev = q
        return None
    return walk(-1.0), walk(1.0), gap(ref)


def stop_of(model, i):
    """(link, stop block) on module i's rotor, found by measured geometry; (refused link or
    None, None) when there is none. `i` may also be a module label."""
    if not isinstance(i, int):
        i = model._label_index(i)
    for L in model.links:
        if L['status'] == 'planned' and model.link_module(L)[0] == i:
            return L, L.get('stop_block')
    if getattr(model, 'end_link', None) is not None and model.end_attach == i:
        return model.end_link, model.end_link.get('stop_block')
    lab = model.mods[i]['label']
    for L in model.links:
        if L['status'] != 'planned' and L.get('a') == lab:
            return L, None
    return None, None


def stop_engagement(sb, js):
    """(radial, axial) overlap in mm of a link stop block with the joint stop."""
    rad = min(sb['r_out'], js['r_out']) - max(sb['r_in'], js['r_in'])
    axl = min(sb['z'][1], js['z'][1]) - max(sb['z'][0], js['z'][0])
    return rad, axl


FLANGE_NAMES = ('flange',)
END_MOUNT_TOL_MM = 0.1         # rule 2: mount flange frame vs the robot's flange frame
END_MOUNT_TOL_RAD = 1e-3
END_MOUNT_MATERIAL_MM = 1.0    # rule 2: the flange origin lies this close to the mount's body


def flange_source(urdf, entry):
    """Where `flange_link` took the flange from (stated in every scorecard)."""
    if 'flange_link' in entry:
        return ('corpus flange_link' if entry['flange_link'] else
                'corpus flange_link null: the tip link')
    return 'pinned rule (no corpus flange_link)'


def flange_link(urdf, entry):
    """The robot's mounting flange: the corpus entry's `flange_link` (arms/corpus.json,
    771e2ca: the bare mounting flange link, null when nothing follows the last moving link,
    then the tip link). For an entry without the field, one stated rule for every arm: a link
    reached from the corpus tip link through at most two fixed joints whose name ends in
    `flange`, or in `link8` (Franka's flange); otherwise the corpus tip link itself."""
    if 'flange_link' in entry:
        fl = entry['flange_link'] or entry['tip_link']
        urdf.link_frame(fl, {})            # raises on a link the URDF does not have
        return fl
    kids = {}
    for j in urdf.joints.values():
        kids.setdefault(j['parent'], []).append(j)
    frontier = [entry['tip_link']]
    for _depth in range(2):
        nxt = []
        for ln in frontier:
            for j in kids.get(ln, []):
                if j['type'] != 'fixed':
                    continue
                base = j['child'].split('/')[-1]
                if base.endswith('flange') or base.endswith('link8'):
                    return j['child']
                nxt.append(j['child'])
        frontier = nxt
    return entry['tip_link']


def end_mount_check(dump, model, urdf, entry):
    """Rule 2c, physical: a body on the last joint's rotor that carries the robot's flange
    frame. Read from `end_mount` = {frame_a (must be the last module), pad {r, z},
    centre_line and section (a ribbon like a link's, optional), flange {R, t} (world, home)}.
    A frame alone is not a mount."""
    flange = flange_link(urdf, entry)
    Tf = urdf.link_frame(flange, {})
    out = {'pass': False, 'reasons': [], 'flange_link': flange,
           'flange_source': flange_source(urdf, entry)}
    E = dump.get('end_link')
    if E:
        return end_link_mount(E, dump, model, Tf, out, urdf, entry)
    e = dump.get('end_mount')
    if not e:
        out['reasons'].append('no end mount: no body on the last joint\'s rotor carries the '
                              'robot flange (%s); %s' % (flange, dump.get('end_mount_why', '')))
        return out
    probs = []
    pseudo = dict(e, status='planned', name='end_mount', plate=e.get('plate') or {
        'R': [[1, 0, 0], [0, 1, 0], [0, 0, 1]], 'origin': [1e9, 1e9, 1e9]})
    ia, _ib = model.locate(pseudo) if e.get('frame_a') else (None, None)
    if ia != model.n - 1:
        probs.append('its pad is not on the last joint\'s rotor')
    if not e.get('pad') or 'flange' not in e:
        probs.append('it has no pad or no flange frame: a declared frame is not a mount')
    if not probs:
        FA = model.frames[ia]
        pz0, pz1 = e['pad']['z']
        pad = [Prim('prism', pc, FA[0], FA[1], erode=False) for pc in
               annulus_pieces(DOC_BORE_R, float(e['pad']['r']), pz0, pz1)]
        body = pad
        if e.get('centre_line'):
            rib = [Prim('box', h, R, c, erode=False) for (c, R, h, _s) in ribbon_pieces(e)]
            if not _share_material(pad, rib):
                probs.append('its body does not join its pad')
            body = pad + rib
        R = tuple(tuple(float(v) for v in r) for r in e['flange']['R'])
        tt = tuple(float(v) for v in e['flange']['t'])
        probe = Prim('sphere', (END_MOUNT_MATERIAL_MM,), I3, tt, erode=False)
        I = (I3, (0.0, 0.0, 0.0))
        if not any(gjk(Placed(probe, I), Placed(b, I)) for b in body):
            probs.append('its flange frame is not on its material (more than %.1f mm away)'
                         % END_MOUNT_MATERIAL_MM)
        dp = norm(sub(tt, Tf[1]))
        da = max(math.acos(max(-1.0, min(1.0, dot(col(R, k), col(Tf[0], k))))) for k in range(3))
        out['flange_off_mm'], out['flange_off_rad'] = dp, da
        if dp > END_MOUNT_TOL_MM or da > END_MOUNT_TOL_RAD:
            probs.append('its flange frame is %.3f mm / %.4f rad off the robot\'s %s'
                         % (dp, da, flange))
    out['reasons'] = ['end mount: %s' % p for p in probs]
    out['pass'] = not probs
    return out


END_FACE_TOL_MM = 0.1          # rule 2c: the robot flange origin on the mount face plane


TOOL_PROBE_R_MM = 20.0         # rule 2c: the tool side of the face, a cylinder this wide ...
TOOL_PROBE_MM = 20.0           # ... and this long out of the face, must be free of the device
TOOL_BOX_MM = (60.0, 80.0, 100.0)   # rule 4 information: a gripper-sized box on the flange
                                    # (Codex EXO-596), the 60 x 80 face on the flange


def tool_direction(urdf, entry, model):
    """The robot's tool direction at home: along the last joint's axis, the way from the
    joint before it to the flange (the flange lies out along the last axis on every corpus
    arm). (unit vector, signed distance mm) or (None, distance) when the flange sits within
    1 mm of that joint's plane and the direction cannot be read."""
    names = list(entry['arm_joints'])
    ua = unit(model.axis[-1])
    Tf = urdf.link_frame(flange_link(urdf, entry), {})
    p_prev = urdf.joint_frame(names[-2], {})[0][1] if len(names) >= 2 else (0.0, 0.0, 0.0)
    s = dot(sub(Tf[1], p_prev), ua)
    if abs(s) < 1.0:
        return None, s
    return (ua if s > 0 else mul(ua, -1.0)), s


def frame_along(z, hint=(1.0, 0.0, 0.0)):
    """A rotation whose third column is z."""
    z = unit(z)
    x = sub(hint, mul(z, dot(hint, z)))
    if norm(x) < 1e-6:
        x = sub((0.0, 1.0, 0.0), mul(z, z[1]))
    x = unit(x)
    return from_cols(x, cross(z, x), z)


def end_link_mount(E, dump, model, Tf, out, urdf=None, entry=None):
    """Rule 2c for an end link with a mount block: its full pose against the robot's flange
    frame (the scorer's own URDF FK at zero, `flange_link`). Position: the flange origin on
    the block's top face, on its plane within END_FACE_TOL_MM and inside its outline.
    Orientation: the face's outward normal (the module's +z) along the robot's tool direction
    (`tool_direction`), within END_MOUNT_TOL_RAD: a face turned back toward the arm fails
    (the tool would enter its own block). Tool side: a TOOL_PROBE_R_MM x TOOL_PROBE_MM
    cylinder out of the face along the tool direction is free of every device part at home.
    The clocking about the axis is free (the face is blank). The planner's claimed frame is
    recorded, not trusted."""
    probs = []
    if E.get('status') != 'planned':
        probs.append('the planner refused the end link: %s' % (E.get('reason') or '?'))
    elif model is None or model.end_link is None:
        probs.append('the end link sits on no module rotor')
    elif model.end_attach != model.n - 1:
        probs.append('the end link is on module %d\'s rotor, not the last joint\'s'
                     % (model.end_attach + 1))
    elif not (E.get('mount') or {}).get('pieces_xy'):
        probs.append('the end link has no mount block: a declared frame is not a mount')
    if not probs:
        FA = model.frames[model.end_attach]
        mo = E['mount']
        z1 = max(mo['z'])
        loc = mtv(FA[0], sub(Tf[1], FA[1]))
        ring = [tuple(p) for p in (mo.get('outline_xy') or [])]
        inside = point_in_poly((loc[0], loc[1]), ring) if len(ring) >= 3 else any(
            point_in_poly((loc[0], loc[1]), [tuple(p) for p in pc]) for pc in mo['pieces_xy'])
        out.update(flange_in_module_mm=list(loc), face_z_mm=z1, face_off_mm=loc[2] - z1,
                   flange_inside_face=inside)
        if abs(loc[2] - z1) > END_FACE_TOL_MM:
            probs.append('the robot flange (%s) lies %.3f mm %s the mount face'
                         % (out['flange_link'], abs(loc[2] - z1),
                            'above' if loc[2] > z1 else 'below'))
        if not inside:
            probs.append('the robot flange lies %.3f mm off the last axis, outside the mount '
                         'face' % math.hypot(loc[0], loc[1]))
        nz = col(FA[0], 2)
        td = None
        if urdf is not None and entry is not None:
            td, s_out = tool_direction(urdf, entry, model)
            out['tool_direction'] = None if td is None else list(td)
            out['flange_beyond_previous_joint_mm'] = s_out
        if td is not None:
            ang = math.acos(max(-1.0, min(1.0, dot(nz, td))))
            out['face_to_tool_direction_deg'] = math.degrees(ang)
            if ang > END_MOUNT_TOL_RAD:
                probs.append('the mount face points %s: its outward normal is %.1f deg from the '
                             'tool direction%s' % (
                                 'back into the arm' if ang > math.pi / 2 else 'askew',
                                 math.degrees(ang), ' (the tool would enter its own block)'
                                 if ang > math.pi / 2 else ''))
        probe_dir = td if td is not None else nz
        probe = Prim('cyl', (TOOL_PROBE_R_MM, 0.1, 0.1 + TOOL_PROBE_MM), frame_along(probe_dir),
                     Tf[1], erode=False)
        I_ = (I3, (0.0, 0.0, 0.0))
        Ts0 = model.body_T([0.0] * model.n)
        hit = envelope_hits(model, probe, I_, skip=set(), Ts=Ts0)
        out['tool_side_hits'] = hit
        if hit:
            probs.append('the tool side of the mount face is not free: %s within %.0f mm of '
                         'the face' % (', '.join(hit), TOOL_PROBE_MM))
        em = dump.get('end_mount') or {}
        if em.get('t') is not None:
            out['planner_claim_off_mm'] = norm(sub(tuple(em['t']), Tf[1]))
            out['planner_claim_link'] = em.get('link')
    out['reasons'] = ['end mount: %s' % p for p in probs]
    out['pass'] = not probs
    return out


def intervals(model, urdf, names, r3=None):
    rows = dict((r['joint'], r) for r in (r3 or {}).get('joints', []))
    out = []
    for jn in names:
        r = rows.get(jn)
        out.append(sweep_interval(urdf.joints[jn], None if r is None or r['device_free']
                                  else r.get('device_interval_deg')))
    return out


def rule3(dump, model, urdf):
    """Every joint reaches its full URDF range with a stop at each limit (approved wording;
    owner, 2026-11-30: free joints deferred, a joint the planner caps fails). Limits come
    from the ORIGINAL URDF through this file's parser. The class of each joint is reported
    as information: `stop` (within the 330 deg cap), `over_cap` (over the cap and under
    360 deg), `turns` (360 deg or more, or continuous)."""
    if model is None:
        return {'pass': False, 'reasons': ['no plan'], 'codes': ['R3 no plan'], 'joints': []}
    js = model.M['joint_stop']
    joints, reasons, codes = [], [], []
    for i, m in enumerate(model.mods):
        lab, jn = m['label'], m['joint']
        j = urdf.joints[jn]
        cls, rng = urdf_class(j)
        row = {'module': lab, 'joint': jn, 'class': cls, 'class_name': CLASS_NAMES[cls],
               'urdf_range_deg': rng}
        lo = hi = None
        if j['lower'] is not None:
            lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
            row['urdf_lower_deg'], row['urdf_upper_deg'] = lo, hi
        L, sb = stop_of(model, lab)
        row['carrier'] = L['name'] if sb else None
        problems = []          # (code, text)
        achieved = None
        engaged = False
        if sb is not None:
            rad = min(sb['r_out'], js['r_out']) - max(sb['r_in'], js['r_in'])
            axl = min(sb['z'][1], js['z'][1]) - max(sb['z'][0], js['z'][0])
            row['engagement_mm'] = {'radial': rad, 'axial': axl}
            engaged = rad >= STOP_ENGAGE_MIN_MM and axl >= STOP_ENGAGE_MIN_MM
            if not engaged:
                problems.append(('R3 stop blocks do not engage',
                                 'the stop blocks engage %.2f mm radially and %.2f mm axially '
                                 '(need %.1f each)' % (rad, axl, STOP_ENGAGE_MIN_MM)))
            pad_poly = L['pad'].get('outline_xy')
            if pad_poly:
                poly = [tuple(p) for p in pad_poly]
                for pc, _z0, _z1 in sector_pieces(sb['centre_deg'], sb['half_deg'], sb['r_in'],
                                                  sb['r_out'], 0, 1):
                    if not all(point_in_poly(p, poly) or poly_boundary_dist(p, poly) < 1e-3
                               for p in pc):
                        problems.append(('R3 stop block cut by the pad chord',
                                         'the stop block is cut by the rotor pad chord'))
                        break
            # the unwrapped branch the contacts are measured from: the planner's own stop
            # window where it states one inside the URDF limits (gen-v3 places a capped
            # joint's dead wedge off the midpoint), else mid-range, else zero
            refs = []
            win = (dump.get('planner_stop_windows_deg') or {}).get(lab)
            if win and lo is not None and win[0] >= lo - STOP_TOL_DEG and \
                    win[1] <= hi + STOP_TOL_DEG:
                refs.append((win[0] + win[1]) / 2.0)
                row['planner_window_deg'] = list(win)
            refs += [0.0 if lo is None else (lo + hi) / 2.0, 0.0]
            for ref in refs:
                dn, up, _g = stop_contacts(sb['centre_deg'], sb['half_deg'],
                                           int(m['axis_sign']), js, ref)
                if dn is not None:
                    break
            row['contacts_measured_from_deg'] = ref
            if win and dn is not None:
                row['planner_window_matches'] = (abs(dn - win[0]) <= STOP_TOL_DEG and
                                                 abs(up - win[1]) <= STOP_TOL_DEG)
            if dn is None:
                problems.append(('R3 stops overlap inside the range',
                                 'the stop blocks overlap at %.2f deg, inside the URDF range'
                                 % ref))
            else:
                achieved = (dn, up)
                row['stop_contacts_deg'] = [dn, up]
                row['stop_travel_deg'] = up - dn
            if lo is not None and not (lo <= 0.0 <= hi):
                _d, _u, gz = stop_contacts(sb['centre_deg'], sb['half_deg'],
                                           int(m['axis_sign']), js, 0.0)
                row['drawn_pose_outside_range'] = True
                row['stop_gap_at_drawn_pose_deg'] = gz
        if sb is None and cls != 'turns':
            if L is None:
                problems.append(('R3 last joint: no stop carrier',
                                 'no link carries its stop (last joint, no end mount)'))
            elif L['status'] != 'planned':
                problems.append(('R3 stop carrier refused',
                                 'no stop: its carrier %s was refused' % L['name']))
            else:
                problems.append(('R3 no stop block', '%s carries no stop block' % L['name']))
        if cls == 'turns':
            problems.insert(0, ('R3 needs more than one turn or no stop',
                                'needs more than one turn or no stop (%s)%s'
                                % ('continuous' if rng is None else '%.1f deg' % rng,
                                   '' if achieved is None else
                                   '; the plan stops it after %.1f deg'
                                   % (achieved[1] - achieved[0]))))
        elif achieved is not None and engaged:
            ok = abs(achieved[0] - lo) <= STOP_TOL_DEG and abs(achieved[1] - hi) <= STOP_TOL_DEG
            if not ok:
                lost = (hi - lo) - max(0.0, min(achieved[1], hi) - max(achieved[0], lo))
                if cls == 'over_cap':
                    problems.insert(0, ('R3 over the 330 deg cap, under 360',
                                        'over the 330 deg cap but under 360 (%.3f deg): stops '
                                        'at %+.3f / %+.3f, URDF %+.3f / %+.3f, %.3f deg lost'
                                        % (rng, achieved[0], achieved[1], lo, hi, lost)))
                else:
                    problems.append(('R3 stop not at the URDF limit',
                                     'stops at %+.3f / %+.3f deg, URDF %+.3f / %+.3f, %.3f deg '
                                     'lost' % (achieved[0], achieved[1], lo, hi, lost)))
        elif cls == 'over_cap' and sb is not None:
            problems.insert(0, ('R3 over the 330 deg cap, under 360',
                                'over the 330 deg cap but under 360 (%.3f deg)' % rng))
        # the URDF travel the stops leave (collisions are rule 4's); no stop = no limit
        urange = 360.0 if rng is None else rng
        if sb is None:
            cov = 1.0
        elif achieved is None:
            cov = 0.0
        elif lo is None or rng >= 360.0:
            cov = min(1.0, (achieved[1] - achieved[0]) / urange)
        else:
            cov = max(0.0, min(achieved[1], hi) - max(achieved[0], lo)) / urange
        row['coverage'] = cov
        row['range_lost_deg'] = urange * (1.0 - cov)
        if achieved is not None and lo is not None:
            # EXO-556: where the plan put the dead wedge (the URDF angles its stops exclude)
            dn, up = achieved
            if rng is not None and rng >= 360.0 - 1e-9:
                lostiv = [[up, dn + 360.0]] if up - dn < 360.0 - 1e-9 else []
            else:
                lostiv = [x for x in ([lo, dn], [up, hi]) if x[1] - x[0] > STOP_TOL_DEG]
            row['dead_wedge'] = {'lost_intervals_deg': lostiv,
                                 'stop_interval_centre_deg': (dn + up) / 2.0,
                                 'urdf_midpoint_deg': (lo + hi) / 2.0,
                                 'wedge_centre_deg': None if not lostiv else
                                 wrap180((lostiv[0][0] + lostiv[0][1]) / 2.0)
                                 if len(lostiv) == 1 else None}
        row['device_interval_deg'] = None if sb is None else (
            None if achieved is None else [achieved[0], achieved[1]])
        row['device_free'] = sb is None
        hyp = {}
        for cap in HYPOTHETICAL_CAPS:
            hyp['%.0f' % cap] = (not problems) or (
                cls == 'over_cap' and rng <= cap + 1e-6 and sb is not None and engaged
                and achieved is not None and len(problems) == 1)
        row['would_pass_at_cap'] = hyp
        row['pass'] = not problems
        row['problems'] = [txt for _c, txt in problems]
        row['codes'] = [c for c, _t in problems]
        joints.append(row)
        for c, txt in problems:
            reasons.append('%s (%s): %s' % (lab, jn, txt))
            codes.append(c)
    return {'pass': all(r['pass'] for r in joints), 'reasons': reasons, 'codes': codes,
            'joints': joints,
            'joints_full_range': sum(1 for r in joints if r['pass']),
            'joints_total': len(joints),
            'classes': dict((c, sum(1 for r in joints if r['class'] == c))
                            for c in ('stop', 'over_cap', 'turns')),
            'degrees_lost': sum(r['range_lost_deg'] for r in joints),
            'would_pass_at_cap': dict(('%.0f' % cap, all(r['would_pass_at_cap']['%.0f' % cap]
                                                         for r in joints))
                                      for cap in HYPOTHETICAL_CAPS),
            'coverage_mean': sum(r['coverage'] for r in joints) / max(1, len(joints))}


def rule4(dump, model, urdf, r3=None):
    if model is None:
        return {'pass': False, 'reasons': ['no plan'], 'codes': ['R4 no plan'],
                'evaluated': False}
    names = list(model.entry['arm_joints'])
    n = model.n
    iv = intervals(model, urdf, names, r3)
    ref = [math.radians(v[2]) for v in iv]
    witnesses = {}
    counts = {'home': 0, 'single': 0, 'pair': 0, 'random': 0}
    pair_checks = [0]

    def check(q, pairs, kind=None):
        Ts = model.body_T(q)
        found = []
        for (bi, bj) in pairs:
            pair_checks[0] += 1
            for pa, pb, hit in model.pair_hits(bi, bj, Ts):
                key = ' x '.join(sorted((pa.name, pb.name)))
                found.append(key)
                if kind is not None and key not in witnesses:
                    witnesses[key] = {'pair': key, 'kind': kind,
                                      'pose_deg': [round(math.degrees(v), 3) for v in q],
                                      '_hit': (hit, Ts[bi], Ts[bj])}
        if kind is not None:
            counts[kind] += 1
        return found

    def with_q(k, qd, base=None):
        q = list(ref if base is None else base)
        q[k] = math.radians(qd)
        return q

    all_pairs = [(i, j) for i in range(n + 1) for j in range(i + 1, n + 1)]
    home_hits = check(ref, all_pairs, 'home')
    alone = {}
    for k in range(n):
        a, b, r0, turn = iv[k]
        pairs = [(i, j) for i in range(k + 1) for j in range(k + 1, n + 1)]
        qs = sorted(set(grid(a, b, SINGLE_STEP_DEG) + [r0]))
        if turn:
            qs = [x for x in qs if x < 180.0 - 1e-9]
        hit = {}
        # nearest the reference pose first, so each pair's witness is its first contact
        for qd in sorted(qs, key=lambda x: abs(wrap180(x - r0)) if turn else abs(x - r0)):
            hit[qd] = check(with_q(k, qd), pairs, 'single')
        ivs = []
        prev_hit = False
        for qd in qs:
            if hit[qd]:
                if prev_hit:
                    ivs[-1][1] = qd
                else:
                    ivs.append([qd, qd])
            prev_hit = bool(hit[qd])
        row = {'swept_deg': [a, b], 'full_turn': turn, 'reference_deg': r0,
               'samples': len(qs), 'step_deg': SINGLE_STEP_DEG,
               'blocked_deg': [[round(u, 2), round(v, 2)] for u, v in ivs]}
        if turn:
            row['free_share'] = 1.0 - sum(1 for x in qs if hit[x]) / float(len(qs))
        else:
            ends = {}
            for side in (-1, 1):
                seq = sorted([x for x in qs if (x - r0) * side >= 0], key=lambda x: abs(x - r0))
                prev, contact = None, None
                for qd in seq:
                    if hit[qd]:
                        if prev is None:
                            contact = {'deg': r0, 'by': sorted(set(hit[qd]))}
                        else:
                            lo_, hi_ = prev, qd
                            while abs(hi_ - lo_) > 0.05:
                                mid = (lo_ + hi_) / 2.0
                                if check(with_q(k, mid), pairs):
                                    hi_ = mid
                                else:
                                    lo_ = mid
                            contact = {'deg': round(hi_, 2),
                                       'by': sorted(set(check(with_q(k, hi_), pairs)))}
                        break
                    prev = qd
                ends['down' if side < 0 else 'up'] = contact
            row['first_contact'] = ends
            lo_f = a if ends['down'] is None else ends['down']['deg']
            hi_f = b if ends['up'] is None else ends['up']['deg']
            row['free_share'] = max(0.0, hi_f - lo_f) / max(1e-9, b - a)
        alone[names[k]] = row
    for k in range(n - 1):
        a1, b1, _r1, t1 = iv[k]
        a2, b2, _r2, t2 = iv[k + 1]
        pairs = [(i, j) for i in range(n + 1) for j in range(i + 1, n + 1)
                 if (i <= k < j) or (i <= k + 1 < j)]
        g1 = [x for x in grid(a1, b1, PAIR_STEP_DEG) if not (t1 and x >= 180.0 - 1e-9)]
        g2 = [x for x in grid(a2, b2, PAIR_STEP_DEG) if not (t2 and x >= 180.0 - 1e-9)]
        for x in g1:
            for y in g2:
                q = list(ref)
                q[k], q[k + 1] = math.radians(x), math.radians(y)
                check(q, pairs, 'pair')
    rnd = random.Random(RANDOM_SEED)
    free = 0
    colliding = []
    for _ in range(RANDOM_POSES):
        q = [math.radians(rnd.uniform(v[0], v[1])) for v in iv]
        if not check(q, all_pairs, 'random'):
            free += 1
        else:
            colliding.append([math.degrees(v) for v in q])
    robot = RobotModel(urdf, model.entry)
    robot_note = {'could_tell': robot.usable,
                  'why_not': robot.why,
                  'scope': 'robot base-to-tip chain links, non-adjacent pairs, own GJK'}
    if robot.usable:
        robot_note['witnesses_robot_also_collides'] = sum(
            1 for w in witnesses.values() if w['kind'] != 'home' and robot.collides(w['pose_deg']))
        robot_note['witnesses_checked'] = sum(1 for w in witnesses.values()
                                              if w['kind'] != 'home')
        robot_note['random_colliding_poses_robot_also_collides'] = sum(
            1 for q in colliding if robot.collides(q))
        robot_note['random_colliding_poses'] = len(colliding)
    order = ['home', 'single', 'pair', 'random']
    wl = []
    for key in sorted(witnesses, key=lambda kk: (order.index(witnesses[kk]['kind']), kk)):
        w = witnesses[key]
        (p, qp), Ti, Tj = w.pop('_hit')
        w['depth_mm'] = round(overlap_depth(p, Ti, qp, Tj), 2)
        wl.append(w)
    reasons = ['%s at %s (%s, overlap about %.1f mm)' % (w['pair'], fmt_pose(w['pose_deg']),
                                                        w['kind'], w['depth_mm']) for w in wl]
    code_of = {'home': 'R4 collision at the reference pose',
               'single': 'R4 collision, one joint alone',
               'pair': 'R4 collision, neighbouring joints',
               'random': 'R4 collision, random whole-arm pose'}
    total = sum(counts.values())
    return {'pass': not wl, 'evaluated': True, 'reasons': reasons,
            'codes': [code_of[w['kind']] for w in wl],
            'statement': ('no collision found in %d poses (one joint alone at %.1f deg steps, '
                          'neighbouring pairs on a %.1f deg grid, %d random whole-arm poses, '
                          'seed %d); a sampled sweep finds collisions, it does not prove '
                          'there are none' % (total, SINGLE_STEP_DEG, PAIR_STEP_DEG,
                                              RANDOM_POSES, RANDOM_SEED)) if not wl else
            ('%d colliding part pairs found in %d poses' % (len(wl), total)),
            'poses': counts, 'body_pair_checks': pair_checks[0],
            'collision_free_share_random': free / float(RANDOM_POSES),
            'home_collisions': sorted(set(home_hits)), 'alone': alone,
            'free_range_alone_mean': sum(r['free_share'] for r in alone.values())
            / max(1, len(alone)),
            'witnesses': wl, 'exempt_pairs': model.exempt_list, 'robot_self_collision': robot_note,
            'reference_pose_deg': [round(v[2], 3) for v in iv],
            'swept_deg': [[round(v[0], 3), round(v[1], 3), bool(v[3])] for v in iv]}


def grid(a, b, step):
    out = []
    x = a
    while x < b - 1e-9:
        out.append(x)
        x += step
    out.append(b)
    return out


def fmt_pose(qd):
    return '(' + ', '.join('%.1f' % v for v in qd) + ') deg'


def rule5(dump, model):
    if model is None:
        return {'pass': False, 'reasons': ['no plan'], 'codes': ['R5 no plan']}
    reasons, links = [], []
    M = model.M
    box = M['actuator_box']
    mo = M['opening_margin']
    ins = M['inserts']
    rh = M['rotor_holes']
    Ts = model.body_T([math.radians(sweep_interval(model.urdf.joints[m['joint']])[2])
                       for m in model.mods])
    bed = []
    for L in model.links:
        if L['status'] != 'planned':
            continue
        row = {'name': L['name']}
        ia, ib = model.link_module(L)
        if ia is None or ib is None:
            row['not_measured'] = 'not attached to two modules (rule 1)'
            links.append(row)
            continue
        FA, FB = model.frames[ia], model.frames[ib]
        P = L['plate']
        PR = tuple(tuple(float(v) for v in r) for r in P['R'])
        PO = tuple(float(v) for v in P['origin'])
        poly = [tuple(p) for p in P['outline_xy']]
        osegs = P.get('outline')
        ox = (box['x'][0] - mo, box['x'][1] + mo)
        oy = (box['y'][0] - mo, box['y'][1] + mo)
        webs, rings_p, to_ribbon = {}, [], {}
        for face, fz in (('free', min(P['z'])), ('mating', max(P['z']))):
            # wherever the ribbon crosses this face from outside the plate (measured, no
            # label read): the opening has to keep its web to it as well
            foot = [sgm for sgm in ribbon_footprint(L, PR, PO, fz)
                    if point_in_poly(sgm[0], poly) or point_in_poly(sgm[1], poly)]
            quad = [face_point(FB, PR, PO, (x, y), fz) for x, y in
                    ((ox[0], oy[0]), (ox[1], oy[0]), (ox[1], oy[1]), (ox[0], oy[1]))]
            wmin, outside = None, False
            for k in range(4):
                a, b = quad[k], quad[(k + 1) % 4]
                steps = max(2, int(norm((b[0] - a[0], b[1] - a[1], 0.0)) / 0.1) + 1)
                for s in range(steps):
                    p = (a[0] + (b[0] - a[0]) * s / (steps - 1.0),
                         a[1] + (b[1] - a[1]) * s / (steps - 1.0))
                    if not point_in_poly(p, poly):
                        outside = True
                    d = outline_dist(p, osegs, poly)
                    wmin = d if wmin is None or d < wmin else wmin
            webs[face] = -wmin if outside else wmin
            if foot:
                # a face entry: the opening also has to stay clear of where the ribbon
                # enters that face (the solids measure this one on link_Y45: 9.300)
                dr = None
                for k in range(4):
                    a, b = quad[k], quad[(k + 1) % 4]
                    steps = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.1) + 1)
                    for s in range(steps):
                        p = (a[0] + (b[0] - a[0]) * s / (steps - 1.0),
                             a[1] + (b[1] - a[1]) * s / (steps - 1.0))
                        d = footprint_dist(p, foot)
                        dr = d if dr is None or d < dr else dr
                if any(point_in_poly(a, quad) or point_in_poly(b, quad) for a, b in foot):
                    dr = -dr
                to_ribbon[face] = dr
            # insert rings on this face
            centres = []
            for a in ins['angles_deg']:
                hb = (ins['radius'] * math.cos(math.radians(a)),
                      ins['radius'] * math.sin(math.radians(a)))
                centres.append((a, face_point(FB, PR, PO, hb, fz), hb))
            for a, c2, hb in centres:
                bounds = [('plate outline', outline_dist(c2, osegs, poly)
                           if point_in_poly(c2, poly) else -outline_dist(c2, osegs, poly)),
                          ('actuator opening', rect_dist(hb, ox[0], ox[1], oy[0], oy[1]))]
                for a2, c3, _h in centres:
                    if a2 != a:
                        bounds.append(('insert at %.0f' % a2,
                                       math.hypot(c3[0] - c2[0], c3[1] - c2[1]) - ins['hole_r']))
                if foot:
                    bounds.append(('ribbon footprint', footprint_dist(c2, foot)))
                why, d = min(bounds, key=lambda t: t[1])
                rings_p.append({'face': face, 'insert_deg': a, 'ring': d - ins['hole_r'],
                                'bound': why})
        row['web'] = webs
        row['opening_to_ribbon'] = to_ribbon
        wm = min(list(webs.values()) + list(to_ribbon.values()))
        row['web_min'] = wm
        if wm < WEB_MIN_MM - MEAS_TOL_MM:
            reasons.append('%s: web %.3f mm round the actuator opening (need %.1f; plate free '
                           'face %.3f, mating face %.3f%s)'
                           % (L['name'], wm, WEB_MIN_MM, webs['free'], webs['mating'],
                              ''.join(', to the ribbon on the %s face %.3f' % (f, v)
                                      for f, v in sorted(to_ribbon.items()))))
        # rotor pad rings, both faces (the planner's own rule, armgen.hole_flat_rings)
        rr = rotor_pad_rings(L, model, FA)
        row['rings'] = rr + rings_p
        rmin = min(r['ring'] for r in row['rings'])
        if rmin < RING_MIN_MM - MEAS_TOL_MM:
            worst = min(row['rings'], key=lambda r: r['ring'])
            reasons.append('%s: screw ring %.3f mm (need %.1f) at %s, bounded by the %s'
                           % (L['name'], rmin, RING_MIN_MM,
                              ('pad hole %.0f deg' % worst['hole_deg']) if 'hole_deg' in worst
                              else ('insert %.0f deg, %s face' % (worst['insert_deg'],
                                                                  worst['face'])),
                              worst['bound']))
        # bend radius rule
        W = float(L['section']['width'])
        Tk = float(L['section']['thickness'])
        row['section_mm'] = [W, Tk]
        if W < SECTION_MIN_W_MM - MEAS_TOL_MM or Tk < SECTION_MIN_T_MM - MEAS_TOL_MM:
            reasons.append('%s: ribbon section %.2f x %.2f mm, under the smallest printed link '
                           'body %.1f x %.1f (exo-link.md)' % (L['name'], W, Tk,
                                                              SECTION_MIN_W_MM, SECTION_MIN_T_MM))
        bends = []
        frames = transported(L)
        row['section_model_twist_deg'] = section_model_twist(L)
        for k, sg in enumerate(L['centre_line']):
            if sg['type'] != 'arc':
                continue
            c, r, kax, e1, e2, theta = arc_info(sg)
            n0 = frames[k][0]
            t0 = e2
            wd = cross(t0, n0)
            to_c = mul(e1, -1.0)
            support = Tk / 2.0 * abs(dot(to_c, n0)) + W / 2.0 * abs(dot(to_c, wd))
            wall = r - support
            bends.append({'segment': k, 'r': r, 'turn_deg': math.degrees(theta),
                          'inside_wall_r': wall})
            if r < BEND_R_MIN_MM - MEAS_TOL_MM or wall < BEND_WALL_MIN_MM - MEAS_TOL_MM:
                reasons.append('%s: bend %d has centre line r %.2f and inside wall r %.2f '
                               '(need %.1f and %.1f)' % (L['name'], k, r, wall, BEND_R_MIN_MM,
                                                         BEND_WALL_MIN_MM))
        row['bends'] = bends
        # screws: no plate or wall on a screw or its head (home pose, every part of the arm
        # except the pad the head sits in / the plate the insert head sits on)
        body = ia + 1
        T = Ts[body]
        covered = []
        own = set(p.name for p in model.parts if p.name.split('.')[0] == L['name'])
        hc = [(a, (rh['radius'] * math.cos(math.radians(a)),
                   rh['radius'] * math.sin(math.radians(a)))) for a in rh['angles_deg']]
        for a, c2 in hc:
            # the whole head, seat to top, against every other part of the arm; against the
            # link's own ribbon, plate and stop only above the pad face (below it the
            # counterbore is cut through the link's own material)
            hcen = xf(FA, (c2[0], c2[1], 0.0))
            env = Prim('cyl', (rh['cbore_r'], rh['seat_z'], rh['seat_z'] + M3_HEAD_H), FA[0],
                       hcen, erode=False)
            hit = envelope_hits(model, env, T, skip=own, Ts=Ts)
            env2 = Prim('cyl', (rh['cbore_r'], DOC_PAD_FACE_Z + 0.01,
                                rh['seat_z'] + M3_HEAD_H), FA[0], hcen, erode=False)
            hit += envelope_hits(model, env2, T, skip=set(model.p_names) - (
                own - {'%s.pad' % L['name'], '%s.rotor_heads' % L['name'],
                       '%s.top' % L['name']}), Ts=Ts)
            if hit:
                covered.append('rotor pad M3 at %.0f deg under %s' % (a, ', '.join(hit)))
        for a in ins['angles_deg']:
            hb = (ins['radius'] * math.cos(math.radians(a)),
                  ins['radius'] * math.sin(math.radians(a)), 0.0)
            fz = min(P['z'])
            env = Prim('cyl', (M3_HEAD_R + INSERT_HEAD_CLEAR, fz - M3_HEAD_H, fz - 0.01),
                       FB[0], xf(FB, hb), erode=False)
            hit = envelope_hits(model, env, T, skip=('%s.plate' % L['name'],
                                                     '%s.insert_heads' % L['name']), Ts=Ts)
            if hit:
                covered.append('insert M3 at %.0f deg under %s' % (a, ', '.join(hit)))
        row['screws_covered'] = covered
        for c_ in covered:
            reasons.append('%s: %s' % (L['name'], c_))
        # bed fit (information)
        row['bed'] = bed_fit(model, L)
        bed.append(row['bed']['fits'])
        links.append(row)
    E = getattr(model, 'end_link', None)
    if E is not None:
        # the end link: each rotor M3 head and the straight driver path over it, up to the
        # mount face, clear of every part but its own pad, top and heads (the block's slots)
        FA = model.frames[model.end_attach]
        T = Ts[model.end_attach + 1]
        nm = E.get('name') or 'end_link'
        own = set('%s.%s' % (nm, k) for k in ('pad', 'top', 'rotor_heads'))
        z1 = max((E.get('mount') or {}).get('z') or [rh['seat_z'] + M3_HEAD_H])
        row = {'name': nm, 'end_link': True}
        covered = []
        for a in rh['angles_deg']:
            c2 = (rh['radius'] * math.cos(math.radians(a)),
                  rh['radius'] * math.sin(math.radians(a)))
            env = Prim('cyl', (rh['cbore_r'], rh['seat_z'], max(z1, rh['seat_z'] + M3_HEAD_H)),
                       FA[0], xf(FA, (c2[0], c2[1], 0.0)), erode=False)
            hit = envelope_hits(model, env, T, skip=own, Ts=Ts)
            if hit:
                covered.append('rotor pad M3 at %.0f deg (head or driver path to the mount '
                               'face) under %s' % (a, ', '.join(hit)))
        row['screws_covered'] = covered
        for c_ in covered:
            reasons.append('%s: %s' % (nm, c_))
        row['rings'] = rotor_pad_rings(E, model, FA)
        # the tool's flange holes and dowel pin on the mount face (gen-v3): each one's ring to
        # the block's outline and to the others, the same 2.0 mm rule
        mo = E.get('mount') or {}
        outline = [tuple(p_) for p_ in (mo.get('outline_xy') or [])]
        feats = [('flange hole', (h['x'], h['y']), h['r']) for h in mo.get('holes') or []]
        if mo.get('pin'):
            feats.append(('dowel pin', (mo['pin']['x'], mo['pin']['y']), mo['pin']['r']))
        for nm_, c_, r_ in feats:
            bounds = []
            if len(outline) >= 3:
                d_ = poly_boundary_dist(c_, outline)
                bounds.append(('mount block outline', (d_ if point_in_poly(c_, outline)
                                                       else -d_) - r_))
            for nm2, c2_, r2_ in feats:
                if c2_ != c_:
                    bounds.append((nm2, math.hypot(c_[0] - c2_[0], c_[1] - c2_[1]) - r_ - r2_))
            if bounds:
                why_, d_ = min(bounds, key=lambda b_: b_[1])
                row['rings'].append({'face': 'mount face', 'feature': nm_,
                                     'hole_deg': math.degrees(math.atan2(c_[1], c_[0])),
                                     'ring': d_, 'bound': why_})
        worst = min(row['rings'], key=lambda r: r['ring'])
        if worst['ring'] < RING_MIN_MM - MEAS_TOL_MM:
            bad = [r for r in row['rings'] if r['ring'] < RING_MIN_MM - MEAS_TOL_MM]
            reasons.append('%s: screw ring %.3f mm (need %.1f) at %s %.0f deg, %s, bounded '
                           'by the %s (%d holes under %.1f)'
                           % (nm, worst['ring'], RING_MIN_MM, worst.get('feature', 'pad hole'),
                              worst['hole_deg'], worst['face'], worst['bound'], len(bad),
                              RING_MIN_MM))
        links.append(row)
    codes = []
    for r in reasons:
        codes.append('R5 section under the smallest printed link' if 'ribbon section' in r else
                     'R5 web under 3.0' if ': web ' in r else
                     'R5 screw ring under 2.0' if 'screw ring' in r else
                     'R5 bend radius' if ': bend ' in r else
                     'R5 plate or wall on a screw head')
    return {'pass': not reasons, 'reasons': reasons, 'codes': codes, 'links': links,
            'bed_fit_all': all(bed) if bed else None}


def rotor_pad_rings(L, model, FA):
    """The flat seating ring round each rotor M3 hole, mm beyond the hole edge, on both faces
    of the rotor pad, as armgen.hole_flat_rings measures it for every link: on the outer face
    to the pad rim, the other holes and whatever of the part's own material rises from that
    face (a ribbon leaving the plane, an end link's mount block); on the rotor-side face to the
    rim, the other holes and the part's own stop block."""
    rh = model.M['rotor_holes']
    hr = rh['hole_r']
    pz0, pz1 = min(L['pad']['z']), max(L['pad']['z'])
    hc = [(a, (rh['radius'] * math.cos(math.radians(a)),
               rh['radius'] * math.sin(math.radians(a)))) for a in rh['angles_deg']]
    pad_poly = L['pad'].get('outline_xy')
    foot = []
    if L.get('centre_line'):
        foot = [sg for sg in ribbon_footprint(L, FA[0], FA[1], pz1)
                if max(math.hypot(*sg[0]), math.hypot(*sg[1])) > DOC_BORE_R]
    mount = [tuple(p) for p in ((L.get('mount') or {}).get('outline_xy') or [])]
    sb = L.get('stop_block')
    sector = []
    if sb:
        n = max(2, int(2.0 * sb['half_deg']) + 1)
        for k in range(n):
            ang = math.radians(sb['centre_deg'] - sb['half_deg'] + 2.0 * sb['half_deg'] * k /
                               (n - 1))
            for r in (sb['r_in'], sb['r_out']):
                sector.append((r * math.cos(ang), r * math.sin(ang)))
        for k in range(21):
            r = sb['r_in'] + (sb['r_out'] - sb['r_in']) * k / 20.0
            for ang in (sb['centre_deg'] - sb['half_deg'], sb['centre_deg'] + sb['half_deg']):
                sector.append((r * math.cos(math.radians(ang)), r * math.sin(math.radians(ang))))
    out = []
    for face in ('pad outer', 'pad rotor side'):
        for a, c2 in hc:
            if pad_poly:
                pp = [tuple(p) for p in pad_poly]
                ps = L['pad'].get('outline')
                rim = outline_dist(c2, ps, pp) if point_in_poly(c2, pp) else \
                    -outline_dist(c2, ps, pp)
            else:
                rim = float(L['pad']['r']) - math.hypot(*c2)
            bounds = [('pad rim', rim)] + [('hole at %.0f' % a2, math.hypot(c3[0] - c2[0],
                                                                         c3[1] - c2[1]) - hr)
                                           for a2, c3 in hc if a2 != a]
            if face == 'pad outer':
                if foot:
                    bounds.append(('ribbon leaving the pad face', footprint_dist(c2, foot)))
                if len(mount) >= 3:
                    dm = poly_boundary_dist(c2, mount)
                    bounds.append(('mount block', -dm if point_in_poly(c2, mount) else dm))
            elif sector:
                bounds.append(('own stop block', min(math.hypot(c2[0] - x, c2[1] - y)
                                                     for x, y in sector)))
            why, d = min(bounds, key=lambda t_: t_[1])
            out.append({'face': face, 'hole_deg': a, 'ring': d - hr, 'bound': why})
    return out


def face_point(FB, PR, PO, xy_b, fz):
    """Where the line through (x, y) of module b along z_b meets the plate face z = fz,
    in plate-frame (x, y)."""
    zb = col(FB[0], 2)
    p0 = xf(FB, (xy_b[0], xy_b[1], 0.0))
    zp = col(PR, 2)
    denom = dot(zb, zp)
    s = (fz - dot(sub(p0, PO), zp)) / denom
    w = add(p0, mul(zb, s))
    loc = mtv(PR, sub(w, PO))
    return (loc[0], loc[1])


def ribbon_footprint(L, PR, PO, fz, step=0.05):
    """Where the swept ribbon crosses the plate face z = fz (plate frame), as short 2D
    segments: each section rectangle, every `step` mm along the path, cut by the face."""
    W = float(L['section']['width'])
    T = float(L['section']['thickness'])
    zp = col(PR, 2)
    out = []
    for p, _tt, n, wd in section_walk(L, step):
        # skip sections far from the face plane
        if abs(dot(sub(p, PO), zp) - fz) > math.hypot(W, T):
            continue
        cs = []
        for sw, sn in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            q = add(p, add(mul(wd, sw * W / 2.0), mul(n, sn * T / 2.0)))
            cs.append(mtv(PR, sub(q, PO)))
        # only a section that really crosses the face (corners more than FLUSH_TOL_MM on
        # both sides): material lying in the plate's own plane is plate, not a crossing
        if not (min(c[2] for c in cs) < fz - FLUSH_TOL_MM and
                max(c[2] for c in cs) > fz + FLUSH_TOL_MM):
            continue
        pts = []
        for k in range(4):
            a, b = cs[k], cs[(k + 1) % 4]
            if (a[2] - fz) * (b[2] - fz) <= 0 and abs(a[2] - b[2]) > 1e-12:
                s = (fz - a[2]) / (b[2] - a[2])
                pts.append((a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s))
        if len(pts) >= 2:
            out.append((pts[0], pts[-1]))
    return out


def footprint_dist(p, segs):
    return min(seg_dist(p, a, b) for a, b in segs)


def hull2d(pts):
    pts = sorted(set(pts))
    if len(pts) <= 2:
        return pts

    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cr(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def poly_dist_or_inside(p, poly):
    if len(poly) >= 3 and point_in_poly(p, poly):
        return -poly_boundary_dist(p, poly)
    return poly_boundary_dist(p, poly)


def envelope_hits(model, env, T_env, skip, Ts):
    out = []
    for part in model.parts:
        if part.name in skip:
            continue
        Tp = Ts[part.body]
        if norm(sub(xf(T_env, env.c), xf(Tp, part.c))) > env.r + part.r:
            continue
        for p in part.prims:
            if norm(sub(xf(T_env, env.c), xf(Tp, p.c))) > env.r + p.r:
                continue
            q = p.ero if p.ero is not None else p
            if gjk(Placed(env, T_env), Placed(q, Tp)):
                out.append(part.name)
                break
    return out


def bed_fit(model, L):
    """Information: the link laid on its largest face (the thinnest of the six axis
    directions of frame A and of the plate frame taken as up), its footprint the minimum area
    rectangle in that plane (1 deg steps), and whether it fits each bed in BEDS lying
    straight (along the bed edges) or at any angle in the bed plane (on the diagonal, 0.5 deg
    steps). Proxy extents; rounds left out."""
    pts = []
    for part in model.parts:
        if not part.name.startswith(L['name'] + '.') or part.role in ('rotor_heads',
                                                                      'insert_heads', 'top'):
            continue
        for p in part.prims:
            pts.extend(prim_vertices(p))
    ia = model.link_module(L)[0]
    if ia is None:
        return {'extent_mm': None, 'fits': None}
    PR = tuple(tuple(float(v) for v in r) for r in L['plate']['R'])
    best = None
    for R0 in (model.frames[ia][0], PR):
        for k in range(3):
            up = col(R0, k)
            e1 = col(R0, (k + 1) % 3)
            e2 = cross(up, e1)
            hs = [dot(v, up) for v in pts]
            h = max(hs) - min(hs)
            if best is not None and h > best[0] + 1e-9:
                continue
            xy = [(dot(v, e1), dot(v, e2)) for v in pts]
            for s in range(90):
                c, sn = math.cos(math.radians(s)), math.sin(math.radians(s))
                xs = [x * c + y * sn for x, y in xy]
                ys = [-x * sn + y * c for x, y in xy]
                a_, b_ = max(xs) - min(xs), max(ys) - min(ys)
                l, w = max(a_, b_), min(a_, b_)
                cand = (h, l * w, l, w)
                if best is None or (cand[0] < best[0] - 1e-9) or \
                        (abs(cand[0] - best[0]) <= 1e-9 and cand[1] < best[1]):
                    best = cand
    h, _area, l, w = best
    out = {'extent_mm': [round(h, 1), round(w, 1), round(l, 1)]}
    for name, (bx, by, bz) in sorted(BEDS.items()):
        straight = h <= bz and ((l <= bx and w <= by) or (l <= by and w <= bx))
        diag = straight
        if h <= bz and not straight:
            for s in range(1, 180):
                th = math.radians(0.5 * s)
                if (l * math.cos(th) + w * math.sin(th) <= bx
                        and l * math.sin(th) + w * math.cos(th) <= by):
                    diag = True
                    break
        out[name] = {'straight': straight, 'diagonal': diag}
    out['fits'] = all(v['straight'] or v['diagonal'] for k, v in out.items()
                      if k in BEDS)
    return out


def prim_vertices(p):
    out = []
    if p.kind == 'box':
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    out.append(add(mv(p.R, (sx * p.dims[0], sy * p.dims[1], sz * p.dims[2])),
                                   p.t))
    elif p.kind == 'cyl':
        r, z0, z1 = p.dims
        for k in range(16):
            a = 2 * math.pi * k / 16
            for z in (z0, z1):
                out.append(add(mv(p.R, (r * math.cos(a), r * math.sin(a), z)), p.t))
    elif p.kind == 'prism':
        poly, z0, z1 = p.dims
        for (x, y) in poly:
            for z in (z0, z1):
                out.append(add(mv(p.R, (x, y, z)), p.t))
    elif p.kind == 'hull':
        out.extend(add(mv(p.R, q), p.t) for q in p.dims[0])
    return out


def graded(dump, model, r1, r3, r4, ws, r5):
    g = {'links_planned': r1['links_planned'], 'links_needed': r1['links_needed'],
         'links_share': (r1['links_planned'] / float(r1['links_needed'])
                         if r1['links_needed'] else None)}
    if r3.get('joints'):
        g['joints_full_range_share'] = r3['joints_full_range'] / float(r3['joints_total'])
        g['range_coverage'] = r3['coverage_mean']
        g['degrees_lost'] = r3['degrees_lost']
    if ws and ws.get('evaluated'):
        for k in ('C_pos', 'C_pose', 'C_conf', 'C_task', 'C_pos_cf', 'C_pose_cf', 'C_conf_cf',
                  'C_task_cf', 'C_conf_closed_form'):
            if ws.get(k) is not None:
                g[k] = ws[k]
    if r4.get('evaluated'):
        g['collision_free_share'] = r4['collision_free_share_random']
        g['free_range_alone'] = r4['free_range_alone_mean']
    if model is not None:
        vol = 0.0
        for L in model.links:
            if L['status'] != 'planned':
                continue
            vol += link_volume(model, L)
        n = model.n
        printed_links = vol / 1000.0 * PLA_G_CM3
        module_g = (STATOR_CM3 + BOTTOM_CM3) * PLA_G_CM3 + XL330_G + BEARING_G
        g['moving_mass_g'] = round(printed_links + module_g * (n - 1)
                                   + BOTTOM_CM3 * PLA_G_CM3, 1)
        g['links_mass_g'] = round(printed_links, 1)
        planned = sum(1 for L in model.links if L['status'] == 'planned')
        g['printed_parts'] = planned + 2 * n
        beds = [L['bed'] for L in r5.get('links', []) if L.get('bed')]
        if beds:
            g['longest_link_mm'] = max(b['extent_mm'][2] for b in beds)
            names = [L['name'] for L in r5.get('links', []) if L.get('bed')]
            g['longest_link'] = names[max(range(len(beds)),
                                          key=lambda i: beds[i]['extent_mm'][2])]
            for pn in sorted(BEDS):
                g['bed_%s_all_straight' % pn] = all(b[pn]['straight'] for b in beds)
                g['bed_%s_all_fit' % pn] = all(b[pn]['straight'] or b[pn]['diagonal']
                                               for b in beds)
                g['bed_%s_fit_neither' % pn] = [n for n, b in zip(names, beds)
                                                if not (b[pn]['straight'] or b[pn]['diagonal'])]
        g['parts_total'] = planned + 4 * n
        g['screws'] = planned * 7
    return g


def link_volume(model, L):
    """mm3 of the link's proxies: pad + stop + top + ribbon + plate (less the opening), with
    the ribbon's length inside the pad and inside an edge plate taken off once."""
    W = float(L['section']['width'])
    T = float(L['section']['thickness'])
    pz0, pz1 = L['pad']['z']
    pad_r = float(L['pad']['r'])
    v = math.pi * pad_r ** 2 * (pz1 - pz0)
    ft = model.M['fused_top']
    v += math.pi * ft['disk_r'] ** 2 * (ft['disk_z'][1] - ft['disk_z'][0])
    v += math.pi * ft['journal_r'] ** 2 * (ft['journal_z'][1] - ft['journal_z'][0])
    sb = L.get('stop_block')
    if sb:
        v += math.radians(2 * sb['half_deg']) / 2.0 * (sb['r_out'] ** 2 - sb['r_in'] ** 2) \
            * (sb['z'][1] - sb['z'][0])
    # ribbon length outside the pad disk and outside the plate slab, sampled at 1 mm
    P = L['plate']
    PR = tuple(tuple(float(x) for x in r) for r in P['R'])
    PO = tuple(float(x) for x in P['origin'])
    poly = [tuple(p) for p in P['outline_xy']]
    ia = model.link_module(L)[0]
    if ia is None:
        return 0.0
    FA = model.frames[ia]
    free_len = 0.0
    for p, ds in centre_samples(L, 1.0):
        a = mtv(FA[0], sub(p, FA[1]))
        if math.hypot(a[0], a[1]) <= pad_r and pz0 <= a[2] <= pz1:
            continue
        b = mtv(PR, sub(p, PO))
        if P['z'][0] <= b[2] <= P['z'][1] and point_in_poly((b[0], b[1]), poly):
            continue
        free_len += ds
    v += free_len * W * T
    area = abs(poly_area([tuple(p) for p in P['outline_xy']]))
    box = model.M['actuator_box']
    mo = model.M['opening_margin']
    opening = (box['x'][1] - box['x'][0] + 2 * mo) * (box['y'][1] - box['y'][0] + 2 * mo)
    v += max(0.0, area - opening) * (P['z'][1] - P['z'][0])
    return v


def wilson(k, n, z=None):
    """Wilson score interval of a share k / n (z = C_POSE_Z)."""
    if n <= 0:
        return 0.0, 1.0
    z = C_POSE_Z if z is None else z
    p = k / float(n)
    den = 1.0 + z * z / n
    c = (p + z * z / (2.0 * n)) / den
    h = z * math.sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / den
    return max(0.0, c - h), min(1.0, c + h)


def solve_linear(A, b):
    """Gaussian elimination with partial pivoting (small dense systems)."""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-18:
            return None
        M[c], M[p] = M[p], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            if f:
                for k in range(c, n + 1):
                    M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
    return x


def rot_log(R):
    """Axis-angle vector of a rotation matrix (rad)."""
    c = max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1.0) / 2.0))
    a = math.acos(c)
    if a < 1e-9:
        return (0.0, 0.0, 0.0)
    if math.pi - a < 1e-6:
        # near a half turn: axis from the diagonal
        x = math.sqrt(max(0.0, (R[0][0] + 1.0) / 2.0))
        y = math.sqrt(max(0.0, (R[1][1] + 1.0) / 2.0))
        z = math.sqrt(max(0.0, (R[2][2] + 1.0) / 2.0))
        if x >= y and x >= z:
            y, z = math.copysign(y, R[0][1]), math.copysign(z, R[0][2])
        elif y >= z:
            x, z = math.copysign(x, R[0][1]), math.copysign(z, R[1][2])
        else:
            x, y = math.copysign(x, R[0][2]), math.copysign(y, R[1][2])
        return mul(unit((x, y, z)), a)
    k = a / (2.0 * math.sin(a))
    return ((R[2][1] - R[1][2]) * k, (R[0][2] - R[2][0]) * k, (R[1][0] - R[0][1]) * k)


def mt(R):
    return tuple(tuple(R[j][i] for j in range(3)) for i in range(3))


class Workspace(object):
    """Coverage scores (EXO-549 names; rule 4 of criteria v1 is C_pose_cf).

    TARGETS. Robot shapes drawn uniformly in the ORIGINAL URDF joint box, each joint of more
    than one turn taken over one turn starting at its lower limit (angles a turn apart give the
    same pose, so the wider range would count those poses twice), a continuous joint over one
    turn; shapes where the robot hits itself are redrawn when a robot collision model exists
    (YAM's meshes, Sawyer's URDF primitives), otherwise kept (stated). The target is the
    robot's FLANGE frame (`flange_link`) by this file's URDF FK. This weights a pose by the
    number of robot shapes that reach it: a stated measure, not a uniform measure on poses.

    DEVICE. The exo's own product of exponentials, each joint inside its stop interval (a
    joint with no stop turns freely), carrying the robot's flange frame rigidly on its last
    rotor body (the physical mount is rule 2's).

    WITNESSES. Every witness, the same joint angles included, is confirmed by the device's
    forward kinematics: its flange within C_POSE_TOL_MM and C_POSE_TOL_DEG of the target.
    Search: the same shape, then damped least squares from the clamped shape and the
    C_IK_SEEDS nearest device samples, then, for a target still open, C_IK_SEEDS2 more seeds
    at C_IK_ITERS2 steps; solutions within C_DEDUPE_DEG of one already checked are skipped;
    up to C_CF_TRIES distinct solutions are checked for device collisions.
    REACHABLE FROM HOME (Fable EXO-580). Home is URDF zero clamped into the stops; a device
    that collides there scores 0. Each joint is first narrowed to the interval it reaches
    from home before its own two bodies touch (`reach_from_home`, exact to C_REACH_STEP_DEG:
    that contact depends on this joint alone). A collision-free witness then counts only if
    a straight joint-space path joins it to home, or to one of the C_ROADMAP_TRIES nearest
    witnesses already joined, free of collisions at every C_PATH_STEP_DEG of the largest
    joint move (a sampled path check: a blockage thinner than that step can be missed).
    7 joint arms get twice C_IK_SEEDS2.
    OUTCOMES per target: covered (a collision-free witness reachable from home), blocked (a
    collision-free witness, none joined to home, or the robot's own shape fits the stops but
    lies beyond a joint's blockage), reached only in collision, no solution
    found (the search gave up), proven unreachable (farther from module 1's axis point than
    the device's reach bound). C_pose_cf (rule 4) counts covered only: a lower bound; the
    unresolved share is published beside it. C_pos_cf is pointwise (no path check)."""

    def __init__(self, model, urdf, entry, r3, robot=None):
        self.model, self.urdf, self.entry = model, urdf, entry
        self.names = list(entry['arm_joints'])
        self.flange = flange_link(urdf, entry)
        self.T_tip0 = urdf.link_frame(self.flange, {})
        self.T_base = urdf.link_frame(entry['base_link'], {})
        self.n = len(self.names)
        self.chain = urdf.chain(self.flange)
        self.robot = robot
        self.robot_iv, self.target_iv = [], []
        for jn in self.names:
            j = urdf.joints[jn]
            if j['lower'] is None:
                self.robot_iv.append((-180.0, 180.0))
                self.target_iv.append((-180.0, 180.0))
            else:
                lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
                self.robot_iv.append((lo, hi))
                self.target_iv.append((lo, min(hi, lo + 360.0)))
        self.dev_iv = []
        for row in r3['joints']:
            if row['device_free']:
                self.dev_iv.append((-180.0, 180.0, True))
            elif row['device_interval_deg'] is None:
                self.dev_iv.append(None)
            else:
                a, b = row['device_interval_deg']
                self.dev_iv.append((a, b, b - a >= 360.0 - 1e-9))
        # the device's reach bound about module 1's axis point (distances between points on
        # consecutive axes do not change as the joints turn)
        o = [m[1] for m in model.frames]
        self.o1 = o[0] if o else (0.0, 0.0, 0.0)
        self.reach_bound = sum(norm(sub(o[k + 1], o[k])) for k in range(len(o) - 1)) + \
            (norm(sub(self.T_tip0[1], o[-1])) if o else 0.0)
        self._cc = {}
        # home: URDF zero clamped into the stops; whether it is free is found when first asked
        self.home = None if any(iv is None for iv in self.dev_iv) else \
            self.clamp([0.0] * self.n)
        self.home_ok = None
        self.reach_done = False
        self.nodes = [self.home]

    # -- kinematics --
    def robot_fk(self, qd):
        """Robot flange frame and the last arm joint's world axis at shape qd (deg)."""
        q = dict(zip(self.names, [math.radians(v) for v in qd]))
        T = (I3, (0.0, 0.0, 0.0))
        axis = None
        last = self.names[-1]
        for jn in self.chain:
            T = compose(T, self.urdf.joints[jn]['origin'])
            if jn == last:
                axis = mv(T[0], self.urdf.joints[jn]['axis'])
            T = compose(T, self.urdf.motion(jn, q.get(jn, 0.0)))
        return T, axis

    def device_fk(self, qd):
        Ts = self.model.body_T([math.radians(v) for v in qd])
        return Ts, compose(Ts[-1], self.T_tip0)

    @staticmethod
    def pose_err(T, U):
        return norm(sub(T[1], U[1])), math.degrees(norm(rot_log(mm(T[0], mt(U[0])))))

    def confirm(self, qd, T, tol_mm, tol_deg, full=True):
        """Forward kinematics of the device at qd against the target: (ok, mm, deg)."""
        _Ts, U = self.device_fk(qd)
        pe, re_ = self.pose_err(T, U)
        return (pe <= tol_mm and (not full or re_ <= tol_deg)), pe, re_

    # -- shape sets --
    def to_box(self, qd, ivs=None):
        """The same arm shape inside the device intervals (each angle equal modulo 360
        deg), or None."""
        out = []
        for v, iv in zip(qd, ivs or self.dev_iv):
            if iv is None:
                return None
            a, b, free = iv
            if free:
                out.append(wrap180(v))
                continue
            k = math.ceil((a - v) / 360.0 - 1e-12)
            w = v + 360.0 * k
            if w > b + 1e-9:
                return None
            out.append(w)
        return out

    def clamp(self, qd):
        out = []
        for v, iv in zip(qd, self.dev_iv):
            a, b, free = iv
            if free:
                out.append(wrap180(v))
                continue
            best = None
            for k in range(-3, 4):
                w = v + 360.0 * k
                c = min(max(w, a), b)
                if best is None or abs(c - w) < best[0]:
                    best = (abs(c - w), c)
            out.append(best[1])
        return out

    def in_robot(self, qd):
        for v, (a, b) in zip(qd, self.robot_iv):
            if b - a >= 360.0 - 1e-9:
                continue
            k = math.ceil((a - v) / 360.0 - 1e-12)
            if v + 360.0 * k > b + 1e-9:
                return False
        return True

    def collides(self, qd, skip_adjacent=False):
        Ts = self.model.body_T([math.radians(v) for v in qd])
        n = self.model.n
        pairs = [(i, j) for i in range(n + 1) for j in range(i + 1 + (1 if skip_adjacent else 0),
                                                              n + 1)]
        last = getattr(self, '_last_pair', None)
        if last in pairs:                       # the pair that collided last, first
            pairs.remove(last)
            pairs.insert(0, last)
        for pr in pairs:
            if self.model.pair_hits(pr[0], pr[1], Ts, first_only=True):
                self._last_pair = pr
                return True
        return False

    def free_at(self, qd):
        key = tuple(round(v, 6) for v in qd)
        if key not in self._cc:
            self._cc[key] = not self.collides(qd)
        return self._cc[key]

    def _delta(self, a, b):
        return [wrap180(y - x) if (iv and iv[2]) else (y - x)
                for x, y, iv in zip(a, b, self.dev_iv)]

    def path_free(self, a, b):
        """Is the straight joint-space path from a to b free of device collisions, checked
        every C_PATH_STEP_DEG of the largest joint move (midpoints first)?"""
        d = self._delta(a, b)
        steps = int(math.ceil(max([abs(v) for v in d] + [0.0]) / C_PATH_STEP_DEG))
        order, seen = [], set()
        lev = 2
        while len(order) < steps - 1:
            for k in range(1, lev, 2):
                i = int(round(k * steps / float(lev)))
                if 0 < i < steps and i not in seen:
                    seen.add(i)
                    order.append(i)
            lev *= 2
            if lev > 4 * steps + 4:
                break
        for i in order:
            q = [x + v * i / float(steps) for x, v in zip(a, d)]
            # neighbouring bodies are free along the whole path: each joint stays inside the
            # interval reach_from_home found free for its two bodies
            if self.collides(q, skip_adjacent=self.reach_done):
                return False
        return True

    def reach_from_home(self):
        """Each joint's interval reachable from home past its own two bodies. Bodies k and k+1
        move against each other by joint k alone, so a contact between them at an angle blocks
        every shape beyond it whatever the other joints do: joint k is turned from its home
        angle both ways in C_REACH_STEP_DEG steps until those two bodies touch or the stop
        interval ends (a joint with no stop: one full turn each way). Returns the narrowed
        intervals and the joints narrowed."""
        out, narrowed = [], []
        for k, iv in enumerate(self.dev_iv):
            h = self.home[k]
            a, b, free = iv
            lim_hi = h + 360.0 if free else b
            lim_lo = h - 360.0 if free else a

            mdl = self.model
            # a part round joint k's own axis meets the other body the same way at every
            # angle of joint k (the home check settled it): only the other pairs are turned
            cand = [(pa, pb) for pa in mdl.body_parts[k] for pb in mdl.body_parts[k + 1]
                    if frozenset((pa.name, pb.name)) not in mdl.exempt
                    and pa.sym_axis != k and pb.sym_axis != k]

            def hit(x):
                q = list(self.home)
                q[k] = x
                Ts = mdl.body_T([math.radians(v) for v in q])
                Ti, Tj = Ts[k], Ts[k + 1]
                for pa, pb in cand:
                    if norm(sub(xf(Ti, pa.c), xf(Tj, pb.c))) > pa.r + pb.r:
                        continue
                    if mdl._part_hit(pa, Ti, pb, Tj) is not None:
                        return True
                return False
            ends = []
            for sgn, lim in ((1.0, lim_hi), (-1.0, lim_lo)):
                x, last = h, h
                while True:
                    x2 = x + sgn * C_REACH_STEP_DEG
                    if (x2 - lim) * sgn > 0.0:
                        x2 = lim
                    if x2 == x:
                        ends.append((lim, False))
                        break
                    if hit(x2):
                        ends.append((last, True))
                        break
                    x = last = x2
            (hi, bh), (lo, bl) = ends
            if not (bh or bl):
                out.append(iv)
                continue
            if free and hi - lo >= 360.0:
                out.append(iv)
                continue
            out.append((lo, hi, False))
            narrowed.append({'joint': self.names[k], 'stop_interval_deg': [round(a, 3), round(b, 3)]
                             if not free else None, 'reach_deg': [round(lo, 3), round(hi, 3)],
                             'blocked_above': bh, 'blocked_below': bl})
        return out, narrowed

    def connect(self, q):
        """Reachable from home: a free straight path from home, or from one of the
        C_ROADMAP_TRIES nearest shapes already reached. Reached shapes join the roadmap."""
        if self.home_ok is None:
            self.home_ok = self.home is not None and self.free_at(self.home)
        if not self.home_ok:
            return False
        nodes = self.nodes
        near = sorted(nodes[1:], key=lambda r: max(abs(v) for v in self._delta(r, q)))
        for r in near[:C_ROADMAP_TRIES] + [nodes[0]]:          # short paths first
            if self.path_free(r, q):
                nodes.append(q)
                return True
        return False

    def ik(self, target, q0, full, tol_mm, tol_deg, iters=None):
        """Damped least squares on the device's own axes, each step clamped into the stop
        intervals. Returns (q, position error mm, orientation error deg), by device FK."""
        q = list(q0)
        lam = 5.0
        for _ in range(iters or C_IK_ITERS):
            Ts, T = self.device_fk(q)
            ep = sub(target[1], T[1])
            er = rot_log(mm(target[0], mt(T[0])))
            pe, re_ = norm(ep), math.degrees(norm(er))
            if pe <= tol_mm * 0.5 and (not full or re_ <= tol_deg * 0.5):
                return q, pe, re_
            cols = []
            for i in range(self.n):
                w = mv(Ts[i][0], self.model.axis[i])
                pi = xf(Ts[i], self.model.frames[i][1])
                cols.append((cross(w, sub(T[1], pi)), mul(w, C_ROT_SCALE_MM)))
            e = list(ep) + (list(mul(er, C_ROT_SCALE_MM)) if full else [])
            m = len(e)
            J = [[(c[0][r] if r < 3 else c[1][r - 3]) for c in cols] for r in range(m)]
            JJ = [[sum(J[r][k] * J[s][k] for k in range(self.n)) + (lam * lam if r == s else 0.0)
                   for s in range(m)] for r in range(m)]
            y = solve_linear(JJ, e)
            if y is None:
                break
            dq = [sum(J[r][k] * y[r] for r in range(m)) for k in range(self.n)]
            step = max(abs(v) for v in dq)
            if step > 0.3:
                dq = [v * 0.3 / step for v in dq]
            q = self.clamp([q[k] + math.degrees(dq[k]) for k in range(self.n)])
        Ts, T = self.device_fk(q)
        pe, re_ = self.pose_err(target, T)
        return q, pe, re_

    # -- the device sample (G) and its hash --
    def prepare(self):
        rnd2 = random.Random(C_SEED + 1)
        self.dev, self.grid = [], {}
        tries = 0
        while len(self.dev) < C_DEVICE_SAMPLES and tries < 4 * C_DEVICE_SAMPLES:
            tries += 1
            qd = [rnd2.uniform(iv[0], iv[1]) for iv in self.dev_iv]
            if not self.in_robot(qd):
                continue
            _Ts, T = self.device_fk(qd)
            self.dev.append((qd, T))
            key = tuple(int(math.floor(v / C_HASH_MM)) for v in T[1])
            self.grid.setdefault(key, []).append(len(self.dev) - 1)

    def nearest(self, T, k, pool=None):
        p = T[1]
        c = tuple(int(math.floor(v / C_HASH_MM)) for v in p)
        found = []
        want = pool or 3 * k
        for ring in range(0, 10):
            found = []
            for dx in range(-ring, ring + 1):
                for dy in range(-ring, ring + 1):
                    for dz in range(-ring, ring + 1):
                        found.extend(self.grid.get((c[0] + dx, c[1] + dy, c[2] + dz), ()))
            if len(found) >= want:
                break

        def score_(i):
            Td = self.dev[i][1]
            return norm(sub(Td[1], p)) + C_ROT_SCALE_MM * norm(rot_log(mm(T[0], mt(Td[0]))))
        found.sort(key=score_)
        return found[:k] if pool is None else found[:pool]

    def pose_test(self, qd, T, with_collisions=True, rng=None):
        """One target. Returns {'status', 'same_shape', 'q'}: status 'covered' (a
        collision-free witness), 'colliding' (witnesses, all in collision), 'unresolved' (no
        witness found) or 'proven' (beyond the reach bound)."""
        if norm(sub(T[1], self.o1)) > self.reach_bound + C_POSE_TOL_MM:
            return {'status': 'proven', 'same_shape': False, 'q': None}
        checked = []
        reached = False
        same = False

        state = {'free_unreached': False}

        def consider(q):
            # one confirmed witness: dedupe, the collision check, then reachable from home
            for c in checked:
                if max(abs(wrap180(a - b)) for a, b in zip(q, c)) <= C_DEDUPE_DEG:
                    return None
            checked.append(q)
            if not with_collisions:
                return True
            if not self.free_at(q):
                return False
            if self.connect(q):
                return True
            state['free_unreached'] = True
            return False
        box = self.to_box(qd)
        if box is not None:
            ok, _pe, _re = self.confirm(box, T, C_POSE_TOL_MM, C_POSE_TOL_DEG)
            if ok:
                reached = same = True
                if consider(box):
                    return {'status': 'covered', 'same_shape': True, 'q': box}
        rounds = [([self.clamp(qd)] + [self.dev[i][0] for i in self.nearest(T, C_IK_SEEDS - 1)],
                   C_IK_ITERS)]
        rng = rng or random.Random(1)
        pool = self.nearest(T, 0, pool=200)
        n2 = C_IK_SEEDS2 * (2 if self.n >= 7 else 1)        # deeper on 7 joint arms
        extra = [self.dev[i][0] for i in (rng.sample(pool, min(len(pool), n2 // 2))
                                          if pool else [])]
        extra += [self.dev[rng.randrange(len(self.dev))][0]
                  for _ in range(n2 - len(extra))] if self.dev else []
        rounds.append((extra, C_IK_ITERS2))
        for seeds, iters in rounds:
            for s in seeds:
                if len(checked) >= C_CF_TRIES:
                    break
                q, pe, re_ = self.ik(T, s, True, C_POSE_TOL_MM, C_POSE_TOL_DEG, iters)
                if pe <= C_POSE_TOL_MM and re_ <= C_POSE_TOL_DEG:
                    reached = True
                    r = consider(q)
                    if r:
                        return {'status': 'covered', 'same_shape': same, 'q': q}
                    if not with_collisions and r is None:
                        continue
            if len(checked) >= C_CF_TRIES:
                break
        if not reached and with_collisions and getattr(self, 'stop_iv', None) is not None \
                and self.stop_iv != self.dev_iv and self.to_box(qd) is None:
            # the robot's own shape fits the stops but lies beyond a joint's blockage
            sb = self.to_box(qd, self.stop_iv)
            if sb is not None and self.confirm(sb, T, C_POSE_TOL_MM, C_POSE_TOL_DEG)[0]:
                state['free_unreached'] = True
        return {'status': 'blocked' if state['free_unreached'] else
                ('colliding' if reached else 'unresolved'), 'same_shape': same, 'q': None}

    def draw_targets(self, rnd, n, filt=None):
        out, rejected, draws = [], 0, 0
        while len(out) < n and draws < 4 * n:
            draws += 1
            qd = [rnd.uniform(a, b) for a, b in self.target_iv]
            T, ax = self.robot_fk(qd)
            if filt is not None and not filt(qd, T, ax):
                continue
            if self.robot is not None and self.robot.collides(qd):
                rejected += 1
                continue
            out.append((qd, T, ax))
        return out, rejected, draws

    def run(self, with_collisions=True, pose_only=False):
        if any(iv is None for iv in self.dev_iv):
            return {'evaluated': False, 'why': 'a joint has an empty stop interval'}
        t0 = time.time()
        self.home = self.clamp([0.0] * self.n)
        self.home_ok = (not with_collisions) or self.free_at(self.home)
        self.nodes = [self.home]
        if not self.home_ok:
            return {'evaluated': True, 'home_in_collision': True, 'home_deg': self.home,
                    'C_pose_cf': 0.0, 'C_conf_cf': 0.0, 'C_pos_cf': 0.0, 'C_task_cf': 0.0,
                    'C_pose_cf_ci95': [0.0, 0.0], 'outcomes': {'home in collision': 1},
                    'flange_link': self.flange, 'time_s': round(time.time() - t0, 1),
                    'why': 'the device collides with itself at its home shape (URDF zero, or '
                           'the nearest angle inside the stops), so no shape is reachable'}
        narrowed = []
        self.stop_iv = list(self.dev_iv)
        if with_collisions:
            self.dev_iv, narrowed = self.reach_from_home()
            self.reach_done = True
        self.prepare()
        base_o = self.T_base[1]
        Rb = self.T_base[0]
        counts = {'covered': 0, 'blocked': 0, 'colliding': 0, 'unresolved': 0, 'proven': 0}
        # information beside rule 4 (not the verdict): a gripper-sized box on the flange
        tool = None
        if with_collisions:
            td, _s = tool_direction(self.urdf, self.entry, self.model)
            if td is not None:
                hx, hy, hz = TOOL_BOX_MM[0] / 2.0, TOOL_BOX_MM[1] / 2.0, TOOL_BOX_MM[2] / 2.0
                tool = Prim('box', (hx, hy, hz), frame_along(td, col(self.T_tip0[0], 0)),
                            add(self.T_tip0[1], mul(td, hz + 0.1)), erode=False)
        n_tool = 0
        n_conf = n_conf_cf = 0
        trng = random.Random(C_SEED + 2)
        rng = random.Random(C_SEED + 4)
        targets, rejected = [], 0
        while True:
            batch, rej, _d = self.draw_targets(trng, C_POSE_SAMPLES)
            rejected += rej
            for qd, T, _ax in batch:
                res = self.pose_test(qd, T, with_collisions, rng)
                counts[res['status']] += 1
                if tool is not None and res['status'] == 'covered':
                    Ts_ = self.model.body_T([math.radians(v) for v in res['q']])
                    if not envelope_hits(self.model, tool, Ts_[-1], skip=set(), Ts=Ts_):
                        n_tool += 1
                box = self.to_box(qd, self.stop_iv)
                if box is not None and self.confirm(box, T, C_POSE_TOL_MM, C_POSE_TOL_DEG)[0]:
                    n_conf += 1
                    box = self.to_box(qd)
                    if with_collisions and box is not None and self.free_at(box) and \
                            self.connect(box):
                        n_conf_cf += 1
            targets += batch
            lo_, hi_ = wilson(counts['covered'], len(targets))
            if not batch or len(targets) >= C_POSE_MAX or lo_ >= RULE4_PASS or hi_ < RULE4_PASS:
                break
        N = float(len(targets)) or 1.0
        if pose_only:
            ci = wilson(counts['covered'], int(N))
            return {'evaluated': True, 'C_pose': counts['covered'] / N, 'ci95': [ci[0], ci[1]],
                    'targets': int(N), 'outcomes': counts, 'flange_link': self.flange,
                    'time_s': round(time.time() - t0, 1),
                    'stop_intervals_deg': [None if iv is None else [round(iv[0], 3),
                                                                    round(iv[1], 3)]
                                           for iv in self.dev_iv]}
        # reach of the robot flange over the targets (for the task region and voxels)
        reach = max([norm(sub(T[1], base_o)) for _q, T, _a in targets] or [1.0])
        down = mv(Rb, (0.0, 0.0, -1.0))
        fwd = mv(Rb, (1.0, 0.0, 0.0))

        def in_task(qd, T, ax):
            loc = mtv(Rb, sub(T[1], base_o))
            rr = norm(loc)
            if not (loc[0] > 0.0 and 0.25 * reach <= rr <= 0.85 * reach
                    and 0.0 <= loc[2] <= 0.5 * reach):
                return False
            a_dn = math.degrees(math.acos(max(-1.0, min(1.0, dot(ax, down)))))
            a_fw = math.degrees(math.acos(max(-1.0, min(1.0, dot(ax, fwd)))))
            return min(a_dn, a_fw) <= 45.0
        task, _rej, draws = self.draw_targets(random.Random(C_SEED + 3), C_TASK_SAMPLES,
                                              filt=in_task)
        cells = {}
        for qd, T, ax in task:
            loc = mtv(Rb, sub(T[1], base_o))
            axl = mtv(Rb, ax)
            el = math.degrees(math.asin(max(-1.0, min(1.0, axl[2]))))
            az = math.degrees(math.atan2(axl[1], axl[0]))
            key = tuple(int(math.floor(v / (reach / 10.0))) for v in loc) + (
                int(math.floor((el + 90.0) / 45.0)), int(math.floor((az + 180.0) / 45.0)))
            res = self.pose_test(qd, T, with_collisions, rng)
            c = cells.setdefault(key, [0, 0, 0])
            c[0] += 1
            if res['status'] in ('covered', 'colliding', 'blocked'):
                c[1] += 1
            if res['status'] == 'covered':
                c[2] += 1
        c_task = (sum(v[1] / float(v[0]) for v in cells.values()) / len(cells)) if cells \
            else None
        c_task_cf = (sum(v[2] / float(v[0]) for v in cells.values()) / len(cells)) \
            if (cells and with_collisions) else None
        # C_pos: flange position voxels of edge reach / C_POS_VOXEL_DIV
        rnd = random.Random(C_SEED)
        rs, _r, _d = self.draw_targets(rnd, C_POS_ROBOT_SAMPLES)
        edge = reach / C_POS_VOXEL_DIV
        vox = {}
        for qd, T, _ax in rs:
            k = tuple(int(math.floor(v / edge)) for v in T[1])
            vox.setdefault(k, []).append((qd, T))
        cand = dict((k, []) for k in vox)
        for k, items in vox.items():
            for qd, T in items:
                b = self.to_box(qd)
                if b is not None and self.confirm(b, T, edge / 2.0, 180.0, full=False)[0]:
                    cand[k].append(b)
        for qd, T in self.dev:
            k = tuple(int(math.floor(v / edge)) for v in T[1])
            if k in cand and len(cand[k]) < C_CF_TRIES:
                cand[k].append(qd)
        reached = set(k for k, c in cand.items() if c)
        ik_tried = ik_found = 0
        for k, items in vox.items():
            if k in reached:
                continue
            qd, T = items[0]
            ik_tried += 1
            seeds = [self.clamp(qd)] + [self.dev[i][0] for i in self.nearest(T, C_POS_IK_SEEDS - 1)]
            for s in seeds:
                q, pe, _re = self.ik(T, s, False, edge / 2.0, 180.0)
                if pe <= edge / 2.0:
                    reached.add(k)
                    cand[k].append(q)
                    ik_found += 1
                    break
        reached_cf = set()
        if with_collisions:
            for k in reached:
                for q in cand[k][:C_CF_TRIES]:
                    if self.free_at(q):
                        reached_cf.add(k)
                        break
        out = {'evaluated': True, 'definitions': 'EXO-549, as stated in the Workspace docstring',
               'flange_link': self.flange,
               'targets': len(targets), 'targets_rejected_robot_self_collision': rejected,
               'robot_model_for_targets': self.robot is not None,
               'C_conf': n_conf / N,
               'C_pose': (counts['covered'] + counts['colliding'] + counts['blocked']) / N,
               'home_deg': self.home, 'home_in_collision': False,
               'joints_cut_off_from_home': narrowed,
               'C_pos_cf_note': 'pointwise collision-free, not checked for a path from home',
               'C_pos': len(reached) / float(len(vox) or 1), 'C_task': c_task,
               'C_conf_closed_form': self.conf_closed_form(),
               'outcomes': counts, 'unresolved_share': counts['unresolved'] / N,
               'proven_not_covered_share': counts['proven'] / N,
               'reach_mm': reach, 'reach_bound_mm': self.reach_bound,
               'C_pos_voxel_mm': edge, 'C_pos_voxels': len(vox),
               'C_pos_robot_samples': C_POS_ROBOT_SAMPLES, 'C_pos_ik_tried': ik_tried,
               'C_pos_ik_found': ik_found, 'device_samples': len(self.dev),
               'C_pose_samples': C_POSE_SAMPLES, 'C_task_samples': len(task),
               'C_task_draws': draws, 'C_task_cells': len(cells), 'seed': C_SEED,
               'pose_tol_mm': C_POSE_TOL_MM, 'pose_tol_deg': C_POSE_TOL_DEG,
               'device_intervals_deg': [None if iv is None else [round(iv[0], 3),
                                                                 round(iv[1], 3)]
                                        for iv in self.dev_iv],
               'stop_intervals_deg': [None if iv is None else [round(iv[0], 3), round(iv[1], 3)]
                                      for iv in self.stop_iv]}
        if with_collisions:
            ci = wilson(counts['covered'], int(N))
            out['C_pose_cf_tool_box'] = (n_tool / N) if tool is not None else None
            out['C_pose_cf_tool_box_note'] = (
                'information, not the rule 4 verdict: the share of targets whose covered witness '
                'is also free with a %g x %g x %g mm box on the flange (its %g x %g face on the '
                'flange, %g mm out along the tool direction); a lower bound: only the witness '
                'found without the box is checked' % (TOOL_BOX_MM + TOOL_BOX_MM[:2] +
                                                      TOOL_BOX_MM[2:]) if tool is not None else
                'not computed: the tool direction is not defined (flange within 1 mm of the '
                'previous joint\'s plane)')
            out.update({'C_conf_cf': n_conf_cf / N, 'C_pose_cf': counts['covered'] / N,
                        'C_pose_cf_ci95': [ci[0], ci[1]],
                        'C_pose_cf_upper': (N - counts['proven']) / N,
                        'C_task_cf': c_task_cf,
                        'C_pos_cf': len(reached_cf) / float(len(vox) or 1),
                        'cf_tries': C_CF_TRIES, 'collision_checks': len(self._cc)})
        out['time_s'] = round(time.time() - t0, 1)
        return out

    def conf_closed_form(self):
        """C_conf with stops only, in closed form: the product over joints of the share of
        the URDF interval whose angles (modulo 360 deg) lie in the stop interval; equal to
        EXO-549's stop range / min(URDF range, 360) when the stop interval lies inside the
        URDF interval."""
        p = 1.0
        for (a, b), iv in zip(self.robot_iv, getattr(self, 'stop_iv', self.dev_iv)):
            if iv is None:
                return 0.0
            if iv[2]:
                continue
            da, db = iv[0], iv[1]
            if b - a >= 360.0 - 1e-9:
                p *= min(1.0, (db - da) / 360.0)
                continue
            inside = 0.0
            for k in range(-3, 4):
                inside += max(0.0, min(b, db + 360.0 * k) - max(a, da + 360.0 * k))
            p *= min(1.0, inside / (b - a))
        return p


# ---------------- criteria v1 (Esteban, 2026-11-30, EXO-528) ----------------
# 1 links plan; 2 axes, encoder zero, end mount (shown with and without the end mount);
# 3 the device cannot reach a configuration the robot cannot: 3a joint limits, exact (the
#   verdict), 3b poses inside the limits where the robot would hit itself (reported only,
#   where a robot collision model exists); 4 C_pose over collision-free device shapes, pass
#   at RULE4_PASS; 5 print and assembly. "Nothing touches but the stops" is information.
RULE4_PASS = 0.95
RULE4_MARKS = (0.90, 0.95, 0.99)
OVERTRAVEL_TOL_DEG = 1e-6      # rule 3a: numerical only (the planner puts contact exactly on the limit)
R3B_SAMPLES = 1000
R3B_SEED = 5353
ICO_DIRS = None


def rule3a(r3):
    """No stop lets a joint pass a URDF limit (criteria v1, the rule 3 verdict). From the
    original URDF limits and the measured stop contacts, in unwrapped joint angles:
      - a continuous joint (no limits) has no limit to pass: it passes, stop or not;
      - any joint with finite limits, whatever its range (a +-360 deg UR joint, Sawyer's
        540 deg wrist), needs a stop that engages its partner (STOP_ENGAGE_MIN_MM radially and
        axially) with both contact angles inside [lower, upper]; with no stop, or a stop that
        does not engage, the device turns past the limit and the joint fails.
    Overtravel tolerance OVERTRAVEL_TOL_DEG (numerical)."""
    rows, reasons, codes = [], [], []
    for row in r3.get('joints', []):
        out = {'module': row['module'], 'joint': row['joint'], 'class': row['class']}
        continuous = row.get('urdf_lower_deg') is None
        eng = row.get('engagement_mm')
        engaged = bool(eng) and eng['radial'] >= STOP_ENGAGE_MIN_MM and \
            eng['axial'] >= STOP_ENGAGE_MIN_MM
        has_stop = not row['device_free']
        if continuous:
            out.update(passes=True, overtravel_deg=0.0,
                       why='continuous in the URDF: no limit to pass')
        elif not has_stop or not engaged:
            out.update(passes=False, overtravel_deg=None,
                       why=('no stop: the device turns freely past the URDF limits %+.1f / %+.1f '
                            'deg' if not has_stop else
                            'its stop does not engage (%.2f mm radial, %.2f mm axial, need %.1f):'
                            ' the device turns past the URDF limits %+.1f / %+.1f deg')
                       % ((row['urdf_lower_deg'], row['urdf_upper_deg']) if not has_stop else
                          (eng['radial'], eng['axial'], STOP_ENGAGE_MIN_MM,
                           row['urdf_lower_deg'], row['urdf_upper_deg'])))
            codes.append('R3a no stop: the device passes a URDF limit%s'
                         % (' (last joint)' if any('last joint' in p for p in row['problems'])
                            else '') if not has_stop else 'R3a stop does not engage')
        elif row.get('device_interval_deg') is None:
            out.update(passes=False, overtravel_deg=None,
                       why='the stop blocks overlap inside the range: travel undefined')
            codes.append('R3a stop travel undefined')
        else:
            dn, up = row['device_interval_deg']
            lo, hi = row['urdf_lower_deg'], row['urdf_upper_deg']
            o_lo, o_hi = max(0.0, lo - dn), max(0.0, up - hi)
            ok = o_lo <= OVERTRAVEL_TOL_DEG and o_hi <= OVERTRAVEL_TOL_DEG
            out.update(passes=ok, overtravel_deg=o_lo + o_hi, overtravel_lower_deg=o_lo,
                       overtravel_upper_deg=o_hi,
                       why='stops at %+.3f / %+.3f deg, URDF %+.3f / %+.3f' % (dn, up, lo, hi))
            if not ok:
                codes.append('R3a overtravel past a URDF limit')
        if not out['passes']:
            reasons.append('%s (%s): %s' % (row['module'], row['joint'], out['why']))
        rows.append(out)
    return {'pass': bool(rows) and all(r['passes'] for r in rows), 'joints': rows,
            'reasons': reasons or ([] if rows else ['no plan']),
            'codes': codes or ([] if rows else ['R3a no plan']),
            'tolerance_deg': OVERTRAVEL_TOL_DEG}


def ico_dirs():
    """162 unit directions (icosphere, two subdivisions) for hull extreme points."""
    global ICO_DIRS
    if ICO_DIRS is not None:
        return ICO_DIRS
    t = (1.0 + math.sqrt(5.0)) / 2.0
    v = [unit(p) for p in ((-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t),
                           (0, 1, t), (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1),
                           (-t, 0, -1), (-t, 0, 1))]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
         (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
         (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    for _ in range(2):
        cache, nf = {}, []

        def mid(a, b):
            k = (min(a, b), max(a, b))
            if k not in cache:
                v.append(unit(mul(add(v[a], v[b]), 0.5)))
                cache[k] = len(v) - 1
            return cache[k]
        for a, b, c in f:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    ICO_DIRS = v
    return v


def read_stl(path):
    """Triangles [(p0, p1, p2)] of a binary or ASCII STL (data only)."""
    import struct
    with open(path, 'rb') as fh:
        data = fh.read()
    tris = []
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if 84 + 50 * n == len(data):
            for k in range(n):
                o = 84 + 50 * k + 12
                vals = struct.unpack('<9f', data[o:o + 36])
                tris.append((vals[0:3], vals[3:6], vals[6:9]))
            return tris
    txt = data.decode('ascii', 'replace').split()
    pts = []
    for i, w in enumerate(txt):
        if w == 'vertex':
            pts.append(tuple(float(x) for x in txt[i + 1:i + 4]))
    for k in range(0, len(pts) - 2, 3):
        tris.append((pts[k], pts[k + 1], pts[k + 2]))
    return tris


class RobotMeshModel(object):
    """The robot's own links from mesh files (visual or collision), each cut into convex
    pieces: k-means on triangle centroids, each piece the hull of its vertices kept as its
    extreme points in 162 directions (an over-approximation of the piece). Only links that
    are not neighbours in the chain are tested (the usual adjacent-link exclusion: convex
    pieces of two links sharing a joint sweep into each other as it turns, the real parts do
    not), and piece pairs already overlapping at the home pose are skipped. Used only for
    rule 3b (reported, not a verdict)."""

    def __init__(self, urdf, entry, mesh_dir):
        self.urdf = urdf
        self.names = list(entry['arm_joints'])
        chain = [entry['base_link']] + [urdf.joints[jn]['child'] for jn in self.names]
        self.links, self.missing, self.pieces = [], [], {}
        for ln in chain:
            el = urdf.links.get(ln)
            meshes = []
            for tag in ('collision', 'visual'):
                for g in ([] if el is None else el.findall(tag)):
                    geo = g.find('geometry')
                    m = None if geo is None else geo.find('mesh')
                    if m is None:
                        continue
                    o = g.find('origin')
                    xyz, rr = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
                    if o is not None:
                        if o.get('xyz'):
                            xyz = tuple(float(v) * 1000.0 for v in o.get('xyz').split())
                        if o.get('rpy'):
                            rr = tuple(float(v) for v in o.get('rpy').split())
                    sc = tuple(float(v) for v in (m.get('scale') or '1 1 1').split())
                    fn = os.path.basename(m.get('filename'))
                    meshes.append((os.path.join(mesh_dir, fn), (rpy(*rr), xyz), sc))
                if meshes:
                    break
            if not meshes or not all(os.path.isfile(p) for p, _T, _s in meshes):
                self.missing.append(ln)
                continue
            tris = []
            for pth, T, sc in meshes:
                for tri in read_stl(pth):
                    tris.append(tuple(xf(T, (p[0] * sc[0] * 1000.0, p[1] * sc[1] * 1000.0,
                                             p[2] * sc[2] * 1000.0)) for p in tri))
            self.links.append(ln)
            self.pieces[ln] = self._pieces(tris)
        self.usable = len(self.links) >= 2
        self.baseline = self._baseline()

    @staticmethod
    def _pieces(tris):
        cents = [mul(add(add(a, b), c), 1.0 / 3.0) for a, b, c in tris]
        k = max(4, min(12, len(tris) // 2500 + 4))
        rnd = random.Random(7)
        centres = [cents[i] for i in rnd.sample(range(len(cents)), min(k, len(cents)))]
        assign = [0] * len(cents)
        for _ in range(12):
            for i, c in enumerate(cents):
                assign[i] = min(range(len(centres)), key=lambda j: (
                    (c[0] - centres[j][0]) ** 2 + (c[1] - centres[j][1]) ** 2
                    + (c[2] - centres[j][2]) ** 2))
            for j in range(len(centres)):
                mem = [cents[i] for i in range(len(cents)) if assign[i] == j]
                if mem:
                    centres[j] = mul((sum(p[0] for p in mem), sum(p[1] for p in mem),
                                      sum(p[2] for p in mem)), 1.0 / len(mem))
        out = []
        dirs = ico_dirs()
        for j in range(len(centres)):
            verts = [p for i, tri in enumerate(tris) if assign[i] == j for p in tri]
            if not verts:
                continue
            ext = set()
            for d in dirs:
                ext.add(max(verts, key=lambda p: dot(p, d)))
            out.append(Prim('hull', (tuple(ext),), I3, (0.0, 0.0, 0.0)))
        return out

    def _frames(self, qdeg):
        q = dict(zip(self.names, [math.radians(v) for v in qdeg]))
        return dict((ln, self.urdf.link_frame(ln, q)) for ln in self.links)

    def _baseline(self):
        T = self._frames([0.0] * len(self.names))
        skip = set()
        for i in range(len(self.links)):
            for j in range(i + 2, len(self.links)):
                a, b = self.links[i], self.links[j]
                for ia, pa in enumerate(self.pieces[a]):
                    for ib, pb in enumerate(self.pieces[b]):
                        if prims_overlap(pa, T[a], pb, T[b]):
                            skip.add((a, ia, b, ib))
        return skip

    def collides(self, qdeg):
        T = self._frames(qdeg)
        for i in range(len(self.links)):
            for j in range(i + 2, len(self.links)):
                a, b = self.links[i], self.links[j]
                for ia, pa in enumerate(self.pieces[a]):
                    ca = xf(T[a], pa.c)
                    for ib, pb in enumerate(self.pieces[b]):
                        if (a, ia, b, ib) in self.baseline:
                            continue
                        if norm(sub(ca, xf(T[b], pb.c))) > pa.r + pb.r:
                            continue
                        if prims_overlap(pa, T[a], pb, T[b]):
                            return True
        return False


def robot_model(urdf, entry, mesh_dir=None):
    """(robot collision model, source text) or (None, why): the robot's own meshes when a
    directory is given, else the URDF's primitive collision geometry, else none."""
    rm, source = None, None
    if mesh_dir:
        rm = RobotMeshModel(urdf, entry, mesh_dir)
        source = ('robot meshes in %s (convex pieces by k-means, hull extreme points in 162 '
                  'directions); links without a mesh there: %s'
                  % (mesh_dir, ', '.join(rm.missing) or 'none'))
        if not rm.usable:
            rm = None
    if rm is None:
        pm = RobotModel(urdf, entry)
        if pm.usable:
            rm, source = pm, 'the URDF\'s own primitive <collision> geometry (coarse)'
    if rm is None:
        return None, 'not computed, needs robot meshes'
    return rm, source


def rule3b(model, urdf, entry, r3, mesh_dir=None, robot=None):
    """Reported only (owner, 2026-11-30): of the device's own configurations inside the URDF
    limits and free of device collisions (rule 4 proxies), the share the robot can also take
    without hitting itself. Needs a robot collision model: mesh files (--robot-meshes) or
    primitive <collision> geometry in the URDF; otherwise not computed, never a pass."""
    if model is None or not r3.get('joints'):
        return {'computed': False, 'why': 'no plan'}
    if robot is None:
        robot = robot_model(urdf, entry, mesh_dir)
    rm, source = robot
    if rm is None:
        return {'computed': False, 'why': source}
    ivs = []
    for row in r3['joints']:
        j = urdf.joints[row['joint']]
        if j['lower'] is None:
            lo, hi = -180.0, 180.0
        else:
            lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
        if row.get('device_interval_deg') and not row['device_free']:
            dn, up = row['device_interval_deg']
            if hi - lo < 360.0:
                lo, hi = max(lo, dn), min(hi, up)
            else:
                lo, hi = dn, up
        ivs.append((lo, hi))
    rnd = random.Random(R3B_SEED)
    dev_ok = robot_hits = 0
    witnesses = []
    ws = Workspace(model, urdf, entry, r3)
    for _ in range(R3B_SAMPLES):
        q = [rnd.uniform(a, b) for a, b in ivs]
        if ws.collides(q):
            continue
        dev_ok += 1
        if rm.collides(q):
            robot_hits += 1
            if len(witnesses) < 5:
                witnesses.append([round(v, 2) for v in q])
    return {'computed': True, 'model': source, 'samples': R3B_SAMPLES, 'seed': R3B_SEED,
            'device_collision_free': dev_ok, 'robot_also_free': dev_ok - robot_hits,
            'share_robot_also_reaches': (dev_ok - robot_hits) / float(dev_ok) if dev_ok
            else None,
            'witnesses_robot_hits_itself_deg': witnesses,
            'note': 'robot self-collision only (no table); reported, not a verdict'}


def card_v1(card, r3a, r3b):
    """The criteria v1 scorecard, from the same computations as the v0 one."""
    r = card['rules']
    r2 = r['2']
    g = card['graded']
    cov = card.get('coverage') or {}
    v4 = cov.get('C_pose_cf')
    placeholder = bool(card['flags'].get('placeholder_limits'))
    rule2 = {'pass': r2['pass'],
             'pass_without_end_mount': bool(r2.get('axes', {}).get('pass') and
                                            r2.get('encoder', {}).get('pass')),
             'axes': r2.get('axes'), 'encoder': r2.get('encoder'),
             'end_mount': r2.get('end_mount')}
    rule4 = {'value': v4, 'pass': (not placeholder) and v4 is not None and
             v4 >= RULE4_PASS - 1e-12,
             'scoreable': not placeholder,
             'not_scoreable_why': ('the URDF joint limits are placeholders (corpus note), so the '
                                   'robot poses sampled are not the robot\'s: the value is shown, '
                                   'it is no verdict') if placeholder else None,
             'home_in_collision': cov.get('home_in_collision'),
             'joints_cut_off_from_home': cov.get('joints_cut_off_from_home'),
             'pass_mark': RULE4_PASS,
             'at': dict(('%.0f' % (100 * m), (None if placeholder else
                                              (v4 is not None and v4 >= m - 1e-12)))
                        for m in RULE4_MARKS),
             'measure': 'C_pose over collision-free device shapes (C_pose_cf)',
             'C_pos_cf': cov.get('C_pos_cf'), 'C_pose': cov.get('C_pose'),
             'C_pos': cov.get('C_pos'), 'C_conf': cov.get('C_conf'),
             'C_conf_cf': cov.get('C_conf_cf'), 'C_task': cov.get('C_task'),
             'C_task_cf': cov.get('C_task_cf'), 'unresolved_share': cov.get('unresolved_share'),
             'ci95': cov.get('C_pose_cf_ci95'),
             'proven_not_covered_share': cov.get('proven_not_covered_share'),
             'outcomes': cov.get('outcomes'), 'targets': cov.get('targets'),
             'C_pose_cf_tool_box': cov.get('C_pose_cf_tool_box'),
             'C_pose_cf_tool_box_note': cov.get('C_pose_cf_tool_box_note'),
             'flange_link': cov.get('flange_link')}
    rules = {'1': r['1'], '2': rule2, '3': {'pass': r3a['pass'], '3a': r3a, '3b': r3b},
             '4': rule4, '5': r['5']}
    reasons, codes = [], []
    for why in r['1']['reasons']:
        reasons.append('rule 1: ' + why)
    codes += r['1'].get('codes', [])
    if r2.get('axes', {}).get('reasons') == ['no plan']:
        reasons.append('rule 2: no plan')
        codes.append('R2 no plan')
    else:
        for sk, code in (('axes', 'R2 axis off the URDF axis'),
                         ('encoder', 'R2 encoder zero undefined (joint without a stop)'),
                         ('end_mount', 'R2 no end mount')):
            for why in r2[sk]['reasons']:
                reasons.append('rule 2 %s: %s' % (sk, why))
                codes.append(code)
    for why in r3a['reasons']:
        reasons.append('rule 3a: ' + why)
    codes += r3a['codes']
    ci = cov.get('C_pose_cf_ci95')
    civ = (' (95 %% interval %.3f to %.3f)' % (ci[0], ci[1])) if ci else ''
    if placeholder:
        reasons.append('rule 4: not scoreable, %s; C_pose over collision-free device shapes %s%s'
                       % (rule4['not_scoreable_why'], 'not evaluated' if v4 is None else
                          '%.3f' % v4, civ))
        codes.append('R4 not scoreable: placeholder URDF limits')
    elif cov.get('home_in_collision'):
        reasons.append('rule 4: 0, ' + cov.get('why', 'the device collides at home'))
        codes.append('R4 the device collides with itself at home')
    elif not rule4['pass']:
        reasons.append('rule 4: C_pose over collision-free device shapes reachable from home %s%s '
                       '(pass mark %.0f percent)' % ('not evaluated' if v4 is None else
                                                    '%.3f' % v4, civ, 100 * RULE4_PASS))
        codes.append('R4 not evaluated' if v4 is None else
                     'R4 C_pose (collision-free) under 95 percent')
    for why in r['5']['reasons']:
        reasons.append('rule 5: ' + why)
    codes += r['5'].get('codes', [])
    passed = [rules[k]['pass'] for k in '12345']
    r4i = r['4']
    out = {
        'format': FORMAT, 'criteria': 'criteria-v1', 'scorer': SCORER_VERSION,
        'provenance': card.get('provenance'),
        'level': card['level'], 'arm': card['arm'], 'name': card['name'], 'set': card['set'],
        'headline': card['headline'], 'popularity_rank': card['popularity_rank'],
        'in_scope': card['in_scope'], 'planner': card['planner'],
        'plan_status': card['plan_status'], 'solve': card['solve'],
        'seed_rule_applied': card['seed_rule_applied'],
        'verdict': ('REPRODUCED' if all(passed) else
                    'NOT SCOREABLE (rule 4)' if (placeholder and all(
                        rules[k]['pass'] for k in '1235')) else 'FAILED'),
        'passes_1_2noend_3a_5': bool(r['1']['pass'] and rule2['pass_without_end_mount']
                                     and r3a['pass'] and r['5']['pass']),
        'reasons': reasons, 'reason_codes': sorted(set(codes)),
        'reason_code_counts': dict((c, codes.count(c)) for c in sorted(set(codes))),
        'rules': rules,
        'information': {
            'v0_rule3_full_range': {
                'pass': r['3'].get('pass'), 'joints_full_range': r['3'].get('joints_full_range'),
                'joints_total': r['3'].get('joints_total'), 'classes': r['3'].get('classes'),
                'degrees_lost': r['3'].get('degrees_lost'),
                'would_pass_at_cap': r['3'].get('would_pass_at_cap'),
                'joints': [dict((k, j.get(k)) for k in (
                    'module', 'joint', 'class', 'urdf_lower_deg', 'urdf_upper_deg',
                    'stop_contacts_deg', 'range_lost_deg', 'dead_wedge', 'problems'))
                    for j in r['3'].get('joints', [])]},
            'v0_rule4_touch': {
                'pass': r4i.get('pass'), 'statement': r4i.get('statement'),
                'collision_free_share_random': r4i.get('collision_free_share_random'),
                'witness_pairs': len(r4i.get('witnesses', [])),
                'first_witnesses': (r4i.get('witnesses') or [])[:12],
                'alone': r4i.get('alone'), 'robot_self_collision':
                r4i.get('robot_self_collision')},
            'graded': g, 'flags': card['flags']},
        'details': 'the v0 scorecard of the same run holds every rule 1, 2, 4 and 5 detail',
        'parameters': dict(card['parameters'], RULE4_PASS=RULE4_PASS,
                           OVERTRAVEL_TOL_DEG=OVERTRAVEL_TOL_DEG, R3B_SAMPLES=R3B_SAMPLES,
                           R3B_SEED=R3B_SEED),
        'urdf': card['urdf']}
    return out


# ---------------- the scorecard ----------------

def score(dump, urdf_path, entry, timeout=None, coverage=True, robot_meshes=None):
    t0 = time.time()
    urdf = Urdf(urdf_path)
    names = list(entry['arm_joints'])
    if dump.get('arm_joints') and list(dump['arm_joints']) != names:
        raise SystemExit('the dump\'s arm joints %r are not the corpus entry\'s %r'
                         % (dump['arm_joints'], names))
    dump.setdefault('arm_joints', names)
    model = None
    dims_diff = check_module_dims(dump['module']) if dump.get('module') else ['no module dims']
    with open(urdf_path, 'rb') as fh:
        sha = hashlib.sha256(fh.read()).hexdigest()
    if dump.get('urdf_sha256') and dump['urdf_sha256'] != sha:
        # the plan was made for another file: nothing of it can be scored against this one
        dump['_urdf_mismatch'] = ('the plan was made for a URDF of sha256 %s..., the file scored '
                                  'is %s...: scored as no plan' % (dump['urdf_sha256'][:12],
                                                                   sha[:12]))
    elif dump.get('modules') and dump.get('links') is not None:
        model = Model(dump, urdf, entry)
    r1 = rule1(dump, model, timeout)
    r2 = rule2(dump, model, urdf, entry)
    r3 = rule3(dump, model, urdf)
    r4 = rule4(dump, model, urdf, r3)
    r5 = rule5(dump, model)
    ws = None
    rob = robot_model(urdf, entry, robot_meshes)
    if model is not None and coverage:
        ws = Workspace(model, urdf, entry, r3, robot=rob[0]).run(with_collisions=True)
    rules = {'1': r1, '2': r2, '3': r3, '4': r4, '5': r5}
    reasons, codes = [], []
    for k in '12345':
        r = rules[k]
        if k == '2' and model is None:
            reasons.append('rule 2: no plan')
            codes.append('R2 no plan')
        elif k == '2':
            for sk, code in (('axes', 'R2 axis off the URDF axis'),
                             ('encoder', 'R2 encoder zero undefined (joint without a stop)'),
                             ('end_mount', 'R2 no end mount')):
                for why in r[sk]['reasons']:
                    reasons.append('rule 2 %s: %s' % (sk, why))
                    codes.append(code)
        else:
            for why in r['reasons']:
                reasons.append('rule %s: %s' % (k, why))
            codes.extend(r.get('codes', []))
    verdict = 'REPRODUCED' if all(rules[k]['pass'] for k in '12345') else 'FAILED'
    notes = ' '.join(entry.get('notes', []))
    card = {
        'format': FORMAT, 'criteria': CRITERIA, 'scorer': SCORER_VERSION,
        'level': 'plan-level (planner geometry, no CAD)',
        'arm': entry['key'], 'name': entry.get('name'), 'set': entry.get('set'),
        'headline': entry.get('headline'), 'popularity_rank': entry.get('popularity_rank'),
        'in_scope': entry.get('in_scope'),
        'planner': dump.get('planner'), 'plan_status': dump.get('status'),
        'plan_time_s': dump.get('time_s'), 'solve': {
            k: dump.get('solve', {}).get(k) for k in ('free_signs', 'combos_total',
                                                      'combos_tried', 'stopped_by_budget',
                                                      'budget_s', 'budget_clock')},
        'seed_rule_applied': bool(dump.get('seed', {}).get('events')),
        'provenance': r1['provenance'],
        'model_notes': model.notes if model is not None else [],
        'verdict': verdict, 'reasons': reasons, 'reason_codes': sorted(set(codes)),
        'reason_code_counts': dict((c, codes.count(c)) for c in sorted(set(codes))),
        'rules': rules, 'coverage': ws, 'graded': graded(dump, model, r1, r3, r4, ws, r5),
        'flags': {'placeholder_limits': 'placeholder' in notes.lower(),
                  'joints_range_excludes_zero': list(entry.get('flags', {}).get(
                      'excludes_zero', [])),
                  'module_dims_vs_doc': dims_diff},
        'parameters': parameters(),
        'urdf': os.path.relpath(urdf_path, REPO) if urdf_path.startswith(REPO) else urdf_path,
    }
    card['score_time_s'] = round(time.time() - t0, 1)
    r3a = rule3a(r3)
    r3b = rule3b(model, urdf, entry, r3, robot_meshes, robot=rob)
    v1 = card_v1(card, r3a, r3b)
    v1['score_time_s'] = round(time.time() - t0, 1)
    return card, v1


REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))


def parameters():
    g = globals()
    keys = ['AXIS_ANG_TOL_RAD', 'AXIS_POS_TOL_MM', 'FK_CHECK_POSES', 'STOP_TOL_DEG',
            'STOP_ENGAGE_MIN_MM', 'CAP_DEG', 'HYPOTHETICAL_CAPS', 'CONNECT_TOL_MM',
            'PLATE_SEAT_TOL_MM', 'MEAS_TOL_MM', 'WEB_MIN_MM', 'RING_MIN_MM', 'BEND_R_MIN_MM',
            'BEND_WALL_MIN_MM', 'M3_HEAD_R', 'M3_HEAD_H', 'INSERT_HEAD_CLEAR', 'BEDS',
            'SWEEP_MARGIN_DEG', 'SINGLE_STEP_DEG', 'PAIR_STEP_DEG', 'RANDOM_POSES',
            'RANDOM_SEED', 'COLLISION_TOL_MM', 'ARC_PIECE_DEG', 'LINE_PIECE_MM',
            'SECTOR_PIECE_DEG', 'OUTLINE_TOL_MM', 'PLA_G_CM3', 'XL330_G', 'BEARING_G',
            'C_POSE_SAMPLES', 'C_POSE_MAX', 'C_POSE_Z', 'C_POS_ROBOT_SAMPLES', 'C_POS_VOXEL_DIV', 'C_POS_IK_SEEDS',
            'C_DEVICE_SAMPLES', 'C_TASK_SAMPLES', 'C_TASK_MAX_DRAWS', 'C_SEED', 'C_POSE_TOL_MM',
            'C_POSE_TOL_DEG', 'C_IK_SEEDS', 'C_IK_ITERS', 'C_CF_TRIES', 'C_HASH_MM',
            'C_ROT_SCALE_MM', 'C_IK_SEEDS2', 'C_IK_ITERS2', 'C_DEDUPE_DEG', 'MEAS_TOL_MM',
            'C_PATH_STEP_DEG', 'C_ROADMAP_TRIES', 'C_REACH_STEP_DEG',
            'OVERTRAVEL_TOL_DEG', 'CONNECT_OVERLAP_MM', 'SECTION_TOL_DEG', 'END_MOUNT_TOL_MM',
            'END_MOUNT_TOL_RAD', 'END_MOUNT_MATERIAL_MM', 'DOC_BORE_R', 'PAD_PIECE_DEG',
            'TANGENT_TOL_DEG', 'SECTION_MIN_W_MM', 'SECTION_MIN_T_MM', 'FLUSH_TOL_MM',
            'END_FACE_TOL_MM', 'TOOL_PROBE_R_MM', 'TOOL_PROBE_MM', 'TOOL_BOX_MM']
    out = dict((k, g[k]) for k in keys)
    out['proxies'] = PROXIES
    out['SCORER'] = SCORER_VERSION
    return out


PROXIES = ('module stator: solid cylinder r 27, z -24.5..-4 (module frame; its bearing seat and '
           'actuator pocket are inside it); actuator: the XL330 box x -10..10, y -9.5..24.5, '
           'z -36.5..-10.5; joint stop: annular sector r 21.05..27, z -4..-0.4, 15 deg; link rotor '
           'pad: annular pieces r 6.9 (the O13.8 through bore) to pad_r, z 0..8, cut by the pad '
           'chord where there is one; fused rotor top: annular pieces r 6.9..18 z -5.001..0 and '
           'r 8..15.05 z -8..-5.001 (bore and recess open); link stop: annular sector r 20..pad_r, '
           'z -3.6..0, convex pieces of <= 10 deg; rotor M3 heads: cylinders r 2.75 from the seat '
           'z 6 to the head top z 9; ribbon: the W x T section swept along the dumped centre line '
           '(transported from the path start, turned by any recorded roll) as boxes (straights '
           '<= 40 mm, bends <= 3 deg, rolls <= 1 deg, lengthened to close the outer wedge), '
           'starting where its centre line leaves the pad bore; landing plate: the dumped outline '
           'simplified to 0.05 mm with the actuator opening (XL330 + 0.1 mm) cut out, convex '
           'pieces, over the plate z range; insert M3 heads: cylinders r 2.75, 3.0 under the free '
           'face; end link (gen-v2): the rotor side of a link (pad, top, stop, heads) plus its '
           'mount block, prisms of its dumped pieces over its z range. Still approximate: '
           'fillets, rounds, labels and the counterbores are not '
           'modelled (the heads fill the counterbores to within 0.35 mm); an edge-entry '
           "ribbon's end inside its own plate stays solid across the opening (the XL330 fills it "
           'to within 0.1 mm); the stator is solid; overlaps under 0.1 mm are not counted.')


TABLE_HEAD = ('| rank | arm | verdict | R1 | R2 (axes/encoder/end) | R3 | joints full range | '
              'R4 | R5 | links | C_pos | C_pose | C_conf | C_conf_cf | '
              'collision-free poses | moving mass g | first reason |')


def table_row(card):
    r = card['rules']
    g = card['graded']

    def pf(k):
        return 'pass' if r[k]['pass'] else 'FAIL'

    def num(k, fmt='%.3f'):
        return '-' if g.get(k) is None else fmt % g[k]
    top = card['reason_codes'][0] if card['reason_codes'] else ''
    return ('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |'
            % (card.get('popularity_rank') or '-', card['arm'], card['verdict'], pf('1'),
               '%s (%s/%s/%s)' % (pf('2'), 'p' if r['2']['axes']['pass'] else 'F',
                                  'p' if r['2']['encoder']['pass'] else 'F',
                                  'p' if r['2']['end_mount']['pass'] else 'F'),
               pf('3'), '%s/%s' % (r['3'].get('joints_full_range', 0),
                                   r['3'].get('joints_total', 0)),
               pf('4'), pf('5'),
               '%s/%s' % (g.get('links_planned'), g.get('links_needed')),
               num('C_pos'), num('C_pose'), num('C_conf'),
               num('C_conf_cf'), num('collision_free_share'),
               num('moving_mass_g', '%.0f'), top))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--dump', required=True)
    ap.add_argument('--corpus', default=os.path.join(REPO, 'arms', 'corpus.json'))
    ap.add_argument('--arm', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--urdf', help='override the URDF path (tests only)')
    ap.add_argument('--out-v1', help='also write the criteria v1 scorecard here')
    ap.add_argument('--robot-meshes', help='directory with the robot\'s own mesh files, for '
                    'rule 3b of v1 (data only)')
    ap.add_argument('--bed', action='append', default=[],
                    help='NAME=XxYxZ mm, adds or replaces a printer bed (information only)')
    ap.add_argument('--no-coverage', action='store_true',
                    help='skip the workspace / configuration coverage (tests only)')
    ap.add_argument('--timeout-s', type=float, default=None,
                    help='the planner run was killed at this many seconds (run_corpus)')
    a = ap.parse_args(argv)
    for b in a.bed:
        nm, dims = b.split('=')
        BEDS[nm] = tuple(float(v) for v in dims.lower().split('x'))
    with open(a.corpus) as fh:
        corpus = json.load(fh)
    entry = [e for e in corpus['arms'] if e['key'] == a.arm][0]
    urdf = a.urdf or os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(a.corpus)),
                                                   '..', entry['urdf']))
    with open(a.dump) as fh:
        dump = json.load(fh)
    card, v1 = score(dump, urdf, entry, a.timeout_s, coverage=not a.no_coverage,
                     robot_meshes=a.robot_meshes)
    for obj, pth in ((card, a.out), (v1, a.out_v1)):
        if not pth:
            continue
        tmp = pth + '.tmp'
        with open(tmp, 'w') as fh:
            json.dump(obj, fh, indent=1, sort_keys=True, default=float)
        os.replace(tmp, pth)
    print(table_row(card))
    print('v1: %s, rule 4 %s, 1+2(no end)+3a+5 %s' % (
        v1['verdict'], v1['rules']['4']['value'], v1['passes_1_2noend_3a_5']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
