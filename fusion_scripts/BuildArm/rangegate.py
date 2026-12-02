"""EXO-526: the RANGE GATE. Takes an arm plan (`sweepgen.plan_arm`) and says, per joint, which
part of its URDF range the planned arm can actually reach: only a STOP may touch.

    gate = range_gate(plan)        # {joint label: {'free', 'lost', 'witnesses'}, ...}
    hits = pose_contacts(plan, {'Y4': math.radians(-25)})

Pure Python, no Fusion, nothing arm-specific: a later scoring tool can call it for any plan.

BODIES. Body 0 is the base (module 1's stator side); body k is everything that turns with URDF
joint k's child: module k's rotor face, the link leaving joint k (its rotor pad with the fused
top and the link stop, its ribbon and its landing plate) and module k+1's stator side (the
stator shell and the XL330). Each body is a set of TIGHT CONVEX PROXIES:
  stator shell   the exact cylinder r 27.001, z -24.501..-4.0, and above it the joint stop
                 sector (r 21.05..27, z -4.0..-0.4, 15 deg; EXO-578: the shell is not solid
                 up to -0.4 - Codex EXO-575 found a false contact there)
  screw heads    EXO-578: the four rotor M3 heads on every pad (r 2.75, seat to +3) and the
                 three insert heads under every plate's free face
  XL330          the box CUTOUT_X x CUTOUT_Y x ACT_Z (the actuator itself)
  rotor face     the exact cylinder r 18, z -0.4..0
  rotor pad      the exact cylinder r pad_r, z 0..ROTOR_PAD_T (chord ignored: conservative)
  fused top      the exact cylinder r 18, z -5.001..0
  link stop      its sector, r STOP_R_IN..pad_r, z -STOP_H..0, in convex pieces of <= 30 deg
  ribbon         convex hulls of the section's corners at both ends of pieces <= 25 mm (twist
                 zones <= 5 mm, arcs <= 10 deg), inflated by the arc's sagitta and the twist's
  landing plate  the plate outline in fan wedges about its centre, hulls, z -32.5..-24.5
INTENDED CONTACT (never counted): at each joint, module k's stator side against module k's
rotor face, the rotor pad, the fused top and the link stop - the bearing and the stop.

POSES. The URDF product of exponentials about the joints' axes at q = 0 (screw axes through
their origins): body k moves by exp(xi_1 q_1) ... exp(xi_k q_k).

CONTACT. Gilbert-Johnson-Keerthi on support functions (exact for the cylinders and the hulls);
two proxies touching or overlapping is a contact. Bounding spheres cull first.

SAMPLING. Each joint alone through its URDF range at `step` deg (others at 0), every body
pair across it, non-adjacent bodies included; the edges of every lost interval bisected to
`refine` deg. Then every pair of NEIGHBOURING joints jointly on a `pair_step` grid and every
three consecutive joints on a `triple_step` grid. A lost interval is the contact set at the
step resolution: a contact narrower than `step` between two samples can be missed, and a fold
needing four or more joints at once is not sampled (stated with every result).
"""
import math

import armgen as g


STEP_DEG = 2.0
PAIR_STEP_DEG = 15.0
TRIPLE_STEP_DEG = 30.0
REFINE_DEG = 0.1
RIBBON_PIECE = 25.0
TWIST_PIECE = 5.0
ARC_PIECE_DEG = 10.0
PLATE_WEDGE_DEG = 20.0
STATOR = (-24.501, g.MODULE_Z_TOP, 27.001)   # EXO-578: the shell stops at -4.0; above it only
                                              # the joint stop sector stands (JOINT_STOP)
JOINT_STOP = (g.JOINT_STOP_LO_DEG, g.JOINT_STOP_HI_DEG, g.JOINT_STOP_R_IN, g.MODULE_R,
              g.JOINT_STOP_Z[0], g.JOINT_STOP_Z[1])
HEAD_R = 2.75                                 # ISO 4762 M3 head O5.5 x 3.0 (exo-joint.md)
HEAD_H = 3.0
ROTOR_FACE = (-0.4, 0.0, 18.0)
FUSED_TOP = (g.TOP_SHOULDER_Z, 0.0, g.TOP_DISK_R)
XL330 = (g.CUTOUT_X[0], g.CUTOUT_X[1], g.CUTOUT_Y[0], g.CUTOUT_Y[1], g.ACT_Z[0], g.ACT_Z[1])
PLATE_Z = (g.STATOR_UNDERSIDE_Z - g.PAD_T, g.STATOR_UNDERSIDE_Z)


# ---------------- small vector algebra ----------------
def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a, b, k=1.0):
    return (a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2])


def _neg(a):
    return (-a[0], -a[1], -a[2])


def _norm(a):
    return math.sqrt(_dot(a, a))


def _mv(R, v):
    return (R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2])


def _mtv(R, v):
    return (R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2],
            R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2],
            R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2])


def _mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _rot(axis, ang):
    x, y, z = axis
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


IDENT = ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], (0.0, 0.0, 0.0))


def _tmul(A, B):
    """(R, t) o (R, t)."""
    return _mm(A[0], B[0]), _add(_mv(A[0], B[1]), A[1])


# ---------------- proxies ----------------
_STAT, _ROT = {'stator', 'xl330', 'jointstop'}, {'rotorface', 'pad', 'fusedtop', 'stop',
                                                 'rotorheads'}


def _tag(p):
    """Cache the module label and part of a proxy name (`_intended` reads them)."""
    lab, _sep, part = p.name.partition('.')
    p.lab, p.kind = lab, (1 if part in _STAT else 2 if part in _ROT else 0)


def _box_apart(a, Ma, ca, b, Mb, cb):
    """Do the two proxies' home boxes, moved with their bodies, miss each other?"""
    Ra, Rb = Ma[0], Mb[0]
    for i in range(3):
        ha = abs(Ra[i][0]) * a.bh[0] + abs(Ra[i][1]) * a.bh[1] + abs(Ra[i][2]) * a.bh[2]
        hb = abs(Rb[i][0]) * b.bh[0] + abs(Rb[i][1]) * b.bh[1] + abs(Rb[i][2]) * b.bh[2]
        if abs(ca[i] - cb[i]) > ha + hb:
            return True
    return False


class Hull(object):
    """A convex hull of points (home world coordinates, mm), inflated by `pad`."""

    def __init__(self, name, pts, pad=0.0):
        self.name, self.pts, self.pad = name, [tuple(p) for p in pts], pad
        c = tuple(sum(p[i] for p in self.pts) / len(self.pts) for i in range(3))
        self.c, self.r = c, max(_norm(_sub(p, c)) for p in self.pts) + pad
        lo = [min(p[i] for p in self.pts) - pad for i in range(3)]
        hi = [max(p[i] for p in self.pts) + pad for i in range(3)]
        # EXO-578: the home axis-aligned box, moved with its body for a cheap rejection
        self.bc = tuple((lo[i] + hi[i]) / 2.0 for i in range(3))
        self.bh = tuple((hi[i] - lo[i]) / 2.0 for i in range(3))
        _tag(self)

    def support(self, d):
        best, bp = None, None
        for p in self.pts:
            v = p[0] * d[0] + p[1] * d[1] + p[2] * d[2]
            if best is None or v > best:
                best, bp = v, p
        if self.pad:
            n = _norm(d)
            if n > 0.0:
                return _add(bp, d, self.pad / n)
        return bp


class Cyl(object):
    """A solid cylinder: axis point p0, unit axis k, from h0 to h1 along it, radius r."""

    def __init__(self, name, p0, k, h0, h1, r):
        self.name, self.p0, self.k, self.h0, self.h1, self.rad = name, p0, k, h0, h1, r
        self.c = _add(p0, k, (h0 + h1) / 2.0)
        self.r = math.hypot(r, (h1 - h0) / 2.0)
        hl = (h1 - h0) / 2.0
        self.bc = self.c
        self.bh = tuple(abs(k[i]) * hl + r * math.sqrt(max(0.0, 1.0 - k[i] * k[i]))
                        for i in range(3))
        _tag(self)

    def support(self, d):
        a = _dot(d, self.k)
        p = _add(self.p0, self.k, self.h1 if a > 0.0 else self.h0)
        perp = _sub(d, (self.k[0] * a, self.k[1] * a, self.k[2] * a))
        # d (nearly) along the axis: the radial part is rounding noise, and normalising it
        # would push the point off the cap (found by the point-in-cylinder test)
        b = _dot(perp, self.k)
        perp = _sub(perp, (self.k[0] * b, self.k[1] * b, self.k[2] * b))
        n = _norm(perp)
        if n > 1e-9 * _norm(d):
            p = _add(p, perp, self.rad / n)
        return p


def _moved_support(shape, M, d):
    """Support of `shape` moved by the rigid motion M = (R, t), in world."""
    return _add(_mv(M[0], shape.support(_mtv(M[0], d))), M[1])


# ---------------- GJK (boolean) ----------------
def _same(a, b):
    return _dot(a, b) > 0.0


def _triple(a, b, c):
    return _cross(_cross(a, b), c)


def _line(s):
    a, b = s[0], s[1]
    ab, ao = _sub(b, a), _neg(a)
    if _same(ab, ao):
        return [a, b], _triple(ab, ao, ab)
    return [a], ao


def _triangle(s):
    a, b, c = s[0], s[1], s[2]
    ab, ac, ao = _sub(b, a), _sub(c, a), _neg(a)
    abc = _cross(ab, ac)
    if _same(_cross(abc, ac), ao):
        if _same(ac, ao):
            return [a, c], _triple(ac, ao, ac)
        return _line([a, b])
    if _same(_cross(ab, abc), ao):
        return _line([a, b])
    if _same(abc, ao):
        return [a, b, c], abc
    return [a, c, b], _neg(abc)


def _tetra(s):
    a, b, c, d = s[0], s[1], s[2], s[3]
    ab, ac, ad, ao = _sub(b, a), _sub(c, a), _sub(d, a), _neg(a)
    abc, acd, adb = _cross(ab, ac), _cross(ac, ad), _cross(ad, ab)
    if _same(abc, ao):
        return _triangle([a, b, c]), False
    if _same(acd, ao):
        return _triangle([a, c, d]), False
    if _same(adb, ao):
        return _triangle([a, d, b]), False
    return None, True


def intersect(A, MA, B, MB, max_iter=80):
    """Do proxies A (moved by MA) and B (moved by MB) touch or overlap? GJK, newest point
    first (the textbook formulation); a degenerate direction counts as touching."""
    def sup(d):
        return _sub(_moved_support(A, MA, d), _moved_support(B, MB, _neg(d)))
    d = _sub(_add(_mv(MA[0], A.c), MA[1]), _add(_mv(MB[0], B.c), MB[1]))
    if _norm(d) < 1e-12:
        d = (1.0, 0.0, 0.0)
    p = sup(d)
    simplex = [p]
    d = _neg(p)
    for _ in range(max_iter):
        if _dot(d, d) < 1e-20:
            return True
        p = sup(d)
        if _dot(p, d) < 0.0:
            return False
        simplex = [p] + simplex
        if len(simplex) == 2:
            simplex, d = _line(simplex)
        elif len(simplex) == 3:
            simplex, d = _triangle(simplex)
        else:
            res, inside = _tetra(simplex)
            if inside:
                return True
            simplex, d = res
    return True


# ---------------- the bodies of a plan ----------------
def _frame_mm(plan, lab):
    R, t = plan['frames'][lab]
    return R, (t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0)


def _to_world(F, p):
    return _add(_mv(F[0], p), F[1])


def _module_cyl(name, F, band):
    z0, z1, r = band
    return Cyl(name, F[1], (F[0][0][2], F[0][1][2], F[0][2][2]), z0, z1, r)


def _box(name, F, box):
    x0, x1, y0, y1, z0, z1 = box
    return Hull(name, [_to_world(F, (x, y, z)) for x in (x0, x1) for y in (y0, y1)
                       for z in (z0, z1)])


def _stop_pieces(name, F, ang, half, pad_r, h, r_in=None, ear=None):
    """The link stop block (r_in .. pad_r, z -h .. 0) in pieces of at most 30 deg; EXO-916 2:
    with `ear` (a lug's pad ear {r_in, r_out, z}) the pad grown over the block's arc too."""
    r_in = g.STOP_R_IN if r_in is None else r_in
    out = []
    lo, hi = ang - half, ang + half
    n = max(1, int(math.ceil((hi - lo) / 30.0)))
    for k in range(n):
        a0 = math.radians(lo + (hi - lo) * k / n)
        a1 = math.radians(lo + (hi - lo) * (k + 1) / n)
        pts = []
        for a in (a0, (a0 + a1) / 2.0, a1):
            for r in (r_in, pad_r):
                for z in (-h, 0.0):
                    pts.append(_to_world(F, (r * math.cos(a), r * math.sin(a), z)))
        # the outer arc bulges past its chord by r (1 - cos(span/4)) between the samples
        out.append(Hull('%s.stop' % name, pts, pad_r * (1.0 - math.cos((a1 - a0) / 4.0))))
        if ear:
            out.append(_sector('%s.stop' % name, F, math.degrees(a0), math.degrees(a1),
                               ear['r_in'], ear['r_out'], ear['z'][0], ear['z'][1]))
    return out


def _sector(name, F, a0, a1, r0, r1, z0, z1):
    """A ring sector (deg, mm, module frame) as one hull, padded by its outer arc's sagitta."""
    angs = [math.radians(a0 + (a1 - a0) * i / 2.0) for i in range(3)]
    pts = [_to_world(F, (r * math.cos(a), r * math.sin(a), z)) for a in angs
           for r in (r0, r1) for z in (z0, z1)]
    return Hull(name, pts, r1 * (1.0 - math.cos(math.radians(a1 - a0) / 4.0)))


def _rotor_heads(lab, F):
    """EXO-578 (Codex EXO-575): the four rotor M3 heads on a link's pad, seat to head top."""
    z0 = g.rotor_head_seat_z()
    out = []
    for a in g.ROTOR_HOLE_ANGLES:
        c = (g.ROTOR_HOLE_RADIUS * math.cos(math.radians(a)),
             g.ROTOR_HOLE_RADIUS * math.sin(math.radians(a)), 0.0)
        out.append(Cyl('%s.rotorheads' % lab, _to_world(F, c),
                       (F[0][0][2], F[0][1][2], F[0][2][2]), z0, z0 + HEAD_H, HEAD_R))
    return out


def _insert_heads(name, FB):
    """The three insert M3 heads under a landing plate's free face, in module B's true frame."""
    zf = g.STATOR_UNDERSIDE_Z - g.PAD_T
    out = []
    for a in g.INSERT_ANGLES:
        c = (g.INSERT_RADIUS * math.cos(math.radians(a)),
             g.INSERT_RADIUS * math.sin(math.radians(a)), 0.0)
        out.append(Cyl('%s.insertheads' % name, _to_world(FB, c),
                       (FB[0][0][2], FB[0][1][2], FB[0][2][2]), zf - HEAD_H, zf, HEAD_R))
    return out


def _section_corners(p, d, n, wd, hw, ht):
    return [tuple(p[i] + n[i] * ht * a + wd[i] * hw * b for i in range(3))
            for a in (-1.0, 1.0) for b in (-1.0, 1.0)]


def _ribbon_pieces(name, F, route):
    """The swept section in convex pieces, frame A -> world."""
    import pairgen
    import sweepgen as s
    u, w = route['u'], route['w']
    hw, ht = route['width'] / 2.0, route['thickness'] / 2.0
    rolls = route.get('roll') or [(0.0, 0.0)] * len(route['path'])

    def A(q):
        return _to_world(F, (u[0] * q[0] + w[0] * q[1], u[1] * q[0] + w[1] * q[1], q[2]))
    out = []
    for i, sg in enumerate(route['path']):
        rr = rolls[i]
        if sg[0] == 'line':
            L = math.sqrt(sum((sg[2][k] - sg[1][k]) ** 2 for k in range(3)))
            if L < 1e-9:
                continue
            twist = abs(rr[1] - rr[0])
            piece = TWIST_PIECE if twist > 0.0 else RIBBON_PIECE
            n = max(1, int(math.ceil(L / piece)))
            pts_at = [tuple(sg[1][k] + (sg[2][k] - sg[1][k]) * j / n for k in range(3))
                      for j in range(n + 1)]
            for j in range(n):
                corners = []
                for p in (pts_at[j], pts_at[j + 1]):
                    d, nn, wd = pairgen.rolled_frame(sg, p, rr)
                    corners += [A(c) for c in _section_corners(p, d, nn, wd, hw, ht)]
                dtw = twist / n
                pad = math.hypot(hw, ht) * (1.0 - math.cos(dtw / 2.0)) + 1e-6
                out.append(Hull('%s.ribbon' % name, corners, pad))
        else:
            _, p0, pm, p1, c, r = sg
            pts = s._sample(sg, 0.05)
            ang = math.atan2(
                _norm(_cross(_sub(p0, c), _sub(p1, c))), _dot(_sub(p0, c), _sub(p1, c)))
            n = max(1, int(math.ceil(math.degrees(ang) / ARC_PIECE_DEG)))
            idx = [int(round(j * (len(pts) - 1) / n)) for j in range(n + 1)]
            for j in range(n):
                corners = []
                for p in (pts[idx[j]], pts[idx[j + 1]]):
                    d, nn, wd = pairgen.rolled_frame(sg, p, rr)
                    corners += [A(cc) for cc in _section_corners(p, d, nn, wd, hw, ht)]
                da = ang / n
                pad = (r + math.hypot(hw, ht)) * (1.0 - math.cos(da / 2.0)) + 1e-6
                out.append(Hull('%s.ribbon' % name, corners, pad))
    return out


def _plate_wedges(name, F, route):
    Rt = route.get('R_t') or route['R_b']
    t_ab = route['numbers']['t_ab']
    poly = []
    for sg in route['flange']:
        poly += g._seg_points(sg, 0.5)
    angs = [math.atan2(p[1], p[0]) for p in poly]
    order = sorted(range(len(poly)), key=lambda i: angs[i])
    out = []
    step = math.radians(PLATE_WEDGE_DEG)
    a = -math.pi
    while a < math.pi:
        sel = [poly[i] for i in order if a - 1e-9 <= angs[i] <= a + step + 1e-9]
        if sel:
            pts2 = [(0.0, 0.0)] + sel
            pts = []
            for (x, y) in pts2:
                for z in PLATE_Z:
                    pa = [t_ab[k] + Rt[k][0] * x + Rt[k][1] * y + Rt[k][2] * z for k in range(3)]
                    pts.append(_to_world(F, pa))
            out.append(Hull('%s.plate' % name, pts, 0.0))
        a += step
    # the rim between two neighbouring sample points bulges past the chord: covered by
    # 0.5 mm sampling (sagitta < 0.002 mm at r 15)
    return out


def bodies(plan):
    """[[proxy, ...] per body], body 0 = base. Proxy names carry the module / link label and
    the part, so the exclusions and the witnesses can name them."""
    order = plan['order']
    B = [Body() for _ in range(len(order) + 1)]
    for k, lab in enumerate(order):
        F = _frame_mm(plan, lab)
        # module k+1 (1-based k+1 = lab) stator side lives in body k; its rotor parts in k+1
        B[k].append(_module_cyl('%s.stator' % lab, F, STATOR))
        B[k].append(_box('%s.xl330' % lab, F, XL330))
        # EXO-672: the stator's joint stop arc is per joint (armgen.stop_arcs)
        a_js = ((plan.get('stops') or {}).get(lab) or {}).get('joint_stop_arc')
        js = JOINT_STOP if a_js is None else (
            math.degrees(g.JOINT_STOP_MID - a_js / 2.0),
            math.degrees(g.JOINT_STOP_MID + a_js / 2.0)) + JOINT_STOP[2:]
        st_l = (plan.get('stops') or {}).get(lab) or {}
        r_js = st_l.get('joint_stop_r_out')
        if r_js:
            js = js[:3] + (r_js,) + js[4:]       # EXO-672: the strong stop's lug
        if st_l.get('joint_stop_r_in'):
            js = js[:2] + (st_l['joint_stop_r_in'],) + js[3:]   # EXO-916 2: the 3 mm root
        # EXO-672: a wide stator block (equal arcs: 90 deg on a 180 deg joint) in pieces of at
        # most 30 deg, so the sagitta pad stays under 0.25 mm (one 90 deg hull was padded 2 mm
        # past r 27 and touched the outgoing ribbon at home)
        npc = max(1, int(math.ceil((js[1] - js[0]) / 30.0 - 1e-9)))
        bt = st_l.get('joint_stop_buttress')
        for ip in range(npc):
            a0_, a1_ = (js[0] + (js[1] - js[0]) * ip / npc, js[0] + (js[1] - js[0]) * (ip + 1)
                        / npc)
            B[k].append(_sector('%s.jointstop' % lab, F, a0_, a1_, *js[2:]))
            if bt:
                # EXO-916 2: the lug's 45 deg buttress down the stator wall
                B[k].append(_sector('%s.jointstop' % lab, F, a0_, a1_, bt['r_in'],
                                    bt['r_out'], bt['z'][0], bt['z'][1]))
        B[k + 1].append(_module_cyl('%s.rotorface' % lab, F, ROTOR_FACE))
    for L in plan['links']:
        if L.get('route') is None:
            continue          # EXO-608: a refused link builds no pad, stop or screws
        a = L['a']
        k = order.index(a) + 1
        F = _frame_mm(plan, a)
        B[k].append(_module_cyl('%s.pad' % a, F, (0.0, g.ROTOR_PAD_T, L['pad_r'])))
        B[k].append(_module_cyl('%s.fusedtop' % a, F, FUSED_TOP))
        r = L.get('route')
        st = (plan.get('stops') or {}).get(a)
        if st:
            B[k] += _stop_pieces(a, F, st['stop_angle'], st['stop_half'],
                                 st.get('stop_r_out') or L['pad_r'], st.get('stop_h', g.STOP_H),
                                 st.get('stop_r_in'), st.get('stop_pad_ear'))
        B[k] += _rotor_heads(a, F)
        if r is not None:
            B[k] += _ribbon_pieces(L['name'], F, r)
            B[k] += _plate_wedges(L['name'], F, r)
            B[k] += _insert_heads(L['name'], _frame_mm(plan, L['b']))
    E = plan.get('end_link')
    if E is not None and not E.get('refused'):
        # EXO-578: the end link on the last rotor - pad, fused top, stop, mount block
        a = E['a']
        k = order.index(a) + 1
        F = _frame_mm(plan, a)
        B[k].append(_module_cyl('%s.pad' % a, F, (E['pad_z'][0], E['pad_z'][1], E['pad_r'])))
        B[k].append(_module_cyl('%s.fusedtop' % a, F, FUSED_TOP))
        B[k] += _rotor_heads(a, F)
        st = E.get('stop')
        if st:
            B[k] += _stop_pieces(a, F, st['stop_angle'], st['stop_half'],
                                 st.get('stop_r_out') or E['pad_r'], st.get('stop_h', g.STOP_H),
                                 st.get('stop_r_in'), st.get('stop_pad_ear'))
        if E.get('tool'):
            B[k].append(Hull('%s.tool' % E['name'], [_to_world(F, c) for c in E['tool']['corners']]))
        z0, z1 = E['mount_z']
        for pc in E['mount_pieces']:
            pts = [_to_world(F, (x, y, z)) for (x, y) in pc for z in (z0, z1)]
            # the lobes' outer arcs are sampled every 5 deg: their sagitta is the pad
            B[k].append(Hull('%s.mount' % E['name'], pts,
                             E['pad_r'] * (1.0 - math.cos(math.radians(2.5)))))
    return B


def _intended(a, b):
    """Module k's stator side against module k's own rotor parts: the bearing and the stop."""
    return a.lab == b.lab and a.kind and b.kind and a.kind != b.kind


# ---------------- kinematics ----------------
def is_tool(name):
    """EXO-672: is this proxy the tool box on the mount (the robot's gripper stand-in, not a
    part of the device)?"""
    return name.endswith('.tool')


def split_contacts(hits):
    """EXO-672: contact pairs -> (device pairs, the parts the tool box meets): the tool box is
    the robot's gripper, so its contacts are kept apart from the device's own."""
    dev, tool = [], []
    for a_, b_ in hits:
        if is_tool(a_):
            tool.append(b_)
        elif is_tool(b_):
            tool.append(a_)
        else:
            dev.append((a_, b_))
    return sorted(set(dev)), sorted(set(tool))


def rest_contacts(plan, Bs=None):
    """EXO-672: (device contact pairs, parts the tool box meets) at the reference pose, every
    body pair. A device contact there fails rule 4 outright (the scorer's home pose); the
    tool's is the gripper against the device, information and a placement preference."""
    Bs = Bs or bodies(plan)
    nb = len(Bs)
    return split_contacts(contacts(Bs, motions(plan, {}),
                                   [(i, k) for i in range(nb) for k in range(i + 1, nb)]))


def tool_contacts_at_rest(plan):
    """EXO-608: what the end link's tool box touches at the reference pose (any body)."""
    return rest_contacts(plan)[1]


FACE_PROBE_R = 20.0      # EXO-672: the tool side of the mount face that must be free at q = 0,
FACE_PROBE_H = 20.0      # a cylinder this wide and this long out of the face (the scorer's
                         # rule 2c probe, TOOL_PROBE_R_MM x TOOL_PROBE_MM)


def face_blocked(plan, Bs=None):
    """EXO-672: the device parts inside the FACE_PROBE_R x FACE_PROBE_H cylinder that stands on
    the end link's mount face about the flange origin, along the face's outward normal, with
    every joint at 0 (the URDF zero, as rule 2c reads it). [] when free or no end link."""
    E = plan.get('end_link')
    if E is None or E.get('refused'):
        return []
    Bs = Bs or bodies(plan)
    k = plan['order'].index(E['a']) + 1
    F = _frame_mm(plan, E['a'])
    face = E['mount_z'][1]
    tl = E['tip_local']
    probe = Cyl('%s.probe' % E['name'], _to_world(F, (tl[0], tl[1], 0.0)),
                (F[0][0][2], F[0][1][2], F[0][2][2]), face + 0.1, face + 0.1 + FACE_PROBE_H,
                FACE_PROBE_R)
    M = motions(plan, dict((j['label'], 0.0) for j in plan['joints']))
    out = []
    for i, body in enumerate(Bs):
        for p in body:
            if is_tool(p.name):
                continue
            if intersect(probe, M[k], p, M[i]):
                out.append(p.name)
    return sorted(set(out))


def reference_pose(plan):
    """EXO-578 (Fable, EXO-582): the pose a joint is HELD at while others move - 0 where its
    URDF range contains 0, else the limit nearest 0 (Panda joint4, FR3, Jaco2: q = 0 is
    outside their range, and a gate holding them there judged poses the robot never takes).
    {label: rad}; a joint without limits is held at 0."""
    out = {}
    for j in plan['joints']:
        w = _device_range(j, plan) if j.get('lower') is not None else None
        if w is None:
            out[j['label']] = 0.0
            continue
        # EXO-672 (Codex, EXO-734): a whole turn of the URDF zero inside the window IS the
        # zero shape (the scorer's home); only when no turn of it fits, the nearest edge
        z = _wrap_into(0.0, w)
        out[j['label']] = z if z is not None else min(max(0.0, w[0]), w[1])
    return out


def motions(plan, q):
    """Rigid motion of every body at joint angles q {label: rad}, a joint q does not name held
    at `reference_pose`: the product of exponentials about the joint axes at the drawn pose
    (q = 0). M[0] = identity (the base)."""
    out = [IDENT]
    M = IDENT
    ref = reference_pose(plan)
    for j in plan['joints']:
        a = q[j['label']] if j['label'] in q else ref[j['label']]
        o = tuple(j['origin'])
        R = _rot(tuple(j['axis']), a)
        step = (R, _sub(o, _mv(R, o)))           # rotation by a about the axis through o
        M = _tmul(M, step)
        out.append(M)
    return out


def _pairs_across(n_bodies, moving):
    """Body pairs whose relative motion depends on the joints in `moving` (0-based)."""
    lo, hi = min(moving), max(moving)
    out = []
    for i in range(n_bodies):
        for j in range(i + 1, n_bodies):
            # bodies i < j move apart if some moving joint lies between them: i <= m < j
            if any(i <= m < j for m in moving):
                out.append((i, j))
    return out


def _body_sphere(body):
    """(centre, radius) bounding a body's proxies at home, cached on the proxy list."""
    sph = getattr(body, 'sphere', None)
    if sph is None:
        c = tuple(sum(p.c[i] for p in body) / len(body) for i in range(3))
        sph = (c, max(_norm(_sub(p.c, c)) + p.r for p in body))
        try:
            body.sphere = sph
        except AttributeError:
            pass
    return sph


class Body(list):
    """A body's proxies (a list), with its bounding sphere cached (EXO-578)."""
    sphere = None


def contacts(Bs, M, pairs, home=None):
    """The proxy pairs in contact under motions M, excluding the intended ones (and, when
    `home` is given, the pairs already in contact at q = 0, reported apart). EXO-578: the
    whole body pair is rejected on bounding spheres, then each proxy pair on spheres and on
    its home box moved with its body, before GJK; the answer is the same."""
    import sweepgen as _s
    hits = []
    moved = {}
    # EXO-672: what this call costs, counted (sweepgen.WORK_*): bodies moved, proxy pairs
    # walked, home boxes compared, GJK runs
    n_mv, n_pp, n_box, n_gjk = 0, 0, 0, 0

    def centres(i):
        if i not in moved:
            R, t = M[i]
            moved[i] = [(p, _add(_mv(R, p.c), t), _add(_mv(R, p.bc), t)) for p in Bs[i]]
        return moved[i]
    for i, j in pairs:
        if not Bs[i] or not Bs[j]:
            continue
        si, sj = _body_sphere(Bs[i]), _body_sphere(Bs[j])
        if _norm(_sub(_add(_mv(M[i][0], si[0]), M[i][1]),
                      _add(_mv(M[j][0], sj[0]), M[j][1]))) > si[1] + sj[1]:
            continue
        cj = centres(j)
        ci = centres(i)
        n_pp += len(ci) * len(cj)
        for a, ca, ba in ci:
            for b, cb, bb in cj:
                d0, d1, d2 = ca[0] - cb[0], ca[1] - cb[1], ca[2] - cb[2]
                rr = a.r + b.r
                if d0 * d0 + d1 * d1 + d2 * d2 > rr * rr:
                    continue
                if _intended(a, b):
                    continue
                if home is not None and (a.name, b.name) in home:
                    continue
                n_box += 1
                if _box_apart(a, M[i], ba, b, M[j], bb):
                    continue
                n_gjk += 1
                if intersect(a, M[i], b, M[j]):
                    hits.append((a.name, b.name))
    n_mv = sum(len(v) for v in moved.values())
    _s.add_work(_s.WORK_POSE + _s.WORK_PROXY_MOVE * n_mv + _s.WORK_PROXY_PAIR * n_pp
                + _s.WORK_BOX * n_box + _s.WORK_GJK * n_gjk)
    _s.add_work(0.0, 'pose')
    _s.add_work(0.0, 'proxy_move', n_mv)
    _s.add_work(0.0, 'proxy_pair', n_pp)
    _s.add_work(0.0, 'box', n_box)
    _s.add_work(0.0, 'gjk', n_gjk)
    return hits


def pose_contacts(plan, q, Bs=None):
    """Every non-intended proxy contact of the plan at joint angles q {label: rad}."""
    Bs = Bs or bodies(plan)
    M = motions(plan, q)
    n = len(Bs)
    return sorted(set(contacts(Bs, M, [(i, j) for i in range(n) for j in range(i + 1, n)])))


def _intervals(samples):
    """[(q, hit)] sorted -> lists of (lo, hi) of the hit runs and the free runs."""
    lost, free = [], []
    cur, start = None, None
    for q, h in samples:
        if cur is None or h != cur:
            if cur is not None:
                (lost if cur else free).append((start, prev))
            cur, start = h, q
        prev = q
    if cur is not None:
        (lost if cur else free).append((start, prev))
    return lost, free


def range_gate(plan, step=STEP_DEG, pair_step=PAIR_STEP_DEG, refine=REFINE_DEG, pairs=True,
               triple_step=TRIPLE_STEP_DEG, poses=(), random_poses=300):
    """Per joint: the FREE and LOST parts of its URDF range with the planned arm, and a witness
    pose and the touching proxies for each lost interval; then every pair of neighbouring
    joints on a `pair_step` grid and (`triple_step`, None to skip) every three consecutive
    joints on a coarser one; then any explicit `poses` ({label: deg}) the caller names.
    Returns {'home': [...], 'joints': {label: {...}}, 'pairs': [...], 'triples': [...],
    'poses': [...], 'resolution': ...}."""
    Bs = bodies(plan)
    n = len(Bs)
    J = plan['joints']
    order = [j['label'] for j in J]
    M0 = motions(plan, {})
    home = set(contacts(Bs, M0, [(i, k) for i in range(n) for k in range(i + 1, n)]))
    out = {'home': sorted(home), 'joints': {}, 'pairs': [], 'triples': [], 'poses': [],
           'reference_deg': dict((k, math.degrees(v)) for k, v in reference_pose(plan).items()),
           'resolution': 'single joints every %.1f deg (edges to %.2f), neighbour pairs every '
                         '%.0f deg%s, the other joints held at the reference pose (0, or the '
                         'limit nearest 0); proxies as in rangegate'
                         % (step, refine, pair_step,
                            '' if not (pairs and triple_step) else
                            ', three consecutive joints every %.0f deg' % triple_step)}
    import sweepgen as _s
    out['truncated'] = None
    for k, j in enumerate(J):
        lo, hi = j['lower'], j['upper']
        if lo is None:
            continue
        if _s.out_of_budget():
            out['truncated'] = 'the planning budget ended before joint %s' % j['label']
            break
        pr = _pairs_across(n, [k])

        def hit_at(a):
            return contacts(Bs, motions(plan, {j['label']: a}), pr, home)
        m = max(1, int(math.ceil(math.degrees(hi - lo) / step)))
        qs = [lo + (hi - lo) * i / m for i in range(m + 1)]
        res = [(a, hit_at(a)) for a in qs]
        flags = [(a, bool(h)) for a, h in res]
        lost, free = _intervals(flags)

        def edge(a_in, a_out):
            """Bisect the boundary between a hit angle and a free one."""
            for _ in range(40):
                if abs(a_in - a_out) < math.radians(refine):
                    break
                mid = (a_in + a_out) / 2.0
                if hit_at(mid):
                    a_in = mid
                else:
                    a_out = mid
            return a_in
        lost_r = []
        for a0, a1 in lost:
            i0, i1 = qs.index(a0), qs.index(a1)
            e0 = edge(a0, qs[i0 - 1]) if i0 > 0 else a0
            e1 = edge(a1, qs[i1 + 1]) if i1 < len(qs) - 1 else a1
            wit = dict(res)[a0] or dict(res)[a1]
            lost_r.append({'from_deg': math.degrees(e0), 'to_deg': math.degrees(e1),
                           'witness_deg': math.degrees(a0), 'touching': sorted(set(wit))})
        lost_deg = sum(r['to_deg'] - r['from_deg'] for r in lost_r)
        out['joints'][j['label']] = {
            'range_deg': (math.degrees(lo), math.degrees(hi)), 'lost': lost_r,
            'lost_deg': lost_deg,
            'free_deg': math.degrees(hi - lo) - lost_deg,
            'free': [(math.degrees(a), math.degrees(b)) for a, b in free]}
    def grid(j, st):
        m = max(1, int(math.ceil(math.degrees(j['upper'] - j['lower']) / st)))
        return [j['lower'] + (j['upper'] - j['lower']) * i / m for i in range(m + 1)]

    def alone_lost(lab, a):
        v = out['joints'].get(lab)
        return v is not None and any(r['from_deg'] - 1e-9 <= math.degrees(a) <= r['to_deg'] + 1e-9
                                     for r in v['lost'])

    def joint_grid(js, st):
        """Every grid pose of the joints `js` (indexes) together, except those where one of
        them is already in its own single-joint lost interval (counted as `already_lost`):
        the contact count, the box of the touching poses and the first witness."""
        labs = [J[i]['label'] for i in js]
        pr = _pairs_across(n, list(js))
        hit, total, box, wit, already = 0, 0, None, None, 0
        poses_ = [[]]
        for i in js:
            poses_ = [p + [a] for p in poses_ for a in grid(J[i], st)]
        for p in poses_:
            if any(alone_lost(lab, a) for lab, a in zip(labs, p)):
                already += 1
                continue
            total += 1
            h = contacts(Bs, motions(plan, dict(zip(labs, p))), pr, home)
            if h:
                hit += 1
                dg = [math.degrees(a) for a in p]
                box = [[min(box[i][0], dg[i]), max(box[i][1], dg[i])] for i in range(len(dg))] \
                    if box else [[v, v] for v in dg]
                if wit is None:
                    wit = {'pose_deg': dict(zip(labs, dg)), 'touching': sorted(set(h))}
        return {'joints': tuple(labs), 'poses': total, 'contact_poses': hit, 'box_deg': box,
                'witness': wit, 'already_lost': already}
    if pairs and not out['truncated']:
        for k in range(len(J) - 1):
            if J[k]['lower'] is None or J[k + 1]['lower'] is None:
                continue
            if _s.out_of_budget():
                out['truncated'] = 'the planning budget ended in the neighbour pairs'
                break
            out['pairs'].append(joint_grid((k, k + 1), pair_step))
        if triple_step and not out['truncated']:
            for k in range(len(J) - 2):
                if any(J[i]['lower'] is None for i in (k, k + 1, k + 2)):
                    continue
                if _s.out_of_budget():
                    out['truncated'] = 'the planning budget ended in the triples'
                    break
                out['triples'].append(joint_grid((k, k + 1, k + 2), triple_step))
    for q in poses:
        h = contacts(Bs, motions(plan, dict((lab, math.radians(v)) for lab, v in q.items())),
                     [(i, k) for i in range(n) for k in range(i + 1, n)], home)
        out['poses'].append({'pose_deg': dict(q), 'touching': sorted(set(h))})
    # EXO-608 (Codex: a four-joint fold no subset grid sees): whole-arm configurations at
    # random inside the stops, every joint moving at once
    if random_poses and not out['truncated'] and not _s.out_of_budget():
        cv, st = coverage(plan, n=random_poses, seed=COV_SEED + 1, Bs=Bs)
        out['random'] = {'samples': random_poses, 'free_share': cv,
                         'touching': st.get('touching'), 'incomplete': st.get('incomplete')}
    return out


def lost_total(gate):
    """Degrees of single-joint range lost, summed over the joints."""
    return sum(v['lost_deg'] for v in gate['joints'].values())


def describe(gate):
    """Report lines."""
    out = ['RANGE GATE (EXO-526): only a stop may touch. %s.' % gate['resolution']]
    ref = dict((k, v) for k, v in (gate.get('reference_deg') or {}).items() if abs(v) > 1e-9)
    if ref:
        out.append('  reference pose (joints whose range excludes 0): %s'
                   % ', '.join('%s %.1f' % kv for kv in sorted(ref.items())))
    if gate['home']:
        out.append('  CONTACT AT THE REFERENCE POSE (static interference): %s'
                   % ', '.join('%s x %s' % p for p in gate['home']))
    for lab, v in gate['joints'].items():
        if not v['lost']:
            out.append('  %-4s FREE through its whole URDF range %.1f .. %.1f deg'
                       % (lab, v['range_deg'][0], v['range_deg'][1]))
            continue
        out.append('  %-4s LOSES %.1f of %.1f deg: %s' % (
            lab, v['lost_deg'], v['range_deg'][1] - v['range_deg'][0], '; '.join(
                '%.1f .. %.1f deg (e.g. at %.1f: %s)' % (r['from_deg'], r['to_deg'],
                                                       r['witness_deg'],
                                                       ', '.join('%s x %s' % p
                                                                 for p in r['touching'][:3]))
                for r in v['lost'])))
    for p in gate['pairs'] + gate.get('triples', []):
        if p['contact_poses']:
            out.append('  %s jointly: %d of %d grid poses touch (beyond the single-joint '
                       'losses), within %s; e.g. %s: %s'
                       % (' + '.join(p['joints']), p['contact_poses'], p['poses'],
                          ' x '.join('%.0f..%.0f' % tuple(b) for b in p['box_deg']),
                          ', '.join('%s %.0f' % kv for kv in p['witness']['pose_deg'].items()),
                          ', '.join('%s x %s' % t for t in p['witness']['touching'][:3])))
        else:
            out.append('  %s jointly: none of %d grid poses touch (beyond the single-joint '
                       'losses)' % (' + '.join(p['joints']), p['poses']))
    rd = gate.get('random')
    if rd:
        out.append('  %d whole-arm configurations at random inside the stops: %.3f free; most '
                   'often touching %s' % (rd['samples'], rd['free_share'], ', '.join(
                       '%s x %s (%d)' % (a[0], a[1], c) for a, c in (rd['touching'] or [])[:3])))
    if gate.get('truncated'):
        out.append('  TRUNCATED: %s' % gate['truncated'])
    for p in gate.get('poses', []):
        out.append('  at %s: %s' % (', '.join('%s %.1f' % kv for kv in p['pose_deg'].items()),
                                    'free' if not p['touching'] else 'TOUCHES ' + ', '.join(
                                        '%s x %s' % t for t in p['touching'][:4])))
    return out


# ---------------- repair: a slide that frees range ----------------
REPAIR_SLIDES = (-30.0, -20.0, -10.0, 10.0, 20.0, 30.0)
REPAIR_ROUNDS = 3


def range_repair(make, slides, rep=None, step=5.0, slide_max=None):
    """Try to FREE lost joint range by sliding one module along its own axis (the kinematics
    are untouched: the axis line stays the URDF's), the degree of freedom the planner already
    has. `make(slides)` returns the plan at those slides. Each round: gate the plan (single
    joints, `step` deg); for every module named in a lost interval's contacts (a module's own
    proxies, or the two ends of a link's), try REPAIR_SLIDES; keep the trial that loses the
    least range with no link refused that routed before, no module pair closer than it was or under
    MIN_CLEARANCE + SLIDE_MARGIN, and nothing touching at home; repeat while it improves.
    Deterministic. Returns (slides, rounds, degrees still lost)."""
    import sweepgen as s
    rep = rep or (lambda line: None)
    rounds = []
    cur_sl = dict(slides)
    cur = make(cur_sl)
    cur_g = range_gate(cur, step=step, pairs=False)
    for _r in range(REPAIR_ROUNDS):
        lost0 = lost_total(cur_g)
        if lost0 <= 0.0:
            break
        named = []
        for v in cur_g['joints'].values():
            for r in v['lost']:
                for a, b in r['touching']:
                    for nm in (a, b):
                        lab = nm.split('.', 1)[0]
                        if lab in cur['order'] and lab not in named:
                            named.append(lab)
                        for L in cur['links']:
                            if nm.startswith(L['name'] + '.'):
                                for lb in (L['a'], L['b']):
                                    if lb not in named:
                                        named.append(lb)
        best = None
        gaps0 = dict(((p[0], p[1]), p[2]) for p in s.module_pairs(cur['frames'], cur['order']))
        for lab in named:
            for ds in REPAIR_SLIDES:
                sl = dict(cur_sl)
                sl[lab] = sl.get(lab, 0.0) + ds
                if slide_max and lab in slide_max and sl[lab] > slide_max[lab] + 1e-9:
                    continue
                trial = make(sl)
                if (sum(L['route'] is None for L in trial['links'])
                        > sum(L['route'] is None for L in cur['links'])):
                    continue
                gaps = dict(((p[0], p[1]), p[2])
                            for p in s.module_pairs(trial['frames'], trial['order']))
                if any(gaps[k] < min(gaps0[k], g.MIN_CLEARANCE + s.SLIDE_MARGIN) - 1e-9
                       for k in gaps):
                    continue
                tg = range_gate(trial, step=step, pairs=False)
                if tg['home']:
                    continue
                score = (lost_total(tg), abs(ds), cur['order'].index(lab), ds)
                if best is None or score < best[0]:
                    best = (score, lab, ds, trial, tg, sl)
        if best is None or best[0][0] >= lost0 - 1e-9:
            break
        rounds.append({'module': best[1], 'slide': best[2], 'lost_before': lost0,
                       'lost_after': best[0][0]})
        rep('Range repair (EXO-526): slide %s %+.1f mm frees %.1f deg of joint range (%.1f -> '
            '%.1f lost)' % (best[1], best[2], lost0 - best[0][0], lost0, best[0][0]))
        cur, cur_g, cur_sl = best[3], best[4], best[5]
    return cur_sl, rounds, lost_total(cur_g)


# ---------------- EXO-578: pose coverage, the quantity plans are ranked and improved by ----------------
COV_SAMPLES = 600          # joint configurations for a plan's reported coverage
COV_SCREEN = 200           # the same stream's first configurations, to screen alternatives
COV_SEED = 578
COV_SLIDES = (-120.0, -90.0, -60.0, -30.0, 30.0, 60.0, 90.0, 120.0)   # mm, one module (or
                           # its parallel run) at a time; EXO-672: up to 120 so a module can
                           # cross to the other side of its neighbours (SO-101's A2 from +42 to
                           # -60 mm: the planner's device coverage 0.855 -> 0.910, the middle
                           # slides refuse link_A12)
COV_MODULES = 3            # the modules most often named in contacts are tried
COV_ROUNDS = 3
COV_GAIN_MIN = 0.01        # a move must raise the screened coverage by this much (EXO-672,
                           # Fable: one target in 200 was sampling noise; two now)


def _device_range(j, plan=None):
    """The range the device's stops allow a joint (radians): the window its stop was sized for
    (`stops[label]['window']`, EXO-608), else the URDF's capped like `limited_joint`; None
    for a joint without limits."""
    if j.get('lower') is None:
        return None
    st = ((plan or {}).get('stops') or {}).get(j['label']) or {}
    if st.get('window'):
        return tuple(st['window'])
    jj, _capped, _why = g.capped_joint({'lower': j['lower'], 'upper': j['upper'],
                                        'name': j.get('name', '?')})
    return jj['lower'], jj['upper']


def _wrap_into(a, window):
    """`a` moved by whole turns into [lo, hi], or None when no turn of it lies there."""
    lo, hi = window
    k = math.ceil((lo - a) / (2.0 * math.pi) - 1e-12)
    b = a + 2.0 * math.pi * k
    return b if b <= hi + 1e-12 else None


# ---------------- EXO-916 5: coverage reachable from home ----------------
# Rule 4 counts a pose only when the device gets there from home without passing through a
# collision (the checker: each joint's travel from home R_j, turned alone both ways until two
# bodies first meet, bounds its witness box; then a certified straight move from home). The
# planner ranked end poses only (Codex EXO-913: UR10e's shoulder lift was cut at +8.4 deg by
# link_A12's pad on link_A23's ribbon, 0.742 against 0.984 stops alone). Now `coverage` takes
# a joint's angles only inside its travel from home (`home_travel`: the checker's R_j, where the
# two bodies the joint joins first meet; a far body met on the way is the roadmap's to go
# round, as the checker's does), and, with REACH_PATH_SAMPLES over 0, a free end pose only when
# the straight move to it from home is free at that many points (off: the checker joins a
# pose to home through a roadmap, and the straight move alone read YAM's final plan at 0.405
# against the checker's 0.961).
REACH_STEP_DEG = 4.0       # the travel from home walked in these steps,
REACH_REFINE_DEG = 0.25    # its first contact bisected to this
REACH_PATH_SAMPLES = 0     # points on the straight move from home a covered pose must pass
REACH_FROM_HOME = True     # False: gen-v4's end poses only


def home_travel(plan, Bs=None, cuts=None):
    """{label: (lo, hi) rad}: each joint turned ALONE from the reference pose both ways, inside
    its stops (a joint without limits half a turn each way), cut where the two bodies it joins
    first touch: the stretch of its window rule 4's witness box uses (the checker's R_j: bodies
    j and j + 1 only). A joint whose two bodies already touch at home keeps only its reference
    angle. `cuts`, a dict, gets {(label, +1 or -1): the contact pairs that cut that end}."""
    Bs = Bs or bodies(plan)
    nb = len(Bs)
    ref = reference_pose(plan)
    out = {}
    step = math.radians(REACH_STEP_DEG)
    for k, j in enumerate(plan['joints']):
        lab = j['label']
        w = _device_range(j, plan) or (ref[lab] - math.pi, ref[lab] + math.pi)
        pairs = [(k, k + 1)] if k + 1 < nb else []
        h = ref[lab]

        def hit(a):
            return bool(contacts(Bs, motions(plan, {lab: a}), pairs))
        if hit(h):
            out[lab] = (h, h)
            if cuts is not None:
                cuts[(lab, 1)] = cuts[(lab, -1)] = sorted(set(contacts(
                    Bs, motions(plan, {lab: h}), pairs)))
            continue
        ends = []
        for sgn, lim in ((1.0, w[1]), (-1.0, w[0])):
            free, a = h, h
            blocked = None
            while True:
                a2 = a + sgn * step
                if (a2 - lim) * sgn >= 0.0:
                    a2 = lim
                if hit(a2):
                    blocked = a2
                    break
                free = a2
                if a2 == lim:
                    break
                a = a2
            if blocked is not None:
                if cuts is not None:
                    cuts[(lab, int(sgn))] = sorted(set(contacts(Bs, motions(plan, {lab: blocked}),
                                                                pairs)))
                lo_, hi_ = (free, blocked) if sgn > 0 else (blocked, free)
                while abs(hi_ - lo_) > math.radians(REACH_REFINE_DEG):
                    m = (lo_ + hi_) / 2.0
                    if hit(m) == (sgn > 0):
                        hi_ = m
                    else:
                        lo_ = m
                free = lo_ if sgn > 0 else hi_
            ends.append(free)
        out[lab] = (min(ends[1], h), max(ends[0], h))
    return out


def _path_block(plan, Bs, pairs, labs, q_from, q_to):
    """The device contacts at the first of REACH_PATH_SAMPLES inner points of the straight
    joint move from q_from to q_to that has any ([] when every point is free)."""
    for i in range(1, REACH_PATH_SAMPLES + 1):
        f = i / float(REACH_PATH_SAMPLES + 1)
        q = dict((lb, a + f * (b - a)) for lb, a, b in zip(labs, q_from, q_to))
        dev, _tool = split_contacts(contacts(Bs, motions(plan, q), pairs))
        if dev:
            return dev
    return []


def plan_complete(plan):
    """Every link and the end link planned?"""
    E = plan.get('end_link')
    return (all(L['route'] is not None for L in plan['links'])
            and not (E is not None and E.get('refused')))


# ---------------- EXO-672: other inverse kinematics branches ----------------
# The robot's flange pose is what rule 4 counts, not its joint angles: a configuration whose
# joints do not all fit the device's stops (a 720 deg UR joint, a 360 deg Interbotix roll in
# the 330 deg module) or whose device shape collides may be reached by ANOTHER configuration
# with the same flange pose. The planner looks for those the way the scorer does, by damped
# least squares from seeds near the target, and keeps every distinct solution it finds
# (modulo whole turns) in a catalogue that depends on the URDF kinematics only, so it is
# computed once per arm and reused for every plan, stop window and wedge placement.
IK_POOL = 3000            # configurations over the joint box whose flange poses seed the search
IK_SEEDS = 16             # the nearest of them by flange pose (8 found 0.937 of UR5e, 16 0.973)
IK_ITERS = 40             # damped least squares steps per seed at most
IK_DAMP = 5.0             # mm: the damping of the least squares step
IK_ROT_MM = 100.0         # mm per radian: orientation error weighed against position
IK_TOL_MM = 0.5           # a solution holds the target flange within this (the scorer: 1.0)
IK_TOL_DEG = 0.25         # ... and this (the scorer: 0.5)
IK_SAME_DEG = 0.5         # two solutions this close at every joint (modulo turns) are one
IK_SEED = 672
COV_CF_TRIES = 6          # in-window solutions checked for device contacts per configuration
_IK_CACHE = {}            # kinematics key -> {'pool': [...], 'sols': {sample: [q, ...]}}


# ---------------- EXO-916 6: the kinematics on pinocchio ----------------
# The planner's chain (each joint's axis and origin at q = 0, mm, the plan's frame) as a
# pinocchio model: a revolute joint about its axis at its origin, frames aligned with the
# world at q = 0, so pinocchio's composition is the planner's product of exponentials. Used by
# `_fk` (and so by the inverse kinematics) when pinocchio imports (KIN_LIBRARY); without it,
# in Fusion, the own product of exponentials below. tools/test_gen_v2.py holds the two equal
# and holds both to pinocchio's model of the URDF itself.
KIN_LIBRARY = 'pinocchio'      # 'own': the product of exponentials below, always
_PIN_CHAINS = {}


def _pin_chain(J, pf):
    """(model, data, flange frame id, pinocchio, numpy) for the chain J with flange point pf,
    cached; None when pinocchio is not importable."""
    key = (tuple((tuple(j['origin']), tuple(j['axis'])) for j in J), tuple(pf))
    if key in _PIN_CHAINS:
        return _PIN_CHAINS[key]
    try:
        import numpy as np
        import pinocchio as pin
    except ImportError:
        _PIN_CHAINS[key] = None
        return None
    model = pin.Model()
    parent, prev = 0, np.zeros(3)
    for j in J:
        o = np.array(j['origin'], dtype=float)
        jid = model.addJoint(parent, pin.JointModelRevoluteUnaligned(
            np.array(j['axis'], dtype=float)), pin.SE3(np.eye(3), o - prev), str(j['label']))
        parent, prev = jid, o
    fid = model.addFrame(pin.Frame('flange', parent, pin.SE3(
        np.eye(3), np.array(pf, dtype=float) - prev), pin.FrameType.OP_FRAME))
    if len(_PIN_CHAINS) > 16:
        _PIN_CHAINS.clear()
    _PIN_CHAINS[key] = (model, model.createData(), fid, pin, np)
    return _PIN_CHAINS[key]


def _fk(J, qv, pf):
    """The last body's rotation, the flange point `pf` (mm, drawn pose) carried by it, and
    every joint's current axis and axis point, at joint angles `qv` (a list along J): the same
    product of exponentials as `motions` (EXO-916 6: pinocchio's forward kinematics where it
    imports, `_fk_own` otherwise)."""
    ch = _pin_chain(J, pf) if KIN_LIBRARY == 'pinocchio' else None
    if ch is None:
        return _fk_own(J, qv, pf)
    model, data, fid, pin, np = ch
    pin.forwardKinematics(model, data, np.asarray(qv, dtype=float))
    pin.updateFramePlacement(model, data, fid)
    ws, os_ = [], []
    for k, j in enumerate(J):
        M = data.oMi[k + 1]
        ws.append(tuple((M.rotation @ np.asarray(j['axis'], dtype=float)).tolist()))
        os_.append(tuple(M.translation.tolist()))
    Mf = data.oMf[fid]
    return Mf.rotation.tolist(), tuple(Mf.translation.tolist()), ws, os_


def _fk_own(J, qv, pf):
    """`_fk` in plain Python (the planner's own product of exponentials)."""
    R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    t = (0.0, 0.0, 0.0)
    ws, os_ = [], []
    for j, a in zip(J, qv):
        o, ax = j['origin'], j['axis']
        ws.append(_mv(R, ax))
        os_.append(_add(_mv(R, o), t))
        Rj = _rot(ax, a)
        t = _add(_mv(R, _sub(o, _mv(Rj, o))), t)
        R = _mm(R, Rj)
    return R, _add(_mv(R, pf), t), ws, os_


def _rot_err(Rt, R):
    """The rotation vector taking R to Rt (world frame): log(Rt R^T)."""
    M = [[sum(Rt[i][k] * R[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    c = max(-1.0, min(1.0, (M[0][0] + M[1][1] + M[2][2] - 1.0) / 2.0))
    ang = math.acos(c)
    v = (M[2][1] - M[1][2], M[0][2] - M[2][0], M[1][0] - M[0][1])
    s = math.sin(ang)
    if s > 1e-6:
        k = ang / (2.0 * s)
        return (v[0] * k, v[1] * k, v[2] * k), ang
    if ang < 1e-3:
        return (v[0] * 0.5, v[1] * 0.5, v[2] * 0.5), ang
    # near a half turn: the axis from the diagonal
    ax = [math.sqrt(max(0.0, (M[i][i] + 1.0) / 2.0)) for i in range(3)]
    i0 = max(range(3), key=lambda i: ax[i])
    for i in range(3):
        if i != i0 and (M[i0][i] + M[i][i0]) < 0.0:
            ax[i] = -ax[i]
    return (ax[0] * ang, ax[1] * ang, ax[2] * ang), ang


def _solve6(A, b):
    """A x = b for a small symmetric positive definite A (Gaussian elimination)."""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        M[c], M[p] = M[p], M[c]
        piv = M[c][c]
        if abs(piv) < 1e-15:
            return None
        for r in range(c + 1, n):
            f = M[r][c] / piv
            if f:
                Mr, Mc = M[r], M[c]
                for k in range(c, n + 1):
                    Mr[k] -= f * Mc[k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
    return x


def ik_solve(J, pf, Rt, pt, q0, clamp=None):
    """Damped least squares from `q0` to the flange pose (Rt, pt); `clamp` [(lo, hi) or None]
    projects every step into those ranges. The solution (a list) or None."""
    import sweepgen as _s
    q = list(q0)
    n = len(q)
    W = IK_ROT_MM
    tol_r = math.radians(IK_TOL_DEG)
    for _it in range(IK_ITERS):
        _s.add_work(_s.WORK_IK_STEP, 'ik_step')
        R, p, ws, os_ = _fk(J, q, pf)
        ep = _sub(pt, p)
        er, ang = _rot_err(Rt, R)
        if _norm(ep) < IK_TOL_MM and ang < tol_r:
            return q
        e = [ep[0], ep[1], ep[2], W * er[0], W * er[1], W * er[2]]
        cols = []
        for w, o in zip(ws, os_):
            v = _cross(w, _sub(p, o))
            cols.append((v[0], v[1], v[2], W * w[0], W * w[1], W * w[2]))
        A = [[sum(c[r] * c[k] for c in cols) + (IK_DAMP * IK_DAMP if r == k else 0.0)
              for k in range(6)] for r in range(6)]
        y = _solve6(A, e)
        if y is None:
            return None
        dq = [sum(c[r] * y[r] for r in range(6)) for c in cols]
        big = max(abs(v) for v in dq)
        if big > 0.5:
            dq = [v * 0.5 / big for v in dq]
        q = [q[i] + dq[i] for i in range(n)]
        if clamp is not None:
            q = [v if c is None else min(max(v, c[0]), c[1]) for v, c in zip(q, clamp)]
    R, p, _w, _o = _fk(J, q, pf)
    if _norm(_sub(pt, p)) < IK_TOL_MM and _rot_err(Rt, R)[1] < tol_r:
        return q
    return None


def _wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _same_q(a, b):
    lim = math.radians(IK_SAME_DEG)
    return all(abs(_wrap_pi(x - y)) < lim for x, y in zip(a, b))


def flange_point(plan):
    """The point whose pose rule 4 compares (mm, drawn pose, the plan's frame): the end
    mount's origin when there is an end link, else the last joint's origin."""
    E = plan.get('end_link')
    if E is not None and E.get('end_mount'):
        sh = plan['shift']
        return tuple(E['end_mount']['t'][i] - sh[i] * 1000.0 for i in range(3))
    return tuple(plan['joints'][-1]['origin'])


def _ik_book(plan):
    """The per-arm catalogue (see IK_POOL): the seed pool and the solutions found so far."""
    import random
    J = plan['joints']
    pf = flange_point(plan)
    key = (tuple((tuple(round(v, 6) for v in j['origin']), tuple(round(v, 9) for v in j['axis']),
                  j.get('lower'), j.get('upper')) for j in J),
           tuple(round(v, 6) for v in pf))
    book = _IK_CACHE.get(key)
    if book is None:
        if len(_IK_CACHE) > 8:
            _IK_CACHE.clear()
        import sweepgen as _s
        rnd = random.Random(IK_SEED)
        pool = []
        for _ in range(IK_POOL):
            qv = []
            for j in J:
                lo, hi = j.get('lower'), j.get('upper')
                if lo is None:
                    qv.append(rnd.uniform(-math.pi, math.pi))
                else:
                    qv.append(rnd.uniform(lo, min(hi, lo + 2.0 * math.pi)))
            _s.add_work(_s.WORK_IK_STEP, 'ik_step')
            R, p, _w, _o = _fk(J, qv, pf)
            pool.append((qv, p, R))
        book = {'pool': pool, 'sols': {}, 'pf': pf}
        _IK_CACHE[key] = book
    return book


def ik_alternatives(plan, idx, q):
    """Every distinct configuration with the flange pose of robot configuration `q` (a list
    along plan['joints']) that the search finds, `q` itself first; cached under `idx` (the
    sample's (stream seed, index))."""
    book = _ik_book(plan)
    if idx in book['sols']:
        return book['sols'][idx]
    import heapq
    import sweepgen as _s
    J, pf = plan['joints'], book['pf']
    Rt, pt, _w, _o = _fk(J, q, pf)
    W = IK_ROT_MM

    def dist(e):
        _qv, p, R = e
        d = _sub(p, pt)
        tr = sum(R[i][k] * Rt[i][k] for i in range(3) for k in range(3))
        return math.sqrt(_dot(d, d)) + W * math.sqrt(max(0.0, 3.0 - tr))
    _s.add_work(_s.WORK_IK_SCAN, 'ik_scan')
    seeds = [e[0] for e in heapq.nsmallest(IK_SEEDS, book['pool'], key=dist)]
    sols = [list(q)]
    for s0 in seeds:
        qs = ik_solve(J, pf, Rt, pt, s0)
        if qs is not None and not any(_same_q(qs, o) for o in sols):
            sols.append([_wrap_pi(v) for v in qs])
    book['sols'][idx] = sols
    return sols


def _in_windows(qv, J, windows):
    """`qv` with every joint moved by whole turns into its window, or None."""
    out = []
    for a, j in zip(qv, J):
        w = windows[j['label']]
        b = a if w is None else _wrap_into(a, w)
        if b is None:
            return None
        out.append(b)
    return out


_TARGETS = {}


def coverage_targets(plan, n=COV_SAMPLES, seed=COV_SEED):
    """The robot configurations `coverage` draws (lists along plan['joints']): uniform inside
    the URDF limits, a joint without limits over a full turn. EXO-672: where the robot's own
    meshes are available (`robotself`), a configuration in which the ROBOT hits itself is not
    a target (rule 4 counts only poses the robot can take) and is drawn again, as the scorer
    does. The first COV_SCREEN of the stream are the screening set."""
    import random
    import robotself
    rm = robotself.model_for(plan) if plan.get('urdf') and plan.get('names') else None
    key = (plan.get('urdf'), tuple(round(v, 9) for v in plan.get('shift') or ()),
           tuple((j.get('lower'), j.get('upper')) for j in plan['joints']), n, seed,
           rm is not None)
    if key in _TARGETS:
        return _TARGETS[key]
    rnd = random.Random(seed)
    out, drawn = [], 0
    while len(out) < n and drawn < 20 * n:
        qv = []
        for j in plan['joints']:
            if j.get('lower') is None:
                qv.append(rnd.uniform(-math.pi, math.pi))
            else:
                qv.append(rnd.uniform(j['lower'], j['upper']))
        drawn += 1
        if rm is not None and rm.collides(qv):
            continue
        out.append(qv)
    _TARGETS[key] = out
    _TARGETS[('drawn',) + key] = drawn
    return out


def robot_self_share(plan, n=COV_SAMPLES, seed=COV_SEED):
    """The share of drawn configurations the robot itself could not take (None: no model)."""
    out = coverage_targets(plan, n, seed)
    for k, v in _TARGETS.items():
        if v is out:
            if not k[-1]:
                return None
            return 1.0 - len(out) / float(_TARGETS[('drawn',) + k])
    return None


def kinematic_coverage(plan, windows, n=COV_SAMPLES, seed=COV_SEED, branches=True):
    """EXO-672: the share of the robot's flange poses (coverage's configurations) the device's
    STOPS alone allow, no collisions: the stop-only bound of rule 4 for these windows
    {label: (lo, hi) rad or None}, with other inverse kinematics branches when `branches`."""
    J = plan['joints']
    got = 0
    for i, qv in enumerate(coverage_targets(plan, n, seed)):
        if _in_windows(qv, J, windows) is not None:
            got += 1
        elif branches and any(_in_windows(s, J, windows) is not None
                              for s in ik_alternatives(plan, tuple(round(v, 9) for v in qv),
                                                       qv)[1:]):
            got += 1
    return got / float(n)


def coverage(plan, n=COV_SAMPLES, seed=COV_SEED, Bs=None, branches=True):
    """EXO-608: the share of ROBOT configurations, drawn uniformly inside the URDF limits (a
    joint without limits over a full turn), whose flange pose the device takes with NOTHING
    touching except the stops, all body pairs included (static interference counts at every
    pose). The device takes a pose when every joint, moved by whole turns (the same forward
    kinematics), lies inside its stops (`_device_range`: the URDF range or the module's
    capped window). EXO-672: when that configuration is outside the stops or its device shape
    collides, the other inverse kinematics branches the search finds (`ik_alternatives`) are
    tried, up to COV_CF_TRIES of them inside the stops (still a lower bound: the search can
    miss a branch). Two shares: `share` (returned) with the tool box on the mount, and
    stats['share_device'] with the device's own contacts only (what rule 4 counts). An
    INCOMPLETE plan (a refused link or end link) covers nothing: 0. A configuration-space
    estimate of rule 4 (EXO-528) on this module's proxies. Returns (share, stats)."""
    stats = {'samples': n, 'free': 0, 'seed': seed, 'touching': [], 'modules': [],
             'outside_stops': 0, 'free_device': 0, 'share_device': 0.0, 'branch': 0}
    if not plan_complete(plan):
        stats['incomplete'] = 'a refused link or end link: the plan builds no arm'
        return 0.0, stats
    Bs = Bs or bodies(plan)
    nb = len(Bs)
    pairs = [(i, k) for i in range(nb) for k in range(i + 1, nb)]
    J = plan['joints']
    labs = [j['label'] for j in J]
    windows = dict((j['label'], _device_range(j, plan)) for j in J)
    ref = reference_pose(plan)
    q_home = [ref[lb] for lb in labs]
    stop_windows = dict(windows)
    cuts = {}
    if REACH_FROM_HOME:
        # EXO-916 5: a joint's angles only inside its travel from home
        travel = home_travel(plan, Bs, cuts)
        stats['home_travel_deg'] = dict((lb, [math.degrees(v[0]), math.degrees(v[1])])
                                        for lb, v in travel.items())
        windows = dict((lb, travel[lb]) for lb in labs)
    free, free_dev, touch, mods, outside, branch = 0, 0, {}, {}, 0, 0
    path_cut = 0
    link_ends = dict((L['name'], (L['a'], L['b'])) for L in plan['links'])
    E = plan.get('end_link')
    if E is not None:
        link_ends[E['name']] = (E['a'], E['a'])
    for i, qv in enumerate(coverage_targets(plan, n, seed)):
        cands = []
        same = _in_windows(qv, J, windows)
        if same is not None:
            cands.append(same)
        first = None
        got_dev = got_all = False
        tried = 0
        alts = None
        k = 0
        while not got_all:
            if k >= len(cands):
                if alts is not None or not branches or tried >= COV_CF_TRIES:
                    break
                alts = []
                for s_ in ik_alternatives(plan, tuple(round(v, 9) for v in qv), qv)[1:]:
                    w_ = _in_windows(s_, J, windows)
                    if w_ is not None:
                        alts.append(w_)
                cands += alts
                continue
            if tried >= COV_CF_TRIES:
                break
            hits = contacts(Bs, motions(plan, dict(zip(labs, cands[k]))), pairs)
            tried += 1
            dev, tool = split_contacts(hits)
            if not dev and REACH_FROM_HOME and REACH_PATH_SAMPLES > 0:
                # a free end pose the straight move from home cannot reach (EXO-916 5): its
                # first contact on the way is what the repair is told
                pb = _path_block(plan, Bs, pairs, labs, q_home, cands[k])
                if pb:
                    path_cut += 1
                    hits, dev = pb, pb
            if not dev:
                if not got_dev and (same is None or k > 0):
                    branch += 1       # reached by another branch than the robot's own
                got_dev = True
                if not tool:
                    got_all = True
            if first is None:
                first = hits
            k += 1
        if not cands:
            # EXO-916 5: a target inside the stops that only the travel from home excludes is
            # lost to the pair that cuts that travel (what the repair is told to move)
            cut_hits = []
            if REACH_FROM_HOME:
                alts_ = ([qv] + ik_alternatives(plan, tuple(round(v, 9) for v in qv), qv)[1:]
                         if branches else [qv])
                for s_ in alts_:
                    w_ = _in_windows(s_, J, stop_windows)
                    if w_ is None:
                        continue
                    for lb, a in zip(labs, w_):
                        lo_, hi_ = windows[lb]
                        if a > hi_ + 1e-12:
                            cut_hits = cuts.get((lb, 1)) or []
                        elif a < lo_ - 1e-12:
                            cut_hits = cuts.get((lb, -1)) or []
                        if cut_hits:
                            break
                    if cut_hits:
                        break
            if not cut_hits:
                outside += 1
                continue
            first = cut_hits
        free += 1 if got_all else 0
        free_dev += 1 if got_dev else 0
        if got_all or not first:
            continue
        # EXO-916 1 (Codex EXO-913): the pairs in a fixed order, never a set's (three hash seeds
        # gave three module lists on tied counts)
        for a_, b_ in sorted(set(first)):
            touch[(a_, b_)] = touch.get((a_, b_), 0) + 1
            for nm in (a_, b_):
                lab = nm.split('.', 1)[0]
                for m in (link_ends.get(lab) or (lab,)):
                    if m in plan['order']:
                        mods[m] = mods.get(m, 0) + 1
    # ties broken by name and by joint order (EXO-916 1: deterministic whatever the hash seed)
    stats['path_cut'] = path_cut
    stats.update(free=free, outside_stops=outside, free_device=free_dev,
                 share_device=free_dev / float(n), branch=branch,
                 touching=sorted(touch.items(), key=lambda kv: (-kv[1], kv[0]))[:12],
                 modules=sorted(mods.items(), key=lambda kv: (-kv[1],
                                                              plan['order'].index(kv[0]))))
    return free / float(n), stats


COV_VARIANT_LINKS = 3      # EXO-916 5: the links most often named in contacts whose other
                           # shapes (sweepgen route variants) a repair round tries


def repair_links(plan, qd):
    """EXO-916 5: the planned links a repair round may give another shape: those named by a
    device contact at the reference pose, then the COV_VARIANT_LINKS most often named in the
    coverage contacts, each with more than one feasible shape."""
    names = []
    counts = {}
    for a_, b_ in qd['home']:
        for nm in (a_, b_):
            counts[nm.split('.', 1)[0]] = counts.get(nm.split('.', 1)[0], 10 ** 6)
    for (a_, b_), c in qd['stats'].get('touching', []):
        for nm in (a_, b_):
            counts[nm.split('.', 1)[0]] = counts.get(nm.split('.', 1)[0], 0) + c
    by_name = dict((L['name'], L) for L in plan['links'])
    for nm, _c in sorted(counts.items(), key=lambda kv: (-kv[1], kv[0])):
        L = by_name.get(nm)
        if L is not None and L['route'] is not None and L['route'].get('variants', 1) > 1:
            names.append(nm)
    return names[:COV_VARIANT_LINKS]


def coverage_repair(make, plan, rep=None, slide_max=None, make_variant=None):
    """EXO-578 (item 4c; Fable EXO-582, Codex EXO-575): improve a plan's module slides by POSE
    COVERAGE, once, on the chosen sign combination. EXO-672: by `quality` (contacts at the
    reference pose, device coverage, tool box at rest, coverage with the tool, `better`).
    Each round tries COV_SLIDES on the modules `repair_modules` names and on their parallel
    runs (`repair_moves`), and takes the best move if it is `better`, with no link or end
    link refused that planned before and no module pair closer than before or than
    MIN_CLEARANCE + SLIDE_MARGIN; rounds repeat while one helps. Same configurations for every candidate (common random numbers).
    Deterministic. Stops at `sweepgen`'s deadline. `make(slides)` sizes the plan.
    Returns (plan, record)."""
    import sweepgen as s
    rep = rep or (lambda line: None)
    slide_max = slide_max or {}
    cur = plan
    q0 = quality(cur)
    rec = {'coverage_screen_before': q0['cov_tool'],
           'quality_before': quality_record(q0), 'rounds': [], 'rows': [], 'stopped': None}

    def refused(p):
        return (sum(L['route'] is None for L in p['links']),
                int(bool(p.get('end_link') and p['end_link'].get('refused'))))

    def take(best):
        """Accept the round's best move if it helps: (plan, quality) or None. EXO-916 1: a move
        that plans a part refused before helps whatever the rest (a refused link covers
        nothing)."""
        if best is None or not (refused(best[3]) < refused(cur) or better(best[0], q0)):
            return None
        qb = best[0]
        rec['rounds'].append({'module': best[1], 'slide': best[2],
                              'coverage_screen_before': q0['cov_tool'],
                              'coverage_screen_after': qb['cov_tool'],
                              'quality_after': quality_record(qb)})
        rec['rows'].append({'pair': (best[1], best[1]), 'gap0': None, 'why': '',
                            'candidates': [], 'taken': {'module': best[1], 'slide': best[2]},
                            'trigger': ('EXO-672: sliding %s %+.1f mm more along its own '
                                        'axis: contacts at the reference pose %d -> %d, device '
                                        'coverage on %d screening configurations %.3f -> %.3f, '
                                        'tool box free at rest %s -> %s, coverage with the tool '
                                        '%.3f -> %.3f'
                                        % (best[1], best[2], len(q0['home']), len(qb['home']),
                                           COV_SCREEN, q0['cov_device'], qb['cov_device'],
                                           not q0['tool'], not qb['tool'], q0['cov_tool'],
                                           qb['cov_tool']))})
        rep(rec['rows'][-1]['trigger'])
        return best[3], qb
    best = None
    try:
        for _r in range(COV_ROUNDS):
            named = repair_modules(cur, q0)
            if not named or perfect(q0):
                break
            gaps0 = dict(((a, b), d) for a, b, d in s.module_pairs(cur['frames'], cur['order']))
            best = None
            for lab, grp in repair_moves(cur, named):
                for ds in COV_SLIDES:
                    s.check_deadline()
                    sl = dict(cur['slides'])
                    for m, sg in grp:
                        sl[m] = sl.get(m, 0.0) + sg * ds
                    if any(m in slide_max and sl[m] > slide_max[m] + 1e-9 for m, _sg in grp):
                        continue
                    trial = make(sl) if make_variant is None else make_variant(cur, None,
                                                                                None, sl)
                    if refused(trial) > refused(cur):
                        continue
                    gaps = dict(((a, b), d)
                                for a, b, d in s.module_pairs(trial['frames'], trial['order']))
                    if any(gaps[k] < min(gaps0[k], g.MIN_CLEARANCE + s.SLIDE_MARGIN) - 1e-9
                           for k in gaps):
                        continue
                    qt = quality(trial)
                    if best is None or (refused(trial), quality_key(qt), abs(ds)) < (
                            refused(best[3]), quality_key(best[0]), abs(best[2])):
                        best = (qt, lab, ds, trial)
            # EXO-916 5: the other shapes of the links the contacts name, at these slides
            if make_variant is not None:
                for nm in repair_links(cur, q0):
                    L = [L_ for L_ in cur['links'] if L_['name'] == nm][0]
                    for vk in range(L['route']['variants']):
                        if vk == L['route'].get('variant', 0):
                            continue
                        s.check_deadline()
                        trial = make_variant(cur, nm, vk)
                        if refused(trial) > refused(cur):
                            continue
                        qt = quality(trial)
                        if best is None or (refused(trial), quality_key(qt), 0.0) < (
                                refused(best[3]), quality_key(best[0]), abs(best[2])):
                            best = (qt, '%s shape %d' % (nm, vk), 0.0, trial)
            got = take(best)
            best = None
            if got is None:
                break
            cur, q0 = got
    except s.BudgetExceeded:
        # EXO-608 (Codex): a move already evaluated when the budget ends is kept
        rec['stopped'] = 'budget'
        got = take(best)
        if got is not None:
            cur, q0 = got
    rec['coverage_screen_after'] = q0['cov_tool']
    rec['quality_after'] = quality_record(q0)
    return cur, rec


def ledger(plan, n=COV_SAMPLES):
    """EXO-672 (Fable, EXO-759): where a plan's rule 4 goes, on the same configurations: the
    stops alone (no body), the modules with their pads and stops (no ribbon, plate or end
    mount), the whole device, the device with the tool box. The first drop names the binding
    cause."""
    windows = dict((j['label'], _device_range(j, plan)) for j in plan['joints'])
    Bs = bodies(plan)
    order = set(plan['order'])
    mods = []
    for b in Bs:
        mb = Body([p for p in b if p.name.split('.', 1)[0] in order])
        mods.append(mb)
    _cm, st_m = coverage(plan, n=n, Bs=mods)
    cv, st = coverage(plan, n=n, Bs=Bs)
    return {'samples': n, 'stops_only': kinematic_coverage(plan, windows, n=n),
            'modules_pads_stops': st_m.get('share_device', 0.0),
            'device': st.get('share_device', 0.0), 'with_tool': cv}


# ---------------- EXO-672: what complete plans are compared by ----------------
def quality(plan, n=COV_SCREEN, Bs=None):
    """EXO-672: the four things a plan is judged by once its parts are planned, in order:
    `home` the device's own contacts at the reference pose (any one makes rule 4 zero), the
    device coverage (`coverage`'s share_device: rule 4's quantity), `tool` what the tool box
    meets at the reference pose, and the coverage with the tool box on (cov_tool)."""
    Bs = Bs or bodies(plan)
    home, tool = rest_contacts(plan, Bs)
    # the mount face's tool side blocked at the URDF zero fails rule 2c outright: counted
    # with the contacts at the reference pose
    home = home + [('%s.probe' % plan['end_link']['name'], p) for p in face_blocked(plan, Bs)]
    cov, st = coverage(plan, n=n, Bs=Bs)
    return {'home': home, 'tool': tool, 'cov_device': st.get('share_device', 0.0),
            'cov_tool': cov, 'stats': st, 'n': n}


def quality_key(qd):
    """Smallest wins (to 0.001 on the shares)."""
    return (len(qd['home']), -round(qd['cov_device'], 3), 1 if qd['tool'] else 0,
            -round(qd['cov_tool'], 3))


def quality_record(qd):
    return {'home': [list(p) for p in qd['home']], 'tool': list(qd['tool']),
            'cov_device': qd['cov_device'], 'cov_tool': qd['cov_tool'], 'samples': qd['n']}


def better(a, b):
    """Is quality `a` a real improvement on `b`? Fewer device contacts at the reference pose;
    else the device coverage up by COV_GAIN_MIN; else, the device coverage not lower, the
    tool box freed at rest or the coverage with the tool up by COV_GAIN_MIN."""
    if len(a['home']) != len(b['home']):
        return len(a['home']) < len(b['home'])
    if a['cov_device'] >= b['cov_device'] + COV_GAIN_MIN - 1e-12:
        return True
    if a['cov_device'] < b['cov_device'] - 1e-12:
        return False
    if b['tool'] and not a['tool']:
        return True
    if a['tool'] and not b['tool']:
        return False
    return a['cov_tool'] >= b['cov_tool'] + COV_GAIN_MIN - 1e-12


def perfect(qd):
    """Nothing left to repair: nothing touching at home, the tool box free at rest, every
    screening configuration covered by the device (EXO-672: the coverage WITH the tool box is
    not asked to be 1.0, Codex EXO-734: it never was and the repair ran on for nothing)."""
    return not qd['home'] and not qd['tool'] and qd['cov_device'] >= 1.0


def _modules_of(plan, name):
    """The module labels a proxy name belongs to: its own label, or a link's two ends."""
    lab = name.split('.', 1)[0]
    if lab in plan['order']:
        return [lab]
    for L in plan['links']:
        if L['name'] == lab:
            return [L['a'], L['b']]
    E = plan.get('end_link')
    if E is not None and E['name'] == lab:
        return [E['a']]
    return []


def repair_moves(plan, named):
    """EXO-672: what a repair round slides: each named module alone, and with it every later
    module of the run of PARALLEL axes it starts (moved together by the same distance along
    their common axis, so the links inside the run keep their shape and only its two ends
    re-route: a folding arm's forearm group stepped sideways past its upper arm). Returns
    [(name, [(label, sign), ...])]; sign turns the common slide into each module's own +Z."""
    order = plan['order']
    z = dict((lab, (plan['frames'][lab][0][0][2], plan['frames'][lab][0][1][2],
                    plan['frames'][lab][0][2][2])) for lab in order)
    out = []
    for lab in named:
        out.append((lab, [(lab, 1.0)]))
        grp = [(lab, 1.0)]
        for nxt in order[order.index(lab) + 1:]:
            c = _dot(z[lab], z[nxt])
            if abs(c) < 1.0 - 1e-6:
                break
            grp.append((nxt, 1.0 if c > 0 else -1.0))
        if len(grp) > 1:
            out.append(('+'.join(m for m, _s in grp), grp))
    return out


def repair_modules(plan, qd):
    """EXO-672: the modules a repair round slides: EXO-916 1 (Codex EXO-913: one refused
    interior link with home clear tried no move at all) first both ends of every refused link
    and the end link's module when it is refused, in joint order; then those named by a device
    contact at the reference pose, then by the tool box at rest, then the COV_MODULES most often
    named in the coverage contacts."""
    out = []
    for L in plan['links']:
        if L.get('route') is None:
            for m in (L['a'], L['b']):
                if m not in out:
                    out.append(m)
    E = plan.get('end_link')
    if E is not None and (E.get('refused') or E.get('flange_refused')) and E['a'] not in out:
        out.append(E['a'])
    for a_, b_ in qd['home']:
        for nm in (a_, b_):
            for m in _modules_of(plan, nm):
                if m not in out:
                    out.append(m)
    for nm in qd['tool']:
        for m in _modules_of(plan, nm):
            if m not in out:
                out.append(m)
    for m, _c in qd['stats'].get('modules', [])[:COV_MODULES]:
        if m not in out:
            out.append(m)
    return out
