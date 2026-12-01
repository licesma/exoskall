"""Convex primitives and the collision test between them (own GJK, millimetres).

A primitive (`Prim`) is one convex solid in its body's frame at the home pose:
  'box'    dims (hx, hy, hz) half extents, centred on its pose;
  'cyl'    dims (r, z0, z1), a cylinder about its local z;
  'prism'  dims (convex CCW polygon [(x, y)], z0, z1), the polygon extruded along local z;
  'sphere' dims (r,);
  'hull'   dims (points,), the convex hull of 3D points (robot mesh pieces).
Every primitive also carries `ero`, the same solid eroded by COLLISION_TOL_MM / 2 (None when it
would vanish): two primitives "overlap" for the checker when their eroded copies meet, so an
overlap shallower than COLLISION_TOL_MM is not counted. `c`, `r` are a bounding sphere (world,
home) used to skip far pairs before GJK. `part` is filled in by checker.common.proxies.Part.

`gjk(A, B)` answers "do two convex shapes overlap?" from their support functions; an undecided
run (80 iterations) counts as touching. `overlap_depth` bisects the uniform erosion at which
two overlapping primitives separate (reported depth, mm).

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b, section "convex proxies and GJK").
"""
import math

from .geometry2d import inradius, poly_area
from .transforms import add, cross, dot, mm, mtv, mul, mv, norm, sub, xf

COLLISION_TOL_MM = 0.1        # overlaps shallower than this are not counted (scorer-3: rules 4
                              # and 5; every collision test of the checker uses the eroded copy)


class Prim(object):
    """A convex primitive: kind 'box' (half extents), 'cyl' (r, z0, z1, about local z),
    'prism' (convex CCW polygon, z0, z1), 'sphere' (r) or 'hull' (points,); pose (R, t) in its
    body's home world frame. `ero` is the same primitive eroded by COLLISION_TOL_MM / 2, used
    for every collision test, so an overlap shallower than the tolerance is not counted.
    Source: score_arm.Prim."""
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
    """(centre, radius) of a bounding sphere in the primitive's own frame.
    Source: score_arm.local_sphere."""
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
    """The dims of the primitive shrunk by e on every side, None when it would vanish
    ('hull': approximate, every point moved e toward the centroid). Source:
    score_arm.erode_dims."""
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
    """Inward offset of a convex CCW polygon by e; None if it collapses.
    Source: score_arm.offset_convex."""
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


def local_support(kind, d, v):
    """The primitive's farthest point along v, in its own frame. Source:
    score_arm.local_support."""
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
    """A primitive moved by the rigid transform T: its world support function.
    Source: score_arm.Placed."""
    __slots__ = ('kind', 'dims', 'R', 't')

    def __init__(self, prim, T):
        self.kind, self.dims = prim.kind, prim.dims
        self.R = mm(T[0], prim.R)
        self.t = xf(T, prim.t)

    def support(self, v):
        return add(mv(self.R, local_support(self.kind, self.dims, mtv(self.R, v))), self.t)


def gjk(A, B, max_iter=80):
    """Boolean GJK: do the convex shapes A and B (with .support and .t) overlap? Undecided
    after max_iter counts as touching. Source: score_arm.gjk."""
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
    """One GJK simplex step: (origin enclosed, new simplex, new direction).
    Source: score_arm._do_simplex."""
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
    """Do primitives pa (moved by Ta) and pb (moved by Tb) overlap? With `eroded` (default)
    their eroded copies are tested, so overlaps under COLLISION_TOL_MM do not count.
    Source: score_arm.prims_overlap."""
    a = pa.ero if eroded else pa
    b = pb.ero if eroded else pb
    if a is None or b is None:
        return False
    return gjk(Placed(a, Ta), Placed(b, Tb))


def share_material(A, B, overlap_mm):
    """Do two groups of primitives (both at their home poses) share material: does some pair,
    each eroded by overlap_mm / 2, still overlap? (Two pieces of one body touching only at a
    face do not.) Source: score_arm._share_material, which used rule 1's CONNECT_OVERLAP_MM =
    0.5 for both its users (rule 1's link connection and rule 2's legacy end mount body); the
    overlap is a parameter here so each rule passes its own constant."""
    I = (((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 0.0))
    e = overlap_mm / 2.0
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


def overlap_depth(pa, Ta, pb, Tb):
    """Twice the uniform erosion at which two overlapping proxies separate, mm (bisection,
    14 steps); 0 when they do not overlap. Source: score_arm.overlap_depth."""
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
