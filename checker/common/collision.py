"""Convex primitives and the collision test between them (coal, millimetres).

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

Whether two primitives meet is coal's (EXO-885: the successor of hpp-fcl, GJK and EPA on the
shapes themselves): `geometry(prim)` is a primitive as a coal shape (coal.Box, coal.Cylinder,
coal.Sphere, or the convex hull of a prism's or a hull's corners) with its pose, `overlap`
asks coal whether two placed primitives meet, `prims_overlap` asks it of their eroded copies.
Against scorer-3's own GJK: every one of 1,351,502 part-pair decisions of the seven gen-v3
plans at 300 or 100 shapes, and the 400 random primitive pairs of the golden test, the same
(EXO-897). The erosion, the bounding spheres and the primitives themselves stay: they are the
checker's tolerance and its proxies of the plan.

`gjk(A, B)` is scorer-3's own GJK on support functions, left only for rule 4's swept volumes
(rule4_coverage.contacts) until EXO-885 S5 moves them to coal's distance.

Ported from scorer-3 (tools/score_arm.py at df7949b, section "convex proxies and GJK");
EXO-885: the tests are coal's; overlap_depth and share_material (no caller) are gone.
"""
import math

import coal
import numpy as np

from .geometry2d import poly_area
from .transforms import add, cross, dot, mm, mtv, mul, mv, norm, sub, xf

COLLISION_TOL_MM = 0.1        # overlaps shallower than this are not counted (scorer-3: rules 4
                              # and 5; every collision test of the checker uses the eroded copy)


class Prim(object):
    """A convex primitive: kind 'box' (half extents), 'cyl' (r, z0, z1, about local z),
    'prism' (convex CCW polygon, z0, z1), 'sphere' (r) or 'hull' (points,); pose (R, t) in its
    body's home world frame. `ero` is the same primitive eroded by COLLISION_TOL_MM / 2, used
    for every collision test, so an overlap shallower than the tolerance is not counted.
    Source: score_arm.Prim."""
    __slots__ = ('kind', 'dims', 'R', 't', 'c', 'r', 'ero', 'part', '_geom')

    def __init__(self, kind, dims, R, t, part=None, erode=True):
        self.kind, self.dims, self.R, self.t, self.part = kind, dims, R, t, part
        self._geom = None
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


def geometry(prim):
    """(coal shape, R, t) of a primitive: the shape in its own frame, and the pose (numpy) that
    places it in its body's home world frame. Built once per primitive."""
    if prim._geom is None:
        k, d = prim.kind, prim.dims
        R, t = np.asarray(prim.R, float), np.asarray(prim.t, float)
        if k == 'box':
            g = coal.Box(2.0 * d[0], 2.0 * d[1], 2.0 * d[2])
        elif k == 'cyl':
            r, z0, z1 = d
            g = coal.Cylinder(r, z1 - z0)
            t = t + R[:, 2] * ((z0 + z1) / 2.0)
        elif k == 'sphere':
            g = coal.Sphere(d[0])
        elif k in ('prism', 'hull'):
            pts = coal.StdVec_Vec3s()
            if k == 'prism':
                poly, z0, z1 = d
                for z in (z0, z1):
                    for x, y in poly:
                        pts.append(np.array([x, y, z], float))
            else:
                for q in d[0]:
                    pts.append(np.array(q, float))
            g = coal.ConvexBase.convexHull(pts, False, '')
        else:
            raise ValueError(k)
        g.computeLocalAABB()          # the box a broadphase culls by (a hull has none until asked)
        prim._geom = (g, R, t)
    return prim._geom


_REQUEST = coal.CollisionRequest()
_REQUEST.enable_contact = True    # coal's default, kept explicit: with it off, coal's GJK missed
                                  # two coincident 0.4 mm cubes (rule 4's R4-05 plates)


def placed(prim, T):
    """(coal shape, coal transform) of a primitive moved by the rigid transform T."""
    g, R, t = geometry(prim)
    TR = np.asarray(T[0], float)
    return g, coal.Transform3s(TR @ R, TR @ t + np.asarray(T[1], float))


def overlap(pa, Ta, pb, Tb):
    """Do primitives pa (moved by Ta) and pb (moved by Tb) meet? coal.collide on the shapes as
    they are."""
    ga, ta = placed(pa, Ta)
    gb, tb = placed(pb, Tb)
    return coal.collide(ga, ta, gb, tb, _REQUEST, coal.CollisionResult()) > 0


def prims_overlap(pa, Ta, pb, Tb, eroded=True):
    """Do primitives pa (moved by Ta) and pb (moved by Tb) overlap? With `eroded` (default)
    their eroded copies are tested, so overlaps under COLLISION_TOL_MM do not count.
    Source: score_arm.prims_overlap (coal's test, EXO-885)."""
    a = pa.ero if eroded else pa
    b = pb.ero if eroded else pb
    if a is None or b is None:
        return False
    return overlap(a, Ta, b, Tb)
