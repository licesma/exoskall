"""Plane geometry for plate and pad outlines (millimetres, in the plate's or pad's own frame).

A polygon is a list of (x, y); "CCW" means counter-clockwise (positive area). A dumped outline
segment is {'type': 'line', 'p0', 'p1'} or {'type': 'arc', 'p0', 'pm', 'p1', 'c', 'r'} (the arc
runs from p0 through pm to p1 about the centre c).

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b, sections "convex proxies"
(poly_area, inradius) and "2D polygon tools", plus `clip_halfplane` and `rect_dist`). Every
function is pure. Not ported: `hull2d` and `poly_dist_or_inside`, defined in scorer-3 but never
called.
"""
import math


def poly_area(poly):
    """Signed area (positive for CCW). Source: score_arm.poly_area."""
    s = 0.0
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        s += x0 * y1 - x1 * y0
    return s / 2.0


def inradius(poly):
    """Smallest distance from the vertex centroid to an edge line of a convex polygon (0 for a
    degenerate one). Source: score_arm.inradius."""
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


def simplify_ring(poly, tol):
    """Douglas-Peucker on a closed ring, split at the first point and the point farthest from
    it; consecutive duplicates (1e-9) dropped. Source: score_arm.simplify_ring."""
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
    """The polygon as a CCW list (reversed when its area is not positive).
    Source: score_arm.ensure_ccw."""
    return list(poly) if poly_area(poly) > 0 else list(reversed(poly))


def _is_convex_ccw(poly):
    """Every turn left (1e-9 slack). Source: score_arm._is_convex_ccw."""
    n = len(poly)
    for i in range(n):
        a, b, c = poly[i - 1], poly[i], poly[(i + 1) % n]
        if (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) < -1e-9:
            return False
    return True


def _point_in_tri(p, a, b, c):
    """p inside or on the triangle abc. Source: score_arm._point_in_tri."""
    def s(p1, p2, p3):
        return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])
    d1, d2, d3 = s(p, a, b), s(p, b, c), s(p, c, a)
    neg = d1 < -1e-12 or d2 < -1e-12 or d3 < -1e-12
    pos = d1 > 1e-12 or d2 > 1e-12 or d3 > 1e-12
    return not (neg and pos)


def convex_pieces(poly, max_vertices=24):
    """Ear clipping, then Hertel-Mehlhorn merging into convex CCW pieces of at most
    `max_vertices`. Source: score_arm.convex_pieces."""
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
    """Merge two index polygons sharing exactly one edge (u, v) in p and (v, u) in q.
    Source: score_arm._merge."""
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
    """Non-zero winding number of a closed polygon around p. Source: score_arm.point_in_poly."""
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
    """Distance from p to the segment ab. Source: score_arm.seg_dist."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-24 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def poly_boundary_dist(p, poly):
    """Distance from p to the polygon's boundary (unsigned). Source:
    score_arm.poly_boundary_dist."""
    n = len(poly)
    return min(seg_dist(p, poly[i], poly[(i + 1) % n]) for i in range(n))


def seg2d_dist(p, sg):
    """Distance from p to one dumped outline segment (line, or arc through pm).
    Source: score_arm.seg2d_dist."""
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
    """Exact distance to the dumped outline segments when present, else to the polygon.
    Source: score_arm.outline_dist."""
    if segs:
        return min(seg2d_dist(p, sg) for sg in segs)
    return poly_boundary_dist(p, poly)


def rect_dist(p, x0, x1, y0, y1):
    """Distance from p to the rectangle [x0, x1] x [y0, y1] (0 inside).
    Source: score_arm.rect_dist."""
    dx = max(x0 - p[0], 0.0, p[0] - x1)
    dy = max(y0 - p[1], 0.0, p[1] - y1)
    return math.hypot(dx, dy)


def clip_halfplane(poly, a, b, c):
    """The part of a polygon where a x + b y >= c (Sutherland-Hodgman, one edge); [] when
    nothing of area remains. Source: score_arm.clip_halfplane."""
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


def convex_intersection(p, q):
    """The intersection of two convex polygons (any orientation) as a CCW polygon; [] when it
    has no area. `p` is clipped by every edge of `q` (Sutherland-Hodgman). New in the checker
    (EXO-653: the footprint two stacked parts share)."""
    if len(p) < 3 or len(q) < 3 or abs(poly_area(p)) <= 1e-12 or abs(poly_area(q)) <= 1e-12:
        return []
    out = ensure_ccw(list(p))
    qq = ensure_ccw(list(q))
    for k in range(len(qq)):
        a, b = qq[k], qq[(k + 1) % len(qq)]
        nx, ny = -(b[1] - a[1]), b[0] - a[0]         # inward normal of a CCW polygon's edge
        out = clip_halfplane(out, nx, ny, nx * a[0] + ny * a[1])
        if not out:
            return []
    return out


def convex_intersection_area(p, q):
    """Area (mm2) two convex polygons share; 0 when they do not overlap. New in the checker."""
    r = convex_intersection(p, q)
    return abs(poly_area(r)) if r else 0.0
