"""EXO-515 scratch: convex proxies and a separating-axis test, written for the review.
Shares nothing with the generator."""
import math

from lin import add, cross, dot, mul, mv, norm, sub, unit


class Convex(object):
    """A convex polytope: vertices, face normals, edge directions (all in one frame)."""

    def __init__(self, name, verts, normals, edges):
        self.name = name
        self.verts = [tuple(v) for v in verts]
        self.normals = [unit(n) for n in normals]
        self.edges = [unit(e) for e in edges]
        n = float(len(self.verts))
        self.c = (sum(v[0] for v in self.verts) / n, sum(v[1] for v in self.verts) / n,
                  sum(v[2] for v in self.verts) / n)
        self.r = max(norm(sub(v, self.c)) for v in self.verts)

    def moved(self, T):
        """This polytope under the rigid transform T = (R, t)."""
        R, t = T
        out = Convex.__new__(Convex)
        out.name = self.name
        out.verts = [add(mv(R, v), t) for v in self.verts]
        out.normals = [mv(R, n) for n in self.normals]
        out.edges = [mv(R, e) for e in self.edges]
        out.c = add(mv(R, self.c), t)
        out.r = self.r
        return out


def _uniq_dirs(ds, tol=1e-6):
    out = []
    for d in ds:
        if norm(d) < 1e-12:
            continue
        d = unit(d)
        if not any(norm(cross(d, e)) < tol for e in out):
            out.append(d)
    return out


def prism(name, T, poly, z0, z1):
    """A convex polygon `poly` [(x, y)] (any winding) extruded z0..z1 in the frame T."""
    R, t = T
    verts, normals, edges = [], [], []
    n = len(poly)
    for z in (z0, z1):
        for x, y in poly:
            verts.append(add(mv(R, (x, y, z)), t))
    normals.append(mv(R, (0.0, 0.0, 1.0)))
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        e = (x1 - x0, y1 - y0, 0.0)
        if norm(e) < 1e-9:
            continue
        edges.append(mv(R, e))
        normals.append(mv(R, (e[1], -e[0], 0.0)))
    edges.append(mv(R, (0.0, 0.0, 1.0)))
    return Convex(name, verts, _uniq_dirs(normals), _uniq_dirs(edges))


def box(name, T, x0, x1, y0, y1, z0, z1):
    return prism(name, T, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1)


def cylinder(name, T, r, z0, z1, n=24, circumscribed=True):
    rr = r / math.cos(math.pi / n) if circumscribed else r
    poly = [(rr * math.cos(2 * math.pi * k / n), rr * math.sin(2 * math.pi * k / n))
            for k in range(n)]
    return prism(name, T, poly, z0, z1)


def obox(name, c, ax, half):
    """An oriented box: centre c, three unit axes ax, half extents half."""
    verts = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                v = c
                v = add(v, mul(ax[0], sx * half[0]))
                v = add(v, mul(ax[1], sy * half[1]))
                v = add(v, mul(ax[2], sz * half[2]))
                verts.append(v)
    return Convex(name, verts, list(ax), list(ax))


def sat(A, B, enough=None):
    """Separation of two convex polytopes along the best separating axis: > 0 is a LOWER
    bound on their distance, <= 0 means they overlap (the value is minus the smallest
    overlap over the axes tried, i.e. the penetration depth along the best axis).
    `enough`: stop as soon as an axis separates them by more than this."""
    best = None
    axes = list(A.normals) + list(B.normals)
    for ea in A.edges:
        for eb in B.edges:
            c = cross(ea, eb)
            n = norm(c)
            if n > 1e-6:
                axes.append((c[0] / n, c[1] / n, c[2] / n))
    av, bv = A.verts, B.verts
    for n in axes:
        nx, ny, nz = n
        pa = [v[0] * nx + v[1] * ny + v[2] * nz for v in av]
        pb = [v[0] * nx + v[1] * ny + v[2] * nz for v in bv]
        gap = max(min(pb) - max(pa), min(pa) - max(pb))
        if best is None or gap > best:
            best = gap
            if enough is not None and best > enough:
                return best
    return best


def hull2d(pts):
    """Convex hull of 2D points (Andrew), counter-clockwise."""
    pts = sorted(set((round(p[0], 9), round(p[1], 9)) for p in pts))
    if len(pts) < 3:
        return pts

    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 1e-12:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 1e-12:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


# ---------------- 2D outline helpers (own) ----------------
def outline_points(segs, step=0.5):
    """A closed 2D outline of ['line', a, b] / ['arc', p0, pm, p1, c, r] as a point list."""
    out = []
    for sg in segs:
        if sg[0] == 'line':
            a, b = sg[1], sg[2]
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            n = max(1, int(math.ceil(L / step)))
            out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                    for k in range(n)]
        else:
            p0, pm, p1, c, r = sg[1], sg[2], sg[3], sg[4], sg[5]
            a0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
            am = math.atan2(pm[1] - c[1], pm[0] - c[0])
            a1 = math.atan2(p1[1] - c[1], p1[0] - c[0])
            span = (a1 - a0) % (2 * math.pi)
            if (am - a0) % (2 * math.pi) > span + 1e-12:
                span -= 2 * math.pi
            n = max(2, int(math.ceil(abs(span) * r / step)))
            out += [(c[0] + r * math.cos(a0 + span * k / n),
                     c[1] + r * math.sin(a0 + span * k / n)) for k in range(n)]
    return out


def point_in_poly(p, poly):
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        if (y0 > y) != (y1 > y):
            if x0 + (y - y0) * (x1 - x0) / (y1 - y0) > x:
                inside = not inside
    return inside


def seg_dist2d(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def poly_dist(p, poly):
    """Distance from a 2D point to the polygon's boundary."""
    n = len(poly)
    return min(seg_dist2d(p, poly[i], poly[(i + 1) % n]) for i in range(n))
