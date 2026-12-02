"""One boundary per outlined part, for collision and measurement alike.

A plate is dumped twice: `outline` (the exact segments, lines and arcs, that the builder
draws) and `outline_xy` (a polygon of them). An end link's mount block is dumped as
`pieces_xy` (convex pieces) and `outline_xy`. Codex EXO-651 found the proxy model building from
one description and rule 5 measuring the other, so deleting only `outline_xy` moved two head
hits and a ring by 5.5 mm. Here each part gets ONE boundary that every rule and the model use,
and the disagreement between its two descriptions is MEASURED, never assumed away:

  * `outline_polygon(rec)`: the polygon the model builds a plate (or a pad's chord outline)
    from: `outline_xy` when it has three points or more (scorer-3's, so stored proxies are
    unchanged), else the exact segments drawn as a polygon (`segments_polygon`), else None;
  * `outline_deviation_mm(rec)`: the largest distance, both ways, between that polygon and
    the exact segments, every edge and arc walked at OUTLINE_STEP_MM (not only its vertices,
    ends and middles: an 8 mm shortcut through an arc is seen); None when one is missing;
  * `mount_pieces(mo)`: the mount's convex pieces (the model's solid);
  * `union_boundary(pieces)`: the segments of the boundary of the union of convex pieces, so a
    ring or a web is measured to the solid the model collides with;
  * `mount_outline_deviation_mm(mo)`: how far `outline_xy` strays from that boundary.
A rule decides what a deviation over its tolerance means (NOT CHECKED when the intended solid
cannot be recovered, EXO-651 owner question 3).

Both deviations ask, for thousands of walked points, the distance to the nearest of thousands
of edges. `Nearest` answers it exactly (the same minimum as testing every edge) from a grid of
cells holding each edge's bounding box, searched ring by ring outward until no unvisited cell
can hold anything nearer (EXO-792): on the 128 distinct stored outlines the same numbers bit
for bit, 28 s in all where testing every edge took 736 s (2 to 6 s per plate).

New in the checker (EXO-653). Plane geometry in the part's own frame, millimetres.
"""
import math

from .geometry2d import ensure_ccw, point_in_poly, seg_dist, seg2d_dist

OUTLINE_STEP_MM = 0.05        # the outlines are walked at this step to bound their deviation
                              # (the proxies' own OUTLINE_TOL_MM)
ARC_SAGITTA_MM = 0.01         # an exact arc drawn as a polygon deviates at most this much
INSIDE_NUDGE_MM = 1e-6        # a union edge is boundary where the point this far outside it is
                              # in no piece


def _points(seq):
    """A list of (x, y) of finite numbers, or None."""
    try:
        pts = [(float(p[0]), float(p[1])) for p in seq]
    except (TypeError, ValueError, IndexError, KeyError):
        return None
    return pts if all(math.isfinite(v) for p in pts for v in p) else None


def arc2d(sg):
    """(centre, radius, start angle, signed sweep) of a 2D outline arc through p0, pm, p1,
    from its three points (the builder's arc), or None when they are collinear."""
    (ax, ay), (bx, by), (cx, cy) = sg['p0'][:2], sg['pm'][:2], sg['p1'][:2]
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return None
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay)
          + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx)
          + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    a0 = math.atan2(ay - uy, ax - ux)
    am = (math.atan2(by - uy, bx - ux) - a0) % (2 * math.pi)
    a1 = (math.atan2(cy - uy, cx - ux) - a0) % (2 * math.pi)
    sweep = a1 if am <= a1 else a1 - 2 * math.pi      # through pm, either way round
    return (ux, uy), r, a0, sweep


def segment_points(sg, step):
    """Points along one outline segment, at most `step` apart, both ends included."""
    if sg['type'] == 'line':
        a, b = tuple(sg['p0'][:2]), tuple(sg['p1'][:2])
        n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
        return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                for k in range(n + 1)]
    arc = arc2d(sg)
    if arc is None:
        return [tuple(sg['p0'][:2]), tuple(sg['p1'][:2])]
    (ux, uy), r, a0, sweep = arc
    n = max(1, int(math.ceil(abs(sweep) * r / step)))
    return [(ux + r * math.cos(a0 + sweep * k / n), uy + r * math.sin(a0 + sweep * k / n))
            for k in range(n + 1)]


def segments_polygon(segs):
    """The exact outline segments as one closed polygon (arcs as chords of sagitta at most
    ARC_SAGITTA_MM), CCW; None when there are no usable segments."""
    pts = []
    try:
        for sg in segs:
            if sg['type'] == 'line':
                step = float('inf')
            else:
                arc = arc2d(sg)
                r = arc[1] if arc else 1.0
                step = 2.0 * math.sqrt(max(0.0, 2.0 * r * ARC_SAGITTA_MM - ARC_SAGITTA_MM ** 2))
            seg_pts = segment_points(sg, max(step, 1e-3))
            pts += [tuple(p) for p in seg_pts[:-1]]
    except (TypeError, ValueError, IndexError, KeyError):
        return None
    return ensure_ccw(pts) if len(pts) >= 3 else None


def outline_polygon(P):
    """(polygon, source) of an outlined record (a plate, a pad with a chord): `outline_xy`
    when it has three points or more, else ('segments') its exact `outline` segments drawn as
    a polygon, else (None, None)."""
    poly = _points(P.get('outline_xy') or [])
    if poly and len(poly) >= 3:
        return poly, 'outline_xy'
    segs = P.get('outline') or []
    poly = segments_polygon(segs) if segs else None
    return (poly, 'segments') if poly else (None, None)


def _poly_points(poly, step):
    """Points along a closed polygon's edges, at most `step` apart."""
    out = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        out += segment_points({'type': 'line', 'p0': a, 'p1': b}, step)[:-1]
    return out


class Nearest(object):
    """The exact distance from a point to the nearest of a set of items (`dist(p, item)`),
    each given with a box (x0, y0, x1, y1) holding every point its distance is measured to.
    The boxes are put in a grid of square cells (about one item per cell along the extent);
    `distance(p)` tests the items of p's cell, then of each ring of cells round it, and stops
    once the next ring lies farther than the nearest item found: an item it skips lies wholly
    in farther cells, so the answer is the minimum over every item, bit for bit."""

    def __init__(self, items, boxes, dist):
        self.items, self.dist = list(items), dist
        self.boxes = [tuple(float(v) for v in b) for b in boxes]
        x0 = min(b[0] for b in self.boxes)
        y0 = min(b[1] for b in self.boxes)
        x1 = max(b[2] for b in self.boxes)
        y1 = max(b[3] for b in self.boxes)
        span = max(x1 - x0, y1 - y0)
        self.cell = span / max(1.0, math.ceil(math.sqrt(len(self.items)))) if span > 0 else 1.0
        self.x0, self.y0 = x0, y0
        self.cells = {}
        for k, (bx0, by0, bx1, by1) in enumerate(self.boxes):
            for ix in range(self._ix(bx0), self._ix(bx1) + 1):
                for iy in range(self._iy(by0), self._iy(by1) + 1):
                    self.cells.setdefault((ix, iy), []).append(k)
        self.span_ix = (self._ix(x0), self._ix(x1))
        self.span_iy = (self._iy(y0), self._iy(y1))

    def _ix(self, x):
        return int(math.floor((x - self.x0) / self.cell))

    def _iy(self, y):
        return int(math.floor((y - self.y0) / self.cell))

    def distance(self, p):
        """The distance from p to the nearest item."""
        cx, cy = self._ix(p[0]), self._iy(p[1])
        last = max(abs(cx - self.span_ix[0]), abs(cx - self.span_ix[1]),
                   abs(cy - self.span_iy[0]), abs(cy - self.span_iy[1]))
        best, seen = float('inf'), set()
        for r in range(last + 1):
            if r == 0:
                ring = [(cx, cy)]
            else:
                ring = [(cx + dx, cy + dy) for dx in range(-r, r + 1) for dy in (-r, r)]
                ring += [(cx + dx, cy + dy) for dx in (-r, r) for dy in range(-r + 1, r)]
            for key in ring:
                for k in self.cells.get(key, ()):
                    if k not in seen:
                        seen.add(k)
                        best = min(best, self.dist(p, self.items[k]))
            if best <= r * self.cell:          # every cell farther out is at least this far
                break
        return best


def _edge_box(a, b):
    return (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))


def segment_box(sg):
    """A box holding every point `seg2d_dist` measures an outline segment by: a line's two
    ends; an arc's declared circle and its two ends (geometry2d.seg2d_dist measures to the
    circle of its declared centre and radius, or to an end)."""
    a, b = tuple(sg['p0'][:2]), tuple(sg['p1'][:2])
    box = _edge_box(a, b)
    if sg['type'] == 'line':
        return box
    c, r = sg['c'], abs(float(sg['r']))
    return (min(box[0], c[0] - r), min(box[1], c[1] - r), max(box[2], c[0] + r),
            max(box[3], c[1] + r))


def polygon_nearest(poly):
    """`Nearest` over the edges of a closed polygon."""
    n = len(poly)
    edges = [(poly[i], poly[(i + 1) % n]) for i in range(n)]
    return Nearest(edges, [_edge_box(a, b) for a, b in edges],
                   lambda p, e: seg_dist(p, e[0], e[1]))


def outline_deviation_mm(P, step=OUTLINE_STEP_MM):
    """The largest distance between a record's polygon (`outline_xy`) and its exact segments
    (`outline`), both ways, every edge and arc walked at `step`; None without both. Exact:
    the nearest edge or segment of each walked point is found by `Nearest`."""
    poly = _points(P.get('outline_xy') or [])
    segs = P.get('outline') or []
    if not poly or len(poly) < 3 or not segs:
        return None
    worst = 0.0
    to_segs = Nearest(segs, [segment_box(sg) for sg in segs], seg2d_dist)
    for p in _poly_points(poly, step):
        worst = max(worst, to_segs.distance(p))
    to_poly = polygon_nearest(poly)
    for sg in segs:
        for p in segment_points(sg, step):
            worst = max(worst, to_poly.distance(p))
    return worst


def mount_pieces(mo):
    """The mount block's convex pieces (each three points or more), as the model builds it."""
    out = []
    for pc in (mo or {}).get('pieces_xy') or []:
        pts = _points(pc)
        if pts and len(pts) >= 3:
            out.append(ensure_ccw(pts))
    return out


def _cuts(a, b, poly):
    """Parameters t in (0, 1) where the segment ab crosses the edges of a polygon."""
    out = []
    dx, dy = b[0] - a[0], b[1] - a[1]
    for i in range(len(poly)):
        c, d = poly[i], poly[(i + 1) % len(poly)]
        ex, ey = d[0] - c[0], d[1] - c[1]
        den = dx * ey - dy * ex
        if abs(den) < 1e-15:
            continue
        t = ((c[0] - a[0]) * ey - (c[1] - a[1]) * ex) / den
        u = ((c[0] - a[0]) * dy - (c[1] - a[1]) * dx) / den
        if 1e-12 < t < 1 - 1e-12 and -1e-12 <= u <= 1 + 1e-12:
            out.append(t)
    return out


def union_boundary(pieces):
    """[(a, b)] segments of the boundary of the union of convex CCW pieces: every piece edge,
    cut where other pieces' edges cross it, kept where the point just outside it lies in no
    piece (a seam between two pieces is inside the solid, not boundary)."""
    out = []
    for k, pc in enumerate(pieces):
        for i in range(len(pc)):
            a, b = pc[i], pc[(i + 1) % len(pc)]
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            if L < 1e-12:
                continue
            nx, ny = (b[1] - a[1]) / L, -(b[0] - a[0]) / L        # outward normal (CCW)
            ts = sorted(set([0.0, 1.0] + [t for j, q in enumerate(pieces) if j != k
                                          for t in _cuts(a, b, q)]))
            for t0, t1 in zip(ts, ts[1:]):
                tm = (t0 + t1) / 2.0
                m = (a[0] + (b[0] - a[0]) * tm + nx * INSIDE_NUDGE_MM,
                     a[1] + (b[1] - a[1]) * tm + ny * INSIDE_NUDGE_MM)
                if not any(point_in_poly(m, q) for q in pieces):
                    out.append(((a[0] + (b[0] - a[0]) * t0, a[1] + (b[1] - a[1]) * t0),
                                (a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1)))
    return out


def boundary_dist(p, segments):
    """Distance from p to a boundary given as segments [(a, b)]."""
    return min(seg_dist(p, a, b) for a, b in segments)


def mount_outline_deviation_mm(mo, step=OUTLINE_STEP_MM):
    """The largest distance, both ways, between the mount's `outline_xy` and the boundary of
    the union of its pieces (the solid the model builds); None without both. A block that
    declares an inner loop (generator v5's bore, EXO-965) is measured with it, on Shapely
    (checker.common.mount.outline_deviation_mm)."""
    from . import mount                       # mount imports this module
    if mount.inner_loops(mo):
        return mount.outline_deviation_mm(mo)
    poly = _points((mo or {}).get('outline_xy') or [])
    bound = union_boundary(mount_pieces(mo))
    if not poly or len(poly) < 3 or not bound:
        return None
    to_bound = Nearest(bound, [_edge_box(a, b) for a, b in bound],
                       lambda p, e: seg_dist(p, e[0], e[1]))
    worst = max(to_bound.distance(p) for p in _poly_points(poly, step))
    to_poly = polygon_nearest(poly)
    for a, b in bound:
        for p in segment_points({'type': 'line', 'p0': a, 'p1': b}, step):
            worst = max(worst, to_poly.distance(p))
    return worst
