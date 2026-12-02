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
    the exact segments, each walked at OUTLINE_STEP_MM (`deviation_mm`: not only vertices,
    ends and middles, so an 8 mm shortcut through an arc is seen); None when one is missing;
  * `mount_pieces(mo)`: the mount's convex pieces (the model's solid);
  * `mount_outline_deviation_mm(mo)`: how far `outline_xy` strays from the boundary of the
    union of those pieces (checker.common.mount.solid, the solid the model collides with).
A rule decides what a deviation over its tolerance means (NOT CHECKED when the intended solid
cannot be recovered, EXO-651 owner question 3).

The distances are Shapely's (EXO-885 S6: exact point to line work distances; the own grid of
nearest edges, EXO-792, is gone). Shapely has no arcs: an arc is measured as chords through its
three dumped points (`arc2d`) within MEASURE_SAGITTA_MM of it. Plane geometry in the part's own
frame, millimetres. New in the checker (EXO-653).
"""
import math

import shapely
from shapely.geometry import LinearRing, LineString, MultiLineString

from .geometry2d import ccw, ccw_points, polygon

OUTLINE_STEP_MM = 0.05        # the outlines are walked at this step to bound their deviation
                              # (the proxies' own OUTLINE_TOL_MM)
ARC_SAGITTA_MM = 0.01         # an exact arc drawn as a polygon deviates at most this much
MEASURE_SAGITTA_MM = 1e-4     # an arc measured against is drawn as chords this close to it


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


def segment_points(sg, sagitta):
    """The points of one outline segment, both ends included: a line's two ends, an arc as
    chords of at most `sagitta` (through its three points; a collinear arc as its chord)."""
    a, b = tuple(sg['p0'][:2]), tuple(sg['p1'][:2])
    arc = arc2d(sg) if sg['type'] != 'line' else None
    if arc is None:
        return [a, b]
    (ux, uy), r, a0, sweep = arc
    step = 2.0 * math.acos(max(-1.0, 1.0 - sagitta / r)) if r > sagitta else math.pi
    n = max(1, int(math.ceil(abs(sweep) / step)))
    return [(ux + r * math.cos(a0 + sweep * k / n), uy + r * math.sin(a0 + sweep * k / n))
            for k in range(n + 1)]


def segments_polygon(segs):
    """The exact outline segments as one closed polygon (arcs as chords of sagitta at most
    ARC_SAGITTA_MM), CCW; None when there are no usable segments."""
    pts = []
    try:
        for sg in segs:
            pts += segment_points(sg, ARC_SAGITTA_MM)[:-1]
    except (TypeError, ValueError, IndexError, KeyError):
        return None
    if len(pts) < 3:
        return None
    g = polygon(pts)
    return ccw(g) if g.geom_type == 'Polygon' and not g.is_empty else None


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


def segments_lines(segs):
    """The exact outline segments as Shapely line work (arcs as chords within
    MEASURE_SAGITTA_MM)."""
    return MultiLineString([LineString(segment_points(sg, MEASURE_SAGITTA_MM)) for sg in segs])


def walked_distance_mm(a, b, step=OUTLINE_STEP_MM):
    """The largest distance from a point of the line work `a`, walked at most `step` apart
    (every vertex included), to the line work `b`: exact distances (Shapely)."""
    pts = shapely.points(shapely.get_coordinates(shapely.segmentize(a, step)))
    return float(shapely.distance(pts, b).max())


def deviation_mm(a, b, step=OUTLINE_STEP_MM):
    """How far two line works stray from each other, both ways (`walked_distance_mm`)."""
    return max(walked_distance_mm(a, b, step), walked_distance_mm(b, a, step))


def outline_deviation_mm(P, step=OUTLINE_STEP_MM):
    """The largest distance between a record's polygon (`outline_xy`) and its exact segments
    (`outline`), both ways, each walked at `step`; None without both."""
    poly = _points(P.get('outline_xy') or [])
    segs = P.get('outline') or []
    if not poly or len(poly) < 3 or not segs:
        return None
    return deviation_mm(LinearRing(poly), segments_lines(segs), step)


def mount_pieces(mo):
    """The mount block's convex pieces (each three points or more), as the model builds it."""
    out = []
    for pc in (mo or {}).get('pieces_xy') or []:
        pts = _points(pc)
        if pts and len(pts) >= 3:
            out.append(ccw_points(pts))
    return out


def mount_outline_deviation_mm(mo, step=OUTLINE_STEP_MM):
    """The largest distance, both ways, between the mount's `outline_xy` and the boundary of
    the union of its pieces (the solid the model builds), walked at `step`; None without
    both. A block that declares an inner loop (generator v5's bore, EXO-965) is measured with
    it (checker.common.mount.outline_deviation_mm)."""
    from . import mount                       # mount imports this module
    if mount.inner_loops(mo):
        return mount.outline_deviation_mm(mo)
    poly = _points((mo or {}).get('outline_xy') or [])
    solid = mount.solid(mo)
    if not poly or len(poly) < 3 or solid.is_empty:
        return None
    return deviation_mm(LinearRing(poly), solid.boundary, step)
