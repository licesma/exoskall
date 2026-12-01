"""A plate, pad or mount block outline, measured as ONE geometry.

The dump can describe a plate outline twice: `outline`, the exact line and arc segments the
builder draws (YAM's webs measured on them match the solids to 0.0005 mm, Fable EXO-588), and
`outline_xy`, a polygon through points of it (what the proxy model is built from). Rule 5
measures the exact segments when the dump has them, the distance AND the inside test, else the
polygon; `gap` says how far the two descriptions are apart, so a dump whose polygon and
segments disagree (Fable E3 / E3b, CHECKLIST R5-04) is caught instead of measured half on one
and half on the other (scorer-3 took the distance from the segments and the inside test from
the polygon).

Points and outlines are 2D, in the plate's (or pad's) own frame, millimetres.
"""
import math

from ..common.geometry2d import point_in_poly, poly_boundary_dist, seg2d_dist


class Outline(object):
    """One closed outline: `segments` (the dump's exact `outline`, or None) and `polygon` (its
    `outline_xy`). Measured on the segments when there are any, else on the polygon."""

    def __init__(self, segments, polygon):
        self.segments = list(segments or [])
        self.polygon = [tuple(p) for p in (polygon or [])]

    def distance(self, p):
        """Distance from p to the outline (unsigned)."""
        if self.segments:
            return min(seg2d_dist(p, sg) for sg in self.segments)
        return poly_boundary_dist(p, self.polygon)

    def contains(self, p):
        """p lies inside the outline."""
        if self.segments:
            return winding_number(p, self.segments) != 0
        return point_in_poly(p, self.polygon)

    def signed_distance(self, p):
        """Distance from p to the outline, negative when p lies outside it."""
        d = self.distance(p)
        return d if self.contains(p) else -d

    def gap(self):
        """How far the dump's two descriptions of this outline are apart (mm): the largest
        distance from a polygon vertex to the segments, or from a segment's ends and middle to
        the polygon. None when the dump has only one description."""
        if not self.segments or len(self.polygon) < 3:
            return None
        worst = max(min(seg2d_dist(v, sg) for sg in self.segments) for v in self.polygon)
        for sg in self.segments:
            for q in (sg['p0'], segment_middle(sg), sg['p1']):
                worst = max(worst, poly_boundary_dist(tuple(q), self.polygon))
        return worst


def segment_middle(sg):
    """A point half way along a dumped segment (an arc's own `pm`)."""
    if sg['type'] == 'arc':
        return tuple(sg['pm'])
    return ((sg['p0'][0] + sg['p1'][0]) / 2.0, (sg['p0'][1] + sg['p1'][1]) / 2.0)


def _angle_seen(p, a, b):
    """Signed angle (rad) through which the direction from p turns going from a to b."""
    ax, ay = a[0] - p[0], a[1] - p[1]
    bx, by = b[0] - p[0], b[1] - p[1]
    return math.atan2(ax * by - ay * bx, ax * bx + ay * by)


def _in_arc_cap(p, sg):
    """+1 / -1 when p lies between an arc and its chord (the sign is the arc's turning sense),
    else 0: an arc winds round such a point once more than its chord does."""
    c, r = sg['c'], float(sg['r'])
    if math.hypot(p[0] - c[0], p[1] - c[1]) >= r:
        return 0
    p0, pm, p1 = sg['p0'], sg['pm'], sg['p1']

    def side(q):
        return (p1[0] - p0[0]) * (q[1] - p0[1]) - (p1[1] - p0[1]) * (q[0] - p0[0])
    if side(p) * side(pm) <= 0.0:
        return 0
    return 1 if side(pm) < 0.0 else -1


def winding_number(p, segments):
    """How many times a closed outline of line and arc segments winds round p (exact for
    arcs: each one counts as its chord plus one turn for a point between arc and chord)."""
    total = 0.0
    for sg in segments:
        total += _angle_seen(p, sg['p0'], sg['p1'])
        if sg['type'] == 'arc':
            total += 2.0 * math.pi * _in_arc_cap(p, sg)
    return int(round(total / (2.0 * math.pi)))
