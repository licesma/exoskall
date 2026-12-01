"""Where a link's swept ribbon crosses a face plane: the material that rises from (or enters)
a plate face or the rotor pad's outer face, measured, never read from a label.

Ported from scorer-3 (tools/score_arm.py at df7949b): `ribbon_footprint` (here `crossings`)
and `footprint_dist` (here `distance_to`), behaviour unchanged; the swept section is
checker.common.ribbon's, the one every rule measures.
"""
import math

from ..common.geometry2d import seg_dist
from ..common.ribbon import section_walk
from ..common.transforms import add, col, dot, mtv, mul, sub


def crossings(link, R, origin, z, step_mm, flush_mm):
    """Where the swept ribbon crosses the plane z of the frame (R, origin), as short 2D
    segments in that frame: every section rectangle, each `step_mm` along the path, cut by the
    plane. A section whose corners do not reach more than `flush_mm` past the plane on both
    sides lies in it (it is that plate or pad, not a crossing). Source:
    score_arm.ribbon_footprint."""
    W = float(link['section']['width'])
    T = float(link['section']['thickness'])
    normal = col(R, 2)
    out = []
    for p, _tangent, n, wd in section_walk(link, step_mm):
        if abs(dot(sub(p, origin), normal) - z) > math.hypot(W, T):
            continue                                   # this section is far from the plane
        corners = []
        for sw, sn in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            q = add(p, add(mul(wd, sw * W / 2.0), mul(n, sn * T / 2.0)))
            corners.append(mtv(R, sub(q, origin)))
        if not (min(c[2] for c in corners) < z - flush_mm and
                max(c[2] for c in corners) > z + flush_mm):
            continue
        pts = []
        for k in range(4):
            a, b = corners[k], corners[(k + 1) % 4]
            if (a[2] - z) * (b[2] - z) <= 0 and abs(a[2] - b[2]) > 1e-12:
                s = (z - a[2]) / (b[2] - a[2])
                pts.append((a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s))
        if len(pts) >= 2:
            out.append((pts[0], pts[-1]))
    return out


def distance_to(p, segments):
    """Distance from p to the nearest of these 2D segments. Source: score_arm.footprint_dist."""
    return min(seg_dist(p, a, b) for a, b in segments)
