"""Small measurements rule 2 makes in more than one part: angles between directions, distance
off a line, the convex hull of a face's material."""
import math

from ..common.transforms import cross, dot, mul, norm, sub, unit


def line_angle(a, b, signed=False):
    """The angle (rad) between two directions, from their unit vectors as atan2(|a x b|, a.b)
    (exact near zero; no cosine is clipped); between the two lines (either sense) unless
    `signed`."""
    a, b = unit(a), unit(b)
    c = dot(a, b)
    return math.atan2(norm(cross(a, b)), c if signed else abs(c))


def off_line(d, u):
    """Distance (mm) of the offset d from the line through its base along the unit u."""
    return norm(sub(d, mul(u, dot(d, u))))


def convex_hull(points):
    """The convex hull of 2D points, CCW (Andrew's monotone chain); [] for fewer than three."""
    pts = sorted(set((float(p[0]), float(p[1])) for p in points))
    if len(pts) < 3:
        return []

    def turn(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and turn(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and turn(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]
