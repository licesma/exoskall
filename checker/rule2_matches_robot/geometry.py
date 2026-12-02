"""Small measurements rule 2 makes in more than one part: angles between directions, distance
off a line."""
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
