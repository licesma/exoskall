"""The ribbon's section and its bends, measured on the swept section (checker.common.ribbon).

A bend is an arc of the centre line. Its inside wall is the arc's radius less the section's
reach toward the bend centre: the swept rectangle's half extent along the direction to the
centre, T/2 |n . e1| + W/2 |w . e1| (n the thickness direction, w the width direction, e1 the
unit from the centre to the arc). Both turn with the tangent about the arc's axis, so the reach
is the same all along the arc. A corner with no arc is not a bend: rule 1 fails it as a sharp
corner (Fable B4), so it is not counted twice.

Ported from scorer-3 (tools/score_arm.py at df7949b, `rule5`, the section and bend parts),
values unchanged; the turn of each arc is new (the planner's 135 deg bend cap).
"""
import math

from ..common.ribbon import arc_info, transported
from ..common.transforms import cross, dot


def section(link):
    """(width, thickness) of the ribbon in mm."""
    return float(link['section']['width']), float(link['section']['thickness'])


def bend_measures(link):
    """One record per arc of the centre line: its segment index, centre line radius `r_mm`,
    `turn_deg` and `inside_wall_mm` (the radius left on the inside of the swept section)."""
    W, T = section(link)
    frames = transported(link)
    out = []
    for k, sg in enumerate(link['centre_line']):
        if sg['type'] != 'arc':
            continue
        _c, r, _axis, e1, e2, theta = arc_info(sg)
        n = frames[k][0]
        w = cross(e2, n)
        reach = T / 2.0 * abs(dot(e1, n)) + W / 2.0 * abs(dot(e1, w))
        out.append({'segment': k, 'r_mm': r, 'turn_deg': math.degrees(theta),
                    'inside_wall_mm': r - reach})
    return out
