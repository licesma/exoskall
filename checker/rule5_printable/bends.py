"""The ribbon's bends, measured on the swept section (checker.common.ribbon).

A bend is an arc of the centre line, drawn through its three points p0, pm, p1 as the builder
draws it (`ribbon.arc_info`, EXO-653: a declared r that disagrees with the points is not
believed; `ribbon.arc_defects` names the disagreement). Its inside wall is the arc's radius
less the section's reach toward the bend centre, T/2 |n . e1| + W/2 |w . e1| (n the thickness
direction, w the width direction, e1 the unit from the centre to the arc): both turn with the
tangent about the arc's axis, so the reach is the same all along the arc. A corner with no arc
is not a bend: rule 1 fails it as a sharp corner (Fable B4), so it is not counted twice.

Ported from scorer-3 (tools/score_arm.py at df7949b, `rule5`, the bend part), values
unchanged on every stored arc; the turn and the arc's defects are new (information).
"""
import math

from ..common.ribbon import arc_defects, arc_info, arc_is_degenerate, transported
from ..common.transforms import cross, dot


def bend_measures(link):
    """One record per arc of the centre line: its segment index, centre line radius `r_mm`,
    `turn_deg`, `inside_wall_mm` (the radius left on the inside of the swept section) and
    `defects` (`ribbon.arc_defects`: how far the dumped c and r stray from the three points).
    An arc whose three points fix no arc is left out (rule 1 fails it)."""
    W = float(link['section']['width'])
    T = float(link['section']['thickness'])
    frames = transported(link)
    out = []
    for k, sg in enumerate(link['centre_line']):
        if sg['type'] != 'arc' or arc_is_degenerate(sg):
            continue
        _c, r, _axis, e1, e2, theta = arc_info(sg)
        n = frames[k][0]
        w = cross(e2, n)
        reach = T / 2.0 * abs(dot(e1, n)) + W / 2.0 * abs(dot(e1, w))
        out.append({'segment': k, 'r_mm': r, 'turn_deg': math.degrees(theta),
                    'inside_wall_mm': r - reach, 'defects': arc_defects(sg)})
    return out
