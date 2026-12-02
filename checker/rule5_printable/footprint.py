"""Where a link's swept ribbon meets a face plane: the material that rises from (or enters) a
plate face or the rotor pad's outer face, measured on the swept VOLUME.

The ribbon is the swept section of checker.common.ribbon (`transported`: the one every rule
measures), taken as slabs: the convex hull of two consecutive sections, one slab per straight
(two sections: the swept box itself; more where a roll turns it) and one every `step_mm` along
an arc. A slab that reaches more than `flush_mm` past the plane on both sides crosses it, and
its slice is the convex hull of where the lines between its eight corners pierce the plane
(the slice of a convex hull is the hull of those points). scorer-3 cut each SECTION by the
plane instead, which sees nothing where the ribbon runs square to the face: every section is
then parallel to it (Codex EXO-651: a ribbon entering a free face 1.99974 mm from the opening
passed). A slab within `flush_mm` of the plane lies in it: that is the plate or the pad, not a
crossing.

Slices are convex Shapely geometries (the hull of fewer than three points is a point or a
segment), 2D in the plane's frame, millimetres; distances to them and whether they meet a
polygon are Shapely's (EXO-885 S6).
"""
import math

import shapely
from shapely.geometry import MultiPoint, Point

from ..common.ribbon import arc_info, seg_roll, transported
from ..common.transforms import add, cross, mtv, mul, mv, norm, rod, sub, unit


def stations(link, step_mm):
    """Per centre line segment, its swept sections [(point, thickness direction n, width
    direction w)]: a straight's two ends (and every `step_mm` where a roll turns it), an
    arc's every `step_mm`."""
    out = []
    for (n0, _n1), sg in zip(transported(link), link['centre_line']):
        here = []
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            length = norm(sub(p1, p0))
            if length > 1e-12:
                t = unit(sub(p1, p0))
                roll = seg_roll(sg)
                k = max(1, int(math.ceil(length / step_mm))) if roll else 1
                for j in range(k + 1):
                    n = mv(rod(t, roll * j / float(k)), n0) if roll else n0
                    here.append((add(p0, mul(sub(p1, p0), j / float(k))), n, cross(t, n)))
        else:
            c, r, axis, e1, e2, theta = arc_info(sg)
            k = max(1, int(math.ceil(r * abs(theta) / step_mm)))
            for j in range(k + 1):
                f = theta * j / k
                p = add(c, add(mul(e1, r * math.cos(f)), mul(e2, r * math.sin(f))))
                t = add(mul(e1, -math.sin(f)), mul(e2, math.cos(f)))
                n = mv(rod(axis, f), n0)
                here.append((p, n, cross(t, n)))
        out.append(here)
    return out


def _corners(station, W, T, R, origin):
    p, n, w = station
    return [mtv(R, sub(add(p, add(mul(w, sw * W / 2.0), mul(n, sn * T / 2.0))), origin))
            for sw, sn in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def slab_slice(corners, z, flush_mm):
    """The slice of one slab (the hull of its 3D corners) by the plane z, or None when the slab
    does not reach more than `flush_mm` past the plane on both sides."""
    zs = [c[2] for c in corners]
    if not (min(zs) < z - flush_mm and max(zs) > z + flush_mm):
        return None
    pts = []
    for i, a in enumerate(corners):
        for b in corners[i + 1:]:
            if (a[2] - z) * (b[2] - z) < 0.0:
                s = (z - a[2]) / (b[2] - a[2])
                pts.append((a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s))
    pts += [(c[0], c[1]) for c in corners if c[2] == z]
    return MultiPoint(pts).convex_hull if pts else None


def ribbon_slices(link, R, origin, z, step_mm, flush_mm):
    """Where the swept ribbon crosses the plane z of the frame (R, origin): its slices, convex
    2D Shapely geometries in that frame."""
    W = float(link['section']['width'])
    T = float(link['section']['thickness'])
    reach = math.hypot(W, T)
    normal = (R[0][2], R[1][2], R[2][2])
    out = []
    for here in stations(link, step_mm):
        for a, b in zip(here, here[1:]):
            ha = sum((a[0][i] - origin[i]) * normal[i] for i in range(3)) - z
            hb = sum((b[0][i] - origin[i]) * normal[i] for i in range(3)) - z
            if min(ha, hb) > reach or max(ha, hb) < -reach:
                continue                              # this slab is far from the plane
            piece = slab_slice(_corners(a, W, T, R, origin) + _corners(b, W, T, R, origin), z,
                               flush_mm)
            if piece is not None and not piece.is_empty:
                out.append(piece)
    return out


def distance_to(p, slices):
    """Distance from p to the nearest slice (0 inside one; infinity without slices)."""
    return float(shapely.distance(Point(p[0], p[1]), slices).min()) if slices else float('inf')


def vertices(piece):
    """The corners of a slice, [(x, y)]."""
    return [tuple(c) for c in shapely.get_coordinates(piece)]


def meets(piece, shape):
    """A slice and a polygon (Shapely) share area or touch."""
    return piece.intersects(shape)
