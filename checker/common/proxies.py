"""Convex proxy pieces of the printed and bought parts, and the `Part` that groups them.

A `Part` is one named piece of the arm (a stator, an actuator, a link's pad, ribbon, plate,
stop, screw heads) made of convex `Prim`s, fixed to one rigid body of the device (body 0 is the
base, body i + 1 turns with module i). The helpers here cut the round and outlined shapes of the
module and the links into convex prisms that coal can test: annular sectors (stop blocks),
annuli (rotor pad, fused top), plate outlines less the actuator opening.

Ported from scorer-3 (tools/score_arm.py at df7949b): Part, sector_pieces, annulus_pieces,
face_point and the proxy constants SECTOR_PIECE_DEG, PAD_PIECE_DEG, OUTLINE_TOL_MM.
`plate_pieces` cuts the opening and the convex pieces with Shapely since EXO-885 S6
(checker.common.geometry2d.convex_pieces; scorer-3 clipped four regions by half-planes and
ear-clipped them).
"""
import math

from shapely.geometry import Polygon

from .geometry2d import ccw_points, convex_pieces, polygon
from .transforms import add, col, dot, mtv, mul, norm, sub, xf

SECTOR_PIECE_DEG = 10.0       # proxy: stop blocks are convex pieces of at most this arc
PAD_PIECE_DEG = 15.0          # proxy: the pad and the fused top are annular pieces of this arc
OUTLINE_TOL_MM = 0.05         # proxy: plate and pad outlines simplified to this


class Part(object):
    """A named group of primitives on one body. `joint` is the module index the part belongs
    to or sits on, `role` its kind ('stator', 'xl330', 'joint_stop', 'pad', 'top', 'link_stop',
    'rotor_heads', 'ribbon', 'plate', 'insert_heads', 'mount'); `sym_axis` is the module index
    whose axis this part is round (turning it there changes nothing), else None; `c`, `r` a
    bounding sphere of all its primitives at home. Source: score_arm.Part."""

    def __init__(self, name, body, prims, joint=None, role=None):
        self.name, self.body, self.prims = name, body, prims
        self.joint, self.role = joint, role
        self.sym_axis = None      # module index whose axis this part is round (turning it there
        self.register = False     # an end link's register boss: the tool engages it (EXO-965)
        for p in prims:           # changes nothing), else None
            p.part = self
        if prims:
            c = (sum(p.c[0] for p in prims) / len(prims), sum(p.c[1] for p in prims) / len(prims),
                 sum(p.c[2] for p in prims) / len(prims))
            self.c = c
            self.r = max(norm(sub(p.c, c)) + p.r for p in prims)
        else:
            self.c, self.r = (0.0, 0.0, 0.0), 0.0


def sector_pieces(ang_c, half, r_in, r_out, z0, z1, piece_deg=SECTOR_PIECE_DEG):
    """Convex polygon pieces (poly, z0, z1) of an annular sector centred on ang_c, half-width
    `half` (deg), in its module's frame. Source: score_arm.sector_pieces."""
    total = 2.0 * half
    n = max(1, int(math.ceil(total / piece_deg - 1e-9)))
    out = []
    for k in range(n):
        a0 = math.radians(ang_c - half + total * k / n)
        a1 = math.radians(ang_c - half + total * (k + 1) / n)
        am = (a0 + a1) / 2.0
        poly = [(r_in * math.cos(a0), r_in * math.sin(a0)),
                (r_out * math.cos(a0), r_out * math.sin(a0)),
                (r_out * math.cos(am), r_out * math.sin(am)),
                (r_out * math.cos(a1), r_out * math.sin(a1)),
                (r_in * math.cos(a1), r_in * math.sin(a1))]
        out.append((ccw_points(poly), z0, z1))
    return out


def annulus_pieces(r_in, r_out, z0, z1, piece_deg=PAD_PIECE_DEG):
    """Convex pieces (poly, z0, z1) of an annulus r_in..r_out (a disk with a through hole).
    Source: score_arm.annulus_pieces (its chord cut, which no caller used, left out)."""
    out = []
    n = int(round(360.0 / piece_deg))
    for k in range(n):
        a0, a1 = math.radians(k * piece_deg), math.radians((k + 1) * piece_deg)
        m_ = 4
        poly = [(r_in * math.cos(a0), r_in * math.sin(a0))]
        poly += [(r_out * math.cos(a0 + (a1 - a0) * s / m_),
                  r_out * math.sin(a0 + (a1 - a0) * s / m_)) for s in range(m_ + 1)]
        poly.append((r_in * math.cos(a1), r_in * math.sin(a1)))
        out.append((ccw_points(poly), z0, z1))
    return out


def plate_pieces(outline, quad):
    """Convex pieces of a plate outline less the actuator opening `quad` (both plate frame):
    Shapely's difference, cut into convex pieces (checker.common.geometry2d.convex_pieces).
    Returns (pieces, area check: the pieces' area equals the outline's less the opening's
    within 1e-3 of it)."""
    plate = polygon(outline)
    region = plate.difference(polygon(quad))
    pieces = convex_pieces(region)
    area = sum(Polygon(pc).area for pc in pieces)
    return pieces, abs(area - region.area) <= 1e-3 * max(1.0, plate.area)


def face_point(FB, PR, PO, xy_b, fz):
    """Where the line through (x, y) of module b (frame FB) along z_b meets the plate face
    z = fz (plate frame PR, PO), in plate-frame (x, y). Source: score_arm.face_point."""
    zb = col(FB[0], 2)
    p0 = xf(FB, (xy_b[0], xy_b[1], 0.0))
    zp = col(PR, 2)
    denom = dot(zb, zp)
    s = (fz - dot(sub(p0, PO), zp)) / denom
    w = add(p0, mul(zb, s))
    loc = mtv(PR, sub(w, PO))
    return (loc[0], loc[1])
