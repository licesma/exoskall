"""Printed material: where two pieces of one printed part meet, measured from their proxies.

The builder makes one printed part from several pieces (a link's pad, ribbon, plate and stop
block; an end link's pad, stop block and mount block) by joining solids. Two pieces are one
body only where they share material. Two kinds of join are measured here:

  * volumetric: the pieces overlap by at least `overlap_mm` (each eroded by overlap_mm / 2
    still overlaps: checker.common.collision.share_material), as a ribbon swept into its pad;
  * stacked: two groups of prisms in ONE frame (a link stop under its pad, a mount block on
    its pad, both in the module frame) whose z ranges meet within FLUSH_TOL_MM over a shared
    footprint of at least CONTACT_MIN_MM2 (the builder joins bodies that share a face).

What is trusted: the proxies (checker.common.model, checker.common.proxies), which are the
dumped geometry measured with the checker's own constants. Nothing here reads a label.

New in the checker (EXO-653); scorer-3 had only the volumetric join (`_share_material`).
"""
from .geometry2d import convex_intersection_area

FLUSH_TOL_MM = 0.01           # two faces this close are one face (EXO-616: flush 0.01 mm)
CONTACT_MIN_MM2 = 1.0         # a stacked join needs at least this much shared footprint: a face
                              # contact of a sliver or a point is not a join (stored stops and
                              # mounts share hundreds of mm2 with their pads)
SAME_FRAME_TOL = 1e-9         # two prisms are in one frame when R and t agree within this


def same_frame(a, b):
    """Are two primitives posed in one frame (their R and t equal within SAME_FRAME_TOL)?"""
    return (all(abs(x - y) <= SAME_FRAME_TOL for ra, rb in zip(a.R, b.R) for x, y in zip(ra, rb))
            and all(abs(x - y) <= SAME_FRAME_TOL for x, y in zip(a.t, b.t)))


def axial_gap_mm(a, b):
    """How far apart the z ranges of two prisms lie, mm (negative: they overlap by that much)."""
    _pa, a0, a1 = a.dims
    _pb, b0, b1 = b.dims
    return max(min(b0, b1) - max(a0, a1), min(a0, a1) - max(b0, b1))


def stacked_contact(A, B, flush_mm=FLUSH_TOL_MM):
    """(gap mm, footprint mm2) of two groups of 'prism' primitives stacked in one frame: `gap`
    the smallest axial gap of any pair posed in one frame (None when no pair is), `footprint`
    the area shared by the pairs whose z ranges meet within flush_mm (a face contact or an
    overlap). Pairs of other kinds or frames are left out."""
    gap, area = None, 0.0
    for a in A:
        for b in B:
            if a.kind != 'prism' or b.kind != 'prism' or not same_frame(a, b):
                continue
            g = axial_gap_mm(a, b)
            gap = g if gap is None else min(gap, g)
            if g <= flush_mm:
                area += convex_intersection_area(a.dims[0], b.dims[0])
    return gap, area


def stacked_join(A, B, flush_mm=FLUSH_TOL_MM, min_mm2=CONTACT_MIN_MM2):
    """Do two prism groups in one frame share a face (or overlap) over at least min_mm2?"""
    _gap, area = stacked_contact(A, B, flush_mm)
    return area >= min_mm2
