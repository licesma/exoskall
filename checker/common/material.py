"""Printed material: where two pieces of one printed part meet, measured from their proxies.

The builder makes one printed part from several pieces (a link's pad, ribbon, plate and stop
block; an end link's pad, stop block and mount block) by joining solids. Two pieces are one
body only where they share material. Two kinds of join are measured here:

  * volumetric: the pieces overlap by at least `overlap_mm` (each eroded by overlap_mm / 2
    still overlaps, coal's test: checker.common.collision.overlap), as a ribbon swept into its pad;
  * stacked: two groups of prisms in ONE frame (a link stop under its pad, a mount block on
    its pad, both in the module frame) whose z ranges meet within FLUSH_TOL_MM over a shared
    footprint of at least CONTACT_MIN_MM2 (the builder joins bodies that share a face). The
    pad's face is measured after its screw holes (the rotor M3 counterbores on its top face,
    the through holes on its rotor face: `pad_holes`), and the footprint two groups of pieces
    share is summed over every pair of their pieces (EXO-880: a mount over an empty
    counterbore passed, one 1.44 mm2 face split in two 0.72 mm2 pieces failed).

`one_connected_body(model, record, overlap_mm, interfaces)` is the one shared answer to "is
this printed part one connected body containing these interfaces?" for rules 1 (a link), 2
(the end link and its mount) and 3 (a stop on its carrier): every convex piece of the part's
material left after the model's cuts is a node; pieces of one role join where they touch
(they were cut from one outline, one sweep, one annulus), pieces of two roles join by shared
material or a stacked face; the part is one body when all its pieces form one component and
every interface has material. The ribbon's shared material is measured on its sweep core
(checker.common.ribbon.ribbon_core), so it does not depend on how the centre line is split
into records.

What is trusted: the proxies (checker.common.model, checker.common.proxies), which are the
dumped geometry measured with the checker's own constants. Nothing here reads a label. Not
modelled (as everywhere in the proxies): fillets and the actuator opening cut through a ribbon
(only the plate is cut); holes and counterbores only where a face join is measured on the pad.

New in the checker (EXO-653); scorer-3 had only the volumetric join (`_share_material`), per
convex piece, on the material before the cuts.
"""
from collections import namedtuple

import math

import shapely
from shapely.geometry import Polygon

from .collision import Prim, erode_dims, offset_convex, overlap
from .module import DOC_MODULE
from .ribbon import bore_skip, ribbon_core
from .transforms import IDENTITY, norm, sub

FLUSH_TOL_MM = 0.01           # two faces this close are one face (EXO-616: flush 0.01 mm)
CONTACT_MIN_MM2 = 1.0         # a stacked join needs at least this much shared footprint: a face
                              # contact of a sliver or a point is not a join (stored stops and
                              # mounts share hundreds of mm2 with their pads)
SAME_FRAME_TOL = 1e-9         # two prisms are in one frame when R and t agree within this
HOLE_SIDES = 32               # a screw hole is cut from a face as the regular polygon of this
                              # many sides drawn round its circle (a little more than the hole,
                              # so the face left is never overstated)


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
                area += shared_mm2(a.dims[0], b.dims[0])
    return gap, area


def shared_mm2(p, q):
    """The area (mm2) two polygons share (Shapely)."""
    return shapely.intersection(Polygon(p), Polygon(q)).area


def stacked_join(A, B, flush_mm=FLUSH_TOL_MM, min_mm2=CONTACT_MIN_MM2):
    """Do two prism groups in one frame share a face (or overlap) over at least min_mm2?"""
    _gap, area = stacked_contact(A, B, flush_mm)
    return area >= min_mm2


# ------------------------------------------------------------------ one connected body

PRINTED_ROLES = ('pad', 'top', 'link_stop', 'ribbon', 'plate', 'mount', 'pad_ear')   # printed
                              # pieces of a link or end link (checker.common.model roles); screw
                              # heads and module parts are not printed with it
TOUCH_TOL_MM = FLUSH_TOL_MM   # two convex pieces of ONE part (cut from one outline, one sweep,
                              # one annulus) are one solid when they come this close
ONE_OUTLINE_ROLES = (frozenset(('pad', 'pad_ear')),)   # two roles cut from one outline: the pad
                              # ear is the pad grown over a stop block's arc (EXO-965), so it
                              # joins the pad where it touches it, as two pieces of one role do


def _grown(prim, d):
    """The primitive grown by d on every side (box, cyl, prism; others as they are)."""
    k, dims = prim.kind, prim.dims
    if k == 'box':
        nd = tuple(v + d for v in dims)
    elif k == 'cyl':
        nd = (dims[0] + d, dims[1] - d, dims[2] + d)
    elif k == 'prism':
        poly = offset_convex(dims[0], -d)
        if poly is None:
            return None
        nd = (poly, dims[1] - d, dims[2] + d)
    else:
        nd = dims
    return Prim(k, nd, prim.R, prim.t, erode=False)


def _shrunk(prim, e):
    """The primitive shrunk by e on every side, or None when it vanishes."""
    nd = erode_dims(prim.kind, prim.dims, e)
    return None if nd is None else Prim(prim.kind, nd, prim.R, prim.t, erode=False)


def _overlap(a, b):
    """Do two primitives (both at their home poses) overlap? None counts as no."""
    if a is None or b is None or norm(sub(a.c, b.c)) > a.r + b.r:
        return False
    return overlap(a, IDENTITY, b, IDENTITY)


class Piece(object):
    """One convex primitive of a printed part: its `role`, the primitive `prim`, its `core`
    (shrunk by half the join overlap, for shared material; the ribbon's core is the sweep's,
    checker.common.ribbon.ribbon_core) and `grown` (grown by half TOUCH_TOL_MM, for pieces of
    one part touching)."""
    __slots__ = ('role', 'prim', 'core', 'grown')

    def __init__(self, role, prim, core, grown):
        self.role, self.prim, self.core, self.grown = role, prim, core, grown


def printed_pieces(model, record, overlap_mm, roles=PRINTED_ROLES):
    """The printed material of a planned link or end link AFTER the cuts the model makes (pad
    round its bore and under its chord, ribbon from where it leaves the bore, plate less the
    actuator opening), as Pieces, from the model's own parts. Not modelled: the actuator
    opening cut through a ribbon, holes and counterbores (stated in the module docstring)."""
    e = overlap_mm / 2.0
    out = []
    for part in model.link_parts.get(id(record), []):
        if part.role not in roles:
            continue
        if part.role == 'ribbon':
            cores = [None if b is None else Prim('box', b[2], b[1], b[0], erode=False)
                     for b in ribbon_core(record, e, ribbon_skip(model, record))]
        else:
            cores = [_shrunk(p, e) for p in part.prims]
        for p, core in zip(part.prims, cores):
            out.append(Piece(part.role, p, core, _grown(p, TOUCH_TOL_MM / 2.0)))
    return out


def ribbon_skip(model, record):
    """How much of the ribbon's first straight the model cut away as the pad's bore (measured
    in the frame the model drew its pad in, checker.common.model.Model.record_frame)."""
    FA = model.record_frame(record)
    return bore_skip(record, FA) if FA is not None else 0.0


def pad_holes(pad, other):
    """The screw holes cut through the pad's face that `other` is stacked on, [(x, y, r)] in the
    pad's own frame (`pad`, `other`: prism dims): the four rotor M3 counterbores (DOC_MODULE
    rotor_holes cbore_r, from the pad's top face down to the head seat) when `other` lies
    above the pad, their through holes (hole_r) when it lies below. A link sits on its rotor in
    one of the four positions the holes repeat at, so the holes are the same in any of them."""
    rh = DOC_MODULE['rotor_holes']
    _poly, z0, z1 = pad
    _q, o0, o1 = other
    r = rh['cbore_r'] if o0 + o1 > z0 + z1 else rh['hole_r']
    return [(rh['radius'] * math.cos(math.radians(a)), rh['radius'] * math.sin(math.radians(a)),
             r) for a in rh['angles_deg']]


def _hole_polygon(x, y, r):
    """The regular HOLE_SIDES-gon drawn round the circle (x, y, r)."""
    R = r / math.cos(math.pi / HOLE_SIDES)
    return [(x + R * math.cos(2.0 * math.pi * k / HOLE_SIDES),
             y + R * math.sin(2.0 * math.pi * k / HOLE_SIDES)) for k in range(HOLE_SIDES)]


def face_contact_mm2(a, b, flush_mm=FLUSH_TOL_MM):
    """The face two printed pieces of two roles share stacked in one frame (their z ranges
    meeting within flush_mm; material.stacked_contact), mm2, less the pad's screw holes where
    one of them is the pad (`pad_holes`): a block over an empty counterbore stands on nothing.
    0 for any other pair."""
    if a.role == b.role or a.prim.kind != 'prism' or b.prim.kind != 'prism':
        return 0.0
    gap, area = stacked_contact([a.prim], [b.prim], flush_mm)
    if gap is None or area <= 0.0:
        return 0.0
    for pad, other in ((a, b), (b, a)):
        if pad.role == 'pad':
            shared = shapely.intersection(Polygon(pad.prim.dims[0]), Polygon(other.prim.dims[0]))
            if not shared.is_empty:
                area -= sum(shared.intersection(Polygon(_hole_polygon(*h))).area
                            for h in pad_holes(pad.prim.dims, other.prim.dims))
    return max(0.0, area)


def pieces_join(a, b, min_mm2=CONTACT_MIN_MM2):
    """Are two printed pieces one solid by themselves? Pieces of one role: they touch (grown by
    half TOUCH_TOL_MM each). Pieces of two roles: they share material (their cores overlap: the
    join overlap of the rule) or are stacked face to face in one frame over at least min_mm2
    (`face_contact_mm2`, the pad's holes cut). Faces under min_mm2 each still join two groups
    of pieces whose faces add up to it (`components`)."""
    if a.role == b.role or frozenset((a.role, b.role)) in ONE_OUTLINE_ROLES:
        return _overlap(a.grown, b.grown)
    if _overlap(a.core, b.core):
        return True
    return face_contact_mm2(a, b) >= min_mm2


def components(pieces, min_mm2=CONTACT_MIN_MM2):
    """The connected components of the pieces, each a list of indices: pieces joined by
    `pieces_join`, then groups joined while the faces their pieces share (`face_contact_mm2`)
    add up to min_mm2 (one face split across proxy pieces is one face: EXO-880)."""
    parent = list(range(len(pieces)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    faces = {}
    for i in range(len(pieces)):
        for j in range(i + 1, len(pieces)):
            f = face_contact_mm2(pieces[i], pieces[j])
            if f > 0.0:
                faces[(i, j)] = f
            if find(i) != find(j) and pieces_join(pieces[i], pieces[j], min_mm2):
                parent[find(i)] = find(j)
    joined = True
    while joined:
        joined = False
        total = {}
        for (i, j), f in faces.items():
            gi, gj = find(i), find(j)
            if gi != gj:
                key = (min(gi, gj), max(gi, gj))
                total[key] = total.get(key, 0.0) + f
        for (gi, gj), f in sorted(total.items()):
            if f >= min_mm2 and find(gi) != find(gj):
                parent[find(gi)] = find(gj)
                joined = True
    groups = {}
    for i in range(len(pieces)):
        groups.setdefault(find(i), []).append(i)
    return sorted(groups.values())


BodyReport = namedtuple('BodyReport', 'one_body components missing pieces')


def required_interfaces(record):
    """What a planned record must carry as material: its pad; its plate when it has one; its
    stop when it has a stop block, and the stop's pad ear when it declares one (EXO-965); its
    mount when it has one (the end link). The ribbon is no
    interface: where its centre line lies within the pad's bore the bore cut takes all of it
    and the plate meets the pad directly (YAM link_12); when it has material, that material
    must join the rest like any piece."""
    need = ['pad']
    if record.get('plate'):
        need.append('plate')
    if record.get('stop_block'):
        need.append('link_stop')
        if isinstance(record['stop_block'], dict) and record['stop_block'].get('pad_ear'):
            need.append('pad_ear')
    if record.get('mount') and (record['mount'] or {}).get('kind') != 'cup':
        need.append('mount')              # a cup is a second body (checker.common.mount)
    return tuple(need)


def one_connected_body(model, record, overlap_mm, interfaces=None, roles=PRINTED_ROLES):
    """Is this printed part ONE connected body that contains these interfaces? Measured on the
    material left after the cuts (`printed_pieces`), every printed piece counted (a piece far
    from the rest is a second body, whatever the labels say), joins as `pieces_join` (shared
    material of at least overlap_mm between roles: each rule passes its own constant; stacked
    faces; touching pieces of one role). `interfaces` defaults to `required_interfaces`.
    Returns BodyReport(one_body, components: [[roles in one body, sorted]], missing:
    [interfaces with no material left], pieces: {role: number of convex pieces}). `roles` are
    the printed roles of the body (an end link's second body, its cup, is judged as the body of
    role 'cup' alone, EXO-965).
    New in the checker (EXO-653; Codex EXO-645: a plate cut away entirely, a ribbon 1,000 mm
    off and a stop 500 mm off all passed, a straight split into 100 records failed)."""
    need = tuple(interfaces) if interfaces is not None else required_interfaces(record)
    pieces = printed_pieces(model, record, overlap_mm, roles)
    counts = {}
    for p in pieces:
        counts[p.role] = counts.get(p.role, 0) + 1
    missing = [r for r in need if not counts.get(r)]
    comps = [sorted(set(pieces[i].role for i in c)) for c in components(pieces)]
    return BodyReport(len(comps) == 1 and not missing, comps, missing, counts)


JOIN_WIDTH_STEP_MM = 0.01     # join_width_mm is bisected to this (a print's 0.01 mm says nothing)


def join_width_mm(model, record, upto_mm, step_mm=JOIN_WIDTH_STEP_MM, interfaces=None):
    """How thick the thinnest join holding this printed part together is: the largest shared
    material, at most `upto_mm`, for which `one_connected_body` still finds one body, to
    `step_mm` below the truth (bisection; a larger overlap erodes every core more, so a body
    that holds at some overlap holds at every smaller one). `upto_mm` when it holds there;
    0.0 when it is not one body even at a vanishing overlap (pieces apart, or stacked faces
    and same-role touches that do not connect it, or an interface without material). Rule 1
    asked for it to name a sliver (EXO-761: Fable's link_56 held by 0.69 mm); a measurement,
    no verdict."""
    def holds(mm):
        return one_connected_body(model, record, mm, interfaces).one_body
    if holds(upto_mm):
        return upto_mm
    lo, hi = 0.0, float(upto_mm)
    if not holds(step_mm / 2.0):
        return 0.0
    lo = step_mm / 2.0
    while hi - lo > step_mm:
        mid = (lo + hi) / 2.0
        if holds(mid):
            lo = mid
        else:
            hi = mid
    return lo
