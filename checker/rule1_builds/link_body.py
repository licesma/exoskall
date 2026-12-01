"""Rule 1's measurements of one planned link: numbers only, no tolerance and no verdict.

check.py compares these numbers with the rule's tolerances. Each function reads one link record
of the plan dump (world millimetres at home, checker.common.ribbon) and, where it needs the
modules, the proxy model (checker.common.model.Model, the checker's own module dimensions).

    centre_line_gaps       how far each segment starts from where the previous one ended
    arc_radius_errors      how far each arc's three points lie off its radius
    corner_turns_deg       how much the centre line's tangent turns where two segments meet
    section_offsets_deg    the swept section against the planner's own, at both ends of each
                           segment
    material_joins         which of pad, ribbon and plate share material
    rotation_errors        how far a frame (the plate's) is from a rotation
    plate_seat_offset_mm   the plate's mating face against the stator underside at the inserts
    landing_module_hits    the link's parts that run into the module it lands on, at home
    mount_on_pad_mm        how far an end link's mount block stands above or beyond its pad

Ported from scorer-3 (tools/score_arm.py at df7949b): the measuring halves of `connectivity`
(1795), `link_material` (1749), `own_module_hits` (1890) and `end_link_problem` (1632), with
the same numbers; the comparisons with the tolerances are in check.py.
"""
import math

from ..common.collision import Prim, share_material
from ..common.geometry2d import convex_pieces, ensure_ccw, simplify_ring
from ..common.model import Model
from ..common.proxies import OUTLINE_TOL_MM, Part
from ..common.ribbon import ribbon_pieces, seg_tangent, transported
from ..common.transforms import IDENTITY, dot, mtv, norm, sub, unit, xf


def _angle_deg(u, v):
    """The angle between two unit vectors, deg."""
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(u, v)))))


def _line_angle_deg(u, v):
    """The angle between the lines of two unit vectors (a normal and its opposite are one
    section), deg."""
    return math.degrees(math.acos(max(-1.0, min(1.0, abs(dot(u, v))))))


def _frame(rec):
    """(R, t) of a plate record (R rows, origin)."""
    return (tuple(tuple(float(v) for v in row) for row in rec['R']),
            tuple(float(v) for v in rec['origin']))


def centre_line_gaps(L):
    """[(k, gap mm)]: how far segment k starts from the end of segment k - 1."""
    segs = L['centre_line']
    return [(k, norm(sub(tuple(segs[k]['p0']), tuple(segs[k - 1]['p1']))))
            for k in range(1, len(segs))]


def arc_radius_errors(L):
    """[(k, point name, error mm)]: how far p0, pm and p1 of arc k lie off its radius."""
    out = []
    for k, sg in enumerate(L['centre_line']):
        if sg['type'] == 'arc':
            c, r = tuple(sg['c']), float(sg['r'])
            for key in ('p0', 'pm', 'p1'):
                out.append((k, key, abs(norm(sub(tuple(sg[key]), c)) - r)))
    return out


def corner_turns_deg(L):
    """[(k, turn deg)]: the angle between the tangent at the end of segment k - 1 and at the
    start of segment k (0 where a bend is an arc tangent to its straights)."""
    segs = L['centre_line']
    out = []
    for k in range(1, len(segs)):
        ta, tb = seg_tangent(segs[k - 1], 1), seg_tangent(segs[k], 0)
        if ta is not None and tb is not None:
            out.append((k, _angle_deg(ta, tb)))
    return out


def section_offsets_deg(L):
    """[(k, segment type, at start deg, at end deg)]: the angle between the section the builder
    sweeps (checker.common.ribbon.transported: the first normal carried along the path) and the
    planner's own section normal (n0, n1) at both ends of segment k."""
    return [(k, sg['type'], _line_angle_deg(n0, unit(tuple(sg['n0']))),
             _line_angle_deg(n1, unit(tuple(sg['n1']))))
            for k, ((n0, n1), sg) in enumerate(zip(transported(L), L['centre_line']))]


def link_material(L, model, ia):
    """(pad, ribbon, plate) of one link as primitives at home: the pad as the model builds it
    on module ia's rotor; the ribbon whole (no bore cut); the plate outline whole (no actuator
    opening cut). Source: score_arm.link_material."""
    pad = [p for part in model.link_parts.get(id(L), []) if part.role == 'pad'
           for p in part.prims]
    ribbon = [Prim('box', h, R, c, erode=False) for (c, R, h, _si) in ribbon_pieces(L)]
    P = L['plate']
    PR, PO = _frame(P)
    outline = ensure_ccw(simplify_ring([tuple(p) for p in P['outline_xy']], OUTLINE_TOL_MM))
    plate = [Prim('prism', (pc, P['z'][0], P['z'][1]), PR, PO, erode=False)
             for pc in convex_pieces(outline)]
    return pad, ribbon, plate


def material_joins(L, model, ia, overlap_mm):
    """{'pad_ribbon', 'ribbon_plate', 'pad_plate'}: True where those two pieces of the link
    share material, overlapping by at least overlap_mm (checker.common.collision.
    share_material); a link without a ribbon joins nothing to it."""
    pad, ribbon, plate = link_material(L, model, ia)
    return {'pad_ribbon': bool(ribbon) and share_material(pad, ribbon, overlap_mm),
            'ribbon_plate': bool(ribbon) and share_material(ribbon, plate, overlap_mm),
            'pad_plate': share_material(pad, plate, overlap_mm)}


def pad_joins_plate(joins):
    """Do pad and plate form one component: directly, or both through the ribbon?"""
    return joins['pad_plate'] or (joins['pad_ribbon'] and joins['ribbon_plate'])


def rotation_errors(R):
    """(orthonormality error, determinant) of a 3 x 3 frame given by rows: the largest entry of
    R R^T - I, and det R (+1 for a rotation, -1 for a reflected frame). New in the checker
    (Codex EXO-596: a plate frame with its x column negated survived the planner's checker and
    scorer-3)."""
    R = [[float(v) for v in row] for row in R]
    err = max(abs(sum(R[i][k] * R[j][k] for k in range(3)) - (1.0 if i == j else 0.0))
              for i in range(3) for j in range(3))
    det = (R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
           - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
           + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
    return err, det


def plate_seat_offset_mm(L, model, ib):
    """The largest distance, along the plate normal, between the plate's mating face (its z
    nearer the stator, max of z) and module ib's stator underside, at the three inserts."""
    PR, PO = _frame(L['plate'])
    FB = model.frames[ib]
    mating = max(L['plate']['z'])
    ins = model.M['inserts']
    under = model.M['stator_z'][0]
    worst = 0.0
    for a in ins['angles_deg']:
        at = (ins['radius'] * math.cos(math.radians(a)),
              ins['radius'] * math.sin(math.radians(a)), under)
        worst = max(worst, abs(mtv(PR, sub(xf(FB, at), PO))[2] - mating))
    return worst


def actuator_below_plate(L, model, ib):
    """The part of module ib's actuator opening that lies BELOW the link's plate: x, y of the
    opening (the XL330 box plus the opening margin), z from the actuator's back to the plate's
    free face; None when the plate reaches the actuator's back. The builder cuts the opening
    through all link material from the actuator's back to the stator underside (BuildArmGen at
    gen-v0, EXO-187, EXO-595): inside the plate slab that cut is the plate's own opening; below
    it, it would sever whatever runs there."""
    M = model.M
    box, mo = M['actuator_box'], M['opening_margin']
    plate_t = abs(float(L['plate']['z'][1]) - float(L['plate']['z'][0]))
    z0, z1 = box['z'][0] - mo, M['stator_z'][0] - plate_t
    if z1 <= z0:
        return None
    x0, x1 = box['x'][0] - mo, box['x'][1] + mo
    y0, y1 = box['y'][0] - mo, box['y'][1] + mo
    FB = model.frames[ib]
    lab = model.mods[ib]['label']
    return Part('%s.actuator below the plate' % lab, ib, [Prim(
        'box', ((x1 - x0) / 2.0, (y1 - y0) / 2.0, (z1 - z0) / 2.0), FB[0],
        xf(FB, ((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0)))], ib, 'xl330')


def landing_module_hits(L, model, ib):
    """[(link part, module part)]: the link's parts (pad, top, stop, screw heads, ribbon, plate)
    that overlap module ib's stator or joint stop, and its parts other than the plate that
    overlap the actuator below the plate; at home, nothing exempt, overlaps under
    checker.common.collision.COLLISION_TOL_MM not counted. A link and the module it lands on
    are one rigid body, so no pose of the device ever tests them against each other.
    Source: score_arm.own_module_hits."""
    lab = model.mods[ib]['label']
    module_parts = [p for p in model.parts
                    if p.name in ('%s.stator' % lab, '%s.joint_stop' % lab)]
    below = actuator_below_plate(L, model, ib)
    hits = []
    for pa in model.link_parts.get(id(L), []):
        targets = module_parts + ([below] if below is not None and pa.role != 'plate' else [])
        for pb in targets:
            if norm(sub(pa.c, pb.c)) <= pa.r + pb.r and \
                    Model._part_hit(pa, IDENTITY, pb, IDENTITY) is not None:
                hits.append((pa.name, pb.name))
    return hits


def mount_on_pad_mm(E):
    """(gap, overhang) of an end link's mount block, mm: how far its lowest face stands above
    the pad's top face, and how far its farthest vertex lies beyond the pad radius (both <= 0
    for a block standing on its pad); None without mount pieces."""
    mo = E.get('mount') or {}
    if not mo.get('pieces_xy'):
        return None
    gap = min(mo['z']) - max(E['pad']['z'])
    overhang = max(math.hypot(x, y) for pc in mo['pieces_xy'] for x, y in pc) - \
        float(E['pad']['r'])
    return gap, overhang
