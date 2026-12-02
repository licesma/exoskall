"""Rule 1's measurements of one planned link or end link: numbers only, no tolerance, no verdict.

check.py compares these numbers with the rule's tolerances. Each function reads one record of
the plan dump (world millimetres at home) and, where it needs the modules, the proxy model
(checker.common.model.Model, the checker's own module dimensions), by module INDEX and part
role, never by a label.

    centre_line_gaps       how far each segment starts from where the previous one ended
    arc_problems           each arc against its own three points (checker.common.ribbon)
    section_offsets_deg    the swept section against the planner's own, at both segment ends
    dimension_offsets_mm   a pad's and a plate's z against the documented module
    plate_seat_offset_mm   the plate's mating face against the stator underside at the inserts
    landing_module_hits    a link's parts that run into the module it lands on, at home
    own_module_hits        an end link's parts that run into the module it turns on, at home

The other measurements rule 1 uses are shared: connectivity
(checker.common.material.one_connected_body), corners (checker.common.ribbon.path_turns_deg),
frames and records (checker.common.arm.LoadedArm.plan_problems).

Ported from scorer-3 (tools/score_arm.py at df7949b): the measuring halves of `connectivity`
(1795) and `own_module_hits` (1890); EXO-636 fix round: arcs from their three points, pad and
plate thickness, the end link against its own module.
"""
import math

from ..common.collision import Prim, prims_overlap
from ..common.module import DOC_MODULE
from ..common.proxies import Part
from ..common.ribbon import arc_defects, transported
from ..common.transforms import IDENTITY, dot, mtv, norm, sub, unit, xf
from ..common.validate import finite

LANDING_ROLES = ('stator', 'joint_stop')     # a landing module's parts every link part is tested
                                             # against (the actuator only below the plate)
OWN_MODULE_ROLES = ('stator', 'xl330', 'joint_stop')   # the end link's module parts


def _line_angle_deg(u, v):
    """The angle between the lines of two unit vectors, deg (a W x T section and the same
    section turned over are one section)."""
    return math.degrees(math.acos(max(-1.0, min(1.0, abs(dot(u, v))))))


def centre_line_gaps(L):
    """[(k, gap mm)]: how far segment k starts from the end of segment k - 1."""
    segs = L['centre_line']
    return [(k, norm(sub(tuple(segs[k]['p0']), tuple(segs[k - 1]['p1']))))
            for k in range(1, len(segs))]


def arc_problems(L):
    """[(k, defects, extent mm)] of every arc: checker.common.ribbon.arc_defects (degenerate,
    or how far its declared end, centre and radius lie from the arc through its three points)
    and how far apart its three points lie (a degenerate arc of extent 0.0001 mm is a point:
    two stored gen-v0 bends, mycobot_280 link_45 and sawyer link_67)."""
    out = []
    for k, sg in enumerate(L['centre_line']):
        if sg['type'] == 'arc':
            pts = [tuple(sg[key]) for key in ('p0', 'pm', 'p1')]
            extent = max(norm(sub(a, b)) for a in pts for b in pts)
            out.append((k, arc_defects(sg), extent))
    return out


def section_offsets_deg(L):
    """[(k, segment type, at start deg, at end deg)]: the angle between the section the builder
    sweeps (checker.common.ribbon.transported: the first normal carried along the path, turned
    only by a recorded roll) and the planner's own section normal (n0, n1) at both ends of
    segment k."""
    return [(k, sg['type'], _line_angle_deg(n0, unit(tuple(sg['n0']))),
             _line_angle_deg(n1, unit(tuple(sg['n1']))))
            for k, ((n0, n1), sg) in enumerate(zip(transported(L), L['centre_line']))]


def dimension_offsets_mm(rec):
    """{part: mm}: how far a record's pad z (its own module frame) lies from the documented
    rotor pad, [0, rotor_pad_t], and its plate z (the plate frame) from the documented plate,
    plate_z (checker.common.module.DOC_MODULE); a part whose z is not two finite numbers is
    left out (checker.common.arm.LoadedArm.plan_problems names it)."""
    out = {}
    docs = {'pad': [0.0, DOC_MODULE['rotor_pad_t']], 'plate': DOC_MODULE['plate_z']}
    for part, doc in sorted(docs.items()):
        z = (rec.get(part) or {}).get('z') if isinstance(rec.get(part), dict) else None
        z = [finite(v) for v in z] if isinstance(z, (list, tuple)) and len(z) == 2 else None
        if z and None not in z:
            out[part] = max(abs(min(z) - doc[0]), abs(max(z) - doc[1]))
    return out


def plate_seat_offset_mm(L, model, ib):
    """The largest distance, along the plate normal, between the plate's mating face (its z
    nearer the stator, max of z) and module ib's stator underside, at the three inserts."""
    P = L['plate']
    PR = tuple(tuple(float(v) for v in row) for row in P['R'])
    PO = tuple(float(v) for v in P['origin'])
    FB = model.frames[ib]
    mating = max(P['z'])
    ins = model.M['inserts']
    under = model.M['stator_z'][0]
    worst = 0.0
    for a in ins['angles_deg']:
        at = (ins['radius'] * math.cos(math.radians(a)),
              ins['radius'] * math.sin(math.radians(a)), under)
        worst = max(worst, abs(mtv(PR, sub(xf(FB, at), PO))[2] - mating))
    return worst


def parts_overlap(pa, pb):
    """Do two parts, both at home, overlap (any pair of their primitives, overlaps under
    checker.common.collision.COLLISION_TOL_MM not counted)?"""
    if norm(sub(pa.c, pb.c)) > pa.r + pb.r:
        return False
    return any(norm(sub(p.c, q.c)) <= p.r + q.r and prims_overlap(p, IDENTITY, q, IDENTITY)
               for p in pa.prims for q in pb.prims)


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
    return Part('%s.actuator below the plate' % model.mod_names[ib], ib, [Prim(
        'box', ((x1 - x0) / 2.0, (y1 - y0) / 2.0, (z1 - z0) / 2.0), FB[0],
        xf(FB, ((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0)))], ib, 'xl330')


def landing_module_hits(L, model, ib):
    """[(link part, module part)]: the link's parts (pad, top, stop, screw heads, ribbon, plate)
    that overlap module ib's stator or joint stop, and its parts other than the plate that
    overlap the actuator below the plate; at home, nothing exempt. A link and the module it
    lands on are one rigid body, so no pose of the device ever tests them against each other.
    Source: score_arm.own_module_hits."""
    module = model.module_parts(ib, LANDING_ROLES)
    below = actuator_below_plate(L, model, ib)
    hits = []
    for pa in model.link_parts.get(id(L), []):
        for pb in module + ([below] if below is not None and pa.role != 'plate' else []):
            if parts_overlap(pa, pb):
                hits.append((pa.name, pb.name))
    return hits


def own_module_hits(E, model, ia):
    """[(end link part, module part)]: the end link's parts that overlap the parts of module ia,
    the module it turns on (stator, actuator, joint stop), at home, the pairs meant to touch
    excepted (its fused top in the module, its stop against the joint stop: Model.is_exempt)."""
    module = model.module_parts(ia, OWN_MODULE_ROLES)
    return [(pa.name, pb.name) for pa in model.link_parts.get(id(E), []) for pb in module
            if not model.is_exempt(pa, pb) and parts_overlap(pa, pb)]
