"""Nothing on a screw head: each head's volume against the solids of the whole arm.

The heads are the checker's own module (checker.common.module): a rotor M3 head fills its
counterbore, r 3.1 from the seat z 6 to the head top z 9 in the pad module's frame; an insert
M3 head, r 2.75 plus a clearance, hangs 3 mm under the plate's free face. Each head's volume
is a cylinder tested against the convex proxies of every part of the arm at the reference pose
(GJK, each part eroded by the checker's 0.1 mm overlap tolerance), not sampled (scorer-2 tested
only the top millimetre of a head: a plate 2 mm into it passed, Codex EXO-579).

What a head may touch: a rotor head sits in its own pad and fused top (the counterbore is cut
in them) and beside its own heads; where the link's own ribbon joins the pad, inside the pad
slab, the counterbore is cut through the ribbon too, so the own ribbon counts only above the
pad's face. Every other solid counts over the whole head: other links and modules, and the
link's own plate, stop block, insert heads and mount block (Codex R5-19: the link's own plate
grown round its head inside the pad slab passed scorer-3). An insert head may touch only the
plate it holds and its own heads.

The straight driver path above each head is reported, never judged (owner, EXO-529: an
L-shaped hex key is fine; scorer-3 failed it above the end link's screws).

Ported from scorer-3 (tools/score_arm.py at df7949b, `rule5`, the screw part).
"""
import math

from ..common.collision import Prim
from ..common.model import envelope_hits
from ..common.module import DOC_MODULE, DOC_PAD_FACE_Z, M3_HEAD_H, M3_HEAD_R
from ..common.transforms import xf

ROTOR = DOC_MODULE['rotor_holes']
INSERTS = DOC_MODULE['inserts']


def _at(frame, radius, deg):
    """A point of the circle `radius` at `deg` in a module frame, in world mm at home."""
    a = math.radians(deg)
    return xf(frame, (radius * math.cos(a), radius * math.sin(a), 0.0))


def _cylinder(frame, centre, r, z0, z1):
    """A probe cylinder about a screw axis (the frame's z through `centre`), z in that frame."""
    return Prim('cyl', (r, z0, z1), frame[0], centre, erode=False)


def _touching(part, probe, pose, skip):
    """Names of the arm's parts (not in `skip`) the probe meets at the pose."""
    model = part.model
    return envelope_hits(model, probe, pose[part.body], skip=skip, Ts=pose)


def rotor_screws(part):
    """[(screw name, its axis point at home)] of the four rotor pad M3 screws."""
    return [('rotor M3 %.0f deg' % a, _at(part.pad_frame, ROTOR['radius'], a))
            for a in ROTOR['angles_deg']]


def insert_screws(part):
    """[(screw name, its axis point at home)] of the three insert M3 screws (none for the end
    link)."""
    if part.plate is None:
        return []
    return [('insert M3 %.0f deg' % a, _at(part.plate.module_frame, INSERTS['radius'], a))
            for a in INSERTS['angles_deg']]


def covered_heads(part, pose, insert_clear_mm, flush_mm):
    """[{'screw', 'under': [part names]}] for every head of this part that meets a solid."""
    everything = set(p.name for p in part.model.parts)
    seats = part.proxy_names('pad', 'top', 'rotor_heads')
    own_ribbon = part.proxy_names('ribbon')
    out = []
    top = ROTOR['seat_z'] + M3_HEAD_H
    for screw, c in rotor_screws(part):
        head = _cylinder(part.pad_frame, c, ROTOR['cbore_r'], ROTOR['seat_z'], top)
        above = _cylinder(part.pad_frame, c, ROTOR['cbore_r'], DOC_PAD_FACE_Z + flush_mm, top)
        under = _touching(part, head, pose, seats | own_ribbon)
        under += _touching(part, above, pose, everything - own_ribbon)
        if under:
            out.append({'screw': screw, 'under': under})
    if part.plate is not None:
        free = min(part.plate.record['z'])
        own = part.proxy_names('plate', 'insert_heads')
        for screw, c in insert_screws(part):
            head = _cylinder(part.plate.module_frame, c, M3_HEAD_R + insert_clear_mm,
                             free - M3_HEAD_H, free - flush_mm)
            under = _touching(part, head, pose, own)
            if under:
                out.append({'screw': screw, 'under': under})
    return out


def blocked_driver_paths(part, pose, radius_mm, length_mm):
    """INFORMATION: [{'screw', 'under': [part names]}] for every screw whose straight driver
    path (a cylinder of `radius_mm` along the screw axis, from the head's outer end to
    `length_mm` from the seat face) meets a solid."""
    out = []
    seats = part.proxy_names('pad', 'top', 'rotor_heads')
    top = ROTOR['seat_z'] + M3_HEAD_H
    for screw, c in rotor_screws(part):
        path = _cylinder(part.pad_frame, c, radius_mm, top, DOC_PAD_FACE_Z + length_mm)
        under = _touching(part, path, pose, seats)
        if under:
            out.append({'screw': screw, 'under': under})
    if part.plate is not None:
        free = min(part.plate.record['z'])
        own = part.proxy_names('plate', 'insert_heads')
        for screw, c in insert_screws(part):
            path = _cylinder(part.plate.module_frame, c, radius_mm, free - length_mm,
                             free - M3_HEAD_H)
            under = _touching(part, path, pose, own)
            if under:
                out.append({'screw': screw, 'under': under})
    return out
