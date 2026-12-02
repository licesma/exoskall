"""Nothing on a screw head: each head's volume against the solids of the whole arm.

The heads are the checker's own module (checker.common.module): an M3 socket head is r 2.75 x
3.0 (ISO 4762). A rotor head sits in its counterbore from the seat z 6 to its top z 9 (pad
module frame); an insert head hangs 3 mm under the plate's free face. A head's volume is a
cylinder of the HEAD's radius tested by GJK against the convex proxies of every part of the
arm, each eroded by the checker's 0.1 mm overlap tolerance (Codex EXO-651: the counterbore's
r 3.1 reported a plate 0.15 mm clear of the head). What lies between the head and its
counterbore (r 3.1), or the clearance asked round an insert head, is reported, not judged.

Which solids count, by part identity (never by name; Codex EXO-651: renaming a part hid
eight hits): a rotor head sits in its own pad, fused top and beside its own heads; the
builder cuts the counterbore through every printed part of the link up to the pad's face, so
the link's own ribbon, plate, stop and mount count only above the pad face (what remains
after the cut); its own insert screws are bought parts and count over the whole head. An
insert head may touch only the plate it holds and its own insert heads.

An end link printed in two bodies (generator v5's cup, EXO-965) is assembled in stages: its
rotor screws are driven before the cup goes on, so the cup is not over them then (`later`);
the cup's own screws are driven from its face, through counterbores cut down to their seats
(the cup counts only above its face); the cup's pockets over the rotor heads are judged with
the cup (check.cup_screws).

A head covered by a part of its OWN rigid body (the device body it turns with) can never be
fitted: a failure. A head covered by a part of ANOTHER body at the reference pose is assembled
with the joints between the two turned: it fails only when no sampled angle of those joints
frees it (`freeing_angle`); otherwise the angle that frees it is reported (FANUC, Unitree Z1:
free 20 deg away, Fable EXO-683).

The straight driver path above each head is information (owner, EXO-529: an L-shaped hex key
is fine). Ported from scorer-3 (tools/score_arm.py at df7949b, `rule5`, the screw part).
"""
import math

from ..common.collision import Prim
from ..common.model import envelope_parts
from ..common.module import DOC_MODULE, DOC_PAD_FACE_Z, M3_HEAD_H, M3_HEAD_R
from ..common.transforms import xf
from .parts import CUP, pose

ROTOR = DOC_MODULE['rotor_holes']
INSERTS = DOC_MODULE['inserts']
OWN_SEATS = ('pad', 'top', 'rotor_heads')                # a rotor head sits in these
OWN_CUT = ('ribbon', 'plate', 'link_stop', 'mount', 'pad_ear', 'cup')   # printed, cut by the
                                                         # counterbore


class Screw(object):
    """One M3 screw of a part: `name`, `kind` ('rotor' or 'insert'), the module `frame` its
    axis is in, its axis point `at` (world, home), its head's z range in that frame, the z of
    the face it is driven from (`face_z`) and the side the driver comes from (`out`: +1 above
    a rotor head, -1 under an insert head)."""

    def __init__(self, name, kind, frame, at, head_z, face_z, out):
        self.name, self.kind, self.frame, self.at = name, kind, frame, at
        self.head_z, self.face_z, self.out = head_z, face_z, out

    def cylinder(self, r, z0, z1):
        """A probe cylinder about this screw's axis, z in its module frame."""
        return Prim('cyl', (r, z0, z1), self.frame[0], self.at, erode=False)


def _on_circle(frame, radius, deg):
    a = math.radians(deg)
    return xf(frame, (radius * math.cos(a), radius * math.sin(a), 0.0))


def screws(part, flush_mm):
    """The part's four rotor M3 screws and, for a link, its three insert M3 screws; a cup's
    own screws, driven from its face onto their seats (EXO-965)."""
    seat = ROTOR['seat_z']
    if part.piece == CUP:
        if part.cup is None:
            return []
        face = part.cup.z[1]
        return [Screw('cup %s at (%.1f, %.1f)' % (s.thread, s.x, s.y), 'cup', part.pad_frame,
                      xf(part.pad_frame, (s.x, s.y, 0.0)), (s.seat_z, s.seat_z + M3_HEAD_H),
                      face, 1) for s in part.cup.screws]
    out = [Screw('rotor M3 %.0f deg' % a, 'rotor', part.pad_frame,
                 _on_circle(part.pad_frame, ROTOR['radius'], a), (seat, seat + M3_HEAD_H),
                 DOC_PAD_FACE_Z, 1) for a in ROTOR['angles_deg']]
    if part.plate is not None:
        free = min(part.plate.record['z'])
        out += [Screw('insert M3 %.0f deg' % a, 'insert', part.plate.module_frame,
                      _on_circle(part.plate.module_frame, INSERTS['radius'], a),
                      (free - M3_HEAD_H, free - flush_mm), free, -1)
                for a in INSERTS['angles_deg']]
    return out


def solids_on(part, screw, radius, transforms, flush_mm):
    """The parts in this screw's head volume of `radius` (the head itself, or its clearance)
    at these transforms, as the rule counts them (see the module docstring): the head's
    cylinder, fixed to the part's body, against the model's parts by identity
    (checker.common.model.envelope_parts)."""
    z0, z1 = screw.head_z
    model, T = part.model, transforms[part.body]
    if screw.kind == 'insert':
        return envelope_parts(model, screw.cylinder(radius, z0, z1), T, transforms,
                              exclude=part.proxies_of('plate', 'insert_heads'))
    cut = part.proxies_of(*OWN_CUT)
    hits = envelope_parts(model, screw.cylinder(radius, z0, z1), T, transforms,
                          exclude=part.proxies_of(*OWN_SEATS) + cut + part.later)
    above = screw.face_z + flush_mm
    if above < z1:
        hits += envelope_parts(model, screw.cylinder(radius, above, z1), T, transforms,
                               only=cut)
    return hits


def covered_heads(part, poses, flush_mm, step_deg):
    """[{'screw', 'under': [part names], 'own_body': [names], 'freed': {name: (joint, deg)}}]
    for every head of this part a solid meets at the reference pose; `own_body` are the
    solids of its own rigid body, `freed` the others' freeing angles (None: never freed)."""
    out = []
    for screw in screws(part, flush_mm):
        hits = solids_on(part, screw, M3_HEAD_R, poses.reference, flush_mm)
        if not hits:
            continue
        own = [q for q in hits if q.body == part.body]
        freed = dict((q.name, freeing_angle(part, screw, q, poses, flush_mm, step_deg))
                     for q in hits if q.body != part.body)
        out.append({'screw': screw.name, 'under': [q.name for q in hits],
                    'own_body': [q.name for q in own], 'freed': freed})
    return out


def freeing_angle(part, screw, other, poses, flush_mm, step_deg):
    """(joint, deg): the sampled angle nearest the reference pose, of a joint between the
    head's body and the covering part's body, that frees the head (each such joint alone,
    every `step_deg` of the range the device turns it, the others at the reference pose);
    None when none does."""
    lo, hi = sorted((part.body, other.body))
    for k in range(lo, hi):                    # joint k turns body k + 1 against body k
        ref = poses.reference_deg[k]
        for deg in sorted(poses.swept(k, step_deg), key=lambda a: abs(a - ref)):
            angles = list(poses.reference_deg)
            angles[k] = deg
            if other not in solids_on(part, screw, M3_HEAD_R, pose(part.model, angles),
                                      flush_mm):
                return (poses.joint_name(k), deg)
    return None


def clearance_contacts(part, poses, flush_mm, insert_clear_mm):
    """INFORMATION: [{'screw', 'within': [part names]}] for every screw with a solid inside its
    counterbore (r 3.1) or the clearance asked round an insert head, but not on the head."""
    out = []
    for screw in screws(part, flush_mm):
        r = ROTOR['cbore_r'] if screw.kind in ('rotor', 'cup') else M3_HEAD_R + insert_clear_mm
        head = set(id(q) for q in solids_on(part, screw, M3_HEAD_R, poses.reference, flush_mm))
        near = [q.name for q in solids_on(part, screw, r, poses.reference, flush_mm)
                if id(q) not in head]
        if near:
            out.append({'screw': screw.name, 'within': near})
    return out


def blocked_driver_paths(part, poses, radius_mm, length_mm, flush_mm):
    """INFORMATION: [{'screw', 'under': [part names]}] for every screw whose straight driver
    path (a cylinder of `radius_mm` along its axis, from the head's outer end out to
    `length_mm` from the face it is driven from) meets a solid."""
    out = []
    for screw in screws(part, flush_mm):
        if screw.kind in ('rotor', 'cup'):
            path = screw.cylinder(radius_mm, screw.head_z[1], screw.face_z + length_mm)
            exclude = part.proxies_of(*OWN_SEATS) + part.proxies_of('cup') + part.later
        else:
            path = screw.cylinder(radius_mm, screw.face_z - length_mm, screw.head_z[0])
            exclude = part.proxies_of('plate', 'insert_heads')
        under = envelope_parts(part.model, path, poses.reference[part.body], poses.reference,
                               exclude=exclude)
        if under:
            out.append({'screw': screw.name, 'under': [q.name for q in under]})
    return out
