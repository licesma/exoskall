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

A head covered by a part of its OWN rigid body (the device body it turns with) can never be
fitted: a failure. A head covered by a part of ANOTHER body at the reference pose is assembled
with the joints between the two turned: it fails only when no sampled angle of those joints
frees it (`freeing_angle`); otherwise the angle that frees it is reported (FANUC, Unitree Z1:
free 20 deg away, Fable EXO-683).

The straight driver path above each head is information (owner, EXO-529: an L-shaped hex key
is fine). Ported from scorer-3 (tools/score_arm.py at df7949b, `rule5`, the screw part).
"""
import math

from ..common.collision import Placed, Prim, gjk
from ..common.module import DOC_MODULE, DOC_PAD_FACE_Z, M3_HEAD_H, M3_HEAD_R
from ..common.transforms import norm, sub, xf
from .parts import pose

ROTOR = DOC_MODULE['rotor_holes']
INSERTS = DOC_MODULE['inserts']
OWN_SEATS = ('pad', 'top', 'rotor_heads')                # a rotor head sits in these
OWN_CUT = ('ribbon', 'plate', 'link_stop', 'mount')      # printed, cut by the counterbore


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
    """The part's four rotor M3 screws and, for a link, its three insert M3 screws."""
    seat = ROTOR['seat_z']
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


def touching(model, probe, body, transforms, exclude=(), only=None):
    """The parts of the arm the probe (fixed to `body`) meets at these body transforms: every
    part but those in `exclude` (by identity), or only those in `only`."""
    gone = set(id(p) for p in exclude)
    Tp = transforms[body]
    c = xf(Tp, probe.c)
    out = []
    for part in (model.parts if only is None else only):
        if id(part) in gone:
            continue
        T = transforms[part.body]
        if norm(sub(c, xf(T, part.c))) > probe.r + part.r:
            continue
        for p in part.prims:
            if norm(sub(c, xf(T, p.c))) > probe.r + p.r:
                continue
            if gjk(Placed(probe, Tp), Placed(p.ero if p.ero is not None else p, T)):
                out.append(part)
                break
    return out


def solids_on(part, screw, radius, transforms, flush_mm):
    """The parts in this screw's head volume of `radius` (the head itself, or its clearance)
    at these transforms, as the rule counts them (see the module docstring)."""
    z0, z1 = screw.head_z
    model = part.model
    if screw.kind == 'insert':
        return touching(model, screw.cylinder(radius, z0, z1), part.body, transforms,
                        exclude=part.proxies_of('plate', 'insert_heads'))
    cut = part.proxies_of(*OWN_CUT)
    hits = touching(model, screw.cylinder(radius, z0, z1), part.body, transforms,
                    exclude=part.proxies_of(*OWN_SEATS) + cut)
    above = screw.face_z + flush_mm
    if above < z1:
        hits += touching(model, screw.cylinder(radius, above, z1), part.body, transforms,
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
        r = ROTOR['cbore_r'] if screw.kind == 'rotor' else M3_HEAD_R + insert_clear_mm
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
        if screw.kind == 'rotor':
            path = screw.cylinder(radius_mm, screw.head_z[1], screw.face_z + length_mm)
            exclude = part.proxies_of(*OWN_SEATS)
        else:
            path = screw.cylinder(radius_mm, screw.face_z - length_mm, screw.head_z[0])
            exclude = part.proxies_of('plate', 'insert_heads')
        under = touching(part.model, path, part.body, poses.reference, exclude=exclude)
        if under:
            out.append({'screw': screw.name, 'under': [q.name for q in under]})
    return out
