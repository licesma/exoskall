"""Rule 2c, gripper mount: a real body on the last joint's rotor holds the robot's tool flange.

    gripper_mount(arm)
        robot_flange               the robot's flange, from the URDF alone: its origin, the
                                   flange axis and its outward sense (checker.common.flange)
        mount_face                 the plan's end link: planned, placed on the last corpus
                                   joint's rotor by its measured frame, with a mount block
        mount_attached             the block is one body with the end link's pad
        mount_clear_of_its_module  the block does not run into the module it turns on
        face_holds_flange          position: the flange origin on the top face's plane, within
                                   the face's material (its convex hull: a central opening is
                                   allowed)
        face_along_flange          orientation: the face's outward normal is the robot's flange
                                   normal, outward (a face turned back into the arm fails)
        tool_side_free             no device part in front of the face along the flange normal
        flange_pattern             where the corpus names a bolt pattern (ISO 9409-1): the
                                   threaded holes and the locating pin hole drilled at their
                                   places (measured from the corpus pin direction), each
                                   threaded hole the bore its thread's insert needs, all in
                                   material; a blank face fails

Only the plan's geometry is judged: the end link's pad and mount pieces (`pieces_xy`, the solid
the model builds; the declared `outline_xy` is not read), its measured frame. `end_mount` and
the end link's `mount_link` are the planner's claims: recorded, never judged. The locating pin
hole is judged where the corpus gives the pin's direction (`flange_pin_direction`, read from the
maker drawings, EXO-822); elsewhere it is stated, not judged.
Source: score_arm.end_mount_check and end_link_mount (df7949b).
"""
import math
from collections import namedtuple

from ..common.boundary import boundary_dist, mount_pieces, union_boundary
from ..common.collision import Prim, prims_overlap
from ..common.flange import (flange_axis, flange_frame, flange_link, flange_normal,
                             flange_record_offsets, flange_source)
from ..common.geometry2d import point_in_poly, poly_area
from ..common.material import one_connected_body
from ..common.model import MALFORMED, envelope_hits
from ..common.transforms import IDENTITY, col, frame_along, mtv, mv, norm, sub
from ..common.validate import SAME_DIRECTION_TOL_RAD, finite, vector_problem
from . import iso9409
from .finding import Finding
from .geometry import convex_hull, line_angle

MOUNT_JOIN_OVERLAP_MM = 0.5    # the block and the pad share this much material, or a face
                               # (checker.common.material; rule 1's CONNECT_OVERLAP_MM)
FLANGE_ON_FACE_TOL_MM = 0.1    # the robot flange origin on the mount face's plane
FACE_ALONG_FLANGE_TOL_RAD = SAME_DIRECTION_TOL_RAD   # the face's outward normal along the robot's
                               # flange normal (common.validate; it was 1e-3 rad, EXO-845: stored
                               # faces lie within 4e-15 rad)
TOOL_PROBE_R_MM = 20.0         # the tool side of the face: a cylinder this wide ...
TOOL_PROBE_MM = 20.0           # ... and this long out of the face along the flange normal ...
TOOL_PROBE_OFFSET_MM = 0.1     # ... from this far off it, meets no device part at home
FLANGE_PATTERN_TOL_MM = 0.1    # each drilled hole and the pin hole at its place
PIN_HOLE_CLEARANCE_MM = 0.2    # the pin hole is the pin's diameter to this much over it
THREAD_HOLE_TOL_MM = 0.2       # a threaded hole's bore within this of the one its thread's
                               # insert needs (iso9409.THREAD_HOLE_D_MM), either side
                               # (provisional, as the bore)

Flange = namedtuple('Flange', 'link source R origin axis_name axis normal beyond_previous_mm')


def gripper_mount(arm):
    """2c: the plan's end link carries a mount block on the last rotor whose face holds the
    robot's flange in position and orientation, with the tool side free and, where the corpus
    names a bolt pattern, the pattern drilled."""
    found = Finding()
    flange = robot_flange(arm, found)
    face = mount_face(arm, found)
    if face is None:
        return found
    mount_attached(arm, face, found)
    mount_clear_of_its_module(arm, face, found)
    face_holds_flange(face, flange, found)
    face_along_flange(face, flange, found)
    tool_side_free(arm, flange, found)
    flange_pattern(arm, face, flange, found)
    return found


# ------------------------------------------------------------------------- the robot's flange

def robot_flange(arm, found):
    """The robot's tool flange at home, from the URDF and the corpus flange link (one
    definition for every rule and generator version), with what the planner claims beside it."""
    urdf, entry = arm.urdf, arm.entry
    R, origin = flange_frame(urdf, entry)
    normal, axis_name, beyond = flange_normal(urdf, entry)
    _name, axis = flange_axis(urdf, entry)
    flange = Flange(flange_link(urdf, entry), flange_source(urdf, entry), R, origin, axis_name,
                    axis, normal, beyond)
    found.information.update(
        flange_link=flange.link, flange_source=flange.source, flange_axis=axis_name,
        flange_normal=None if normal is None else list(normal),
        flange_beyond_previous_joint_mm=beyond,
        corpus_flange_record_off=flange_record_offsets(urdf, entry),
        planner_claim=planner_claim(arm, flange))
    return flange


def planner_claim(arm, flange):
    """What the planner says it mounted (`end_mount`, the end link's `mount_link`): recorded,
    never judged (checker.common.dump.CLAIM_FIELDS); a malformed claim is said, not raised."""
    em = arm.dump.get('end_mount')
    E = arm.dump.get('end_link')
    out = {'link': em.get('link') if isinstance(em, dict) else None,
           'mount_link': E.get('mount_link') if isinstance(E, dict) else None}
    t = em.get('t') if isinstance(em, dict) else None
    if t is not None:
        bad = vector_problem(t)
        out['off_robot_flange_mm'] = bad or norm(sub(tuple(float(v) for v in t), flange.origin))
    return out


# ---------------------------------------------------------------------------- the mount

class MountFace(object):
    """The end link's mount block, in the frame it is drawn in (the module it turns on, turned
    to the rotor position its frame_a sits in: checker.common.model.Model.record_frame, the
    module frame itself in position 0): its convex pieces
    (`pieces`, checker.common.boundary.mount_pieces: the model's solid), their union's
    boundary, the top face height `z` and its outward normal (module +z)."""

    def __init__(self, record, frame):
        self.record = record
        self.mount = record['mount']
        self.R, self.o = frame
        self.pieces = mount_pieces(self.mount)
        self.boundary = union_boundary(self.pieces)
        self.z = max(float(v) for v in self.mount['z'])
        self.normal = col(self.R, 2)

    def local(self, p):
        """A world point in the mount's frame."""
        return mtv(self.R, sub(p, self.o))

    def in_material(self, x, y, r=0.0):
        """Is the disc of radius r at (x, y) inside the face's material?"""
        return (any(point_in_poly((x, y), pc) for pc in self.pieces)
                and boundary_dist((x, y), self.boundary) >= r)

    def surrounds(self, x, y):
        """Is (x, y) within the face's outer extent (the convex hull of its material)?"""
        return point_in_poly((x, y), convex_hull([p for pc in self.pieces for p in pc]))


def mount_face(arm, found):
    """The mount face of the plan's end link on the last corpus joint's rotor, or None after
    failing why there is none: no end link (gen-v0, gen-v1), refused, malformed, placed on no
    rotor or another one, no mount block."""
    E, model = arm.dump.get('end_link'), arm.model
    last = len(arm.entry['arm_joints']) - 1
    placement = model.placement_of(E) if isinstance(E, dict) else None
    if not isinstance(E, dict):
        found.fail('R2c no end link', 'no end link: nothing on the last joint\'s rotor carries '
                   'the gripper%s' % ('' if not arm.dump.get('end_mount') else
                                      ' (the declared end_mount frame is not a body)'))
    elif E.get('status') != 'planned':
        found.fail('R2c end link refused', 'the planner refused the end link: %s'
                   % (E.get('reason') or 'no reason given'))
    elif placement == MALFORMED:
        found.fail('R2c end link malformed', 'the end link %s cannot be read: %s' % (
            E.get('name'), '; '.join(w for n, w in model.problems if n == E.get('name'))))
    elif model.end_link is not E or model.end_attach != last:
        where = ('module %s\'s rotor' % model.mods[model.end_attach].get('label')
                 if model.end_link is E else 'no rotor (%s)' % placement)
        found.fail('R2c end link not on the last rotor', 'the end link %s sits on %s, not on '
                   'the last joint\'s rotor' % (E.get('name'), where))
    elif block_problem(E.get('mount')):
        found.fail('R2c no mount block', 'the end link %s has no mount block: %s'
                   % (E.get('name'), block_problem(E.get('mount'))))
    else:
        face = MountFace(E, model.record_frame(E))
        found.information.update(face_z_mm=face.z, mount_pieces=len(face.pieces))
        return face
    return None


def block_problem(mount):
    """None when the mount record is a solid block (pieces of positive area, a z range of
    positive height), else what it lacks."""
    if not isinstance(mount, dict):
        return 'no mount record'
    if not any(abs(poly_area(pc)) > 0.0 for pc in mount_pieces(mount)):
        return 'no piece of positive area'
    z = mount.get('z')
    if vector_problem(z, 2) or not max(z) > min(z):
        return 'its z range %r is no positive height' % (z,)
    return None


def mount_attached(arm, face, found):
    """The block is one body with the end link's pad (checker.common.material
    .one_connected_body): every component holding mount material holds the pad too."""
    body = one_connected_body(arm.model, face.record, MOUNT_JOIN_OVERLAP_MM, ('pad', 'mount'))
    found.information['end_link_body'] = {'components': body.components,
                                          'missing': body.missing}
    loose = [c for c in body.components if 'mount' in c and 'pad' not in c]
    if body.missing or loose:
        found.fail('R2c mount not attached to its pad', 'the mount block of %s is not one body '
                   'with its pad: %s' % (face.record.get('name'), 'no %s material'
                                         % ' or '.join(body.missing) if body.missing else
                                         '%d separate piece groups' % len(loose)),
                   components=len(body.components))


def mount_clear_of_its_module(arm, face, found):
    """The block does not run into the module it turns on (its stator, actuator, joint stop;
    overlaps under the collision tolerance are not counted)."""
    model = arm.model
    mount = [p for part in model.link_parts.get(id(face.record), []) if part.role == 'mount'
             for p in part.prims]
    hit = sorted(set(part.name for part in model.module_parts(model.end_attach)
                     for q in part.prims for p in mount
                     if prims_overlap(p, IDENTITY, q, IDENTITY)))
    if hit:
        found.fail('R2c mount runs into its module', 'the mount block of %s runs into %s'
                   % (face.record.get('name'), ', '.join(hit)), parts=len(hit))


# --------------------------------------------------------------------- the face and the flange

def face_holds_flange(face, flange, found):
    """Position: the robot flange origin on the face's plane (within FLANGE_ON_FACE_TOL_MM,
    either side) and within the face's outer extent."""
    x, y, z = face.local(flange.origin)
    off = z - face.z
    found.numbers['mount_face_off_mm'] = off
    found.information.update(flange_in_module_mm=[x, y, z], flange_off_axis_mm=math.hypot(x, y))
    if abs(off) > FLANGE_ON_FACE_TOL_MM:
        found.fail('R2c flange off the mount face', 'the robot flange (%s) lies %.3f mm %s the '
                   'mount face' % (flange.link, abs(off), 'above' if off > 0 else 'below'),
                   off_mm=off, tol_mm=FLANGE_ON_FACE_TOL_MM)
    if not face.surrounds(x, y):
        found.fail('R2c flange outside the mount face', 'the robot flange lies %.3f mm off the '
                   'last axis, beyond the material of the mount face' % math.hypot(x, y),
                   off_axis_mm=math.hypot(x, y))


def face_along_flange(face, flange, found):
    """Orientation: the face's outward normal (module +z) is the robot's flange normal, pointing
    out of the arm. Where the URDF does not show the outward sense (the flange in the previous
    joint's plane) the line is still judged and the sense is NOT CHECKED."""
    if flange.normal is None:
        ang = line_angle(face.normal, flange.axis)
        found.cannot_judge('R2c flange outward sense unknown', 'the robot flange lies %.2f mm '
                           'from the previous joint along its %s axis: which way the tool '
                           'points out of the arm cannot be read' % (flange.beyond_previous_mm,
                                                                     flange.axis_name))
    else:
        ang = line_angle(face.normal, flange.normal, signed=True)
    found.numbers['mount_face_to_flange_deg'] = math.degrees(ang)
    if ang > FACE_ALONG_FLANGE_TOL_RAD:
        back = ang > math.pi / 2.0
        found.fail('R2c mount face not along the flange', 'the mount face points %s: its '
                   'outward normal is %.3f deg from the robot\'s flange normal (%s)%s'
                   % ('back into the arm' if back else 'askew', math.degrees(ang),
                      flange.axis_name, ' (the tool would enter its own block)' if back else ''),
                   angle_deg=math.degrees(ang),
                   tol_deg=math.degrees(FACE_ALONG_FLANGE_TOL_RAD))


def tool_side_free(arm, flange, found):
    """The tool side: a TOOL_PROBE_R_MM x TOOL_PROBE_MM cylinder from the flange along its
    outward normal, from TOOL_PROBE_OFFSET_MM off the face, meets no device part at home. Not
    run when the outward sense is unknown (stated)."""
    if flange.normal is None:
        found.not_covered.append('the tool side of the face: the flange\'s outward sense is '
                                 'unknown')
        return
    probe = Prim('cyl', (TOOL_PROBE_R_MM, TOOL_PROBE_OFFSET_MM,
                         TOOL_PROBE_OFFSET_MM + TOOL_PROBE_MM), frame_along(flange.normal),
                 flange.origin, erode=False)
    home = arm.model.body_T([0.0] * arm.model.n)
    hits = envelope_hits(arm.model, probe, IDENTITY, skip=set(), Ts=home)
    found.information['tool_side_hits'] = hits
    if hits:
        found.fail('R2c tool side not free', 'the tool side of the mount face is not free: %s '
                   'within %.0f mm of the face' % (', '.join(hits), TOOL_PROBE_MM),
                   parts=len(hits), probe_r_mm=TOOL_PROBE_R_MM, probe_mm=TOOL_PROBE_MM)


# --------------------------------------------------------------------------- the bolt pattern

def flange_pattern(arm, face, flange, found):
    """Where the corpus names the robot's flange pattern (iso9409.corpus_pattern), the plan
    drills it: the corpus's number of threaded holes and the locating pin hole, each within
    FLANGE_PATTERN_TOL_MM of its place round the flange origin (measured from the pin, as the
    maker drawings are), each threaded hole the bore its thread's insert needs, the pin hole of
    the pin's size, every hole wholly in the face's material. A blank face fails; a pin
    direction the corpus does not give is stated, not judged; holes where the corpus names no
    pattern are stated, not judged."""
    pat = iso9409.corpus_pattern(arm.entry)
    holes, pin = face.mount.get('holes') or [], face.mount.get('pin')
    if pat is None:
        found.not_covered.append('the bolt pattern: the corpus names none for this robot%s' % (
            '' if not (holes or pin) else ' (the plan drills %d holes%s, not judged)'
            % (len(holes), ' and a pin hole' if pin else '')))
        return
    if pat['unknown']:
        found.cannot_judge('R2c flange pattern unknown', 'the corpus flange pattern %s: %s'
                           % (pat['text'], pat['unknown']))
        return
    if not holes and not pin:
        found.fail('R2c flange pattern not drilled', 'the mount face is blank: the robot\'s '
                   'flange is %s, the gripper bolts on through %d holes and locates on its pin'
                   % (pat['text'], pat['n']))
        return
    x, y, _z = face.local(flange.origin)
    want_holes, want_pin = iso9409.places(pat, (x, y), pin_angle_deg(face, flange, pat))
    holes_at_pattern(want_holes, holes, pat, found)
    holes_sized(holes, pat, found)
    if pat['pin_direction'] is None:
        found.not_covered.append('the locating pin hole: the corpus gives no pin direction for '
                                 'this robot')
        holes_in_material(face, holes, found)
    else:
        pin_hole_at_its_place(want_pin, pin, pat, found)
        holes_in_material(face, holes + ([pin] if pin else []), found)


def pin_angle_deg(face, flange, pat):
    """The direction of the robot's locating pin on the face (deg in the face's xy frame): the
    corpus `flange_pin_direction`, in the flange link's frame, turned into the face's frame;
    without one, an axis of the flange frame in its plane (4 holes only, iso9409)."""
    if pat['pin_direction'] is not None:
        world = mv(flange.R, pat['pin_direction'])
    else:
        world = iso9409.in_plane_axis(flange.R, flange.axis_name)
    d = mtv(face.R, world)
    return math.degrees(math.atan2(d[1], d[0]))


def holes_at_pattern(want, holes, pat, found):
    """As many threaded holes as the corpus gives, each place with a hole within
    FLANGE_PATTERN_TOL_MM."""
    got = [h for h in (hole_xyr(h) for h in holes) if h is not None]
    offs = [min([math.hypot(g[0] - w[0], g[1] - w[1]) for g in got] or [None]) for w in want]
    worst = None if None in offs else max(offs)
    found.numbers['flange_hole_worst_off_mm'] = worst
    if len(holes) != pat['n'] or len(got) != len(holes) or worst is None or \
            worst > FLANGE_PATTERN_TOL_MM:
        found.fail('R2c flange holes not at the pattern', '%s calls for %d threaded holes: %d '
                   'drilled (%d readable), the worst place %s' % (
                       pat['text'], pat['n'], len(holes), len(got), 'has none' if worst is None
                       else '%.3f mm from one' % worst),
                   holes=len(holes), need=pat['n'], worst_off_mm=worst,
                   tol_mm=FLANGE_PATTERN_TOL_MM)


def holes_sized(holes, pat, found):
    """Every readable threaded hole is the bore its corpus thread's insert needs
    (iso9409.THREAD_HOLE_D_MM) within THREAD_HOLE_TOL_MM: a 0.02 mm bore at the right place
    takes no insert, and the gripper cannot be bolted on."""
    got = [h for h in (hole_xyr(h) for h in holes) if h is not None]
    if not got:
        return
    offs = [2.0 * h[2] - pat['hole_d'] for h in got]
    worst = max(offs, key=abs)
    found.numbers['flange_hole_d_off_mm'] = worst
    bad = [d for d in offs if abs(d) > THREAD_HOLE_TOL_MM]
    if bad:
        found.fail('R2c flange hole not the thread\'s size', '%d of %d threaded holes are not '
                   'the %.2f mm bore an %s insert needs (within %.2f): the worst is %.3f mm '
                   'across' % (len(bad), len(got), pat['hole_d'], pat['thread'],
                               THREAD_HOLE_TOL_MM, pat['hole_d'] + max(bad, key=abs)),
                   holes=len(bad), d_mm=pat['hole_d'] + worst, need_d_mm=pat['hole_d'],
                   tol_mm=THREAD_HOLE_TOL_MM)


def pin_hole_at_its_place(want, pin, pat, found):
    """The locating pin hole at the flange origin plus half the pitch circle along the corpus
    pin direction, within FLANGE_PATTERN_TOL_MM, of a diameter from the pin's to
    PIN_HOLE_CLEARANCE_MM over it."""
    got = hole_xyr(pin)
    off = None if got is None else math.hypot(got[0] - want[0], got[1] - want[1])
    found.numbers['pin_hole_off_mm'] = off
    if off is None or off > FLANGE_PATTERN_TOL_MM:
        found.fail('R2c pin hole not at its place', 'the locating pin hole of %s is %s (its place '
                   '(%.2f, %.2f), %.0f mm out along the corpus pin direction)'
                   % (pat['text'], 'missing' if got is None else '%.3f mm off its place' % off,
                      want[0], want[1], pat['pcd'] / 2.0),
                   off_mm=off, tol_mm=FLANGE_PATTERN_TOL_MM)
        return
    d = 2.0 * got[2]
    found.numbers['pin_hole_d_mm'] = d
    if not pat['pin_d'] <= d <= pat['pin_d'] + PIN_HOLE_CLEARANCE_MM:
        found.fail('R2c pin hole not the pin\'s size', 'the locating pin hole is %.3f mm across; '
                   'the robot\'s pin is %.1f mm (a hole of %.1f to %.1f mm takes it)'
                   % (d, pat['pin_d'], pat['pin_d'], pat['pin_d'] + PIN_HOLE_CLEARANCE_MM),
                   d_mm=d, pin_d_mm=pat['pin_d'], clearance_mm=PIN_HOLE_CLEARANCE_MM)


def holes_in_material(face, holes, found):
    """Every drilled hole wholly within the face's material (a hole in air holds no bolt and
    locates no pin)."""
    air = [h for h in (hole_xyr(h) for h in holes)
           if h is not None and not face.in_material(*h)]
    if air:
        found.fail('R2c flange hole not in material', '%d of %d flange holes are not wholly in '
                   'the mount face\'s material: %s' % (len(air), len(holes), ', '.join(
                       '(%.1f, %.1f) r %.2f' % h for h in air)), holes=len(air))


def hole_xyr(h):
    """(x, y, r) of a drilled hole record of finite numbers (r >= 0), else None."""
    if not isinstance(h, dict):
        return None
    v = [finite(h.get(k)) for k in ('x', 'y', 'r')]
    return None if None in v or v[2] < 0.0 else tuple(v)
