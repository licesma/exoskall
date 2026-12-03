"""Rule 2c, gripper mount: a real body on the last joint's rotor reproduces the robot's tool
interface, where the robot's real gripper bolts on.

Owner, 2026-12-02 (EXO-988): the mount is generated, and its interface judged part by part,
only on an ISO 9409-1 flange (the corpus kind ISO_KIND: GENERATED); on any other interface the
face at the tool face's place and orientation, joined and free, is what is judged, and the
interface's parts are reported for a manual adapter (MANUAL, `manual_adapter`).

    gripper_mount(arm)
        robot_flange               the robot's flange, from the URDF alone: its origin, the
                                   flange axis and its outward sense (checker.common.flange)
        the robot's tool face      the corpus `tool_interface` face frame at home (EXO-917,
                                   tool_interface.py); the flange where the corpus records none
        mount_face                 the plan's end link: planned, placed on the last corpus
                                   joint's rotor by its measured frame, with a mount block
        mount_attached             the block is one body with the end link's pad; a second body
                                   (generator v5's cup) seated on the pad and its screws reaching
                                   their inserts
        mount_clear_of_its_module  the block does not run into the module it turns on
        face_holds_flange          position: the tool face's origin on the top face's plane,
                                   within the face's material (its convex hull: a central opening
                                   is allowed)
        face_along_flange          orientation: the face's outward normal is the tool face's
                                   normal, outward (a face turned back into the arm fails)
        tool_side_free             no device part in front of the face along its normal
        interface_parts            where the corpus records the interface, each part whose
                                   confidence it gives as high or medium, at the tool face frame:
                                   every recorded hole drilled at its place and sized for its
                                   thread's insert (or its recorded diameter), as deep as the
                                   robot's; radial holes into a hub; the locating pin hole; the
                                   register (a recess, or a boss of its size and shape); the
                                   face's diameter; a blank face where holes are recorded fails;
                                   a part of low or no confidence is NOT CHECKED

Only the plan's geometry is judged: the end link's pad and mount pieces (`pieces_xy`, the solid
the model builds; the declared outlines are compared by rule 5), its measured frame, the holes,
pin, pin holes and register it draws. `end_mount`, the end link's `mount_link` and the mount's
`face_frame` are the planner's claims: recorded, never judged.
Source: score_arm.end_mount_check and end_link_mount (df7949b); the interface EXO-965.
"""
import math
from collections import namedtuple

from shapely.geometry import Point, Polygon

from ..common import mount as M
from ..common.boundary import mount_pieces
from ..common.collision import Prim
from ..common.fasteners import INSERT_BORE_TOL_MM, insert_of
from ..common.flange import (flange_axis, flange_frame, flange_link, flange_normal,
                             flange_record_offsets, flange_source)
from ..common.collision import prims_overlap
from ..common.material import CONTACT_MIN_MM2, one_connected_body
from ..common.model import MALFORMED, envelope_hits
from ..common.transforms import IDENTITY, col, frame_along, mtv, norm, sub
from ..common.validate import SAME_DIRECTION_TOL_RAD, finite, vector_problem
from . import tool_interface as ti
from .finding import Finding
from .geometry import line_angle

MOUNT_JOIN_OVERLAP_MM = 0.5    # the block and the pad share this much material, or a face
                               # (checker.common.material; rule 1's CONNECT_OVERLAP_MM)
FLANGE_ON_FACE_TOL_MM = 0.1    # the robot's tool face origin on the mount face's plane
FACE_ALONG_FLANGE_TOL_RAD = SAME_DIRECTION_TOL_RAD   # the face's outward normal along the robot's
                               # tool face normal (common.validate; it was 1e-3 rad, EXO-845:
                               # stored faces lie within 4e-15 rad)
TOOL_PROBE_R_MM = 20.0         # the tool side of the face: a cylinder this wide ...
TOOL_PROBE_MM = 20.0           # ... and this long out of the face along its normal ...
TOOL_PROBE_OFFSET_MM = 0.1     # ... from this far off it, meets no device part at home
FLANGE_PATTERN_TOL_MM = 0.1    # each drilled hole, the pin hole and the register's centre at
                               # its place
THREAD_HOLE_TOL_MM = INSERT_BORE_TOL_MM   # a threaded hole's bore within this of its thread's
                               # insert bore (common.fasteners.INSERTS), either side (provisional)
DEPTH_TOL_MM = 1e-3            # a drilled depth this close under the robot's is as deep
ISO_KIND = 'iso9409_flange'    # the corpus tool_interface kind of an ISO 9409-1 flange: the one
                               # interface whose mount the plan generates and 2c judges in full
                               # (owner, 2026-12-02, EXO-988)
GENERATED = 'generated (ISO 9409-1)'   # the mount, on an ISO 9409-1 flange
MANUAL = 'manual adapter'      # the mount anywhere else: a face at the tool face's place and
                               # orientation, the adapter made by hand, case by case
MANUAL_FACE_MIN_MM2 = 1257.0   # PROPOSED, not judged (owner to confirm): a manual adapter's face
                               # at least a 40 mm disc's area, room for four M3 screws on the
                               # smallest ISO 9409-1 pitch circle (31.5 mm) with 2 mm rings
REGISTER_CUT_ARC_MAX_DEG = 120.0   # a register boss cut back round the holes it would cover
                               # (EXO-983) still centres the tool while no arc cut from its rim is
                               # wider than this: a circle is located in every direction by rim
                               # left on three arcs at most 120 deg apart (three-point location);
                               # a gap of 180 deg or more lets the tool slide into it. Owner to
                               # confirm

Flange = namedtuple('Flange', 'link source R origin axis_name axis normal beyond_previous_mm')


def gripper_mount(arm):
    """2c: the plan's end link carries a mount block on the last rotor whose face holds the
    robot's tool face in position and orientation, with the tool side free and, where the
    corpus records the robot's tool interface, that interface reproduced."""
    found = Finding()
    flange = robot_flange(arm, found)
    iface = ti.interface(arm.entry, arm.urdf)
    found.information['mount'] = mount_of(iface)
    target = tool_face(arm, iface, flange, found)
    face = mount_face(arm, found)
    if face is None:
        return found
    mount_attached(arm, face, found)
    mount_clear_of_its_module(arm, face, found)
    face_holds_flange(face, target, found)
    face_along_flange(face, target, found)
    tool_side_free(arm, target, found)
    interface_parts(arm, face, target, iface, found)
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


def tool_face(arm, iface, flange, found):
    """Where the robot's real tool bolts on: the corpus tool interface's face at home (EXO-917:
    on WidowX, ViperX and Z1 it is 43, 42.8 and 44 mm from the flange link's origin), else the
    flange (an arm whose corpus records no interface, or whose face frame cannot be read:
    NOT CHECKED, named)."""
    if iface is None:
        found.information['tool_face'] = 'the flange: the corpus records no tool interface'
        return flange
    if iface.face is None:
        found.cannot_judge('R2c tool interface part not known', 'the corpus tool interface\'s '
                           'face frame cannot be read (%s): the face is judged at the flange, '
                           'its parts are not' % iface.frame_why, part='frame')
        return flange
    face = iface.face
    claim = (arm.dump.get('end_link') or {}).get('mount', {}) if isinstance(
        arm.dump.get('end_link'), dict) else {}
    ff = claim.get('face_frame') if isinstance(claim, dict) else None
    off = None
    if isinstance(ff, dict) and not vector_problem(ff.get('t')):
        off = norm(sub(tuple(float(v) for v in ff['t']), face.origin))
    found.information['tool_face'] = {
        'link': face.link, 'kind': iface.kind, 'origin_mm': list(face.origin),
        'normal': list(face.normal), 'origin_in_link_mm': face.offset_mm,
        'off_flange_origin_mm': norm(sub(face.origin, flange.origin)),
        'planner_face_frame_off_mm': off}
    return face


def target_name(t):
    """How a reason names the frame the face must hold."""
    if isinstance(t, Flange):
        return 'the robot flange (%s)' % t.link
    return 'the robot\'s tool face (%s, the corpus tool interface)' % t.link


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
    (`pieces`, checker.common.boundary.mount_pieces: the model's solid), their union as one
    Shapely `solid` (checker.common.mount), the top face height `z`, the block's foot `z0` and
    its outward normal (module +z)."""

    def __init__(self, record, frame):
        self.record = record
        self.mount = record['mount']
        self.R, self.o = frame
        self.pieces = mount_pieces(self.mount)
        self.solid = M.solid(self.mount)
        self.z = max(float(v) for v in self.mount['z'])
        self.z0 = min(float(v) for v in self.mount['z'])
        self.normal = col(self.R, 2)

    def local(self, p):
        """A world point in the mount's frame."""
        return mtv(self.R, sub(p, self.o))

    def in_material(self, x, y, r=0.0):
        """Is the disc of radius r at (x, y) inside the face's material: in the union of its
        pieces (Shapely: a point on the seam of two pieces is in the solid, EXO-965) and at
        least r from its boundary?"""
        p = Point(x, y)
        return self.solid.covers(p) and self.solid.boundary.distance(p) >= r

    def surrounds(self, x, y):
        """Is (x, y) within the face's outer extent (the convex hull of its material)?"""
        return self.solid.convex_hull.covers(Point(x, y))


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
        found.information.update(face_z_mm=face.z, mount_pieces=len(face.pieces),
                                 mount_kind=M.kind(E.get('mount')))
        return face
    return None


def block_problem(mount):
    """None when the mount record is a solid block (pieces of positive area, a z range of
    positive height), else what it lacks."""
    if not isinstance(mount, dict):
        return 'no mount record'
    if not any(Polygon(pc).area > 0.0 for pc in mount_pieces(mount)):
        return 'no piece of positive area'
    z = mount.get('z')
    if vector_problem(z, 2) or not max(z) > min(z):
        return 'its z range %r is no positive height' % (z,)
    return None


def mount_attached(arm, face, found):
    """The block is one body with the end link's pad (checker.common.material
    .one_connected_body): every component holding mount material holds the pad too. A cup (a
    second printed body, EXO-965) is held instead: seated on the pad (a shared face of at
    least material.CONTACT_MIN_MM2) and every screw of its record reaching into its pad insert
    (checker.common.mount.screw_reach)."""
    if M.is_cup(face.record):
        cup_attached(arm, face, found)
        return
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


def cup_attached(arm, face, found):
    """A cup on its pad: seated and bolted (mount_attached)."""
    model, E = arm.model, face.record
    seat = M.cup_seat_mm2(model, E)
    cp, _problems = M.cup(E)
    reach = M.screw_reach(E, cp) if cp else []
    found.information['cup'] = {'seat_mm2': seat, 'screws': reach}
    why = []
    if seat < CONTACT_MIN_MM2:
        why.append('it shares %.3f mm2 of face with its pad (need %.1f)' % (seat, CONTACT_MIN_MM2))
    if not reach:
        why.append('no screw of its record holds it')
    short = [r for r in reach if r['engage_mm'] is None or r['engage_mm'] <= 0.0]
    gaps = [-r['engage_mm'] for r in short if r['engage_mm'] is not None]
    if short:
        why.append('%d of %d screws do not reach their pad inserts (%s)' % (
            len(short), len(reach), 'the worst ends %.1f mm above it' % max(gaps) if gaps else
            'no length, or no insert of its thread'))
    if why:
        found.fail('R2c mount not attached to its pad', 'the cup of %s is not held on its pad: %s'
                   % (E.get('name'), '; '.join(why)), screws=len(short))


def mount_clear_of_its_module(arm, face, found):
    """The block does not run into the module it turns on (its stator, actuator, joint stop,
    buttress; overlaps under the collision tolerance are not counted)."""
    model = arm.model
    mount = [p for part in model.link_parts.get(id(face.record), [])
             if part.role in ('mount', 'cup') for p in part.prims]
    hit = sorted(set(part.name for part in model.module_parts(model.end_attach)
                     for q in part.prims for p in mount
                     if prims_overlap(p, IDENTITY, q, IDENTITY)))
    if hit:
        found.fail('R2c mount runs into its module', 'the mount block of %s runs into %s'
                   % (face.record.get('name'), ', '.join(hit)), parts=len(hit))


# --------------------------------------------------------------------- the face and the flange

def face_holds_flange(face, flange, found):
    """Position: the robot's tool face origin on the face's plane (within FLANGE_ON_FACE_TOL_MM,
    either side) and within the face's outer extent."""
    x, y, z = face.local(flange.origin)
    off = z - face.z
    found.numbers['mount_face_off_mm'] = off
    found.information.update(flange_in_module_mm=[x, y, z], flange_off_axis_mm=math.hypot(x, y))
    if abs(off) > FLANGE_ON_FACE_TOL_MM:
        found.fail('R2c flange off the mount face', '%s lies %.3f mm %s the mount face'
                   % (target_name(flange), abs(off), 'above' if off > 0 else 'below'),
                   off_mm=off, tol_mm=FLANGE_ON_FACE_TOL_MM)
    if not face.surrounds(x, y):
        found.fail('R2c flange outside the mount face', '%s lies %.3f mm off the last axis, '
                   'beyond the material of the mount face' % (target_name(flange),
                                                              math.hypot(x, y)),
                   off_axis_mm=math.hypot(x, y))


def face_along_flange(face, flange, found):
    """Orientation: the face's outward normal (module +z) is the robot's tool face normal,
    pointing out of the arm. Where the URDF does not show the outward sense of a flange (the
    flange in the previous joint's plane) the line is still judged and the sense is NOT
    CHECKED; a corpus tool face states its own outward normal."""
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
                   'outward normal is %.3f deg from %s\'s normal (%s)%s'
                   % ('back into the arm' if back else 'askew', math.degrees(ang),
                      target_name(flange), flange.axis_name,
                      ' (the tool would enter its own block)' if back else ''),
                   angle_deg=math.degrees(ang),
                   tol_deg=math.degrees(FACE_ALONG_FLANGE_TOL_RAD))


def tool_side_free(arm, flange, found):
    """The tool side: a TOOL_PROBE_R_MM x TOOL_PROBE_MM cylinder from the tool face origin
    along its outward normal, from TOOL_PROBE_OFFSET_MM off the face, meets no device part at
    home, the register boss drawn on the face excepted (the tool engages it; the register is
    judged as such). Not run when the outward sense is unknown (stated)."""
    if flange.normal is None:
        found.not_covered.append('the tool side of the face: the flange\'s outward sense is '
                                 'unknown')
        return
    probe = Prim('cyl', (TOOL_PROBE_R_MM, TOOL_PROBE_OFFSET_MM,
                         TOOL_PROBE_OFFSET_MM + TOOL_PROBE_MM), frame_along(flange.normal),
                 flange.origin, erode=False)
    home = arm.model.body_T([0.0] * arm.model.n)
    boss = set(p for p in arm.model.parts if getattr(p, 'register', False))
    hits = envelope_hits(arm.model, probe, IDENTITY, skip=boss, Ts=home)
    found.information['tool_side_hits'] = hits
    if hits:
        found.fail('R2c tool side not free', 'the tool side of the mount face is not free: %s '
                   'within %.0f mm of the face' % (', '.join(hits), TOOL_PROBE_MM),
                   parts=len(hits), probe_r_mm=TOOL_PROBE_R_MM, probe_mm=TOOL_PROBE_MM)


# ------------------------------------------------------------------ the robot's tool interface

class Drilled(object):
    """What the plan drills in its mount face, in the face's own xy (the frame it is drawn in):
    `holes` (the threaded holes' insert bores, `mount.holes`, and the plain locating holes,
    `mount.pin_holes`, each (x, y, r, depth or None, record); radial ones apart, with z),
    `pin` (x, y, r) or None, `pin_depth`."""

    def __init__(self, mo):
        self.holes, self.radial, self.unreadable = [], [], 0
        for h in list(mo.get('holes') or []) + list(mo.get('pin_holes') or []):
            xyr = hole_xyr(h)
            if xyr is None:
                self.unreadable += 1
                continue
            rec = (xyr[0], xyr[1], xyr[2], finite(h.get('depth')), h)
            if h.get('axis') == 'radial':
                if finite(h.get('z')) is None:
                    self.unreadable += 1
                else:
                    self.radial.append(rec + (finite(h.get('z')),))
            else:
                self.holes.append(rec)
        self.pin = hole_xyr(mo.get('pin'))
        self.pin_depth = finite(mo.get('pin_depth'))

    def blank(self):
        return not self.holes and not self.radial and self.pin is None and not self.unreadable


def mount_of(iface):
    """GENERATED where the corpus tool interface is an ISO 9409-1 flange, else MANUAL."""
    return GENERATED if iface is not None and iface.kind == ISO_KIND else MANUAL


def interface_parts(arm, face, target, iface, found):
    """On an ISO 9409-1 flange (GENERATED): each part of the robot's tool interface judged at
    the tool face (module docstring). Anywhere else (MANUAL, owner 2026-12-02): the parts are
    reported, what the maker's interface is and what the plan drew (`manual_adapter`), never
    judged."""
    drilled = Drilled(face.mount)
    if mount_of(iface) == MANUAL:
        manual_adapter(arm, face, target, iface, drilled, found)
        return
    if iface is None:
        found.not_covered.append('the tool interface: the corpus records none for this robot%s'
                                 % ('' if drilled.blank() else ' (the plan drills %d holes%s, '
                                    'not judged)' % (len(drilled.holes) + len(drilled.radial),
                                                     ' and a pin hole' if drilled.pin else '')))
        return
    if iface.face is None or target is not iface.face:
        return                                         # named in tool_face
    disagree = ti.corpus_disagreements(arm.entry, iface)
    if disagree:
        found.cannot_judge('R2c corpus records disagree', 'the corpus flange_* fields disagree '
                           'with its tool_interface: %s' % '; '.join(disagree))
        return
    found.information['tool_interface_kind'] = iface.kind
    interface_parts_full(face, target, iface, drilled, found)


def manual_adapter(arm, face, target, iface, drilled, found):
    """The tool interface where the adapter is made by hand: the same parts measured as on an
    ISO flange, into found.information['manual_adapter'] (the maker's interface, what the plan
    drew, where it would not match, what the corpus does not know, the face's area against the
    PROPOSED MANUAL_FACE_MIN_MM2), never a failure or NOT CHECKED (owner, EXO-988)."""
    probe = Finding()
    if iface is not None and iface.face is not None and target is iface.face:
        interface_parts_full(face, target, iface, drilled, probe)
    reg = face.mount.get('register') if isinstance(face.mount.get('register'), dict) else None
    area = face.solid.area
    found.information['manual_adapter'] = {
        'maker_interface': None if iface is None else {
            'kind': iface.kind, 'summary': iface.record.get('summary'),
            'face_diameter_mm': iface.record.get('face_diameter_mm')},
        'plan_draws': {'holes': len(drilled.holes), 'radial_holes': len(drilled.radial),
                       'pin_hole': bool(drilled.pin),
                       'register': None if reg is None else dict(
                           (k, reg.get(k)) for k in ('kind', 'shape', 'd', 'r', 'depth')),
                       'face_area_mm2': area},
        'would_not_match': [r.text for r in probe.failures],
        'not_known': [r.text for r in probe.unjudged],
        'proposed_face_min_mm2': MANUAL_FACE_MIN_MM2,
        'face_meets_proposal': area >= MANUAL_FACE_MIN_MM2}
    found.numbers.update(probe.numbers)
    found.not_covered.append('the tool interface: a manual adapter (owner, 2026-12-02): %s, so '
                             'its holes, register, pin and face size are reported, not judged'
                             % ('the corpus records none for this robot' if iface is None else
                                'the robot\'s %s is not an ISO 9409-1 flange' % iface.kind))


def interface_parts_full(face, target, iface, drilled, found):
    """Each part of the tool interface judged at the tool face (no corpus disagreement)."""
    x0, y0, _z0 = face.local(target.origin)

    def at(x, y, z=0.0):
        return face.local(target.point(x, y, z))
    blank = interface_holes(face, iface, drilled, at, found)
    interface_pin(iface, drilled, at, found, blank)
    interface_register(face, iface, at, found)
    interface_face_size(face, iface, (x0, y0), found)
    holes_in_material(face, [(h[0], h[1], h[2]) for h in drilled.holes] +
                      ([drilled.pin] if drilled.pin else []), found)


def unknown(found, what, part):
    found.cannot_judge('R2c tool interface part not known', 'the robot\'s %s: %s'
                       % (what, part.why), part=what)


def interface_holes(face, iface, drilled, at, found):
    """Every hole the corpus records, drilled at its place (within FLANGE_PATTERN_TOL_MM) and
    sized: a threaded hole as its thread's insert bore (common.fasteners, within
    THREAD_HOLE_TOL_MM), a plain one as its recorded diameter (tool_interface.fit_range_mm),
    no shallower than the robot's (its recorded depth); a radial hole into the side of a hub at
    its place and height; no drilled hole where the robot has none. A face with no hole and no
    pin hole where the corpus records holes is blank (one failure; True returned)."""
    if not iface.holes.known:
        if iface.holes.record is None or iface.holes.record:
            unknown(found, 'holes', iface.holes)
        return False
    normal, radial = ti.normal_holes(iface.holes.record), ti.radial_holes(iface.holes.record)
    if not normal and not radial:
        return False                                  # the robot has no holes to reproduce
    if drilled.blank():
        pin = iface.pin.record if iface.pin.known and isinstance(iface.pin.record, dict) else {}
        found.fail('R2c flange pattern not drilled', 'the mount face is blank: the robot\'s '
                   'tool interface (%s) records %d holes%s%s' % (
                       iface.kind, len(normal) + len(radial),
                       ' (%d radial, into a hub)' % len(radial) if radial else '',
                       ' and its pin hole' if pin.get('kind') == 'hole' else ''),
                   holes=len(normal) + len(radial))
        return True
    used, offs, sizes, missing, shallow, unsized, deep_unknown = set(), [], [], [], [], [], 0
    for h in normal:
        want = at(float(h['x']), float(h['y']))
        k, off = nearest(drilled.holes, want)
        offs.append(off)
        if k is None or off > FLANGE_PATTERN_TOL_MM:
            missing.append((h, off))
            continue
        used.add(k)
        got = drilled.holes[k]
        size = hole_size(h, 2.0 * got[2])
        if size is None:
            unsized.append(h)
        else:
            sizes.append(size + (h, 2.0 * got[2]))
        depth = finite(h.get('depth_mm'))
        if depth is not None:
            if got[3] is None:
                deep_unknown += 1
            elif got[3] < depth - DEPTH_TOL_MM:
                shallow.append((h, got[3], depth))
    extra = [drilled.holes[k] for k in range(len(drilled.holes)) if k not in used]
    worst = None if None in offs else max(offs or [0.0])   # each place to its nearest hole
    found.numbers['flange_hole_worst_off_mm'] = worst
    if missing or extra or drilled.unreadable:
        found.fail('R2c flange holes not at the pattern', 'the robot\'s tool interface records '
                   '%d holes: %d drilled at their places (within %.2f mm), %d missing%s, %d '
                   'drilled where the robot has none%s' % (
                       len(normal), len(normal) - len(missing), FLANGE_PATTERN_TOL_MM,
                       len(missing), ' (the worst %s)' % (
                           'has no hole' if any(o is None for _h, o in missing) else
                           '%.3f mm from one' % max(o for _h, o in missing)) if missing else '',
                       len(extra), ', %d unreadable' % drilled.unreadable
                       if drilled.unreadable else ''),
                   holes=len(drilled.holes), need=len(normal), worst_off_mm=worst,
                   tol_mm=FLANGE_PATTERN_TOL_MM)
    if sizes:
        found.numbers['flange_hole_d_off_mm'] = max(sizes, key=lambda s: abs(s[0]))[0]
        bad = [s for s in sizes if not s[1]]
        if bad:
            _off, _ok, h, d = max(bad, key=lambda s: abs(s[0]))
            found.fail('R2c flange hole not the thread\'s size', '%d of %d holes are not their '
                       'size: the worst is %.3f mm across for %s' % (
                           len(bad), len(sizes), d, hole_need(h)),
                       holes=len(bad), d_mm=d, tol_mm=THREAD_HOLE_TOL_MM)
    if unsized:
        found.not_covered.append('the size of %d recorded holes: the corpus gives no thread '
                                 'the checker sizes and no diameter' % len(unsized))
    if shallow:
        h, got, want = min(shallow, key=lambda s: s[1] - s[2])
        found.fail('R2c hole shallower than the robot\'s', '%d holes are drilled shallower than '
                   'the robot\'s: the worst %.2f mm deep, the robot\'s %.2f (the tool\'s bolts '
                   'are sized for it)' % (len(shallow), got, want), holes=len(shallow),
                   depth_mm=got, need_mm=want)
    if deep_unknown:
        found.cannot_judge('R2c hole depth not given', '%d drilled holes give no depth where the '
                           'robot records one: a missing depth does not pass by absence '
                           '(EXO-1001)' % deep_unknown, holes=deep_unknown)
    radial_holes(radial, drilled, at, found)
    return False


def hole_size(h, d):
    """(drilled diameter d less the one the recorded hole h needs, whether d is within its
    range): a threaded hole needs its thread's insert bore (within THREAD_HOLE_TOL_MM), a plain
    one its recorded diameter and fit (tool_interface.fit_range_mm); None when the record gives
    neither a thread the checker sizes nor a diameter."""
    ins = insert_of(h.get('thread'))
    if ins is not None:
        need, lo, hi = ins.bore_mm, ins.bore_mm - THREAD_HOLE_TOL_MM, \
            ins.bore_mm + THREAD_HOLE_TOL_MM
    elif finite(h.get('diameter_mm')) is not None and not h.get('thread'):
        need = float(h['diameter_mm'])
        (lo, hi), _known = ti.fit_range_mm(need, h.get('fit'), True)
    else:
        return None
    return d - need, lo - 1e-9 <= d <= hi + 1e-9


def hole_need(h):
    ins = insert_of(h.get('thread'))
    if ins is not None:
        return 'the %.2f mm bore of an %s insert (within %.2f)' % (ins.bore_mm, h['thread'],
                                                                   THREAD_HOLE_TOL_MM)
    return 'the recorded %.2f mm hole' % float(h['diameter_mm'])


def nearest(holes, want):
    """(index, distance) of the drilled hole nearest a wanted place (x, y, ...), or (None,
    None)."""
    best = (None, None)
    for k, h in enumerate(holes):
        d = math.hypot(h[0] - want[0], h[1] - want[1])
        if best[1] is None or d < best[1]:
            best = (k, d)
    return best


def radial_holes(radial, drilled, at, found):
    """Each recorded radial hole (into the side of a hub, at x, y on its side and z along the
    normal) drilled at its place and height, within FLANGE_PATTERN_TOL_MM."""
    if not radial:
        return
    missing = []
    for h in radial:
        want = at(float(h['x']), float(h['y']), finite(h.get('z_mm')) or 0.0)
        offs = [math.sqrt((g[0] - want[0]) ** 2 + (g[1] - want[1]) ** 2 + (g[5] - want[2]) ** 2)
                for g in drilled.radial]
        if not offs or min(offs) > FLANGE_PATTERN_TOL_MM:
            missing.append(h)
    if missing:
        found.fail('R2c radial hole not drilled', '%d of the robot\'s %d radial holes (into the '
                   'side of its hub, %.1f mm behind the face) are not drilled at their places'
                   % (len(missing), len(radial), -(finite(missing[0].get('z_mm')) or 0.0)),
                   holes=len(missing))
    if any(not h.get('thread') for h in radial):
        found.not_covered.append('the size of the radial holes: the corpus gives no thread')


def interface_pin(iface, drilled, at, found, blank=False):
    """The locating pin hole the corpus records ({kind hole, x, y, diameter, fit, depth}):
    drilled at its place (FLANGE_PATTERN_TOL_MM), of its diameter and fit with the print
    allowance (tool_interface.fit_range_mm), no shallower than the robot's (`pin_depth`). A pin
    standing in the arm (kind pin) is drawn by no field of the dump: not reproduced."""
    if not iface.pin.known:
        unknown(found, 'pin', iface.pin)
        return
    rec = iface.pin.record if isinstance(iface.pin.record, dict) else {}
    if rec.get('kind') in (None, 'none'):
        if drilled.pin is not None:
            found.information['pin_hole_the_robot_has_none'] = list(drilled.pin)
        return
    if blank:
        return                                         # the blank face is named once
    if rec.get('kind') != 'hole':
        found.fail('R2c pin not drawn', 'the robot\'s interface has a %s standing in it: no field '
                   'of the dump draws one' % rec.get('kind'))
        return
    want = at(float(rec['x']), float(rec['y']))
    got = drilled.pin
    off = None if got is None else math.hypot(got[0] - want[0], got[1] - want[1])
    found.numbers['pin_hole_off_mm'] = off
    if off is None or off > FLANGE_PATTERN_TOL_MM:
        found.fail('R2c pin hole not at its place', 'the locating pin hole is %s (its place '
                   '(%.2f, %.2f), the corpus pin at (%s, %s) on the tool face)'
                   % ('missing' if got is None else '%.3f mm off its place' % off,
                      want[0], want[1], rec['x'], rec['y']),
                   off_mm=off, tol_mm=FLANGE_PATTERN_TOL_MM)
        return
    d = 2.0 * got[2]
    found.numbers['pin_hole_d_mm'] = d
    (lo, hi), _known = ti.fit_range_mm(float(rec['diameter_mm']), rec.get('fit'), True)
    if not lo - 1e-9 <= d <= hi + 1e-9:
        found.fail('R2c pin hole not the pin\'s size', 'the locating pin hole is %.3f mm across; '
                   'the robot\'s pin hole is %.1f mm %s (a hole of %.3f to %.3f mm takes the '
                   'tool\'s pin)' % (d, float(rec['diameter_mm']), rec.get('fit') or '', lo, hi),
                   d_mm=d, pin_d_mm=float(rec['diameter_mm']), lo_mm=lo, hi_mm=hi)
    depth = finite(rec.get('depth_mm'))
    if depth is not None and drilled.pin_depth is not None and \
            drilled.pin_depth < depth - DEPTH_TOL_MM:
        found.fail('R2c pin hole shallower than the robot\'s', 'the pin hole is %.2f mm deep, '
                   'the robot\'s %.2f' % (drilled.pin_depth, depth),
                   depth_mm=drilled.pin_depth, need_mm=depth)
    elif depth is not None and drilled.pin_depth is None:
        found.not_covered.append('the pin hole\'s depth: the dump gives none')


def interface_register(face, iface, at, found):
    """The register (module docstring of tool_interface): a recess, the hole the block leaves
    round the tool face's origin (a bore) or the pocket its `register` record cuts, of the
    recorded diameter and fit with the print allowance and at least the recorded depth; a boss
    standing proud of the face, drawn by the `register` record, of the recorded shape, size,
    height, standing on the face's material, its cut-outs each round a hole it would cover and
    no arc wider than REGISTER_CUT_ARC_MAX_DEG cut from its rim (EXO-983); a boss whose top is the face itself (the corpus
    face diameter is the boss's own), the block's outline of that size and shape."""
    if not iface.register.known:
        unknown(found, 'register', iface.register)
        return
    rec = iface.register.record if isinstance(iface.register.record, dict) else {}
    k, d = rec.get('kind'), finite(rec.get('diameter_mm'))
    if k in (None, 'none'):
        return
    depth = finite(rec.get('depth_mm')) or 0.0
    shape = rec.get('shape') or 'round'
    cx, cy, _cz = at(0.0, 0.0)
    if d is None:
        found.not_covered.append('the register: the corpus gives no diameter')
        return
    if k == 'recess':
        why = recess_problem(face, cx, cy, d, rec.get('fit'), depth, found)
    elif k == 'boss':
        outer = d / math.cos(math.radians(30.0)) if shape == 'hex' else d
        face_d = finite(iface.record.get('face_diameter_mm'))
        proud = face_d is None or face_d > outer + M.RECORD_AGREE_MM
        why = (boss_proud_problem(face, cx, cy, d, shape, rec.get('fit'), depth, found) if proud
               else boss_face_problem(face, cx, cy, d, shape, rec.get('fit'), depth, found))
    else:
        found.not_covered.append('the register: a kind %r the checker does not read' % (k,))
        return
    if why:
        found.fail('R2c register not reproduced', 'the robot\'s %s %s %g mm%s (%s %g mm): %s'
                   % (shape, k, d, ' ' + rec['fit'] if rec.get('fit') else '',
                      'depth' if k == 'recess' else 'height', depth, why), d_mm=d,
                   depth_mm=depth)


def recess_problem(face, cx, cy, d, fit, depth, found):
    """Why the block draws no recess of diameter d (fit, allowance) and depth round (cx, cy),
    or None."""
    (lo, hi), _known = ti.fit_range_mm(d, fit, True)
    hole = M.hole_at(face.solid, cx, cy)
    reg = face.mount.get('register') if isinstance(face.mount.get('register'), dict) else {}
    if hole is not None:
        got_d, got_depth, how = 2.0 * hole[0], face.z - face.z0, 'the bore through the block'
    elif reg.get('kind') == 'recess' and None not in (finite(reg.get('x')), finite(reg.get('y')),
                                                       finite(reg.get('r')),
                                                       finite(reg.get('depth'))):
        off = math.hypot(float(reg['x']) - cx, float(reg['y']) - cy)
        if off > FLANGE_PATTERN_TOL_MM:
            return 'the pocket the plan cuts is %.3f mm off the tool face\'s centre' % off
        if not face.solid.buffer(1e-6).contains(Point(float(reg['x']), float(reg['y']))):
            return 'the pocket the plan declares is not in the block\'s material'
        got_d, got_depth, how = 2.0 * float(reg['r']), float(reg['depth']), 'the pocket it cuts'
        got_depth = min(got_depth, face.z - face.z0)
    else:
        return 'the face has no recess round its centre'
    found.numbers['register_d_mm'] = got_d
    if not lo - 1e-9 <= got_d <= hi + 1e-9:
        return '%s is %.3f mm across (need %.3f to %.3f)' % (how, got_d, lo, hi)
    if got_depth < depth - DEPTH_TOL_MM:
        return '%s is %.2f mm deep' % (how, got_depth)
    return None


def boss_proud_problem(face, cx, cy, d, shape, fit, depth, found):
    """Why the plan draws no boss of this shape, size and height standing on the face round
    (cx, cy), or None (checker.common.mount.register_boss: the record's boss is drawn)."""
    boss = M.register_boss(face.mount, face.z)
    if boss is None:
        return 'the plan draws no boss on the face'
    found.numbers['register_d_mm'] = boss.d
    (lo, hi), _known = ti.fit_range_mm(d, fit, False)
    if boss.shape != shape:
        return 'the plan\'s boss is %s' % boss.shape
    off = math.hypot(boss.x - cx, boss.y - cy)
    if off > FLANGE_PATTERN_TOL_MM:
        return 'the plan\'s boss is %.3f mm off the tool face\'s centre' % off
    if not lo - 1e-9 <= boss.d <= hi + 1e-9:
        return 'the plan\'s boss is %.3f mm (need %.3f to %.3f)' % (boss.d, lo, hi)
    if boss.z1 - boss.z0 < depth - DEPTH_TOL_MM:
        return 'the plan\'s boss stands %.2f mm' % (boss.z1 - boss.z0)
    cuts = M.cut_problems(boss, M.face_holes(face.mount))
    if cuts:
        return 'the plan\'s boss: %s' % '; '.join(cuts)
    left, widest = M.rim_left(boss)
    found.information.update(register_cuts=len(boss.cuts), register_rim_left=left,
                             register_widest_cut_deg=widest)
    if widest > REGISTER_CUT_ARC_MAX_DEG:
        return ('its cut-outs take an arc of %.1f deg from the boss\'s rim (at most %g: the rim '
                'left must centre the tool)' % (widest, REGISTER_CUT_ARC_MAX_DEG))
    foot = M.boss_shape(boss)
    if not face.solid.convex_hull.buffer(M.RECORD_AGREE_MM).contains(foot):
        return 'the plan\'s boss stands partly off the face (beyond its material\'s extent)'
    return None


def boss_face_problem(face, cx, cy, d, shape, fit, depth, found):
    """Why the block is not itself the boss whose top is the tool face (its outline that boss's
    within the fit and the allowance, its height at least the boss's), or None."""
    (lo, hi), _known = ti.fit_range_mm(d, fit, False)
    polys = M._polygons(face.solid)
    if len(polys) != 1:
        return 'the block is %d bodies' % len(polys)
    ext = polys[0].exterior
    reach = M.reach_mm(face.solid, cx, cy)
    far = max(math.hypot(px - cx, py - cy) for px, py in ext.coords)
    found.numbers['register_d_mm'] = 2.0 * reach
    if shape == 'hex':
        dev = M.hex_deviation_mm(ext, cx, cy, d)
        if dev > ti.PRINT_ALLOWANCE_MM or not lo - 1e-9 <= 2.0 * reach <= hi + 1e-9:
            return ('the face\'s outline is %.3f mm off the nearest hexagon of %.3f mm across '
                    'flats (it reaches %.3f to %.3f mm from the centre)' % (dev, d, reach, far))
    elif 2.0 * reach < lo - 1e-9 or 2.0 * far > hi + 2.0 * M.RECORD_AGREE_MM:
        return ('the face is %.3f to %.3f mm across, not a boss of %.3f to %.3f'
                % (2.0 * reach, 2.0 * far, lo, hi))
    if face.z - face.z0 < depth - DEPTH_TOL_MM:
        return 'the block stands %.2f mm' % (face.z - face.z0)
    return None


def interface_face_size(face, iface, centre, found):
    """The face reaches at least the robot's face diameter round the tool face's centre (its
    convex hull's distance from the centre: checker.common.mount.reach_mm)."""
    if not iface.face_diameter.known:
        unknown(found, 'face diameter', iface.face_diameter)
        return
    reach = M.reach_mm(face.solid, centre[0], centre[1])
    found.numbers['face_reach_mm'] = reach
    want = iface.face_diameter.record / 2.0
    if reach < want - DEPTH_TOL_MM:
        found.fail('R2c face smaller than the robot\'s', 'the mount face reaches %.2f mm round '
                   'the tool face\'s centre; the robot\'s face is %.1f mm across (the tool bears '
                   'on it)' % (reach, iface.face_diameter.record), reach_mm=reach, need_mm=want)


def holes_in_material(face, holes, found):
    """Every drilled hole wholly within the face's material (a hole in air holds no bolt and
    locates no pin)."""
    air = [h for h in holes if h is not None and not face.in_material(*h)]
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
