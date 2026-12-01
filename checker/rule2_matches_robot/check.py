"""Rule 2, Matches the robot: every joint axis, the encoder zero and the gripper mount match
the robot's URDF.

    check(arm)                      the rule, on a plan made for the documented module:
        axes(arm)               2a  every module turns about its URDF joint's axis
        encoder_zero(arm)       2b  every joint has a physical zero reference
        gripper_mount(arm)      2c  a real body on the last rotor holds the robot's tool flange

Each part returns a Finding: the named reasons it fails (none: it passes), its numbers and what
it reports as information. The definition, each constant's reason, each failure reason and what
a PASS does not cover: README.md here; the audit findings the tests cover: CHECKLIST.md.
"""
import math
from collections import namedtuple

from ..common.collision import Prim
from ..common.flange import TOOL_DIRECTION_MIN_MM, flange_link, flange_source, tool_direction
from ..common.geometry2d import point_in_poly
from ..common.joint_ranges import sweep_interval
from ..common.model import envelope_hits
from ..common.module import module_differences
from ..common.results import FAIL, NOT_CHECKED, PASS, Reason, RuleResult
from ..common.sampling import rng, uniform_vector
from ..common.stops import STOP_ENGAGE_MIN_MM, stop_of
from ..common.transforms import IDENTITY, col, dot, frame_along, mtv, mul, mv, norm, sub, xf
from . import iso9409

RULE = 2
TITLE = 'Matches the robot'

# ---- tolerances (README "Tolerances") ----
# 2a axes
AXIS_ANG_TOL_RAD = 1e-6        # a module's axis direction against its URDF joint axis, at home
AXIS_POS_TOL_MM = 1e-3         # a module's origin off its URDF joint's axis line, at home
FK_CHECK_POSES = 25            # random poses at which the posed axes are compared again ...
FK_CHECK_SEED = 536            # ... drawn with this seed (scorer-3's, so its numbers reproduce)
FK_TOL_FACTOR = 10.0           # ... within this many times the home tolerances
# 2c gripper mount
FLANGE_ON_FACE_TOL_MM = 0.1    # the robot flange origin on the mount face's plane
FACE_ALONG_TOOL_TOL_RAD = 1e-3  # the face's outward normal along the robot's tool direction
TOOL_PROBE_R_MM = 20.0         # the tool side of the face: a cylinder this wide ...
TOOL_PROBE_MM = 20.0           # ... and this long out of the face ...
TOOL_PROBE_OFFSET_MM = 0.1     # ... from this far off it, meets no device part at home
FLANGE_PATTERN_TOL_MM = 0.1    # each flange hole and the dowel pin at its ISO 9409-1 place

TURNING_JOINTS = ('revolute', 'continuous')   # the URDF joint types a module can match

# ---- failure reasons (README "Failure reasons"); the code is what a card counts ----
REASONS = {
    'R2 no plan': 'no model of the plan: no plan geometry, or a plan made for another URDF',
    'R2 module is not the documented module': 'the dump\'s module record disagrees with the '
        'checker\'s module (exo-joint.md), which every measurement here assumes',
    'R2a module not on its corpus joint': 'module i is not on corpus joint i (another joint '
        'named, a joint without a module, a module without a joint)',
    'R2a joint does not turn': 'the URDF joint is not revolute or continuous: no module turns '
        'like it',
    'R2a axis not parallel to the URDF axis': 'the module z axis is more than AXIS_ANG_TOL_RAD '
        'off the URDF joint axis at home',
    'R2a axis off the URDF axis line': 'the module origin is more than AXIS_POS_TOL_MM off the '
        'URDF joint axis line at home (a slide along it is free)',
    'R2a axis sign against the frame': 'the declared encoder direction (`axis_sign`) is not the '
        'one measured from the module frame',
    'R2a posed axes leave the robot\'s': 'at a random pose the device\'s axes leave the robot\'s '
        'by more than FK_TOL_FACTOR times the home tolerances',
    'R2b no zero reference': 'a joint with no stop on its rotor and no index notch on the '
        'planned part there',
    'R2b stop does not engage': 'the stop on the rotor overlaps the joint stop less than '
        'STOP_ENGAGE_MIN_MM radially or axially: it never meets it',
    'R2b stop has no contact angle': 'the two stop blocks overlap at every reference angle, so '
        'there is no URDF angle at which they meet',
    'R2c no end link': 'the plan has no end link: nothing on the last rotor carries the gripper '
        '(a declared frame is not a mount)',
    'R2c end link refused': 'the planner refused the end link',
    'R2c end link not on the last rotor': 'the end link\'s pad does not sit on the last '
        'joint\'s rotor',
    'R2c no mount block': 'the end link has no mount block: no face for the gripper',
    'R2c flange off the mount face': 'the robot flange origin is more than FLANGE_ON_FACE_TOL_MM '
        'off the mount face\'s plane',
    'R2c flange outside the mount face': 'the robot flange origin is not inside the face outline',
    'R2c mount face not along the tool': 'the face\'s outward normal is more than '
        'FACE_ALONG_TOOL_TOL_RAD off the tool direction (askew, or back into the arm)',
    'R2c tool side not free': 'a device part is in the TOOL_PROBE_R_MM x TOOL_PROBE_MM cylinder '
        'out of the face',
    'R2c flange holes not at the pattern': 'the plan drills the robot\'s flange pattern but a '
        'hole is missing or more than FLANGE_PATTERN_TOL_MM off its ISO 9409-1 place',
    'R2c dowel pin not at the pattern': 'the plan drills the robot\'s flange pattern but its '
        'dowel pin hole is missing or more than FLANGE_PATTERN_TOL_MM off its ISO place',
    # the rule cannot be judged (NOT CHECKED, never a pass):
    'R2c tool direction unknown': 'the robot flange lies within TOOL_DIRECTION_MIN_MM of the '
        'previous joint along the last axis, so which way the tool points cannot be read',
    'R2c flange pattern unknown': 'the plan drills a flange pattern the corpus names in a size '
        'the checker does not know (iso9409.ISO9409_1_SIZES)',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('documented_module_pass', 'axes_pass', 'encoder_zero_pass', 'gripper_mount_pass',
           'axes_worst_angle_rad', 'axes_worst_off_line_mm', 'fk_poses', 'fk_worst_angle_rad',
           'fk_worst_off_line_mm', 'joints_with_zero_reference', 'joints',
           'mount_face_off_mm', 'mount_face_to_tool_deg', 'flange_hole_worst_off_mm',
           'dowel_pin_off_mm')

# What a PASS does not cover (README "Not checked"); each part adds its own.
NOT_COVERED = (
    'plan level: the end link is judged as planned; the Fusion path does not draw it yet',
    'the encoder offset itself: 2b asks for a physical zero reference, the offset is read '
    'against it on the built arm',
)
FOUR_POSITIONS = ('the link goes on the rotor in any of its four M3 positions, 90 deg apart '
                  '(exo-joint.md, EXO-370): the zero must also be confirmed on the built arm')


def check(arm, fk_poses=FK_CHECK_POSES):
    """Rule 2 on one loaded arm: PASS when the plan is for the documented module and its axes
    (2a), encoder zeros (2b) and gripper mount (2c) match the robot's URDF."""
    if not arm.has_plan:
        return no_plan(arm)
    return verdict_of(documented_module=documented_module(arm),
                      axes=axes(arm, fk_poses),
                      encoder_zero=encoder_zero(arm),
                      gripper_mount=gripper_mount(arm))


class Finding(object):
    """What one part of rule 2 found: `failures` and `unjudged` (named Reasons), `numbers`,
    `information`, `not_covered` (what its pass does not cover)."""

    def __init__(self):
        self.failures, self.unjudged, self.not_covered = [], [], []
        self.numbers, self.information = {}, {}

    def fail(self, code, text, **numbers):
        self.failures.append(Reason(code, text, numbers))

    def cannot_judge(self, code, text, **numbers):
        self.unjudged.append(Reason(code, text, numbers))

    @property
    def passed(self):
        return not self.failures and not self.unjudged


def verdict_of(**parts):
    """The rule's result from its parts, in order: FAIL when one fails; NOT CHECKED when none
    fails and one could not be judged; else PASS."""
    reasons, numbers, information, not_covered = [], {}, {}, list(NOT_COVERED)
    for name, found in parts.items():
        reasons += found.failures + found.unjudged
        numbers['%s_pass' % name] = found.passed
        numbers.update(found.numbers)
        information[name] = found.information
        not_covered += found.not_covered
    information['pass_without_gripper_mount'] = all(
        found.passed for name, found in parts.items() if name != 'gripper_mount')
    if any(found.failures for found in parts.values()):
        verdict = FAIL
    else:
        verdict = NOT_CHECKED if reasons else PASS
    return RuleResult(RULE, TITLE, verdict, reasons, numbers, not_covered, information)


def no_plan(arm):
    """FAIL: there is no plan geometry for this URDF, so nothing can match the robot."""
    why = arm.urdf_mismatch or ('the dump holds no plan geometry (status %s)'
                                % arm.dump.get('status'))
    return RuleResult(RULE, TITLE, FAIL, [Reason('R2 no plan', why)],
                      numbers=dict(('%s_pass' % p, False) for p in (
                          'documented_module', 'axes', 'encoder_zero', 'gripper_mount')))


def documented_module(arm):
    """The plan was made for the documented module (checker.common.module): the stops, the pad
    and the rotor face measured below are that module's. A dump that disagrees fails."""
    found = Finding()
    diffs = module_differences(arm.dump.get('module'))
    if diffs:
        found.fail('R2 module is not the documented module', 'the plan\'s module differs from '
                   'exo-joint.md in %d fields: %s' % (len(diffs), '; '.join(diffs[:4])),
                   fields=len(diffs))
    return found


# ---------------------------------------------------------------------------------------------
# 2a axes

def axes(arm, fk_poses=FK_CHECK_POSES):
    """2a: every module's signed axis line is its URDF joint's axis. At home module i sits on
    corpus joint i, a turning joint; its z axis is parallel to the joint axis and its origin on
    the axis line (a slide along it is free); its declared sign (`axis_sign`, the encoder
    direction) is the sign measured from its frame. At random poses the device's axes, posed by
    its own product of exponentials, stay on the robot's, posed by the URDF."""
    found = Finding()
    names, mods = list(arm.entry['arm_joints']), arm.model.mods
    rows = []
    for i, jn in enumerate(names):
        if i >= len(mods):
            found.fail('R2a module not on its corpus joint', 'joint %s has no module' % jn)
            continue
        m, row = mods[i], home_axis(arm, i, jn)
        rows.append(row)
        if m['joint'] != jn:
            found.fail('R2a module not on its corpus joint', 'module %s sits on %s, the corpus '
                       'joint is %s' % (m['label'], m['joint'], jn))
        if arm.urdf.joints[jn]['type'] not in TURNING_JOINTS:
            found.fail('R2a joint does not turn', '%s is a %s joint: module %s turns'
                       % (jn, arm.urdf.joints[jn]['type'], m['label']))
        if row['angle_rad'] > AXIS_ANG_TOL_RAD:
            found.fail('R2a axis not parallel to the URDF axis', 'module %s axis is %.2e rad '
                       '(%.3f deg) off the axis of %s' % (m['label'], row['angle_rad'],
                                                          math.degrees(row['angle_rad']), jn),
                       angle_rad=row['angle_rad'], tol_rad=AXIS_ANG_TOL_RAD)
        if row['off_line_mm'] > AXIS_POS_TOL_MM:
            found.fail('R2a axis off the URDF axis line', 'module %s origin is %.4f mm off the '
                       'axis line of %s' % (m['label'], row['off_line_mm'], jn),
                       off_line_mm=row['off_line_mm'], tol_mm=AXIS_POS_TOL_MM)
        if row['axis_sign'] != int(m['axis_sign']):
            found.fail('R2a axis sign against the frame', 'module %s declares axis sign %+d, its '
                       'frame turns it %+d about %s' % (m['label'], m['axis_sign'],
                                                       row['axis_sign'], jn))
    for m in mods[len(names):]:
        found.fail('R2a module not on its corpus joint', 'module %s has no corpus joint'
                   % m['label'])
    if rows:
        found.numbers['axes_worst_angle_rad'] = max(r['angle_rad'] for r in rows)
        found.numbers['axes_worst_off_line_mm'] = max(r['off_line_mm'] for r in rows)
    found.information['modules'] = rows
    if len(mods) == len(names):
        posed_axes(arm, names, fk_poses, found)
    else:
        found.not_covered.append('the posed axes: the plan has %d modules for %d joints'
                                 % (len(mods), len(names)))
    return found


def home_axis(arm, i, jn):
    """Module i against URDF joint jn at home: the angle between the axes (rad, either sign),
    the origin's distance off the joint's axis line and its slide along it (mm), and the sign
    measured from the frame (+1: module z along the URDF axis). Source: score_arm.rule2."""
    T, ua = arm.urdf.joint_frame(jn, {})
    R, origin = arm.model.frames[i]
    z = col(R, 2)
    d = sub(origin, T[1])
    return {'module': arm.model.mods[i]['label'], 'joint': jn,
            'angle_rad': math.acos(max(-1.0, min(1.0, abs(dot(z, ua))))),
            'off_line_mm': norm(sub(d, mul(ua, dot(d, ua)))), 'slide_mm': dot(d, ua),
            'axis_sign': 1 if dot(z, ua) > 0 else -1}


def posed_axes(arm, names, poses, found):
    """The device's axes posed by its own product of exponentials (arm.model.body_T) against
    the robot's posed by the URDF, at `poses` random poses (each joint uniform in its swept
    URDF interval, common.joint_ranges): the worst angle and off-line distance, failed beyond
    FK_TOL_FACTOR times the home tolerances. Source: score_arm.rule2."""
    rnd = rng(FK_CHECK_SEED)
    box = [sweep_interval(arm.urdf.joints[jn])[:2] for jn in names]
    worst_a = worst_p = 0.0
    for _ in range(poses):
        q = [math.radians(v) for v in uniform_vector(rnd, box)]
        Ts, qd = arm.model.body_T(q), dict(zip(names, q))
        for i, jn in enumerate(names):
            T, ua = arm.urdf.joint_frame(jn, qd)
            a = mv(Ts[i][0], arm.model.axis[i])
            d = sub(xf(Ts[i], arm.model.points[i]), T[1])
            worst_a = max(worst_a, math.acos(max(-1.0, min(1.0, dot(a, ua)))))
            worst_p = max(worst_p, norm(sub(d, mul(ua, dot(d, ua)))))
    found.numbers.update(fk_poses=poses, fk_worst_angle_rad=worst_a, fk_worst_off_line_mm=worst_p)
    if worst_a > AXIS_ANG_TOL_RAD * FK_TOL_FACTOR or worst_p > AXIS_POS_TOL_MM * FK_TOL_FACTOR:
        found.fail('R2a posed axes leave the robot\'s', 'posed, the device\'s axes leave the '
                   'robot\'s by %.2e rad / %.4f mm (%d random poses)' % (worst_a, worst_p, poses),
                   angle_rad=worst_a, off_line_mm=worst_p,
                   tol_rad=AXIS_ANG_TOL_RAD * FK_TOL_FACTOR,
                   tol_mm=AXIS_POS_TOL_MM * FK_TOL_FACTOR)


# ---------------------------------------------------------------------------------------------
# 2b encoder zero

def encoder_zero(arm):
    """2b: every joint has a PHYSICAL zero reference in the plan, measured: a stop on its rotor
    that engages the joint stop (both overlaps at least common.stops.STOP_ENGAGE_MIN_MM) and
    meets it at a URDF angle; or, for a joint without a stop, an index notch on the planned
    part on its rotor. A stop record that does not engage is no reference. The stop rows are
    the shared ones (arm.stops()); they turn the link stop by the declared axis sign, which 2a
    holds to the measured one."""
    found = Finding()
    rows = []
    for i, st in enumerate(arm.stops()):
        row = {'module': st['module'], 'joint': st['joint'], 'sign': st['sign'],
               'engagement_mm': st['engagement_mm']}
        row['zero_reference'], problem = zero_reference(arm, i, st)
        if problem:
            code, text, numbers = problem
            found.fail(code, '%s (%s): %s' % (st['module'], st['joint'], text), **numbers)
            row['why'] = text
        rows.append(row)
    found.numbers['joints_with_zero_reference'] = sum(1 for r in rows if r['zero_reference'])
    found.numbers['joints'] = len(rows)
    found.information.update(joints=rows, four_rotor_positions=FOUR_POSITIONS)
    return found


def zero_reference(arm, i, st):
    """(what fixes joint i's zero, None), or (None, (code, why, numbers)) when nothing does:
    its stop, from the shared stop row `st`, or for a joint without a stop an index notch."""
    if st['stop_block'] is None:
        return index_notch(arm, i)
    if not st['engaged']:
        e = st['engagement_mm']
        return None, ('R2b stop does not engage', 'its stop on %s engages the joint stop %.2f mm '
                      'radially and %.2f mm axially (need %.1f each): no physical zero'
                      % (st['carrier'], e['radial'], e['axial'], STOP_ENGAGE_MIN_MM),
                      {'radial_mm': e['radial'], 'axial_mm': e['axial'],
                       'need_mm': STOP_ENGAGE_MIN_MM})
    if st['contacts_deg'] is None:
        return None, ('R2b stop has no contact angle', 'its stop blocks overlap at every '
                      'reference angle: no URDF angle where they meet', {})
    return 'the stop contact of %s at %+.3f deg' % (st['carrier'], st['contacts_deg'][0]), None


def index_notch(arm, i):
    """A joint without a stop: the index notch on the planned part on its rotor (gen-v3 end
    link `index`), as zero_reference returns it."""
    part, _no_stop = stop_of(arm.model, i)        # the part on this rotor, measured
    if part is None or part.get('status') != 'planned':
        why = ('nothing is planned on its rotor' if part is None else
               '%s, the part for its rotor, is refused' % part.get('name'))
        return None, ('R2b no zero reference', 'no stop and no index notch: %s' % why, {})
    notch = part.get('index')
    if not notch:
        return None, ('R2b no zero reference', 'no stop on its rotor and no index notch on %s'
                      % part['name'], {})
    return 'the index notch of %s at %+.1f deg (%s)' % (
        part['name'], float(notch.get('angle_deg', 0.0)), notch.get('kind', '')), None


# ---------------------------------------------------------------------------------------------
# 2c gripper mount

Flange = namedtuple('Flange', 'link source R origin')


def gripper_mount(arm):
    """2c: a real body on the last joint's rotor (the plan's end link with its mount block; a
    declared frame is not a mount) whose mount face holds the robot's tool flange: the flange
    origin on the face's plane and inside its outline, the face's outward normal along the tool
    direction (out of the arm), the tool side of the face free, and, where the plan drills the
    corpus flange pattern, every hole and the dowel pin at its ISO 9409-1 place."""
    found = Finding()
    flange = robot_flange(arm)
    found.information.update(flange_link=flange.link, flange_source=flange.source,
                             planner_claim=planner_claim(arm, flange))
    face = mount_face(arm, found)
    if face is None:
        return found
    face_holds_flange(face, flange, found)
    tool = face_points_out_of_the_arm(arm, face, found)
    if tool is not None:
        tool_side_free(arm, flange, tool, found)
        flange_pattern_drilled(arm, face, flange, tool, found)
    return found


def robot_flange(arm):
    """The robot's tool flange at home: common.flange.flange_link (the corpus flange_link, the
    tip link where it is null), one definition for every rule and generator version."""
    link = flange_link(arm.urdf, arm.entry)
    R, origin = arm.urdf.link_frame(link, {})
    return Flange(link, flange_source(arm.urdf, arm.entry), R, origin)


def planner_claim(arm, flange):
    """What the planner says it mounted (`end_mount`, the end link's mount_link): recorded,
    never judged (common.dump.CLAIM_FIELDS)."""
    em = arm.dump.get('end_mount') or {}
    E = arm.dump.get('end_link') or {}
    out = {'link': em.get('link'), 'mount_link': E.get('mount_link')}
    if em.get('t') is not None:
        out['off_robot_flange_mm'] = norm(sub(tuple(em['t']), flange.origin))
    return out


class MountFace(object):
    """The top face of the end link's mount block, in the frame of the module it sits on:
    height z, outline (the block's ring, else its convex pieces), outward normal (module +z)."""

    def __init__(self, frame, mount):
        self.R, self.o = frame
        self.mount = mount
        self.z = max(mount['z'])
        ring = [tuple(p) for p in mount.get('outline_xy') or []]
        self.outlines = [ring] if len(ring) >= 3 else [
            [tuple(p) for p in pc] for pc in mount['pieces_xy']]
        self.normal = col(self.R, 2)

    def local(self, p):
        """A world point in the module frame."""
        return mtv(self.R, sub(p, self.o))

    def contains(self, x, y):
        return any(point_in_poly((x, y), ring) for ring in self.outlines)


def mount_face(arm, found):
    """The mount face of the plan's end link on the last rotor, or None after failing why there
    is none: no end link planned (gen-v0, gen-v1), refused, on another rotor, no mount block."""
    E, model = arm.dump.get('end_link'), arm.model
    if not E:
        found.fail('R2c no end link', 'no end link: nothing on the last joint\'s rotor carries '
                   'the gripper%s' % ('' if not arm.dump.get('end_mount') else
                                      ' (the declared end_mount frame is not a body)'))
    elif E.get('status') != 'planned':
        found.fail('R2c end link refused', 'the planner refused the end link: %s'
                   % (E.get('reason') or 'no reason given'))
    elif model.end_link is None or model.end_attach != model.n - 1:
        where = ('no module rotor' if model.end_link is None else
                 'module %s\'s rotor' % model.mods[model.end_attach]['label'])
        found.fail('R2c end link not on the last rotor', 'the end link %s sits on %s, not on '
                   'the last joint\'s rotor' % (E.get('name'), where))
    elif not (E.get('mount') or {}).get('pieces_xy'):
        found.fail('R2c no mount block', 'the end link %s has no mount block: no face holds '
                   'the gripper' % E.get('name'))
    else:
        return MountFace(model.frames[model.end_attach], E['mount'])
    return None


def face_holds_flange(face, flange, found):
    """Position: the robot flange origin on the face's plane and inside its outline."""
    x, y, z = face.local(flange.origin)
    off = z - face.z
    found.numbers['mount_face_off_mm'] = off
    found.information.update(flange_in_module_mm=[x, y, z], face_z_mm=face.z,
                             flange_off_axis_mm=math.hypot(x, y))
    if abs(off) > FLANGE_ON_FACE_TOL_MM:
        found.fail('R2c flange off the mount face', 'the robot flange (%s) lies %.3f mm %s the '
                   'mount face' % (flange.link, abs(off), 'above' if off > 0 else 'below'),
                   off_mm=off, tol_mm=FLANGE_ON_FACE_TOL_MM)
    if not face.contains(x, y):
        found.fail('R2c flange outside the mount face', 'the robot flange lies %.3f mm off the '
                   'last axis, outside the mount face' % math.hypot(x, y),
                   off_axis_mm=math.hypot(x, y))


def face_points_out_of_the_arm(arm, face, found):
    """Orientation: the face's outward normal along the robot's tool direction (from the
    previous joint out to the flange along the last axis, common.flange.tool_direction).
    Returns the tool direction, or None when it cannot be read (the part is then not judged)."""
    tool, s_out = tool_direction(arm.urdf, arm.entry, arm.model)
    found.information.update(tool_direction=None if tool is None else list(tool),
                             flange_beyond_previous_joint_mm=s_out)
    if tool is None:
        found.cannot_judge('R2c tool direction unknown', 'the robot flange lies %.2f mm from '
                           'the previous joint along the last axis (under %.1f): which way the '
                           'tool points cannot be read' % (s_out, TOOL_DIRECTION_MIN_MM))
        return None
    ang = math.acos(max(-1.0, min(1.0, dot(face.normal, tool))))
    found.numbers['mount_face_to_tool_deg'] = math.degrees(ang)
    if ang > FACE_ALONG_TOOL_TOL_RAD:
        back = ang > math.pi / 2.0
        found.fail('R2c mount face not along the tool', 'the mount face points %s: its outward '
                   'normal is %.1f deg from the tool direction%s'
                   % ('back into the arm' if back else 'askew', math.degrees(ang),
                      ' (the tool would enter its own block)' if back else ''),
                   angle_deg=math.degrees(ang), tol_deg=math.degrees(FACE_ALONG_TOOL_TOL_RAD))
    return tool


def tool_side_free(arm, flange, tool, found):
    """The tool side of the face: a TOOL_PROBE_R_MM x TOOL_PROBE_MM cylinder out of the flange
    along the tool direction, from TOOL_PROBE_OFFSET_MM off the face, meets no device part at
    home."""
    probe = Prim('cyl', (TOOL_PROBE_R_MM, TOOL_PROBE_OFFSET_MM,
                         TOOL_PROBE_OFFSET_MM + TOOL_PROBE_MM), frame_along(tool), flange.origin,
                 erode=False)
    home = arm.model.body_T([0.0] * arm.model.n)
    hits = envelope_hits(arm.model, probe, IDENTITY, skip=set(), Ts=home)
    found.information['tool_side_hits'] = hits
    if hits:
        found.fail('R2c tool side not free', 'the tool side of the mount face is not free: %s '
                   'within %.0f mm of the face' % (', '.join(hits), TOOL_PROBE_MM),
                   parts=len(hits), probe_r_mm=TOOL_PROBE_R_MM, probe_mm=TOOL_PROBE_MM)


def flange_pattern_drilled(arm, face, flange, tool, found):
    """Where the plan drills the robot's flange pattern (gen-v3: the mount's holes and dowel
    pin), each at its ISO 9409-1 place round the flange origin, clocked by the flange's
    reference axis. A blank face is not judged (stated); holes where the corpus names no
    pattern are information."""
    holes, pin = face.mount.get('holes') or [], face.mount.get('pin')
    text = arm.entry.get('flange_pattern')
    if not holes and not pin:
        found.not_covered.append('the clocking of a blank mount face about the last axis%s' % (
            '; the robot\'s flange pattern (%s) is not drilled in the plan' % text if text
            else ''))
        return
    if not text:
        found.information['flange_holes'] = ('%d holes and %s dowel pin drilled; the corpus '
                                             'names no flange pattern for this robot'
                                             % (len(holes), 'a' if pin else 'no'))
        return
    pat = iso9409.pattern(text)
    if pat is None:
        found.cannot_judge('R2c flange pattern unknown', 'the corpus flange pattern %r is not '
                           'a size the checker knows' % text)
        return
    x, y, _z = face.local(flange.origin)
    ref = mtv(face.R, iso9409.reference_axis(flange.R, tool))
    want_holes, want_pin = iso9409.places(pat, (x, y), math.degrees(math.atan2(ref[1], ref[0])))
    offs = [nearest(p, holes) for p in want_holes]
    worst = None if None in offs else max(offs)
    found.numbers['flange_hole_worst_off_mm'] = worst
    if len(holes) != pat['n'] or worst is None or worst > FLANGE_PATTERN_TOL_MM:
        found.fail('R2c flange holes not at the pattern', '%s calls for %d holes: %d drilled, '
                   'the worst place %s' % (text, pat['n'], len(holes), 'has none' if worst is
                                           None else '%.3f mm from one' % worst),
                   holes=len(holes), need=pat['n'], worst_off_mm=worst,
                   tol_mm=FLANGE_PATTERN_TOL_MM)
    pin_off = nearest(want_pin, [pin] if pin else [])
    found.numbers['dowel_pin_off_mm'] = pin_off
    if pin_off is None or pin_off > FLANGE_PATTERN_TOL_MM:
        found.fail('R2c dowel pin not at the pattern', 'the dowel pin hole of %s is %s' % (
            text, 'missing' if pin_off is None else '%.3f mm off its ISO place' % pin_off),
                   off_mm=pin_off, tol_mm=FLANGE_PATTERN_TOL_MM)


def nearest(p, features):
    """Distance (mm) from p to the nearest feature centre ({'x', 'y'}), None without one."""
    return min([math.hypot(float(f['x']) - p[0], float(f['y']) - p[1]) for f in features] or
               [None])
