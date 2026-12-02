"""Rule 2, Matches the robot: every joint axis, the encoder zero and the gripper mount match
the robot's URDF.

    check(arm)                      no plan geometry: NOT CHECKED (rule 1 fails it)
        same_urdf(arm)              the plan was made for this URDF (else NOT CHECKED)
        documented_module(arm)      ... and for the documented module
        axes(arm)               2a  every module turns about its URDF joint's axis (axes.py)
        encoder_zero(arm)       2b  every joint has a physical zero reference (encoder_zero.py)
        gripper_mount(arm)      2c  a real body on the last rotor holds the robot's flange
                                    (gripper_mount.py)

Each part returns a Finding (finding.py): the named reasons it fails or cannot be judged, its
numbers, its information. The rule FAILS when a part fails, is NOT CHECKED when none fails and
one could not be judged, and PASSES otherwise. Each part's tolerances are named constants at
the top of its module. The definition, every constant and implementation choice with its
effect, every reason: README.md here; the audit findings the tests cover: CHECKLIST.md.
"""
from ..common.module import module_differences
from ..common.results import FAIL, NOT_CHECKED, PASS, Reason, RuleResult
from .axes import FK_CHECK_POSES, axes
from .encoder_zero import encoder_zero
from .finding import Finding
from .gripper_mount import gripper_mount

RULE = 2
TITLE = 'Matches the robot'
NO_PLAN = 'R2 not checked: no plan'


def check(arm, fk_poses=FK_CHECK_POSES):
    """Rule 2 on one loaded arm: PASS when the plan, made for this URDF and the documented
    module, has its axes (2a), encoder zeros (2b) and gripper mount (2c) matching the robot."""
    if not arm.has_plan:
        return no_plan(arm)
    return verdict_of(same_urdf=same_urdf(arm),
                      documented_module=documented_module(arm),
                      axes=axes(arm, fk_poses),
                      encoder_zero=encoder_zero(arm),
                      gripper_mount=gripper_mount(arm))


# ---- failure reasons (README "Failure reasons"); the code is what a card counts ----
REASONS = {
    NO_PLAN: 'NOT CHECKED: no plan geometry (no modules, a plan made for another URDF, '
        'modules that cannot be read): nothing to compare with the robot; rule 1 fails it',
    'R2 URDF not verified': 'NOT CHECKED: the dump does not show the plan was made for the '
        'URDF judged (no hash; common.arm.urdf_identity)',
    'R2 module is not the documented module': 'the dump\'s module record disagrees with the '
        'checker\'s module (exo-joint.md), which every measurement here assumes',
    # 2a
    'R2a joint without a module': 'a corpus joint has no module',
    'R2a module without a corpus joint': 'a module stands for no corpus joint',
    'R2a module names another joint': 'module i names a joint that is not corpus joint i',
    'R2a URDF joint does not turn': 'the URDF joint is absent, prismatic or fixed: no module '
        'turns like it',
    'R2a module frame is not a rotation': 'the module frame is no proper rotation (stretched, '
        'sheared, reflected, not numbers): its axis is not measured',
    'R2a axis not parallel to the URDF axis': 'the module z axis is more than AXIS_ANG_TOL_RAD '
        'off the URDF joint axis at home',
    'R2a axis off the URDF axis line': 'the module origin is more than AXIS_POS_TOL_MM off the '
        'URDF joint axis line at home (a slide along it is free)',
    'R2a axis sign against the frame': 'the declared encoder direction (`axis_sign`) is not '
        'exactly the sign measured from the module frame',
    'R2a posed axes leave the robot\'s': 'at a random pose the device\'s axes leave the robot\'s '
        'by more than FK_TOL_FACTOR times the home tolerances',
    # 2b
    'R2b no zero reference': 'a joint with no stop on its rotor (or no module) and no valid '
        'index notch',
    'R2b stop is not a solid': 'the stop block is no solid of positive volume (a half width, '
        'radial or axial extent of zero or less, not numbers)',
    'R2b stop not attached': 'the stop block is not on its part\'s pad (a gap over the flush '
        'tolerance, or under 1 mm2 of shared face)',
    'R2b stop does not engage': 'the stop overlaps the joint stop less than STOP_ENGAGE_MIN_MM '
        'radially or axially: it never meets it',
    'R2b stop has no contact angle': 'the two stop blocks overlap all the way round: no angle '
        'at which they meet',
    # 2c
    'R2c no end link': 'the plan has no end link: nothing on the last rotor carries the gripper '
        '(a declared frame is not a mount)',
    'R2c end link refused': 'the planner refused the end link',
    'R2c end link malformed': 'the end link record cannot be read (a field missing or not '
        'numbers)',
    'R2c end link not on the last rotor': 'the end link\'s measured frame places it on no '
        'rotor or on another joint\'s',
    'R2c no mount block': 'the end link has no mount block of solid pieces',
    'R2c mount not attached to its pad': 'the mount block is not one body with the end link\'s '
        'pad (an air gap, a piece apart)',
    'R2c mount runs into its module': 'the mount block enters the stator, actuator or joint '
        'stop of the module it turns on',
    'R2c flange off the mount face': 'the robot flange origin is more than '
        'FLANGE_ON_FACE_TOL_MM off the top face\'s plane',
    'R2c flange outside the mount face': 'the robot flange origin lies beyond the face\'s '
        'material (its convex hull)',
    'R2c mount face not along the flange': 'the face\'s outward normal is more than '
        'FACE_ALONG_FLANGE_TOL_RAD off the robot\'s outward flange normal (askew, or back into '
        'the arm)',
    'R2c tool side not free': 'a device part is in the TOOL_PROBE_R_MM x TOOL_PROBE_MM cylinder '
        'out of the face at home',
    'R2c flange pattern not drilled': 'the corpus names the robot\'s flange pattern and the '
        'mount face is blank',
    'R2c flange holes not at the pattern': 'the corpus count of threaded holes is not drilled, '
        'or one is more than FLANGE_PATTERN_TOL_MM off its place (measured from the pin)',
    'R2c flange hole not the thread\'s size': 'a threaded hole\'s bore is more than '
        'THREAD_HOLE_TOL_MM off the one its corpus thread\'s insert needs (THREAD_HOLE_D_MM)',
    'R2c flange hole not in material': 'a drilled flange hole (or the pin hole) is not wholly '
        'inside the face\'s material',
    'R2c pin hole not at its place': 'the corpus gives the robot\'s locating pin direction and '
        'the pin hole is missing or more than FLANGE_PATTERN_TOL_MM off its place',
    'R2c pin hole not the pin\'s size': 'the pin hole is narrower than the robot\'s pin or more '
        'than PIN_HOLE_CLEARANCE_MM wider',
    'R2c flange outward sense unknown': 'NOT CHECKED: the robot flange lies in the previous '
        'joint\'s plane, so which way the tool points cannot be read',
    'R2c flange pattern unknown': 'NOT CHECKED: the corpus pattern\'s pitch circle, bolt count '
        'or pin direction is not one the checker can place, or its thread not one it sizes '
        '(iso9409)',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('same_urdf_pass', 'documented_module_pass', 'axes_pass', 'encoder_zero_pass',
           'gripper_mount_pass', 'axes_worst_angle_rad', 'axes_worst_off_line_mm', 'fk_poses',
           'fk_worst_angle_rad', 'fk_worst_off_line_mm', 'joints_with_zero_reference',
           'joints', 'mount_face_off_mm', 'mount_face_to_flange_deg',
           'flange_hole_worst_off_mm', 'flange_hole_d_off_mm', 'pin_hole_off_mm',
           'pin_hole_d_mm')

# What every PASS leaves out (README "Not checked"); each part adds its own.
NOT_COVERED = (
    'plan level: the end link is judged as planned; whether the Fusion path builds it is not '
    'verified',
    'the encoder offset itself: 2b asks for a physical zero reference, the offset is read '
    'against it on the built arm',
)


def same_urdf(arm):
    """The dump shows the plan was made for the URDF it is judged against
    (checker.common.arm.urdf_identity); without that evidence the rule is NOT CHECKED."""
    found = Finding()
    if not arm.urdf_verified:
        found.cannot_judge('R2 URDF not verified', arm.urdf_identity_why)
    return found


def documented_module(arm):
    """The plan was made for the documented module (checker.common.module): the stops, pad and
    rotor face measured here are that module's. A dump that disagrees fails."""
    found = Finding()
    diffs = module_differences(arm.dump.get('module'))
    if diffs:
        found.fail('R2 module is not the documented module', 'the plan\'s module differs from '
                   'exo-joint.md in %d fields: %s' % (len(diffs), '; '.join(diffs[:4])),
                   fields=len(diffs))
    return found


def no_plan(arm):
    """NOT CHECKED: there is no plan geometry for this URDF, so nothing can be compared with
    the robot (rule 1 is the rule that fails a missing plan; rules 3 and 4 do the same)."""
    why = arm.urdf_mismatch or arm.model_problem or (
        'the dump holds no plan geometry (status %s)' % arm.dump.get('status'))
    return RuleResult(RULE, TITLE, NOT_CHECKED, [Reason(NO_PLAN, why)],
                      numbers=dict(('%s_pass' % p, False) for p in (
                          'same_urdf', 'documented_module', 'axes', 'encoder_zero',
                          'gripper_mount')))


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
