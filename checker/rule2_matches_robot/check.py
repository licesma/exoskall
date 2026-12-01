"""Rule 2, Matches the robot: every joint axis, the encoder zero and the gripper mount match
the robot's URDF.

The definition, every tolerance with its reason, every failure reason and what is information
only: README.md in this directory. The audit findings this rule must cover: CHECKLIST.md.

Entry point: `check(arm)` -> checker.common.results.RuleResult. `arm` is a
checker.common.arm.LoadedArm (arm.dump, arm.urdf, arm.entry, arm.model, arm.stops()). The
constants below are the agreed values (scorer-3's, tools/score_arm.py at df7949b); the reasons
are the names a FAIL must use. The stop engagement threshold is shared with rule 3:
checker.common.stops.STOP_ENGAGE_MIN_MM.

STATUS: stub. EXO-613 step 1 ports scorer-3's rule 2 here (README "Source in scorer-3").
"""
from ..common.results import RuleResult

RULE = 2
TITLE = 'Matches the robot'

# ---- tolerances (README "Tolerances") ----
# 2a axes
AXIS_ANG_TOL_RAD = 1e-6       # module axis direction vs the URDF axis, at home
AXIS_POS_TOL_MM = 1e-3        # module origin off the URDF axis line, at home
FK_CHECK_POSES = 25           # random poses where the device's axes are re-compared ...
FK_CHECK_SEED = 536           # ... drawn with this seed (scorer-3 RANDOM_SEED + 1) ...
FK_TOL_FACTOR = 10.0          # ... within this many times the home tolerances
# 2c end mount
END_FACE_TOL_MM = 0.1         # the robot flange origin on the mount face plane
END_MOUNT_TOL_RAD = 1e-3      # the face's outward normal along the tool direction
TOOL_PROBE_R_MM = 20.0        # the tool side of the face: a cylinder this wide ...
TOOL_PROBE_MM = 20.0          # ... and this long out of the face ...
TOOL_PROBE_OFFSET_MM = 0.1    # ... starting this far off the face, free of every device part
END_MOUNT_TOL_MM = 0.1        # legacy `end_mount` body record: its flange frame vs the robot's
END_MOUNT_MATERIAL_MM = 1.0   # legacy record: the flange origin this close to the mount's body

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R2 no plan': 'no model of the plan (no plan, or a plan for another URDF)',
    'R2 axis off the URDF axis': '2a: a module on another joint, its axis off the URDF axis or '
        'its origin off the axis line at home, its dumped axis sign against its frame, or the '
        'posed device axes leaving the robot\'s at a random pose',
    'R2 encoder zero undefined (joint without a stop)': '2b: a joint with no physical zero '
        'reference: no stop on its rotor, a stop that does not engage, or stops that overlap '
        'inside the range so no contact angle exists',
    'R2 no end mount': '2c: no end mount on the last rotor that holds the robot flange: none '
        'planned, refused, off the last rotor, no mount block, flange off the face plane or '
        'outside the face, face not along the tool direction, tool side not free',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('axes_pass', 'encoder_pass', 'end_mount_pass', 'axes_worst_angle_rad',
           'axes_worst_off_line_mm', 'fk_worst_angle_rad', 'fk_worst_off_line_mm',
           'end_mount_face_off_mm', 'end_mount_face_to_tool_direction_deg')


def check(arm):
    """Rule 2 on one loaded arm. Stub until EXO-613 step 1: returns NOT IMPLEMENTED."""
    return RuleResult.not_implemented(RULE, TITLE, 'rule 2 is not implemented yet (EXO-613 '
                                      'step 1 ports it from scorer-3)')
