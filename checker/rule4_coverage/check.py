"""Rule 4, Covers the robot's reach: at least 95 percent of the robot's end effector positions
and orientations, counting only poses free of the device's own collisions.

The definition, every tolerance and sample count with its reason, every failure reason and what
is information only: README.md in this directory. The audit findings this rule must cover:
CHECKLIST.md.

Entry point: `check(arm)` -> checker.common.results.RuleResult. `arm` is a
checker.common.arm.LoadedArm (arm.model the device, arm.stops() its stop intervals,
arm.robot_collision() the robot's own collision model, arm.urdf, arm.entry). The constants
below are the agreed values (scorer-3's, tools/score_arm.py at df7949b); the reasons are the
names a FAIL or a NOT CHECKED must use.

STATUS: stub. EXO-613 step 1 ports scorer-3's coverage (class Workspace) here (README "Source in
scorer-3"). It is the slow rule: minutes to hours per arm.
"""
from ..common.results import RuleResult

RULE = 4
TITLE = "Covers the robot's reach"

# ---- the pass mark ----
RULE4_PASS = 0.95             # the owner's mark: 95 percent of position plus orientation
RULE4_MARKS = (0.90, 0.95, 0.99)   # information: the value against other marks

# ---- the measure C_pose_cf (README "Tolerances") ----
C_POSE_TOL_MM = 1.0           # a device flange pose within this of the target ...
C_POSE_TOL_DEG = 0.5          # ... and this (full relative rotation) covers it (EXO-549)
C_POSE_SAMPLES = 500          # targets per batch; batches are added until the 95 % Wilson
C_POSE_MAX = 4000             # interval of C_pose_cf clears the pass mark, or this many targets
C_POSE_Z = 1.96               # the interval's z
C_SEED = 5352                 # +1 device sample, +2 targets, +3 task region, +4 extra IK seeds
C_DEVICE_SAMPLES = 60000      # device shapes inside the stops and the URDF limits (IK seeds)
C_HASH_MM = 20.0              # hash cell of the device tool points (search only)
C_ROT_SCALE_MM = 100.0        # orientation error weighted as this many mm per rad
C_IK_SEEDS = 20               # damped least squares seeds per target (EXO-549: 20) ...
C_IK_ITERS = 40               # ... at this many steps
C_IK_SEEDS2 = 20              # further seeds for a target still open (twice on 7 joint arms) ...
C_IK_ITERS2 = 80              # ... at this many steps
C_CF_TRIES = 40               # distinct witnesses checked for device collisions per target
C_DEDUPE_DEG = 0.5            # witnesses this close (every joint) count once
C_REACH_STEP_DEG = 0.25       # each joint turned from home in these steps until its two bodies
                              # touch (that contact depends on this joint alone)
C_PATH_STEP_DEG = 5.0         # a path from home is checked every this many degrees ...
C_ROADMAP_TRIES = 3           # ... from home or from this many nearest reached shapes
# information measures (EXO-549)
C_POS_ROBOT_SAMPLES = 4000    # C_pos: robot shapes whose flange points make the voxels
C_POS_VOXEL_DIV = 40.0        # C_pos voxel edge = reach / this
C_POS_IK_SEEDS = 3            # C_pos: seeds for a voxel not yet reached
C_TASK_SAMPLES = 300          # C_task: robot shapes inside the task region, by rejection
C_TASK_MAX_DRAWS = 60000
TOOL_BOX_MM = (60.0, 80.0, 100.0)   # a gripper-sized box on the flange (Codex EXO-596), its
                                    # 60 x 80 face on the flange: the tool box share
# information: criteria v0's "nothing touches but the stops" sampled sweep
SINGLE_STEP_DEG = 2.0         # one joint alone
PAIR_STEP_DEG = 10.0          # neighbouring joints jointly, on a grid
RANDOM_POSES = 2000           # whole-arm poses
RANDOM_SEED = 535

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R4 no plan': 'no model of the plan',
    'R4 C_pose (collision-free) under 95 percent': 'C_pose_cf, the share of robot flange poses '
        'the device reaches free of its own collisions and from home, is under RULE4_PASS',
    'R4 the device collides with itself at home': 'home (URDF zero clamped into the stops) is '
        'in collision: no shape is reachable, C_pose_cf = 0',
    'R4 not scoreable: placeholder URDF limits': 'NOT CHECKED: the corpus says the URDF limits '
        'are placeholders, so the robot poses sampled are not the robot\'s (Koch v1.1, ARX L5)',
    'R4 not evaluated': 'the coverage could not be computed (a joint has an empty stop interval)',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('C_pose_cf', 'ci95_low', 'ci95_high', 'targets', 'home_in_collision',
           'unresolved_share')


def check(arm):
    """Rule 4 on one loaded arm. Stub until EXO-613 step 1: returns NOT IMPLEMENTED."""
    return RuleResult.not_implemented(RULE, TITLE, 'rule 4 is not implemented yet (EXO-613 '
                                      'step 1 ports it from scorer-3)')
