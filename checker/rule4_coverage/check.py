"""Rule 4, Covers the robot's reach: at least 95 percent of the robot's end effector positions
and orientations, counting only poses free of the device's own collisions.

The rule as code (`check`):
  0. can it be judged: a plan (else NOT CHECKED), every joint able to move (else FAIL);
  1. a valid home, free of the device's own collisions (else FAIL: nothing is reachable);
  2. draw the robot's target poses (targets.py);
  3. for each, find device shapes that reach it, each confirmed by the device's forward
     kinematics (search.py), free of collisions and reachable from home (reach.py,
     contacts.py);
  4. count, with a 95 % interval (estimate.py); PASS at RULE4_PASS or more. Placeholder URDF
     limits: the value is shown, NOT CHECKED.
Information beside the verdict (information.py), never in it: the stop-only bound, the tool box
share, the share lost to each pair of parts, C_conf, C_pos.

The definition, every constant with its reason, every reason code and what a PASS does not
cover: README.md in this directory. The audit findings it covers: CHECKLIST.md. Sample counts
and search effort are `Settings`; STORED is the agreed one (scorer-3's values, tools/score_arm.py
at df7949b), tests pass a smaller one. Cost at STORED: minutes to hours per arm.
"""
import collections

from ..common.results import FAIL, NOT_CHECKED, PASS, Reason, RuleResult
from .contacts import NO_CONTACTS, Contacts
from .device import Device
from .estimate import COVERED, PROVEN, UNRESOLVED, coverage
from .information import report, summary
from .reach import valid_home
from .targets import RobotTargets

RULE = 4
TITLE = "Covers the robot's reach"

# ---- the pass mark ----
RULE4_PASS = 0.95             # the owner's mark: 95 percent of position plus orientation
RULE4_MARKS = (0.90, 0.95, 0.99)   # information: the value against other marks

# ---- what covers a target (README "Exact definition") ----
C_POSE_TOL_MM = 1.0           # a device flange pose within this of the target ...
C_POSE_TOL_DEG = 0.5          # ... and this (full relative rotation) covers it (EXO-549)
PLACEHOLDER_WORD = 'placeholder'   # a corpus note with this word: the URDF limits are not real

# ---- the estimate ----
C_POSE_SAMPLES = 500          # targets per batch; batches are added until the 95 % Wilson
C_POSE_MAX = 4000             # interval of C_pose_cf clears the pass mark, or this many targets
C_POSE_Z = 1.96               # the interval's z
C_SEED = 5352                 # C_pos robot shapes; the other streams are numbered from it:
SEED_DEVICE = C_SEED + 1      # the device sample (IK seeds)
SEED_TARGETS = C_SEED + 2     # the targets
SEED_IK = C_SEED + 4          # the extra IK seeds (C_SEED + 3 was scorer-3's task region)

# ---- the witness search (search.py) ----
C_DEVICE_SAMPLES = 60000      # device shapes inside the intervals and the URDF limits (IK seeds)
C_HASH_MM = 20.0              # hash cell of the device flange points (search only)
C_ROT_SCALE_MM = 100.0        # orientation error weighted as this many mm per rad
C_IK_SEEDS = 20               # damped least squares seeds per target (EXO-549: 20) ...
C_IK_ITERS = 40               # ... at this many steps
C_IK_SEEDS2 = 20              # further seeds for a target still open (twice on 7 joint arms) ...
C_IK_ITERS2 = 80              # ... at this many steps
IK_DAMPING = 5.0              # damped least squares: lambda (mm-scaled residual)
IK_MAX_STEP_RAD = 0.3         # no joint moves more than this in one step
IK_EXIT_FRACTION = 0.5        # a solve stops once within this fraction of the pose tolerance
C_CF_TRIES = 40               # distinct witnesses checked for collisions per target
C_DEDUPE_DEG = 0.5            # witnesses this close (every joint) count once

# ---- reachable from home (reach.py, contacts.py) ----
REACH_STEP_DEG = 5.0          # a joint turned alone from home: each step's swept volume is
REACH_RESOLUTION_MM = 0.01    # tested, halved until its parts travel under this (exact to it)
C_PATH_STEP_DEG = 5.0         # a move from home is checked every this many degrees (sampled) ...
C_ROADMAP_TRIES = 3           # ... from home or from this many nearest reached shapes

# ---- information (information.py) ----
C_POS_ROBOT_SAMPLES = 4000    # C_pos: robot shapes whose flange points make the voxels
C_POS_VOXEL_DIV = 40.0        # C_pos voxel edge = reach / this
C_POS_IK_SEEDS = 3            # C_pos: seeds for a voxel not yet reached
TOOL_BOX_MM = (60.0, 80.0, 100.0)   # a gripper-sized box on the flange (Codex EXO-596), its
                                    # 60 x 80 face on the flange: the tool box share

Settings = collections.namedtuple('Settings', (
    'pose_tol_mm pose_tol_deg batch max_targets z seed_device seed_targets seed_ik seed_pos '
    'device_samples hash_mm rot_scale_mm ik_seeds ik_iters ik_seeds2 ik_iters2 ik_damping '
    'ik_max_step_rad ik_exit_fraction cf_tries dedupe_deg reach_step_deg reach_resolution_mm '
    'path_step_deg roadmap_tries pos_robot_samples pos_voxel_div pos_ik_seeds tool_box_mm'))

STORED = Settings(
    C_POSE_TOL_MM, C_POSE_TOL_DEG, C_POSE_SAMPLES, C_POSE_MAX, C_POSE_Z, SEED_DEVICE,
    SEED_TARGETS, SEED_IK, C_SEED, C_DEVICE_SAMPLES, C_HASH_MM, C_ROT_SCALE_MM, C_IK_SEEDS,
    C_IK_ITERS, C_IK_SEEDS2, C_IK_ITERS2, IK_DAMPING, IK_MAX_STEP_RAD, IK_EXIT_FRACTION,
    C_CF_TRIES, C_DEDUPE_DEG, REACH_STEP_DEG, REACH_RESOLUTION_MM, C_PATH_STEP_DEG,
    C_ROADMAP_TRIES, C_POS_ROBOT_SAMPLES, C_POS_VOXEL_DIV, C_POS_IK_SEEDS, TOOL_BOX_MM)

# a cheap run for tests: every step and branch, small counts (seconds, not minutes)
CHEAP_TARGETS = 24
CHEAP_DEVICE_SAMPLES = 1500
CHEAP_IK_SEEDS = 6
CHEAP_POS_SAMPLES = 60
CHEAP = STORED._replace(batch=CHEAP_TARGETS, max_targets=CHEAP_TARGETS,
                        device_samples=CHEAP_DEVICE_SAMPLES, ik_seeds=CHEAP_IK_SEEDS,
                        ik_seeds2=CHEAP_IK_SEEDS, pos_robot_samples=CHEAP_POS_SAMPLES)

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R4 no plan': 'NOT CHECKED: no model of the plan (no geometry, or a plan made for another '
        'URDF), so there is no device to measure',
    'R4 not evaluated': 'a joint cannot move: its stop blocks overlap at every reference, so '
        'the device has no travel there (FAIL, as scorer-3)',
    'R4 the device collides with itself at home': 'home is in collision: no shape is '
        'reachable, C_pose_cf = 0',
    'R4 C_pose (collision-free) under 95 percent': 'C_pose_cf, the share of robot flange poses '
        'the device reaches free of its own collisions and from home, is under RULE4_PASS',
    'R4 not scoreable: placeholder URDF limits': 'NOT CHECKED: the corpus says the URDF limits '
        'are placeholders, so the robot poses sampled are not the robot\'s (Koch v1.1, ARX L5); '
        'the value is shown',
}

# ---- numbers this rule reports (README "Numbers reported") ----
NUMBERS = ('C_pose_cf', 'ci95_low', 'ci95_high', 'targets', 'home_in_collision',
           'unresolved_share', 'targets_covered', 'targets_proven_not_covered',
           'targets_search_gave_up')

PASS_DOES_NOT_COVER = (
    'a sample, not a proof: a PASS means at most 5 percent of the sampled poses were lost (the '
    'interval says how sure), not that every pose is covered',
    'a target the search gives up on counts as not covered (C_pose_cf is a lower bound)',
    'a move from home is checked every C_PATH_STEP_DEG between bodies that are not neighbours: '
    'a thinner blockage there can be missed (one joint turning alone is followed exactly)',
    'other inverse kinematics branches of the robot are not drawn as targets (the robot shape '
    'is drawn; the device side searches many seeds)',
    'no table, environment, cables or tool in the verdict (the tool box is information)',
    'the plan\'s convex proxies, not CAD: overlaps under 0.1 mm are not counted')


def check(arm, settings=STORED):
    """Rule 4 on one loaded arm (module docstring); `settings` CHEAP for tests."""
    if arm.model is None:
        return _no_plan(arm)                                    # 0. a device to measure
    device = Device(arm)
    if device.jammed:
        return _no_travel(device)                               # 0. every joint can move
    targets = RobotTargets(arm)                                 # 2. the robot's flange poses
    home = valid_home(device, targets.limits)                   # 1. a valid home ...
    contacts = Contacts(arm.model, settings.path_step_deg, settings.reach_step_deg,
                        settings.reach_resolution_mm)
    stops_alone = coverage(device, targets, NO_CONTACTS, home, settings, RULE4_PASS)  # info
    met_at_home = contacts.at(home.q)                           # 1. ... free of collisions
    if met_at_home:
        return _home_in_collision(device, home, met_at_home, stops_alone)
    measured = coverage(device, targets, contacts, home, settings, RULE4_PASS)   # 3. and 4.
    return _verdict(arm, measured.tally, report(arm, device, targets, home, measured,
                                                stops_alone, settings, RULE4_PASS, C_POSE_Z))


def _numbers(tally=None, home_in_collision=False):
    if tally is None:
        return {'C_pose_cf': 0.0, 'ci95_low': 0.0, 'ci95_high': 0.0, 'targets': None,
                'home_in_collision': home_in_collision, 'unresolved_share': None,
                'targets_covered': 0, 'targets_proven_not_covered': None,
                'targets_search_gave_up': None}
    lo, hi = tally.interval(C_POSE_Z)
    n = float(tally.n or 1)
    return {'C_pose_cf': tally.share, 'ci95_low': lo, 'ci95_high': hi, 'targets': tally.n,
            'home_in_collision': False, 'unresolved_share': tally.counts[UNRESOLVED] / n,
            'targets_covered': tally.counts[COVERED],
            'targets_proven_not_covered': tally.counts[PROVEN],
            'targets_search_gave_up': tally.counts[UNRESOLVED]}


def _no_plan(arm):
    why = arm.urdf_mismatch or 'the dump has no geometry'
    return RuleResult(RULE, TITLE, NOT_CHECKED, [Reason('R4 no plan', why)],
                      not_checked=PASS_DOES_NOT_COVER)


def _no_travel(device):
    return RuleResult(RULE, TITLE, FAIL, [Reason(
        'R4 not evaluated', 'joint %s cannot move: its stop blocks overlap at every reference'
        % ', '.join(device.jammed), {'joints_without_travel': len(device.jammed)})],
        numbers=dict(_numbers(), C_pose_cf=None, ci95_low=None, ci95_high=None),
        not_checked=PASS_DOES_NOT_COVER, information={'joints_without_travel': device.jammed})


def _home_in_collision(device, home, pair, stop_only):
    return RuleResult(RULE, TITLE, FAIL, [Reason(
        'R4 the device collides with itself at home',
        'home %s is in collision (%s): no shape is reachable, C_pose_cf = 0'
        % ([round(v, 3) for v in home.q], pair), {'C_pose_cf': 0.0, 'pass_mark': RULE4_PASS})],
        numbers=_numbers(home_in_collision=True), not_checked=PASS_DOES_NOT_COVER,
        information={'home_deg': home.q, 'home_moved': home.moved, 'met_at_home': pair,
                     'stop_only_bound': summary(stop_only, RULE4_PASS, C_POSE_Z),
                     'flange_link': device.flange})


def _verdict(arm, tally, info):
    nums = _numbers(tally)
    info['at_marks'] = dict(('%.0f' % (100 * m), tally.passes(m)) for m in RULE4_MARKS)
    value = 'C_pose_cf %.3f (95 %% interval %.3f to %.3f) on %d targets' % (
        nums['C_pose_cf'], nums['ci95_low'], nums['ci95_high'], nums['targets'])
    if PLACEHOLDER_WORD in ' '.join(arm.entry.get('notes', [])).lower():
        return RuleResult(RULE, TITLE, NOT_CHECKED, [Reason(
            'R4 not scoreable: placeholder URDF limits', 'the corpus says the URDF limits are '
            'placeholders, so the poses sampled are not the robot\'s; ' + value, nums)],
            numbers=nums, not_checked=PASS_DOES_NOT_COVER, information=info)
    if tally.passes(RULE4_PASS):
        return RuleResult(RULE, TITLE, PASS, numbers=nums, not_checked=PASS_DOES_NOT_COVER,
                          information=info)
    return RuleResult(RULE, TITLE, FAIL, [Reason(
        'R4 C_pose (collision-free) under 95 percent', value + ', pass mark %.2f' % RULE4_PASS,
        dict(nums, pass_mark=RULE4_PASS))], numbers=nums, not_checked=PASS_DOES_NOT_COVER,
        information=info)
