"""Rule 4, Covers the robot's reach: at least 95 percent of the robot's end effector positions
and orientations, counting only poses free of the device's own collisions.

The rule as code (`check`), in this order:
  1. the plan can be measured: the plan made for this URDF, a model, no malformed field, one
     module per robot joint, every joint one the rule can turn and able to move;
  2. a valid home: the URDF zero, or the nearest collision-free shape inside the stops and the
     URDF limits (reach.py); none: FAIL;
  3. measure: draw the robot's target poses (targets.py); for each, a device shape confirmed by
     forward kinematics, inside the robot's URDF limits (search.py), free of the device's own
     collisions and reached from home by a certified move (contacts.py, reach.py), the rule's
     sentence per target in covered.py; count in batches with a 95 % interval (estimate.py);
  4. decide: PASS at PASS_MARK or more; FAIL only when the losses with a named cause alone keep
     the share under the mark; NOT CHECKED when search give-ups, a missing robot model, an
     empty target population or placeholder URDF limits decide it;
  5. information beside the verdict, never in it (information.py): the stop-only bound on the
     same targets, the tool box share, the share lost to each pair of parts, C_conf, C_pos,
     C_task.

The definition, every constant with its reason, every reason code and what a PASS does not
cover: README.md in this directory. The audit findings it covers: CHECKLIST.md. Sample counts
and search effort are `Settings`: STORED (scorer-3's values, tools/score_arm.py at df7949b) and
CHEAP (tests). Cost at STORED: minutes per arm, more where witnesses need long moves.
"""
import collections

from ..common import stops as S
from ..common.arm import URDF_MATCHES
from ..common.results import FAIL, NOT_CHECKED, PASS, Reason, RuleResult
from .contacts import Contacts
from .covered import COLLIDING, COVERED, PROVEN, UNRESOLVED, Covered
from .device import Device, jammed
from .estimate import PASS_SLACK, estimate
from .information import report
from .reach import Roadmap, find_home, travel_from_home, witness_box
from .search import WitnessSearch
from .targets import Robot

RULE = 4
TITLE = "Covers the robot's reach"

# ---- the pass mark ----
PASS_MARK = 0.95              # the owner's mark: 95 percent of position plus orientation
OTHER_MARKS = (0.90, 0.95, 0.99)   # information: the value against other marks

# ---- what covers a target ----
POSE_TOL_MM = 1.0             # a device flange pose within this of the target ...
POSE_TOL_DEG = 0.5            # ... and this (full relative rotation) covers it (EXO-549)

# ---- the estimate ----
BATCH_TARGETS = 500           # targets per batch; batches are added until the 95 % Wilson
MAX_TARGETS = 4000            # interval clears the pass mark, or this many targets
INTERVAL_Z = 1.96             # the interval's z
SEED_POS = 5352               # streams (scorer-3's numbers, so the same targets): C_pos shapes,
SEED_DEVICE = 5353            # the device sample (IK seeds),
SEED_TARGETS = 5354           # the targets,
SEED_IK = 5356                # the step-3 IK seeds,
SEED_HOME = 5357              # the directions searched for a free home (new)

# ---- the witness search (search.py) ----
DEVICE_SAMPLES = 60000        # device shapes in the witness box: the IK seed pool
HASH_MM = 20.0                # hash cell of the device flange points (search only)
ROT_SCALE_MM = 100.0          # orientation error weighted as this many mm per rad
IK_SEEDS = 20                 # damped least squares seeds per target (EXO-549: 20) ...
IK_ITERS = 40                 # ... at this many steps
IK_SEEDS_DEEP = 20            # further seeds for a target still open (twice on 7 joint arms) ...
IK_ITERS_DEEP = 80            # ... at this many steps (Codex EXO-579, Fable EXO-587)
IK_DAMPING = 5.0              # damped least squares: lambda (mm-scaled residual)
IK_MAX_STEP_RAD = 0.3         # no joint moves more than this in one step
IK_EXIT_FRACTION = 0.5        # a solve stops once within this fraction of the pose tolerance
WITNESS_TRIES = 40            # distinct witnesses tried per target (scorer-2 tried 6)
DEDUPE_DEG = 0.5              # witnesses this close (every joint) count once

# ---- reachable from home (reach.py, contacts.py) ----
RESOLUTION_MM = 0.01          # swept volumes are halved until their parts travel under this:
                              # every move and turn is exact to it
SWEEP_COARSE_MM = 60.0        # a segment whose parts travel more than this is tested with
                              # bounding spheres only, then halved (speed only: measured 2 to 3
                              # times faster than none on PiPER, CR5, YAM; same outcomes)
ROADMAP_TRIES = 3             # a witness is joined from home or from this many nearest ones
HOME_STEP_DEG = 2.0           # a free home is searched on rings this far apart ...
HOME_DIRECTIONS = 16          # ... this many seeded directions each ...
HOME_MAX_DEG = 180.0          # ... out to this distance from the URDF zero

# ---- information (information.py) ----
POS_ROBOT_SAMPLES = 4000      # C_pos: robot shapes whose flange points make the voxels
POS_VOXEL_DIV = 40.0          # C_pos voxel edge = reach / this
POS_IK_SEEDS = 3              # C_pos: seeds for a voxel not yet reached
TOOL_BOX_MM = (60.0, 80.0, 100.0)   # a gripper-sized box on the flange (Codex EXO-596), its
                                    # 60 x 80 face on the flange: the tool box share

Settings = collections.namedtuple('Settings', (
    'pose_tol_mm pose_tol_deg batch max_targets z seed_pos seed_device seed_targets seed_ik '
    'seed_home device_samples hash_mm rot_scale_mm ik_seeds ik_iters ik_seeds2 ik_iters2 '
    'ik_damping ik_max_step_rad ik_exit_fraction cf_tries dedupe_deg resolution_mm coarse_mm '
    'roadmap_tries home_step_deg home_directions home_max_deg pos_robot_samples pos_voxel_div '
    'pos_ik_seeds tool_box_mm marks'))

STORED = Settings(
    pose_tol_mm=POSE_TOL_MM, pose_tol_deg=POSE_TOL_DEG, batch=BATCH_TARGETS,
    max_targets=MAX_TARGETS, z=INTERVAL_Z, seed_pos=SEED_POS, seed_device=SEED_DEVICE,
    seed_targets=SEED_TARGETS, seed_ik=SEED_IK, seed_home=SEED_HOME,
    device_samples=DEVICE_SAMPLES, hash_mm=HASH_MM, rot_scale_mm=ROT_SCALE_MM,
    ik_seeds=IK_SEEDS, ik_iters=IK_ITERS, ik_seeds2=IK_SEEDS_DEEP, ik_iters2=IK_ITERS_DEEP,
    ik_damping=IK_DAMPING, ik_max_step_rad=IK_MAX_STEP_RAD, ik_exit_fraction=IK_EXIT_FRACTION,
    cf_tries=WITNESS_TRIES, dedupe_deg=DEDUPE_DEG, resolution_mm=RESOLUTION_MM,
    coarse_mm=SWEEP_COARSE_MM,
    roadmap_tries=ROADMAP_TRIES, home_step_deg=HOME_STEP_DEG, home_directions=HOME_DIRECTIONS,
    home_max_deg=HOME_MAX_DEG, pos_robot_samples=POS_ROBOT_SAMPLES,
    pos_voxel_div=POS_VOXEL_DIV, pos_ik_seeds=POS_IK_SEEDS, tool_box_mm=TOOL_BOX_MM,
    marks=OTHER_MARKS)

# a cheap run for tests: every step and branch, small counts (seconds, not minutes)
CHEAP_TARGETS = 24
CHEAP_DEVICE_SAMPLES = 1500
CHEAP_IK_SEEDS = 6
CHEAP_POS_SAMPLES = 60
CHEAP_HOME = (10.0, 8, 60.0)  # home rings: step deg, directions, out to deg
CHEAP = STORED._replace(batch=CHEAP_TARGETS, max_targets=CHEAP_TARGETS,
                        device_samples=CHEAP_DEVICE_SAMPLES, ik_seeds=CHEAP_IK_SEEDS,
                        ik_seeds2=CHEAP_IK_SEEDS, pos_robot_samples=CHEAP_POS_SAMPLES,
                        home_step_deg=CHEAP_HOME[0], home_directions=CHEAP_HOME[1],
                        home_max_deg=CHEAP_HOME[2])

# ---- reasons (README "Reasons"): FAIL, the value 0 ----
NO_MODULE = 'R4 a robot joint has no module'
JAMMED = 'R4 a joint cannot move'
OUTSIDE_LIMITS = 'R4 a joint\'s stops never meet its URDF limits'
NO_FREE_HOME = 'R4 the device collides with itself at home'
# ---- FAIL on the value ----
UNDER = 'R4 covered share under 95 percent'
# ---- NOT CHECKED ----
NOT_THIS_URDF = 'R4 not checked: the plan is not shown to be for this URDF'
NO_PLAN = 'R4 no plan'
UNMEASURABLE = 'R4 not checked: the plan has malformed fields'
EXTRA_MODULE = 'R4 not checked: a module is not a robot joint'
UNTURNABLE = 'R4 not checked: a joint the rule cannot turn'
NO_TARGET = 'R4 not checked: no target'
GAVE_UP = 'R4 not checked: the search gave up on the targets that decide it'
NO_ROBOT_MODEL = 'R4 not checked: no robot model to tell the poses the robot cannot take'
PLACEHOLDER = 'R4 not checked: placeholder URDF limits'

REASONS = {
    NO_MODULE: 'FAIL, 0: a corpus arm joint has no module (fewer modules than robot joints)',
    JAMMED: 'FAIL, 0: a joint whose stops overlap all the way round has no travel (engaged, '
        'or their solids overlapping under the engagement minimum)',
    OUTSIDE_LIMITS: 'FAIL, 0: a joint\'s stop interval never meets its URDF limits, so no '
        'device shape is one the robot can take',
    NO_FREE_HOME: 'FAIL, 0: the device collides at the URDF zero and at every shape tried '
        'near it (HOME_MAX_DEG): nothing is reachable',
    UNDER: 'FAIL: the covered share is under PASS_MARK even if every give-up were covered and, '
        'without a robot model, no colliding target were a pose the robot can take',
    NOT_THIS_URDF: 'NOT CHECKED: the dump does not show the plan was made for this URDF',
    NO_PLAN: 'NOT CHECKED: no model of the plan (no geometry, or modules that cannot be read)',
    UNMEASURABLE: 'NOT CHECKED: a frame, sign or record of the plan is malformed',
    EXTRA_MODULE: 'NOT CHECKED: more modules than robot joints',
    UNTURNABLE: 'NOT CHECKED: a joint that does not turn (prismatic), without URDF limits, or '
        'not in the URDF',
    NO_TARGET: 'NOT CHECKED: every draw was rejected (the robot hits itself everywhere)',
    GAVE_UP: 'NOT CHECKED: under the mark, but the targets the search gave up on would lift it',
    NO_ROBOT_MODEL: 'NOT CHECKED: under the mark, but without a robot model the '
        'colliding targets may be poses the robot cannot take either',
    PLACEHOLDER: 'NOT CHECKED: the corpus marks the URDF limits as placeholders; the value is '
        'shown',
}

# ---- numbers this rule reports (README "Numbers reported") ----
NUMBERS = ('covered_share', 'ci95_low', 'ci95_high', 'targets', 'home_in_collision',
           'home_moved_deg', 'home_moved_max_deg', 'unresolved_share', 'targets_covered',
           'targets_lost_to_a_cause', 'targets_proven_not_covered', 'targets_search_gave_up',
           'undecided_value')

PASS_DOES_NOT_COVER = (
    'a sample, not a proof: a PASS means at most 5 percent of the sampled poses were lost (the '
    'interval, nominal because the stopping is adaptive, says how sure), not that every pose '
    'is covered',
    'a target the search gives up on counts as not covered (the value is a lower bound)',
    'moves from home are straight in joint space from home or a few reached shapes: another '
    'route is not searched (a lower bound)',
    'without a robot model the targets include poses the robot cannot take',
    'the robot\'s flange is carried on the last module; the planned mount is rule 2\'s',
    'no table, environment, cables or tool in the verdict (the tool box is information)',
    'the plan\'s convex proxies, not CAD: overlaps under 0.1 mm, and contacts shorter than '
    'RESOLUTION_MM of travel, are not counted')

Measure = collections.namedtuple('Measure', 'tally travel search')


def check(arm, settings=STORED):
    """Rule 4 on one loaded arm (module docstring); `settings` CHEAP for tests."""
    s = settings
    stopped = validate_plan(arm)                                 # 1. the plan can be measured
    if stopped is not None:
        return stopped
    device, robot = Device(arm), Robot(arm)
    contacts = Contacts(arm.model, s.resolution_mm, s.coarse_mm)
    home = find_home(device, robot, contacts, s)                 # 2. a valid home
    if home.q is None:
        return _no_home(device, home)
    travel = travel_from_home(device, contacts, home)            # 3. measure
    search = WitnessSearch(device, witness_box(travel, robot, home), robot.in_limits, s)
    roadmap = Roadmap(contacts, home, search.box, s.roadmap_tries)
    covered = Covered(device, search, contacts, roadmap, travel, s)
    tally = estimate(robot, covered, s, PASS_MARK)
    result = decide(arm, robot, tally, s, home)                  # 4. decide
    add_information(result, arm, device, robot, home, Measure(tally, travel, search), s)
    return result                                                # 5. information added


# ------------------------------------------------------------------------------ 1. the plan

def validate_plan(arm):
    """None when the plan can be measured, else its RuleResult (step 1, in this order: the URDF,
    a model, one module per robot joint, no malformed field, no extra module, every joint able
    to move and one the rule can turn)."""
    if arm.urdf_identity != URDF_MATCHES:
        return _stop(NOT_CHECKED, NOT_THIS_URDF, arm.urdf_identity_why)
    if arm.model is None:
        return _stop(NOT_CHECKED, NO_PLAN, arm.model_problem or 'the dump holds no geometry')
    names, n = list(arm.entry['arm_joints']), arm.model.n
    if n < len(names):
        return _stop(FAIL, NO_MODULE, 'the plan has %d modules for %d robot joints: %s has no '
                     'module' % (n, len(names), ', '.join(names[n:])), zero=True)
    problems = arm.plan_problems()
    if problems:
        return _stop(NOT_CHECKED, UNMEASURABLE, '; '.join('%s: %s' % p for p in problems[:5]),
                     {'problems': len(problems)})
    if n > len(names):
        return _stop(NOT_CHECKED, EXTRA_MODULE, 'the plan has %d modules for %d robot joints'
                     % (n, len(names)))
    rows = arm.stops()
    stuck = [r for r in rows if jammed(r)]
    if stuck:
        return _stop(FAIL, JAMMED, 'the stops of %s overlap all the way round: no travel%s'
                     % (', '.join(r['joint'] for r in stuck), ''.join(
                         ' (%s: their solids overlap %.3f mm radially and %.3f mm axially at '
                         'every angle, under the %.1f mm engagement)'
                         % (r['joint'], r['engagement_mm']['radial'],
                            r['engagement_mm']['axial'], S.STOP_ENGAGE_MIN_MM)
                         for r in stuck if r['travel_state'] != S.BLOCKED)),
                     {'joints_without_travel': len(stuck)}, zero=True)
    odd = ['%s (%s)' % (r['joint'] or r['module'], r['travel_state']) for r in rows
           if r['travel_state'] in (S.NOT_A_CORPUS_JOINT, S.UNSUPPORTED_MOTION,
                                    S.LIMITS_UNKNOWN)]
    if odd:
        return _stop(NOT_CHECKED, UNTURNABLE, ', '.join(odd))
    return None


def _no_home(device, home):
    code = NO_FREE_HOME if home.met_at_zero else OUTSIDE_LIMITS
    return _stop(FAIL, code, home.why, zero=True, home=home.met_at_zero is not None,
                 information={'met_at_urdf_zero': home.met_at_zero,
                              'touching_at_urdf_zero': home.touching_at_zero,
                              'flange_link': device.flange})


def _stop(verdict, code, text, numbers=None, zero=False, home=False, information=None):
    """The result of a step that stops the rule: one reason; the value 0 when `zero`."""
    nums = dict((k, None) for k in NUMBERS)
    nums['home_in_collision'] = home
    if zero:
        nums.update(covered_share=0.0, ci95_low=0.0, ci95_high=0.0)
    return RuleResult(RULE, TITLE, verdict, [Reason(code, text, dict(numbers or {}, **(
        {'covered_share': 0.0} if zero else {})))], numbers=nums,
        not_checked=PASS_DOES_NOT_COVER, information=information)


# ------------------------------------------------------------------------------ 4. decide

def numbers(tally, robot, s, home=None):
    """The rule's numbers from the tally (and how far home moved from the URDF zero)."""
    lo, hi = tally.interval(s.z)
    n = float(tally.n or 1)
    return {'covered_share': tally.share, 'ci95_low': lo, 'ci95_high': hi, 'targets': tally.n,
            'home_in_collision': False,
            'home_moved_deg': None if home is None else home.moved_deg,
            'home_moved_max_deg': None if home is None else home.moved_max_deg,
            'unresolved_share': tally.counts[UNRESOLVED] / n,
            'targets_covered': tally.counts[COVERED],
            'targets_lost_to_a_cause': tally.lost_to_a_cause,
            'targets_proven_not_covered': tally.counts[PROVEN],
            'targets_search_gave_up': tally.counts[UNRESOLVED],
            'undecided_value': tally.undecided_value(not robot.has_model)}


def decide(arm, robot, tally, s, home=None):
    """Step 4 (module docstring): PASS, FAIL or NOT CHECKED from the tally."""
    nums = numbers(tally, robot, s, home)
    if tally.n == 0:
        return _decided(NOT_CHECKED, [Reason(NO_TARGET, 'no target in %d draws: the robot '
                                             'model rejected %d' % (tally.drawn, tally.rejected),
                                             {'draws': tally.drawn,
                                              'rejected': tally.rejected})], nums)
    value = 'covered share %.3f (95 %% interval %.3f to %.3f) on %d targets' % (
        nums['covered_share'], nums['ci95_low'], nums['ci95_high'], tally.n)
    if arm.entry.get('limits_placeholder') is True:
        return _decided(NOT_CHECKED, [Reason(PLACEHOLDER, 'the corpus marks %s\'s URDF limits '
                                             'as placeholders: the poses drawn are not the '
                                             'robot\'s; ' % arm.key + value, nums)], nums)
    if tally.passes(PASS_MARK):
        return _decided(PASS, [], nums)
    if nums['undecided_value'] < PASS_MARK - PASS_SLACK:
        return _decided(FAIL, [Reason(UNDER, value + '; at most %.3f if every give-up were '
                                      'covered%s; pass mark %.2f' % (
                                          nums['undecided_value'], '' if robot.has_model
                                          else ' and no colliding target a robot pose',
                                          PASS_MARK), dict(nums, pass_mark=PASS_MARK))], nums)
    reasons = []
    if tally.counts[UNRESOLVED]:
        reasons.append(Reason(GAVE_UP, value + '; the search gave up on %d targets'
                              % tally.counts[UNRESOLVED], dict(nums, pass_mark=PASS_MARK)))
    if not robot.has_model and tally.counts[COLLIDING]:
        reasons.append(Reason(NO_ROBOT_MODEL, value + '; %d colliding targets, robot model: %s'
                              % (tally.counts[COLLIDING], robot.collision_source),
                              dict(nums, pass_mark=PASS_MARK)))
    return _decided(NOT_CHECKED, reasons, nums)


def _decided(verdict, reasons, nums):
    return RuleResult(RULE, TITLE, verdict, reasons, numbers=nums,
                      not_checked=PASS_DOES_NOT_COVER)


# ------------------------------------------------------------------------------ 5. information

def add_information(result, arm, device, robot, home, measure, s):
    """Step 5: information beside the verdict. It never changes it: an error here is reported
    on the card (fix round, decision 4; Codex EXO-673: a zero-width URDF limit once raised
    from an information number)."""
    try:
        result.information.update(report(arm, device, robot, home, measure, s, PASS_MARK))
    except Exception as e:                      # information must never block the verdict
        result.information['information_error'] = '%s: %s' % (type(e).__name__, e)
