"""Rule 3, Reaches nothing the robot cannot (Esteban, criteria v1, EXO-528): mechanically, no
joint of the device can turn past the robot's URDF limit (3a, THE VERDICT, this file); in
software, the share of device poses the robot also takes without hitting itself (3b, reported
only: software.py); per joint, what the stops do (reported only: joint_report.py).

    check(arm)
      the plan is for this URDF  NOT CHECKED: not this URDF
      a plan                     NOT CHECKED: no plan (rule 1 fails a missing plan)
      every module a robot joint R3a module beyond the robot's joints
      every corpus joint, `joint_fault`, the first of:
        a module                 R3a no module: the joint is not in the plan
        a joint 3a can judge     NOT CHECKED: not a turning joint, no URDF limits
        continuous in the URDF   nothing to pass: it holds
        no_stop                  R3a no stop: the device passes a URDF limit [(last joint)]
        stop_not_solid           R3a stop is not a solid
        stop_detached            R3a stop not attached to its link
        stop_does_not_engage     R3a stop does not engage
        stops_fill_the_circle    R3a stops fill the circle
        past_a_limit             R3a overtravel past a URDF limit (the travel on the turn
                                 that fits the limits, when one does)
      placeholder limits         that last comparison NOT CHECKED (every other fault stands)

A FAIL of any joint fails the rule; else a joint that cannot be judged makes it NOT CHECKED;
else it PASSES. Limits are the URDF's own; the stops are the shared measurement
(checker.common.stops: the stop carrier by module index, the measured axis sign, the travel
in closed form from the two blocks, `travel_state` as the one gating). The definition, every
constant and implementation choice: README.md; the audit findings: CHECKLIST.md.
"""
from ..common.arm import URDF_MATCHES
from ..common.material import CONTACT_MIN_MM2, FLUSH_TOL_MM
from ..common.results import FAIL, NOT_CHECKED, PASS, Reason, RuleResult
from ..common import stops
from ..common.stops import STOP_ENGAGE_MIN_MM
from ..common.urdf import CONTINUOUS
from . import joint_report, software

RULE = 3
TITLE = 'Reaches nothing the robot cannot'

# ---- tolerance (README "Constants") ----
OVERTRAVEL_TOL_DEG = 1e-6     # a contact this far past a limit is ON it. Numerical only: the
                              # planner puts first contact exactly on the limit and the largest
                              # rounding seen is 8.5e-14 deg (gen-v0 Gen3 joint_4); 1e-6 deg is
                              # 4e-7 mm of arc at the stop, nothing a print could hold. A print
                              # margin is the generator's (owner, 2026-12-01): each joint's
                              # margin to its limits is reported

# ---- reasons (README "Reasons"): FAIL ----
EXTRA_MODULE = 'R3a module beyond the robot\'s joints'
NO_MODULE = 'R3a no module: the joint is not in the plan'
NO_STOP = 'R3a no stop: the device passes a URDF limit'
NO_STOP_LAST = 'R3a no stop: the device passes a URDF limit (last joint)'
NOT_SOLID = 'R3a stop is not a solid'
DETACHED = 'R3a stop not attached to its link'
NOT_ENGAGED = 'R3a stop does not engage'
FILLS_CIRCLE = 'R3a stops fill the circle'
OVERTRAVEL = 'R3a overtravel past a URDF limit'
# ---- reasons: NOT CHECKED ----
NO_PLAN = 'R3a not checked: no plan'
NOT_THIS_URDF = 'R3a not checked: the plan is not shown to be for this URDF'
PLACEHOLDER = 'R3a not checked: placeholder URDF limits'
NOT_TURNING = 'R3a not checked: not a turning joint'
LIMITS_UNKNOWN = 'R3a not checked: a revolute joint without URDF limits'
REASONS = {
    NO_PLAN: 'NOT CHECKED: no model of the plan (no geometry, or modules that cannot be '
             'read); rule 1 fails a missing plan, the other rules cannot judge one',
    EXTRA_MODULE: 'a module beyond the corpus arm joints: the device turns about an axis the '
                  'robot does not have',
    NO_MODULE: 'a corpus arm joint has no module: nothing in the plan holds it',
    NO_STOP: 'a joint with URDF limits has no stop block: it turns freely past them',
    NO_STOP_LAST: 'the same on the last joint with nothing on its rotor (no end link)',
    NOT_SOLID: 'the stop block is no solid of positive volume: nothing stops the joint',
    DETACHED: 'the stop block does not sit on its link\'s pad: it does not turn with the joint',
    NOT_ENGAGED: 'the two stop blocks overlap by less than STOP_ENGAGE_MIN_MM radially or '
                 'axially: they pass each other and the joint turns past its limits',
    FILLS_CIRCLE: 'the two blocks overlap all the way round: the joint cannot turn',
    OVERTRAVEL: 'on every turn, a stop contact lies beyond a URDF limit by more than '
                'OVERTRAVEL_TOL_DEG',
    NOT_THIS_URDF: 'NOT CHECKED: the dump\'s urdf_sha256 is missing or not this URDF\'s',
    PLACEHOLDER: 'NOT CHECKED: a held joint compared with URDF limits the corpus marks as '
                 'placeholders (limits_placeholder): they are not the robot\'s',
    NOT_TURNING: 'NOT CHECKED: the URDF joint does not turn (prismatic, fixed) or is absent',
    LIMITS_UNKNOWN: 'NOT CHECKED: a revolute URDF joint without <limit>',
}
NOT_CHECKED_CODES = (NOT_THIS_URDF, NO_PLAN, PLACEHOLDER, NOT_TURNING, LIMITS_UNKNOWN)

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('joints_passing', 'joints_total', 'overtravel_deg', 'robot_also_reaches_share')

NOT_COVERED = (
    'the plan, not a print: contacts are measured on the planned stop blocks; the planner '
    'puts first contact exactly on the limit (each joint\'s margin is reported), so a printed '
    'block 0.1 mm off at r 24 mm lets the joint pass it by about 0.24 deg',
    'the turn the recorder reads: the travel is judged on the turn that fits the URDF limits; '
    'that the encoder is read on that turn is rule 2\'s encoder zero (where several turns fit, '
    'the assembly chooses one: reported)',
    'multi-turn stops or turn counting: a joint of 360 deg or more needs a single-turn stop',
    'module frames, placement and the module record are rule 1\'s and rule 2\'s; the problems '
    'found are reported here (plan_problems)',
)


def check(arm, r3b_samples=software.R3B_SAMPLES):
    """Rule 3 on one LoadedArm: 3a decides; 3b and the per joint report are information.
    `r3b_samples` lets a test draw fewer 3b poses."""
    if arm.urdf_identity != URDF_MATCHES:
        return result(arm, NOT_CHECKED, [Reason(NOT_THIS_URDF, arm.urdf_identity_why, {})])
    if not arm.has_plan:
        return result(arm, NOT_CHECKED, [Reason(NO_PLAN, arm.model_problem or
                                                arm.urdf_mismatch or
                                                'the dump holds no geometry of a plan', {})])
    joints = corpus_joints(arm)
    faults = [joint_fault(row, name, k, len(joints)) for k, (name, row) in enumerate(joints)]
    if placeholder_limits(arm):
        faults = [limits_not_compared(row, f) for (_n, row), f in zip(joints, faults)]
    reasons = extra_modules(arm) + [f for f in faults if f is not None]
    return result(arm, verdict_of(reasons), reasons, joints, faults, r3b_samples)


def verdict_of(reasons):
    """FAIL when any joint fails; else NOT CHECKED when a joint could not be judged; else
    PASS."""
    if any(r.code not in NOT_CHECKED_CODES for r in reasons):
        return FAIL
    return NOT_CHECKED if reasons else PASS


def placeholder_limits(arm):
    """Does the corpus mark this arm's URDF limits as placeholders? Its boolean
    `limits_placeholder` only (never the wording of its notes)."""
    return arm.entry.get('limits_placeholder') is True


def limits_not_compared(row, fault):
    """With placeholder limits only the comparison against them is NOT CHECKED: a joint its
    stops hold (HELD, limited) gets the PLACEHOLDER reason, with what the comparison says kept
    as numbers; every other fault (no stop, not solid, not attached, not engaged, filling the
    circle, no module) stands, since it fails against any real limit."""
    if row is None or row['travel_state'] != stops.HELD or is_continuous(row):
        return fault
    below, above = overtravel(row)
    return Reason(PLACEHOLDER, '%s: its stops hold it at %+.3f / %+.3f deg, compared only with '
                  'placeholder limits %+.3f / %+.3f deg (%s against them): not the robot\'s'
                  % ((joint_label(row),) + tuple(row['held_travel_deg']) +
                     (row['urdf_lower_deg'], row['urdf_upper_deg'],
                      'passes' if fault is None else 'fails')),
                  dict(urdf_limits(row), verdict_against_placeholders=PASS if fault is None
                       else FAIL, past_lower_deg=below, past_upper_deg=above))


def corpus_joints(arm):
    """[(corpus arm joint, its stop row or None)] in corpus order: module i is joint i."""
    rows = arm.stops()
    return [(name, rows[i] if i < len(rows) else None)
            for i, name in enumerate(arm.entry['arm_joints'])]


def extra_modules(arm):
    """FAIL for every module beyond the corpus arm joints: an axis the robot does not have."""
    n = len(arm.entry['arm_joints'])
    return [Reason(EXTRA_MODULE, 'module %s (index %d): the robot has %d arm joints'
                   % (row['module'], row['index'], n),
                   {'module_index': row['index'], 'corpus_joints': n})
            for row in arm.stops()[n:]]


def result(arm, verdict, reasons, joints=(), faults=(), r3b_samples=software.R3B_SAMPLES):
    """The RuleResult: numbers per corpus joint, 3b and the joint report as information. 3b
    is information: an error there is reported in it, never raised past the 3a verdict."""
    try:
        r3b = software.robot_also_reaches(arm, joints, r3b_samples)
    except Exception as e:                  # information must never block the verdict (EXO-880)
        r3b = {'computed': False, 'share_robot_also_reaches': None,
               'why': 'not computed, an error in 3b: %s: %s' % (type(e).__name__, e)}
    numbers = {'joints_passing': sum(1 for (_n, row), f in zip(joints, faults)
                                     if row is not None and f is None),
               'joints_total': len(joints),
               'overtravel_deg': [total_overtravel(row) for _n, row in joints],
               'robot_also_reaches_share': r3b.get('share_robot_also_reaches')}
    information = {
        'joints': [joint_report.joint_information(arm, k, name, row, fault,
                                                  total_overtravel(row), OVERTRAVEL_TOL_DEG)
                   for k, ((name, row), fault) in enumerate(zip(joints, faults))],
        '3b': r3b, 'plan_problems': arm.plan_problems(),
        'urdf_identity': arm.urdf_identity, 'overtravel_tolerance_deg': OVERTRAVEL_TOL_DEG,
        'stop_engage_min_mm': STOP_ENGAGE_MIN_MM}
    not_checked = list(NOT_COVERED) + [software.not_covered(r3b)]
    return RuleResult(RULE, TITLE, verdict, reasons, numbers, not_checked, information)


# ---------------------------------------------------------------- 3a, per corpus joint

def joint_fault(row, name, k, n):
    """3a on corpus joint k of n: None when no turn of the device can pass its URDF limits,
    else the Reason (FAIL, or NOT CHECKED when 3a cannot judge the joint). The sub-checks read
    the shared `travel_state` (checker.common.stops), decided in this same order."""
    if row is None:
        return no_module(name, k, n)
    reason = not_judged(row)
    if reason is not None or is_continuous(row):
        return reason
    return (no_stop(row, is_last=k == n - 1) or stop_not_solid(row) or stop_detached(row)
            or stop_does_not_engage(row) or stops_fill_the_circle(row) or past_a_limit(row))


def no_module(name, k, n):
    """FAIL: corpus joint k has no module in the plan (the plan has fewer than n)."""
    return Reason(NO_MODULE, '%s: no module in the plan (corpus joint %d of %d): nothing '
                  'holds it' % (name, k + 1, n), {'corpus_index': k, 'corpus_joints': n})


def not_judged(row):
    """NOT CHECKED: the URDF joint does not turn (prismatic, fixed, absent) or is revolute
    without <limit> (motion from the URDF TYPE, checker.common.urdf.joint_motion)."""
    if row['travel_state'] == stops.LIMITS_UNKNOWN:
        return Reason(LIMITS_UNKNOWN, '%s: a revolute joint whose URDF gives no <limit>'
                      % joint_label(row), {})
    if row['travel_state'] in (stops.UNSUPPORTED_MOTION, stops.NOT_A_CORPUS_JOINT):
        return Reason(NOT_TURNING, '%s: the URDF joint is %s: not judged in degrees'
                      % (joint_label(row), row['motion'] or 'absent'), {})
    return None


def is_continuous(row):
    """A continuous joint (its URDF TYPE) has no limit to pass, whatever its stop."""
    return row['motion'] == CONTINUOUS


def no_stop(row, is_last):
    """No stop block on the joint's rotor: the device turns freely past both limits. The last
    joint with nothing on its rotor (no end link) has its own code."""
    if row['travel_state'] != stops.FREE:
        return None
    nothing = row['carrier_status'] is None
    if nothing:
        what = ('nothing sits on its rotor (the last joint, no end link)' if is_last else
                'no link sits on its rotor')
    elif row['carrier_status'] != 'planned':
        what = 'its stop carrier was %s' % row['carrier_status']
    else:
        what = 'the part on its rotor carries no stop block'
    return Reason(NO_STOP_LAST if is_last and nothing else NO_STOP,
                  '%s: no stop, %s: the device turns freely past the URDF limits %+.3f / '
                  '%+.3f deg' % (joint_label(row), what, row['urdf_lower_deg'],
                                 row['urdf_upper_deg']),
                  urdf_limits(row))


def stop_not_solid(row):
    """The block record is no solid of positive volume (common.stops.stop_block_problem)."""
    if row['travel_state'] != stops.NOT_SOLID:
        return None
    return Reason(NOT_SOLID, '%s: the stop block of %s is no solid (%s): nothing stops the '
                  'joint' % (joint_label(row), row['carrier'], row['stop_problem']),
                  urdf_limits(row))


def stop_detached(row):
    """A solid block that does not sit on its carrier's pad does not turn with the joint."""
    if row['travel_state'] != stops.DETACHED:
        return None
    att = row['attachment_mm'] or {}
    return Reason(DETACHED, '%s: the stop block of %s does not sit on its pad (gap %s mm, '
                  'shared face %.3f mm2; need within %.2f mm over %.1f mm2)'
                  % (joint_label(row), row['carrier'], att.get('gap'),
                     att.get('contact_mm2', 0.0), FLUSH_TOL_MM, CONTACT_MIN_MM2),
                  dict(urdf_limits(row), gap_mm=att.get('gap'),
                       contact_mm2=att.get('contact_mm2'), flush_tol_mm=FLUSH_TOL_MM,
                       contact_min_mm2=CONTACT_MIN_MM2))


def stop_does_not_engage(row):
    """The blocks miss each other (radially or axially under STOP_ENGAGE_MIN_MM): the link
    stop passes the joint stop and the joint turns past its limits."""
    if row['travel_state'] != stops.NOT_ENGAGED:
        return None
    eng = row['engagement_mm']
    return Reason(NOT_ENGAGED, '%s: the stop blocks engage %.3f mm radially and %.3f mm '
                  'axially (need %.1f each): the device turns past the URDF limits'
                  % (joint_label(row), eng['radial'], eng['axial'], STOP_ENGAGE_MIN_MM),
                  dict(urdf_limits(row), radial_mm=eng['radial'], axial_mm=eng['axial'],
                       need_mm=STOP_ENGAGE_MIN_MM))


def stops_fill_the_circle(row):
    """The two blocks together span 360 deg or more: no angle is free, the joint cannot turn
    (and cannot be assembled). The joint stop is the module's own (the row's `joint_stop`,
    any arc, EXO-736)."""
    if row['travel_state'] != stops.BLOCKED:
        return None
    joint_half = row['joint_stop']['half_deg']
    link_half = float(row['stop_block']['half_deg'])
    return Reason(FILLS_CIRCLE, '%s: the joint stop (%.3f deg) and the link stop (%.3f deg) '
                  'span %.3f deg: they overlap all the way round'
                  % (joint_label(row), 2 * joint_half, 2 * link_half,
                     2 * (joint_half + link_half)),
                  dict(urdf_limits(row), joint_stop_half_deg=joint_half,
                       link_stop_half_deg=link_half))


def past_a_limit(row):
    """The stops hold the joint (HELD) on its travel [down, up], placed on the turn that fits
    the URDF limits when one does (common.stops.place_turn): FAIL when a contact lies beyond a
    limit by more than OVERTRAVEL_TOL_DEG, the turn named."""
    below, above = overtravel(row)
    if below <= OVERTRAVEL_TOL_DEG and above <= OVERTRAVEL_TOL_DEG:
        return None
    dn, up = row['held_travel_deg']
    return Reason(OVERTRAVEL, '%s: the stops hold it at %+.3f / %+.3f deg (turn %s), the URDF '
                  'at %+.3f / %+.3f deg: %.6f deg past the lower limit, %.6f past the upper; '
                  'no turn fits' % (joint_label(row), dn, up, row['turn_index'],
                                     row['urdf_lower_deg'], row['urdf_upper_deg'], below,
                                     above),
                  dict(urdf_limits(row), contact_lower_deg=dn, contact_upper_deg=up,
                       past_lower_deg=below, past_upper_deg=above,
                       tolerance_deg=OVERTRAVEL_TOL_DEG, turn_index=row['turn_index']))


def overtravel(row):
    """(deg below the lower limit, deg above the upper) of the held travel, unwrapped."""
    dn, up = row['held_travel_deg']
    return max(0.0, row['urdf_lower_deg'] - dn), max(0.0, up - row['urdf_upper_deg'])


def total_overtravel(row):
    """The number `overtravel_deg` of one joint: 0 for a continuous joint, the degrees past
    both limits when its stops hold it, else None (no module, nothing holds it, not judged)."""
    if row is None:
        return None
    if is_continuous(row):
        return 0.0
    if row['travel_state'] != stops.HELD:
        return None
    below, above = overtravel(row)
    return below + above


def joint_label(row):
    """'A4 (joint4)': how a reason names its joint (module label, corpus joint)."""
    return '%s (%s)' % (row['module'], row['joint'])


def urdf_limits(row):
    """The joint's URDF limits (deg), the numbers every joint reason carries."""
    return {'urdf_lower_deg': row['urdf_lower_deg'], 'urdf_upper_deg': row['urdf_upper_deg']}
