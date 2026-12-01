"""Rule 3, Reaches nothing the robot cannot (Esteban, criteria v1, EXO-528): mechanically, no
joint of the device can turn past the robot's URDF limit (3a, THE VERDICT); in software, the
share of device poses the robot can also take without hitting itself (3b, reported only).

    check(arm)
      3a  every joint, in module order (`joint_fault`), the first of:
            continuous in the URDF                nothing to pass: it holds
            no_stop                               R3a no stop: the device passes a URDF limit
                                                  (... (last joint): nothing on its rotor)
            stop_does_not_engage                  R3a stop does not engage
            no_travel                             R3a stop travel undefined
            past_a_limit                          R3a overtravel past a URDF limit
      3b  robot_also_reaches                      information (never the verdict)
          joint_information                       information: class, range lost, dead wedge

Limits are the URDF's own (arm.urdf), in unwrapped degrees; the stops are the shared
measurement of checker.common.stops (arm.stops(): engagement and contact angles from the
plan's geometry with the checker's own module dimensions). The definition, every constant
with its reason and every reason: README.md here; the audit findings: CHECKLIST.md, one test
each in tests/test_check.py.
"""
import math

from ..common.geometry2d import point_in_poly, poly_boundary_dist
from ..common.joint_ranges import CLASS_NAMES, urdf_class
from ..common.model import collides
from ..common.proxies import sector_pieces
from ..common.results import FAIL, PASS, Reason, RuleResult
from ..common.sampling import rng, uniform_vector
from ..common.stops import STOP_ENGAGE_MIN_MM, stop_of
from ..common.transforms import wrap180

RULE = 3
TITLE = 'Reaches nothing the robot cannot'

# ---- tolerances (README "Constants") ----
OVERTRAVEL_TOL_DEG = 1e-6     # 3a: a contact this far past a limit is ON it. Numerical only: the
                              # planner puts first contact exactly on the limit and the largest
                              # rounding seen is 8.5e-14 deg (gen-v0 Gen3 joint_4); 1e-6 deg is
                              # 4e-7 mm of arc at the stop's radius, nothing a print could hold
R3B_SAMPLES = 1000            # 3b: device poses drawn (scorer-3's count; a sample, not a proof)
R3B_SEED = 5353               # 3b: their seed (scorer-3's, so the shares compare)
R3B_WITNESSES = 5             # 3b: poses kept where the robot hits itself (scorer-3's count)
PAD_EDGE_TOL_MM = 1e-3        # information: a stop block corner this close to the pad outline is
                              # on it (scorer-3's inline value for "cut by the pad chord")

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
NO_PLAN = 'R3a no plan'
NO_STOP = 'R3a no stop: the device passes a URDF limit'
NO_STOP_LAST = 'R3a no stop: the device passes a URDF limit (last joint)'
NOT_ENGAGED = 'R3a stop does not engage'
NO_TRAVEL = 'R3a stop travel undefined'
OVERTRAVEL = 'R3a overtravel past a URDF limit'
REASONS = {
    NO_PLAN: 'no model of the plan (no geometry, or a plan made for another URDF)',
    NO_STOP: 'a joint with finite URDF limits has no stop block: it turns freely past them',
    NO_STOP_LAST: 'the same on the last joint with nothing on its rotor (no end link)',
    NOT_ENGAGED: 'the two stop blocks overlap by less than STOP_ENGAGE_MIN_MM radially or '
                 'axially: they pass each other and the joint turns past its limits',
    NO_TRAVEL: 'the stop blocks overlap at every reference angle: no contact angles',
    OVERTRAVEL: 'a stop contact lies beyond a URDF limit by more than OVERTRAVEL_TOL_DEG',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('joints_passing', 'joints_total', 'overtravel_deg', 'robot_also_reaches_share')

NOT_COVERED = (
    'the plan, not a print: contacts are measured on the planned stop blocks; the planner '
    'puts first contact exactly on the limit, so a printed block 0.1 mm off at r 24 mm lets '
    'the joint pass it by about 0.24 deg',
    'the turn the recorder reads: contacts are measured on the turn of the shared reference '
    '(the planner\'s window inside the limits, else mid-range, else zero); that the encoder '
    'is read on that turn is rule 2\'s encoder zero',
    'a stop block cut by the pad chord: contacts are measured on the whole block (the cut is '
    'reported per joint)',
    'multi-turn stops or turn counting: a joint of 360 deg or more needs a single-turn stop',
)


def check(arm, r3b_samples=R3B_SAMPLES):
    """Rule 3 on one LoadedArm: 3a decides; 3b and the per joint information are reported.
    `r3b_samples` lets a test draw fewer 3b poses."""
    rows = arm.stops() or []
    if not rows:
        return no_plan(arm)
    last = len(rows) - 1
    faults = [joint_fault(row, k == last) for k, row in enumerate(rows)]
    reasons = [f for f in faults if f is not None]
    r3b = robot_also_reaches(arm, rows, r3b_samples)
    numbers = {'joints_passing': faults.count(None), 'joints_total': len(rows),
               'overtravel_deg': [total_overtravel(row) for row in rows],
               'robot_also_reaches_share': r3b.get('share_robot_also_reaches')}
    information = {
        'joints': [joint_information(arm, row, f) for row, f in zip(rows, faults)],
        '3b': r3b, 'overtravel_tolerance_deg': OVERTRAVEL_TOL_DEG,
        'stop_engage_min_mm': STOP_ENGAGE_MIN_MM}
    not_checked = list(NOT_COVERED) + [r3b_not_covered(r3b)]
    return RuleResult(RULE, TITLE, FAIL if reasons else PASS, reasons, numbers, not_checked,
                      information)


def no_plan(arm):
    """FAIL `R3a no plan`: without a model of the plan there is no stop to judge."""
    why = arm.urdf_mismatch or 'the dump holds no geometry of a plan'
    return RuleResult(RULE, TITLE, FAIL, [Reason(NO_PLAN, why)],
                      {'joints_passing': 0, 'joints_total': 0, 'overtravel_deg': [],
                       'robot_also_reaches_share': None},
                      list(NOT_COVERED), {'3b': {'computed': False, 'why': 'no plan'}})


# ---------------------------------------------------------------- 3a, the verdict, per joint

def joint_fault(row, is_last):
    """3a on one joint (a checker.common.stops row): None when no turn of it can pass a URDF
    limit, else the Reason. A continuous joint has no limit to pass; a joint with finite
    limits, whatever its range (a +-360 deg UR wrist, Sawyer's 540 deg), needs a stop that
    engages, leaves a travel, and holds that travel inside [lower, upper]."""
    if is_continuous(row):
        return None
    return (no_stop(row, is_last) or stop_does_not_engage(row) or no_travel(row)
            or past_a_limit(row))


def is_continuous(row):
    """No limits in the URDF (a continuous joint): nothing to pass."""
    return row['urdf_lower_deg'] is None


def no_stop(row, is_last):
    """No stop block on the joint's rotor: the device turns freely past both limits. The last
    joint with nothing on its rotor (no end link) has its own code."""
    if row['stop_block'] is not None:
        return None
    if row['carrier_status'] is None:
        what = ('nothing sits on its rotor (the last joint, no end link)' if is_last else
                'no link sits on its rotor')
    elif row['carrier_status'] != 'planned':
        what = 'its stop carrier was %s' % row['carrier_status']
    else:
        what = 'the link on its rotor carries no stop block'
    return Reason(NO_STOP_LAST if is_last and row['carrier_status'] is None else NO_STOP,
                  '%s: no stop, %s: the device turns freely past the URDF limits %+.3f / '
                  '%+.3f deg' % (name(row), what, row['urdf_lower_deg'],
                                 row['urdf_upper_deg']),
                  limits(row))


def stop_does_not_engage(row):
    """The blocks miss each other (radially or axially under STOP_ENGAGE_MIN_MM): the link
    stop passes the joint stop and the joint turns past its limits."""
    if row['engaged']:
        return None
    eng = row['engagement_mm']
    return Reason(NOT_ENGAGED, '%s: the stop blocks engage %.3f mm radially and %.3f mm '
                  'axially (need %.1f each): the device turns past the URDF limits'
                  % (name(row), eng['radial'], eng['axial'], STOP_ENGAGE_MIN_MM),
                  dict(limits(row), radial_mm=eng['radial'], axial_mm=eng['axial'],
                       need_mm=STOP_ENGAGE_MIN_MM))


def no_travel(row):
    """The blocks overlap at every reference the contacts are measured from: no contact
    angles, so nothing shows the travel lies inside the limits."""
    if row['contacts_deg'] is not None:
        return None
    return Reason(NO_TRAVEL, '%s: the stop blocks overlap at %+.3f deg (the last reference '
                  'tried): no contact angles' % (name(row), row['contacts_measured_from_deg']),
                  dict(limits(row), measured_from_deg=row['contacts_measured_from_deg']))


def past_a_limit(row):
    """A stop contact beyond a URDF limit by more than OVERTRAVEL_TOL_DEG: the device turns
    that far where the robot cannot."""
    below, above = overtravel(row)
    if below <= OVERTRAVEL_TOL_DEG and above <= OVERTRAVEL_TOL_DEG:
        return None
    dn, up = row['contacts_deg']
    return Reason(OVERTRAVEL, '%s: the stops hold it at %+.3f / %+.3f deg, the URDF at '
                  '%+.3f / %+.3f deg: %.3f deg past the lower limit, %.3f past the upper'
                  % (name(row), dn, up, row['urdf_lower_deg'], row['urdf_upper_deg'],
                     below, above),
                  dict(limits(row), contact_lower_deg=dn, contact_upper_deg=up,
                       past_lower_deg=below, past_upper_deg=above,
                       tolerance_deg=OVERTRAVEL_TOL_DEG))


def overtravel(row):
    """(deg below the lower limit, deg above the upper) of the stop contacts, unwrapped."""
    dn, up = row['contacts_deg']
    return max(0.0, row['urdf_lower_deg'] - dn), max(0.0, up - row['urdf_upper_deg'])


def total_overtravel(row):
    """The number `overtravel_deg` of one joint: 0 for a continuous joint, the degrees past
    both limits when an engaging stop leaves a travel, else None (no stop holds it)."""
    if is_continuous(row):
        return 0.0
    if not row['engaged'] or row['contacts_deg'] is None:
        return None
    below, above = overtravel(row)
    return below + above


def name(row):
    """'A4 (joint4)': how a reason names its joint."""
    return '%s (%s)' % (row['module'], row['joint'])


def limits(row):
    """The joint's URDF limits, the numbers every reason carries."""
    return {'urdf_lower_deg': row['urdf_lower_deg'], 'urdf_upper_deg': row['urdf_upper_deg']}


# ---------------------------------------------------------------- 3b, information

def robot_also_reaches(arm, rows, samples):
    """3b, reported only: of `samples` device poses drawn (seed R3B_SEED) in each joint's URDF
    interval narrowed to its stop travel (the travel itself for a joint of 360 deg or more),
    those free of the device's own collisions, the share the ROBOT also takes without hitting
    itself (arm.robot_collision(): its meshes, else its URDF primitives; else not computed)."""
    robot, source = arm.robot_collision()
    if robot is None:
        return {'computed': False, 'why': source}
    box = [sample_interval(arm.urdf.joints[row['joint']], row) for row in rows]
    stream, hint = rng(R3B_SEED), []
    device_free, witnesses = 0, []
    robot_hits = 0
    for _ in range(samples):
        q = uniform_vector(stream, box)
        if collides(arm.model, q, hint=hint):
            continue
        device_free += 1
        if robot.collides(q):
            robot_hits += 1
            if len(witnesses) < R3B_WITNESSES:
                witnesses.append([round(v, 2) for v in q])
    return {'computed': True, 'model': source, 'samples': samples, 'seed': R3B_SEED,
            'sample_box_deg': [list(iv) for iv in box],
            'device_collision_free': device_free, 'robot_also_free': device_free - robot_hits,
            'share_robot_also_reaches': ((device_free - robot_hits) / float(device_free)
                                         if device_free else None),
            'witnesses_robot_hits_itself_deg': witnesses,
            'note': 'robot self-collision only (no table); reported, not a verdict'}


def sample_interval(j, row):
    """(a, b) deg where 3b draws one joint: its URDF limits (one turn, -180 to 180, when
    continuous) narrowed to the stop travel; a joint of 360 deg or more takes the travel."""
    if j['lower'] is None:
        lo, hi = -180.0, 180.0
    else:
        lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
    travel = row['device_interval_deg']
    if travel is None:
        return lo, hi
    if hi - lo < 360.0:
        return max(lo, travel[0]), min(hi, travel[1])
    return travel[0], travel[1]


def r3b_not_covered(r3b):
    """The `not_checked` line of 3b: why it was not computed, or what its sample leaves out."""
    if not r3b['computed']:
        return '3b: %s' % r3b['why']
    return ('3b is a sample of %d device poses, the robot\'s self-collision only (no table, '
            'no environment); no recorder is run' % r3b['samples'])


# ---------------------------------------------------------------- information per joint

def joint_information(arm, row, fault):
    """What the stops do to one joint, beside the verdict: its URDF class, the measured
    stop, the URDF range it loses and where the dead wedge sits (EXO-556)."""
    cls, rng_deg = urdf_class(arm.urdf.joints[row['joint']])
    info = {'module': row['module'], 'joint': row['joint'], 'passes': fault is None,
            'code': None if fault is None else fault.code,
            'overtravel_deg': total_overtravel(row),
            'class': cls, 'class_name': CLASS_NAMES[cls],
            'urdf_limits_deg': (None if is_continuous(row) else
                                [row['urdf_lower_deg'], row['urdf_upper_deg']]),
            'urdf_range_deg': rng_deg, 'carrier': row['carrier'],
            'carrier_status': row['carrier_status'], 'engagement_mm': row['engagement_mm'],
            'engaged': row['engaged'], 'contacts_deg': row['contacts_deg'],
            'contacts_measured_from_deg': row['contacts_measured_from_deg'],
            'planner_window_deg': row.get('planner_window_deg'),
            'planner_window_matches': row.get('planner_window_matches'),
            'stop_block_cut_by_pad_chord': stop_block_cut_by_pad_chord(arm.model, row)}
    info.update(range_lost(row, rng_deg))
    return info


def held_travel(row):
    """(down, up) deg the stops hold the joint to, or 'free' (no stop, or one that does not
    engage), or None (an engaging stop with no contact angles)."""
    if not row['engaged']:
        return 'free'
    return row['contacts_deg']


def range_lost(row, rng_deg):
    """The URDF angles the stops exclude (`urdf_angles_lost_deg`, their total
    `urdf_range_lost_deg`), the travel, and the dead wedge: the arc the two blocks occupy,
    from the upper contact round to the lower one (`dead_wedge_deg`, its centre wrapped)."""
    travel = held_travel(row)
    if travel == 'free':
        return {'travel_deg': None, 'urdf_angles_lost_deg': [], 'urdf_range_lost_deg': 0.0,
                'dead_wedge_deg': None, 'dead_wedge_centre_deg': None}
    if travel is None:
        whole = None if is_continuous(row) else [[row['urdf_lower_deg'],
                                                  row['urdf_upper_deg']]]
        return {'travel_deg': 0.0, 'urdf_angles_lost_deg': whole,
                'urdf_range_lost_deg': 360.0 if rng_deg is None else rng_deg,
                'dead_wedge_deg': None, 'dead_wedge_centre_deg': None}
    dn, up = travel
    wedge = [up, dn + 360.0]
    if is_continuous(row):
        lost = [wedge]
    else:
        lo, hi = row['urdf_lower_deg'], row['urdf_upper_deg']
        lost = [iv for iv in ([lo, min(dn, hi)], [max(up, lo), hi])
                if iv[1] - iv[0] > OVERTRAVEL_TOL_DEG]
    return {'travel_deg': up - dn, 'urdf_angles_lost_deg': lost,
            'urdf_range_lost_deg': sum(b - a for a, b in lost),
            'dead_wedge_deg': wedge, 'dead_wedge_centre_deg': wrap180((wedge[0] + wedge[1]) / 2.0)}


def stop_block_cut_by_pad_chord(model, row):
    """Does the link stop reach outside its pad's outline (the pad cut by a chord), so the
    printed block would be cut where the checker measures a whole one? None without a stop
    or an outline. Source: score_arm.rule3 ('R3 stop block cut by the pad chord')."""
    link, sb = stop_of(model, row['module'])
    poly = None if sb is None else link['pad'].get('outline_xy')
    if not poly:
        return None
    poly = [tuple(p) for p in poly]
    for corners, _z0, _z1 in sector_pieces(sb['centre_deg'], sb['half_deg'], sb['r_in'],
                                           sb['r_out'], 0, 1):
        if not all(point_in_poly(p, poly) or poly_boundary_dist(p, poly) < PAD_EDGE_TOL_MM
                   for p in corners):
            return True
    return False
