"""Rule 3, per joint report, information only (never the verdict): what the stops do to each
corpus joint beside its 3a outcome. Its URDF motion and range (no class against the old 330
deg cap: the owner removed the cap, EXO-530, and the label went with it, EXO-880), the
stop as measured (checker.common.stops: state, carrier, solid, attachment, engagement, the
measured and declared axis signs), the travel and the turn it is read on (every turn that
fits the limits: more than one means the assembly picks it), the margin to each limit, the
URDF range lost and where the dead wedge sits (EXO-556), the planner's stated window and
whether it matches (a claim: compared, never used), and whether the stop block reaches
outside its pad's outline (the pad cut by a chord; information only, owner 2026-12-01: the
builder joins the stop block whole).
"""
import math

from ..common import stops
from ..common.geometry2d import point_in_poly, poly_boundary_dist
from ..common.proxies import sector_pieces
from ..common.transforms import wrap180
from ..common.urdf import CONTINUOUS, REVOLUTE, joint_motion

PAD_EDGE_TOL_MM = 1e-3        # a stop block corner this close to the pad outline is on it
                              # (scorer-3's inline value for "stop block cut by the pad chord")
ONE_TURN_DEG = 360.0
NOT_JUDGED = (stops.NOT_A_CORPUS_JOINT, stops.UNSUPPORTED_MOTION, stops.LIMITS_UNKNOWN)
FREE_STATES = (stops.FREE, stops.NOT_SOLID, stops.DETACHED, stops.NOT_ENGAGED)


def joint_information(arm, k, name, row, fault, overtravel_deg, tol_deg):
    """The report of corpus joint k (`row` its checker.common.stops row, None without a
    module), with its 3a outcome (`fault` None when it holds) and overtravel number."""
    j = arm.urdf.joints.get(name)
    rng_deg = urdf_range_deg(j)
    info = {'index': k, 'joint': name, 'passes': fault is None,
            'code': None if fault is None else fault.code, 'overtravel_deg': overtravel_deg,
            'urdf_range_deg': rng_deg}
    if row is None:
        info.update(module=None, travel_state='no module')
        return info
    limited = row['urdf_lower_deg'] is not None
    info.update({
        'module': row['module'], 'declared_joint': row['declared_joint'],
        'joint_matches_declared': row['joint_matches_declared'], 'motion': row['motion'],
        'urdf_limits_deg': [row['urdf_lower_deg'], row['urdf_upper_deg']] if limited else None,
        'travel_state': row['travel_state'], 'carrier': row['carrier'],
        'carrier_status': row['carrier_status'], 'stop_problem': row['stop_problem'],
        'stop_volume_mm3': row['stop_volume_mm3'], 'attachment_mm': row['attachment_mm'],
        'engagement_mm': row['engagement_mm'], 'engaged': row['engaged'],
        'sign': row['sign'], 'declared_sign': row['declared_sign'],
        'sign_matches_declared': row['sign_matches_declared'],
        'travel_deg': row['held_travel_deg'], 'free_arc_deg': row['free_arc_deg'],
        'turn': row['turn'], 'turn_index': row.get('turn_index'),
        'turns_in_range': row['turns_in_range'],
        'turns_that_fit': turns_that_fit(row, tol_deg),
        'margin_to_limits_deg': margin_to_limits(row),
        'planner_window_deg': row.get('planner_window_deg'),
        'planner_window_matches': row.get('planner_window_matches'),
        'stop_block_cut_by_pad_chord': stop_block_cut_by_pad_chord(arm.model, row)})
    info.update(range_lost(row, rng_deg, tol_deg))
    return info


def urdf_range_deg(j):
    """The span of a revolute URDF joint's limits in deg (360 or more for a multi-turn one);
    None for any other joint (continuous, without <limit>, not turning, absent)."""
    if j is None or joint_motion(j) != REVOLUTE:
        return None
    return math.degrees(j['upper'] - j['lower'])


def turns_that_fit(row, tol_deg):
    """The turns [down, up] of the held travel lying inside the URDF limits (within tol_deg):
    one fixes the turn; two or more leave it to the assembly; none is an overtravel."""
    if row['travel_state'] != stops.HELD or row['urdf_lower_deg'] is None:
        return None
    lo, hi = row['urdf_lower_deg'], row['urdf_upper_deg']
    return [arc for arc in row['turns_in_range'] or []
            if arc[0] >= lo - tol_deg and arc[1] <= hi + tol_deg]


def margin_to_limits(row):
    """[deg from the lower limit up to the lower contact, deg from the upper contact up to
    the upper limit] of a held, limited joint (negative: past the limit); else None. A print
    margin is the generator's to leave (owner, 2026-12-01)."""
    if row['travel_state'] != stops.HELD or row['urdf_lower_deg'] is None:
        return None
    dn, up = row['held_travel_deg']
    return [dn - row['urdf_lower_deg'], row['urdf_upper_deg'] - up]


def range_lost(row, rng_deg, tol_deg):
    """The URDF angles the stops exclude (`urdf_angles_lost_deg`, total `urdf_range_lost_deg`)
    and the dead wedge, the arc the two blocks occupy from the upper contact round to the
    lower one (`dead_wedge_deg`, its centre wrapped to [-180, 180)). A joint no stop holds
    loses nothing (it turns freely: 3a fails it when limited); blocks filling the circle lose
    the whole range; a joint 3a cannot judge: None."""
    state = row['travel_state']
    out = {'urdf_angles_lost_deg': None, 'urdf_range_lost_deg': None, 'dead_wedge_deg': None,
           'dead_wedge_centre_deg': None}
    continuous = row['motion'] == CONTINUOUS
    if state in NOT_JUDGED:
        return out
    if state in FREE_STATES:
        return dict(out, urdf_angles_lost_deg=[], urdf_range_lost_deg=0.0)
    if state == stops.BLOCKED:
        whole = None if continuous else [[row['urdf_lower_deg'], row['urdf_upper_deg']]]
        return dict(out, urdf_angles_lost_deg=whole,
                    urdf_range_lost_deg=ONE_TURN_DEG if rng_deg is None else rng_deg)
    dn, up = row['held_travel_deg']
    wedge = [up, dn + ONE_TURN_DEG]
    if continuous:
        lost = [wedge]
    else:
        lo, hi = row['urdf_lower_deg'], row['urdf_upper_deg']
        lost = [iv for iv in ([lo, min(dn, hi)], [max(up, lo), hi]) if iv[1] - iv[0] > tol_deg]
    return {'urdf_angles_lost_deg': lost, 'urdf_range_lost_deg': sum(b - a for a, b in lost),
            'dead_wedge_deg': wedge,
            'dead_wedge_centre_deg': wrap180((wedge[0] + wedge[1]) / 2.0)}


def stop_block_cut_by_pad_chord(model, row):
    """Does the link stop reach outside its pad's outline (the pad cut by a chord)? None
    without a solid stop or an outline. Information only: the builder joins the stop block
    whole (owner, 2026-12-01). Source: score_arm.rule3 ('R3 stop block cut by the pad
    chord')."""
    link, sb, _how = stops.stop_carrier(model, row['index'])
    if sb is None or row['stop_problem'] is not None or not isinstance(link.get('pad'), dict):
        return None
    poly = link['pad'].get('outline_xy')
    if not poly:
        return None
    poly = [tuple(p) for p in poly]
    for corners, _z0, _z1 in sector_pieces(float(sb['centre_deg']), float(sb['half_deg']),
                                           float(sb['r_in']), float(sb['r_out']), 0, 1):
        if not all(point_in_poly(p, poly) or poly_boundary_dist(p, poly) < PAD_EDGE_TOL_MM
                   for p in corners):
            return True
    return False
