"""Information beside rule 4's verdict, never in it.

  stop-only bound    the same measure (estimate.py `coverage`) with no links and nothing to
                     collide: what the stops alone allow (Fable EXO-603).
  tool box share     the share of targets whose covered witness is also free with a
                     `tool_box_mm` box on the flange (its first two sides on the flange face, out
                     along the tool direction; Codex EXO-596): a lower bound, only the witness
                     found without the box is tried.
  lost to pairs      for each pair of parts, the share of targets it took (blocked or colliding).
  C_conf             the share of targets whose own shape fits the stops (modulo whole turns)
                     and confirms; with its closed form over the stop intervals (EXO-549).
  C_pos              flange POSITION coverage: voxels of edge reach / pos_voxel_div holding the
                     robot's flange for some of `pos_robot_samples` robot shapes, reached by the
                     device inside its travel from home (the same shape, a device sample in the
                     voxel, or position-only inverse kinematics from `pos_ik_seeds` seeds); no
                     collision test (EXO-549).

Ported from scorer-3 (tools/score_arm.py at df7949b: the tool box, C_conf and C_pos lines of
Workspace.run, Workspace.conf_closed_form, stops_only_bound). Not ported: C_task, C_task_cf,
C_pos_cf, C_conf_cf and criteria v0's sampled sweep (README "Information only").
"""
import collections
import math

from ..common.collision import Prim
from ..common.flange import tool_direction
from ..common.model import envelope_hits
from ..common.sampling import rng as stream
from ..common.transforms import add, col, frame_along, mul, norm, sub
from .device import ANGLE_EPS_DEG, CLAMP_TURNS, TURN_DEG
from .estimate import BLOCKED, COLLIDING, COVERED, PROVEN
from .search import solve_ik
from .targets import DISTRIBUTION

TOOL_LIFT_MM = 0.1            # the tool box starts this far out of the flange face, so a part
                              # flush with the face does not count as touching it (scorer-3's)
ANY_ROTATION_DEG = 180.0      # C_pos: a rotation error never exceeds this, so it is not compared
SHARE_DIGITS = 4              # lost-to-pair shares are rounded to this many digits


def summary(cov, mark, z):
    """The headline numbers of one measure: value, interval, targets, outcome counts."""
    t = cov.tally
    lo, hi = t.interval(z)
    return {'value': t.share, 'ci95': [lo, hi], 'targets': t.n, 'outcomes': dict(t.counts),
            'at_pass_mark': t.passes(mark)}


def lost_to_pairs(tally):
    """{pair: share of all targets} for the targets lost (blocked or colliding), largest first."""
    by = collections.Counter(o.lost_to for o in tally.outcomes
                             if o.status in (BLOCKED, COLLIDING) and o.lost_to)
    n = float(tally.n or 1)
    return collections.OrderedDict((k, round(v / n, SHARE_DIGITS)) for k, v in by.most_common())


def tool_box(arm, device, s):
    """The tool box primitive on the device's flange at home; None when the tool direction
    cannot be read (the flange in the plane of the joint before it)."""
    td, _dist = tool_direction(arm.urdf, arm.entry, arm.model)
    if td is None:
        return None
    hx, hy, hz = (v / 2.0 for v in s.tool_box_mm)
    T = device.T_flange_home
    return Prim('box', (hx, hy, hz), frame_along(td, col(T[0], 0)),
                add(T[1], mul(td, hz + TOOL_LIFT_MM)), erode=False)


def tool_box_share(arm, device, tally, s):
    """The tool box share (module docstring), or None without a tool direction."""
    box = tool_box(arm, device, s)
    if box is None:
        return None
    free = 0
    for o in tally.outcomes:
        if o.status == COVERED:
            Ts = device.flange_pose(o.q)[0]
            if not envelope_hits(arm.model, box, Ts[-1], skip=set(), Ts=Ts):
                free += 1
    return free / float(tally.n or 1)


def conf_share(device, tally, s):
    """C_conf: the share of targets whose own shape, by whole turns, fits the stop intervals and
    confirms (the device's flange there within the pose tolerance)."""
    k = 0
    for t in tally.targets:
        q = device.same_shape(t.q, device.stops)
        if q is not None and device.confirms(q, t.T, s.pose_tol_mm, s.pose_tol_deg)[0]:
            k += 1
    return k / float(tally.n or 1)


def conf_closed_form(device, limits):
    """C_conf with the stops alone, in closed form: the product over joints of the share of the
    URDF interval whose angles (modulo a turn) lie in the stop interval (EXO-549: stop range /
    min(URDF range, 360) when the stop interval lies inside the URDF limits)."""
    p = 1.0
    for (a, b), iv in zip(limits, device.stops):
        if iv.free:
            continue
        if b - a >= TURN_DEG - ANGLE_EPS_DEG:
            p *= min(1.0, (iv.hi - iv.lo) / TURN_DEG)
            continue
        inside = sum(max(0.0, min(b, iv.hi + TURN_DEG * k) - max(a, iv.lo + TURN_DEG * k))
                     for k in range(-CLAMP_TURNS, CLAMP_TURNS + 1))
        p *= min(1.0, inside / (b - a))
    return p


def position_coverage(device, targets, cov, s):
    """C_pos (module docstring): (share, voxels, voxel edge mm)."""
    base = targets.urdf.link_frame(targets.base_link, {})[1]
    reach = max([norm(sub(t.T[1], base)) for t in cov.tally.targets] or [1.0])
    edge = reach / s.pos_voxel_div

    def voxel(p):
        return tuple(int(math.floor(v / edge)) for v in p)
    voxels = collections.OrderedDict()
    for t in targets.draw(stream(s.seed_pos), s.pos_robot_samples).targets:
        voxels.setdefault(voxel(t.T[1]), []).append(t)
    intervals, sample = cov.travel.intervals, cov.search.sample
    reached = set(voxel(T[1]) for _q, T in sample.shapes) & set(voxels)
    for k, items in voxels.items():
        for t in items:
            q = device.same_shape(t.q, intervals)
            if q is not None and device.confirms(q, t.T, edge / 2.0, ANY_ROTATION_DEG)[0]:
                reached.add(k)
                break
    for k, items in voxels.items():
        if k in reached:
            continue
        t = items[0]
        seeds = [device.clamp(t.q, intervals)] + \
            [sample.shapes[i][0] for i in sample.nearest(t.T, s.pos_ik_seeds - 1)]
        for seed in seeds:
            if solve_ik(device, t.T, seed, intervals, s, s.ik_iters, orientation=False,
                        tol_mm=edge / 2.0)[1] <= edge / 2.0:
                reached.add(k)
                break
    return len(reached) / float(len(voxels) or 1), len(voxels), edge


def report(arm, device, targets, home, cov, stop_only, s, mark, z):
    """Everything reported beside the verdict (README "Information only")."""
    t = cov.tally
    c_pos, voxels, edge = position_coverage(device, targets, cov, s)
    return {
        'target_distribution': DISTRIBUTION,
        'robot_collision_model': targets.collision_source,
        'targets_rejected_robot_self_collision': t.rejected,
        'flange_link': device.flange,
        'home_deg': [round(v, 6) for v in home.q], 'home_moved': home.moved,
        'joints_cut_off_from_home': cov.travel.cuts,
        'outcomes': dict(t.counts),
        'proven_not_covered_share': t.counts[PROVEN] / float(t.n or 1),
        'stop_only_bound': summary(stop_only, mark, z),
        'C_pose_cf_tool_box': tool_box_share(arm, device, t, s),
        'tool_box_mm': list(s.tool_box_mm),
        'lost_to_pairs': lost_to_pairs(t),
        'C_conf': conf_share(device, t, s),
        'C_conf_closed_form': conf_closed_form(device, targets.limits),
        'C_pos': c_pos, 'C_pos_voxels': voxels, 'C_pos_voxel_mm': edge,
        'reach_bound_mm': device.reach_bound_mm,
        'device_samples': len(cov.search.sample.shapes),
        'stop_intervals_deg': [[round(iv.lo, 3), round(iv.hi, 3)] for iv in device.stops],
        'travel_intervals_deg': [[round(iv.lo, 3), round(iv.hi, 3)]
                                 for iv in cov.travel.intervals],
    }
