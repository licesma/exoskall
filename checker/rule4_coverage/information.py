"""Step 5, information beside rule 4's verdict, never in it (computed after the verdict; an error
here is reported on the card, never raised).

  stop-only bound    the measure's own targets with no links and nothing to collide: a target
                     the measure reached (covered, blocked or colliding) is covered by the stops
                     alone; a target it gave up on is searched again inside the stops (no
                     contacts); a proven one stays proven. So bound minus value is exactly what
                     the device's own collisions cost (Fable EXO-603, EXO-722).
  tool box share     the share of targets whose covered witness is also free with a
                     `tool_box_mm` box on the flange (its first two sides on the flange face, out
                     along the tool direction; Codex EXO-596): a lower bound, only the witness
                     found without the box is tried.
  lost to pairs      for each pair of parts, the share of targets it took (blocked or colliding).
  C_conf             the share of targets whose own shape fits the stops (modulo whole turns)
                     and confirms; with its closed form over the stop intervals (EXO-549).
  C_pos              flange POSITION coverage: voxels of edge reach / pos_voxel_div holding the
                     robot's flange for some of `pos_robot_samples` robot shapes, reached by the
                     device inside its witness box (the same shape, a device sample in the
                     voxel, or position-only inverse kinematics from `pos_ik_seeds` seeds); no
                     collision test (EXO-549).
  C_task             the measure's targets that fall in EXO-549's task region (front half,
                     0.25 to 0.85 of the reach from the base, up to half the reach above it, the
                     tool axis within 45 deg of straight down or of forward), covered share per
                     cell (reach / 10, 45 deg) averaged over cells: tagged, not searched again.

Ported from scorer-3 (tools/score_arm.py at df7949b: the tool box, C_conf, C_pos and C_task
lines of Workspace.run, Workspace.conf_closed_form, stops_only_bound). Not ported: C_task_cf,
C_pos_cf, C_conf_cf and criteria v0's sampled sweep (README "Information only").
"""
import collections
import math

from ..common.collision import Prim
from ..common.flange import tool_direction
from ..common.model import envelope_hits
from ..common.sampling import rng as stream
from ..common.transforms import add, col, dot, frame_along, mtv, mul, mv, norm, sub
from .contacts import NO_CONTACTS
from .covered import BLOCKED, COLLIDING, COVERED, PROVEN, REACHED, UNRESOLVED, Covered
from .intervals import fits
from .reach import Travel, home_note
from .search import WitnessSearch, solve_ik
from .targets import DISTRIBUTION

TOOL_LIFT_MM = 0.1            # the tool box starts this far out of the flange face, so a part
                              # flush with the face does not count as touching it (scorer-3's)
ANY_ROTATION_DEG = 180.0      # C_pos: a rotation error never exceeds this, so it is not compared
SHARE_DIGITS = 4              # lost-to-pair shares are rounded to this many digits
TASK_REACH = (0.25, 0.85)     # C_task (EXO-549): distance from the base, shares of the reach ...
TASK_HEIGHT = 0.5             # ... at most this share of the reach above the base plane ...
TASK_AXIS_DEG = 45.0          # ... the tool axis within this of straight down or of forward
TASK_CELL_DIV = 10.0          # cells of reach / this ...
TASK_ANGLE_BIN_DEG = 45.0     # ... and of this many degrees of the tool axis


def stop_only_bound(device, robot, home, measure, s):
    """The stop-only bound on the measure's own targets (module docstring): {'value', 'covered',
    'targets', 'searched_again', 'outcomes'}."""
    box = [iv.within(lim, h) for iv, lim, h in zip(device.stops, robot.limits, home.q)]
    again, k = None, collections.Counter()
    for t, o in zip(measure.tally.targets, measure.tally.outcomes):
        if o.status in REACHED:
            k[COVERED] += 1
        elif o.status == PROVEN:
            k[PROVEN] += 1
        else:
            if again is None:
                search = WitnessSearch(device, box, robot.in_limits, s)
                again = Covered(device, search, NO_CONTACTS, _AlwaysJoins(), Travel(box, []), s)
            k[again(t).status] += 1
    n = measure.tally.n
    return {'value': k[COVERED] / float(n) if n else None, 'covered': k[COVERED], 'targets': n,
            'searched_again': measure.tally.counts[UNRESOLVED], 'outcomes': dict(k)}


class _AlwaysJoins(object):
    """No contacts: every witness is reached from home."""
    @staticmethod
    def connect(q):
        return True, None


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
        q = fits(t.q, device.stops)
        if q is not None and device.confirms(q, t.T, s.pose_tol_mm, s.pose_tol_deg)[0]:
            k += 1
    return k / float(tally.n or 1)


def conf_closed_form(device, robot):
    """C_conf with the stops alone, in closed form: the product over joints of the share of the
    URDF range whose angles (modulo a turn) lie in the stop interval (EXO-549: stop range /
    min(URDF range, 360) when the stop interval lies inside the URDF limits)."""
    p = 1.0
    for lim, iv in zip(robot.limits, device.stops):
        p *= iv.share_of(lim.lo, lim.hi)
    return p


def position_coverage(device, robot, measure, s):
    """C_pos (module docstring): (share, voxels, voxel edge mm)."""
    base = robot.urdf.link_frame(robot.base_link, {})[1]
    reach = max([norm(sub(t.T[1], base)) for t in measure.tally.targets] or [1.0])
    edge = reach / s.pos_voxel_div

    def voxel(p):
        return tuple(int(math.floor(v / edge)) for v in p)
    voxels = collections.OrderedDict()
    for t in robot.draw(stream(s.seed_pos), s.pos_robot_samples).targets:
        voxels.setdefault(voxel(t.T[1]), []).append(t)
    box, sample = measure.search.box, measure.search.sample
    reached = set(voxel(T[1]) for _q, T in sample.shapes) & set(voxels)
    for k, items in voxels.items():
        for t in items:
            q = fits(t.q, box)
            if q is not None and device.confirms(q, t.T, edge / 2.0, ANY_ROTATION_DEG)[0]:
                reached.add(k)
                break
    for k, items in voxels.items():
        if k in reached:
            continue
        t = items[0]
        seeds = [[iv.nearest(v) for v, iv in zip(t.q, box)]] + \
            [sample.shapes[i][0] for i in sample.nearest(t.T, s.pos_ik_seeds - 1)]
        for seed in seeds:
            if solve_ik(device, t.T, seed, box, s, s.ik_iters, orientation=False,
                        tol_mm=edge / 2.0)[1] <= edge / 2.0:
                reached.add(k)
                break
    return len(reached) / float(len(voxels) or 1), len(voxels), edge


def task_coverage(robot, tally):
    """C_task over the measure's targets tagged in the task region (module docstring):
    (cell-averaged covered share or None, targets in the region, cells)."""
    Tb = robot.urdf.link_frame(robot.base_link, {})
    reach = max([norm(sub(t.T[1], Tb[1])) for t in tally.targets] or [1.0])
    down, fwd = mv(Tb[0], (0.0, 0.0, -1.0)), mv(Tb[0], (1.0, 0.0, 0.0))
    cells = {}
    for t, o in zip(tally.targets, tally.outcomes):
        loc = mtv(Tb[0], sub(t.T[1], Tb[1]))
        r = norm(loc)
        if not (loc[0] > 0.0 and TASK_REACH[0] * reach <= r <= TASK_REACH[1] * reach and
                0.0 <= loc[2] <= TASK_HEIGHT * reach):
            continue
        ax = robot.tool_axis(t.q)
        if min(_angle_deg(ax, down), _angle_deg(ax, fwd)) > TASK_AXIS_DEG:
            continue
        axl = mtv(Tb[0], ax)
        el = math.degrees(math.asin(max(-1.0, min(1.0, axl[2]))))
        az = math.degrees(math.atan2(axl[1], axl[0]))
        key = tuple(int(math.floor(v / (reach / TASK_CELL_DIV))) for v in loc) + (
            int(math.floor((el + 90.0) / TASK_ANGLE_BIN_DEG)),
            int(math.floor((az + 180.0) / TASK_ANGLE_BIN_DEG)))
        c = cells.setdefault(key, [0, 0])
        c[0] += 1
        c[1] += o.status == COVERED
    n = sum(c[0] for c in cells.values())
    share = (sum(c[1] / float(c[0]) for c in cells.values()) / len(cells)) if cells else None
    return share, n, len(cells)


def _angle_deg(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(a, b)))))


def report(arm, device, robot, home, measure, s, mark):
    """Everything reported beside the verdict (README "Information only")."""
    t = measure.tally
    c_pos, voxels, edge = position_coverage(device, robot, measure, s)
    c_task, task_targets, task_cells = task_coverage(robot, t)
    return {
        'target_distribution': DISTRIBUTION,
        'robot_collision_model': robot.collision_source,
        'robot_model': robot.has_model, 'robot_model_partial': robot.partial_model,
        'targets_drawn': t.drawn, 'targets_rejected_robot_self_collision': t.rejected,
        'flange_link': device.flange,
        'flange_note': 'the robot\'s flange carried on the last module; the planned mount is '
                       'rule 2\'s and is not read',
        'home_note': home_note(home),
        'home_deg': [round(v, 6) for v in home.q], 'home_source': home.source,
        'home_moved_deg': home.moved_deg, 'home_moved_max_deg': home.moved_max_deg,
        'home_moved': home.moved, 'met_at_urdf_zero': home.met_at_zero,
        'touching_at_urdf_zero': home.touching_at_zero,
        'joints_cut_off_from_home': measure.travel.cuts,
        'joint_states': dict(zip(device.names, device.states)),
        'outcomes': dict(t.counts),
        'proven_not_covered_share': t.counts[PROVEN] / float(t.n or 1),
        'stop_only_bound': stop_only_bound(device, robot, home, measure, s),
        'C_pose_cf_tool_box': tool_box_share(arm, device, t, s),
        'tool_box_mm': list(s.tool_box_mm),
        'lost_to_pairs': lost_to_pairs(t),
        'C_conf': conf_share(device, t, s),
        'C_conf_closed_form': conf_closed_form(device, robot),
        'C_pos': c_pos, 'C_pos_voxels': voxels, 'C_pos_voxel_mm': edge,
        'C_task': c_task, 'C_task_targets': task_targets, 'C_task_cells': task_cells,
        'at_marks': dict(('%.0f' % (100 * m), t.passes(m)) for m in s.marks),
        'reach_bound_mm': device.reach_bound_mm,
        'device_samples': len(measure.search.sample.shapes),
        'stop_intervals_deg': [[round(iv.lo, 3), round(iv.hi, 3), iv.free]
                               for iv in device.stops],
        'witness_box_deg': [[round(iv.lo, 3), round(iv.hi, 3), iv.free]
                            for iv in measure.search.box],
    }
