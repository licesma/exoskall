"""The device as a kinematic chain: the exoskeleton's own joints inside their stops, carrying the
robot's flange.

The device is the plan's own product of exponentials (`arm.model.body_T`: the module axes as
planned, URDF angles). Each joint moves inside its stop interval, the contacts measured once for
every rule (`arm.stops()`, checker.common.stops); a joint without a stop block turns freely; a
joint whose stop blocks overlap at every reference has no travel (`jammed`).

The flange is ONE frame for robot and device: the corpus `flange_link` (null: the tip link;
checker.common.flange.flange_link), its home pose by the robot's URDF. The device carries that
frame rigidly on its last rotor body, so at any shape q the device's flange is
body_T(q)[-1] applied to the flange's home pose (the physical mount is rule 2's).

Angles are degrees, unwrapped (a stop interval may run past +-180); a shape is a list with one
angle per arm joint. Ported from scorer-3 (tools/score_arm.py at df7949b, class Workspace:
device_fk, pose_err, confirm, to_box, clamp, the reach bound in __init__).
"""
import collections
import math

from ..common.flange import flange_link
from ..common.transforms import compose, mm, mt, norm, rot_log, sub, wrap180

TURN_DEG = 360.0              # one turn: two angles this far apart give the same shape
ANGLE_EPS_DEG = 1e-9          # numerical slack on interval ends (scorer-3's)
TURN_ROUND_EPS = 1e-12        # a whole-turn count this close to an integer is that integer
CLAMP_TURNS = 3               # clamp tries the angle and this many turns either way

# One joint's travel in degrees; `free`: no stop, the joint turns without end.
Interval = collections.namedtuple('Interval', 'lo hi free')
FREE = Interval(-180.0, 180.0, True)


def interval_of(row):
    """A joint's stop interval from its checker.common.stops row; None when the stop blocks
    overlap at every reference (the joint has no travel)."""
    if row['device_free']:
        return FREE
    if row['device_interval_deg'] is None:
        return None
    a, b = row['device_interval_deg']
    return Interval(a, b, b - a >= TURN_DEG - ANGLE_EPS_DEG)


def pose_error(T, U):
    """(position error mm, full relative rotation deg) between two frames."""
    return norm(sub(T[1], U[1])), math.degrees(norm(rot_log(mm(T[0], mt(U[0])))))


def wrapped_distance(a, b):
    """The largest joint difference between two shapes, each wrapped into [-180, 180)."""
    return max(abs(wrap180(x - y)) for x, y in zip(a, b))


class Device(object):
    """The planned exoskeleton: `names` (its arm joints), `stops` (one Interval or None per
    joint), `jammed` (joints with no travel), `flange` and `T_flange_home`, `axis_points`,
    `reach_bound_mm` (no flange pose farther than this from module 1's axis point)."""

    def __init__(self, arm):
        self.model = arm.model
        self.names = list(arm.entry['arm_joints'])
        self.n = len(self.names)
        self.flange = flange_link(arm.urdf, arm.entry)
        self.T_flange_home = arm.urdf.link_frame(self.flange, {})
        rows = arm.stops()
        self.stops = [interval_of(r) for r in rows]
        self.jammed = [r['joint'] for r, iv in zip(rows, self.stops) if iv is None]
        # the reach bound: distances between points on consecutive axes do not change as the
        # joints turn, so the flange never lies farther from module 1's axis point than this
        o = list(self.model.points)
        self.axis_points = o
        self.origin = o[0] if o else (0.0, 0.0, 0.0)
        self.reach_bound_mm = sum(norm(sub(o[k + 1], o[k])) for k in range(len(o) - 1)) + \
            (norm(sub(self.T_flange_home[1], o[-1])) if o else 0.0)

    # -- kinematics --
    def flange_pose(self, q):
        """(every body's transform, the flange frame) at shape q (deg), by the device's own
        forward kinematics."""
        Ts = self.model.body_T([math.radians(v) for v in q])
        return Ts, compose(Ts[-1], self.T_flange_home)

    def confirms(self, q, T, tol_mm, tol_deg):
        """Does the device's flange at q lie within tol_mm and tol_deg of the target frame T?
        Every witness passes here: (yes or no, mm, deg)."""
        e_mm, e_deg = pose_error(T, self.flange_pose(q)[1])
        return (e_mm <= tol_mm and e_deg <= tol_deg), e_mm, e_deg

    def beyond_reach(self, T, tol_mm):
        """Is the target's position farther from module 1's axis point than the device can
        ever carry its flange? (A proof the target is not covered.)"""
        return norm(sub(T[1], self.origin)) > self.reach_bound_mm + tol_mm

    # -- shapes and intervals --
    @staticmethod
    def same_shape(q, intervals):
        """The same arm shape with every angle moved by whole turns into its interval, or None
        when some angle has no such turn (a joint without a stop takes any angle)."""
        out = []
        for v, iv in zip(q, intervals):
            if iv is None:
                return None
            if iv.free:
                out.append(wrap180(v))
                continue
            k = math.ceil((iv.lo - v) / TURN_DEG - TURN_ROUND_EPS)
            w = v + TURN_DEG * k
            if w > iv.hi + ANGLE_EPS_DEG:
                return None
            out.append(w)
        return out

    @staticmethod
    def clamp(q, intervals):
        """Each angle moved to the nearest angle of its interval, whole turns allowed."""
        out = []
        for v, iv in zip(q, intervals):
            if iv.free:
                out.append(wrap180(v))
                continue
            best = None
            for k in range(-CLAMP_TURNS, CLAMP_TURNS + 1):
                w = v + TURN_DEG * k
                c = min(max(w, iv.lo), iv.hi)
                if best is None or abs(c - w) < best[0]:
                    best = (abs(c - w), c)
            out.append(best[1])
        return out

    @staticmethod
    def delta(a, b, intervals):
        """The joint move from shape a to shape b: the short way round on a free joint."""
        return [wrap180(y - x) if iv.free else (y - x) for x, y, iv in zip(a, b, intervals)]
