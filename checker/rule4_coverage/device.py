"""The device as a kinematic chain: the exoskeleton's own joints inside their stops, carrying the
robot's flange.

The device is the plan's own chain (`arm.model.body_T`: the module axes as planned, signed by
measurement against the URDF, URDF angles), here as a pinocchio model carrying the flange
(checker.common.kinematics.DeviceModel, EXO-885): its bodies, its flange and the flange's
Jacobian for the inverse kinematics (search.py). Each joint's interval comes from
its shared stop row (`arm.stops()`, checker.common.stops; one gating, `travel_state`, and the one
measured axis sign used by both the stop travel and the kinematics):
  HELD                                   the stop holds it: the measured travel (held_travel_deg)
  NOT ENGAGED, the solids meeting        under the engagement minimum, yet the two blocks' solids
                                         overlap (the row's `solids_meet`): the joint turns only
                                         within their free arc (contacts_deg), and not at all when
                                         they overlap all the way round (`jammed`; EXO-880)
  FREE, NOT SOLID, DETACHED, NOT ENGAGED nothing holds it: it turns without end (the stop's
                                         solid, if any, stays in the collision model)
  BLOCKED                                the stops overlap all the way round: no travel (`jammed`)

The flange is ONE frame for robot and device: the corpus `flange_link` (null: the tip link;
checker.common.flange.flange_link), its home pose by the robot's URDF. The device carries that
frame rigidly on its last rotor body, so at shape q its flange is body_T(q)[-1] applied to the
flange's home pose. The physical mount (where the planned end link puts the tool) is rule 2's
and is not read here.

Ported from scorer-3 (tools/score_arm.py at df7949b, Workspace: device_fk, pose_err, confirm,
the reach bound in __init__); the intervals from the shared stop rows (EXO-653, EXO-715);
rotation errors by pinocchio's log3 (EXO-885).
"""
import math

import numpy as np
import pinocchio as pin

from ..common import stops as S
from ..common.flange import flange_link
from ..common.kinematics import DeviceModel, as_transform
from ..common.transforms import norm, sub, wrap180
from .intervals import Interval

HELD_STATES = (S.HELD,)
UNHELD_STATES = (S.FREE, S.NOT_SOLID, S.DETACHED, S.NOT_ENGAGED)   # the joint turns freely


def jammed(row):
    """Can the joint not turn at all: its stops overlap all the way round (BLOCKED), or their
    solids do, engaged or not (the stop pair is exempt from collisions, so nothing else would
    see it)?"""
    return row['travel_state'] == S.BLOCKED or (row['travel_state'] == S.NOT_ENGAGED and
                                                row['solids_overlap_all_round'])


def interval_of(row):
    """A joint's interval from its stop row (module docstring): an Interval, or None for a
    joint that cannot turn (`jammed`). Other states never reach here (check.py's step 1 names
    them)."""
    if jammed(row):
        return None
    if row['travel_state'] in HELD_STATES:
        a, b = row['held_travel_deg']
        return Interval.of(a, b)
    if row['travel_state'] == S.NOT_ENGAGED and row['solids_meet']:
        a, b = row['contacts_deg']
        return Interval.of(a, b)
    if row['travel_state'] in UNHELD_STATES:
        return Interval.turn()
    return None


def pose_error(T, U):
    """(position error mm, full relative rotation deg) between two frames (pinocchio's log3
    of the relative rotation)."""
    rel = np.asarray(T[0], float) @ np.asarray(U[0], float).T
    return (float(np.linalg.norm(np.subtract(T[1], U[1]))),
            math.degrees(float(np.linalg.norm(pin.log3(rel)))))


def wrapped_distance(a, b):
    """The largest joint difference between two shapes, each wrapped into [-180, 180)."""
    return max(abs(wrap180(x - y)) for x, y in zip(a, b))


class Device(object):
    """The planned exoskeleton: `names` (its arm joints), `stops` (one Interval or None per
    joint), `states` (each joint's travel_state), `jammed` (joints with no travel), `flange` and
    `T_flange_home`, `kin` (the chain with its flange as a pinocchio DeviceModel),
    `reach_bound_mm` (no flange pose lies farther than this from module 1's axis point)."""

    def __init__(self, arm):
        self.model = arm.model
        self.names = list(arm.entry['arm_joints'])
        self.n = len(self.names)
        self.flange = flange_link(arm.urdf, arm.entry)
        self.T_flange_home = arm.urdf.link_frame(self.flange, {})
        self.kin = DeviceModel(self.model.axis, self.model.points, self.T_flange_home)
        rows = arm.stops()
        self.states = [r['travel_state'] for r in rows]
        self.stops = [interval_of(r) for r in rows]
        self.jammed = [r['joint'] for r, iv in zip(rows, self.stops) if iv is None]
        # distances between points on consecutive axes do not change as the joints turn, so
        # the flange never lies farther from module 1's axis point than their sum
        o = list(self.model.points)
        self.origin = o[0]
        self.reach_bound_mm = sum(norm(sub(o[k + 1], o[k])) for k in range(len(o) - 1)) + \
            norm(sub(self.T_flange_home[1], o[-1]))

    def flange_pose(self, q):
        """(every body's transform, the flange frame) at shape q (deg), by the device's
        forward kinematics."""
        return self.kin.pose(np.radians(q))

    def flange_frame(self, q):
        """The flange frame at shape q (deg)."""
        return as_transform(self.kin.flange(np.radians(q)))

    def confirms(self, q, T, tol_mm, tol_deg):
        """Does the device's flange at q lie within tol_mm and tol_deg of the target frame T?
        Every witness passes here: (yes or no, mm, deg)."""
        e_mm, e_deg = pose_error(T, self.flange_frame(q))
        return (e_mm <= tol_mm and e_deg <= tol_deg), e_mm, e_deg

    def beyond_reach(self, T, tol_mm):
        """Is the target's position farther from module 1's axis point than the device can ever
        carry its flange? (A proof the target is not covered.)"""
        return norm(sub(T[1], self.origin)) > self.reach_bound_mm + tol_mm
