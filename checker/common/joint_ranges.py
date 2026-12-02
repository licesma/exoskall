"""Joint ranges from the URDF: the swept interval and reference of each joint.

`sweep_interval` gives, for sampling a joint, the part of its URDF range the device can move
through, less SWEEP_MARGIN_DEG at each end, and a reference angle: the URDF zero, or the
nearest swept angle to it. Rules 2 (random poses where the axes are re-compared) and 5 (the
pose at which screws are checked and the angles that free them) use it, so it lives here.

Ported from scorer-3 (tools/score_arm.py at df7949b): sweep_interval, SWEEP_MARGIN_DEG. EXO-653:
a joint that does not turn (prismatic: metres, never degrees) is held at 0 and a revolute joint
without <limit> swept over a turn (checker.common.urdf.joint_motion), so no rule reads metres as
degrees or a missing limit as a continuous joint. EXO-880: scorer-3's joint classes against the
module's old 330 deg cap (`urdf_class`, CLASS_NAMES) are gone with the cap (EXO-530); a joint
of 360 deg or more, or continuous, is the one distinction kept (`turns`).
"""
import math

from .urdf import CONTINUOUS, REVOLUTE, REVOLUTE_WITHOUT_LIMITS, joint_motion

SWEEP_MARGIN_DEG = 0.5        # stay this far inside each limit when sampling a joint

def turns(j):
    """Does the joint turn a whole turn or more: continuous, or revolute with limits 360 deg
    or more apart (one turn of it is swept: the geometry repeats)?"""
    motion = joint_motion(j)
    return motion == CONTINUOUS or (motion == REVOLUTE and
                                   math.degrees(j['upper'] - j['lower']) >= 360.0 - 1e-9)


def sweep_interval(j, dev=None):
    """(a, b, reference, full_turn) in deg: the part of the URDF range the device can move
    through, less SWEEP_MARGIN_DEG at each end. `dev` is the device's stop interval (the
    measured stop contacts, checker.common.stops) or None for a joint the plan gives no stop. A
    joint of 360 deg or more, or continuous, with no stop is swept over one full turn (the
    geometry repeats). The reference pose is the URDF zero, or the nearest swept angle to it.
    A revolute joint without limits is swept over one full turn; a joint that does not turn is
    held at 0, (0, 0, 0, False). Where the device's travel inside the URDF range is narrower
    than the two margins, the device's own travel is kept (its middle; its whole stop interval
    when that lies outside the URDF range), never the robot's range: an angle the device cannot
    reach frees nothing (EXO-880; scorer-3 swept the whole URDF range there).
    Source: score_arm.sweep_interval."""
    motion = joint_motion(j)
    if motion not in (REVOLUTE, CONTINUOUS, REVOLUTE_WITHOUT_LIMITS):
        return 0.0, 0.0, 0.0, False
    if motion == REVOLUTE_WITHOUT_LIMITS:
        return -180.0, 180.0, 0.0, True
    if dev is None:
        if turns(j):
            return -180.0, 180.0, 0.0, True
        lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
    elif turns(j):
        lo, hi = dev
    else:
        lo = max(math.degrees(j['lower']), dev[0])
        hi = min(math.degrees(j['upper']), dev[1])
        if hi < lo:                                # the travel lies off the URDF range
            lo, hi = dev
        if hi - lo < 2.0 * SWEEP_MARGIN_DEG:       # narrower than the margins: its middle
            mid = (lo + hi) / 2.0
            return mid, mid, mid, False
    a, b = lo + SWEEP_MARGIN_DEG, hi - SWEEP_MARGIN_DEG
    return a, b, min(max(0.0, a), b), False
