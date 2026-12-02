"""Joint ranges from the URDF: the class of each joint and the swept interval and reference.

`urdf_class` sorts a joint by its URDF range against the module's old single-turn cap (CAP_DEG,
330 deg): 'stop' (fits), 'over_cap' (330 < range < 360), 'turns' (360 or more, or continuous).
The owner removed the cap (EXO-530): no rule reports the class (rule 3's report dropped it,
EXO-880); `sweep_interval` reads it only for 'turns', 'limits_unknown' and 'unsupported', and
scorer-3's golden outputs are compared through it.
`sweep_interval` gives, for sampling a joint, the part of its URDF range the device can move
through, less SWEEP_MARGIN_DEG at each end, and a reference angle: the URDF zero, or the
nearest swept angle to it. Rules 2 (random poses where the axes are re-compared), 4 (the
collision sweep reported beside coverage) and 5 (the pose at which screws are checked) all use
it, so it lives here.

Ported from scorer-3 (tools/score_arm.py at df7949b): CLASS_NAMES, urdf_class, sweep_interval,
SWEEP_MARGIN_DEG. EXO-653: a joint that does not turn (prismatic: metres, never degrees) is
class 'unsupported' and a revolute joint without <limit> is 'limits_unknown'
(checker.common.urdf.joint_motion), so no rule reads metres as degrees or a missing limit as
a continuous joint; scorer-3 gave both a class from their numbers.
"""
import math

from .module import CAP_DEG
from .urdf import CONTINUOUS, REVOLUTE, REVOLUTE_WITHOUT_LIMITS, joint_motion

SWEEP_MARGIN_DEG = 0.5        # stay this far inside each limit when sampling a joint

CLASS_NAMES = {
    'stop': 'within the 330 deg cap',
    'over_cap': 'over the 330 deg cap and under 360 deg',
    'turns': '360 deg or more, or continuous',
    'limits_unknown': 'a revolute joint whose URDF gives no <limit>',
    'unsupported': 'not a turning joint (prismatic or other): not judged',
}


def urdf_class(j):
    """('stop' | 'over_cap' | 'turns' | 'limits_unknown' | 'unsupported', URDF range in deg or
    None) for a parsed URDF joint: 'stop' (range <= 330 deg), 'over_cap' (330 < range < 360),
    'turns' (range >= 360, or continuous), 'limits_unknown' (revolute, no <limit>),
    'unsupported' (does not turn). Source: score_arm.urdf_class."""
    motion = joint_motion(j)
    if motion == CONTINUOUS:
        return 'turns', None
    if motion == REVOLUTE_WITHOUT_LIMITS:
        return 'limits_unknown', None
    if motion != REVOLUTE:
        return 'unsupported', None
    rng = math.degrees(j['upper'] - j['lower'])
    if rng >= 360.0 - 1e-9:
        return 'turns', rng
    if rng > CAP_DEG + 1e-6:
        return 'over_cap', rng
    return 'stop', rng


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
    cls, _rng = urdf_class(j)
    if cls == 'unsupported':
        return 0.0, 0.0, 0.0, False
    if cls == 'limits_unknown':
        return -180.0, 180.0, 0.0, True
    if dev is None:
        if cls == 'turns':
            return -180.0, 180.0, 0.0, True
        lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
    elif cls == 'turns':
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
