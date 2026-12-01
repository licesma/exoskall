"""Joint ranges from the URDF: the class of each joint and the swept interval and reference.

`urdf_class` sorts a joint by its URDF range against the module's single-turn cap (CAP_DEG,
330 deg): 'stop' (fits), 'over_cap' (330 < range < 360), 'turns' (360 or more, or continuous).
`sweep_interval` gives, for sampling a joint, the part of its URDF range the device can move
through, less SWEEP_MARGIN_DEG at each end, and a reference angle: the URDF zero, or the
nearest swept angle to it. Rules 2 (random poses where the axes are re-compared), 4 (the
collision sweep reported beside coverage) and 5 (the pose at which screws are checked) all use
it, so it lives here.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): CLASS_NAMES, urdf_class,
sweep_interval, SWEEP_MARGIN_DEG.
"""
import math

from .module import CAP_DEG

SWEEP_MARGIN_DEG = 0.5        # stay this far inside each limit when sampling a joint

CLASS_NAMES = {
    'stop': 'within the 330 deg cap',
    'over_cap': 'over the 330 deg cap and under 360 deg',
    'turns': '360 deg or more, or continuous',
}


def urdf_class(j):
    """('stop' | 'over_cap' | 'turns', URDF range in deg or None) for a parsed URDF joint:
    'stop' (range <= 330 deg), 'over_cap' (330 < range < 360) or 'turns' (range >= 360, or
    continuous / no limit). Source: score_arm.urdf_class."""
    if j['type'] == 'continuous' or j['lower'] is None:
        return 'turns', None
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
    Source: score_arm.sweep_interval."""
    cls, _rng = urdf_class(j)
    if dev is None:
        if cls == 'turns':
            return -180.0, 180.0, 0.0, True
        lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
    elif cls == 'turns':
        lo, hi = dev
    else:
        lo = max(math.degrees(j['lower']), dev[0])
        hi = min(math.degrees(j['upper']), dev[1])
        if hi - lo < 2.0 * SWEEP_MARGIN_DEG:
            lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
    a, b = lo + SWEEP_MARGIN_DEG, hi - SWEEP_MARGIN_DEG
    return a, b, min(max(0.0, a), b), False
