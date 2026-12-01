"""The robot's mounting flange and tool direction, one definition for every rule and version.

The flange is the frame the gripper is mounted on. Rule 2 checks the device's mount face
against it; rule 4 samples the robot's flange pose and asks the device to carry the same frame.
`flange_link` takes it from the corpus entry (`flange_link`, arms/corpus.json from 771e2ca; null
means nothing follows the last moving link, so the tip link), or, for an entry without the
field, one stated rule. `tool_direction` is the way a tool points out of the flange at home.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): flange_link, flange_source,
tool_direction.
"""
from .transforms import dot, mul, sub, unit

TOOL_DIRECTION_MIN_MM = 1.0   # tool_direction: the flange must lie at least this far out along
                              # the last axis from the previous joint for its sign to be read


def flange_source(urdf, entry):
    """Where `flange_link` took the flange from (stated on every card).
    Source: score_arm.flange_source."""
    if 'flange_link' in entry:
        return ('corpus flange_link' if entry['flange_link'] else
                'corpus flange_link null: the tip link')
    return 'pinned rule (no corpus flange_link)'


def flange_link(urdf, entry):
    """The robot's mounting flange link: the corpus entry's `flange_link` (null: the tip link).
    For an entry without the field, one stated rule for every arm: a link reached from the
    corpus tip link through at most two fixed joints whose name ends in `flange`, or in `link8`
    (Franka's flange); otherwise the corpus tip link itself. Raises KeyError on a link the URDF
    does not have. Source: score_arm.flange_link."""
    if 'flange_link' in entry:
        fl = entry['flange_link'] or entry['tip_link']
        urdf.link_frame(fl, {})            # raises on a link the URDF does not have
        return fl
    kids = {}
    for j in urdf.joints.values():
        kids.setdefault(j['parent'], []).append(j)
    frontier = [entry['tip_link']]
    for _depth in range(2):
        nxt = []
        for ln in frontier:
            for j in kids.get(ln, []):
                if j['type'] != 'fixed':
                    continue
                base = j['child'].split('/')[-1]
                if base.endswith('flange') or base.endswith('link8'):
                    return j['child']
                nxt.append(j['child'])
        frontier = nxt
    return entry['tip_link']


def tool_direction(urdf, entry, model):
    """The robot's tool direction at home: along the device's last joint axis, the way from the
    joint before it to the flange (the flange lies out along the last axis on every corpus
    arm). (unit vector, signed distance mm) or (None, distance) when the flange sits within
    TOOL_DIRECTION_MIN_MM of that joint's plane and the direction cannot be read.
    Source: score_arm.tool_direction."""
    names = list(entry['arm_joints'])
    ua = unit(model.axis[-1])
    Tf = urdf.link_frame(flange_link(urdf, entry), {})
    p_prev = urdf.joint_frame(names[-2], {})[0][1] if len(names) >= 2 else (0.0, 0.0, 0.0)
    s = dot(sub(Tf[1], p_prev), ua)
    if abs(s) < TOOL_DIRECTION_MIN_MM:
        return None, s
    return (ua if s > 0 else mul(ua, -1.0)), s
