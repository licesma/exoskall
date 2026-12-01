"""The robot's mounting flange and tool direction, one definition for every rule and version.

The flange is the frame the gripper is mounted on. Rule 2 checks the device's mount face
against it; rule 4 samples the robot's flange pose and asks the device to carry the same frame.
`flange_link` takes it from the corpus entry (`flange_link`, arms/corpus.json from 771e2ca; null
means nothing follows the last moving link, so the tip link), or, for an entry without the
field, one stated rule. `tool_direction` is the way a tool points out of the flange at home,
read along the DEVICE's own last axis (so it can only be that axis or its opposite).

The ROBOT's flange, measured from the URDF alone (EXO-653; Codex EXO-648 and Fable EXO-649: a
flange turned 30 deg read 0 deg, because the device supplied its own target normal):
`flange_frame` is the flange link's frame at home, `flange_axis` the axis of that frame the robot
uses as its flange normal (the one most nearly along its last joint axis: x for UR's `flange`,
z for Franka's link8), `flange_normal` that axis turned outward, and `flange_record_offsets`
compares the corpus's `flange_from_tip` with the URDF's own tip-to-flange transform, so a
corpus record that disagrees is reported, never used. A rule compares the device's mount face
with these.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): flange_link, flange_source,
tool_direction. New: flange_frame, flange_axis, flange_normal, flange_record_offsets.
"""
import math

from .transforms import col, compose, dot, mm, mt, mtv, mul, norm, rot_log, sub, unit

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


def flange_frame(urdf, entry, q=None):
    """The robot's flange frame (world mm) at joint values q {joint: rad} (home when None),
    from the URDF alone: the frame of `flange_link`."""
    return urdf.link_frame(flange_link(urdf, entry), q or {})


def flange_axis(urdf, entry):
    """('x' | 'y' | 'z', unit vector) of the axis of the robot's flange frame (as the URDF
    defines it) most nearly along the robot's last arm joint axis at home: the flange normal
    by the robot's own convention (UR's `flange` puts x out of the flange, Franka's link8 and
    Kinova's end_effector_link z). Read from the URDF only, never from the device."""
    R = flange_frame(urdf, entry)[0]
    _T, last = urdf.joint_frame(list(entry['arm_joints'])[-1], {})
    best = max(range(3), key=lambda k: abs(dot(col(R, k), last)))
    return 'xyz'[best], unit(col(R, best))


def flange_normal(urdf, entry):
    """(unit vector or None, axis name, offset mm): the robot's flange normal pointing OUT of
    the robot (`flange_axis`, turned to point from the previous arm joint toward the flange);
    None when the flange lies within TOOL_DIRECTION_MIN_MM of that joint along the axis, so
    the outward sense cannot be read (the axis itself is still `flange_axis`). A rule compares
    the device's mount face with this, angle and sense separately."""
    name, axis = flange_axis(urdf, entry)
    names = list(entry['arm_joints'])
    origin = flange_frame(urdf, entry)[1]
    p_prev = urdf.joint_frame(names[-2], {})[0][1] if len(names) >= 2 else (0.0, 0.0, 0.0)
    s = dot(sub(origin, p_prev), axis)
    if abs(s) < TOOL_DIRECTION_MIN_MM:
        return None, name, s
    return (axis if s > 0 else mul(axis, -1.0)), name, s


def flange_record_offsets(urdf, entry):
    """(rotation deg, translation mm) between the corpus's `flange_from_tip` and the URDF's own
    tip-link-to-flange transform at home; None when the entry has no such record. Both 0 for
    a corpus that agrees with its URDF (tools/corpus_stats.py checks it); otherwise the record
    is stale and a rule reports it (the URDF is what is measured)."""
    rec = entry.get('flange_from_tip')
    if not isinstance(rec, dict) or 'rotation' not in rec or 'translation_mm' not in rec:
        return None
    tip = urdf.link_frame(entry['tip_link'], {})
    fl = flange_frame(urdf, entry)
    R_rel = mm(mt(tip[0]), fl[0])
    t_rel = mtv(tip[0], sub(fl[1], tip[1]))
    R_rec = tuple(tuple(float(v) for v in row) for row in rec['rotation'])
    t_rec = tuple(float(v) for v in rec['translation_mm'])
    return (math.degrees(norm(rot_log(mm(mt(R_rec), R_rel)))), norm(sub(t_rel, t_rec)))
