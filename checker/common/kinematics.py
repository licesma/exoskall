"""Forward kinematics: the robot's (from its URDF) and the exoskeleton's (from its modules).

Robot. `joint_frame` and `link_frame` walk the URDF tree from the root: each joint applies its
<origin>, then its own motion (`motion`: a turn about its axis for revolute and continuous
joints, a slide in metres turned into millimetres for prismatic ones, nothing for fixed ones).
Joint values are radians (metres for prismatic), keyed by joint name; a joint not given is 0.

Exoskeleton. The device is a chain of rigid bodies: body 0 is the base, body i + 1 turns about
module i's axis line. `body_transforms` is the product of exponentials on the device's OWN
axes (unit direction, a point on the line), in URDF angles: what scorer-3's Model.body_T does.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): `Urdf.motion`,
`Urdf.joint_frame`, `Urdf.link_frame` and `Model.body_T`. Pure functions; `urdf` is any object
with the parsed `joints` dict and a `chain(link)` method (checker.common.urdf.Urdf).
"""
from .transforms import I3, compose, mul, mv, rod, rot_about_line


def motion(joint, v):
    """The joint's own motion at value v (rad, or m for a prismatic joint) as a rigid transform.
    Source: score_arm.Urdf.motion."""
    j = joint
    if j['type'] in ('revolute', 'continuous'):
        return (rod(j['axis'], v), (0.0, 0.0, 0.0))
    if j['type'] == 'prismatic':
        return (I3, mul(j['axis'], v * 1000.0))
    return (I3, (0.0, 0.0, 0.0))


def joint_frame(urdf, name, q):
    """World frame of joint `name` (after its origin, before its own motion) at q
    {joint: rad}, and its world axis. Source: score_arm.Urdf.joint_frame."""
    T = (I3, (0.0, 0.0, 0.0))
    for jn in urdf.chain(urdf.joints[name]['parent']):
        T = compose(T, urdf.joints[jn]['origin'])
        T = compose(T, motion(urdf.joints[jn], q.get(jn, 0.0)))
    T = compose(T, urdf.joints[name]['origin'])
    return T, mv(T[0], urdf.joints[name]['axis'])


def link_frame(urdf, link, q):
    """World frame of `link` at q {joint: rad}. Source: score_arm.Urdf.link_frame."""
    T = (I3, (0.0, 0.0, 0.0))
    for jn in urdf.chain(link):
        T = compose(T, urdf.joints[jn]['origin'])
        T = compose(T, motion(urdf.joints[jn], q.get(jn, 0.0)))
    return T


def body_transforms(axes, points, q):
    """The rigid transform of every device body at URDF angles q (rad, one per module): body 0
    is fixed, body i + 1 is turned by q[i] about the line through points[i] along axes[i]
    (both world, at home), after every earlier joint. Source: score_arm.Model.body_T."""
    T = (I3, (0.0, 0.0, 0.0))
    out = [T]
    for i in range(len(axes)):
        T = compose(T, rot_about_line(axes[i], points[i], q[i]))
        out.append(T)
    return out
