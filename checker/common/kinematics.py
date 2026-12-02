"""Forward kinematics: the robot's (from its URDF) and the exoskeleton's (from its modules).

Robot (EXO-885: pinocchio). `link_frame` and `joint_frame` pose the URDF with pinocchio's
forward kinematics, on a pinocchio model built once per URDF (`robot_model`) from the file's
kinematics: every <link> by name and every <joint> with its type, parent, child, <origin> and
<axis> as written, its <limit> bounds as written (0 where left out) and the effort and velocity
urdfdom insists on but kinematics never reads (a URDF that leaves them out, or a revolute joint
without <limit>, is a URDF the checker still has to read and judge; urdfdom would refuse it).
Joint values are radians (metres for a prismatic joint), keyed by joint name; a joint not given
is 0; a continuous joint is turned through pinocchio's (cos, sin). Frames come back as the
checker's rigid transforms (rows of R, t in millimetres). The checker's own walk of the tree
agreed with pinocchio to 1.13e-12 mm on 33,431 link frames of the 30 corpus arms (EXO-895).

Exoskeleton (EXO-885: pinocchio). The device is a chain of rigid bodies: body 0 is the base,
body i + 1 turns about module i's axis line, on the device's OWN axes (unit direction, a point
on the line), in URDF angles: what scorer-3's Model.body_T did as a product of exponentials.
`DeviceModel` is that chain as a pinocchio model (joint i a RevoluteUnaligned joint at module
i's axis point, along its axis), optionally carrying a flange frame on its last body:
`bodies(q)` every body's transform (home world coordinates to world), `flange(q)` and
`jacobian(q)` (the flange's, in the world's axes). `body_transforms` keeps one DeviceModel per
set of axes. Agreement with the product of exponentials: 1.16e-12 mm on 47,235 body frames of
38 stored dumps (EXO-895).

Sources: scorer-3 (tools/score_arm.py at df7949b): `Urdf.joint_frame`, `Urdf.link_frame` and
`Model.body_T`, all now pinocchio's. `urdf` is a checker.common.urdf.Urdf.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin

from .transforms import IDENTITY

URDF_FILLED_EFFORT = '0'      # what urdfdom demands of a <limit> and kinematics never reads
URDF_FILLED_VELOCITY = '0'


def kinematic_urdf(path):
    """The URDF's kinematics as URDF text for pinocchio: links by name; joints with their type,
    parent, child, origin and axis as the file writes them; each revolute or prismatic joint a
    <limit> with the file's bounds (0 where left out) and the effort and velocity urdfdom asks
    for (URDF_FILLED_*)."""
    root = ET.parse(path).getroot()
    out = ET.Element('robot', name=root.get('name') or 'robot')
    for link in root.findall('link'):
        ET.SubElement(out, 'link', name=link.get('name'))
    for j in root.findall('joint'):
        e = ET.SubElement(out, 'joint', name=j.get('name'), type=j.get('type'))
        for tag in ('parent', 'child', 'origin', 'axis'):
            el = j.find(tag)
            if el is not None:
                ET.SubElement(e, tag, dict(el.attrib))
        if j.get('type') in ('revolute', 'prismatic'):
            lim = j.find('limit')
            attrs = {'lower': '0', 'upper': '0'}
            if lim is not None:
                attrs.update((k, v) for k, v in lim.attrib.items() if k in ('lower', 'upper'))
            attrs.update(effort=URDF_FILLED_EFFORT, velocity=URDF_FILLED_VELOCITY)
            ET.SubElement(e, 'limit', attrs)
    return ET.tostring(out, encoding='unicode')


class RobotModel(object):
    """A URDF's pinocchio model and data, its configuration from a {joint: value} dict."""

    def __init__(self, path):
        self.model = pin.buildModelFromXML(kinematic_urdf(path))
        self.data = self.model.createData()
        self.joint = {}
        for jid in range(1, self.model.njoints):
            jm = self.model.joints[jid]
            self.joint[self.model.names[jid]] = (jm.idx_q, jm.nq, jid)

    def configuration(self, q):
        x = pin.neutral(self.model)
        for name, v in q.items():
            got = self.joint.get(name)
            if got is None:
                continue
            idx, nq, _jid = got
            if nq == 1:
                x[idx] = v
            else:                                  # continuous: (cos, sin)
                x[idx:idx + 2] = (math.cos(v), math.sin(v))
        return x

    def frame_id(self, name, kind):
        fid = self.model.getFrameId(name, kind)
        if fid >= self.model.nframes:
            raise KeyError('%s: no such %s in the URDF' % (
                name, 'link' if kind == pin.BODY else 'joint'))
        return fid


def robot_model(urdf):
    """The pinocchio model of a parsed URDF, built once and kept on it."""
    rm = getattr(urdf, '_pinocchio', None)
    if rm is None:
        rm = urdf._pinocchio = RobotModel(urdf.path)
    return rm


def as_transform(M):
    """A pinocchio SE3 (metres) as the checker's rigid transform (rows of R, t in mm)."""
    R = M.rotation
    t = M.translation * 1000.0
    return (tuple(tuple(float(v) for v in row) for row in R),
            (float(t[0]), float(t[1]), float(t[2])))


def link_frame(urdf, link, q):
    """World frame of `link` at q {joint: rad}; KeyError for a link the URDF does not have.
    Source: score_arm.Urdf.link_frame (pinocchio's forward kinematics)."""
    rm = robot_model(urdf)
    fid = rm.frame_id(link, pin.BODY)
    pin.forwardKinematics(rm.model, rm.data, rm.configuration(q))
    return as_transform(pin.updateFramePlacement(rm.model, rm.data, fid))


def joint_frame(urdf, name, q):
    """World frame of joint `name` (after its origin, before its own motion) at q {joint:
    rad}, and its world axis (the URDF axis, unit). Source: score_arm.Urdf.joint_frame."""
    rm = robot_model(urdf)
    x = rm.configuration(q)
    pin.forwardKinematics(rm.model, rm.data, x)
    got = rm.joint.get(name)
    if got is not None:                       # a moving joint: its parent's frame and origin
        jid = got[2]
        M = rm.data.oMi[rm.model.parents[jid]] * rm.model.jointPlacements[jid]
    else:                                     # a fixed joint: its frame
        M = pin.updateFramePlacement(rm.model, rm.data, rm.frame_id(name, pin.FIXED_JOINT))
    T = as_transform(M)
    a = urdf.joints[name]['axis']
    w = M.rotation @ np.asarray(a, float)
    return T, (float(w[0]), float(w[1]), float(w[2]))


class DeviceModel(object):
    """The device as a pinocchio model (module docstring). `axes` unit directions and `points`
    points on the axis lines (mm), world, at home; `flange_home` the flange's home frame (the
    checker's rigid transform) to carry on the last body, or None. Lengths are metres
    (`unit` 1000 mm a metre), or millimetres with unit 1.0 (a collision scene of coal shapes
    in millimetres: checker.common.model.Scene); `bodies` and `pose` answer in
    millimetres only for the default."""

    def __init__(self, axes, points, flange_home=None, unit=1000.0):
        m = pin.Model()
        parent, prev = 0, np.zeros(3)
        self.offsets = []
        for i, (a, p) in enumerate(zip(axes, points)):
            p = np.asarray(p, float) / unit
            parent = m.addJoint(parent, pin.JointModelRevoluteUnaligned(np.asarray(a, float)),
                                pin.SE3(np.eye(3), p - prev), 'module_%d' % i)
            self.offsets.append(pin.SE3(np.eye(3), -p))
            prev = p
        self.flange_id = None
        if flange_home is not None:
            R, t = flange_home
            home = pin.SE3(np.asarray(R, float), np.asarray(t, float) / unit)
            self.flange_id = m.addFrame(pin.Frame('flange', parent, 0,
                                                  pin.SE3(np.eye(3), -prev) * home,
                                                  pin.FrameType.OP_FRAME))
        self.model, self.n = m, len(self.offsets)
        self.data = m.createData()

    def _fk(self, q):
        pin.forwardKinematics(self.model, self.data, np.asarray(q, float))

    def _bodies(self):
        return [IDENTITY] + [as_transform(self.data.oMi[i + 1] * self.offsets[i])
                             for i in range(self.n)]

    def bodies(self, q):
        """Every body's rigid transform at URDF angles q (rad), body 0 the identity."""
        self._fk(q)
        return self._bodies()

    def flange(self, q):
        """The flange frame at q (rad) as a pinocchio SE3 (metres)."""
        self._fk(q)
        return pin.updateFramePlacement(self.model, self.data, self.flange_id)

    def pose(self, q):
        """(every body's transform, the flange frame as the checker's transform) at q (rad)."""
        self._fk(q)
        return self._bodies(), as_transform(
            pin.updateFramePlacement(self.model, self.data, self.flange_id))

    def jacobian(self, q):
        """The flange's 6 x n Jacobian at q (rad), in the world's axes at the flange's origin
        (rows: linear in m per rad, then angular)."""
        return pin.computeFrameJacobian(self.model, self.data, np.asarray(q, float),
                                        self.flange_id, pin.LOCAL_WORLD_ALIGNED)


_DEVICES = {}
DEVICE_CACHE = 64             # device models kept by body_transforms (one per planned arm)


def body_transforms(axes, points, q):
    """The rigid transform of every device body at URDF angles q (rad, one per module): body 0
    is fixed, body i + 1 is turned by q[i] about the line through points[i] along axes[i]
    (both world, at home), after every earlier joint. Source: score_arm.Model.body_T (now a
    pinocchio DeviceModel)."""
    key = (tuple(tuple(a) for a in axes), tuple(tuple(p) for p in points))
    dm = _DEVICES.get(key)
    if dm is None:
        if len(_DEVICES) >= DEVICE_CACHE:
            _DEVICES.clear()
        dm = _DEVICES[key] = DeviceModel(axes, points)
    return dm.bodies(q)
