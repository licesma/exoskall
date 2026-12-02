"""Joint poses on a standard tool (EXO-816): pinocchio's forward kinematics, on the device URDF
the builder exports (export.py) and on the robot's own URDF.

Ours, kept: the pose text ("A4=-25,joint2=10" or one angle per joint), module labels to URDF
joint names, the out-of-range list. The reference pose is chosen in dump.py.

Units: the URDFs are metres and radians; callers give degrees and get millimetres. The
conversion is done here only (`MM_PER_M`, `math.radians`).

Body numbering (the device URDF, the builder's parts): body 0 is the base (module 1's stator
side); body k is what joint k turns and joint k+1 does not: module k's rotor parts, the link
or end link leaving it, module k+1's stator side.
"""
import math

import numpy as np

MM_PER_M = 1000.0
IDENT = (np.eye(3), np.zeros(3))


class Chain(object):
    """One URDF read by pinocchio. Poses are {joint name: deg}; joints not named stay at 0.
    A continuous joint (pinocchio's unbounded revolute, two coordinates cos, sin) is set from
    its angle too."""

    def __init__(self, urdf_path):
        import pinocchio as pin
        self.pin = pin
        self.path = urdf_path
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()

    def has(self, name):
        return self.model.existJointName(name)

    def joint(self, name):
        return self.model.joints[self.model.getJointId(name)]

    def is_revolute(self, name):
        """A revolute or continuous joint (pinocchio JointModelR*, JointModelRUB*,
        JointModelRevolute*)."""
        sn = self.joint(name).shortname()
        return sn.startswith('JointModelR')

    def q(self, deg_by_name):
        q = self.pin.neutral(self.model)
        for name, a in deg_by_name.items():
            j = self.joint(name)
            r = math.radians(float(a))
            if j.nq == 1:
                q[j.idx_q] = r
            elif j.nq == 2:
                q[j.idx_q], q[j.idx_q + 1] = math.cos(r), math.sin(r)
            else:
                raise ValueError('joint %s has %d coordinates' % (name, j.nq))
        return q

    def placements(self, deg_by_name, names):
        """{name: (R, t_mm)}: each joint's frame in world at the pose (pinocchio oMi)."""
        self.pin.forwardKinematics(self.model, self.data, self.q(deg_by_name))
        out = {}
        for n in names:
            M = self.data.oMi[self.model.getJointId(n)]
            out[n] = (np.array(M.rotation), np.array(M.translation) * MM_PER_M)
        return out

    def axes(self, deg_by_name, names):
        """{name: (unit axis in world, a point on it in mm)} at the pose: the angular part of
        the joint's column of the world Jacobian, and the joint frame's origin."""
        pin = self.pin
        self.pin.computeJointJacobians(self.model, self.data, self.q(deg_by_name))
        out = {}
        for n in names:
            jid = self.model.getJointId(n)
            J = pin.getJointJacobian(self.model, self.data, jid, pin.ReferenceFrame.WORLD)
            w = np.array(J[3:6, self.model.joints[jid].idx_v])
            out[n] = (w / np.linalg.norm(w), np.array(self.data.oMi[jid].translation) * MM_PER_M)
        return out

    def limits_deg(self, name):
        """The joint's (lower, upper) in deg, or None (continuous, or no finite limit)."""
        j = self.joint(name)
        if j.nq != 1:
            return None
        lo, hi = float(self.model.lowerPositionLimit[j.idx_q]), float(self.model.upperPositionLimit[j.idx_q])
        if not (math.isfinite(lo) and math.isfinite(hi)) or abs(lo) > 1e10 or abs(hi) > 1e10:
            return None
        return math.degrees(lo), math.degrees(hi)

    def effort_velocity(self, name):
        j = self.joint(name)
        return float(self.model.effortLimit[j.idx_v]), float(self.model.velocityLimit[j.idx_v])


def compose(A, B):
    """A after B: p -> A(B(p)); (R, t) pairs."""
    Ra, ta = np.asarray(A[0]), np.asarray(A[1])
    Rb, tb = np.asarray(B[0]), np.asarray(B[1])
    return Ra @ Rb, ta + Ra @ tb


def inverse(A):
    R, t = np.asarray(A[0]), np.asarray(A[1])
    return R.T, -R.T @ t


def apply(M, p):
    return np.asarray(M[0]) @ np.asarray(p, float) + np.asarray(M[1])


class Device(object):
    """The exported device URDF, posed by pinocchio. `labels` in module order, `names`
    {label: joint name} (the robot's names, which the device URDF uses)."""

    def __init__(self, urdf_path, labels, names):
        self.chain = Chain(urdf_path)
        self.labels = list(labels)
        self.names = dict(names)
        self.joint_names = [self.names[lab] for lab in self.labels]
        missing = [n for n in self.joint_names if not self.chain.has(n)]
        if missing:
            raise ValueError('the device URDF has no joint %s' % missing)
        p0 = self.chain.placements({}, self.joint_names)
        self.rest = [IDENT] + [p0[n] for n in self.joint_names]

    def by_name(self, q_deg):
        """{label: deg} to {joint name: deg}."""
        return dict((self.names[lab], v) for lab, v in q_deg.items() if lab in self.names)

    def placements(self, q_deg):
        """[(R, t_mm)] of every body's frame in world at the pose {label: deg} (body 0: the
        world frame). A part's mesh in its body frame is placed by these."""
        P = self.chain.placements(self.by_name(q_deg), self.joint_names)
        return [IDENT] + [P[n] for n in self.joint_names]

    def motions(self, q_deg):
        """[M_0 .. M_n]: the rigid motion (world to world) of every body from q = 0 to the
        pose, = placement at q after the inverse of the placement at q = 0. The B-rep parts
        (built in world at q = 0) are moved by these."""
        return [compose(P, inverse(R0)) for P, R0 in zip(self.placements(q_deg), self.rest)]


def out_of_range(robot, labels, names, q_deg):
    """[(label, angle, lower, upper)] of every joint outside the ROBOT's URDF limits at q."""
    out = []
    for lab in labels:
        lim = robot.limits_deg(names[lab])
        a = q_deg.get(lab, 0.0)
        if lim and not (lim[0] - 1e-9 <= a <= lim[1] + 1e-9):
            out.append((lab, a, lim[0], lim[1]))
    return out


def parse_pose(text, labels, names):
    """'A4=-25,A2=10' (labels or URDF joint names, deg) or '0,0,0,-25,0,0' (one angle per arm
    joint, in order). Returns {label: deg}."""
    out = {}
    if not text:
        return out

    def angle(v):
        try:
            a = float(v)
        except ValueError:
            raise ValueError('pose: %r is not a number' % v)
        if not math.isfinite(a):
            raise ValueError('pose: %r is not a finite angle' % v)
        return a
    items = [s.strip() for s in text.split(',') if s.strip()]
    if all('=' not in s for s in items):
        if len(items) != len(labels):
            raise ValueError('a pose vector needs %d angles (one per arm joint), got %d'
                             % (len(labels), len(items)))
        return dict((lab, angle(v)) for lab, v in zip(labels, items))
    by_name = dict((names[lab], lab) for lab in labels)
    for s in items:
        if s.count('=') != 1:
            raise ValueError('pose: %r is not label=deg' % s)
        k, v = s.split('=')
        k = k.strip()
        lab = k if k in labels else by_name.get(k)
        if lab is None:
            raise ValueError('pose: %r is neither a module label %s nor a joint name' % (k, labels))
        out[lab] = angle(v)
    return out
