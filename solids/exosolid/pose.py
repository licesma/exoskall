"""Joint poses: the planner's own model (rangegate.motions), product of exponentials.

Body 0 is the base (module 1's stator side); body k turns with URDF joint k's child: module
k's rotor parts, the link (or end link) leaving joint k, module k+1's stator side. Body k
moves by exp(xi_1 q_1) ... exp(xi_k q_k), each xi the URDF joint axis through the joint
origin at q = 0, which is where the plan's frames are drawn.
"""
import math

from . import geom as G
from . import urdf as U

IDENT = ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0, 0.0, 0.0])


def compose(A, B):
    """A after B: p -> A(B(p))."""
    Ra, ta = A
    Rb, tb = B
    R = U.mat_mul(Ra, Rb)
    t = [ta[i] + sum(Ra[i][k] * tb[k] for k in range(3)) for i in range(3)]
    return R, t


def apply(M, p):
    R, t = M
    return [t[i] + sum(R[i][k] * p[k] for k in range(3)) for i in range(3)]


def apply_dir(M, v):
    R, _t = M
    return [sum(R[i][k] * v[k] for k in range(3)) for i in range(3)]


class Kinematics(object):
    def __init__(self, urdf, modules):
        self.urdf = urdf
        self.labels = [m['label'] for m in modules]
        self.names = dict((m['label'], m['joint']) for m in modules)
        self.axes = {}
        for lab in self.labels:
            _R, o, ax = urdf.joint_frame(self.names[lab])
            self.axes[lab] = (o, ax)

    def motions(self, q_deg):
        """[M_0 .. M_n] for joint angles {label: deg} (missing = 0)."""
        out = [IDENT]
        M = IDENT
        for lab in self.labels:
            o, ax = self.axes[lab]
            a = math.radians(q_deg.get(lab, 0.0))
            Rq = U.axis_angle(ax, a)
            step = (Rq, G.v_sub(o, U.mat_vec(Rq, o)))
            M = compose(M, step)
            out.append(M)
        return out

    def limits_deg(self, lab):
        """The URDF joint's (lower, upper) in deg, or None (continuous, or no <limit>)."""
        j = self.urdf.joints[self.names[lab]]
        if j['lower'] is None or j['type'] == 'continuous':
            return None
        return math.degrees(j['lower']), math.degrees(j['upper'])

    def out_of_range(self, q_deg):
        """[(label, angle, lower, upper)] of every joint outside its URDF limits at q."""
        out = []
        for lab in self.labels:
            lim = self.limits_deg(lab)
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
