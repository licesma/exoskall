"""EXO-515 scratch: tiny linear algebra and URDF forward kinematics, written for the review.
Shares nothing with the generator (armgen / sweepgen / pairgen / pair_property_test)."""
import math
import xml.etree.ElementTree as ET


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return (a[0] / n, a[1] / n, a[2] / n)


def ang(a, b):
    return math.atan2(norm(cross(a, b)), dot(a, b))


I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def mm(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))


def mv(A, v):
    return tuple(A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3))


def tr(A):
    return tuple(tuple(A[j][i] for j in range(3)) for i in range(3))


def col(A, j):
    return (A[0][j], A[1][j], A[2][j])


def from_cols(x, y, z):
    return tuple((x[i], y[i], z[i]) for i in range(3))


def rot_axis(axis, a):
    """Rodrigues rotation matrix."""
    x, y, z = unit(axis)
    c, s = math.cos(a), math.sin(a)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def rpy(r, p, y):
    """URDF fixed-axis roll, pitch, yaw: R = Rz(y) Ry(p) Rx(r)."""
    return mm(rot_axis((0, 0, 1), y), mm(rot_axis((0, 1, 0), p), rot_axis((1, 0, 0), r)))


# a rigid transform is (R, t): p -> R p + t
def tmul(A, B):
    return (mm(A[0], B[0]), add(mv(A[0], B[1]), A[1]))


def tinv(A):
    Rt = tr(A[0])
    return (Rt, mul(mv(Rt, A[1]), -1.0))


def tapply(A, p):
    return add(mv(A[0], p), A[1])


TID = (I3, (0.0, 0.0, 0.0))


class Urdf(object):
    """Joints of a URDF (text only) and forward kinematics."""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.joints = {}
        self.order = []
        for j in root.findall('joint'):
            o = j.find('origin')
            xyz = tuple(float(v) for v in (o.get('xyz') or '0 0 0').split()) if o is not None \
                else (0.0, 0.0, 0.0)
            ang_ = tuple(float(v) for v in (o.get('rpy') or '0 0 0').split()) if o is not None \
                else (0.0, 0.0, 0.0)
            ax = j.find('axis')
            axis = tuple(float(v) for v in ax.get('xyz').split()) if ax is not None \
                else (1.0, 0.0, 0.0)
            lim = j.find('limit')
            lo = float(lim.get('lower')) if lim is not None and lim.get('lower') is not None \
                else None
            hi = float(lim.get('upper')) if lim is not None and lim.get('upper') is not None \
                else None
            self.joints[j.get('name')] = {
                'name': j.get('name'), 'type': j.get('type'),
                'parent': j.find('parent').get('link'), 'child': j.find('child').get('link'),
                'xyz': xyz, 'rpy': ang_, 'axis': axis, 'lower': lo, 'upper': hi}
            self.order.append(j.get('name'))
        self.by_child = dict((j['child'], j['name']) for j in self.joints.values())
        children = set(self.by_child)
        parents = set(j['parent'] for j in self.joints.values())
        self.roots = sorted(parents - children)

    def chain_to(self, joint_name):
        """Joint names from the root down to and including `joint_name`."""
        out, n = [], joint_name
        while True:
            out.append(n)
            p = self.joints[n]['parent']
            if p not in self.by_child:
                break
            n = self.by_child[p]
        return out[::-1]

    def fk(self, joint_name, q=None):
        """World pose of the joint. Returns (T_before, axis_world, origin_world, T_child):
        T_before is the joint frame before its own motion, T_child the child link frame."""
        q = q or {}
        T = TID
        Tb = TID
        for n in self.chain_to(joint_name):
            j = self.joints[n]
            Tb = tmul(T, (rpy(*j['rpy']), j['xyz']))
            v = q.get(n, 0.0)
            if j['type'] in ('revolute', 'continuous'):
                T = tmul(Tb, (rot_axis(j['axis'], v), (0.0, 0.0, 0.0)))
            elif j['type'] == 'prismatic':
                T = tmul(Tb, (I3, mul(unit(j['axis']), v)))
            else:
                T = Tb
        j = self.joints[joint_name]
        axis_w = mv(Tb[0], unit(j['axis']))
        return Tb, axis_w, Tb[1], T
