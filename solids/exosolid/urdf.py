"""A small URDF reader and forward kinematics, standard library only.

Written for EXO-633 independently of fusion_scripts/BuildArm/armgen.py, so the module axes
measured on the solids are checked against a second implementation of the URDF chain.
Lengths here are mm (the URDF's metres times 1000), angles radians.
"""
import math
import xml.etree.ElementTree as ET


def rpy_matrix(r, p, y):
    """URDF rpy (fixed axes X, Y, Z): R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def axis_angle(axis, a):
    """Rotation matrix about a unit axis by angle a (right hand)."""
    x, y, z = axis
    c, s, C = math.cos(a), math.sin(a), 1.0 - math.cos(a)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return [x / n for x in v]


class Urdf(object):
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.joints, self.by_child = {}, {}
        for j in root.findall('joint'):
            o = j.find('origin')
            xyz = [0.0, 0.0, 0.0] if o is None or not o.get('xyz') else [float(v) for v in o.get('xyz').split()]
            rpy = [0.0, 0.0, 0.0] if o is None or not o.get('rpy') else [float(v) for v in o.get('rpy').split()]
            ax = j.find('axis')
            axis = [1.0, 0.0, 0.0] if ax is None or not ax.get('xyz') else [float(v) for v in ax.get('xyz').split()]
            lim = j.find('limit')
            lo = hi = None
            if lim is not None and lim.get('lower') is not None and lim.get('upper') is not None:
                lo, hi = float(lim.get('lower')), float(lim.get('upper'))
            row = {'name': j.get('name'), 'type': j.get('type'), 'parent': j.find('parent').get('link'),
                   'child': j.find('child').get('link'), 'xyz_mm': [1000.0 * v for v in xyz],
                   'R': rpy_matrix(*rpy), 'axis': unit(axis) if any(axis) else axis,
                   'lower': lo, 'upper': hi}
            self.joints[row['name']] = row
            self.by_child[row['child']] = row['name']

    def chain(self, joint):
        """The joints from the root down to `joint`, root first."""
        out, jn = [], joint
        while True:
            j = self.joints[jn]
            out.append(j)
            if j['parent'] not in self.by_child:
                break
            jn = self.by_child[j['parent']]
        return out[::-1]

    def joint_frame(self, joint, q=None):
        """World frame of `joint` (before its own rotation) with every moving joint above it at
        q {name: rad} (missing = 0): (R, t_mm, axis_world)."""
        q = q or {}
        R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        t = [0.0, 0.0, 0.0]
        ch = self.chain(joint)
        for k, j in enumerate(ch):
            o = mat_vec(R, j['xyz_mm'])
            t = [t[i] + o[i] for i in range(3)]
            R = mat_mul(R, j['R'])
            if k == len(ch) - 1:
                break
            a = q.get(j['name'], 0.0)
            if a and j['type'] in ('revolute', 'continuous'):
                R = mat_mul(R, axis_angle(j['axis'], a))
        return R, t, unit(mat_vec(R, j['axis']))
