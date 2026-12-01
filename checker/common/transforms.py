"""Vectors, rotations and rigid transforms, in plain tuples (millimetres, radians).

A vector is a 3-tuple; a rotation R is a 3x3 tuple of rows; a rigid transform T is the pair
(R, t) mapping p to R p + t. Composition reads left to right as in the URDF: compose(A, B)
applies B first, then A.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b, section "vectors and frames",
plus `mt`, `rot_log` and `frame_along`); same names, so rule code ported from the scorer reads
the same. Every function is pure.
"""
import math

I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
IDENTITY = (I3, (0.0, 0.0, 0.0))     # the identity transform (not in scorer-3; a named constant)


def add(a, b):
    """a + b. Source: score_arm.add."""
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    """a - b. Source: score_arm.sub."""
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, k):
    """a * k. Source: score_arm.mul."""
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    """Dot product. Source: score_arm.dot."""
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    """Cross product. Source: score_arm.cross."""
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    """Euclidean length. Source: score_arm.norm."""
    return math.sqrt(dot(a, a))


def unit(a):
    """a / |a|; raises ValueError on a zero vector (|a| < 1e-15). Source: score_arm.unit."""
    n = norm(a)
    if n < 1e-15:
        raise ValueError('zero vector')
    return (a[0] / n, a[1] / n, a[2] / n)


def mv(R, v):
    """R v. Source: score_arm.mv."""
    return (R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2])


def mtv(R, v):
    """R^T v (a world vector into the frame R). Source: score_arm.mtv."""
    return (R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2],
            R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2],
            R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2])


def mm(A, B):
    """Matrix product A B. Source: score_arm.mm."""
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))


def mt(R):
    """Transpose. Source: score_arm.mt."""
    return tuple(tuple(R[j][i] for j in range(3)) for i in range(3))


def col(R, j):
    """Column j of R (the frame's j-th axis in world). Source: score_arm.col."""
    return (R[0][j], R[1][j], R[2][j])


def from_cols(x, y, z):
    """The rotation whose columns are x, y, z. Source: score_arm.from_cols."""
    return ((x[0], y[0], z[0]), (x[1], y[1], z[1]), (x[2], y[2], z[2]))


def rod(axis, ang):
    """Rotation matrix about a unit axis by ang (rad), Rodrigues. Source: score_arm.rod."""
    x, y, z = axis
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def rpy(r, p, y):
    """URDF rpy: R = Rz(y) Ry(p) Rx(r). Source: score_arm.rpy."""
    return mm(mm(rod((0.0, 0.0, 1.0), y), rod((0.0, 1.0, 0.0), p)), rod((1.0, 0.0, 0.0), r))


def compose(A, B):
    """(R, t) o (R, t): apply B, then A. Source: score_arm.compose."""
    return (mm(A[0], B[0]), add(mv(A[0], B[1]), A[1]))


def xf(T, p):
    """T applied to the point p. Source: score_arm.xf."""
    return add(mv(T[0], p), T[1])


def rot_about_line(axis, point, ang):
    """The rigid transform turning by ang (rad) about the line through `point` along the unit
    `axis`. Source: score_arm.rot_about_line."""
    R = rod(axis, ang)
    return (R, sub(point, mv(R, point)))


def wrap180(a):
    """An angle in degrees wrapped into [-180, 180). Source: score_arm.wrap180."""
    a = math.fmod(a + 180.0, 360.0)
    if a < 0:
        a += 360.0
    return a - 180.0


def rot_log(R):
    """Axis-angle vector of a rotation matrix (rad); exact near a half turn from the diagonal.
    Source: score_arm.rot_log."""
    c = max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1.0) / 2.0))
    a = math.acos(c)
    if a < 1e-9:
        return (0.0, 0.0, 0.0)
    if math.pi - a < 1e-6:
        # near a half turn: axis from the diagonal
        x = math.sqrt(max(0.0, (R[0][0] + 1.0) / 2.0))
        y = math.sqrt(max(0.0, (R[1][1] + 1.0) / 2.0))
        z = math.sqrt(max(0.0, (R[2][2] + 1.0) / 2.0))
        if x >= y and x >= z:
            y, z = math.copysign(y, R[0][1]), math.copysign(z, R[0][2])
        elif y >= z:
            x, z = math.copysign(x, R[0][1]), math.copysign(z, R[1][2])
        else:
            x, y = math.copysign(x, R[0][2]), math.copysign(y, R[1][2])
        return mul(unit((x, y, z)), a)
    k = a / (2.0 * math.sin(a))
    return ((R[2][1] - R[1][2]) * k, (R[0][2] - R[2][0]) * k, (R[1][0] - R[0][1]) * k)


def frame_along(z, hint=(1.0, 0.0, 0.0)):
    """A rotation whose third column is z (unit), its first column `hint` made square to z
    (world y if hint is along z). Source: score_arm.frame_along."""
    z = unit(z)
    x = sub(hint, mul(z, dot(hint, z)))
    if norm(x) < 1e-6:
        x = sub((0.0, 1.0, 0.0), mul(z, z[1]))
    x = unit(x)
    return from_cols(x, cross(z, x), z)


def frame_of(m):
    """The rigid transform of a dumped frame record {'R': 3x3 rows, 't': 3} as float tuples.
    Source: score_arm.frame_of."""
    R = tuple(tuple(float(v) for v in row) for row in m['R'])
    return (R, tuple(float(v) for v in m['t']))
