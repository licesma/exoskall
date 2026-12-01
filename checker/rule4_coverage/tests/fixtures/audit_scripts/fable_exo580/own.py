"""EXO-580: an independent re-implementation used to check score_arm.py by hand.

Nothing here is imported from tools/score_arm.py or fusion_scripts. Own URDF reader and
forward kinematics, own device kinematics from the plan dump, own stop travel, own inverse
kinematics, own collision test (surface points of one part inside the exact solid of another:
no GJK, no convex pieces).
"""
import json
import math
import random
import xml.etree.ElementTree as ET


# ---------- small linear algebra (3-lists, 3x3 row lists) ----------
def vadd(a, b): return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
def vsub(a, b): return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
def vmul(a, k): return [a[0] * k, a[1] * k, a[2] * k]
def vdot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def vcross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
def vnorm(a): return math.sqrt(vdot(a, a))
def vunit(a):
    n = vnorm(a)
    return [a[0] / n, a[1] / n, a[2] / n]
def mmul(A, B): return [[A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] for j in range(3)] for i in range(3)]
def mvec(A, v): return [A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3)]
def mT(A): return [[A[j][i] for j in range(3)] for i in range(3)]
EYE = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def axis_rot(axis, ang):
    """Rotation by ang about a unit axis: I + sin K + (1 - cos) K^2."""
    x, y, z = axis
    K = [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]]
    K2 = mmul(K, K)
    s, c = math.sin(ang), 1.0 - math.cos(ang)
    return [[EYE[i][j] + s * K[i][j] + c * K2[i][j] for j in range(3)] for i in range(3)]


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def tcomp(A, B):
    return (mmul(A[0], B[0]), vadd(mvec(A[0], B[1]), A[1]))


def tinv(A):
    Rt = mT(A[0])
    return (Rt, vmul(mvec(Rt, A[1]), -1.0))


def tapply(A, p):
    R, t = A
    return [R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2] + t[0],
            R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2] + t[1],
            R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2] + t[2]]


def rot_angle(R):
    c = (R[0][0] + R[1][1] + R[2][2] - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, c)))


def rot_vec(R):
    a = rot_angle(R)
    if a < 1e-10:
        return [0.0, 0.0, 0.0]
    if math.pi - a < 1e-5:
        # half turn: axis from R + I
        M = [[R[i][j] + EYE[i][j] for j in range(3)] for i in range(3)]
        k = max(range(3), key=lambda i: M[i][i])
        ax = vunit([M[0][k], M[1][k], M[2][k]])
        return vmul(ax, a)
    f = a / (2.0 * math.sin(a))
    return [(R[2][1] - R[1][2]) * f, (R[0][2] - R[2][0]) * f, (R[1][0] - R[0][1]) * f]


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


# ---------- the robot from its URDF ----------
class Robot(object):
    def __init__(self, path, arm_joints, tip_link):
        root = ET.parse(path).getroot()
        self.j = {}
        self.parent_of = {}
        for e in root.iter('joint'):
            if e.find('parent') is None:
                continue
            o = e.find('origin')
            xyz = [0.0, 0.0, 0.0]
            rpy = [0.0, 0.0, 0.0]
            if o is not None:
                if o.get('xyz'):
                    xyz = [1000.0 * float(v) for v in o.get('xyz').split()]
                if o.get('rpy'):
                    rpy = [float(v) for v in o.get('rpy').split()]
            a = e.find('axis')
            axis = [1.0, 0.0, 0.0]
            if a is not None and a.get('xyz'):
                axis = [float(v) for v in a.get('xyz').split()]
                if vnorm(axis) > 0:
                    axis = vunit(axis)
            lim = e.find('limit')
            lo = hi = None
            if e.get('type') == 'revolute' and lim is not None and lim.get('lower') is not None:
                lo, hi = math.degrees(float(lim.get('lower'))), math.degrees(float(lim.get('upper')))
            name = e.get('name')
            self.j[name] = dict(type=e.get('type'), T=(rpy_R(*rpy), xyz), axis=axis, lo=lo, hi=hi,
                                parent=e.find('parent').get('link'), child=e.find('child').get('link'))
            self.parent_of[e.find('child').get('link')] = name
        self.arm = list(arm_joints)
        self.tip = tip_link
        ch = []
        link = tip_link
        while link in self.parent_of:
            jn = self.parent_of[link]
            ch.append(jn)
            link = self.j[jn]['parent']
        self.chain = ch[::-1]
        self.limits = [(self.j[n]['lo'], self.j[n]['hi']) for n in self.arm]

    def fk(self, qdeg):
        """Tip frame (R, t mm) at arm angles qdeg; also each arm joint's world axis line."""
        q = dict(zip(self.arm, qdeg))
        T = (EYE, [0.0, 0.0, 0.0])
        lines = {}
        for jn in self.chain:
            J = self.j[jn]
            T = tcomp(T, J['T'])
            if jn in q:
                lines[jn] = (T[1], mvec(T[0], J['axis']))
                if J['type'] in ('revolute', 'continuous'):
                    T = tcomp(T, (axis_rot(J['axis'], math.radians(q[jn])), [0.0, 0.0, 0.0]))
        return T, lines


# ---------- the device from the plan dump ----------
class Device(object):
    def __init__(self, dump, robot):
        self.dump = dump
        self.mods = dump['modules']
        self.n = len(self.mods)
        self.pt = [list(m['t']) for m in self.mods]
        self.ax = [vmul([m['R'][0][2], m['R'][1][2], m['R'][2][2]], float(m['axis_sign'])) for m in self.mods]
        self.tip0 = robot.fk([0.0] * self.n)[0]
        self.stops = self._stops()

    def _stops(self):
        """Own stop travel: the link's stop block (centre c, half h in module a's frame at
        q = 0, turning by sign * q) against the module's joint stop sector."""
        js = self.dump['module']['joint_stop']
        m0 = (js['lo_deg'] + js['hi_deg']) / 2.0
        hw = (js['hi_deg'] - js['lo_deg']) / 2.0
        by_a = dict((L['a'], L) for L in self.dump['links'] if L['status'] == 'planned')
        out = []
        for m in self.mods:
            L = by_a.get(m['label'])
            sb = None if L is None else L.get('stop_block')
            if not sb:
                out.append(None)
                continue
            s = float(m['axis_sign'])
            c, h = sb['centre_deg'], sb['half_deg']
            # free while |wrap(c + s q - m0)| >= hw + h ; q = 0 assumed free
            d0 = wrap(c - m0)
            # going up in s*q the block angle increases
            up = (360.0 - (hw + h)) - (d0 % 360.0)          # travel of (s q) until contact from below
            dn = (d0 % 360.0) - (hw + h)                     # travel downward until contact
            lo, hi = (-dn, up) if s > 0 else (-up, dn)
            out.append((lo, hi))
        return out

    def body_T(self, qdeg):
        T = (EYE, [0.0, 0.0, 0.0])
        out = [T]
        for i in range(self.n):
            R = axis_rot(self.ax[i], math.radians(qdeg[i]))
            Ti = (R, vsub(self.pt[i], mvec(R, self.pt[i])))
            T = tcomp(T, Ti)
            out.append(T)
        return out

    def fk(self, qdeg):
        Ts = self.body_T(qdeg)
        return tcomp(Ts[-1], self.tip0), Ts

    def jac(self, qdeg, Ts, tip):
        cols = []
        for i in range(self.n):
            w = mvec(Ts[i][0], self.ax[i])
            p = tapply(Ts[i], self.pt[i])
            cols.append((vcross(w, vsub(tip[1], p)), w))
        return cols


def solve(A, b):
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-14:
            return None
        M[c], M[p] = M[p], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            if f != 0.0:
                for k in range(c, n + 1):
                    M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
    return x


ROT_W = 100.0     # mm per rad in the stacked error


def pose_err(T, target):
    ep = vsub(target[1], T[1])
    er = rot_vec(mmul(target[0], mT(T[0])))
    return ep, er


def ik(dev, target, q0, iters=60, lam=1.0, box=None, tol_mm=1e-3, tol_rad=1e-5):
    """Levenberg-Marquardt on the device's own axes. box: per joint (lo, hi) or None (free),
    enforced by clamping each step. Returns (q, pos err mm, rot err deg)."""
    q = list(q0)
    n = dev.n
    for _ in range(iters):
        T, Ts = dev.fk(q)
        ep, er = pose_err(T, target)
        pe, re_ = vnorm(ep), vnorm(er)
        if pe < tol_mm and re_ < tol_rad:
            break
        cols = dev.jac(q, Ts, T)
        e = ep + vmul(er, ROT_W)
        J = [[(cols[k][0][r] if r < 3 else cols[k][1][r - 3] * ROT_W) for k in range(n)] for r in range(6)]
        A = [[sum(J[r][k] * J[s][k] for k in range(n)) + (lam * lam if r == s else 0.0) for s in range(6)] for r in range(6)]
        y = solve(A, e)
        if y is None:
            break
        dq = [sum(J[r][k] * y[r] for r in range(6)) for k in range(n)]
        m = max(abs(v) for v in dq)
        if m > 0.35:
            dq = [v * 0.35 / m for v in dq]
        q = [q[k] + math.degrees(dq[k]) for k in range(n)]
        if box is not None:
            q = clamp_box(q, box)
    T, _ = dev.fk(q)
    ep, er = pose_err(T, target)
    return q, vnorm(ep), math.degrees(vnorm(er))


def clamp_box(q, box):
    out = []
    for v, b in zip(q, box):
        if b is None:
            out.append(wrap(v))
        else:
            w = wrap(v) if (b[1] - b[0]) < 360.0 else v
            out.append(min(max(w, b[0]), b[1]))
    return out


def in_box(q, box, eps=1e-6):
    for v, b in zip(q, box):
        if b is None:
            continue
        w = wrap(v)
        if not (b[0] - eps <= w <= b[1] + eps):
            # try the other turns
            ok = False
            for k in (-1, 1):
                if b[0] - eps <= w + 360.0 * k <= b[1] + eps:
                    ok = True
            if not ok:
                return False
    return True


# ---------- own collision model: exact solids, surface points ----------
class Solid(object):
    """kind: 'cyl' (r, z0, z1), 'box' (hx, hy, hz), 'sector' (r_in, r_out, a_lo, a_hi deg, z0, z1),
    'prism' (poly, z0, z1), in a local frame (R, t) fixed to its body at the home pose;
    'ribbon' (segments in home coordinates, W, T)."""

    def __init__(self, name, kind, dims, frame, h):
        self.name, self.kind, self.dims, self.frame = name, kind, dims, frame
        self.inv = None if frame is None else tinv(frame)
        if kind == 'prism':
            poly = dims[0]
            self.bb = (min(p[0] for p in poly), max(p[0] for p in poly),
                       min(p[1] for p in poly), max(p[1] for p in poly))
        self.pts = self._points(h)
        cx = sum(p[0] for p in self.pts) / len(self.pts)
        cy = sum(p[1] for p in self.pts) / len(self.pts)
        cz = sum(p[2] for p in self.pts) / len(self.pts)
        self.c = [cx, cy, cz]
        self.r = max(vnorm(vsub(p, self.c)) for p in self.pts) + h

    # -- inside test, p in the body's home coordinates; e > 0 shrinks the solid --
    def inside(self, p, e=0.05):
        k = self.kind
        if k == 'ribbon':
            return ribbon_inside(self.dims, p, e)
        q = tapply(self.inv, p)
        if k == 'cyl':
            r, z0, z1 = self.dims
            return z0 + e <= q[2] <= z1 - e and q[0] * q[0] + q[1] * q[1] <= (r - e) * (r - e)
        if k == 'box':
            return abs(q[0]) <= self.dims[0] - e and abs(q[1]) <= self.dims[1] - e and abs(q[2]) <= self.dims[2] - e
        if k == 'sector':
            ri, ro, a0, a1, z0, z1 = self.dims
            if not (z0 + e <= q[2] <= z1 - e):
                return False
            rho = math.hypot(q[0], q[1])
            if not (ri + e <= rho <= ro - e):
                return False
            a = math.degrees(math.atan2(q[1], q[0]))
            mid, half = (a0 + a1) / 2.0, (a1 - a0) / 2.0
            return abs(wrap(a - mid)) <= half - math.degrees(e / max(rho, 1e-9))
        if k == 'prism':
            poly, z0, z1 = self.dims
            if not (z0 + e <= q[2] <= z1 - e):
                return False
            x, y = q[0], q[1]
            bb = self.bb
            if x < bb[0] or x > bb[1] or y < bb[2] or y > bb[3]:
                return False
            ins = False
            n = len(poly)
            x0, y0 = poly[-1]
            for i in range(n):
                x1, y1 = poly[i]
                if (y0 > y) != (y1 > y):
                    if x0 + (y - y0) * (x1 - x0) / (y1 - y0) > x:
                        ins = not ins
                x0, y0 = x1, y1
            if not ins:
                return False
            if e > 0:
                # at least e from the outline
                x0, y0 = poly[-1]
                for i in range(n):
                    x1, y1 = poly[i]
                    dx, dy = x1 - x0, y1 - y0
                    L2 = dx * dx + dy * dy
                    t = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
                    if (x - x0 - t * dx) ** 2 + (y - y0 - t * dy) ** 2 < e * e:
                        return False
                    x0, y0 = x1, y1
            return True
        raise ValueError(k)

    def _points(self, h):
        k = self.kind
        loc = []
        if k == 'ribbon':
            return ribbon_points(self.dims, h)
        if k == 'cyl':
            r, z0, z1 = self.dims
            nz = max(2, int(math.ceil((z1 - z0) / h)) + 1)
            na = max(8, int(math.ceil(2 * math.pi * r / h)))
            for iz in range(nz):
                z = z0 + (z1 - z0) * iz / (nz - 1.0)
                for ia in range(na):
                    a = 2 * math.pi * ia / na
                    loc.append([r * math.cos(a), r * math.sin(a), z])
            nr = max(1, int(math.ceil(r / h)))
            for z in (z0, z1):
                loc.append([0.0, 0.0, z])
                for ir in range(1, nr):
                    rr = r * ir / nr
                    na2 = max(6, int(math.ceil(2 * math.pi * rr / h)))
                    for ia in range(na2):
                        a = 2 * math.pi * ia / na2
                        loc.append([rr * math.cos(a), rr * math.sin(a), z])
        elif k == 'box':
            hx, hy, hz = self.dims
            def lin(a, b):
                m = max(2, int(math.ceil((b - a) / h)) + 1)
                return [a + (b - a) * i / (m - 1.0) for i in range(m)]
            xs, ys, zs = lin(-hx, hx), lin(-hy, hy), lin(-hz, hz)
            for x in xs:
                for y in ys:
                    loc.append([x, y, -hz]); loc.append([x, y, hz])
            for x in xs:
                for z in zs:
                    loc.append([x, -hy, z]); loc.append([x, hy, z])
            for y in ys:
                for z in zs:
                    loc.append([-hx, y, z]); loc.append([hx, y, z])
        elif k == 'sector':
            ri, ro, a0, a1, z0, z1 = self.dims
            nr = max(2, int(math.ceil((ro - ri) / h)) + 1)
            nz = max(2, int(math.ceil((z1 - z0) / h)) + 1)
            for ir in range(nr):
                rr = ri + (ro - ri) * ir / (nr - 1.0)
                na = max(2, int(math.ceil(math.radians(a1 - a0) * rr / h)) + 1)
                for ia in range(na):
                    a = math.radians(a0 + (a1 - a0) * ia / (na - 1.0))
                    for iz in range(nz):
                        z = z0 + (z1 - z0) * iz / (nz - 1.0)
                        loc.append([rr * math.cos(a), rr * math.sin(a), z])
        elif k == 'prism':
            poly, z0, z1 = self.dims
            nz = max(2, int(math.ceil((z1 - z0) / h)) + 1)
            n = len(poly)
            # walls: walk the outline at spacing h
            for i in range(n):
                a, b = poly[i], poly[(i + 1) % n]
                L = math.hypot(b[0] - a[0], b[1] - a[1])
                m = max(1, int(math.ceil(L / h)))
                for s in range(m):
                    x = a[0] + (b[0] - a[0]) * s / float(m)
                    y = a[1] + (b[1] - a[1]) * s / float(m)
                    for iz in range(nz):
                        loc.append([x, y, z0 + (z1 - z0) * iz / (nz - 1.0)])
            # faces: grid points inside the outline
            bb = self.bb
            x = bb[0]
            save = self.inv
            while x <= bb[1]:
                y = bb[2]
                while y <= bb[3]:
                    if poly_inside(poly, x, y):
                        loc.append([x, y, z0]); loc.append([x, y, z1])
                    y += h
                x += h
        return [tapply(self.frame, p) for p in loc]


def poly_inside(poly, x, y):
    ins = False
    n = len(poly)
    x0, y0 = poly[-1]
    for i in range(n):
        x1, y1 = poly[i]
        if (y0 > y) != (y1 > y):
            if x0 + (y - y0) * (x1 - x0) / (y1 - y0) > x:
                ins = not ins
        x0, y0 = x1, y1
    return ins


def thin_poly(poly, tol=0.03, span=60):
    """Own outline decimation (greedy): from the last kept vertex, skip ahead as far as every
    skipped vertex stays within tol of the chord."""
    n = len(poly)
    keep = [0]
    i = 0
    while i < n - 1:
        j = min(n - 1, i + span)
        while j > i + 1:
            a, b = poly[i], poly[j]
            dx, dy = b[0] - a[0], b[1] - a[1]
            L = math.hypot(dx, dy)
            ok = True
            for k in range(i + 1, j):
                p = poly[k]
                if L < 1e-12:
                    d = math.hypot(p[0] - a[0], p[1] - a[1])
                else:
                    d = abs(dx * (p[1] - a[1]) - dy * (p[0] - a[0])) / L
                if d > tol:
                    ok = False
                    break
            if ok:
                break
            j -= 1
        keep.append(j)
        i = j
    return [tuple(poly[k]) for k in keep]


# ribbon: list of pieces, each ('line', p0, t, L, n, wd) or ('arc', c, k, e1, r, theta, a, b)
def ribbon_build(link):
    W, T = float(link['section']['width']), float(link['section']['thickness'])
    pieces = []
    n = None
    for sg in link['centre_line']:
        if n is None:
            n = list(sg['n0'])
        if sg['type'] == 'line':
            p0, p1 = sg['p0'], sg['p1']
            d = vsub(p1, p0)
            L = vnorm(d)
            if L < 1e-9:
                continue
            t = vmul(d, 1.0 / L)
            n = vunit(vsub(n, vmul(t, vdot(n, t))))
            if sg.get('roll_rad'):
                raise ValueError('rolled straights are not handled by this check')
            pieces.append(('line', list(p0), t, L, list(n), vcross(t, n)))
        else:
            c, r = sg['c'], float(sg['r'])
            v0, vm = vsub(sg['p0'], c), vsub(sg['pm'], c)
            e1 = vunit(v0)
            k = vunit(vcross(v0, vm))
            e2 = vcross(k, e1)
            theta = 2.0 * math.atan2(vdot(vm, e2), vdot(vm, e1))
            n = vunit(vsub(n, vmul(e2, vdot(n, e2))))       # square to the start tangent e2
            a, b = vdot(n, e1), vdot(n, k)                   # n = a e_r + b k, constant along the arc
            pieces.append(('arc', list(c), k, e1, e2, r, theta, a, b))
            Rk = axis_rot(k, theta)
            n = mvec(Rk, n)
    return (pieces, W, T)


def ribbon_inside(dims, p, e):
    pieces, W, T = dims
    hw, ht = W / 2.0 - e, T / 2.0 - e
    for pc in pieces:
        if pc[0] == 'line':
            _k, p0, t, L, n, wd = pc
            d = [p[0] - p0[0], p[1] - p0[1], p[2] - p0[2]]
            s = d[0] * t[0] + d[1] * t[1] + d[2] * t[2]
            if s < e or s > L - e:
                continue
            if abs(d[0] * n[0] + d[1] * n[1] + d[2] * n[2]) <= ht and abs(d[0] * wd[0] + d[1] * wd[1] + d[2] * wd[2]) <= hw:
                return True
        else:
            _k, c, k, e1, e2, r, theta, a, b = pc
            d = [p[0] - c[0], p[1] - c[1], p[2] - c[2]]
            x, y, z = vdot(d, e1), vdot(d, e2), vdot(d, k)
            phi = math.atan2(y, x)
            if phi < 0:
                phi += 2 * math.pi
            if phi > theta:
                continue
            dr = math.hypot(x, y) - r
            if abs(a * dr + b * z) <= ht and abs(b * dr - a * z) <= hw:
                return True
    return False


def ribbon_points(dims, h):
    pieces, W, T = dims
    out = []
    def ring(o, n, wd):
        m1 = max(2, int(math.ceil(W / h)) + 1)
        m2 = max(2, int(math.ceil(T / h)) + 1)
        for i in range(m1):
            u = -W / 2.0 + W * i / (m1 - 1.0)
            for sv in (-T / 2.0, T / 2.0):
                out.append([o[j] + wd[j] * u + n[j] * sv for j in range(3)])
        for i in range(1, m2 - 1):
            v = -T / 2.0 + T * i / (m2 - 1.0)
            for su in (-W / 2.0, W / 2.0):
                out.append([o[j] + wd[j] * su + n[j] * v for j in range(3)])
    def cap(o, n, wd):
        m1 = max(2, int(math.ceil(W / h)) + 1)
        m2 = max(2, int(math.ceil(T / h)) + 1)
        for i in range(m1):
            u = -W / 2.0 + W * i / (m1 - 1.0)
            for j2 in range(m2):
                v = -T / 2.0 + T * j2 / (m2 - 1.0)
                out.append([o[j] + wd[j] * u + n[j] * v for j in range(3)])
    first = True
    last = None
    for pc in pieces:
        if pc[0] == 'line':
            _k, p0, t, L, n, wd = pc
            m = max(1, int(math.ceil(L / h)))
            for i in range(m + 1):
                o = vadd(p0, vmul(t, L * i / float(m)))
                ring(o, n, wd)
            if first:
                cap(p0, n, wd)
            last = (vadd(p0, vmul(t, L)), n, wd)
        else:
            _k, c, k, e1, e2, r, theta, a, b = pc
            m = max(1, int(math.ceil((r + W / 2.0) * theta / h)))
            for i in range(m + 1):
                f = theta * i / float(m)
                er = vadd(vmul(e1, math.cos(f)), vmul(e2, math.sin(f)))
                tt = vadd(vmul(e1, -math.sin(f)), vmul(e2, math.cos(f)))
                n = vadd(vmul(er, a), vmul(k, b))
                wd = vcross(tt, n)
                o = vadd(c, vmul(er, r))
                ring(o, n, wd)
                if first and i == 0:
                    cap(o, n, wd)
                last = (o, n, wd)
        first = False
    if last:
        cap(*last)
    return out


def build_solids(dump, h=2.5, with_heads=True):
    """bodies[i] = list of Solid; exempt = set of frozenset((name, name))."""
    M = dump['module']
    mods = dump['modules']
    n = len(mods)
    bodies = [[] for _ in range(n + 1)]
    exempt = set()
    fr = []
    for i, m in enumerate(mods):
        F = ([list(r) for r in m['R']], list(m['t']))
        fr.append(F)
        lab = m['label']
        z0, z1 = M['stator_z']
        bodies[i].append(Solid(lab + '.stator', 'cyl', (M['stator_r'], z0, z1), F, h))
        bx = M['actuator_box']
        ctr = [(bx['x'][0] + bx['x'][1]) / 2.0, (bx['y'][0] + bx['y'][1]) / 2.0, (bx['z'][0] + bx['z'][1]) / 2.0]
        half = ((bx['x'][1] - bx['x'][0]) / 2.0, (bx['y'][1] - bx['y'][0]) / 2.0, (bx['z'][1] - bx['z'][0]) / 2.0)
        bodies[i].append(Solid(lab + '.xl330', 'box', half, (F[0], tapply(F, ctr)), h))
        js = M['joint_stop']
        bodies[i].append(Solid(lab + '.joint_stop', 'sector', (js['r_in'], js['r_out'], js['lo_deg'], js['hi_deg'], js['z'][0], js['z'][1]), F, min(h, 1.5)))
    idx = dict((m['label'], i) for i, m in enumerate(mods))
    for L in dump['links']:
        if L['status'] != 'planned':
            continue
        ia, ib = idx[L['a']], idx[L['b']]
        FA, FB = fr[ia], fr[ib]
        body = ia + 1
        nm = L['name']
        la = mods[ia]['label']
        if L['pad'].get('outline_xy'):
            bodies[body].append(Solid(nm + '.pad', 'prism', (thin_poly([tuple(p) for p in L['pad']['outline_xy']]), L['pad']['z'][0], L['pad']['z'][1]), FA, h))
        else:
            bodies[body].append(Solid(nm + '.pad', 'cyl', (float(L['pad']['r']), L['pad']['z'][0], L['pad']['z'][1]), FA, h))
        ft = M['fused_top']
        bodies[body].append(Solid(nm + '.top', 'cyl', (ft['disk_r'], ft['journal_z'][0], ft['disk_z'][1]), FA, h))
        for role in ('stator', 'xl330', 'joint_stop'):
            exempt.add(frozenset((nm + '.top', la + '.' + role)))
        sb = L.get('stop_block')
        if sb:
            bodies[body].append(Solid(nm + '.stop', 'sector', (sb['r_in'], sb['r_out'], sb['centre_deg'] - sb['half_deg'], sb['centre_deg'] + sb['half_deg'], sb['z'][0], sb['z'][1]), FA, min(h, 1.5)))
            exempt.add(frozenset((nm + '.stop', la + '.joint_stop')))
        bodies[body].append(Solid(nm + '.ribbon', 'ribbon', ribbon_build(L), None, h))
        P = L['plate']
        PF = ([list(r) for r in P['R']], list(P['origin']))
        bodies[body].append(Solid(nm + '.plate', 'prism', (thin_poly([tuple(p) for p in P['outline_xy']]), P['z'][0], P['z'][1]), PF, h))
        if with_heads:
            rh = M['rotor_holes']
            for a in rh['angles_deg']:
                c = [rh['radius'] * math.cos(math.radians(a)), rh['radius'] * math.sin(math.radians(a)), 0.0]
                bodies[body].append(Solid(nm + '.rotor_head%d' % a, 'cyl', (2.75, L['pad']['z'][1], rh['seat_z'] + 3.0), (FA[0], tapply(FA, c)), 1.0))
            ins = M['inserts']
            for a in ins['angles_deg']:
                c = [ins['radius'] * math.cos(math.radians(a)), ins['radius'] * math.sin(math.radians(a)), 0.0]
                bodies[body].append(Solid(nm + '.insert_head%d' % a, 'cyl', (2.75, P['free_face_z'] - 3.0, P['free_face_z']), (FB[0], tapply(FB, c)), 1.0))
    return bodies, exempt


class Collider(object):
    def __init__(self, dump, h=2.5, shrink=0.05, with_heads=True):
        self.bodies, self.exempt = build_solids(dump, h, with_heads)
        self.shrink = shrink
        self.n = len(self.bodies)
        self.bs = []
        for parts in self.bodies:
            if not parts:
                self.bs.append(None)
                continue
            c = [sum(p.c[k] for p in parts) / len(parts) for k in range(3)]
            self.bs.append((c, max(vnorm(vsub(p.c, c)) + p.r for p in parts)))
        self.npts = sum(len(p.pts) for b in self.bodies for p in b)

    def hit(self, Ts, all_pairs=False):
        """First colliding (part, part), or None. Ts: body transforms."""
        found = []
        n = self.n
        for i in range(n):
            if self.bs[i] is None:
                continue
            for j in range(i + 1, n):
                if self.bs[j] is None:
                    continue
                ci, cj = tapply(Ts[i], self.bs[i][0]), tapply(Ts[j], self.bs[j][0])
                if vnorm(vsub(ci, cj)) > self.bs[i][1] + self.bs[j][1]:
                    continue
                Tij = tcomp(tinv(Ts[j]), Ts[i])      # body i home coords -> body j home coords
                Tji = tinv(Tij)
                for pa in self.bodies[i]:
                    ca = tapply(Tij, pa.c)           # pa's centre in j coords
                    for pb in self.bodies[j]:
                        if vnorm(vsub(ca, pb.c)) > pa.r + pb.r:
                            continue
                        if frozenset((pa.name, pb.name)) in self.exempt:
                            continue
                        if self._pts_in(pa, pb, Tij) or self._pts_in(pb, pa, Tji):
                            if not all_pairs:
                                return (pa.name, pb.name)
                            found.append((pa.name, pb.name))
        return found if all_pairs else None

    def _pts_in(self, pa, pb, T):
        """Any surface point of pa (its body's home coords, mapped by T into pb's body
        coords) inside pb?"""
        R, t = T
        cb, rb2 = pb.c, pb.r * pb.r
        e = self.shrink
        r00, r01, r02 = R[0]
        r10, r11, r12 = R[1]
        r20, r21, r22 = R[2]
        t0, t1, t2 = t
        c0, c1, c2 = cb
        inside = pb.inside
        for p in pa.pts:
            x = r00 * p[0] + r01 * p[1] + r02 * p[2] + t0
            dx = x - c0
            if dx * dx > rb2:
                continue
            y = r10 * p[0] + r11 * p[1] + r12 * p[2] + t1
            z = r20 * p[0] + r21 * p[1] + r22 * p[2] + t2
            if dx * dx + (y - c1) ** 2 + (z - c2) ** 2 > rb2:
                continue
            if inside((x, y, z), e):
                return True
        return False
