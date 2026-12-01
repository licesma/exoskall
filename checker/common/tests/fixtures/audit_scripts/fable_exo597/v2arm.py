"""EXO-597 scratch: my own model of a planned arm, built from the planner's PLAIN DATA
(sweepgen.plan_data JSON) and the URDF. Own FK (lin.Urdf), own convex proxies and separating
axis test (geom). Nothing of rangegate / the planner is imported.

Bodies: body 0 = the base, body k = what turns with arm joint k's child.
Proxies (module frame, mm):
  stator   cylinder r 27, z -24.5..-4          jstop  sector 160.5..175.5 deg, r 21.05..27, z -4..-0.4
  xl330    box x +-10, y -9.5..24.5, z -36.5..-24.5
  pad      cylinder r pad_r, z 0..8            top    fused rotor top r 18, z -5..0
  lstop    the link stop sector as planned, r 20..pad_r, z -3.6..0
  heads    M3 heads: on the pad face (r 11, 0/90/180/270 deg, z 8..9) and on the plate's free
           face (r 19.25 at 0/180/270 deg of module b, 3 mm proud)
  ribbon   boxes along the planned centre line with the planned section normals
  plate    the planned outline in convex fan wedges, between its two faces
  mount    the end link's mount pieces; optionally a tool box on the mount face
Intended contact (never counted): module k's stator / jstop / xl330 against joint k's rotor
parts (pad, top, lstop, heads on that pad).
"""
import math

import lin
from lin import add, sub, mul, dot, cross, norm, unit, mv, tr
import geom

STATOR_Z = (-24.5, -4.0)
JS = (160.50225, 175.50225, 21.05, 27.0, -4.0, -0.4)
XL = (-10.0, 10.0, -9.5, 24.5, -36.5, -24.5)


def sector(name, F, a0, a1, r0, r1, z0, z1):
    out = []
    n = max(1, int(math.ceil((a1 - a0) / 30.0)))
    for k in range(n):
        b0 = math.radians(a0 + (a1 - a0) * k / n)
        b1 = math.radians(a0 + (a1 - a0) * (k + 1) / n)
        bm = (b0 + b1) / 2.0
        ro = r1 / math.cos((b1 - b0) / 4.0)
        pts = [(r0 * math.cos(b0), r0 * math.sin(b0)), (r0 * math.cos(b1), r0 * math.sin(b1)),
               (ro * math.cos(b0), ro * math.sin(b0)), (ro * math.cos(bm), ro * math.sin(bm)),
               (ro * math.cos(b1), ro * math.sin(b1))]
        out.append(geom.prism(name, F, geom.hull2d(pts), z0, z1))
    return out


def wedges(name, G, poly, z0, z1):
    """A star-shaped outline (about the frame origin) in convex fan wedges; else its hull."""
    step = max(1, len(poly) // 120)
    poly = poly[::step]
    angs = [math.atan2(p[1], p[0]) for p in poly]
    turn, mono, sgn = 0.0, True, 0
    for i in range(len(poly)):
        d = (angs[(i + 1) % len(poly)] - angs[i] + math.pi) % (2 * math.pi) - math.pi
        turn += d
        if abs(d) > 1e-9:
            s = 1 if d > 0 else -1
            if sgn == 0:
                sgn = s
            elif s != sgn:
                mono = False
    if not mono or abs(abs(turn) - 2 * math.pi) > 1e-6:
        return [geom.prism(name, G, geom.hull2d(poly), z0, z1)]
    if sgn < 0:
        poly = poly[::-1]
    out, n, i = [], len(poly), 0

    def convex(pts):
        m = len(pts)
        for a in range(m):
            o, p, q = pts[a], pts[(a + 1) % m], pts[(a + 2) % m]
            if (p[0] - o[0]) * (q[1] - p[1]) - (p[1] - o[1]) * (q[0] - p[0]) < -1e-9:
                return False
        return True
    while i < n:
        j = i + 1
        while j < n and j - i < 12:
            cand = [(0.0, 0.0)] + [poly[k % n] for k in range(i, j + 2)]
            span = (math.atan2(poly[(j + 1) % n][1], poly[(j + 1) % n][0])
                    - math.atan2(poly[i][1], poly[i][0])) % (2 * math.pi)
            if span > math.radians(75.0) or not convex(cand):
                break
            j += 1
        out.append(geom.prism(name, G, [(0.0, 0.0)] + [poly[k % n] for k in range(i, j + 1)],
                              z0, z1))
        i = j
    return out


class Arm(object):
    def __init__(self, data, urdf_path, tool_box=None, heads=True):
        self.data = data
        self.urdf_path = urdf_path
        self.urdf = lin.Urdf(urdf_path)
        self.names = list(data['arm_joints'])
        self.order = [m['label'] for m in data['modules']]
        self.nj = len(self.names)
        self.mod = dict((m['label'], m) for m in data['modules'])
        self.robot_limits = [(self.urdf.joints[n]['lower'], self.urdf.joints[n]['upper'])
                             for n in self.names]
        self.bodies = [[] for _ in range(self.nj + 1)]
        self.notes = []
        self._build(tool_box, heads)
        T0 = [lin.TID] + [self.urdf.fk(n)[3] for n in self.names]
        self.T0 = [(T[0], mul(T[1], 1000.0)) for T in T0]
        self.T0inv = [lin.tinv(T) for T in self.T0]
        self.bs = []
        for b in self.bodies:
            c = (sum(p.c[0] for p in b) / len(b), sum(p.c[1] for p in b) / len(b),
                 sum(p.c[2] for p in b) / len(b))
            self.bs.append((c, max(norm(sub(p.c, c)) + p.r for p in b)))
        self.chain = []
        prev = None
        for n in self.names:
            # fixed joints between consecutive arm joints are folded into the offset
            ch = self.urdf.chain_to(n)
            if prev is None:
                seg = ch
            else:
                seg = ch[ch.index(prev) + 1:]
            T = lin.TID
            for nm in seg:
                j = self.urdf.joints[nm]
                T = lin.tmul(T, (lin.rpy(*j['rpy']), mul(j['xyz'], 1000.0)))
            self.chain.append((T, unit(self.urdf.joints[n]['axis'])))
            prev = n

    def frame(self, lab):
        m = self.mod[lab]
        return (tuple(tuple(r) for r in m['R']), tuple(m['t']))

    def _module(self, k):
        lab = self.order[k - 1]
        F = self.frame(lab)
        out = [geom.cylinder('%s.stator' % lab, F, 27.0, STATOR_Z[0], STATOR_Z[1])]
        out += sector('%s.jstop' % lab, F, JS[0], JS[1], JS[2], JS[3], JS[4], JS[5])
        out.append(geom.box('%s.xl330' % lab, F, *XL))
        return out

    def _ribbon(self, L):
        hw, ht = L['section']['width'] / 2.0, L['section']['thickness'] / 2.0
        out = []
        for sg in L['centre_line']:
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            n0, n1 = unit(sg['n0']), unit(sg['n1'])
            if sg['type'] == 'line':
                Ln = norm(sub(p1, p0))
                if Ln < 1e-9:
                    continue
                t = unit(sub(p1, p0))
                tw = lin.ang(n0, n1)
                k = max(1, int(math.ceil(Ln / (4.0 if tw > 1e-9 else 60.0))))
                for i in range(k):
                    f = (i + 0.5) / k
                    nn = unit(add(mul(n0, 1.0 - f), mul(n1, f)))
                    nn = unit(sub(nn, mul(t, dot(nn, t))))
                    out.append(geom.obox('%s.ribbon' % L['name'], add(p0, mul(t, Ln * f)),
                                         (t, cross(nn, t), nn), (Ln / (2.0 * k), hw, ht + (hw * math.sin(tw / (2.0 * k)) if tw > 1e-9 else 0.0))))
            else:
                c, r, pm = tuple(sg['c']), sg['r'], tuple(sg['pm'])
                r0, r1, rm = sub(p0, c), sub(p1, c), sub(pm, c)
                ax = cross(r0, rm)
                if norm(ax) < 1e-12:
                    ax = cross(r0, r1)
                ax = unit(ax)
                ang = math.atan2(dot(cross(r0, r1), ax), dot(r0, r1)) % (2 * math.pi)
                k = max(1, int(math.ceil(math.degrees(ang) / 7.5)))
                for i in range(k):
                    R = lin.rot_axis(ax, ang * (i + 0.5) / k)
                    rv = mv(R, r0)
                    t = unit(cross(ax, rv))
                    nn = mv(R, n0)
                    out.append(geom.obox('%s.ribbon' % L['name'], add(c, rv),
                                         (t, cross(nn, t), nn),
                                         (r * math.tan(ang / (2.0 * k)) + 0.01, hw, ht)))
        return out

    def _build(self, tool_box, heads):
        self.bodies[0] += self._module(1)
        for L in self.data['links']:
            ia = self.order.index(L['a']) + 1
            F = self.frame(L['a'])
            pr = L.get('pad_r') or 26.0
            self.bodies[ia].append(geom.cylinder('%s.pad' % L['a'], F, pr, 0.0, 8.0))
            self.bodies[ia].append(geom.cylinder('%s.top' % L['a'], F, 18.0, -5.0, 0.0))
            if L['status'] == 'planned':
                sb = L.get('stop_block')
                if sb:
                    self.bodies[ia] += sector('%s.lstop' % L['a'], F, sb['centre_deg'] - sb['half_deg'],
                                              sb['centre_deg'] + sb['half_deg'], sb['r_in'], sb['r_out'],
                                              sb['z'][0], sb['z'][1])
                if heads:
                    for a in (0.0, 90.0, 180.0, 270.0):
                        hx, hy = 11.0 * math.cos(math.radians(a)), 11.0 * math.sin(math.radians(a))
                        H = lin.tmul(F, (lin.I3, (hx, hy, 0.0)))
                        self.bodies[ia].append(geom.cylinder('%s.padhead' % L['a'], H, 2.75, 8.0, 9.0, n=8))
                self.bodies[ia] += self._ribbon(L)
                P = L['plate']
                G = (tuple(tuple(r) for r in P['R']), tuple(P['origin']))
                self.bodies[ia] += wedges('%s.plate' % L['name'], G, [tuple(p) for p in P['outline_xy']],
                                          P['z'][0], P['z'][1])
                if heads:
                    Fb = self.frame(L['b'])
                    for a in (0.0, 180.0, 270.0):
                        hx, hy = 19.25 * math.cos(math.radians(a)), 19.25 * math.sin(math.radians(a))
                        H = lin.tmul(Fb, (lin.I3, (hx, hy, 0.0)))
                        self.bodies[ia].append(geom.cylinder('%s.platehead' % L['name'], H, 2.75,
                                                             P['z'][0] - 3.0, P['z'][0], n=8))
            self.bodies[ia] += self._module(ia + 1)
        E = self.data.get('end_link')
        last = self.order[-1]
        F = self.frame(last)
        if E is not None and E['status'] == 'planned':
            self.bodies[self.nj].append(geom.cylinder('%s.pad' % last, F, E['pad']['r'], E['pad']['z'][0], E['pad']['z'][1]))
            self.bodies[self.nj].append(geom.cylinder('%s.top' % last, F, 18.0, -5.0, 0.0))
            sb = E.get('stop_block')
            if sb:
                self.bodies[self.nj] += sector('%s.lstop' % last, F, sb['centre_deg'] - sb['half_deg'],
                                               sb['centre_deg'] + sb['half_deg'], sb['r_in'], sb['r_out'],
                                               sb['z'][0], sb['z'][1])
            for pc in E['mount']['pieces_xy']:
                h = geom.hull2d([tuple(p) for p in pc])
                if len(h) >= 3:
                    self.bodies[self.nj].append(geom.prism('end.mount', F, h, E['mount']['z'][0], E['mount']['z'][1]))
            if tool_box is not None:
                em = self.data['end_mount']
                hx, hy, hz = tool_box
                # a box standing on the mount face, along the last axis away from the rotor
                z1 = E['mount']['z'][1]
                self.bodies[self.nj].append(geom.box('end.tool', F, -hx, hx, -hy, hy, z1 + 0.5, z1 + hz))
        else:
            self.bodies[self.nj].append(geom.cylinder('%s.top' % last, F, 18.0, -5.0, 0.0))

    def excluded(self, i, a, j, b):
        if j == i + 1:
            lab = self.order[j - 1]
            la, pa = a.name.split('.', 1)
            lb, pb = b.name.split('.', 1)
            if la == lab and pa in ('stator', 'jstop', 'xl330') and lb == lab \
                    and pb in ('pad', 'top', 'lstop', 'padhead'):
                return True
        return False

    def link_frames(self, q):
        T = lin.TID
        out = [lin.TID]
        for k in range(self.nj):
            Tf, ax = self.chain[k]
            Tb = lin.tmul(T, Tf)
            T = (lin.mm(Tb[0], lin.rot_axis(ax, q[k])), Tb[1])
            out.append(T)
        return out

    def joint_axes(self, q):
        """World (axis, origin) of each arm joint at q, and the last link frame."""
        T = lin.TID
        out = []
        for k in range(self.nj):
            Tf, ax = self.chain[k]
            Tb = lin.tmul(T, Tf)
            out.append((mv(Tb[0], ax), Tb[1]))
            T = (lin.mm(Tb[0], lin.rot_axis(ax, q[k])), Tb[1])
        return out, T

    def motions(self, q):
        Ts = self.link_frames(q)
        return [lin.TID] + [lin.tmul(Ts[k], self.T0inv[k]) for k in range(1, self.nj + 1)]

    def collisions(self, q, tol=0.0, first=False, pairs=None):
        M = self.motions(q)
        Minv = [lin.tinv(m) for m in M]
        hits = []
        rng = pairs if pairs is not None else [(i, j) for i in range(self.nj + 1)
                                                for j in range(i + 1, self.nj + 1)]
        for i, j in rng:
            X = lin.tmul(Minv[i], M[j])
            cj = lin.tapply(X, self.bs[j][0])
            if norm(sub(cj, self.bs[i][0])) > self.bs[i][1] + self.bs[j][1] + 1.0:
                continue
            for b in self.bodies[j]:
                cb = lin.tapply(X, b.c)
                moved = None
                for a in self.bodies[i]:
                    d2 = (cb[0] - a.c[0]) ** 2 + (cb[1] - a.c[1]) ** 2 + (cb[2] - a.c[2]) ** 2
                    rr = a.r + b.r + 1.0
                    if d2 > rr * rr or self.excluded(i, a, j, b):
                        continue
                    if moved is None:
                        moved = b.moved(X)
                    s = geom.sat(a, moved, enough=1.0)
                    if s <= -tol:
                        hits.append((a.name, b.name, s))
                        if first:
                            return hits
        return hits
