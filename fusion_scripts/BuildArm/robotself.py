"""EXO-672: the ROBOT's own self-collision, so the planner's coverage targets are poses the robot
can take (rule 4 counts only those; the scorer redraws the others when it has a robot model).

Data only: the robot's link meshes (STL, one file per URDF link name) in a directory, by default
checker/common/robot_models/<arm key>/ (vendored by the checker; read as files, the checker
package is never imported, so planner and judge stay independent). Each mesh is cut into
ROBOT_PIECES convex pieces (k-means on its vertices, deterministic), each piece the hull of its
extreme vertices in ROBOT_DIRS directions (an over-approximation of the piece). Only links that
are not neighbours in the chain are tested, and piece pairs already overlapping at the URDF zero
are skipped (the usual exclusions). Pure Python.
"""
import math
import os
import struct
import xml.etree.ElementTree as ET

import armgen as g

ROBOT_PIECES = 8
ROBOT_KMEANS_ITERS = 12
ROBOT_DIRS = sorted(set(tuple(round(c / math.sqrt(x * x + y * y + z * z), 9) for c in (x, y, z))
                       for x in range(-2, 3) for y in range(-2, 3) for z in range(-2, 3)
                       if (x, y, z) != (0, 0, 0)))      # 98 directions (the scorer: 162)
REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
_MODELS = {}


def default_dir(key):
    d = os.path.join(REPO, 'checker', 'common', 'robot_models', key or '')
    return d if key and os.path.isdir(d) else None


def read_stl(path):
    """Vertices (m, deduplicated) of a binary or ASCII STL."""
    with open(path, 'rb') as fh:
        data = fh.read()
    pts = set()
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if 84 + 50 * n == len(data):
            for i in range(n):
                o = 84 + 50 * i + 12
                v = struct.unpack('<9f', data[o:o + 36])
                pts.update([v[0:3], v[3:6], v[6:9]])
            return [tuple(p) for p in pts]
    for line in data.decode('ascii', 'ignore').splitlines():
        w = line.split()
        if len(w) == 4 and w[0] == 'vertex':
            pts.add((float(w[1]), float(w[2]), float(w[3])))
    return list(pts)


def _kmeans(pts, k):
    """Deterministic k-means (farthest-point start): lists of points."""
    if len(pts) <= k:
        return [[p] for p in pts]
    step = max(1, len(pts) // 3000)
    sub = pts[::step]
    cs = [sub[0]]
    while len(cs) < k:
        cs.append(max(sub, key=lambda p: min(sum((p[i] - c[i]) ** 2 for i in range(3))
                                             for c in cs)))
    for _ in range(ROBOT_KMEANS_ITERS):
        acc = [[0.0, 0.0, 0.0, 0] for _ in cs]
        for p in sub:
            j = min(range(len(cs)), key=lambda j_: sum((p[i] - cs[j_][i]) ** 2 for i in range(3)))
            a = acc[j]
            a[0] += p[0]
            a[1] += p[1]
            a[2] += p[2]
            a[3] += 1
        cs = [(a[0] / a[3], a[1] / a[3], a[2] / a[3]) if a[3] else c for a, c in zip(acc, cs)]
    groups = [[] for _ in cs]
    for p in pts:
        groups[min(range(len(cs)), key=lambda j_: sum((p[i] - cs[j_][i]) ** 2
                                                       for i in range(3)))].append(p)
    return [gr for gr in groups if gr]


def _extreme(gr):
    out = set()
    for d in ROBOT_DIRS:
        out.add(max(gr, key=lambda p: p[0] * d[0] + p[1] * d[1] + p[2] * d[2]))
    return list(out)


def _mesh_origin(urdf, link):
    """(R, t m, scale) of a link's collision (else visual) mesh in its link frame, from the URDF."""
    root = ET.parse(urdf).getroot()
    for L in root.findall('link'):
        if L.get('name') != link:
            continue
        for tag in ('collision', 'visual'):
            for el in L.findall(tag):
                m = el.find('geometry/mesh')
                if m is None:
                    continue
                o = el.find('origin')
                xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else
                                          '0 0 0').split()]
                rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else
                                          '0 0 0').split()]
                sc = [float(v) for v in m.get('scale', '1 1 1').split()]
                return g._rpy_to_R(*rpy), xyz, sc
    return [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]], [0.0, 0.0, 0.0], [1.0, 1.0, 1.0]


class RobotSelf(object):
    """The robot's links as convex pieces on the plan's bodies (body 0 the base link, body k the
    child of arm joint k), in the plan's frame (mm, drawn pose); `collides(qv)`."""

    def __init__(self, plan, mesh_dir):
        import rangegate as RG
        import sweepgen as s
        joints, by_child = g.parse_urdf(plan['urdf'])
        names = [plan['names'][lab] for lab in plan['order']]
        chain = [joints[names[0]]['parent']] + [joints[n]['child'] for n in names]
        sh = plan['shift']
        self.bodies, self.missing = [], []
        for k, link in enumerate(chain):
            body = RG.Body()
            path = os.path.join(mesh_dir, link + '.stl')
            if os.path.exists(path):
                Rm, tm, sc = _mesh_origin(plan['urdf'], link)
                RL, tL = s.link_world_frame(link, joints, by_child)
                verts = [(p[0] * sc[0], p[1] * sc[1], p[2] * sc[2]) for p in read_stl(path)]
                for gr in _kmeans(verts, ROBOT_PIECES):
                    world = []
                    for p in _extreme(gr):
                        q = [sum(Rm[i][j] * p[j] for j in range(3)) + tm[i] for i in range(3)]
                        w = [sum(RL[i][j] * q[j] for j in range(3)) + tL[i] for i in range(3)]
                        world.append(tuple((w[i] - sh[i]) * 1000.0 for i in range(3)))
                    body.append(RG.Hull('robot_%s.piece' % link, world))
            else:
                self.missing.append(link)
            self.bodies.append(body)
        n = len(self.bodies)
        self.pairs = [(i, j) for i in range(n) for j in range(i + 2, n)]
        self.plan = plan
        zero = RG.motions(plan, dict((j['label'], 0.0) for j in plan['joints']))
        self.home = set(RG.contacts(self.bodies, zero, self.pairs))
        self.usable = sum(1 for b in self.bodies if b) >= 2

    def collides(self, qv):
        import rangegate as RG
        M = RG.motions(self.plan, dict(zip([j['label'] for j in self.plan['joints']], qv)))
        return bool(RG.contacts(self.bodies, M, self.pairs, home=self.home))


def model_for(plan):
    """The robot self-collision model for a plan (cached per arm), or None when no meshes."""
    d = plan.get('robot_meshes') or default_dir(plan.get('key'))
    if not d:
        return None
    key = (plan.get('urdf'), d, tuple(round(v, 9) for v in plan['shift']))
    if key not in _MODELS:
        m = RobotSelf(plan, d)
        _MODELS[key] = m if m.usable else None
    return _MODELS[key]
