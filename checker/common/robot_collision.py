"""The ROBOT's own collision geometry: does the robot hit itself at a joint configuration?

Two models, both used only to ask "would the robot itself collide here":
  * `RobotModel`: the URDF's primitive <collision> geometry (boxes, cylinders, spheres) on every
    link of the base-to-tip chain; unusable when any link has none or has a mesh;
  * `RobotMeshModel`: the robot's mesh files (STL, from a directory given on the command line),
    each link cut into convex pieces (k-means on triangle centroids, seed 7; each piece the hull
    of its extreme points in 162 directions, an over-approximation). Piece pairs that already
    overlap at the URDF zero are skipped (the usual adjacent-geometry exclusion).
Only links that are not neighbours in the chain are tested. `robot_model` picks meshes when a
directory is given, else URDF primitives, else none (with the reason).

Rule 3's software half (the share of device poses the robot also reaches without hitting
itself; reported, not a verdict) and rule 4 (robot targets drawn where the robot does not hit
itself) both use it.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): RobotModel, read_stl, ico_dirs,
RobotMeshModel, robot_model.
"""
import math
import os
import random
import struct

from .collision import Prim, prims_overlap
from .transforms import I3, add, dot, mul, norm, rpy, sub, unit, xf

MESH_KMEANS_SEED = 7          # k-means of a link's triangles into convex pieces
_ICO_DIRS = None


class RobotModel(object):
    """The robot's own collision geometry from URDF primitives. Usable only when every link of
    the base-to-tip chain carries <collision> geometry made of boxes, cylinders and spheres; a
    URDF with meshes (most of the corpus) cannot tell. Source: score_arm.RobotModel."""

    def __init__(self, urdf, entry):
        self.urdf = urdf
        self.names = list(entry['arm_joints'])
        chain = [entry['base_link']] + [urdf.joints[jn]['child'] for jn in self.names]
        self.links = chain
        self.prims = {}
        self.why = None
        for ln in chain:
            el = urdf.links.get(ln)
            cols = [] if el is None else el.findall('collision')
            if not cols:
                self.why = 'link %s has no collision geometry' % ln
                break
            ps = []
            for c in cols:
                o = c.find('origin')
                xyz, rr = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
                if o is not None:
                    if o.get('xyz'):
                        xyz = tuple(float(v) * 1000.0 for v in o.get('xyz').split())
                    if o.get('rpy'):
                        rr = tuple(float(v) for v in o.get('rpy').split())
                g = c.find('geometry')
                kind = None if g is None else g[0].tag
                R = rpy(*rr)
                if kind == 'box':
                    s = tuple(float(v) * 500.0 for v in g[0].get('size').split())
                    ps.append(Prim('box', s, R, xyz))
                elif kind == 'cylinder':
                    r = float(g[0].get('radius')) * 1000.0
                    h = float(g[0].get('length')) * 500.0
                    ps.append(Prim('cyl', (r, -h, h), R, xyz))
                elif kind == 'sphere':
                    ps.append(Prim('sphere', (float(g[0].get('radius')) * 1000.0,), R, xyz))
                else:
                    self.why = 'link %s has %s collision geometry' % (ln, kind)
                    break
            if self.why:
                break
            self.prims[ln] = ps
        self.usable = self.why is None

    def collides(self, qdeg):
        """Does the robot hit itself at qdeg (arm joints, degrees)?"""
        q = dict(zip(self.names, [math.radians(v) for v in qdeg]))
        T = dict((ln, self.urdf.link_frame(ln, q)) for ln in self.links)
        for i in range(len(self.links)):
            for j in range(i + 2, len(self.links)):
                a, b = self.links[i], self.links[j]
                for pa in self.prims[a]:
                    for pb in self.prims[b]:
                        if norm(sub(xf(T[a], pa.c), xf(T[b], pb.c))) > pa.r + pb.r:
                            continue
                        if prims_overlap(pa, T[a], pb, T[b]):
                            return True
        return False


def ico_dirs():
    """162 unit directions (icosphere, two subdivisions) for hull extreme points.
    Source: score_arm.ico_dirs (cached after the first call)."""
    global _ICO_DIRS
    if _ICO_DIRS is not None:
        return _ICO_DIRS
    t = (1.0 + math.sqrt(5.0)) / 2.0
    v = [unit(p) for p in ((-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t),
                           (0, 1, t), (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1),
                           (-t, 0, -1), (-t, 0, 1))]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
         (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
         (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    for _ in range(2):
        cache, nf = {}, []

        def mid(a, b):
            k = (min(a, b), max(a, b))
            if k not in cache:
                v.append(unit(mul(add(v[a], v[b]), 0.5)))
                cache[k] = len(v) - 1
            return cache[k]
        for a, b, c in f:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    _ICO_DIRS = v
    return v


def read_stl(path):
    """Triangles [(p0, p1, p2)] of a binary or ASCII STL (data only, in the file's units).
    Source: score_arm.read_stl."""
    with open(path, 'rb') as fh:
        data = fh.read()
    tris = []
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if 84 + 50 * n == len(data):
            for k in range(n):
                o = 84 + 50 * k + 12
                vals = struct.unpack('<9f', data[o:o + 36])
                tris.append((vals[0:3], vals[3:6], vals[6:9]))
            return tris
    txt = data.decode('ascii', 'replace').split()
    pts = []
    for i, w in enumerate(txt):
        if w == 'vertex':
            pts.append(tuple(float(x) for x in txt[i + 1:i + 4]))
    for k in range(0, len(pts) - 2, 3):
        tris.append((pts[k], pts[k + 1], pts[k + 2]))
    return tris


class RobotMeshModel(object):
    """The robot's own links from mesh files (collision, else visual), each cut into convex
    pieces: k-means on triangle centroids, each piece the hull of its vertices kept as its
    extreme points in 162 directions (an over-approximation of the piece). Only links that
    are not neighbours in the chain are tested (the usual adjacent-link exclusion: convex
    pieces of two links sharing a joint sweep into each other as it turns, the real parts do
    not), and piece pairs already overlapping at the home pose are skipped.
    Source: score_arm.RobotMeshModel."""

    def __init__(self, urdf, entry, mesh_dir):
        self.urdf = urdf
        self.names = list(entry['arm_joints'])
        chain = [entry['base_link']] + [urdf.joints[jn]['child'] for jn in self.names]
        self.links, self.missing, self.pieces = [], [], {}
        for ln in chain:
            el = urdf.links.get(ln)
            meshes = []
            for tag in ('collision', 'visual'):
                for g in ([] if el is None else el.findall(tag)):
                    geo = g.find('geometry')
                    m = None if geo is None else geo.find('mesh')
                    if m is None:
                        continue
                    o = g.find('origin')
                    xyz, rr = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
                    if o is not None:
                        if o.get('xyz'):
                            xyz = tuple(float(v) * 1000.0 for v in o.get('xyz').split())
                        if o.get('rpy'):
                            rr = tuple(float(v) for v in o.get('rpy').split())
                    sc = tuple(float(v) for v in (m.get('scale') or '1 1 1').split())
                    fn = os.path.basename(m.get('filename'))
                    meshes.append((os.path.join(mesh_dir, fn), (rpy(*rr), xyz), sc))
                if meshes:
                    break
            if not meshes or not all(os.path.isfile(p) for p, _T, _s in meshes):
                self.missing.append(ln)
                continue
            tris = []
            for pth, T, sc in meshes:
                for tri in read_stl(pth):
                    tris.append(tuple(xf(T, (p[0] * sc[0] * 1000.0, p[1] * sc[1] * 1000.0,
                                             p[2] * sc[2] * 1000.0)) for p in tri))
            self.links.append(ln)
            self.pieces[ln] = self._pieces(tris)
        self.usable = len(self.links) >= 2
        self.baseline = self._baseline()

    @staticmethod
    def _pieces(tris):
        cents = [mul(add(add(a, b), c), 1.0 / 3.0) for a, b, c in tris]
        k = max(4, min(12, len(tris) // 2500 + 4))
        rnd = random.Random(MESH_KMEANS_SEED)
        centres = [cents[i] for i in rnd.sample(range(len(cents)), min(k, len(cents)))]
        assign = [0] * len(cents)
        for _ in range(12):
            for i, c in enumerate(cents):
                assign[i] = min(range(len(centres)), key=lambda j: (
                    (c[0] - centres[j][0]) ** 2 + (c[1] - centres[j][1]) ** 2
                    + (c[2] - centres[j][2]) ** 2))
            for j in range(len(centres)):
                mem = [cents[i] for i in range(len(cents)) if assign[i] == j]
                if mem:
                    centres[j] = mul((sum(p[0] for p in mem), sum(p[1] for p in mem),
                                      sum(p[2] for p in mem)), 1.0 / len(mem))
        out = []
        dirs = ico_dirs()
        for j in range(len(centres)):
            verts = [p for i, tri in enumerate(tris) if assign[i] == j for p in tri]
            if not verts:
                continue
            ext = set()
            for d in dirs:
                ext.add(max(verts, key=lambda p: dot(p, d)))
            out.append(Prim('hull', (tuple(ext),), I3, (0.0, 0.0, 0.0)))
        return out

    def _frames(self, qdeg):
        q = dict(zip(self.names, [math.radians(v) for v in qdeg]))
        return dict((ln, self.urdf.link_frame(ln, q)) for ln in self.links)

    def _baseline(self):
        T = self._frames([0.0] * len(self.names))
        skip = set()
        for i in range(len(self.links)):
            for j in range(i + 2, len(self.links)):
                a, b = self.links[i], self.links[j]
                for ia, pa in enumerate(self.pieces[a]):
                    for ib, pb in enumerate(self.pieces[b]):
                        if prims_overlap(pa, T[a], pb, T[b]):
                            skip.add((a, ia, b, ib))
        return skip

    def collides(self, qdeg):
        """Does the robot hit itself at qdeg (arm joints, degrees)?"""
        T = self._frames(qdeg)
        for i in range(len(self.links)):
            for j in range(i + 2, len(self.links)):
                a, b = self.links[i], self.links[j]
                for ia, pa in enumerate(self.pieces[a]):
                    ca = xf(T[a], pa.c)
                    for ib, pb in enumerate(self.pieces[b]):
                        if (a, ia, b, ib) in self.baseline:
                            continue
                        if norm(sub(ca, xf(T[b], pb.c))) > pa.r + pb.r:
                            continue
                        if prims_overlap(pa, T[a], pb, T[b]):
                            return True
        return False


def robot_model(urdf, entry, mesh_dir=None):
    """(robot collision model, source text) or (None, why): the robot's own meshes when a
    directory is given, else the URDF's primitive collision geometry, else none.
    Source: score_arm.robot_model."""
    rm, source = None, None
    if mesh_dir:
        rm = RobotMeshModel(urdf, entry, mesh_dir)
        source = ('robot meshes in %s (convex pieces by k-means, hull extreme points in 162 '
                  'directions); links without a mesh there: %s'
                  % (mesh_dir, ', '.join(rm.missing) or 'none'))
        if not rm.usable:
            rm = None
    if rm is None:
        pm = RobotModel(urdf, entry)
        if pm.usable:
            rm, source = pm, 'the URDF\'s own primitive <collision> geometry (coarse)'
    if rm is None:
        return None, 'not computed, needs robot meshes'
    return rm, source
