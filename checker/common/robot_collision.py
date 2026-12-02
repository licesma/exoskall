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

Measured, not assumed (EXO-653, after Codex EXO-642):
  * each chain link is a RIGID BODY: the geometry of every link joined to it by fixed joints
    (`rigid_group`: its fixed children, and for the base also its fixed parents and their
    fixed children, such as a pedestal) is folded into it, placed by the fixed joints'
    origins, so moving identical geometry from a fixed child to its parent changes nothing;
  * neighbours are neighbours in the URDF chain (chain positions one apart), whatever links a
    mesh set leaves out, and a mesh set that leaves chain links out is marked `partial` (the
    links in `missing`, the absent files in `missing_files`) rather than taken as whole;
  * a mesh file that cannot be read (not an STL, a vertex that is not three finite numbers,
    no triangles), or a mesh scale that is not three finite non-zero numbers, makes the mesh
    model unavailable: `robot_model` returns (None, 'robot model unavailable: ...'), never an
    exception;
  * a convex piece that vanishes when eroded by the collision tolerance (a flat or degenerate
    piece: it can never meet anything) is lost, named in `lost_pieces`; a chain link that loses
    every piece has no geometry (in `missing`), and any lost piece makes the model `partial`;
  * a model with no pair of links it can test (fewer than two links at least two apart in the
    chain, less the maker's disabled pairs) tells nothing: it is no model (unusable, `why`),
    whatever its parts (EXO-880: two adjacent SO-101 links decided a FAIL as a model).

What a model folder may add (EXO-794; checker.common.robot_models):
  * LINK_FILES (`links.json`, {URDF link: [STL file, ...]}, metres, each in its link's own
    frame): the files to use for each link instead of the names the URDF's <mesh> elements
    give, for a URDF whose own geometry the checker cannot read (KUKA iiwa: cylinders, glTF,
    OBJ); a link it does not list has no mesh, and when the URDF gives that link geometry the
    model is `partial` (`unmapped`: a map cannot make a body the folder leaves out, Panda's
    hand, complete); a key that is no URDF link makes the model unavailable;
  * DISABLED_PAIRS (`disabled_pairs.json`, {"source": text, "pairs": [[link, link], ...]}):
    pairs of chain links its MAKER documents as never checked (Franka's SRDF disables
    panda_link5 x panda_link7: its padded collision meshes overlap at the default pose), each
    file citing its source; those pairs are never tested.
Either file malformed (not JSON of that shape, JSON null, a link off the chain, no source)
makes the model unavailable, named, never silently ignored.

Rule 3's software half (the share of device poses the robot also reaches without hitting
itself; reported, not a verdict) and rule 4 (robot targets drawn where the robot does not hit
itself) both use it.

Ported from scorer-3 (tools/score_arm.py at df7949b): RobotModel, read_stl, ico_dirs,
RobotMeshModel, robot_model; EXO-653: rigid_group (fixed geometry folded), chain adjacency,
partial mesh sets, unreadable meshes.
"""
import json
import math
import os
import random
import struct

from .collision import Prim, prims_overlap
from .transforms import I3, IDENTITY, add, compose, dot, mm, mt, mtv, mul, norm, rpy, sub, unit, xf

MESH_KMEANS_SEED = 7          # k-means of a link's triangles into convex pieces
_ICO_DIRS = None
UNAVAILABLE = 'robot model unavailable'   # how robot_model begins the reason it has no model


class MeshError(ValueError):
    """A mesh file the checker cannot read as triangles of finite numbers, or a model folder's
    own record (LINK_FILES, DISABLED_PAIRS) that is not what it must be."""


LINK_FILES = 'links.json'                 # a model folder's {URDF link: [STL file, ...]}
DISABLED_PAIRS = 'disabled_pairs.json'    # a model folder's maker-documented unchecked pairs


def _folder_json(mesh_dir, name):
    """The parsed JSON file `name` of a model folder, or None when it has none; MeshError
    when it is not JSON, or is JSON null (a file that says nothing is not an absent file:
    EXO-880, a null disabled_pairs.json re-enabled the pair it disables)."""
    p = os.path.join(mesh_dir, name)
    if not os.path.isfile(p):
        return None
    try:
        with open(p) as fh:
            rec = json.load(fh)
    except ValueError as e:
        raise MeshError('%s: not JSON (%s)' % (name, e))
    if rec is None:
        raise MeshError('%s: JSON null, not a record' % name)
    return rec


def link_files(mesh_dir, urdf=None):
    """{URDF link: [file name, ...]} from the folder's LINK_FILES, or None when it has none;
    MeshError unless it is an object of lists of plain file names whose keys are links of the
    URDF (when given)."""
    files = _folder_json(mesh_dir, LINK_FILES)
    if files is None:
        return None
    if not isinstance(files, dict) or not all(
            isinstance(v, list) and all(isinstance(f, str) and f and os.path.basename(f) == f
                                        for f in v) for v in files.values()):
        raise MeshError('%s: not {URDF link: [file name, ...]}' % LINK_FILES)
    unknown = sorted(k for k in files if urdf is not None and k not in urdf.links)
    if unknown:
        raise MeshError('%s: %s not a link of the URDF' % (LINK_FILES, ', '.join(unknown)))
    return files


def disabled_pairs(mesh_dir, chain):
    """(set of frozenset({link, link}), source text) from the folder's DISABLED_PAIRS, or
    (set(), None) when it has none; MeshError unless it names a source and pairs of two
    distinct links of the chain."""
    rec = _folder_json(mesh_dir, DISABLED_PAIRS)
    if rec is None:
        return set(), None
    source = rec.get('source') if isinstance(rec, dict) else None
    pairs = rec.get('pairs') if isinstance(rec, dict) else None
    if not isinstance(source, str) or not source.strip():
        raise MeshError('%s: no source cited' % DISABLED_PAIRS)
    if not isinstance(pairs, list) or not pairs:
        raise MeshError('%s: no pairs' % DISABLED_PAIRS)
    out = set()
    for p in pairs:
        if not (isinstance(p, list) and len(p) == 2 and all(isinstance(x, str) for x in p)
                and p[0] != p[1]):
            raise MeshError('%s: %r is not a pair of two links' % (DISABLED_PAIRS, p))
        off = [x for x in p if x not in chain]
        if off:
            raise MeshError('%s: %s not on the chain %s' % (DISABLED_PAIRS, ', '.join(off),
                                                           ' - '.join(chain)))
        out.add(frozenset(p))
    return out, source


def _has_geometry(el):
    """Does a URDF <link> element carry any <collision> or <visual> geometry?"""
    return el is not None and any(g.find('geometry') is not None
                                  for tag in ('collision', 'visual') for g in el.findall(tag))


def _scale(text, link, filename):
    """A <mesh> scale as three finite non-zero numbers ('1 1 1' when absent); MeshError
    otherwise (EXO-880: a two-number scale raised IndexError in rule 3)."""
    try:
        sc = tuple(float(v) for v in (text or '1 1 1').split())
    except ValueError:
        sc = ()
    if len(sc) != 3 or not all(math.isfinite(v) and v != 0.0 for v in sc):
        raise MeshError('%s of %s: mesh scale %r is not three finite non-zero numbers'
                        % (filename, link, text))
    return sc


def chain_links(urdf, entry):
    """The base-to-tip chain: the corpus base link, then each arm joint's child link."""
    return [entry['base_link']] + [urdf.joints[jn]['child'] for jn in entry['arm_joints']]


def _inverse(T):
    """The inverse of a rigid transform (R, t)."""
    R, t = T
    Rt = mt(R)
    return Rt, mul(mtv(R, t), -1.0)


def rigid_group(urdf, link, follow_parents=False):
    """[(link, T link-from-group-link)] of every link joined to `link` by fixed joints only:
    its fixed children (recursively), and with `follow_parents` its fixed parents and their
    fixed children (the base: a pedestal, a controller box). `link` itself comes first, with
    the identity. A movable joint is never crossed."""
    kids = {}
    for j in urdf.joints.values():
        kids.setdefault(j['parent'], []).append(j)
    out, seen, todo = [], set([link]), [(link, IDENTITY)]
    while todo:
        ln, T = todo.pop(0)
        out.append((ln, T))
        for j in kids.get(ln, []):
            if j['type'] == 'fixed' and j['child'] not in seen:
                seen.add(j['child'])
                todo.append((j['child'], compose(T, j['origin'])))
        jn = urdf.parent_joint.get(ln)
        if follow_parents and jn is not None and urdf.joints[jn]['type'] == 'fixed':
            parent = urdf.joints[jn]['parent']
            if parent not in seen:
                seen.add(parent)
                todo.append((parent, compose(T, _inverse(urdf.joints[jn]['origin']))))
    return out


def _origin(el):
    """(R, xyz mm) of a <collision> or <visual> element's <origin> (identity when absent)."""
    o = el.find('origin')
    xyz, rr = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    if o is not None:
        if o.get('xyz'):
            xyz = tuple(float(v) * 1000.0 for v in o.get('xyz').split())
        if o.get('rpy'):
            rr = tuple(float(v) for v in o.get('rpy').split())
    return rpy(*rr), xyz


def _posed(T, R, xyz):
    """(R, t) of geometry at (R, xyz) in a group link, in the chain link's frame (T)."""
    if T is IDENTITY:
        return R, xyz
    return mm(T[0], R), xf(T, xyz)


class RobotModel(object):
    """The robot's own collision geometry from URDF primitives. Usable only when every link of
    the base-to-tip chain carries <collision> geometry (its own, or of a link fixed to it:
    `rigid_group`) made of boxes, cylinders and spheres; a URDF with meshes (most of the
    corpus) cannot tell. Source: score_arm.RobotModel (EXO-653: fixed geometry folded)."""

    def __init__(self, urdf, entry):
        self.urdf = urdf
        self.names = list(entry['arm_joints'])
        chain = chain_links(urdf, entry)
        self.links = chain
        self.prims = {}
        self.why = None
        self.partial, self.missing = False, []
        for k, ln in enumerate(chain):
            ps = self._body_prims(urdf, ln, k == 0)
            if self.why:
                break
            if not ps:
                self.why = 'link %s has no collision geometry' % ln
                break
            self.prims[ln] = ps
        if self.why is None and len(chain) < 3:
            self.why = 'no pair of links it can test (a chain of %d links)' % len(chain)
        self.usable = self.why is None

    def _body_prims(self, urdf, ln, is_base):
        """The primitives of chain link ln's rigid body: its own <collision> geometry (a kind
        other than box, cylinder, sphere makes the model unusable: `why`), then that of every
        link fixed to it (geometry of another kind there is left out and named in `missing`,
        the model `partial`)."""
        ps = []
        for gl, T in rigid_group(urdf, ln, follow_parents=is_base):
            el = urdf.links.get(gl)
            for c in ([] if el is None else el.findall('collision')):
                p = self._prim(c, T)
                if p is not None:
                    ps.append(p)
                    continue
                g = c.find('geometry')
                kind = None if g is None or not len(g) else g[0].tag
                if gl == ln:
                    self.why = 'link %s has %s collision geometry' % (ln, kind)
                    return ps
                self.missing.append('%s (fixed to %s): %s collision geometry' % (gl, ln, kind))
                self.partial = True
        return ps

    @staticmethod
    def _prim(c, T):
        """The Prim of one <collision> element (box, cylinder, sphere) posed in the chain
        link's frame by T, or None for any other geometry."""
        R, xyz = _origin(c)
        R, xyz = _posed(T, R, xyz)
        g = c.find('geometry')
        kind = None if g is None or not len(g) else g[0].tag
        if kind == 'box':
            return Prim('box', tuple(float(v) * 500.0 for v in g[0].get('size').split()), R, xyz)
        if kind == 'cylinder':
            r = float(g[0].get('radius')) * 1000.0
            h = float(g[0].get('length')) * 500.0
            return Prim('cyl', (r, -h, h), R, xyz)
        if kind == 'sphere':
            return Prim('sphere', (float(g[0].get('radius')) * 1000.0,), R, xyz)
        return None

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
    Raises MeshError when the file is not triangles of three finite numbers per vertex (or
    has none). Source: score_arm.read_stl (EXO-653: MeshError instead of a ValueError deep in
    the arithmetic)."""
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
            return _checked(tris, path)
    txt = data.decode('ascii', 'replace').split()
    pts = []
    for i, w in enumerate(txt):
        if w == 'vertex':
            try:
                pts.append(tuple(float(x) for x in txt[i + 1:i + 4]))
            except ValueError:
                raise MeshError('%s: a vertex is not three numbers: %s'
                                % (os.path.basename(path), ' '.join(txt[i:i + 4])))
    for k in range(0, len(pts) - 2, 3):
        tris.append((pts[k], pts[k + 1], pts[k + 2]))
    return _checked(tris, path)


def _checked(tris, path):
    """The triangles, when there are some and every vertex is three finite numbers."""
    if not tris:
        raise MeshError('%s: no triangles' % os.path.basename(path))
    for tri in tris:
        for p in tri:
            if len(p) != 3 or not all(math.isfinite(v) for v in p):
                raise MeshError('%s: a vertex is not three finite numbers: %r'
                                % (os.path.basename(path), p))
    return tris


class RobotMeshModel(object):
    """The robot's own links from mesh files (collision, else visual), each cut into convex
    pieces: k-means on triangle centroids, each piece the hull of its vertices kept as its
    extreme points in 162 directions (an over-approximation of the piece). Each chain link is
    its rigid body (`rigid_group`: the meshes of links fixed to it are folded in). Only links
    that are not neighbours in the URDF chain are tested (chain positions at least two apart,
    whatever the mesh set leaves out: the usual adjacent-link exclusion, convex pieces of two
    links sharing a joint sweep into each other as it turns, the real parts do not), and piece
    pairs already overlapping at the home pose are skipped. `missing` (chain links without any
    mesh file), `missing_files` and `partial` say what the mesh set leaves out; `unreadable`
    names a file that is no mesh, or a folder record (LINK_FILES, DISABLED_PAIRS) that is not
    what it must be (the model is then not usable). `link_files` is the folder's LINK_FILES
    map (None: the URDF's mesh names), `disabled` and `disabled_source` its maker's pairs
    never tested.
    Source: score_arm.RobotMeshModel (EXO-653: fixed meshes folded, chain adjacency, partial,
    unreadable; EXO-794: LINK_FILES, DISABLED_PAIRS)."""

    def __init__(self, urdf, entry, mesh_dir):
        self.urdf = urdf
        self.names = list(entry['arm_joints'])
        chain = chain_links(urdf, entry)
        self.links, self.missing, self.missing_files, self.pieces = [], [], [], {}
        self.unmapped, self.lost_pieces = [], {}
        self.position = {}
        self.unreadable = None
        self.link_files, self.disabled, self.disabled_source = None, set(), None
        try:
            self.link_files = link_files(mesh_dir, urdf)
            self.disabled, self.disabled_source = disabled_pairs(mesh_dir, chain)
        except MeshError as e:
            self.unreadable = str(e)
            chain = []
        for k, ln in enumerate(chain):
            try:
                meshes = self._body_meshes(urdf, ln, mesh_dir, k == 0, self.link_files,
                                           self.unmapped)
                present = [m for m in meshes if os.path.isfile(m[0])]
                self.missing_files += [os.path.basename(m[0]) for m in meshes
                                       if m not in present]
                if not present:
                    self.missing.append(ln)
                    continue
                tris = self._triangles(present)
            except (MeshError, OSError, struct.error) as e:
                self.unreadable = str(e)
                break
            pieces = self._pieces(tris)
            lost = sum(1 for p in pieces if p.ero is None)
            if lost:
                self.lost_pieces[ln] = '%d of %d' % (lost, len(pieces))
            pieces = [p for p in pieces if p.ero is not None]
            if not pieces:
                self.missing.append(ln)               # every piece degenerate: no geometry
                continue
            self.links.append(ln)
            self.position[ln] = k
            self.pieces[ln] = pieces
        self.partial = bool(self.missing or self.missing_files or self.unmapped or
                            self.lost_pieces)
        self.why = self.unreadable or (None if self._pairs() else
                                       'no pair of links it can test (%d links with geometry, '
                                       'none two apart in the chain outside the disabled '
                                       'pairs)' % len(self.links))
        self.usable = self.why is None
        self.baseline = self._baseline() if self.usable else set()

    @staticmethod
    def _body_meshes(urdf, ln, mesh_dir, is_base, files=None, unmapped=None):
        """[(file path, T chain-link-from-mesh, scale)] of chain link ln's rigid body: per link
        of `rigid_group`, its collision meshes, else its visual ones; with a folder's
        LINK_FILES map (`files`), the files it lists for that link instead (metres, the link's
        own frame), and a link of the body the map leaves out while the URDF gives it geometry
        is appended to `unmapped`. MeshError for a mesh scale that is not three finite
        non-zero numbers."""
        out = []
        for gl, T in rigid_group(urdf, ln, follow_parents=is_base):
            el = urdf.links.get(gl)
            if files is not None:
                if gl not in files and _has_geometry(el) and unmapped is not None:
                    unmapped.append(gl)
                out += [(os.path.join(mesh_dir, fn), T, (1.0, 1.0, 1.0))
                        for fn in files.get(gl, [])]
                continue
            for tag in ('collision', 'visual'):
                found = []
                for g in ([] if el is None else el.findall(tag)):
                    geo = g.find('geometry')
                    m = None if geo is None else geo.find('mesh')
                    if m is None:
                        continue
                    R, xyz = _origin(g)
                    fn = os.path.basename(m.get('filename'))
                    sc = _scale(m.get('scale'), gl, fn)
                    found.append((os.path.join(mesh_dir, fn), _posed(T, R, xyz), sc))
                if found:
                    out += found
                    break
        return out

    @staticmethod
    def _triangles(meshes):
        """Every triangle of the meshes, in the chain link's frame, mm."""
        tris = []
        for pth, T, sc in meshes:
            for tri in read_stl(pth):
                tris.append(tuple(xf(T, (p[0] * sc[0] * 1000.0, p[1] * sc[1] * 1000.0,
                                         p[2] * sc[2] * 1000.0)) for p in tri))
        return tris

    def _pairs(self):
        """The link pairs tested: chain positions at least two apart, less the maker's
        disabled pairs (DISABLED_PAIRS)."""
        return [(a, b) for i, a in enumerate(self.links) for b in self.links[i + 1:]
                if self.position[b] - self.position[a] >= 2
                and frozenset((a, b)) not in self.disabled]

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
        for a, b in self._pairs():
            for ia, pa in enumerate(self.pieces[a]):
                for ib, pb in enumerate(self.pieces[b]):
                    if prims_overlap(pa, T[a], pb, T[b]):
                        skip.add((a, ia, b, ib))
        return skip

    def collides(self, qdeg):
        """Does the robot hit itself at qdeg (arm joints, degrees)?"""
        T = self._frames(qdeg)
        for a, b in self._pairs():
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
    directory is given, else the URDF's primitive collision geometry, else none. A mesh file
    that cannot be read gives (None, 'robot model unavailable: ...'); a partial mesh set is
    used and said to be partial (the model's `partial`, and the source text).
    Source: score_arm.robot_model."""
    rm, source, mesh_why = None, None, None
    if mesh_dir:
        rm = RobotMeshModel(urdf, entry, mesh_dir)
        if rm.unreadable:
            return None, '%s: %s' % (UNAVAILABLE, rm.unreadable)
        source = ('robot meshes in %s (convex pieces by k-means, hull extreme points in 162 '
                  'directions); links without a mesh there: %s'
                  % (mesh_dir, ', '.join(rm.missing) or 'none'))
        if rm.partial:
            source += '; PARTIAL: files absent: %s' % (', '.join(rm.missing_files) or 'none')
            if rm.unmapped:
                source += '; links the URDF gives geometry and %s gives no file: %s' % (
                    LINK_FILES, ', '.join(rm.unmapped))
            if rm.lost_pieces:
                source += '; degenerate pieces lost: %s' % ', '.join(
                    '%s %s' % kv for kv in sorted(rm.lost_pieces.items()))
        if rm.disabled:
            source += '; never tested (the maker\'s): %s (%s)' % (', '.join(sorted(
                ' x '.join(sorted(p)) for p in rm.disabled)), rm.disabled_source)
        if not rm.usable:
            mesh_why = 'the meshes in %s: %s' % (mesh_dir, rm.why)
            rm = None
    if rm is None:
        pm = RobotModel(urdf, entry)
        if pm.usable:
            rm, source = pm, 'the URDF\'s own primitive <collision> geometry (coarse)'
            if pm.partial:
                source += '; PARTIAL: left out: %s' % '; '.join(pm.missing)
    if rm is None:
        if mesh_why:
            return None, '%s: %s' % (UNAVAILABLE, mesh_why)
        return None, 'not computed, needs robot meshes'
    return rm, source
