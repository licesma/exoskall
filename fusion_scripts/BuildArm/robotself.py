"""EXO-672, EXO-916 item 1: the ROBOT's own self-collision, so the planner's coverage targets are
poses the robot can take (rule 4 counts only those; the checker redraws the others with its
robot model).

Standard libraries (owner: a standard library that solves the problem is used, never rebuilt):
pinocchio builds the robot's kinematic model from its URDF and places the collision geometry,
coal tests the robot's link meshes against each other (a bounding volume hierarchy of the
triangles, exact on the meshes, no own hulls). The pins are the checker's migration pins
(EXO-885, /tmp/exo885/requirements.txt: pin 4.1.0, coal 3.0.3, numpy 2.5.5, Python 3.13).
Both are imported only when a model is built, so the Fusion-facing modules (armgen, sweepgen,
pairgen, rangegate, BuildArmGen) import without them; without them the filter is OFF and every
plan says so, loudly, on stderr and in `status_of` (EXO-913: it was silently off on 12 of 18
arms).

Data only: the vendored model folder checker/common/robot_models/<arm key>/ (the checker package
is never imported, planner and judge stay independent), read by the folder's own rules
(checker/common/robot_models/README.md):
  * `links.json` {URDF link: [file, ...]} (metres, the link's own frame) replaces the URDF's mesh
    names where present; otherwise each link's <collision> meshes, else its <visual> ones, by
    file name (basename) in the folder, with the URDF's origin and scale;
  * each chain link is a rigid body: the meshes of every link joined to it by fixed joints
    (and, for the base, its fixed parents) are placed by pinocchio's frames, so a fixed child's
    geometry rides on its parent;
  * links are tested when their chain positions are at least two apart, less the maker's
    `disabled_pairs.json`; no pair is exempted because it touches at the URDF zero (on the
    vendored sets coal without that exemption agrees with the checker on 99.77 percent of
    38,000 shapes; with it, Jaco2 and Z1 drop to 0.983 and 0.963: EXO-885 robot_self.py).
A link of the chain with no mesh, a missing file or an unreadable one makes the model PARTIAL
(said in `status_of` and on stderr); a model with no pair of links to test is no model.
"""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
LINK_FILES = 'links.json'
DISABLED_PAIRS = 'disabled_pairs.json'
ROBOT_LIBS = ('pinocchio', 'coal', 'numpy')
_MODELS = {}
_STATUS = {}
_WARNED = set()


def default_dir(key):
    d = os.path.join(REPO, 'checker', 'common', 'robot_models', key or '')
    return d if key and os.path.isdir(d) else None


def warn(key, text):
    """Say it loudly, once per arm and text: the planner then optimises for poses the robot
    may not take."""
    if (key, text) in _WARNED:
        return
    _WARNED.add((key, text))
    sys.stderr.write('*** ROBOT SELF-COLLISION FILTER %s: %s ***\n' % (key or '?', text))
    sys.stderr.flush()


def libraries():
    """(pinocchio, coal, numpy) or None when any is missing (the filter is then off)."""
    try:
        import numpy as np
        import pinocchio as pin
        import coal
    except ImportError:
        return None
    return pin, coal, np


def versions():
    libs = libraries()
    if libs is None:
        return None
    pin, coal, np = libs
    return {'python': '%d.%d.%d' % sys.version_info[:3], 'pinocchio': pin.__version__,
            'coal': getattr(coal, '__version__', '?'), 'numpy': np.__version__}


def status_of(plan):
    """What the planner's robot self-collision filter was for this plan: {'on': bool, 'why',
    'partial', 'missing', 'pairs', 'source', 'libraries'} (plain data, for plan_data)."""
    model_for(plan)
    return dict(_STATUS.get(_key(plan)) or {'on': False, 'why': 'no plan key or URDF'})


def _key(plan):
    d = plan.get('robot_meshes') or default_dir(plan.get('key'))
    return (plan.get('urdf'), d, tuple(plan['names'][lab] for lab in plan['order']))


def _folder_json(mesh_dir, name):
    p = os.path.join(mesh_dir, name)
    if not os.path.isfile(p):
        return None
    with open(p) as fh:
        rec = json.load(fh)
    if rec is None:
        raise ValueError('%s: JSON null, not a record' % name)
    return rec


def _urdf(path):
    """(links {name: element}, joints {name: {parent, child, type}}) of a URDF."""
    root = ET.parse(path).getroot()
    links = dict((L.get('name'), L) for L in root.findall('link'))
    joints = {}
    for j in root.findall('joint'):
        joints[j.get('name')] = {'parent': j.find('parent').get('link'),
                                 'child': j.find('child').get('link'), 'type': j.get('type')}
    return links, joints


def rigid_group(joints, link, follow_parents=False):
    """Every link joined to `link` by fixed joints only (its fixed children, recursively; with
    `follow_parents` also its fixed parents and their fixed children), `link` first."""
    kids, parent_of = {}, {}
    for nm, j in joints.items():
        kids.setdefault(j['parent'], []).append(j)
        parent_of[j['child']] = j
    out, seen, todo = [], set([link]), [link]
    while todo:
        ln = todo.pop(0)
        out.append(ln)
        for j in sorted(kids.get(ln, []), key=lambda j_: j_['child']):
            if j['type'] == 'fixed' and j['child'] not in seen:
                seen.add(j['child'])
                todo.append(j['child'])
        pj = parent_of.get(ln)
        if follow_parents and pj is not None and pj['type'] == 'fixed' \
                and pj['parent'] not in seen:
            seen.add(pj['parent'])
            todo.append(pj['parent'])
    return out


def _origin(el):
    o = el.find('origin')
    xyz, rpy = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    if o is not None:
        if o.get('xyz'):
            xyz = [float(v) for v in o.get('xyz').split()]
        if o.get('rpy'):
            rpy = [float(v) for v in o.get('rpy').split()]
    return xyz, rpy


def _has_geometry(el):
    return el is not None and any(g_.find('geometry') is not None
                                  for tag in ('collision', 'visual') for g_ in el.findall(tag))


def link_meshes(links, link, mesh_dir, files):
    """[(path, xyz, rpy, scale)] of one URDF link's meshes in the folder: the files `links.json`
    maps it to (metres, link frame), else its <collision> meshes, else its <visual> ones."""
    if files is not None:
        return [(os.path.join(mesh_dir, fn), [0.0] * 3, [0.0] * 3, [1.0] * 3)
                for fn in files.get(link, [])]
    el = links.get(link)
    for tag in ('collision', 'visual'):
        found = []
        for g_ in ([] if el is None else el.findall(tag)):
            m = g_.find('geometry/mesh')
            if m is None:
                continue
            xyz, rpy = _origin(g_)
            sc = [float(v) for v in (m.get('scale') or '1 1 1').split()]
            if len(sc) != 3 or not all(math.isfinite(v) and v != 0.0 for v in sc):
                raise ValueError('%s: mesh scale %r is not three finite non-zero numbers'
                                 % (link, m.get('scale')))
            found.append((os.path.join(mesh_dir, os.path.basename(m.get('filename'))),
                          xyz, rpy, sc))
        if found:
            return found
    return []


def contacts_on(gdata):
    """EXO-966 (the checker's library migration, 0056134): pinocchio's collision requests leave
    coal's contacts off, and with them off coal missed a full overlap the checker built (two
    coincident 0.4 mm cubes). Every request of the robot's own pairs asks with contacts on.
    What no request setting finds: a mesh wholly inside another mesh (a BVH meets surfaces
    only); the robot's link meshes are tested as meshes."""
    for req in gdata.collisionRequests:
        req.enable_contact = True
    return gdata


class RobotSelf(object):
    """The robot's own links as coal meshes on a pinocchio model of its URDF. `collides(qv)`:
    does the robot hit itself at the arm joint angles qv (radians, along plan['joints'])?"""

    def __init__(self, plan, mesh_dir):
        pin, coal, np = libraries()
        self.key = plan.get('key')
        urdf = plan['urdf']
        names = [plan['names'][lab] for lab in plan['order']]
        links, joints = _urdf(urdf)
        chain = [joints[names[0]]['parent']] + [joints[n]['child'] for n in names]
        files = _folder_json(mesh_dir, LINK_FILES)
        dis = _folder_json(mesh_dir, DISABLED_PAIRS)
        disabled = set(frozenset(p) for p in (dis or {}).get('pairs', []))
        self.model = pin.buildModelFromUrdf(urdf)
        self.gmodel = pin.GeometryModel()
        self.missing, self.missing_files, self.unmapped = [], [], []
        loader = coal.MeshLoader()
        pos = []
        for k, ln in enumerate(chain):
            n0 = len(pos)
            for gl in rigid_group(joints, ln, follow_parents=(k == 0)):
                if files is not None and gl not in files and _has_geometry(links.get(gl)):
                    self.unmapped.append(gl)
                fid = self.model.getFrameId(gl)
                if fid >= self.model.nframes:
                    continue
                fr = self.model.frames[fid]
                for i, (path, xyz, rpy, sc) in enumerate(link_meshes(links, gl, mesh_dir,
                                                                      files)):
                    if not os.path.isfile(path):
                        self.missing_files.append(os.path.basename(path))
                        continue
                    geom = loader.load(path, np.asarray(sc, dtype=float))
                    M = pin.SE3(pin.rpy.rpyToMatrix(*rpy), np.asarray(xyz, dtype=float))
                    go = pin.GeometryObject('%s/%s/%d' % (ln, gl, i), fr.parentJoint, fid,
                                            fr.placement * M, geom)
                    self.gmodel.addGeometryObject(go)
                    pos.append(k)
            if len(pos) == n0:
                self.missing.append(ln)
        self.chain = chain
        npairs = 0
        for a in range(len(pos)):
            for b in range(a + 1, len(pos)):
                if abs(pos[a] - pos[b]) < 2:
                    continue
                if frozenset((chain[pos[a]], chain[pos[b]])) in disabled:
                    continue
                self.gmodel.addCollisionPair(pin.CollisionPair(a, b))
                npairs += 1
        self.pairs = npairs
        self.data = self.model.createData()
        self.gdata = pin.GeometryData(self.gmodel)
        contacts_on(self.gdata)
        self.partial = bool(self.missing or self.missing_files or self.unmapped)
        self.usable = npairs > 0
        self.disabled = sorted(' x '.join(sorted(p)) for p in disabled)
        # the arm joints' places in pinocchio's configuration (a continuous joint is cos, sin)
        self.slots = []
        for n in names:
            jm = self.model.joints[self.model.getJointId(n)]
            self.slots.append((jm.idx_q, jm.nq))
        self.q0 = pin.neutral(self.model)
        self._pin = pin

    def collides(self, qv):
        q = self.q0.copy()
        for (i, nq), a in zip(self.slots, qv):
            if nq == 1:
                q[i] = a
            else:
                q[i], q[i + 1] = math.cos(a), math.sin(a)
        return bool(self._pin.computeCollisions(self.model, self.data, self.gmodel, self.gdata,
                                                q, True))


def model_for(plan):
    """The robot self-collision model for a plan (cached per arm), or None when the filter is
    off - said loudly every time a new arm finds it off (no libraries, no model folder, an
    unreadable folder, nothing to test); a partial model is used and said to be partial."""
    if not plan.get('urdf') or not plan.get('names'):
        return None
    key = _key(plan)
    if key in _MODELS:
        return _MODELS[key]
    d = key[1]
    arm = plan.get('key')
    st = {'on': False, 'source': d, 'libraries': None, 'partial': None, 'missing': None,
          'pairs': 0, 'why': None}
    m = None
    if not d:
        st['why'] = ('no vendored robot model for %r (checker/common/robot_models/<key>/): '
                     'targets the robot cannot take are not redrawn' % arm)
    elif libraries() is None:
        st['why'] = ('pinocchio, coal or numpy cannot be imported in this Python (%s): run the '
                     'planner in the pinned environment (EXO-885 requirements)'
                     % sys.executable)
    else:
        st['libraries'] = versions()
        try:
            m = RobotSelf(plan, d)
        except Exception as e:          # an unreadable folder or URDF: off, named, never silent
            st['why'] = 'the model folder %s cannot be read: %s: %s' % (d, type(e).__name__, e)
            m = None
        if m is not None:
            st.update(partial=m.partial, missing=m.missing, missing_files=m.missing_files,
                      unmapped=m.unmapped, pairs=m.pairs, disabled=m.disabled)
            if not m.usable:
                st['why'] = 'no pair of links two apart in the chain has a mesh: no model'
                m = None
            else:
                st['on'] = True
                st['why'] = ('coal on the meshes of %s, %d object pairs (links two or more '
                             'apart in the chain%s)' % (
                                 d, m.pairs, ', less the maker\'s %s' % m.disabled
                                 if m.disabled else ''))
                if m.partial:
                    warn(arm, 'PARTIAL: links without a mesh %s, files absent %s, links the '
                              'map leaves out %s' % (m.missing, m.missing_files, m.unmapped))
    if m is None:
        warn(arm, 'OFF: ' + st['why'])
    _MODELS[key] = m
    _STATUS[key] = st
    return m
