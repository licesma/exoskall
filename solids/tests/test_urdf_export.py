"""The device URDF package (EXO-816), judged with standard tools only: it loads in yourdfpy and in
pinocchio, also after the folder is moved; units are converted once (mm to m, deg to rad); each
mesh sits in its body's frame so that pinocchio's own geometry placements put it where the posed
B-rep is; pinocchio's FK on the export agrees with the robot URDF's FK and with points measured
on the STEP of a posed build, at rest and at mixed poses. `check_dump` runs the same on any dump;
the Corpus class runs it on YAM, Panda and SO-101 at gen-v0, gen-v2 and gen-v3."""
import json
import math
import os
import re
import shutil
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

import probe as T
from exosolid import build as B, check as CK, dump as D, export as X, pose as K

SCORES = os.path.normpath(os.path.join(T.HERE, '..', '..', 'scores'))
CORPUS = [('gen-v0__criteria-v0', a) for a in ('yam', 'franka_panda', 'so101')] + \
         [('gen-v2__criteria-v0__scorer-3', a) for a in ('yam', 'franka_panda', 'so101')] + \
         [('gen-v3__criteria-v0__scorer-3', a) for a in ('yam', 'franka_panda', 'so101')]


def mixed_poses(labels):
    return [dict((lab, (-1) ** i * (35.0 + 11.0 * i)) for i, lab in enumerate(labels)),
            dict((lab, 20.0 + 7.0 * i) for i, lab in enumerate(labels)),
            dict((lab, -60.0 + 23.0 * i) for i, lab in enumerate(labels))]


def check_dump(path, step_pose=True):
    """Export the dump's device, then measure it with yourdfpy, pinocchio and the STEP reader.
    Returns a dict of the numbers (mm, deg)."""
    d = D.load(path)
    parts, _m, _s, inv = B.build_parts(d)
    device, ms, pkg, robot = T.device(d, parts, inv)
    labels, names = device.labels, device.names
    out = {'parts': len(parts), 'joints': len(labels)}
    val = X.validate(pkg['path'], pkg['urdf'], [names[lab] for lab in labels], pkg['meshes'])
    out['loads'] = val['ok']
    out['loads_why'] = val['why']
    moved = tempfile.mkdtemp()
    try:
        dst = os.path.join(moved, 'elsewhere', 'pkg')
        shutil.copytree(pkg['path'], dst)
        shutil.rmtree(pkg['path'])
        v2 = X.validate(dst, pkg['urdf'], [names[lab] for lab in labels], pkg['meshes'])
        out['loads_after_move'] = v2['ok']
        dev2 = K.Device(os.path.join(dst, pkg['urdf']), labels, names)
        poses = [dict((lab, 0.0) for lab in labels)] + mixed_poses(labels)
        fk = B.fk_vs_robot(dev2, robot, parts, [('pose %d' % i, q) for i, q in enumerate(poses)])
        out['fk_vs_robot_mm'], out['fk_vs_robot_deg'] = fk['max_mm'], fk['max_deg']
        out['mesh_placement_mm'] = mesh_vs_brep(dst, pkg['urdf'], parts, dev2, poses[1])
    finally:
        shutil.rmtree(moved, True)
    if step_pose:
        out.update(step_points(d, parts, device, robot, poses[1]))
    return out


def mesh_vs_brep(pkg_dir, urdf, parts, device, q):
    """pinocchio's own placement of every collision mesh (buildGeomFromUrdf, updateGeometry-
    Placements) against the B-rep posed by the device motions: the largest distance between the
    two boxes' corners, mm (the mesh lies within one chord of the B-rep)."""
    import pinocchio as pin
    import trimesh
    path = os.path.join(pkg_dir, urdf)
    model = pin.buildModelFromUrdf(path)
    geom = pin.buildGeomFromUrdf(model, path, pin.GeometryType.COLLISION, package_dirs=[pkg_dir])
    data, gdata = model.createData(), pin.GeometryData(geom)
    chain = device.chain
    pin.updateGeometryPlacements(model, data, geom, gdata, chain.q(device.by_name(q)))
    by = dict((p.name, p) for p in parts)
    with open(os.path.join(pkg_dir, 'manifest.json')) as fh:
        part_of = dict((os.path.basename(r['mesh']), r['part']) for r in json.load(fh)['parts'] if r.get('mesh'))
    M = device.motions(q)
    worst = 0.0
    for k, g in enumerate(geom.geometryObjects):
        p = by[part_of[os.path.basename(g.meshPath)]]      # pinocchio names a geometry by its link
        mesh = trimesh.load(g.meshPath, force='mesh')
        oMg = gdata.oMg[k]
        V = (np.asarray(mesh.vertices) @ oMg.rotation.T + oMg.translation) * 1000.0
        bb = B.G.motion(p.shape, M[p.body]).bounding_box()
        a = np.array([[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]])
        b = np.array([V.min(axis=0), V.max(axis=0)])
        worst = max(worst, float(np.abs(a - b).max()))
    return worst


def step_label(name):
    """The STEP writer turns spaces and parentheses of a label into underscores."""
    return re.sub(r'[ ()]', '_', name)


def step_points(d, parts, device, robot, q):
    """The STEP of a posed build, read back: each part's centroid against the device FK applied
    to its centroid at rest (mm; the STEP text and OpenCascade's volume integration add up to
    about 3e-5 mm), and each stand-in stator's axis measured on the STEP against the ROBOT
    URDF's joint axis at that pose (deg, mm)."""
    from build123d import import_step
    tmp = tempfile.mkdtemp()
    try:
        M = device.motions(q)
        path = os.path.join(tmp, 'posed.step')
        B.export_step(parts, M, path, 'posed', 'heads')
        root = import_step(path)
        leaves = {}

        def walk(n):
            kids = list(getattr(n, 'children', []) or [])
            if not kids:
                leaves[n.label] = n
            for k in kids:
                walk(k)
        walk(root)
        worst = 0.0
        for p in parts:
            c0 = p.shape.center()
            want = K.se3(M[p.body]).act(np.array([c0.X, c0.Y, c0.Z]))
            c = leaves[step_label(p.name)].center()
            worst = max(worst, float(np.linalg.norm(np.array([c.X, c.Y, c.Z]) - want)))
        reread = []
        for p in parts:
            r = B.P.Part(p.name, p.kind, leaves[step_label(p.name)], 0, **p.meta)
            reread.append(r)
        rows = CK.module_axes(d, reread, robot, q, [K.IDENT] * (len(device.labels) + 1))
        ok = [r for r in rows if 'axis_vs_urdf_deg' in r]
        return {'step_centroid_vs_fk_mm': worst,
                'step_axis_vs_robot_deg': max(r['axis_vs_urdf_deg'] for r in ok) if ok else None,
                'step_line_vs_robot_mm': max(r['origin_off_urdf_axis_mm'] for r in ok) if ok else None,
                'step_axes_measured': len(ok)}
    finally:
        shutil.rmtree(tmp, True)


class Units(unittest.TestCase):
    """The URDF text against the dump: origins in m, axes the dump's signed module z, limits in
    rad of the stop windows; meshes in m in their body frame."""

    @classmethod
    def setUpClass(cls):
        cls.d = D.load(T.fixture_path('gen-v3_yam.plan.json'))
        cls.parts, _m, _s, cls.inv = B.build_parts(cls.d)
        cls.device, cls.ms, cls.pkg, cls.robot = T.device(cls.d, cls.parts, cls.inv)
        cls.root = ET.parse(os.path.join(cls.pkg['path'], cls.pkg['urdf'])).getroot()

    def test_joints_from_the_dump(self):
        prev = np.zeros(3)
        joints = dict((j.get('name'), j) for j in self.root.findall('joint'))
        for m in self.d['modules']:
            j = joints[m['joint']]                    # the robot's joint name
            t = np.array(m['t'])
            xyz = [float(x) for x in j.find('origin').get('xyz').split()]
            self.assertEqual(xyz, list((t - prev) * 1e-3))
            prev = t
            z = np.array(m['R'])[:, 2]
            ax = [float(x) for x in j.find('axis').get('xyz').split()]
            self.assertLess(np.abs(np.array(ax) - m['axis_sign'] * z / np.linalg.norm(z)).max(), 1e-15)
            lo, hi = self.d['planner_stop_windows_deg'][m['label']]
            self.assertEqual(float(j.find('limit').get('lower')), math.radians(lo))
            self.assertEqual(float(j.find('limit').get('upper')), math.radians(hi))
            self.assertEqual(j.find('origin').get('rpy'), '0 0 0')

    def test_one_visual_and_collision_per_part(self):
        names = [v.get('name') for v in self.root.iter('visual')]
        self.assertEqual(sorted(names), sorted(p.name for p in self.parts))
        self.assertEqual(sorted(c.get('name') for c in self.root.iter('collision')), sorted(names))

    def test_meshes_in_metres_in_the_body_frame(self):
        import trimesh
        frames = X.body_frames(self.d)
        with open(os.path.join(self.pkg['path'], 'manifest.json')) as fh:
            files = dict((r['part'], r['mesh']) for r in json.load(fh)['parts'])
        for p in self.parts:
            rel = files[p.name]
            V = trimesh.load(os.path.join(self.pkg['path'], rel), force='mesh').vertices * 1000.0 + frames[p.body][1]
            bb = p.shape.bounding_box()
            self.assertLess(np.abs(V.min(axis=0) - [bb.min.X, bb.min.Y, bb.min.Z]).max(), 0.011, p.name)
            self.assertLess(np.abs(V.max(axis=0) - [bb.max.X, bb.max.Y, bb.max.Z]).max(), 0.011, p.name)

    def test_manifest(self):
        with open(os.path.join(self.pkg['path'], 'manifest.json')) as fh:
            man = json.load(fh)
        self.assertEqual(man['urdf_sha256'], X.sha256_file(os.path.join(self.pkg['path'], self.pkg['urdf'])))
        self.assertEqual(man['dump']['sha256'], X.sha256_file(self.d['_path']))
        self.assertEqual(len(man['parts']), len(self.parts))
        self.assertEqual(set(r['link'] for r in man['parts']), set(l.get('name') for l in self.root.findall('link')))


class Fixtures(unittest.TestCase):
    def check(self, name, joints):
        r = check_dump(T.fixture_path(name))
        self.assertTrue(r['loads'], r['loads_why'])
        self.assertTrue(r['loads_after_move'])
        self.assertEqual(r['joints'], joints)
        self.assertLess(r['fk_vs_robot_mm'], 1e-6, r)
        self.assertLess(r['fk_vs_robot_deg'], 1e-6, r)
        self.assertLess(r['mesh_placement_mm'], 0.011, r)
        self.assertLess(r['step_centroid_vs_fk_mm'], 1e-4, r)
        self.assertLess(r['step_axis_vs_robot_deg'], 1e-6, r)
        self.assertLess(r['step_line_vs_robot_mm'], 1e-6, r)
        return r

    def test_yam_gen_v3(self):
        self.check('gen-v3_yam.plan.json', 6)

    def test_so101_gen_v2_refused_link(self):
        self.check('gen-v2_so101.plan.json', 5)

    def test_panda_seven_joints(self):
        self.check('gen-v0_panda_link45.plan.json', 7)


@unittest.skipUnless(os.path.isdir(SCORES), 'no scores/ in this checkout')
class Corpus(unittest.TestCase):
    """YAM, Panda and SO-101 at gen-v0, gen-v2, gen-v3 (scores/ dumps): the same measurements."""

    def test_nine_dumps(self):
        rows = []
        for tag, arm in CORPUS:
            path = os.path.join(SCORES, tag, 'dumps', '%s.plan.json' % arm)
            if not os.path.isfile(path):
                continue
            r = check_dump(path)
            rows.append((tag.split('__')[0], arm, r))
            self.assertTrue(r['loads'] and r['loads_after_move'], (arm, r['loads_why']))
            for k, tol in (('fk_vs_robot_mm', 1e-6), ('fk_vs_robot_deg', 1e-6), ('mesh_placement_mm', 0.011),
                           ('step_centroid_vs_fk_mm', 1e-4), ('step_axis_vs_robot_deg', 1e-6),
                           ('step_line_vs_robot_mm', 1e-6)):
                self.assertLess(r[k], tol, (tag, arm, k, r))
        self.assertGreaterEqual(len(rows), 9)
        if os.environ.get('EXOSOLID_PRINT'):
            for tag, arm, r in rows:
                print('%s %-13s joints %d parts %3d | FK vs robot %.2g mm %.2g deg | mesh placed %.3g mm | STEP '
                      'centroids %.2g mm, stator axes vs robot %.2g deg %.2g mm (%d) | loads %s, moved %s'
                      % (tag, arm, r['joints'], r['parts'], r['fk_vs_robot_mm'], r['fk_vs_robot_deg'],
                         r['mesh_placement_mm'], r['step_centroid_vs_fk_mm'], r['step_axis_vs_robot_deg'],
                         r['step_line_vs_robot_mm'], r['step_axes_measured'], r['loads'], r['loads_after_move']))


if __name__ == '__main__':
    unittest.main()
