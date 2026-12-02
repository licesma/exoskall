"""Interference on the reviewers' witnesses (EXO-713 item 4): contact and fit pairs are not
clashes, a real 1.25 mm3 penetration is not a sliver, the box prefilter keeps a true overlap,
an open mesh is NOT CHECKED, a design exemption needs geometry, and the gen-v3 YAM pose
(0, 5, 5, -70, 0, 0) gives Codex's two clashes."""
import math
import unittest

from build123d import Axis, Compound, Location, Shell, Solid

import probe as T
from exosolid import build as B, check as CK, dump as D, meshes as MS, parts as P, pose as K, urdf as U

IDENT = (T.I3, [0.0, 0.0, 0.0])


def run(shapes, d=None, **meta):
    parts = [P.Part('p%d' % i, 'link', s, 0) for i, s in enumerate(shapes)]
    ms = MS.MeshSet(parts)
    return CK.interference(d or {}, parts, [IDENT], ms), ms


class ContactAndFit(unittest.TestCase):
    def test_pin_in_its_bore_is_no_clash(self):
        """Codex: a 26 mm pin in a matching bore, true overlap 0; the mesh read 4.13 mm3."""
        pin = Solid.make_cylinder(26, 50).rotate(Axis.Z, 360 / 252 / 2)
        cover = Solid.make_cylinder(35, 50).cut(Solid.make_cylinder(26, 50))
        res, _ms = run([pin, cover])
        self.assertEqual(res['pairs_tested'], 1)
        self.assertFalse([r for r in res['rows'] if r['class'].startswith(('CLASH', 'sliver'))], res['rows'])

    def test_equal_cylinders_in_contact(self):
        """Fable: a shaft in a hole of the same radius (r 27, 20.5 long, turned 0.7 deg): up to
        1.82 mm3 on the mesh; no clash."""
        r, h = 27.0, 20.5
        block = Solid.make_box(4 * r, 4 * r, h).moved(Location((-2 * r, -2 * r, 0))).cut(Solid.make_cylinder(r, h))
        shaft = Solid.make_cylinder(r, h).rotate(Axis.Z, 0.7)
        res, _ms = run([block, shaft])
        self.assertFalse([r_ for r_ in res['rows'] if r_['class'].startswith(('CLASH', 'sliver'))], res['rows'])

    def test_thin_real_penetration_is_kept(self):
        """Codex: a r 100 cylinder into a flat by 0.0026 mm, 1.24992 mm3 analytic; the mesh read
        0 and the first version called it a sliver."""
        r, h, depth = 100.0, 500.0, 0.0026
        pin = Solid.make_cylinder(r, h).rotate(Axis.Z, 360 / 252 / 2)
        border = Solid.make_box(2, 12, h).moved(Location((r - depth, -6, 0)))
        want = h * (r * r * math.acos(1 - depth / r) - (r - depth) * math.sqrt(2 * r * depth - depth ** 2))
        res, _ms = run([pin, border])
        row = res['rows'][0]
        self.assertAlmostEqual(row['volume_mm3'], want, delta=1e-3)
        self.assertTrue(row['class'].startswith('CLASH'), row)
        self.assertEqual(row['mesh_mm3'], 0.0)          # both numbers kept

    def test_box_prefilter_keeps_a_true_overlap(self):
        """Codex's sphere probe: two r 100 spheres overlapping by 0.0146 mm (0.0335 mm3); their
        inscribed meshes' boxes are 0.0126 mm apart. The pair must be checked and reported."""
        from scipy.spatial import ConvexHull
        from scipy.spatial.transform import Rotation
        import numpy as np
        r = 100.0
        a = Solid.make_sphere(r, angle1=-90, angle2=90)
        v, _t, _b = MS.tessellate(a)
        hull = ConvexHull(v)
        n = hull.equations[np.argmax(hull.equations[:, 3])]
        R = Rotation.align_vectors([[1, 0, 0]], [n[:3]])[0].as_matrix()
        deficit = r + n[3]
        delta = (2 * deficit - .01) * .85
        M1 = (R.tolist(), [0, 0, 0])
        M2 = ((np.diag([-1, 1, -1]) @ R).tolist(), [2 * r - delta, 0, 0])
        parts = [P.Part('a', 'link', a, 0), P.Part('b', 'link', a, 1)]
        ms = MS.MeshSet(parts)
        res = CK.interference({}, parts, [M1, M2], ms)
        self.assertEqual(res['pairs_tested'], 1)
        want = math.pi * (6 * r - delta) * delta ** 2 / 12
        self.assertEqual(len(res['rows']), 1)
        self.assertAlmostEqual(res['rows'][0]['volume_mm3'], want, delta=0.2 * want)

    def test_real_overlap_stays_a_clash(self):
        """Two boxes 2 mm into each other: 50 x 50 x 2 = 5000 mm3, a CLASH."""
        a = Solid.make_box(50, 50, 10)
        b = Solid.make_box(50, 50, 10).moved(Location((0, 0, 8)))
        res, _ms = run([a, b])
        self.assertAlmostEqual(res['rows'][0]['volume_mm3'], 5000.0, places=3)
        self.assertTrue(res['rows'][0]['class'].startswith('CLASH'))


class OpenMesh(unittest.TestCase):
    def test_open_shell_is_not_checked(self):
        """Fable: an open shell read 0 mm3 against a cube inside it."""
        box = Solid.make_box(10, 10, 10)
        sh = Shell(box.faces()[:5])
        cube = Solid.make_box(6, 6, 6).moved(Location((2, 2, 2)))
        parts = [P.Part('open', 'link', sh, 0), P.Part('cube', 'link', cube, 0)]
        ms = MS.MeshSet(parts)
        self.assertFalse(ms.usable[0])
        res = CK.interference({}, parts, [IDENT], ms)
        self.assertEqual(res['rows'][0]['class'], 'NOT CHECKED')
        self.assertIsNone(res['rows'][0]['volume_mm3'])
        self.assertEqual(len(res['not_checked']), 1)


class DesignByGeometry(unittest.TestCase):
    """Codex: two bodies of module A1 overlapping by 27 mm3 at (100, 100, 100), far from the
    module, were exempt as 'design (bearing)' by their side labels."""

    def test_overlap_outside_the_module_is_a_finding(self):
        a = Solid.make_box(3, 3, 3).translate((100, 100, 100))
        d = {'module': T.MODULE}
        for side in ('rotor', 'stator'):
            parts = [P.Part('fixed', 'module_step', a, 0, joint='A1', side='stator'),
                     P.Part('test', 'module_step', a, 0 if side == 'stator' else 1, joint='A1', side=side)]
            for p in parts:
                p.meta['frame'] = (T.I3, [0.0, 0.0, 0.0])
            ms = MS.MeshSet(parts)
            res = CK.interference(d, parts, [IDENT, IDENT], ms)
            self.assertEqual(len(res['rows']), 1, side)
            self.assertTrue(res['rows'][0]['class'].startswith('CLASH'), res['rows'][0])
            self.assertAlmostEqual(res['rows'][0]['outside_zone_mm3'], 27.0, places=6)


class YamGenV3Witness(unittest.TestCase):
    """Codex EXO-661: gen-v3 YAM at (0, 5, 5, -70, 0, 0) deg, link_A12 x end_A6 3,424.94 mm3 and
    link_A12 x link_A56 454.51 mm3 (independent FK on the STEP). The builder replays it from
    solids/witness_poses.json."""

    def test_witness_pose(self):
        d = D.load(T.fixture_path('gen-v3_yam.plan.json'))
        parts = B.build_parts(d)[0]
        kin = K.Kinematics(U.Urdf(D.urdf_path(d)[0]), d['modules'])
        ref, _src = D.reference_pose_deg(d)
        w = [x for x in B.witness_poses(d, ref) if 'witness_poses.json' in x['source']]
        self.assertEqual(len(w), 1)
        q = w[0]['pose_deg']
        self.assertEqual([q[lab] for lab in kin.labels], [0, 5, 5, -70, 0, 0])
        sub = [p for p in parts if p.name in ('link_A12', 'end_A6', 'link_A56')]
        ms = MS.MeshSet(sub)
        res = CK.interference(d, sub, kin.motions(q), ms)
        got = dict(((r['a'], r['b']), r) for r in res['rows'])
        self.assertAlmostEqual(got[('link_A12', 'end_A6')]['volume_mm3'], 3424.94, delta=0.5)
        self.assertAlmostEqual(got[('link_A12', 'link_A56')]['volume_mm3'], 454.51, delta=0.5)
        for k in (('link_A12', 'end_A6'), ('link_A12', 'link_A56')):
            self.assertTrue(got[k]['class'].startswith('CLASH'))
        # the dump's own range gate witnesses are read too
        gate = [x for x in B.witness_poses(d, ref) if 'planner_range_gate' in x['source']]
        self.assertGreater(len(gate), 0)


if __name__ == '__main__':
    unittest.main()
