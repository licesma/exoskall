"""URDF forward kinematics, pose parsing, the constants' provenance, a synthetic end link."""
import math
import os
import re
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(HERE, '..'))

from exosolid import check as CK, constants as C, parts as P, pose as K, urdf as U  # noqa: E402

URDF = """<robot name="t">
  <link name="base"/><link name="l1"/><link name="l2"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0.2 0 0" rpy="1.5707963267948966 0 0"/><axis xyz="0 0 1"/><limit lower="-2" upper="2"/></joint>
</robot>"""


class Kinematics(unittest.TestCase):
    def setUp(self):
        fd, self.path = tempfile.mkstemp(suffix='.urdf')
        with os.fdopen(fd, 'w') as fh:
            fh.write(URDF)
        self.u = U.Urdf(self.path)

    def tearDown(self):
        os.remove(self.path)

    def test_fk_at_zero_and_posed(self):
        _R, t, ax = self.u.joint_frame('j2')
        self.assertEqual([round(v, 9) for v in t], [200.0, 0.0, 100.0])
        self.assertEqual([round(v, 9) for v in ax], [0.0, -1.0, 0.0])    # z turned by roll +90
        _R, t, ax = self.u.joint_frame('j2', {'j1': math.pi / 2})
        self.assertEqual([round(v, 9) for v in t], [0.0, 200.0, 100.0])
        self.assertEqual([round(v, 9) for v in ax], [1.0, 0.0, 0.0])

    def test_product_of_exponentials_matches_the_chain(self):
        mods = [{'label': 'A1', 'joint': 'j1'}, {'label': 'A2', 'joint': 'j2'}]
        kin = K.Kinematics(self.u, mods)
        q = {'A1': 37.0, 'A2': -55.0}
        M = kin.motions(q)
        # a point fixed in l2 at q = 0, moved by M_2, against the chain FK of the same point
        p0 = [250.0, 10.0, 130.0]
        R0, t0, _a = self.u.joint_frame('j2')
        local = [sum(R0[k][i] * (p0[k] - t0[k]) for k in range(3)) for i in range(3)]
        Rq, tq, ax = self.u.joint_frame('j2', {'j1': math.radians(37.0)})
        Rj = U.mat_mul(Rq, U.axis_angle(self.u.joints['j2']['axis'], math.radians(-55.0)))
        want = [tq[i] + sum(Rj[i][k] * local[k] for k in range(3)) for i in range(3)]
        got = K.apply(M[2], p0)
        for a, b in zip(got, want):
            self.assertAlmostEqual(a, b, places=9)

    def test_pose_text(self):
        labels, names = ['A1', 'A2'], {'A1': 'j1', 'A2': 'j2'}
        self.assertEqual(K.parse_pose('A2=-25', labels, names), {'A2': -25.0})
        self.assertEqual(K.parse_pose('j1=10,A2=5', labels, names), {'A1': 10.0, 'A2': 5.0})
        self.assertEqual(K.parse_pose('1,2', labels, names), {'A1': 1.0, 'A2': 2.0})
        with self.assertRaises(ValueError):
            K.parse_pose('1,2,3', labels, names)


class Provenance(unittest.TestCase):
    """constants.py against fusion_scripts/BuildArm at HEAD and at every generator tag."""

    NAMES = ['TOP_SHOULDER_R', 'TOP_CENTRE_R', 'TOP_RECESS_R', 'TOP_RECESS_Z', 'TOP_PEG_AT',
             'ALIGN_MARK_ANGLE', 'ALIGN_MARK_W', 'ALIGN_MARK_D']

    def _read(self, rev, path):
        try:
            return subprocess.check_output(['git', '-C', REPO, 'show', '%s:%s' % (rev, path)],
                                           stderr=subprocess.DEVNULL).decode()
        except Exception:
            return None

    def test_armgen_constants_at_every_tag(self):
        for rev in ('HEAD', 'gen-v0', 'gen-v1', 'gen-v2', 'gen-v3'):
            src = self._read(rev, 'fusion_scripts/BuildArm/armgen.py')
            if src is None:
                self.skipTest('git history not available')
            for name in self.NAMES:
                m = re.search(r'^%s\s*=\s*(.+?)\s*(?:#.*)?$' % name, src, re.M)
                self.assertEqual(eval(m.group(1), {'tuple': tuple, 'range': range}), getattr(C, name), '%s %s' % (rev, name))
            m = re.search(r'^TOP_SOCKET_R, TOP_SOCKET_D\s*=\s*(.+?)\s*(?:#.*)?$', src, re.M)
            self.assertEqual(eval(m.group(1)), (C.TOP_SOCKET_R, C.TOP_SOCKET_D), rev)
            m = re.search(r'^ALIGN_MARK_R_IN, ALIGN_MARK_R_OUT\s*=\s*(.+?)\s*(?:#.*)?$', src, re.M)
            self.assertEqual(eval(m.group(1)), (C.ALIGN_MARK_R_IN, C.ALIGN_MARK_R_OUT), rev)
            m = re.search(r'^TOP_PEG_ANGLES\s*=\s*(.+?)\s*(?:#.*)?$', src, re.M)
            self.assertEqual(eval(m.group(1)), C.TOP_PEG_ANGLES, rev)

    def test_rangegate_heads(self):
        """The head: rangegate.HEAD_R / HEAD_H at gen-v2, gen-v3, HEAD; at every tag the same
        values are BuildArm.V3_BOLT_HEAD_R / _H; gen-v0 has no rangegate.py, gen-v1's has no HEAD_R."""
        for rev in ('gen-v0', 'gen-v1', 'gen-v2', 'gen-v3', 'HEAD'):
            src = self._read(rev, 'fusion_scripts/BuildArm/BuildArm.py')
            if src is None:
                self.skipTest('git history not available')
            self.assertEqual(float(re.search(r'^V3_BOLT_HEAD_R\s*=\s*([\d.]+)', src, re.M).group(1)), C.HEAD_R, rev)
            self.assertEqual(float(re.search(r'^V3_BOLT_HEAD_H\s*=\s*([\d.]+)', src, re.M).group(1)), C.HEAD_H, rev)
            self.assertEqual(float(re.search(r'^JOIN_OVERLAP\s*=\s*([\d.]+)', src, re.M).group(1)), C.JOIN_OVERLAP, rev)
            rg = self._read(rev, 'fusion_scripts/BuildArm/rangegate.py')
            if rev in ('gen-v2', 'gen-v3', 'HEAD'):
                self.assertEqual(float(re.search(r'^HEAD_R\s*=\s*([\d.]+)', rg, re.M).group(1)), C.HEAD_R, rev)
                self.assertEqual(float(re.search(r'^HEAD_H\s*=\s*([\d.]+)', rg, re.M).group(1)), C.HEAD_H, rev)
            elif rg is not None:
                self.assertIsNone(re.search(r'^HEAD_R\s*=', rg, re.M), rev)

    def test_builder_constants(self):
        for rev in ('gen-v0', 'gen-v1', 'gen-v2', 'gen-v3', 'HEAD'):
            src = self._read(rev, 'fusion_scripts/BuildArm/BuildArmGen.py')
            if src is None:
                self.skipTest('git history not available')
            self.assertIn('eps = %s' % C.CUT_EPS, src, rev)
            self.assertIn('r0, j1 = %s, BuildArm.JOIN_OVERLAP' % C.TOP_PROFILE_R0, src, rev)
            dep, past, hw = C.INDEX_NOTCH
            notch = 'rect_outline(r - %s, -%s, r + %s, %s)' % (dep, hw, past, hw)
            if rev in ('gen-v3', 'HEAD'):
                self.assertIn(notch, src, rev)
            else:
                self.assertNotIn(notch, src, rev)


MODULE = {'pad_t': 8.0, 'rotor_pad_t': 8.0,
          'fused_top': {'disk_r': 18.0, 'disk_z': [-5.001, 0.0], 'journal_r': 15.05, 'journal_z': [-8.0, -5.001]},
          'rotor_holes': {'radius': 11.0, 'angles_deg': [0.0, 90.0, 180.0, 270.0], 'hole_r': 1.6, 'cbore_r': 3.1,
                          'seat_z': 6.0, 'bolt_l': 18.0},
          'inserts': {'radius': 19.25, 'angles_deg': [0.0, 180.0, 270.0], 'hole_r': 1.6},
          'actuator_box': {'x': [-10.0, 10.0], 'y': [-9.5, 24.5], 'z': [-36.5, -10.5]}, 'opening_margin': 0.1,
          'stator_z': [-24.5, -4.0], 'stator_r': 27.0, 'plate_z': [-32.5, -24.5],
          'joint_stop': {'lo_deg': 160.5, 'hi_deg': 175.5, 'r_in': 21.05, 'r_out': 27.0, 'z': [-4.0, -0.4]},
          'module_profile': [[-35.0, -24.501, 26.101], [-24.501, -0.4, 27.001], [-0.4, 0.0, 18.0]]}


class SyntheticEndLink(unittest.TestCase):
    """A gen-v3 style end link with an ISO 9409-1-50-4-M6 pattern (no stored dump has one)."""

    def test_flange_holes_pin_and_index_on_the_solid(self):
        R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        rp, phi = 25.0, 30.0
        holes = [{'x': rp * math.cos(math.radians(phi + 45 + 90 * k)), 'y': rp * math.sin(math.radians(phi + 45 + 90 * k)),
                  'r': 4.05, 'kind': 'M6 heat-set insert bore'} for k in range(4)]
        pin = {'x': rp * math.cos(math.radians(phi)), 'y': rp * math.sin(math.radians(phi)), 'r': 3.0}
        ring = [(34.0 * math.cos(math.radians(a)), 34.0 * math.sin(math.radians(a))) for a in range(0, 360, 5)]
        E = {'name': 'end_A1', 'a': 'A1', 'status': 'planned', 'frame_a': {'R': R, 't': [0.0, 0.0, 0.0]},
             'pad': {'r': 34.0, 'z': [0.0, 8.0]}, 'stop_block': None,
             'mount': {'outline_xy': ring, 'z': [8.0, 20.0], 'holes': holes, 'pin': pin,
                       'pattern': {'text': 'ISO 9409-1-50-4-M6'}},
             'index': {'angle_deg': 0.0}}
        d = {'module': MODULE, 'modules': [{'label': 'A1', 'joint': 'j1', 'R': R, 't': [0.0, 0.0, 0.0]}],
             'planner': {'tag': 'synthetic'}}
        p = P.build_end_link(d, E)
        v = CK.validity(p.shape)
        self.assertTrue(v['valid'] and v['solids'] == 1 and v['closed'])
        m = CK.end_link_measures(d, p, E)
        self.assertEqual(m['flange_holes']['missing'], 0)
        self.assertEqual(m['flange_holes']['found'], 4)
        self.assertLess(m['flange_holes']['max_pos_err_mm'], 1e-6)
        self.assertAlmostEqual(m['flange_holes']['pcd_measured_mm'], 50.0, places=6)
        self.assertEqual(m['pin']['missing'], 0)
        self.assertEqual(m['rotor_holes']['missing'], 0)
        self.assertAlmostEqual(m['mount_face_z_mm'], 20.0, places=6)
        # the 1 x 1 index notch takes about 1.0 x 1.0 x 8.5 mm3 off the pad and block at +X
        no_index = dict(E, index=None)
        q = P.build_end_link(d, no_index)
        # (the notch runs z -0.5 .. 8.5 as BuildArmGen cuts it, so 0.5 of it is in the block)
        self.assertAlmostEqual(q.shape.volume - p.shape.volume, 8.5, delta=0.2)


if __name__ == '__main__':
    unittest.main()
