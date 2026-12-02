"""checker.common.urdf and kinematics: the robot parsed, the robot and the device posed."""
import math
import os
import tempfile
import unittest

from checker.common import kinematics as K
from checker.common.arm import REPO
from checker.common.testing import stored_arm
from checker.common.transforms import dot, mul, mv, norm, sub, xf
from checker.common.urdf import Urdf

TWO_LINK = """<robot name="t">
 <link name="base"/><link name="a"/><link name="b"/><link name="tip"/>
 <joint name="j1" type="revolute"><parent link="base"/><child link="a"/>
  <origin xyz="0 0 0.1"/><axis xyz="0 0 2"/><limit lower="-1" upper="1"/></joint>
 <joint name="j2" type="continuous"><parent link="a"/><child link="b"/>
  <origin xyz="0.2 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/></joint>
 <joint name="f" type="fixed"><parent link="b"/><child link="tip"/>
  <origin xyz="0.05 0 0"/></joint>
</robot>"""


class UrdfAndKinematics(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        p = os.path.join(tempfile.mkdtemp(prefix='checker_urdf_'), 't.urdf')
        with open(p, 'w') as fh:
            fh.write(TWO_LINK)
        cls.u = Urdf(p)

    def test_parse_in_millimetres(self):
        j1, j2, f = (self.u.joints[k] for k in ('j1', 'j2', 'f'))
        self.assertEqual(j1['xyz'], (0.0, 0.0, 100.0))
        self.assertEqual(j1['axis'], (0.0, 0.0, 1.0))           # normalised
        self.assertEqual((j1['lower'], j1['upper']), (-1.0, 1.0))
        self.assertEqual((j2['lower'], j2['upper']), (None, None))   # continuous: no limits
        self.assertEqual(f['type'], 'fixed')
        self.assertEqual(self.u.chain('tip'), ['j1', 'j2', 'f'])

    def test_link_frame(self):
        T = self.u.link_frame('tip', {'j1': math.pi / 2})
        self.assertLess(norm(sub(T[1], (0.0, 250.0, 100.0))), 1e-9)
        Tj, ax = self.u.joint_frame('j2', {'j1': math.pi / 2})
        self.assertLess(norm(sub(ax, (-1.0, 0.0, 0.0))), 1e-12)
        self.assertLess(norm(sub(Tj[1], (0.0, 200.0, 100.0))), 1e-9)
        # the fixed joint's frame is where its child sits; a link the URDF does not have is
        # no frame (EXO-885: the own walk returned the identity for it)
        Tf, _a = self.u.joint_frame('f', {'j1': math.pi / 2})
        self.assertLess(norm(sub(Tf[1], T[1])), 1e-9)
        with self.assertRaises(KeyError):
            self.u.link_frame('no_such_link', {})

    def test_pinocchio_reads_what_urdfdom_refuses(self):
        # EXO-885: TWO_LINK's <limit> has no effort (urdfdom refuses the file as it is); a
        # revolute joint without any <limit> still poses
        p = os.path.join(tempfile.mkdtemp(prefix='checker_urdf_'), 'n.urdf')
        with open(p, 'w') as fh:
            fh.write(TWO_LINK.replace('<limit lower="-1" upper="1"/>', ''))
        u = Urdf(p)
        self.assertEqual(u.limit_notes['j1']['problem'],
                         'a revolute joint without <limit> (the URDF requires one)')
        T = u.link_frame('tip', {'j1': math.pi / 2, 'j2': 0.0})
        self.assertLess(norm(sub(T[1], (0.0, 250.0, 100.0))), 1e-9)
        self.assertIn('effort', K.kinematic_urdf(p))

    def test_body_transforms(self):
        Ts = K.body_transforms([(0.0, 0.0, 1.0)], [(10.0, 0.0, 0.0)], [math.pi])
        self.assertEqual(len(Ts), 2)
        self.assertLess(norm(sub(Ts[1][1], (20.0, 0.0, 0.0))), 1e-9)

    def test_device_model_is_the_product_of_exponentials(self):
        # EXO-885: the pinocchio device model against scorer-3's product of exponentials (kept
        # here as the reference) on the gen-v0 YAM plan; its flange Jacobian against the
        # columns the own damped least squares built (w x (p - o), w)
        from checker.common.transforms import compose, cross, rot_about_line
        import random
        arm = stored_arm('yam')
        m = arm.model
        u_frame = arm.urdf.link_frame(arm.entry['tip_link'], {})
        dm = K.DeviceModel(m.axis, m.points, u_frame)
        rnd = random.Random(885)
        for _ in range(20):
            q = [rnd.uniform(-math.pi, math.pi) for _ in range(m.n)]
            T, ref = ((((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 0.0)),
                      [])
            ref.append(T)
            for i in range(m.n):
                T = compose(T, rot_about_line(m.axis[i], m.points[i], q[i]))
                ref.append(T)
            got, flange = dm.pose(q)
            for (Ra, ta), (Rb, tb) in zip(got, ref):
                self.assertLess(norm(sub(ta, tb)), 1e-9)
                self.assertLess(max(abs(x - y) for ra, rb in zip(Ra, Rb)
                                    for x, y in zip(ra, rb)), 1e-12)
            want_flange = compose(ref[-1], u_frame)
            self.assertLess(norm(sub(flange[1], want_flange[1])), 1e-9)
            J = dm.jacobian(q)
            for i in range(m.n):
                w = mv(ref[i][0], m.axis[i])
                o = xf(ref[i], m.points[i])
                lin = cross(w, sub(flange[1], o))
                for r in range(3):
                    self.assertAlmostEqual(J[r][i] * 1000.0, lin[r], places=6)
                    self.assertAlmostEqual(J[r + 3][i], w[r], places=12)

    def test_device_axes_follow_the_robot_axes(self):
        # the gen-v0 YAM plan: every module axis stays on its URDF axis at a random pose
        arm = stored_arm('yam')
        m, u, names = arm.model, arm.urdf, arm.entry['arm_joints']
        q = [0.3, 0.9, 0.4, -0.7, 0.2, 1.1]
        Ts = m.body_T(q)
        qd = dict(zip(names, q))
        for i, jn in enumerate(names):
            F, ua = u.joint_frame(jn, qd)
            pe = xf(Ts[i], m.frames[i][1])                  # a point of the device axis
            ae = mv(Ts[i][0], m.axis[i])                     # its direction
            d = sub(pe, F[1])
            self.assertLess(norm(sub(d, mul(ua, dot(d, ua)))), 1e-6)
            self.assertGreater(dot(ae, ua), 1.0 - 1e-12)
        self.assertTrue(os.path.isfile(os.path.join(REPO, arm.entry['urdf'])))


if __name__ == '__main__':
    unittest.main()
