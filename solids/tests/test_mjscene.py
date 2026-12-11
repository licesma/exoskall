"""The MuJoCo scene (EXO-1097): it compiles, each exo body rides its robot link rigidly (the transform
between them does not change from pose to pose), and the exo clamps to its own windows. EXO-1098: the
exo's gripper and fingers sit exactly where the robot's do, shifted by the exo's base offset."""
import os
import unittest

import numpy as np

import probe  # noqa: F401  (puts solids/ on the path)

try:
    import mujoco
    from exosolid import mjscene as M
except ImportError:      # mujoco not in this venv
    mujoco = None


@unittest.skipUnless(mujoco is not None and os.path.isfile(M.EXO_URDF), 'no mujoco or no c114b62 stand-in URDF')
class Scene(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = M.build()
        cls.d = mujoco.MjData(cls.m)
        cls.ix = M.ids(cls.m)

    def frames(self, q):
        self.d.qpos[self.ix[0]] = q
        M.mirror(self.m, self.d, self.ix)
        out = []
        for rb, eb in zip(M.ROBOT_BODIES, M.EXO_BODIES):
            t = []
            for name, shift in ((rb, M.EXO_OFFSET), ('exo/' + eb, 0.0)):
                b = self.m.body(name).id
                T = np.eye(4)
                T[:3, :3], T[:3, 3] = self.d.xmat[b].reshape(3, 3), self.d.xpos[b] + shift
                t.append(T)
            out.append(np.linalg.inv(t[1]) @ t[0])
        return np.array(out)

    def test_counts(self):
        self.assertEqual((self.m.nbody, self.m.njnt, self.m.nu, self.m.neq), (20, 16, 7, 1))
        self.assertTrue(all(self.m.geom_contype == 0) or self.m.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_CONTACT)

    def test_exo_rides_robot(self):
        lo, hi = self.ix[3], self.ix[4]
        rng = np.random.default_rng(1097)
        ref = self.frames(np.zeros(6))
        for q in [M.demo_q(3.0), M.demo_q(7.7)] + [rng.uniform(lo, hi) for _ in range(2)]:
            self.assertLess(np.abs(self.frames(q) - ref).max(), 1e-9)

    def pose(self, name):
        b = self.m.body(name).id
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.d.xmat[b].reshape(3, 3), self.d.xpos[b]
        return T

    def test_gripper_follows(self):
        off = np.eye(4)
        off[:3, 3] = M.EXO_OFFSET
        rng = np.random.default_rng(1098)
        for q, f in [(np.zeros(6), 0.0), (M.demo_q(3.0), M.FINGER_OPEN), (M.demo_q(7.7), -0.02),
                     (rng.uniform(self.ix[3], self.ix[4]), -0.01)]:
            self.d.qpos[self.ix[0]], self.d.qpos[self.ix[5]] = q, f
            M.mirror(self.m, self.d, self.ix)
            np.testing.assert_array_equal(self.d.qpos[self.ix[6]], self.d.qpos[self.ix[5]])
            for ln in M.GRIPPER_LINKS:
                self.assertLess(np.abs(self.pose('exo/' + M.EXO_TOOL + ln) - off @ self.pose(ln)).max(), 1e-9)
            if not q.any():     # the attachment constant is the robot's gripper frame in exo_A6 at zero
                T = np.linalg.inv(self.pose('exo/exo_A6')) @ off @ self.pose('gripper')
                self.assertLess(np.abs(T - M.T_EXO_A6_FROM_GRIPPER).max(), 1e-9)

    def test_colors(self):
        """EXO-1099: the YAM and both grippers black but the white shells of link2 and link3; the exo's printed
        parts keep their green."""
        from exosolid import yam_colors as C
        for g in range(self.m.ngeom):
            name, body = self.m.geom(g).name, self.m.body(self.m.geom_bodyid[g]).name
            rgba = self.m.geom_rgba[g].tolist()
            if body in M.ROBOT_BODIES + M.GRIPPER_LINKS + ['base'] or body.startswith('exo/' + M.EXO_TOOL):
                np.testing.assert_allclose(rgba, C.WHITE if name.endswith('_white') else C.BLACK, atol=1e-6, err_msg=name or body)
            elif body.startswith('exo/') and not name.startswith('exo/placeholder'):
                np.testing.assert_allclose(rgba, [0.42, 0.52, 0.32, 1.0], atol=1e-6, err_msg=name)
        self.assertEqual(sorted(n for n in (self.m.geom(g).name for g in range(self.m.ngeom)) if n.endswith('_white')),
                         ['link2_white', 'link3_white'])

    def test_demo_exo_leads(self):
        """EXO-1101: in the demo the exo is the leader (it sits on the trajectory, kinematic), the robot's
        actuators target the exo's angles of FOLLOW_DELAY ago and the robot tracks them; the loop closes."""
        P, eps = M.DEMO_PERIOD, 1e-6
        np.testing.assert_allclose(M.demo_pose(0.0), M.demo_pose(P - 1e-9), atol=1e-9)
        np.testing.assert_allclose(M.demo_pose(eps) - M.demo_pose(-eps), 0.0, atol=1e-9)   # at rest at the seam
        lo, hi = self.ix[3], self.ix[4]
        for t in np.linspace(0.0, P, 200):
            self.assertTrue(np.all(M.demo_q(t) > lo + 0.1) and np.all(M.demo_q(t) < hi - 0.1), t)
        m = M.build(gap=M.DEMO_GAP)
        d, ix = mujoco.MjData(m), M.ids(m)
        M.demo_start(m, d, ix)
        err = 0.0
        while d.time < 6.0:          # home, the reach and the lowering over the desk
            M.demo_step(m, d, ix)
            np.testing.assert_allclose(d.qpos[ix[1]], M.demo_q(d.time), atol=1e-12)
            np.testing.assert_allclose(d.ctrl[:6], M.demo_q(d.time - m.opt.timestep - M.FOLLOW_DELAY), atol=1e-9)
            err = max(err, np.abs(d.qpos[ix[0]] - d.ctrl[:6]).max())
        self.assertLess(err, 0.05)
        self.assertGreater(np.abs(d.qpos[ix[0]] - d.qpos[ix[1]]).max(), 0.0)

    def test_clamp(self):
        q = np.array([-2.61, 0.5, 0.5, 0.0, 0.0, 0.0])      # robot joint1 past the exo's A1 stop (-148.75 deg)
        self.frames(q)
        self.assertAlmostEqual(self.d.qpos[self.ix[1][0]], self.ix[3][0])


if __name__ == '__main__':
    unittest.main()
