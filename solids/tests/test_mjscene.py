"""The MuJoCo scene (EXO-1097): it compiles, each exo body rides its robot link rigidly (the transform
between them does not change from pose to pose), and the exo clamps to its own windows."""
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
        self.assertEqual((self.m.nbody, self.m.njnt, self.m.nu), (15, 12, 6))
        self.assertTrue(all(self.m.geom_contype == 0) or self.m.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_CONTACT)

    def test_exo_rides_robot(self):
        lo, hi = self.ix[3], self.ix[4]
        rng = np.random.default_rng(1097)
        ref = self.frames(np.zeros(6))
        for q in [M.demo_q(3.0), M.demo_q(7.7)] + [rng.uniform(lo, hi) for _ in range(2)]:
            self.assertLess(np.abs(self.frames(q) - ref).max(), 1e-9)

    def test_clamp(self):
        q = np.array([-2.61, 0.5, 0.5, 0.0, 0.0, 0.0])      # robot joint1 past the exo's A1 stop (-148.75 deg)
        self.frames(q)
        self.assertAlmostEqual(self.d.qpos[self.ix[1][0]], self.ix[3][0])


if __name__ == '__main__':
    unittest.main()
