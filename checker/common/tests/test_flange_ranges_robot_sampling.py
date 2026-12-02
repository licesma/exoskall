"""checker.common.flange, joint_ranges, robot_collision and sampling."""
import random
import unittest

from checker.common import flange, joint_ranges, robot_collision, sampling
from checker.common.testing import stored_arm


class Flange(unittest.TestCase):

    def test_flange_pinned(self):
        # tools/test_score_arm.py CodexAudit.test_flange_pinned, unchanged
        for key, want in (('franka_panda', 'panda_link8'), ('ur5e', 'flange'),
                          ('flexiv_rizon4', 'flange'), ('yam', 'gripper'),
                          ('so101', 'gripper_link')):
            arm = stored_arm(key)
            self.assertEqual(flange.flange_link(arm.urdf, arm.entry), want)

    def test_flange_rule_without_the_corpus_field(self):
        arm = stored_arm('franka_panda')
        e = dict(arm.entry)
        e.pop('flange_link')
        self.assertEqual(flange.flange_link(arm.urdf, e), 'panda_link8')
        self.assertEqual(flange.flange_source(arm.urdf, e), 'pinned rule (no corpus flange_link)')

    def test_tool_direction_points_out(self):
        arm = stored_arm('franka_panda')
        td, s = flange.tool_direction(arm.urdf, arm.entry, arm.model)
        self.assertGreater(s, 1.0)
        self.assertAlmostEqual(sum(v * v for v in td), 1.0)


class JointRanges(unittest.TestCase):

    def test_turns(self):
        u = stored_arm('ur5e').urdf
        self.assertTrue(joint_ranges.turns(u.joints['wrist_3_joint']))       # +-360
        u = stored_arm('yam').urdf
        self.assertFalse(joint_ranges.turns(u.joints['joint2']))
        cont = {'type': 'continuous', 'lower': None, 'upper': None}
        self.assertTrue(joint_ranges.turns(cont))
        self.assertFalse(hasattr(joint_ranges, 'urdf_class'))   # no class against 330 deg

    def test_sweep_interval(self):
        u = stored_arm('yam').urdf
        a, b, ref, turn = joint_ranges.sweep_interval(u.joints['joint2'])
        self.assertAlmostEqual(a, 0.5, places=3)                 # URDF lower 0 plus the margin
        self.assertEqual(ref, a)                                 # zero is outside: nearest
        self.assertFalse(turn)
        cont = {'type': 'continuous', 'lower': None, 'upper': None}
        self.assertEqual(joint_ranges.sweep_interval(cont), (-180.0, 180.0, 0.0, True))


class RobotCollision(unittest.TestCase):

    def test_urdf_primitives_or_why_not(self):
        arm = stored_arm('sawyer')
        rm = robot_collision.RobotModel(arm.urdf, arm.entry)
        self.assertTrue(rm.usable)
        self.assertFalse(rm.collides([0.0] * 7))
        arm = stored_arm('yam')
        rm, why = robot_collision.robot_model(arm.urdf, arm.entry)
        self.assertIsNone(rm)
        self.assertEqual(why, 'not computed, needs robot meshes')
        self.assertEqual(len(robot_collision.ico_dirs()), 162)


class Sampling(unittest.TestCase):

    def test_grid_wilson_and_streams(self):
        self.assertEqual(sampling.grid(0.0, 5.0, 2.0), [0.0, 2.0, 4.0, 5.0])
        lo, hi = sampling.wilson(95, 100)
        self.assertLess(lo, 0.95)
        self.assertGreater(hi, 0.95)
        self.assertEqual(sampling.wilson(0, 0), (0.0, 1.0))
        a = sampling.uniform_vector(sampling.rng(5), [(0, 1), (2, 3)])
        r = random.Random(5)
        self.assertEqual(a, [r.uniform(0, 1), r.uniform(2, 3)])
        self.assertEqual(sampling.SCORER3_SEEDS['coverage_targets'], 5354)

    def test_scipy_wilson_is_scorer3s(self):
        # EXO-885: scipy's Wilson interval in place of scorer-3's own formula (kept here as the
        # reference): the same endpoints within 1e-15 for every k at the batch sizes rule 4 uses
        import math

        def scorer3(k, n, z=1.96):
            p = k / float(n)
            den = 1.0 + z * z / n
            c = (p + z * z / (2.0 * n)) / den
            h = z * math.sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / den
            return max(0.0, c - h), min(1.0, c + h)
        for n in (1, 24, 100, 500, 4000):
            for k in range(0, n + 1, max(1, n // 50)):
                got, want = sampling.wilson(k, n), scorer3(k, n)
                self.assertLess(max(abs(a - b) for a, b in zip(got, want)), 1e-15, (k, n))
        # numpy's grid: a + k step, b appended, nothing within 1e-9 below b
        self.assertEqual(sampling.grid(-120.5, 119.5, 5.0)[-2:], [114.5, 119.5])
        self.assertEqual(sampling.grid(1.0, 1.0, 5.0), [1.0])


if __name__ == '__main__':
    unittest.main()
