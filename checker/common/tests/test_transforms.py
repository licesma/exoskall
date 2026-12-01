"""checker.common.transforms: rotations, rigid transforms, angle wrapping."""
import math
import random
import unittest

from checker.common import transforms as tf


def close(a, b, tol=1e-12):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


class Transforms(unittest.TestCase):

    def test_rod_is_a_rotation_about_its_axis(self):
        rnd = random.Random(1)
        for _ in range(50):
            ax = tf.unit((rnd.uniform(-1, 1), rnd.uniform(-1, 1), rnd.uniform(-1, 1)))
            R = tf.rod(ax, rnd.uniform(-3, 3))
            self.assertTrue(close(tf.mv(R, ax), ax))
            self.assertTrue(all(close(r, c) for r, c in zip(tf.mm(R, tf.mt(R)), tf.I3)))
        self.assertTrue(close(tf.mv(tf.rod((0.0, 0.0, 1.0), math.pi / 2), (1.0, 0.0, 0.0)),
                              (0.0, 1.0, 0.0)))

    def test_rpy_is_the_urdf_convention(self):
        # R = Rz(y) Ry(p) Rx(r): roll first about x
        R = tf.rpy(math.pi / 2, 0.0, 0.0)
        self.assertTrue(close(tf.mv(R, (0.0, 1.0, 0.0)), (0.0, 0.0, 1.0)))
        R = tf.rpy(0.0, 0.0, math.pi / 2)
        self.assertTrue(close(tf.mv(R, (1.0, 0.0, 0.0)), (0.0, 1.0, 0.0)))

    def test_compose_applies_the_right_one_first(self):
        A = (tf.rod((0.0, 0.0, 1.0), math.pi / 2), (10.0, 0.0, 0.0))
        B = (tf.I3, (1.0, 0.0, 0.0))
        p = tf.xf(tf.compose(A, B), (0.0, 0.0, 0.0))
        self.assertTrue(close(p, (10.0, 1.0, 0.0)))

    def test_rot_about_line_keeps_the_line(self):
        T = tf.rot_about_line((0.0, 0.0, 1.0), (5.0, 5.0, 0.0), 1.0)
        self.assertTrue(close(tf.xf(T, (5.0, 5.0, 3.0)), (5.0, 5.0, 3.0)))

    def test_rot_log_inverts_rod_even_near_a_half_turn(self):
        rnd = random.Random(2)
        for ang in (0.3, 2.0, math.pi - 1e-7, 1e-10):
            ax = tf.unit((rnd.uniform(-1, 1), rnd.uniform(-1, 1), rnd.uniform(0.1, 1)))
            v = tf.rot_log(tf.rod(ax, ang))
            self.assertAlmostEqual(tf.norm(v), ang if ang > 1e-9 else 0.0, places=6)

    def test_wrap180_and_frame_along(self):
        self.assertEqual(tf.wrap180(190.0), -170.0)
        self.assertEqual(tf.wrap180(-180.0), -180.0)
        self.assertEqual(tf.wrap180(540.0), -180.0)
        R = tf.frame_along((0.0, 0.0, 2.0))
        self.assertTrue(close(tf.col(R, 2), (0.0, 0.0, 1.0)))
        R = tf.frame_along((1.0, 0.0, 0.0))            # hint along z: falls back to world y
        self.assertTrue(close(tf.col(R, 2), (1.0, 0.0, 0.0)))

    def test_unit_refuses_a_zero_vector(self):
        with self.assertRaises(ValueError):
            tf.unit((0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
