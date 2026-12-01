"""Rule 2a, axes: CHECKLIST.md R2-01 to R2-07, each a planted fault on a stored dump (or its
control) asserted by reason code."""
import math
import unittest

from checker.rule2_matches_robot import check
from checker.rule2_matches_robot.check import AXIS_POS_TOL_MM
from checker.rule2_matches_robot.tests.planted import codes, fixture_arm, texts

OFF_LINE = 'R2a axis off the URDF axis line'
TILTED = 'R2a axis not parallel to the URDF axis'
SIGN = 'R2a axis sign against the frame'
POSED = 'R2a posed axes leave the robot\'s'


def axes_codes(result):
    return [c for c in codes(result) if c.startswith('R2a')]


class Axes(unittest.TestCase):

    def test_R2_01_module_moved_1_mm_square_to_its_axis(self):
        for name in ('fable_A1', 'codex_axis_shift_1mm'):
            r = check(fixture_arm(name))
            self.assertFalse(r.numbers['axes_pass'], name)
            self.assertIn(OFF_LINE, codes(r), name)
            self.assertNotIn(TILTED, codes(r), name)
            self.assertTrue(any(t.startswith('module A3 ') for t in texts(r, OFF_LINE)), name)
            self.assertAlmostEqual(r.numbers['axes_worst_off_line_mm'], 1.0, places=3)

    def test_R2_02_moved_0_0009_mm_is_under_the_tolerance(self):
        r = check(fixture_arm('fable_A1b'))
        self.assertTrue(r.numbers['axes_pass'], axes_codes(r))
        self.assertLess(r.numbers['axes_worst_off_line_mm'], AXIS_POS_TOL_MM)
        self.assertGreater(r.numbers['axes_worst_off_line_mm'], 0.8 * AXIS_POS_TOL_MM)

    def test_R2_03_module_tilted_half_a_degree(self):
        for name, label in (('fable_A2', 'A5'), ('codex_axis_tilt_half_degree', 'A3')):
            r = check(fixture_arm(name))
            self.assertIn(TILTED, codes(r), name)
            self.assertTrue(any(t.startswith('module %s ' % label) for t in texts(r, TILTED)))
            self.assertAlmostEqual(math.degrees(r.numbers['axes_worst_angle_rad']), 0.5,
                                   places=3)

    def test_R2_04_module_and_its_plate_moved_together(self):
        r = check(fixture_arm('fable_A3'))
        self.assertIn(OFF_LINE, codes(r))
        self.assertIn(POSED, codes(r))          # posed, the moved axis stays off the robot's

    def test_R2_05_declared_axis_sign_flipped(self):
        r = check(fixture_arm('fable_A4'))
        self.assertEqual(axes_codes(r), [SIGN])
        self.assertIn('module A4 declares axis sign +1, its frame turns it -1', texts(r, SIGN)[0])

    def test_R2_06_slide_along_the_axis_is_free(self):
        r = check(fixture_arm('fable_A5'))
        self.assertTrue(r.numbers['axes_pass'], axes_codes(r))
        a2 = r.information['axes']['modules'][1]
        self.assertEqual(a2['module'], 'A2')
        self.assertAlmostEqual(abs(a2['slide_mm']), 30.0, places=3)

    def test_R2_07_piper_module_moved_1000_mm(self):
        r = check(fixture_arm('codex_piper_axis_1000mm'))
        self.assertIn(OFF_LINE, codes(r))
        self.assertIn(POSED, codes(r))
        self.assertTrue(any(t.startswith('module A1 ') for t in texts(r, OFF_LINE)))


if __name__ == '__main__':
    unittest.main()
