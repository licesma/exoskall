"""Rule 2a, axes: CHECKLIST.md R2-01 to R2-07, then the cases of the Codex and Fable checks
(EXO-648 item 8, EXO-696 W2, EXO-697 W4) and the edges of every tolerance, each a planted fault
on a stored dump asserted by reason code."""
import copy
import math
import unittest

from checker.common.arm import LoadedArm
from checker.rule2_matches_robot import check
from checker.rule2_matches_robot.axes import AXIS_POS_TOL_MM
from checker.rule2_matches_robot.tests.planted import (
    arm_of, checked, codes, codes_of, fixture_arm, module, set_module_rotation, stored_dump,
    texts, tilted)
from checker.common.transforms import col, frame_of

OFF_LINE = 'R2a axis off the URDF axis line'
TILTED = 'R2a axis not parallel to the URDF axis'
SIGN = 'R2a axis sign against the frame'
POSED = 'R2a posed axes leave the robot\'s'
NOT_ROTATION = 'R2a module frame is not a rotation'


def moved_square(dump, label, mm_):
    """Module `label` and every pad on its rotor moved `mm_` along the module's own x."""
    m = module(dump, label)
    R, t = frame_of(m)
    x = col(R, 0)
    for L in [L for L in dump['links'] + [dump.get('end_link') or {}] if L.get('frame_a')]:
        if max(abs(a - b) for a, b in zip(L['frame_a']['t'], t)) < 1e-6:
            L['frame_a']['t'] = [t[i] + mm_ * x[i] for i in range(3)]
    m['t'] = [t[i] + mm_ * x[i] for i in range(3)]
    return dump


class Checklist(unittest.TestCase):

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
        self.assertTrue(r.numbers['axes_pass'], codes_of(r, 'R2a'))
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
        self.assertEqual(codes_of(r, 'R2a'), [SIGN])
        self.assertIn('module A4 declares axis sign 1, its frame turns it -1', texts(r, SIGN)[0])

    def test_R2_06_slide_along_the_axis_is_free(self):
        r = check(fixture_arm('fable_A5'))
        self.assertTrue(r.numbers['axes_pass'], codes_of(r, 'R2a'))
        a2 = r.information['axes']['modules'][1]
        self.assertEqual(a2['module'], 'A2')
        self.assertAlmostEqual(abs(a2['slide_mm']), 30.0, places=3)

    def test_R2_07_piper_module_moved_1000_mm(self):
        r = check(fixture_arm('codex_piper_axis_1000mm'))
        self.assertIn(OFF_LINE, codes(r))
        self.assertIn(POSED, codes(r))
        self.assertTrue(any(t.startswith('module A1 ') for t in texts(r, OFF_LINE)))


class Frames(unittest.TestCase):
    """A module frame must be a rotation before its axis is read (Codex EXO-648 item 8, Fable
    EXO-696 W2): a stretched, sheared or reflected frame read zero error."""

    def test_sheared_last_frame_tilted_0_29_deg(self):
        # Codex: each row of YAM's last module R gains 0.005 x its first entry in its third
        d = stored_dump('yam', 'gen-v2')
        R = [list(r) for r in d['modules'][-1]['R']]
        for row in R:
            row[2] += 0.005 * row[0]
        r = checked(set_module_rotation(d, 'A6', R))
        self.assertEqual(codes_of(r, 'R2a'), [NOT_ROTATION])
        self.assertIn('module A6', texts(r, NOT_ROTATION)[0])

    def test_tilt_hidden_by_a_long_z_column(self):
        # Fable T1: Panda A7 tilted 5 deg (and 0.2 deg) with its z column 1 / cos long
        for deg in (5.0, 0.2):
            d = tilted(stored_dump('franka_panda', 'gen-v2'), 'A7', deg,
                       1.0 / math.cos(math.radians(deg)))
            self.assertIn(NOT_ROTATION, codes(checked(d)), deg)
            control = checked(tilted(stored_dump('franka_panda', 'gen-v2'), 'A7', deg))
            self.assertIn(TILTED, codes(control), deg)
            self.assertNotIn(NOT_ROTATION, codes(control), deg)

    def test_reflected_frame(self):
        # Fable F1: column 0 of A4's frame reversed (det -1), the pad on its rotor with it
        d = stored_dump('franka_panda', 'gen-v2')
        R = [list(r) for r in d['modules'][3]['R']]
        for row in R:
            row[0] = -row[0]
        r = checked(set_module_rotation(d, 'A4', R))
        self.assertIn(NOT_ROTATION, codes(r))
        self.assertIn('determinant', texts(r, NOT_ROTATION)[0])


class Labels(unittest.TestCase):
    """Module i stands for corpus joint i; nothing in a label may raise (Fable W4)."""

    def test_unknown_joint_name_fails_and_does_not_raise(self):
        d = stored_dump('yam', 'gen-v2')
        d['modules'][0]['joint'] = 'nonexistent'
        r = checked(d)
        self.assertEqual(codes_of(r, 'R2a'), ['R2a module names another joint'])
        self.assertTrue(r.numbers['encoder_zero_pass'])

    def test_fractional_sign(self):
        d = stored_dump('yam', 'gen-v2')
        d['modules'][0]['axis_sign'] = 1.5
        self.assertEqual(codes_of(checked(d), 'R2a'), [SIGN])

    def test_joint_without_a_module_and_module_without_a_joint(self):
        d = stored_dump('yam', 'gen-v2')
        d['modules'].pop()
        r = checked(d)
        self.assertEqual(codes_of(r, 'R2a'), ['R2a joint without a module'])
        self.assertEqual((r.numbers['joints'], r.numbers['joints_with_zero_reference']), (6, 5))
        d = stored_dump('yam', 'gen-v2')
        extra = copy.deepcopy(d['modules'][-1])
        extra['label'] = 'A7'
        d['modules'].append(extra)
        self.assertIn('R2a module without a corpus joint', codes(checked(d)))

    def test_a_joint_that_slides(self):
        arm = arm_of(stored_dump('yam', 'gen-v2'))
        arm.urdf.joints['joint3']['type'] = 'prismatic'
        self.assertIn('R2a URDF joint does not turn', codes(check(arm)))


class Edges(unittest.TestCase):
    """Each tolerance at its edge, and a fault only the posed check sees."""

    def test_offset_either_side_of_the_tolerance(self):
        for mm_, ok in ((0.0009, True), (0.0012, False)):          # AXIS_POS_TOL_MM 1e-3
            r = checked(moved_square(stored_dump('yam', 'gen-v2'), 'A3', mm_))
            self.assertEqual(OFF_LINE not in codes(r), ok, mm_)

    def test_tilt_either_side_of_the_tolerance(self):
        for rad, ok in ((0.5e-6, True), (2e-6, False)):            # AXIS_ANG_TOL_RAD 1e-6
            r = checked(tilted(stored_dump('yam', 'gen-v2'), 'A3', math.degrees(rad)))
            self.assertEqual(TILTED not in codes(r), ok, rad)
            self.assertNotIn(NOT_ROTATION, codes(r))

    def test_chain_order_only_the_posed_check_sees(self):
        # joints 4 and 5 swapped in the corpus order and the plan: each module still lies on
        # its joint's axis at home, but the device turns them in the wrong order
        d = stored_dump('yam', 'gen-v2')
        d['modules'][3], d['modules'][4] = d['modules'][4], d['modules'][3]
        base = arm_of(stored_dump('yam', 'gen-v2'))
        names = list(base.entry['arm_joints'])
        names[3], names[4] = names[4], names[3]
        d['arm_joints'] = names
        r = check(LoadedArm(d, base.urdf, dict(base.entry, arm_joints=names),
                            urdf_path=base.urdf_path))
        self.assertEqual(codes_of(r, 'R2a'), [POSED])
        self.assertGreater(r.numbers['fk_worst_off_line_mm'], 1.0)

    def test_every_pose_is_sampled(self):
        r = check(arm_of(stored_dump('yam', 'gen-v2')))
        self.assertEqual(r.numbers['fk_poses'], 25)
        worst = r.information['axes']['fk_worst']['off_line']
        self.assertTrue(any(abs(v) > 1.0 for v in worst['pose_deg']), worst)
        self.assertLess(r.numbers['fk_worst_off_line_mm'], 1e-9)

    def test_a_posed_offset_either_side_of_its_tolerance(self):
        # the last module moved square to its axis (posed, its offset reads 1 to 1): at home 2a
        # fails its line; posed the offset is read against 10 x 1e-3 mm (FK_TOL_FACTOR)
        for mm_, posed in ((0.009, False), (0.012, True)):
            r = checked(moved_square(stored_dump('yam', 'gen-v2'), 'A6', mm_))
            self.assertIn(OFF_LINE, codes(r))
            self.assertEqual(POSED in codes(r), posed, mm_)


if __name__ == '__main__':
    unittest.main()
