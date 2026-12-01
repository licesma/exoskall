"""Rule 2c, gripper mount: CHECKLIST.md R2-15 to R2-27, each a planted fault on a stored dump
(or a valid plan that must pass) asserted by reason code."""
import ast
import json
import math
import os
import unittest

from checker.common.arm import DEFAULT_CORPUS
from checker.common.flange import tool_direction
from checker.common.transforms import col, compose, dot, frame_of, norm, sub
from checker.rule2_matches_robot import check, iso9409
from checker.rule2_matches_robot.check import gripper_mount
from checker.rule2_matches_robot.tests.planted import (
    RULE_DIR, checked, codes, fixture_arm, frame_record, module, panda_with_end_link,
    slide_last_module, stored_arm, stored_dump, texts)

NO_END_LINK = 'R2c no end link'
TOOL_ALONG_PANDA = (0.0, 0.0, -1.0)      # Panda at home: the tool points down, world -z


def mount_codes(result):
    return [c for c in codes(result) if c.startswith('R2c')]


def mount_info(result):
    return result.information['gripper_mount']


def drilled_panda(pcd=50.0, holes=4, pin_deg=0.0, pin=True):
    """gen-v2 Panda with its corpus flange pattern (ISO 9409-1-A50: 4 x M6 on a 50 mm pitch
    circle, a 6 mm dowel pin) drilled in the mount as gen-v3 exports it. At home panda_link8's
    x is world x and module A7's x is world x, so the pin's ISO place is A7 (25, 0) and the
    holes are at 45, 135, 225, 315 deg; `pin_deg` turns the pin, `pcd` and `holes` change the
    holes."""
    d = stored_dump('franka_panda', 'gen-v2')
    r = pcd / 2.0
    d['end_link']['mount']['holes'] = [
        {'x': r * math.cos(math.radians(45.0 + 90.0 * k)),
         'y': r * math.sin(math.radians(45.0 + 90.0 * k)), 'r': 4.05} for k in range(holes)]
    d['end_link']['mount']['pin'] = None if not pin else {
        'x': 25.0 * math.cos(math.radians(pin_deg)), 'y': 25.0 * math.sin(math.radians(pin_deg)),
        'r': 3.0}
    return d


class DeclaredFrames(unittest.TestCase):
    """A declared frame is not a mount (R2-15 to R2-18)."""

    def test_R2_15_tip_frame_written_as_end_mount(self):
        r = check(fixture_arm('fable_G3'))
        self.assertEqual(mount_codes(r), [NO_END_LINK])
        self.assertIn('declared end_mount frame is not a body', texts(r, NO_END_LINK)[0])
        self.assertLess(mount_info(r)['planner_claim']['off_robot_flange_mm'], 1e-9)
        # gen-v2: the claim kept, the mount block taken away
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['pieces_xy'] = []
        self.assertEqual(mount_codes(checked(d)), ['R2c no mount block'])

    def test_R2_16_ghost_link_and_a_declared_frame(self):
        r = check(fixture_arm('codex_ghost_link_and_frame_mount'))
        self.assertEqual(mount_codes(r), [NO_END_LINK])
        self.assertTrue(any(t.startswith('A6 ') for t in texts(r, 'R2b no zero reference')))

    def test_R2_17_counterfeit_piper(self):
        # its extra link (a copy on A5's rotor, plate under A6) leaves A6's rotor bare
        r = check(fixture_arm('codex_counterfeit_piper'))
        self.assertEqual(r.verdict, 'fail')
        self.assertEqual(mount_codes(r), [NO_END_LINK])
        self.assertTrue(any(t.startswith('A6 ') for t in texts(r, 'R2b no zero reference')))

    def test_R2_18_a_body_record_under_end_mount_is_a_claim(self):
        # scorer-3 judged an `end_mount` record carrying a pad and a ribbon as a body; no
        # generator version writes one, and end_mount is a claim field (common.dump): the
        # checker judges the plan's end link only. The same test both ways on a real end link:
        # R2-20 (face on the flange) and R2-21 (1 mm off).
        d = stored_dump('yam')
        arm = stored_arm('yam')
        F, T = arm.model.frames[-1], arm.urdf.link_frame('gripper', {})
        d['end_mount'] = {'joint': 'A6', 'frame_a': frame_record(F),
                          'pad': {'r': 26.0, 'z': [0.0, 8.0]},
                          'section': {'width': 20.0, 'thickness': 8.0},
                          'centre_line': [{'type': 'line', 'p0': list(F[1]), 'p1': list(T[1]),
                                           'n0': list(col(F[0], 0)), 'n1': list(col(F[0], 0))}],
                          'flange': frame_record(T), 't': list(T[1])}
        self.assertEqual(mount_codes(checked(d)), [NO_END_LINK])


class Flange(unittest.TestCase):
    """The robot's flange: one definition, from the corpus (R2-19, R2-24)."""

    def test_R2_19_flange_pinned_per_arm_from_the_corpus(self):
        for key, want in (('franka_panda', 'panda_link8'), ('ur5e', 'flange'),
                          ('flexiv_rizon4', 'flange'), ('yam', 'gripper'),
                          ('so101', 'gripper_link')):
            self.assertEqual(mount_info(check(stored_arm(key)))['flange_link'], want, key)
        # the corpus flange_from_tip (tip link frame times that transform) is the same frame
        with open(DEFAULT_CORPUS) as fh:
            corpus = json.load(fh)
        for e in corpus['arms']:
            if e['key'] == 'denso_hsr065':
                continue                                   # no stored plan, no dump to load
            arm = stored_arm(e['key'])
            ft = e['flange_from_tip']
            want = compose(arm.urdf.link_frame(e['tip_link'], {}),
                           (tuple(tuple(r) for r in ft['rotation']),
                            tuple(ft['translation_mm'])))
            got = arm.urdf.link_frame(e['flange_link'] or e['tip_link'], {})
            self.assertLess(norm(sub(got[1], want[1])), 1e-6, e['key'])
            for k in range(3):
                self.assertGreater(dot(col(got[0], k), col(want[0], k)), 1.0 - 1e-9, e['key'])

    def test_R2_19_mount_on_the_tip_link_is_107_mm_off(self):
        # a plan made as if the flange were Panda's tip link7: the end link's face holds link7,
        # 107 mm short of the flange link8 (Codex EXO-579)
        d = slide_last_module(stored_dump('franka_panda', 'gen-v2'), TOOL_ALONG_PANDA, -107.0)
        r = checked(d)
        self.assertNotIn('R2a axis off the URDF axis line', codes(r))   # a legal slide
        self.assertIn('the robot flange (panda_link8) lies 107.000 mm above the mount face',
                      texts(r, 'R2c flange off the mount face'))

    def test_R2_24_the_planners_flange_claims_are_not_read(self):
        base = check(stored_arm('yam', 'gen-v2'))
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount_link'] = d['end_link']['tip_link'] = 'typo-does-not-exist'
        d['end_mount']['link'] = 'typo-does-not-exist'
        d['end_mount']['t'][2] += 50.0
        r = checked(d)
        self.assertEqual((r.verdict, r.numbers), (base.verdict, base.numbers))
        self.assertAlmostEqual(mount_info(r)['planner_claim']['off_robot_flange_mm'], 50.0,
                               places=6)


class EndLink(unittest.TestCase):
    """The end link's mount face against the robot's flange (R2-20 to R2-23, R2-25)."""

    def test_R2_20_mount_face_on_the_flange(self):
        r = checked(panda_with_end_link())
        self.assertEqual(r.verdict, 'pass', codes(r))
        self.assertEqual(mount_info(r)['flange_link'], 'panda_link8')
        a7 = r.information['encoder_zero']['joints'][-1]
        self.assertAlmostEqual(a7['engagement_mm']['radial'], 4.95, places=6)
        self.assertAlmostEqual(a7['engagement_mm']['axial'], 3.2, places=6)

    def test_R2_21_mount_face_1_mm_off_the_flange(self):
        r = checked(panda_with_end_link(face=106.0))
        self.assertEqual(mount_codes(r), ['R2c flange off the mount face'])
        self.assertIn('the robot flange (panda_link8) lies 1.000 mm above the mount face',
                      texts(r, 'R2c flange off the mount face'))

    def test_R2_22_end_link_refused(self):
        r = checked(panda_with_end_link(status='refused'))
        self.assertEqual(mount_codes(r), ['R2c end link refused'])
        self.assertTrue(any(t.startswith('A7 ') for t in texts(r, 'R2b no zero reference')))

    def test_R2_23_mount_face_turned_back_into_the_arm(self):
        # Codex EXO-596: the opposite legal axis sign turns A7 over; slid 123 mm out along the
        # tool its face still holds the flange origin, facing the arm
        d = slide_last_module(panda_with_end_link(), TOOL_ALONG_PANDA, 123.0, turn_over=True)
        d['end_link']['mount']['z'] = [8.0, 16.0]
        r = checked(d)
        self.assertTrue(r.numbers['axes_pass'], codes(r))
        self.assertAlmostEqual(r.numbers['mount_face_off_mm'], 0.0, places=9)
        self.assertEqual(sorted(mount_codes(r)), ['R2c mount face not along the tool',
                                                  'R2c tool side not free'])
        self.assertIn('points back into the arm', texts(r, 'R2c mount face not along the tool')[0])

    def test_end_link_on_another_rotor_or_flange_beside_the_face(self):
        d = panda_with_end_link()
        d['end_link']['frame_a'] = frame_record(frame_of(module(d, 'A6')))
        self.assertEqual(mount_codes(checked(d)), ['R2c end link not on the last rotor'])
        d = panda_with_end_link()
        block = [[20.0, -5.0], [30.0, -5.0], [30.0, 5.0], [20.0, 5.0]]
        d['end_link']['mount'].update(outline_xy=block, pieces_xy=[block])
        self.assertEqual(mount_codes(checked(d)), ['R2c flange outside the mount face'])

    def test_R2_25_gen_v2_end_links_as_planned(self):
        for key in ('yam', 'franka_panda'):
            r = check(stored_arm(key, 'gen-v2'))
            self.assertEqual(r.verdict, 'pass', (key, codes(r)))
            self.assertLess(abs(r.numbers['mount_face_off_mm']), 1e-9)
            self.assertLess(r.numbers['fk_worst_off_line_mm'], 1e-9)
        self.assertAlmostEqual(mount_info(r)['face_z_mm'], 16.0, places=9)
        # SO-101: the mount holds its flange; its wrist_flex link is refused, so A4 has no zero
        r = check(stored_arm('so101', 'gen-v2'))
        self.assertTrue(r.numbers['gripper_mount_pass'])
        self.assertEqual(codes(r), ['R2b no zero reference'])


class FlangePattern(unittest.TestCase):
    """The robot's ISO 9409-1 bolt pattern where the plan drills one (R2-26)."""

    def test_R2_26_holes_and_pin_at_the_iso_places_pass(self):
        r = checked(drilled_panda())
        self.assertEqual(r.verdict, 'pass', codes(r))
        self.assertLess(r.numbers['flange_hole_worst_off_mm'], 1e-9)
        self.assertLess(r.numbers['dowel_pin_off_mm'], 1e-9)

    def test_R2_26_pin_off_its_place_fails(self):
        for deg, off in ((22.5, 9.755), (180.0, 50.0)):     # gen-v3 moves it 22.5 deg at most
            r = checked(drilled_panda(pin_deg=deg))
            self.assertEqual(mount_codes(r), ['R2c dowel pin not at the pattern'], deg)
            self.assertAlmostEqual(r.numbers['dowel_pin_off_mm'], off, places=3)
        r = checked(drilled_panda(pin=False))
        self.assertEqual(mount_codes(r), ['R2c dowel pin not at the pattern'])

    def test_R2_26_holes_off_the_pattern_fail(self):
        for kw in ({'pcd': 40.0}, {'holes': 3}):
            r = checked(drilled_panda(**kw))
            self.assertEqual(mount_codes(r), ['R2c flange holes not at the pattern'], kw)

    def test_R2_26_a_size_the_checker_does_not_know_is_not_judged(self):
        arm = stored_arm('franka_panda', 'gen-v2')
        entry = dict(arm.entry, flange_pattern='ISO 9409-1-A31.5')
        r = check(type(arm)(drilled_panda(), arm.urdf, entry))
        self.assertEqual((r.verdict, r.codes), ('not checked', ['R2c flange pattern unknown']))

    def test_R2_26_a_blank_face_is_stated_not_judged(self):
        r = check(stored_arm('franka_panda', 'gen-v2'))
        self.assertEqual(r.verdict, 'pass')
        self.assertTrue(any('9409-1-A50' in x and 'not drilled' in x for x in r.not_checked))

    def test_R2_26_holes_where_the_corpus_names_no_pattern_are_information(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['holes'] = [{'x': 10.0, 'y': 0.0, 'r': 2.0}]
        r = checked(d)
        self.assertEqual(r.verdict, 'pass')
        self.assertIn('names no flange pattern', mount_info(r)['flange_holes'])

    def test_R2_26_the_reference_axis_is_urs_tool0(self):
        # the pattern is clocked on the flange's ISO x axis; on the UR arms (corpus pattern
        # 50-4-M6, ROS-Industrial `flange` with the tool along its x) it is their tool0's x
        for key in ('ur5e', 'ur3e', 'ur10e'):
            arm = stored_arm(key)
            R, _o = arm.urdf.link_frame('flange', {})
            tool, _s = tool_direction(arm.urdf, arm.entry, arm.model)
            R0, _o0 = arm.urdf.link_frame('tool0', {})
            self.assertGreater(dot(iso9409.reference_axis(R, tool), col(R0, 0)), 1 - 1e-9, key)
            self.assertGreater(dot(tool, col(R0, 2)), 1 - 1e-9, key)
            self.assertEqual(iso9409.pattern(arm.entry['flange_pattern'])['pcd'], 50.0)


class KeptApart(unittest.TestCase):

    def test_R2_27_the_mount_is_judged_here_not_from_reach(self):
        # gen-v0 plans no end link: 2c fails whatever rule 4 measures, and rule 2 reads no
        # other rule (it imports only checker.common and its own modules)
        r = check(stored_arm('yam'))
        self.assertIn(NO_END_LINK, codes(r))
        for f in ('check.py', 'iso9409.py'):
            with open(os.path.join(RULE_DIR, f)) as fh:
                tree = ast.parse(fh.read())
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.level:
                    self.assertIn(node.module.split('.')[0] if node.module else '',
                                  ('common', 'iso9409', ''), (f, node.module))

    def test_tool_direction_that_cannot_be_read_is_not_judged(self):
        # OpenMANIPULATOR-X: its flange lies in the previous joint's plane along the last axis
        arm = stored_arm('open_manipulator_x')
        d = stored_dump('open_manipulator_x')
        F = frame_of(module(d, 'A4'))
        hub = [[-7.0, -7.0], [7.0, -7.0], [7.0, 7.0], [-7.0, 7.0]]
        d['end_link'] = {'name': 'end_A4', 'a': 'A4', 'status': 'planned',
                         'frame_a': frame_record(F), 'pad': {'r': 26.0, 'z': [0.0, 8.0]},
                         'stop_block': None, 'mount': {'pieces_xy': [hub], 'z': [8.0, 16.0]}}
        found = gripper_mount(type(arm)(d, arm.urdf, arm.entry))
        self.assertEqual([x.code for x in found.unjudged], ['R2c tool direction unknown'])
        self.assertNotIn('tool_side_hits', found.information)


if __name__ == '__main__':
    unittest.main()
