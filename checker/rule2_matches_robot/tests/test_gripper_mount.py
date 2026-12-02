"""Rule 2c, gripper mount: CHECKLIST.md R2-15 to R2-27, then the cases of the Codex and Fable
checks (EXO-648 items 1 to 3, EXO-696 W1, EXO-698 S3) and the edges of every tolerance and
probe boundary, each a planted fault on a stored dump (or a valid plan) asserted by code."""
import ast
import json
import math
import os
import unittest

from checker.common.arm import DEFAULT_CORPUS
from checker.common.flange import flange_normal
from checker.common.transforms import col, compose, dot, frame_of, norm, sub
from checker.rule2_matches_robot import check, iso9409
from checker.rule2_matches_robot.gripper_mount import gripper_mount
from checker.common.testing import load_fixture, patched_dump
from checker.rule2_matches_robot.tests.planted import (
    RULE_DIR, arm_of, checked, codes, codes_of, drilled, drilled_panda, fixture_arm,
    flange_point, frame_record, gen_v3_dump, module, panda_with_end_link, planned_drilled,
    slide_last_module, stored_arm, stored_dump, texts, with_entry, with_obstacle,
    with_urdf_edit)

NO_END_LINK = 'R2c no end link'
SEVEN_HOLES = 'codex_exo877_iiwa_seven_holes.patch.json'
NOT_DRILLED = 'R2c flange pattern not drilled'
HOLES = 'R2c flange holes not at the pattern'
IN_AIR = 'R2c flange hole not in material'
PIN = 'R2c pin hole not at its place'
SIZE = 'R2c pin hole not the pin\'s size'
BORE = 'R2c flange hole not the thread\'s size'
OFF_FACE = 'R2c flange off the mount face'
NOT_ALONG = 'R2c mount face not along the flange'
NOT_FREE = 'R2c tool side not free'
TOOL_ALONG_PANDA = (0.0, 0.0, -1.0)      # Panda at home: the tool points down, world -z


def mount_codes(result):
    return codes_of(result, 'R2c')


def mount_info(result):
    return result.information['gripper_mount']


def rect(x0, y0, x1, y1):
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


def turned(p, deg):
    a = math.radians(deg)
    return [p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a)]


def turned_end_link(d, deg):
    """The end link drawn in the rotor position `deg` away: frame_a turned by +deg about its
    z, every coordinate in that frame turned by -deg."""
    E = d['end_link']
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    if deg % 90 == 0:
        c, s = round(c), round(s)
    R = E['frame_a']['R']
    Rz = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    E['frame_a']['R'] = [[sum(R[i][k] * Rz[k][j] for k in range(3)) for j in range(3)]
                         for i in range(3)]

    def back(x, y):
        return [x * c + y * s, -x * s + y * c]
    E['stop_block']['centre_deg'] -= deg
    mo = E['mount']
    mo['pieces_xy'] = [[back(*p) for p in pc] for pc in mo['pieces_xy']]
    mo['outline_xy'] = [back(*p) for p in mo['outline_xy']]
    for h in mo.get('holes') or []:
        h['x'], h['y'] = back(h['x'], h['y'])
    if mo.get('pin'):
        mo['pin']['x'], mo['pin']['y'] = back(mo['pin']['x'], mo['pin']['y'])
    return d


class DeclaredFrames(unittest.TestCase):
    """A declared frame is not a mount (R2-15 to R2-18)."""

    def test_R2_15_tip_frame_written_as_end_mount(self):
        r = check(fixture_arm('fable_G3'))
        self.assertEqual(mount_codes(r), [NO_END_LINK])
        self.assertIn('declared end_mount frame is not a body', texts(r, NO_END_LINK)[0])
        self.assertLess(mount_info(r)['planner_claim']['off_robot_flange_mm'], 1e-9)
        d = stored_dump('yam', 'gen-v2')            # gen-v2: the claim kept, the block gone
        d['end_link']['mount']['pieces_xy'] = []
        self.assertEqual(mount_codes(checked(d)), ['R2c no mount block'])

    def test_R2_16_ghost_link_and_a_declared_frame(self):
        r = check(fixture_arm('codex_ghost_link_and_frame_mount'))
        self.assertEqual(mount_codes(r), [NO_END_LINK])
        self.assertTrue(any(t.startswith('A6 ') for t in texts(r, 'R2b no zero reference')))

    def test_R2_17_counterfeit_piper(self):
        # its extra link (a copy on A5's rotor, plate under A6) leaves A6's rotor bare
        r = check(fixture_arm('codex_counterfeit_piper'))
        self.assertEqual(mount_codes(r), [NO_END_LINK])
        self.assertTrue(any(t.startswith('A6 ') for t in texts(r, 'R2b no zero reference')))

    def test_R2_18_a_body_record_under_end_mount_is_a_claim(self):
        # scorer-3 judged an `end_mount` record carrying a pad and a ribbon as a body; no
        # generator writes one and end_mount is a claim field: only the end link is judged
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
    """The robot's flange: one definition, from the URDF and the corpus (R2-19, R2-24)."""

    def test_R2_19_flange_pinned_per_arm_from_the_corpus(self):
        for key, want in (('franka_panda', 'panda_link8'), ('ur5e', 'flange'),
                          ('flexiv_rizon4', 'flange'), ('yam', 'gripper'),
                          ('so101', 'gripper_link')):
            self.assertEqual(mount_info(check(stored_arm(key)))['flange_link'], want, key)
        with open(DEFAULT_CORPUS) as fh:
            corpus = json.load(fh)
        for e in corpus['arms']:                    # flange_from_tip is the same frame
            if e['key'] == 'denso_hsr065':
                continue                            # no stored plan to load
            arm = stored_arm(e['key'])
            ft = e['flange_from_tip']
            want = compose(arm.urdf.link_frame(e['tip_link'], {}),
                           (tuple(tuple(r) for r in ft['rotation']), tuple(ft['translation_mm'])))
            got = arm.urdf.link_frame(e['flange_link'] or e['tip_link'], {})
            self.assertLess(norm(sub(got[1], want[1])), 1e-6, e['key'])
            for k in range(3):
                self.assertGreater(dot(col(got[0], k), col(want[0], k)), 1.0 - 1e-9, e['key'])

    def test_R2_19_mount_on_the_tip_link_is_107_mm_off(self):
        d = slide_last_module(stored_dump('franka_panda', 'gen-v2'), TOOL_ALONG_PANDA, -107.0)
        r = checked(d)
        self.assertNotIn('R2a axis off the URDF axis line', codes(r))   # a legal slide
        self.assertIn('the robot flange (panda_link8) lies 107.000 mm above the mount face',
                      texts(r, OFF_FACE))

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
        d['end_mount']['t'] = [1, 2]                # a malformed claim is said, not raised
        self.assertEqual(checked(d).verdict, 'pass')

    def test_a_flange_turned_past_its_tolerance_is_seen(self):
        # EXO-893 K207: the face normal held within 11 deg survived; 2e-6 rad fails (the
        # tolerance is 1e-6 rad, common.validate SAME_DIRECTION_TOL_RAD), 5e-7 passes
        for rad, ok in ((2e-6, False), (5e-7, True)):
            def turn(root, rad=rad):
                root.find("./joint[@name='panda_joint8']/origin").set('rpy', '%r 0 0' % rad)
            r = check(with_urdf_edit(stored_dump('franka_panda', 'gen-v2'), 'franka_panda', turn))
            self.assertEqual(NOT_ALONG not in codes(r), ok, rad)

    def test_a_flange_turned_30_deg_is_seen(self):
        # Codex item 3: Panda's fixed joint8 turned 30 deg about x; the mount face did not move
        def turn(root):
            root.find("./joint[@name='panda_joint8']/origin").set('rpy', '%r 0 0'
                                                                   % (math.pi / 6,))
        arm = with_urdf_edit(stored_dump('franka_panda', 'gen-v2'), 'franka_panda', turn)
        r = check(arm)
        self.assertIn(NOT_ALONG, codes(r))
        self.assertAlmostEqual(r.numbers['mount_face_to_flange_deg'], 30.0, places=6)
        self.assertIn('askew', texts(r, NOT_ALONG)[0])


class EndLink(unittest.TestCase):
    """The end link's mount face against the robot's flange (R2-20 to R2-23, R2-25)."""

    def test_R2_20_mount_face_on_the_flange(self):
        # the synthetic blank face holds the flange in position and orientation; Panda's
        # corpus names its bolt pattern, so the blank face fails for that alone (owner)
        r = checked(panda_with_end_link())
        self.assertEqual(codes(r), [NOT_DRILLED])
        self.assertEqual(mount_info(r)['flange_link'], 'panda_link8')
        a7 = r.information['encoder_zero']['joints'][-1]
        self.assertAlmostEqual(a7['engagement_mm']['radial'], 4.95, places=6)
        self.assertAlmostEqual(a7['engagement_mm']['axial'], 3.2, places=6)
        self.assertEqual(checked(drilled_panda()).verdict, 'pass')     # drilled right

    def test_R2_21_mount_face_1_mm_off_the_flange(self):
        r = checked(panda_with_end_link(face=106.0))
        self.assertEqual(mount_codes(r), [OFF_FACE, NOT_DRILLED])
        self.assertIn('the robot flange (panda_link8) lies 1.000 mm above the mount face',
                      texts(r, OFF_FACE))

    def test_R2_22_end_link_refused(self):
        r = checked(panda_with_end_link(status='refused'))
        self.assertEqual(mount_codes(r), ['R2c end link refused'])
        self.assertTrue(any(t.startswith('A7 ') for t in texts(r, 'R2b no zero reference')))
        r = check(arm_of(gen_v3_dump('franka_panda')))          # gen-v3 Panda as planned
        self.assertEqual(mount_codes(r), ['R2c end link refused'])

    def test_R2_23_mount_face_turned_back_into_the_arm(self):
        # Codex EXO-596: the opposite legal axis sign turns A7 over; slid out along the tool
        # until its face (16 mm up its own z) holds the flange origin again, it faces the arm
        d = slide_last_module(drilled_panda(), TOOL_ALONG_PANDA, 32.0, turn_over=True)
        r = checked(d)
        self.assertTrue(r.numbers['axes_pass'], codes(r))
        self.assertAlmostEqual(r.numbers['mount_face_off_mm'], 0.0, places=9)
        self.assertIn(NOT_ALONG, mount_codes(r))
        self.assertIn(NOT_FREE, mount_codes(r))
        self.assertIn('points back into the arm', texts(r, NOT_ALONG)[0])

    def test_R2_25_end_links_as_planned(self):
        for arm in (stored_arm('yam', 'gen-v2'), arm_of(gen_v3_dump('yam'))):
            r = check(arm)
            self.assertEqual(r.verdict, 'pass', codes(r))
            self.assertLess(abs(r.numbers['mount_face_off_mm']), 1e-9)
            self.assertLess(r.numbers['fk_worst_off_line_mm'], 1e-9)
            self.assertTrue(any('names none' in x for x in r.not_checked))
        r = check(stored_arm('franka_panda', 'gen-v2'))           # blank where the corpus
        self.assertEqual(codes(r), [NOT_DRILLED])                 # names A50 (owner)
        r = check(stored_arm('so101', 'gen-v2'))                  # its wrist_flex link refused
        self.assertTrue(r.numbers['gripper_mount_pass'])
        self.assertEqual(codes(r), ['R2b no zero reference'])

    def test_R2_43_end_link_drawn_in_another_rotor_position(self):
        # EXO-733: the same drilled end link drawn in each of the rotor's four positions (its
        # frame_a turned by 90 k deg, its own coordinates by -90 k) is the same part on the
        # same rotor: 2c's numbers do not move; a frame turned 45 deg sits on no rotor
        base = checked(drilled_panda())
        for deg in (90, 180, 270):
            r = checked(turned_end_link(drilled_panda(), deg))
            self.assertEqual(r.verdict, 'pass', codes(r))
            for k in ('mount_face_off_mm', 'mount_face_to_flange_deg'):
                if base.numbers.get(k) is not None:
                    self.assertAlmostEqual(r.numbers[k], base.numbers[k], places=9)
        r = checked(turned_end_link(drilled_panda(), 45))
        self.assertEqual(mount_codes(r), ['R2c end link not on the last rotor'])

    def test_end_link_on_another_rotor(self):
        d = drilled_panda()
        d['end_link']['frame_a'] = frame_record(frame_of(module(d, 'A6')))
        self.assertEqual(mount_codes(checked(d)), ['R2c end link not on the last rotor'])

    def test_malformed_end_link_or_mount(self):
        d = stored_dump('franka_panda', 'gen-v2')                 # Fable M7: no z
        del d['end_link']['mount']['z']
        self.assertEqual(mount_codes(checked(d)), ['R2c end link malformed'])


class Attachment(unittest.TestCase):
    """The block is material joined to the pad, clear of its module (Codex item 1, Fable S3)."""

    def test_mount_with_an_air_gap_or_no_pieces(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['z'][0] = 20.0                    # 12 mm above the pad
        self.assertEqual(mount_codes(checked(d)), ['R2c mount not attached to its pad'])
        for field, value in (('pieces_xy', [[]]), ('pieces_xy', [[[0, 0], [5, 0], [9, 0]]]),
                             ('z', [27.747070312499996, 27.747070312499996])):
            d = stored_dump('yam', 'gen-v2')
            d['end_link']['mount'][field] = value                  # no solid: no block
            self.assertEqual(mount_codes(checked(d)), ['R2c no mount block'], value)

    def test_mount_through_its_own_module(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['z'][0] = -40.0
        r = checked(d)
        self.assertIn('R2c mount runs into its module', mount_codes(r))
        self.assertIn('A6.stator', texts(r, 'R2c mount runs into its module')[0])


class Position(unittest.TestCase):
    """The flange on the face's plane, within its material, either side of each tolerance
    (Codex item 2, Fable W1)."""

    def test_face_either_side_of_the_flange(self):
        for dz, ok in ((0.09, True), (0.12, False), (-0.09, True), (-0.12, False)):
            d = stored_dump('yam', 'gen-v2')                      # FLANGE_ON_FACE_TOL_MM 0.1
            d['end_link']['mount']['z'][1] += dz
            r = checked(d)
            self.assertEqual(r.verdict == 'pass', ok, (dz, codes(r)))
            if not ok:
                self.assertIn('below' if dz > 0 else 'above', texts(r, OFF_FACE)[0])

    def test_material_off_to_one_side(self):
        # Fable W1: the declared outline kept round the axis, the pieces 15 to 22 mm off it
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['pieces_xy'] = [rect(15.0, -4.0, 22.0, 4.0)]
        self.assertIn('R2c flange outside the mount face', mount_codes(checked(d)))

    def test_bores_in_air_and_a_plate_with_a_central_opening(self):
        # Codex item 2: a 14 mm square under the flange leaves every bore in air; a 64 mm
        # plate round an 8 mm opening holds them, the flange over the opening
        d = drilled_panda()
        sq = rect(-7.0, -7.0, 7.0, 7.0)
        d['end_link']['mount'].update(outline_xy=sq, pieces_xy=[sq])
        self.assertEqual(mount_codes(checked(d)), [IN_AIR])
        d = drilled_panda()                       # the block ends 6.15 mm beyond the circle:
        d['end_link']['mount']['holes'][0]['r'] = 7.0    # a 7 mm bore's edge is in air (and
        self.assertEqual(mount_codes(checked(d)), [BORE, IN_AIR])   # 14 mm takes no insert)
        d = drilled_panda()
        del d['end_link']['mount']['outline_xy']
        d['end_link']['mount']['pieces_xy'] = [rect(-32, -32, 32, -4), rect(-32, 4, 32, 32),
                                               rect(-32, -4, -4, 4), rect(4, -4, 32, 4)]
        r = checked(d)
        self.assertEqual(r.verdict, 'pass', codes(r))


class ToolSide(unittest.TestCase):
    """The tool side probe at each of its boundaries (Codex and Fable mutation survivors)."""

    def probed(self, out_mm, side_mm):
        arm = arm_of(stored_dump('yam', 'gen-v2'))
        return check(with_obstacle(arm, flange_point(arm, out_mm, side_mm), half=1.0))

    def test_obstacles_inside_and_outside_the_probe(self):
        # a 2 mm cube; the probe: r 20 mm, 0.1 to 20.1 mm out (TOOL_PROBE_R_MM, TOOL_PROBE_MM,
        # TOOL_PROBE_OFFSET_MM)
        for out_mm, side_mm, hit in ((10.0, 19.5, True), (10.0, 22.0, False), (19.0, 0.0, True),
                                     (22.0, 0.0, False), (1.5, 0.0, True), (-1.5, 0.0, False)):
            r = self.probed(out_mm, side_mm)
            self.assertEqual(NOT_FREE in codes(r), hit, (out_mm, side_mm))


class Pattern(unittest.TestCase):
    """The robot's bolt pattern where the corpus names one: threaded holes and the locating pin
    hole placed from the corpus pin direction (R2-26, R2-44 to R2-48)."""

    def test_R2_44_the_planned_pins_are_off_their_place(self):
        # gen-v3 drills the bolts right and the pin 22.5 deg off its own guessed axis: 9.755 mm
        # from Panda's real pin (link8 +x), 41.573 mm from UR5e's (flange -z, tool0 -y)
        for key, off in (('franka_panda', 9.755), ('ur5e', 41.573)):
            r = checked(planned_drilled(key))
            self.assertEqual(mount_codes(r), [PIN], key)
            self.assertAlmostEqual(r.numbers['pin_hole_off_mm'], off, places=3)
            self.assertLess(r.numbers['flange_hole_worst_off_mm'], 1e-9)

    def test_R2_44_a_corrected_pattern_passes(self):
        for key in ('franka_panda', 'ur5e'):
            r = checked(drilled(key))
            self.assertEqual(r.verdict, 'pass', (key, codes(r)))
            self.assertLess(r.numbers['pin_hole_off_mm'], 1e-9)
            self.assertAlmostEqual(r.numbers['pin_hole_d_mm'], 6.0, places=9)
        d = planned_drilled('franka_panda')           # the pin moved to its place, the planned
        d['end_link']['mount']['pin'].update(x=25.0, y=0.0)   # channel at 0 deg still under it
        self.assertEqual(mount_codes(checked(d)), [IN_AIR])

    def test_R2_45_the_iiwa_has_seven_holes_and_its_pin(self):
        r = checked(planned_drilled('kuka_iiwa14'))   # gen-v3 read A50 as four holes
        self.assertEqual(mount_codes(r), [HOLES, PIN])
        self.assertIn('calls for 7 threaded holes: 4 drilled', texts(r, HOLES)[0])
        self.assertEqual(checked(drilled('kuka_iiwa14')).verdict, 'pass')
        d = drilled('kuka_iiwa14')                    # the four diagonal holes alone
        d['end_link']['mount']['holes'] = [h for h in d['end_link']['mount']['holes']
                                           if abs(h['x']) > 1.0 and abs(h['y']) > 1.0]
        self.assertEqual(mount_codes(checked(d)), [HOLES])

    def test_R2_46_the_pin_hole_at_its_edges(self):
        def pin(**kw):
            d = drilled_panda()
            if kw.get('gone'):
                d['end_link']['mount']['pin'] = None
            else:
                d['end_link']['mount']['pin'].update(kw)
            return checked(d)
        for kw, want in (({'x': 25.09}, []), ({'x': 25.12}, [PIN]),        # 0.1 mm
                         ({'r': 3.0}, []), ({'r': 3.1}, []),               # 6.0 to 6.2 mm
                         ({'r': 2.95}, [SIZE]), ({'r': 3.15}, [SIZE]),
                         ({'gone': True}, [PIN])):
            self.assertEqual(mount_codes(pin(**kw)), want, kw)
        self.assertIn('missing', texts(pin(gone=True), PIN)[0])
        d = drilled_panda()                     # a block of r 27.8: the bores (r 2) fit, the
        disc = [[27.8 * math.cos(math.radians(a)), 27.8 * math.sin(math.radians(a))]
                for a in range(0, 360, 5)]      # pin hole at its place (25 + 3) does not
        d['end_link']['mount'].update(outline_xy=disc, pieces_xy=[disc])
        for h in d['end_link']['mount']['holes']:
            h['r'] = 2.0
        r = checked(d)
        self.assertEqual(mount_codes(r), [BORE, IN_AIR])      # 4 mm bores take no M6 insert
        self.assertIn('1 of 5', texts(r, IN_AIR)[0])

    def test_R2_47_without_a_corpus_pin_direction(self):
        # four holes are placed from a flange axis and the pin is stated; seven need the pin
        r = check(with_entry(planned_drilled('franka_panda'), 'franka_panda',
                             flange_pin_direction=None))
        self.assertEqual(r.verdict, 'pass', codes(r))
        self.assertTrue(any('pin hole' in x and 'no pin direction' in x for x in r.not_checked))
        r = check(with_entry(drilled('kuka_iiwa14'), 'kuka_iiwa14', flange_pin_direction=None))
        self.assertEqual((r.verdict, r.codes), ('not checked', ['R2c flange pattern unknown']))

    def test_R2_48_the_hole_count_comes_from_the_corpus(self):
        # not from reading A50 as four holes: Panda's entry asking for seven fails its four
        r = check(with_entry(drilled_panda(), 'franka_panda', flange_bolt_count=7))
        self.assertEqual(mount_codes(r), [HOLES])
        r = check(with_entry(drilled_panda(), 'franka_panda', flange_bolt_count=None))
        self.assertEqual((r.verdict, r.codes), ('not checked', ['R2c flange pattern unknown']))
        for key, n, pin in (('kuka_iiwa14', 7, [-1.0, 0.0, 0.0]), ('franka_panda', 4,
                                                                     [1.0, 0.0, 0.0]),
                            ('ur5e', 4, [0.0, 0.0, -1.0])):
            pat = iso9409.corpus_pattern(stored_arm(key).entry)
            self.assertEqual((pat['pcd'], pat['n'], pat['pin_d'], pat['pin_direction'],
                              pat['unknown']), (50.0, n, 6.0, pin, None), key)
        self.assertIsNone(iso9409.corpus_pattern(stored_arm('yam').entry))

    def test_R2_49_the_threaded_holes_take_their_inserts(self):
        # Codex EXO-877 item 1: the round 4 iiwa's M6 insert bores cut to 0.02 mm passed all
        # five rules; here on the seven-hole mount Codex drilled right (fixture) and on gen-v3
        def bores(r, d=None):
            d = d or patched_dump(load_fixture(RULE_DIR, SEVEN_HOLES))
            for h in d['end_link']['mount']['holes']:
                h['r'] = r
            return checked(d)
        self.assertEqual(bores(4.05).verdict, 'pass')
        r = bores(0.01)
        self.assertEqual(mount_codes(r), [BORE])
        self.assertIn('7 of 7 threaded holes', texts(r, BORE)[0])
        self.assertAlmostEqual(r.numbers['flange_hole_d_off_mm'], 0.02 - 8.1, places=9)
        self.assertEqual(mount_codes(bores(0.01, drilled('kuka_iiwa14'))), [BORE])
        for r_mm, ok in ((3.955, True), (4.145, True), (3.945, False), (4.155, False)):
            self.assertEqual(BORE not in codes(bores(r_mm)), ok, r_mm)   # 8.1 +- 0.2 mm
        r = check(with_entry(drilled_panda(), 'franka_panda', flange_thread='M5'))
        self.assertEqual((r.verdict, r.codes), ('not checked', ['R2c flange pattern unknown']))
        self.assertEqual(iso9409.THREAD_HOLE_D_MM, {'M6': 8.1})

    def test_R2_50_codex_seven_hole_iiwa_mount(self):
        # Codex EXO-877 item 2 (st_good.py): the maker's seven holes failed at 3bf5042 (the
        # count read from 'A50' as 4); since 5c3e1c3 the count is the corpus's
        d = patched_dump(load_fixture(RULE_DIR, SEVEN_HOLES))
        self.assertEqual(len(d['end_link']['mount']['holes']), 7)
        r = checked(d)
        self.assertEqual((r.verdict, r.codes), ('pass', []))
        self.assertLess(r.numbers['flange_hole_worst_off_mm'], 1e-9)
        r = checked(stored_dump('kuka_iiwa14', 'round-4'))          # as stored: four holes
        self.assertIn(HOLES, mount_codes(r))
        self.assertIn('calls for 7 threaded holes: 4 drilled', texts(r, HOLES)[0])
        # the designation is a label: no pitch circle in the corpus is not read from its text
        r = check(with_entry(d, 'kuka_iiwa14', flange_bolt_circle_mm=None))
        self.assertEqual((r.verdict, r.codes), ('not checked', ['R2c flange pattern unknown']))
        self.assertNotIn('re', vars(iso9409))

    def test_R2_26_holes_off_the_pattern_fail(self):
        def edit(f):
            d = drilled_panda()
            f(d['end_link']['mount'])
            return mount_codes(checked(d))
        self.assertEqual(edit(lambda m: m['holes'].append({'x': 12.0, 'y': 12.0, 'r': 4.05})),
                         [HOLES])                                  # a fifth hole
        self.assertEqual(edit(lambda m: m['holes'].pop()), [HOLES])  # three
        for h in (lambda m: [x.update(x=x['x'] * 0.8, y=x['y'] * 0.8) for x in m['holes']],
                  lambda m: [x.update(zip('xy', turned((x['x'], x['y']), 10.0)))
                             for x in m['holes']]):
            self.assertIn(HOLES, edit(h))                          # 40 mm circle; clocked 10
        self.assertEqual(edit(lambda m: [x.update(zip('xy', turned((x['x'], x['y']), 90.0)))
                                         for x in m['holes']]), [])   # a quarter turn: same
        self.assertEqual(edit(lambda m: m['holes'][0].pop('x')), [HOLES])  # unreadable

    def test_R2_26_hole_place_either_side_of_the_tolerance(self):
        for dx, ok in ((0.09, True), (0.12, False)):              # FLANGE_PATTERN_TOL_MM 0.1
            d = drilled_panda()
            d['end_link']['mount']['holes'][0]['x'] += dx
            self.assertEqual(HOLES not in codes(checked(d)), ok, dx)

    def test_R2_26_the_pattern_is_centred_on_the_robot_flange(self):
        # the flange moved 1 mm across its axis (an edited URDF): the same bores are now off
        def shift(root):
            o = root.find("./joint[@name='panda_joint8']/origin")
            xyz = [float(v) for v in o.get('xyz').split()]
            o.set('xyz', '%r %r %r' % (xyz[0] + 0.001, xyz[1], xyz[2]))
        r = check(with_urdf_edit(drilled_panda(), 'franka_panda', shift))
        self.assertIn(HOLES, codes(r))
        self.assertAlmostEqual(r.numbers['flange_hole_worst_off_mm'], 1.0, places=6)

    def test_R2_26_a_blank_face_where_the_corpus_names_a_pattern_fails(self):
        r = check(stored_arm('franka_panda', 'gen-v2'))
        self.assertEqual(codes(r), [NOT_DRILLED])
        self.assertIn('9409-1-A50', texts(r, NOT_DRILLED)[0])

    def test_R2_26_holes_where_the_corpus_names_no_pattern(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['holes'] = [{'x': 10.0, 'y': 0.0, 'r': 2.0}]
        r = checked(d)
        self.assertEqual(r.verdict, 'pass')
        self.assertTrue(any('drills 1 holes, not judged' in x for x in r.not_checked))

    def test_R2_26_a_size_the_checker_does_not_know(self):
        r = check(with_entry(drilled_panda(), 'franka_panda', flange_bolt_circle_mm=31.5))
        self.assertEqual((r.verdict, r.codes), ('not checked', ['R2c flange pattern unknown']))

    def test_R2_26_the_flange_axis_is_urs_tool0_z(self):
        for key in ('ur5e', 'ur3e', 'ur10e'):
            arm = stored_arm(key)
            normal = flange_normal(arm.urdf, arm.entry)[0]
            R0, _o0 = arm.urdf.link_frame('tool0', {})
            self.assertGreater(dot(normal, col(R0, 2)), 1 - 1e-9, key)


class Unreadable(unittest.TestCase):

    def test_an_unreadable_outward_sense_hides_no_other_failure(self):
        # OpenMANIPULATOR-X: its flange lies in the previous joint's plane; a mount with one of
        # the four bores of a named pattern still fails (Codex item 3)
        d = stored_dump('open_manipulator_x')
        F = frame_of(module(d, 'A4'))
        d['end_link'] = {'name': 'end_A4', 'a': 'A4', 'status': 'planned',
                         'frame_a': frame_record(F), 'pad': {'r': 26.0, 'z': [0.0, 8.0]},
                         'stop_block': None,
                         'mount': {'pieces_xy': [rect(-32, -32, 32, 32)], 'z': [8.0, 16.0],
                                   'holes': [{'x': 17.678, 'y': 17.678, 'r': 4.05}]}}
        slide_last_module(d, col(F[0], 2), -16.0)
        arm = with_entry(d, 'open_manipulator_x', flange_pattern='ISO 9409-1-50-4-M6',
                         flange_bolt_circle_mm=50.0, flange_bolt_count=4, flange_thread='M6')
        found = gripper_mount(arm)
        self.assertEqual([x.code for x in found.unjudged], ['R2c flange outward sense unknown'])
        self.assertEqual([x.code for x in found.failures], [HOLES])
        self.assertEqual(check(arm).verdict, 'fail')


class KeptApart(unittest.TestCase):

    def test_R2_27_the_mount_is_judged_here_and_no_other_rule_is_read(self):
        self.assertIn(NO_END_LINK, codes(check(stored_arm('yam'))))
        others = ('rule1_', 'rule3_', 'rule4_', 'rule5_', 'tools', 'fusion_scripts')
        for f in sorted(os.listdir(RULE_DIR)):
            if not f.endswith('.py'):
                continue
            with open(os.path.join(RULE_DIR, f)) as fh:
                tree = ast.parse(fh.read())
            for node in ast.walk(tree):
                names = ([a.name for a in node.names] if isinstance(node, ast.Import) else
                         [node.module or ''] if isinstance(node, ast.ImportFrom) else [])
                for n in names:
                    self.assertFalse(any(o in n for o in others), (f, n))


if __name__ == '__main__':
    unittest.main()
