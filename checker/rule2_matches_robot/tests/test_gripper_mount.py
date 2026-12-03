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
from checker.common.fasteners import INSERTS
from checker.rule2_matches_robot import check, tool_interface
from checker.rule2_matches_robot import gripper_mount as gm
from checker.rule2_matches_robot.gripper_mount import gripper_mount
from checker.common.testing import load_fixture, patched_dump, scalloped
from checker.rule2_matches_robot.tests.planted import (
    RULE_DIR, arm_of, as_iso, checked, checked_iso, codes, codes_of, drilled, drilled_panda, fixture_arm,
    flange_point, frame_record, gen_v3_dump, hole_codes, module, panda_with_end_link,
    planned_drilled, slide_last_module, stored_arm, stored_dump, texts, with_entry,
    with_interface, with_obstacle, with_urdf_edit, without_interface)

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
REGISTER = 'R2c register not reproduced'
FACE = 'R2c face smaller than the robot\'s'
UNKNOWN = 'R2c tool interface part not known'
DISAGREE = 'R2c corpus records disagree'
TOOL_ALONG_PANDA = (0.0, 0.0, -1.0)      # Panda at home: the tool points down, world -z
PANDA_FACE = 'the robot\'s tool face (panda_link8, the corpus tool interface)'


def bored_disc(R):
    """A block of radius R bored for Panda's 31.5 mm recess (planted.bored_block)."""
    from checker.rule2_matches_robot.tests.planted import bored_block
    return bored_block(R, 15.75)


def gen_v5_dump(key):
    from checker.rule2_matches_robot.tests.planted import gen_v5_dump as g
    return g(key)


GEN_V4 = os.path.join(os.path.dirname(DEFAULT_CORPUS), '..', 'scores',
                      'gen-v4__criteria-v1__checker-1', 'dumps')


def mtv_local(F, p):
    """A world point in a frame (R, t)."""
    from checker.common.transforms import mtv
    return mtv(F[0], sub(p, F[1]))


def bored_block_like(mo, rb):
    """A bored block of the same outer radius as mount `mo`, bored to radius rb."""
    from checker.rule2_matches_robot.tests.planted import bored_block
    R = max(math.hypot(*p) for p in mo['outline_xy'])
    return bored_block(R, rb)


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
    if mo.get('bore'):
        b = mo['bore']
        b['x'], b['y'] = back(b['x'], b['y'])
        b['inner_xy'] = [back(*p) for p in b['inner_xy']]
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
        self.assertIn('%s lies 107.000 mm above the mount face' % PANDA_FACE,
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
        self.assertEqual(checked(d).verdict, base.verdict)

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
        # corpus records its tool interface, so the blank face fails for its holes, its 31.5
        # mm recess and its 63 mm face (owner, EXO-965)
        r = checked(panda_with_end_link())
        self.assertEqual(codes(r), [NOT_DRILLED, REGISTER, FACE])
        self.assertEqual(mount_info(r)['flange_link'], 'panda_link8')
        a7 = r.information['encoder_zero']['joints'][-1]
        self.assertAlmostEqual(a7['engagement_mm']['radial'], 4.95, places=6)
        self.assertAlmostEqual(a7['engagement_mm']['axial'], 3.2, places=6)
        self.assertEqual(checked(drilled_panda()).verdict, 'pass')     # drilled right

    def test_R2_21_mount_face_1_mm_off_the_flange(self):
        r = checked(panda_with_end_link(face=106.0))
        self.assertEqual(mount_codes(r), [OFF_FACE, NOT_DRILLED, REGISTER, FACE])
        self.assertIn('%s lies 1.000 mm above the mount face' % PANDA_FACE, texts(r, OFF_FACE))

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
        # gen-v2 and gen-v3 YAM: the face holds its tool face; blank where the corpus records
        # six radial screws into a hex hub (EXO-965): judged at the flange without the record
        for d in (stored_dump('yam', 'gen-v2'), gen_v3_dump('yam')):
            r = check(arm_of(d, 'yam'))
            self.assertEqual(codes(r), [])                # a manual adapter (EXO-988)
            self.assertEqual(codes(check(as_iso(d, 'yam'))), [NOT_DRILLED, REGISTER])
            self.assertLess(abs(r.numbers['mount_face_off_mm']), 1e-9)
            self.assertLess(r.numbers['fk_worst_off_line_mm'], 1e-9)
            r = check(without_interface(d, 'yam'))
            self.assertEqual(r.verdict, 'pass', codes(r))
            self.assertTrue(any('records none' in x for x in r.not_checked))
        r = check(stored_arm('franka_panda', 'gen-v2'))           # blank where the corpus
        self.assertEqual(codes(r), [NOT_DRILLED, REGISTER, FACE])     # records A50 (owner)
        r = check(stored_arm('so101', 'gen-v2'))                  # its wrist_flex link refused
        self.assertEqual(codes(r), ['R2b no zero reference'])     # a manual adapter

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
        self.assertEqual(mount_codes(check(without_interface(d, 'yam'))),
                         ['R2c mount not attached to its pad'])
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
            r = check(without_interface(d, 'yam'))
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
        d['end_link']['mount'].update(outline_xy=sq, pieces_xy=[sq], bore=None)
        self.assertEqual(hole_codes(checked(d)), [IN_AIR])
        d = drilled_panda()                       # the block ends 2.55 mm beyond the circle:
        d['end_link']['mount']['holes'][0]['r'] = 7.0    # a 7 mm bore's edge is in air (and
        self.assertEqual(mount_codes(checked(d)), [BORE, IN_AIR])   # 14 mm takes no insert)
        d = drilled_panda()                       # a 64 mm plate round an 8 mm opening holds
        d['end_link']['mount'].update(bore=None)  # every bore (no 31.5 mm recess: its register)
        del d['end_link']['mount']['outline_xy']
        d['end_link']['mount']['pieces_xy'] = [rect(-32, -32, 32, -4), rect(-32, 4, 32, 32),
                                               rect(-32, -4, -4, 4), rect(4, -4, 32, 4)]
        r = checked(d)
        self.assertEqual(mount_codes(r), [REGISTER])
        self.assertIn('8.000 mm across', texts(r, REGISTER)[0])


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
    """The robot's holes and locating pin hole where the corpus records its tool interface, at
    their places on the tool face (R2-26, R2-44 to R2-50)."""

    def test_R2_44_the_planned_pins_are_off_their_place(self):
        # gen-v3 drills the bolts right and the pin 22.5 deg off its own guessed axis: 9.755 mm
        # from Panda's real pin (link8 +x), 41.573 mm from UR5e's (flange -z, tool0 -y)
        for key, off in (('franka_panda', 9.755), ('ur5e', 41.573)):
            r = checked(planned_drilled(key))
            self.assertEqual(hole_codes(r), [PIN], key)
            self.assertAlmostEqual(r.numbers['pin_hole_off_mm'], off, places=3)
            self.assertLess(r.numbers['flange_hole_worst_off_mm'], 1e-3)   # the corpus's 17.678

    def test_R2_44_a_corrected_pattern_passes(self):
        for key in ('franka_panda', 'ur5e'):
            r = checked(drilled(key))
            self.assertEqual(r.verdict, 'pass', (key, codes(r)))
            self.assertLess(r.numbers['pin_hole_off_mm'], 1e-9)
            self.assertAlmostEqual(r.numbers['pin_hole_d_mm'], 6.0, places=9)
        d = planned_drilled('franka_panda')           # the pin moved to its place, the planned
        d['end_link']['mount']['pin'].update(x=25.0, y=0.0)   # channel at 0 deg still under it
        self.assertEqual(hole_codes(checked(d)), [IN_AIR])

    def test_R2_45_the_iiwa_has_seven_holes_and_its_pin(self):
        r = checked(planned_drilled('kuka_iiwa14'))   # gen-v3 read A50 as four holes
        self.assertEqual(hole_codes(r), [HOLES, PIN])
        self.assertIn('records 7 holes: 4 drilled at their places', texts(r, HOLES)[0])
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
                         ({'r': 3.0}, []), ({'r': 3.106}, []),             # 6 H7: 6.0 to
                         ({'r': 2.95}, [SIZE]), ({'r': 3.11}, [SIZE]),      # 6.212 mm
                         ({'gone': True}, [PIN])):
            self.assertEqual(mount_codes(pin(**kw)), want, kw)
        self.assertIn('missing', texts(pin(gone=True), PIN)[0])
        d = drilled_panda()                     # a block of r 27.8: the bores (r 2) fit, the
        d['end_link']['mount'].update(bored_disc(27.8))   # pin hole at its place (25 + 3) does
        for h in d['end_link']['mount']['holes']:          # not
            h['r'] = 2.0
        r = checked(d)
        self.assertEqual(hole_codes(r), [BORE, IN_AIR])       # 4 mm bores take no M6 insert
        self.assertIn('1 of 5', texts(r, IN_AIR)[0])
        self.assertIn(FACE, codes(r))                         # and the face is not 63 mm

    def test_R2_47_the_pin_is_the_tool_interfaces(self):
        # the pin's place is the tool interface's (flange_pin_direction only kept consistent):
        # without the ISO direction the same pin is judged; a pin of low confidence is not
        r = check(with_entry(drilled_panda(), 'franka_panda', flange_pin_direction=None))
        self.assertEqual(r.verdict, 'pass', codes(r))
        r = check(with_interface(drilled_panda(), 'franka_panda', confidence={'pin': 'low'}))
        self.assertEqual((r.verdict, r.codes), ('not checked', [UNKNOWN]))
        self.assertIn('pin', texts(r, UNKNOWN)[0])
        r = check(with_entry(drilled('kuka_iiwa14'), 'kuka_iiwa14',
                             flange_pin_direction=[1.0, 0.0, 0.0]))     # the ISO fields
        self.assertEqual((r.verdict, r.codes), ('not checked', [DISAGREE]))  # contradict it

    def test_R2_48_the_hole_count_comes_from_the_corpus(self):
        # the tool interface's holes, not a designation: Panda's record with three holes reads
        # the fourth drilled one as a hole the robot does not have; the ISO count kept with it
        arm = arm_of(drilled_panda(), 'franka_panda')
        holes = arm.entry['tool_interface']['holes'][:3]
        r = check(with_interface(drilled_panda(), 'franka_panda', holes=holes))
        self.assertEqual(codes(r), [DISAGREE])                 # flange_bolt_count 4 vs 3
        r = check(with_entry(with_interface(drilled_panda(), 'franka_panda',
                                            holes=holes).dump, 'franka_panda',
                             flange_pattern=None, tool_interface=dict(
                                 arm.entry['tool_interface'], holes=holes)))
        self.assertEqual(mount_codes(r), [HOLES])
        self.assertIn('1 drilled where the robot has none', texts(r, HOLES)[0])
        for key, n in (('kuka_iiwa14', 7), ('franka_panda', 4), ('ur5e', 4)):
            ti = stored_arm(key).entry['tool_interface']
            self.assertEqual(len([h for h in ti['holes'] if h['thread'] == 'M6']), n, key)
            self.assertEqual(tool_interface.corpus_disagreements(
                stored_arm(key).entry, tool_interface.interface(stored_arm(key).entry,
                                                                stored_arm(key).urdf)), [])

    def test_R2_49_the_threaded_holes_take_their_inserts(self):
        # Codex EXO-877 item 1: the round 4 iiwa's M6 insert bores cut to 0.02 mm passed all
        # five rules; here on the seven-hole mount Codex drilled right (fixture) and on gen-v3
        def bores(r, d=None):
            d = d or patched_dump(load_fixture(RULE_DIR, SEVEN_HOLES))
            for h in d['end_link']['mount']['holes']:
                h['r'] = r
            return checked(d)
        self.assertEqual(hole_codes(bores(4.05)), [])
        r = bores(0.01)
        self.assertEqual(hole_codes(r), [BORE])
        self.assertIn('7 of 7 holes are not their size', texts(r, BORE)[0])
        self.assertAlmostEqual(r.numbers['flange_hole_d_off_mm'], 0.02 - 8.1, places=9)
        self.assertEqual(hole_codes(bores(0.01, drilled('kuka_iiwa14'))), [BORE])
        for r_mm, ok in ((3.955, True), (4.145, True), (3.945, False), (4.155, False)):
            self.assertEqual(BORE not in codes(bores(r_mm)), ok, r_mm)   # 8.1 +- 0.2 mm
        r = check(with_entry(drilled_panda(), 'franka_panda', flange_thread='M5'))
        self.assertEqual((r.verdict, r.codes), ('not checked', [DISAGREE]))
        self.assertEqual(dict((t, i.bore_mm) for t, i in INSERTS.items()),
                         {'M2': 3.2, 'M3': 4.0, 'M4': 5.6, 'M5': 6.4, 'M6': 8.1})

    def test_R2_49_M2_M3_M5_holes_take_their_inserts(self):
        # EXO-965: the thread table beyond M6 (CNC Kitchen's standard inserts): ViperX's eight
        # M2 (3.2 mm), Z1's eight M3 (4.0), Gen3's four M5 (6.4) as generator v5 drills them
        for key, thread, r_mm in (('vx300s', 'M2', 1.6), ('unitree_z1', 'M3', 2.0),
                                  ('kinova_gen3', 'M5', 3.2)):
            d = gen_v5_dump(key)
            self.assertEqual(hole_codes(checked_iso(d)), [], key)
            for h in d['end_link']['mount']['holes']:
                h['r'] = r_mm + 0.25
            r = checked_iso(d)
            self.assertEqual(hole_codes(r), [BORE], key)
            self.assertIn('%s insert' % thread, texts(r, BORE)[0])

    def test_R2_50_codex_seven_hole_iiwa_mount(self):
        # Codex EXO-877 item 2 (st_good.py): the maker's seven holes failed at 3bf5042 (the
        # count read from 'A50' as 4); the count and places are the tool interface's
        d = patched_dump(load_fixture(RULE_DIR, SEVEN_HOLES))
        self.assertEqual(len(d['end_link']['mount']['holes']), 7)
        r = checked(d)
        self.assertEqual(hole_codes(r), [])
        self.assertLess(r.numbers['flange_hole_worst_off_mm'], 1e-3)    # the corpus's 17.678
        r = checked(stored_dump('kuka_iiwa14', 'round-4'))          # as stored: four holes
        self.assertIn(HOLES, mount_codes(r))
        self.assertIn('records 7 holes: 4 drilled at their places', texts(r, HOLES)[0])
        r = check(with_entry(d, 'kuka_iiwa14', flange_bolt_circle_mm=None))
        self.assertEqual((r.verdict, r.codes), ('not checked', [DISAGREE]))
        self.assertNotIn('re', vars(tool_interface))           # no text is parsed

    def test_R2_26_holes_off_the_pattern_fail(self):
        def edit(f):
            d = drilled_panda()
            f(d['end_link']['mount'])
            return mount_codes(checked(d))
        self.assertEqual(edit(lambda m: m['holes'].append({'x': 0.0, 'y': 22.0, 'r': 4.05})),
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
        self.assertAlmostEqual(r.numbers['flange_hole_worst_off_mm'], 1.0, places=3)

    def test_R2_26_a_blank_face_where_the_corpus_records_holes_fails(self):
        r = check(stored_arm('franka_panda', 'gen-v2'))
        self.assertEqual(codes(r), [NOT_DRILLED, REGISTER, FACE])
        self.assertIn('iso9409_flange) records 4 holes', texts(r, NOT_DRILLED)[0])

    def test_R2_26_holes_where_the_corpus_records_no_interface(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['holes'] = [{'x': 10.0, 'y': 0.0, 'r': 2.0}]
        r = check(without_interface(d, 'yam'))
        self.assertEqual(r.verdict, 'pass')
        self.assertTrue(any('a manual adapter' in x for x in r.not_checked))
        ma = r.information['gripper_mount']['manual_adapter']
        self.assertEqual((ma['maker_interface'], ma['plan_draws']['holes']), (None, 1))

    def test_R2_26_a_thread_or_size_the_checker_does_not_know(self):
        # an M8 hole (no insert in the table) is not sized, stated; the ISO pin table holds
        # sizes 40 and 50 only (EXO-949 Sawyer's 40, the corpus's 50s)
        ti = arm_of(drilled_panda(), 'franka_panda').entry['tool_interface']
        holes = [dict(h, thread='M8') for h in ti['holes']]
        r = check(with_entry(drilled_panda(), 'franka_panda', flange_pattern=None,
                             tool_interface=dict(ti, holes=holes)))
        self.assertEqual(r.verdict, 'pass', codes(r))
        self.assertTrue(any('the size of 4 recorded holes' in x for x in r.not_checked))
        self.assertEqual(tool_interface.ISO_PIN_D_MM, {40.0: 6.0, 50.0: 6.0})

    def test_R2_26_the_flange_axis_is_urs_tool0_z(self):
        for key in ('ur5e', 'ur3e', 'ur10e'):
            arm = stored_arm(key)
            normal = flange_normal(arm.urdf, arm.entry)[0]
            R0, _o0 = arm.urdf.link_frame('tool0', {})
            self.assertGreater(dot(normal, col(R0, 2)), 1 - 1e-9, key)


class ToolInterface(unittest.TestCase):
    """The robot's tool interface from the corpus (EXO-917) on real generator v5 plans
    (EXO-965; common/tests/fixtures/dumps_gen_v5): R2-55 to R2-69."""

    def test_R2_55_the_face_is_the_interfaces_not_the_flange_links(self):
        # ViperX: the gripper bolts on the wrist rotate horn 42.825 mm behind ee_arm_link;
        # generator v5 builds the face there, and at the flange link it would be 42.825 off
        d = gen_v5_dump('vx300s')
        r = checked(d)
        self.assertLess(abs(r.numbers['mount_face_off_mm']), 1e-6)
        self.assertAlmostEqual(r.information['gripper_mount']['tool_face']
                               ['off_flange_origin_mm'], 42.825, places=6)
        fr = dict(arm_of(d, 'vx300s').entry['tool_interface']['frame'], origin_mm=[0, 0, 0])
        r = check(with_interface(d, 'vx300s', frame=fr))
        self.assertIn(OFF_FACE, codes(r))
        self.assertAlmostEqual(abs(r.numbers['mount_face_off_mm']), 42.825, places=6)
        r = check(with_interface(gen_v5_dump('unitree_z1'), 'unitree_z1'))   # 44 mm out
        self.assertLess(abs(r.numbers['mount_face_off_mm']), 1e-6)

    def test_R2_56_a_part_of_low_confidence_is_not_checked(self):
        r = checked(gen_v5_dump('vx300s'))              # a servo horn: a manual adapter, its
        self.assertEqual((r.verdict, r.codes), ('pass', []))      # low confidence register
        self.assertIn('register', r.information['gripper_mount']['manual_adapter'][
            'not_known'][0])                                       # reported (EXO-988)
        r = checked_iso(gen_v5_dump('vx300s'))          # planted ISO: its register (boss) is of
        self.assertEqual((r.verdict, r.codes), ('not checked', [UNKNOWN]))   # low confidence
        self.assertIn('register', texts(r, UNKNOWN)[0])
        r = check(with_interface(gen_v5_dump('vx300s'), 'vx300s', kind='iso9409_flange',
                                 confidence={'register': 'medium'}))
        self.assertEqual(codes(r), [REGISTER])          # judged: no boss drawn
        self.assertIn('draws no boss', texts(r, REGISTER)[0])

    def test_R2_57_an_interface_the_corpus_cannot_give_is_not_checked(self):
        # Jaco2: holes, register, pin and face unknown (the record of unknowns)
        jaco = arm_of(stored_dump('kinova_jaco2'), 'kinova_jaco2')
        iface = tool_interface.interface(jaco.entry, jaco.urdf)
        self.assertEqual([p.known for p in (iface.holes, iface.register, iface.pin,
                                            iface.face_diameter)], [False] * 4)
        r = check(with_interface(gen_v5_dump('ur5e'), 'ur5e', holes=None, register=None,
                                 pin=None, face_diameter_mm=None))
        self.assertEqual(r.codes, [DISAGREE])           # the UR's ISO fields contradict it
        arm = with_entry(gen_v5_dump('ur5e'), 'ur5e', flange_pattern=None,
                         tool_interface=dict(stored_arm('ur5e').entry['tool_interface'],
                                             holes=None, register=None, pin=None,
                                             face_diameter_mm=None))
        r = check(arm)
        self.assertEqual((r.verdict, r.codes), ('not checked', [UNKNOWN] * 4))

    def test_R2_58_radial_holes_into_a_hub(self):
        # YAM: six radial screws into the hex hub, 5 mm behind the face; generator v5 builds
        # none (its tool_notes say so): the face is blank where the corpus records them
        d = gen_v5_dump('yam')
        r = checked_iso(d)
        self.assertIn(NOT_DRILLED, codes(r))
        self.assertIn('6 radial, into a hub', texts(r, NOT_DRILLED)[0])
        arm = arm_of(d, 'yam')
        face = tool_interface.interface(arm.entry, arm.urdf).face
        FA = arm.model.record_frame(d['end_link'])
        radial = []
        for h in arm.entry['tool_interface']['holes']:
            p = mtv_local(FA, face.point(h['x'], h['y'], h['z_mm']))
            radial.append({'x': p[0], 'y': p[1], 'z': p[2], 'r': 1.5, 'axis': 'radial'})
        d['end_link']['mount']['holes'] = radial
        r = checked_iso(d)
        self.assertNotIn(NOT_DRILLED, codes(r))
        self.assertNotIn('R2c radial hole not drilled', codes(r))
        self.assertTrue(any('radial holes' in x for x in r.not_checked))   # no thread: unsized
        d['end_link']['mount']['holes'] = radial[1:]
        r = checked_iso(d)
        self.assertIn('1 of the robot\'s 6 radial holes', texts(r, 'R2c radial hole not '
                                                                'drilled')[0])

    def test_R2_59_holes_on_a_rectangle(self):
        # Gen3: four M5 on 54 x 32; generator v5 drills them as M5 insert bores (6.4 mm)
        d = gen_v5_dump('kinova_gen3')
        self.assertEqual(hole_codes(checked_iso(d)), [])
        d['end_link']['mount']['holes'][0]['x'] += 0.2
        self.assertEqual(hole_codes(checked_iso(d)), [HOLES])

    def test_R2_60_holes_on_two_circles(self):
        # an xArm-like record on the UR5e face: four M6 on 50 and two on 63; the plan must
        # drill the two outer ones too
        d = gen_v5_dump('ur5e')
        ti = stored_arm('ur5e').entry['tool_interface']
        outer = [{'x': 31.5, 'y': 0.0, 'thread': 'M6', 'depth_mm': 8.0, 'kind': 'tapped_blind'},
                 {'x': -31.5, 'y': 0.0, 'thread': 'M6', 'depth_mm': 8.0,
                  'kind': 'tapped_blind'}]
        arm = with_entry(d, 'ur5e', flange_pattern=None,
                         tool_interface=dict(ti, holes=ti['holes'] + outer))
        r = check(arm)
        self.assertEqual(hole_codes(r), [HOLES])
        self.assertIn('2 missing', texts(r, HOLES)[0])
        face = tool_interface.interface(arm.entry, arm.urdf).face
        FA = arm.model.record_frame(d['end_link'])
        for h in outer:
            p = mtv_local(FA, face.point(h['x'], h['y']))
            d['end_link']['mount']['holes'].append({'x': p[0], 'y': p[1], 'r': 4.05})
        R = 31.5 + 4.05 + 3.3 + 0.1                     # the face grown to hold them
        d['end_link']['mount'].update(bored_disc(R))
        r = check(with_entry(d, 'ur5e', flange_pattern=None,
                             tool_interface=dict(ti, holes=ti['holes'] + outer)))
        self.assertEqual(hole_codes(r), [])

    def test_R2_61_the_recess_bored_through(self):
        d = gen_v5_dump('ur5e')
        r = checked(d)
        self.assertEqual(r.verdict, 'pass', codes(r))
        self.assertAlmostEqual(r.numbers['register_d_mm'], 31.5, places=6)
        small = gen_v5_dump('ur5e')
        mo = small['end_link']['mount']
        mo.update(bored_block_like(mo, 15.6))
        r = checked(small)
        self.assertEqual(codes(r), [REGISTER])
        self.assertIn('31.200 mm across', texts(r, REGISTER)[0])
        reg = dict(stored_arm('ur5e').entry['tool_interface']['register'], depth_mm=9.0)
        r = check(with_interface(gen_v5_dump('ur5e'), 'ur5e', register=reg))
        self.assertEqual(codes(r), [REGISTER])          # the bore is 8 mm: the face's height
        self.assertIn('8.00 mm deep', texts(r, REGISTER)[0])

    def test_R2_62_the_recess_as_a_pocket(self):
        # Gen3: a 71.05 mm recess 2.9 deep, cut by the mount's register record
        d = gen_v5_dump('kinova_gen3')
        self.assertNotIn(REGISTER, codes(checked_iso(d)))
        for edit, why in ((dict(x=0.5), 'off the tool face'), (dict(r=35.0), 'across'),
                          (dict(depth=2.0), 'deep')):
            d = gen_v5_dump('kinova_gen3')
            d['end_link']['mount']['register'].update(edit)
            r = checked_iso(d)
            self.assertIn(REGISTER, codes(r), edit)
            self.assertIn(why, texts(r, REGISTER)[0])
        d = gen_v5_dump('kinova_gen3')
        d['end_link']['mount']['register'] = None
        self.assertIn('no recess', texts(checked_iso(d), REGISTER)[0])

    def test_R2_63_a_boss_proud_of_the_face(self):
        # Z1: a 56 mm boss 7 high on the shoulder face, drawn by the register record
        d = gen_v5_dump('unitree_z1')
        r = checked_iso(d)
        self.assertNotIn(REGISTER, codes(r))
        self.assertNotIn(NOT_FREE, codes(r))           # the tool engages it
        self.assertTrue(any(p.name.endswith('.boss') for p in arm_of(d).model.parts))
        for edit, why in ((dict(d=50.0, r=25.0), '50.000 mm'), (dict(depth=6.0), 'stands 6'),
                          (dict(shape='hex'), 'is hex'), (dict(x=1.0), 'off the tool')):
            d = gen_v5_dump('unitree_z1')
            d['end_link']['mount']['register'].update(edit)
            r = checked_iso(d)
            self.assertIn(REGISTER, codes(r), edit)
            self.assertIn(why, texts(r, REGISTER)[0])
        d = gen_v5_dump('unitree_z1')
        d['end_link']['mount']['register'] = None
        self.assertIn('draws no boss', texts(checked_iso(d), REGISTER)[0])

    def test_R2_71_a_boss_cut_back_round_the_holes(self):
        # EXO-983: generator v5 (c179ffa) cuts Z1's boss r 4.1 round its eight M3 bores
        # (register.scallops): 8 cuts of 14.7 deg leave two thirds of its rim, which centres the
        # tool. A cut-out round no hole, one that cuts nothing and one taking the whole rim
        # (more than REGISTER_CUT_ARC_MAX_DEG) fail
        d = scalloped(gen_v5_dump('unitree_z1'))
        r = checked_iso(d)
        self.assertNotIn(REGISTER, codes(r))
        info = r.information['gripper_mount']
        self.assertEqual(info['register_cuts'], 8)
        self.assertAlmostEqual(info['register_widest_cut_deg'], 14.7, delta=0.1)
        self.assertEqual(gm.REGISTER_CUT_ARC_MAX_DEG, 120.0)
        for cut, why in (((0.0, 0.0, 3.0), 'round no hole the boss would cover'),
                         ((90.0, 0.0, 3.0), 'cuts nothing off the boss'),
                         ((0.0, 0.0, 40.0), 'take an arc of 360.0 deg')):
            d = scalloped(gen_v5_dump('unitree_z1'))
            d['end_link']['mount']['register']['scallops'].append(dict(zip('xyr', cut)))
            r = checked_iso(d)
            self.assertIn(REGISTER, codes(r), cut)
            self.assertIn(why, texts(r, REGISTER)[0], cut)

    def test_R2_73_a_missing_hole_depth_does_not_pass(self):
        # Codex EXO-993 (EXO-1001): an ISO flange's hole depths deleted passed by absence
        d = gen_v5_dump('ur5e')
        for h in d['end_link']['mount']['holes']:
            h.pop('depth', None)
        r = checked(d)
        self.assertEqual((r.verdict, r.codes), ('not checked', ['R2c hole depth not given']))
        self.assertIn('4 drilled holes give no depth', texts(r, 'R2c hole depth not given')[0])

    def test_R2_64_a_boss_that_is_the_face(self):
        # SO-101's horn (19.95 mm, 2.5 high) and YAM's hex hub (35.54 across flats, 9.8 high)
        # are the robot's face itself: generator v5's 52 mm discs are not them
        for key, why in (('so101', 'not a boss'), ('yam', 'nearest hexagon')):
            r = checked_iso(gen_v5_dump(key))
            self.assertIn(REGISTER, codes(r), key)
            self.assertIn(why, texts(r, REGISTER)[0])
        d = gen_v5_dump('yam')                          # a hexagon of the hub's size, turned
        R = 35.54 / 2.0 / math.cos(math.radians(30.0))  # any way: the register passes
        hexagon = [[R * math.cos(math.radians(13.0 + 60.0 * k)),
                    R * math.sin(math.radians(13.0 + 60.0 * k))] for k in range(6)]
        d['end_link']['mount'].update(pieces_xy=[hexagon], outline_xy=hexagon, register=None)
        self.assertNotIn(REGISTER, codes(checked_iso(d)))
        d = gen_v5_dump('so101')                        # a 19.95 mm disc: its boss
        disc = [[9.975 * math.cos(math.radians(a)), 9.975 * math.sin(math.radians(a))]
                for a in range(0, 360, 5)]
        d['end_link']['mount'].update(pieces_xy=[disc], outline_xy=disc)
        self.assertNotIn(REGISTER, codes(checked_iso(d)))

    def test_R2_65_the_face_diameter(self):
        # Gen3's 75 mm face: the plan's 75.2 mm block loses 0.2 mm across each channel cut
        # through its rim (37.40 mm reach)
        r = checked_iso(gen_v5_dump('kinova_gen3'))
        self.assertEqual(codes(r), [FACE])
        self.assertAlmostEqual(r.numbers['face_reach_mm'], 37.402, places=3)
        d = gen_v5_dump('kinova_gen3')
        disc = [[38.0 * math.cos(math.radians(a)), 38.0 * math.sin(math.radians(a))]
                for a in range(0, 360, 5)]
        d['end_link']['mount'].update(pieces_xy=[disc], outline_xy=disc)
        self.assertNotIn(FACE, codes(checked_iso(d)))

    def test_R2_66_holes_and_the_pin_as_deep_as_the_robots(self):
        d = gen_v5_dump('kuka_iiwa14')                  # M6 13.7 deep for 6; pin 7 for 7
        self.assertEqual(checked(d).verdict, 'pass')
        d['end_link']['mount']['holes'][0]['depth'] = 5.0
        d['end_link']['mount']['pin_depth'] = 6.0
        r = checked(d)
        self.assertEqual(codes(r), ['R2c hole shallower than the robot\'s',
                                    'R2c pin hole shallower than the robot\'s'])

    def test_R2_67_a_cup_is_held_by_its_screws(self):
        # SO-101's cup is 68 mm tall: its M3 x 30 screws end 34.2 mm above the pad's inserts
        r = checked(gen_v5_dump('so101'))
        self.assertIn('R2c mount not attached to its pad', codes(r))
        self.assertIn('4 of 4 screws do not reach', texts(r, 'R2c mount not attached to its '
                                                         'pad')[0])
        self.assertNotIn('R2c mount not attached to its pad',
                         codes(checked(gen_v5_dump('vx300s'))))
        d = gen_v5_dump('vx300s')                       # ViperX's cup lifted off its pad
        d['end_link']['mount']['z'][0] = 9.0
        d['end_link']['mount']['second_body']['z'][0] = 9.0
        self.assertIn('shares 0.000 mm2', texts(checked(d), 'R2c mount not attached to its '
                                                           'pad')[0])

    def test_R2_68_blank_gen_v4_faces_now_fail(self):
        # EXO-965: a blank face where the corpus records holes fails, on an ISO 9409-1 flange
        # (EXO-988): the stored gen-v4 YAM and SO-101 are blank, a manual adapter each (pass);
        # planted as ISO flanges they fail
        for key in ('yam', 'so101'):
            with open(os.path.join(GEN_V4, key + '.plan.json')) as fh:
                d = json.load(fh)
            self.assertNotIn(NOT_DRILLED, codes(check(arm_of(d, key))), key)
            self.assertIn(NOT_DRILLED, codes(check(as_iso(d, key))), key)

    def test_R2_72_generated_on_iso_flanges_a_manual_adapter_elsewhere(self):
        # owner, 2026-12-02 (EXO-988): the mount is generated and judged in full only on an
        # ISO 9409-1 flange; elsewhere the face at the tool face's place and orientation,
        # joined and free, its interface reported under manual_adapter
        r = checked(gen_v5_dump('ur5e'))
        self.assertEqual(r.information['gripper_mount']['mount'], gm.GENERATED)
        d = gen_v5_dump('ur5e')                            # an ISO face left blank fails
        d['end_link']['mount'].update(holes=[], pin_holes=[], pin=None)
        self.assertIn(NOT_DRILLED, codes(checked(d)))
        d = gen_v5_dump('kinova_gen3')                     # a maker flange left blank passes
        d['end_link']['mount'].update(holes=[], pin_holes=[], pin=None, register=None)
        r = checked(d)
        self.assertEqual((r.verdict, r.codes), ('pass', []))
        gmi = r.information['gripper_mount']
        self.assertEqual(gmi['mount'], gm.MANUAL)
        ma = gmi['manual_adapter']
        self.assertEqual(ma['maker_interface']['kind'], 'maker_flange')
        self.assertTrue(any('blank' in x for x in ma['would_not_match']))
        self.assertEqual((ma['plan_draws']['holes'], ma['proposed_face_min_mm2']),
                         (0, gm.MANUAL_FACE_MIN_MM2))
        self.assertTrue(ma['face_meets_proposal'])
        d['end_link']['mount']['z'] = [v + 5.0 for v in d['end_link']['mount']['z']]
        self.assertIn(OFF_FACE, codes(checked(d)))        # the face 5 mm off its place fails
        d = gen_v5_dump('kinova_gen3')                     # a face tilted 10 deg off the tool
        arm = arm_of(d, 'kinova_gen3')                     # face's normal fails
        fr = dict(arm.entry['tool_interface']['frame'])
        n, x = fr['normal'], fr['x_axis']
        c, s_ = math.cos(math.radians(10.0)), math.sin(math.radians(10.0))
        fr['normal'] = [n[i] * c + x[i] * s_ for i in range(3)]
        fr['x_axis'] = [x[i] * c - n[i] * s_ for i in range(3)]
        r = check(with_interface(d, 'kinova_gen3', frame=fr))
        self.assertIn(NOT_ALONG, codes(r))
        self.assertEqual(r.information['gripper_mount']['mount'], gm.MANUAL)


class Unreadable(unittest.TestCase):

    def test_an_unreadable_outward_sense_hides_no_other_failure(self):
        # OpenMANIPULATOR-X (no tool interface in the corpus): its flange lies in the previous
        # joint's plane; a face 1 mm off it still fails (Codex item 3)
        d = stored_dump('open_manipulator_x')
        F = frame_of(module(d, 'A4'))
        d['end_link'] = {'name': 'end_A4', 'a': 'A4', 'status': 'planned',
                         'frame_a': frame_record(F), 'pad': {'r': 26.0, 'z': [0.0, 8.0]},
                         'stop_block': None,
                         'mount': {'pieces_xy': [rect(-32, -32, 32, 32)], 'z': [8.0, 15.0],
                                   'holes': [{'x': 17.678, 'y': 17.678, 'r': 4.05}]}}
        slide_last_module(d, col(F[0], 2), -16.0)
        found = gripper_mount(arm_of(d, 'open_manipulator_x'))
        self.assertEqual([x.code for x in found.unjudged], ['R2c flange outward sense unknown'])
        self.assertEqual([x.code for x in found.failures], [OFF_FACE])
        self.assertEqual(check(arm_of(d, 'open_manipulator_x')).verdict, 'fail')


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
