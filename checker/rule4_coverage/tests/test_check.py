"""Rule 4 tests: one per CHECKLIST.md line (test_R4_NN_...), each a planted fault caught by its
reason code or by the number moving the right way, or a valid arm that must pass; then the
interface. Rule 4 samples and searches, so every test runs the CHEAP settings
(checker/rule4_coverage/check.py) or one step alone; the slowest (R4-10, one Panda target at the
stored device sample) takes about 15 s. Lines that cannot be reproduced here say why
(CHECKLIST.md, README "Checklist lines not tested").
"""
import itertools
import json
import math
import os
import random
import unittest

from checker.common.arm import DEFAULT_CORPUS, urdf_path_of
from checker.common.collision import Prim
from checker.common.flange import flange_link
from checker.common.model import collides, envelope_hits
from checker.common.proxies import Part, face_point
from checker.common.robot_models import mesh_dir
from checker.common.results import FAIL, NOT_CHECKED, PASS, RuleResult, VERDICTS
from checker.common.testing import (arm_of, forget_urdf_hash, load_fixture, patched_dump,
                                    stored_arm, stored_dump, urdf_with_limits)
from checker.common.transforms import (I3, add, compose, cross, from_cols, mul, mv,
                                       rot_about_line, sub, unit, xf)
from checker.common.urdf import Urdf
from checker.rule4_coverage import RULE, TITLE, check
from checker.rule4_coverage.check import CHEAP, RULE4_PASS, STORED
from checker.rule4_coverage.contacts import NO_CONTACTS, Contacts, pair_name
from checker.rule4_coverage.device import Device, pose_error
from checker.rule4_coverage.estimate import (BLOCKED, COLLIDING, COVERED, UNRESOLVED, Judge,
                                             Outcome, coverage, estimate)
from checker.rule4_coverage.reach import Roadmap, travel_from_home, valid_home
from checker.rule4_coverage.search import WitnessSearch
from checker.rule4_coverage.targets import DISTRIBUTION, Batch, RobotTargets, Target

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HOME_CODE = 'R4 the device collides with itself at home'
UNDER_CODE = 'R4 C_pose (collision-free) under 95 percent'
YAM_MESHES = mesh_dir('yam')


_CHEAP = {}


def cheap_check(key, gen='gen-v0'):
    """check(stored arm, CHEAP), computed once per arm for the tests that only read it."""
    if (key, gen) not in _CHEAP:
        _CHEAP[(key, gen)] = check(stored_arm(key, gen), CHEAP)
    return _CHEAP[(key, gen)]


def fixture_arm(name):
    fx = load_fixture(RULE_DIR, name)
    return arm_of(patched_dump(fx), fx['base']['arm'])


def steps(arm, s=CHEAP):
    """The rule's first steps on one arm: device, targets, home, contacts."""
    device = Device(arm)
    targets = RobotTargets(arm)
    home = valid_home(device, targets.limits)
    return device, targets, home, Contacts(arm.model, s.path_step_deg, s.reach_step_deg,
                                           s.reach_resolution_mm)


def add_strut(arm, q0_deg):
    """Fable's strut (EXO-590 tunnel.py): a 30 x 4 x 4 mm box on the body carrying module A2's
    stator, parallel to joint 2's axis, 270 mm along link_23's first straight, turned q0_deg
    about joint 2 from link_23's home direction."""
    m = arm.model
    L23 = [L for L in arm.dump['links'] if L['name'] == 'link_23'][0]
    sg = L23['centre_line'][0]
    p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
    t = unit(sub(p1, p0))
    T = rot_about_line(m.axis[1], m.points[1], math.radians(q0_deg))
    c = xf(T, add(p0, mul(t, 270.0)))
    tq = mv(T[0], t)
    m.add_part(Part('strut', 1, [Prim('box', (15.0, 2.0, 2.0),
                                      from_cols(m.axis[1], tq, cross(m.axis[1], tq)), c)],
                    1, 'strut'))
    return arm


def cut_of(travel, joint):
    return [c for c in travel.cuts if c['joint'] == joint]


class PlantedFaults(unittest.TestCase):
    """CHECKLIST "Planted faults and reproductions"."""

    def test_R4_01_link_through_its_stator_at_every_angle(self):
        d = stored_dump('piper')
        [L for L in d['links'] if L['name'] == 'link_34'][0]['section']['thickness'] = 40.0
        r = check(arm_of(d, 'piper'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [HOME_CODE]))
        self.assertEqual(r.numbers['C_pose_cf'], 0.0)
        self.assertTrue(r.numbers['home_in_collision'])
        self.assertIn('link_34', r.information['met_at_home'])

    def test_R4_02_strut_through_a_link_at_home(self):
        r = check(add_strut(stored_arm('piper'), 0.0), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [HOME_CODE]))
        self.assertIn('strut', r.information['met_at_home'])

    def test_R4_03_strut_behind_a_blockage(self):
        arm = add_strut(stored_arm('piper'), 20.0)
        device, targets, home, contacts = steps(arm)
        self.assertIsNone(contacts.at(home.q))                 # home is free ...
        travel = travel_from_home(device, contacts, home)
        j2 = cut_of(travel, 'joint2')
        self.assertTrue(j2 and 'strut' in j2[0]['blocked_above'], travel.cuts)
        self.assertLess(j2[0]['reach_deg'][1], 20.0)           # ... joint 2 stops at the strut
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER_CODE]))
        self.assertLess(r.numbers['C_pose_cf'], 0.3)           # Fable: real 0.077, not 0.962
        self.assertTrue(any('strut' in k for k in r.information['lost_to_pairs']))

    def test_R4_04_plate_moved_into_a_link_at_home(self):
        r = check(fixture_arm('codex_plate_into_link_at_home.patch.json'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [HOME_CODE]))

    def test_R4_05_contact_between_sampling_angles_is_found(self):
        arm = fixture_arm('codex_contact_off_grid.patch.json')
        device, targets, home, contacts = steps(arm)
        # the plates touch only near 4.132102 deg: the old 0.25 deg grid steps over them
        for x in (4.0, 4.25):
            self.assertIsNone(contacts.at([0.0, x, 0.0, 0.0, 0.0, 0.0]))
        self.assertIsNotNone(contacts.at([0.0, 4.132102, 0.0, 0.0, 0.0, 0.0]))
        travel = travel_from_home(device, contacts, home)
        j2 = cut_of(travel, 'joint2')
        self.assertTrue(j2, travel.cuts)
        self.assertEqual(j2[0]['blocked_above'], 'link_12.plate x link_23.plate')
        self.assertTrue(4.0 < j2[0]['reach_deg'][1] < 4.132102, j2)
        # the contact blocks joint 2 beyond 4.1 deg: the number moves down
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER_CODE]))

    def test_R4_06_clear_bore_is_no_contact(self):
        arm = fixture_arm('codex_clear_bore.patch.json')
        m = arm.model
        Ts = m.body_T([0.0] * m.n)
        hits = [(a.name, b.name) for i in range(m.n + 1) for j in range(i + 1, m.n + 1)
                for a, b, _h in m.pair_hits(i, j, Ts)
                if 'link_12' in a.name + b.name and 'link_34.ribbon' in a.name + b.name]
        self.assertEqual(hits, [])
        pair = Contacts(m, 5.0, 5.0, 0.01).at([0.0] * m.n)
        self.assertFalse(pair and 'link_12' in pair and 'link_34.ribbon' in pair, pair)

    def test_R4_07_cube_inside_the_plate_opening_is_no_contact(self):
        arm = stored_arm('piper')
        m = arm.model
        L = [x for x in arm.dump['links'] if x['name'] == 'link_23'][0]
        _ia, ib = m.locate(L)
        P = L['plate']
        PR, PO = tuple(tuple(r) for r in P['R']), tuple(P['origin'])
        box = m.M['actuator_box']
        centre = ((box['x'][0] + box['x'][1]) / 2.0, (box['y'][0] + box['y'][1]) / 2.0)
        zm = sum(P['z']) / 2.0
        xy = face_point(m.frames[ib], PR, PO, centre, zm)
        cube = Prim('box', (0.5, 0.5, 0.5), PR, xf((PR, PO), (xy[0], xy[1], zm)), erode=False)
        Ts = m.body_T([0.0] * m.n)
        self.assertNotIn('link_23.plate', envelope_hits(m, cube, Ts[0], skip=set(), Ts=Ts))
        # the same cube on the plate's material is a hit (the probe works)
        pc = [p for p in m.parts if p.name == 'link_23.plate'][0].prims[0]
        solid = Prim('box', (0.5, 0.5, 0.5), PR, pc.c, erode=False)
        self.assertIn('link_23.plate', envelope_hits(m, solid, Ts[0], skip=set(), Ts=Ts))

    def test_R4_08_chain_that_cannot_move_its_tip(self):
        arm = fixture_arm('codex_empty_vertical_chain.patch.json')
        device, targets, home, _c = steps(arm)
        s = CHEAP._replace(batch=12, max_targets=12, device_samples=500)
        cov = coverage(device, targets, NO_CONTACTS, home, s, RULE4_PASS)
        self.assertEqual(cov.tally.n, 12)
        self.assertLessEqual(cov.tally.counts[COVERED], 1)    # scorer-2: 2000 of 2000
        r = check(arm, CHEAP)
        self.assertEqual(r.verdict, FAIL)
        self.assertLess(r.numbers['C_pose_cf'], 0.1)

    def test_R4_09_same_angles_confirmed_by_forward_kinematics(self):
        arm = fixture_arm('codex_piper_axis_1000mm.patch.json')
        device, targets, home, _c = steps(arm)
        q = [90.0, 45.0, -80.0, 0.0, 0.0, 0.0]
        T = targets.flange_pose(q)
        same = device.same_shape(q, device.stops)
        self.assertIsNotNone(same)                            # the angles fit the stops ...
        self.assertFalse(device.confirms(same, T, 1.0, 0.5)[0])   # ... the pose does not
        search = WitnessSearch(device, device.stops, targets.in_limits,
                               CHEAP._replace(device_samples=300))
        for w in search.witnesses(Target(q, T), random.Random(1)):
            self.assertNotEqual([round(v, 6) for v in w], [round(v, 6) for v in same])
            self.assertTrue(device.confirms(w, T, 1.0, 0.5)[0])

    def test_R4_10_panda_target_ten_is_covered(self):
        arm = stored_arm('franka_panda')
        device, targets, home, contacts = steps(arm, STORED)
        rnd = random.Random(STORED.seed_targets)
        for _ in range(10):
            q = [rnd.uniform(a, b) for a, b in targets.limits]
        o = Judge(device, targets, contacts, home, STORED)(Target(q, targets.flange_pose(q)))
        self.assertEqual(o.status, COVERED, o)

    def test_R4_11_seven_joint_arms_search_deeper(self):
        arm = stored_arm('franka_panda')
        device, targets, home, _c = steps(arm)
        search = WitnessSearch(device, device.stops, targets.in_limits, CHEAP)
        q = [10.0, 20.0, 30.0, -60.0, 40.0, 90.0, 0.0]
        rounds = search._seed_rounds(Target(q, targets.flange_pose(q)), random.Random(1))
        self.assertEqual([len(s) for s, _i in rounds], [CHEAP.ik_seeds, 2 * CHEAP.ik_seeds2])
        self.assertEqual([i for _s, i in rounds], [CHEAP.ik_iters, CHEAP.ik_iters2])

    def test_R4_12_arx_joint2_behind_a_blocked_band(self):
        arm = stored_arm('arx_l5')
        device, targets, home, contacts = steps(arm)
        j2 = cut_of(travel_from_home(device, contacts, home), 'joint2')
        self.assertTrue(j2)
        self.assertTrue(-16.0 < j2[0]['reach_deg'][0] < -14.0, j2)   # Fable: band -139..-15
        self.assertIsNotNone(j2[0]['blocked_below'])

    def test_R4_13_placeholder_limits_are_not_checked(self):
        r = check(stored_arm('koch_v11'), CHEAP)
        self.assertEqual((r.verdict, r.codes),
                         (NOT_CHECKED, ['R4 not scoreable: placeholder URDF limits']))
        self.assertIsNotNone(r.numbers['C_pose_cf'])               # the value is shown

    def test_R4_14_share_of_robot_shapes_inside_the_stops(self):
        d = forget_urdf_hash(stored_dump('yam'))
        base = stored_arm('yam').urdf_path
        arm = arm_of(d, 'yam', urdf_path=urdf_with_limits({'joint5': (-2.5, 2.5)}, base))
        device, targets, _h, _c = steps(arm)
        rnd = random.Random(1)
        n = 4000
        inside = sum(device.same_shape([rnd.uniform(a, b) for a, b in targets.limits],
                                       device.stops) is not None for _ in range(n))
        self.assertAlmostEqual(inside / float(n), 180.0 / math.degrees(5.0), delta=0.03)

    def test_R4_15_contacts_inside_a_joint_range_lower_the_number(self):
        base = stored_arm('yam').urdf_path
        narrow = dict(('joint%d' % k, (-math.radians(5), math.radians(5))) for k in (1, 4, 5, 6))
        narrow.update({'joint2': (0.0, math.radians(5)), 'joint3': (0.0, math.radians(5))})
        arm = arm_of(forget_urdf_hash(stored_dump('yam')), 'yam',
                     urdf_path=urdf_with_limits(narrow, base, 'narrow.urdf'))
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.numbers['C_pose_cf']), (PASS, 1.0))
        opened = dict(narrow, joint5=(-math.radians(30), math.radians(5)))
        arm = arm_of(forget_urdf_hash(stored_dump('yam')), 'yam',
                     urdf_path=urdf_with_limits(opened, base, 'j5.urdf'))
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER_CODE]))
        j5 = [c for c in r.information['joints_cut_off_from_home'] if c['joint'] == 'joint5']
        self.assertTrue(j5 and -30.0 <= j5[0]['reach_deg'][0] <= -10.0, j5)
        self.assertIn('link_45', j5[0]['blocked_below'])
        self.assertIn('link_56', j5[0]['blocked_below'])
        # module A2 pushed 30 mm toward A1: collisions at home
        d = forget_urdf_hash(stored_dump('yam'))
        a1, a2 = [[m for m in d['modules'] if m['label'] == k][0] for k in ('A1', 'A2')]
        dv = [a1['t'][i] - a2['t'][i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in dv))
        a2['t'] = [a2['t'][i] + dv[i] * 30.0 / n for i in range(3)]
        r = check(arm_of(d, 'yam', urdf_path=urdf_with_limits(narrow, base, 'n2.urdf')), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [HOME_CODE]))


class Validation(unittest.TestCase):
    """CHECKLIST "Validation numbers"."""

    def test_R4_16_named_contacts_agree_with_the_shared_collision_test(self):
        # the proxies themselves were checked against exact solids by Fable (519 of 520, solids
        # not in the repository); rule 4 adds no proxy of its own: its named contacts must agree
        # with checker.common.model.collides shape by shape
        for key in ('koch_v11', 'franka_panda', 'ur5e'):
            arm = stored_arm(key)
            m = arm.model
            c = Contacts(m, 5.0, 5.0, 0.01)
            rnd = random.Random(16)
            for _ in range(15):
                q = [rnd.uniform(-170.0, 170.0) for _j in range(m.n)]
                self.assertEqual(c.at(q) is not None, collides(m, q), (key, q))

    def test_R4_17_yam_joint_blockages_where_the_solids_put_them(self):
        arm = stored_arm('yam')
        device, targets, home, contacts = steps(arm)
        travel = travel_from_home(device, contacts, home)
        # joint5 against its own neighbour: a cut of its travel (solids -11.25, Fable -11 to -12)
        j5 = cut_of(travel, 'joint5')
        self.assertTrue(j5 and -11.5 < j5[0]['reach_deg'][0] < -11.0, travel.cuts)
        self.assertEqual(j5[0]['blocked_below'], 'link_45.plate x link_56.plate')
        # joint4 at zero meets a body two joints away at -17.0 (solids -17.0): not a cut of its
        # travel (joint 3 can take link_23 out of the way) but a blocked move from home
        self.assertFalse(cut_of(travel, 'joint4'))
        self.assertIsNone(contacts.at([0.0, 0.0, 0.0, -16.5, 0.0, 0.0]))
        self.assertEqual(contacts.at([0.0, 0.0, 0.0, -17.0, 0.0, 0.0]),
                         'link_23.pad x link_45.ribbon')
        roadmap = Roadmap(device, contacts, home, travel.intervals, CHEAP.roadmap_tries)
        self.assertEqual(roadmap.connect([0.0, 0.0, 0.0, -40.0, 0.0, 0.0]),
                         (False, 'link_23.pad x link_45.ribbon'))

    @unittest.skipUnless(YAM_MESHES, 'YAM robot meshes not present')
    def test_R4_18_robot_self_collision_removes_targets(self):
        arm = stored_arm('yam', robot_meshes=YAM_MESHES)
        targets = RobotTargets(arm)
        self.assertIsNotNone(targets.collision)
        b = targets.draw(random.Random(18), 300)
        share = b.rejected / float(b.draws)
        self.assertTrue(0.04 < share < 0.14, share)                 # Fable: 8.5 percent

    def test_R4_19_estimate_stops_when_the_interval_clears_the_mark(self):
        class Fake(object):
            def __init__(self, p):
                self.p, self.k = p, 0

            def draw(self, rnd, n):
                return Batch([Target([rnd.random()], None) for _ in range(n)], 0, n)
        s = CHEAP._replace(batch=500, max_targets=4000)
        far = estimate(Fake(0.5), lambda t: judge_p(t, 0.5), s, RULE4_PASS)
        self.assertEqual(far.n, 500)                              # clear after one batch
        near = estimate(Fake(0.95), lambda t: judge_p(t, 0.951), s, RULE4_PASS)
        self.assertEqual(near.n, 4000)                            # too close: every batch
        lo, hi = near.interval(s.z)
        self.assertTrue(lo < near.share < hi and hi - lo < 0.02)

    def test_R4_20_gen_v2_plans_pass(self):
        r = cheap_check('franka_panda', 'gen-v2')
        self.assertEqual(r.verdict, PASS, (r.numbers, r.information.get('lost_to_pairs')))
        self.assertEqual(r.numbers['C_pose_cf'], 1.0)


def judge_p(target, p):
    return Outcome(COVERED if target.q[0] < p else UNRESOLVED, None, None)


class Findings(unittest.TestCase):
    """CHECKLIST "Findings the rule must hold to"."""

    def test_R4_21_every_witness_is_confirmed(self):
        arm = stored_arm('piper')
        device, targets, home, _c = steps(arm)
        search = WitnessSearch(device, device.stops, targets.in_limits, CHEAP)
        b = targets.draw(random.Random(21), 6)
        n = 0
        for t in b.targets:
            for w in search.witnesses(t, random.Random(2)):
                self.assertTrue(device.confirms(w, t.T, 1.0, 0.5)[0])
                n += 1
        self.assertGreater(n, 6)

    def test_R4_22_a_home_in_collision_scores_zero(self):
        r = check(stored_arm('unitree_z1'), CHEAP)     # Z1: 10 clashes at URDF zero
        self.assertEqual((r.verdict, r.codes), (FAIL, [HOME_CODE]))
        self.assertEqual(r.numbers['C_pose_cf'], 0.0)

    def test_R4_23_the_target_population_is_stated(self):
        targets = RobotTargets(stored_arm('sawyer'))
        self.assertIn('primitive', targets.collision_source)
        b = targets.draw(random.Random(23), 150)
        self.assertGreater(b.rejected, 0)                          # Sawyer: 214 of 2000
        r = cheap_check('piper')
        self.assertEqual(r.information['target_distribution'], DISTRIBUTION)
        self.assertIn('needs robot meshes', r.information['robot_collision_model'])

    def test_R4_24_full_turn_joints_and_other_branches(self):
        arm = stored_arm('ur5e')
        device, targets, home, _c = steps(arm)
        lo, hi = device.stops[0].lo, device.stops[0].hi
        q = [hi - 30.0 - 360.0, -90.0, 60.0, -60.0, 90.0, 20.0]     # a turn away: same pose
        same = device.same_shape(q, device.stops)
        self.assertAlmostEqual(same[0], hi - 30.0)
        self.assertTrue(device.confirms(same, targets.flange_pose(q), 1.0, 0.5)[0])
        q = [hi + 10.0, -90.0, 60.0, -60.0, 90.0, 20.0]             # in the dead wedge
        self.assertIsNone(device.same_shape(q, device.stops))
        t = Target(q, targets.flange_pose(q))
        search = WitnessSearch(device, device.stops, targets.in_limits, CHEAP)
        w = next(search.witnesses(t, random.Random(3)), None)
        self.assertIsNotNone(w, 'another branch reaches it')
        self.assertTrue(lo <= w[0] <= hi)

    def test_R4_25_tool_box_share_is_information(self):
        r = cheap_check('franka_panda', 'gen-v2')
        tb = r.information['C_pose_cf_tool_box']
        self.assertIsNotNone(tb)
        self.assertLessEqual(tb, r.numbers['C_pose_cf'])
        self.assertNotIn('C_pose_cf_tool_box', r.numbers)

    def test_R4_27_pads_overlapping_at_rest_fail(self):
        d = stored_dump('ur5e')
        for L in d['links'][:2]:
            L['pad']['r'] = 100.0                     # pads 1 and 2 grown into the arm at rest
        r = check(arm_of(d, 'ur5e'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [HOME_CODE]))
        self.assertIn('link_23.pad', r.information['met_at_home'])

    def test_R4_28_contact_at_rest_fails_whatever_the_pose_coverage(self):
        d = stored_dump('franka_panda', 'gen-v2')
        d['links'][4]['section']['thickness'] = 60.0
        r = check(arm_of(d, 'franka_panda'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [HOME_CODE]))
        self.assertGreaterEqual(r.information['stop_only_bound']['value'], RULE4_PASS)

    def test_R4_30_whole_arm_shapes_are_tested(self):
        # a 4 mm probe on the base where a box of link_45's ribbon passes only with
        # joints 2, 3 and 4 moved together: the whole-arm shape meets it, no part of the move does
        arm = stored_arm('yam')
        m = arm.model
        q = [0.0, 60.0, 60.0, 30.0, 0.0, 0.0]
        part = [p for p in m.parts if p.name == 'link_45.ribbon'][0]     # on body 4
        Ts = m.body_T([math.radians(v) for v in q])
        at = xf(Ts[part.body], part.prims[len(part.prims) // 2].c)
        m.add_part(Part('probe', 0, [Prim('box', (2.0, 2.0, 2.0), I3, at)], 0, 'probe'))
        c = Contacts(m, 5.0, 5.0, 0.01)
        self.assertEqual(c.at(q), pair_name(part, Part('probe', 0, [])))
        for r in (0, 1, 2):
            for sub_ in itertools.combinations((1, 2, 3), r):
                self.assertIsNone(c.at([q[k] if k in sub_ else 0.0 for k in range(6)]), sub_)

    def test_R4_31_stop_only_bound_is_reported(self):
        r = cheap_check('piper')
        b = r.information['stop_only_bound']
        self.assertGreaterEqual(b['value'], r.numbers['C_pose_cf'])
        self.assertEqual(b['outcomes'][BLOCKED] + b['outcomes'][COLLIDING], 0)
        self.assertEqual(b['targets'], r.numbers['targets'])

    def test_R4_32_a_joint_without_travel_is_not_called_under_95(self):
        d = stored_dump('piper')
        [L for L in d['links'] if L['name'] == 'link_23'][0]['stop_block']['half_deg'] = 179.0
        r = check(arm_of(d, 'piper'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, ['R4 not evaluated']))
        self.assertNotIn('95', r.reasons[0].text)

    def test_R4_33_planner_claims_and_rule_1_are_not_read(self):
        a = cheap_check('piper')
        d = stored_dump('piper')
        d['status'] = 'refused'
        d['planner_coverage'] = 0.0
        d['failures'] = ['every link refused']
        b = check(arm_of(d, 'piper'), CHEAP)
        self.assertEqual((a.verdict, a.numbers), (b.verdict, b.numbers))



class Interface(unittest.TestCase):

    def test_returns_a_result_of_this_rule(self):
        for key, gen in (('piper', 'gen-v0'), ('franka_panda', 'gen-v2')):
            r = cheap_check(key, gen)
            self.assertIsInstance(r, RuleResult)
            self.assertEqual((r.rule, r.title), (RULE, TITLE))
            self.assertIn(r.verdict, VERDICTS)

    def test_no_plan_is_not_checked(self):
        d = stored_dump('yam')
        d['urdf_sha256'] = '0' * 64
        r = check(arm_of(d, 'yam'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, ['R4 no plan']))

    def test_one_flange_for_robot_and_device(self):
        # the corpus flange_from_tip is the URDF's own fixed transform from the tip link to
        # flange_link on every arm: the flange the targets use and the one the device carries
        with open(DEFAULT_CORPUS) as fh:
            arms = json.load(fh)['arms']
        for e in arms:
            u = Urdf(urdf_path_of(DEFAULT_CORPUS, e))
            f = e['flange_from_tip']
            T = compose(u.link_frame(e['tip_link'], {}),
                        (tuple(tuple(r) for r in f['rotation']), tuple(f['translation_mm'])))
            e_mm, e_deg = pose_error(T, u.link_frame(flange_link(u, e), {}))
            self.assertLess(e_mm, 1e-6, e['key'])
            self.assertLess(e_deg, 1e-6, e['key'])

    def test_fixtures_rebuild(self):
        for f in sorted(os.listdir(os.path.join(RULE_DIR, 'tests', 'fixtures'))):
            if f.endswith('.patch.json'):
                d = patched_dump(load_fixture(RULE_DIR, f))
                self.assertEqual(d['format'], 'exo-plan-dump/1', f)


if __name__ == '__main__':
    unittest.main()
