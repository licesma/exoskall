"""Rule 4 tests: one per CHECKLIST.md line (test_R4_NN_...), each a planted fault caught by its
reason code or by the number moving the right way, or a valid arm that must pass; then one test
per finding of the fix round's reviews (Codex EXO-673, Fable EXO-674, test_FR_...), and the
interface. Rule 4 samples and searches, so every test runs the CHEAP settings (check.py) or
one step alone. Lines that cannot be reproduced here say why (README "Checklist lines not
tested").
"""
import itertools
import json
import math
import os
import random
import shutil
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from checker.common.arm import DEFAULT_CORPUS, REPO, urdf_path_of
from checker.common.collision import Prim
from checker.common.flange import flange_link, tool_direction
from checker.common import model as M
from checker.common.model import collides, envelope_hits, pair_name
from checker.common.proxies import Part, face_point
from checker.common.results import FAIL, NOT_CHECKED, PASS, RuleResult, VERDICTS
from checker.common.robot_models import mesh_dir
from checker.common.testing import (arm_of, judged_against, load_fixture, patched_dump,
                                    stored_arm, stored_dump, urdf_with_limits)
from checker.common.transforms import (I3, add, compose, cross, dot, from_cols, mul, mv,
                                       rot_about_line, sub, unit, xf)
from checker.common.urdf import Urdf
from checker.rule4_coverage import RULE, TITLE, check
from checker.rule4_coverage.check import (CHEAP, GAVE_UP, JAMMED, NO_FREE_HOME, NO_MODULE,
                                          NO_PLAN, NO_ROBOT_MODEL, NO_TARGET, NOT_THIS_URDF,
                                          OUTSIDE_LIMITS, PASS_MARK, PLACEHOLDER, STORED, UNDER,
                                          EXTRA_MODULE, decide)
from checker.rule4_coverage.contacts import Contacts
from checker.rule4_coverage.covered import (BLOCKED, COLLIDING, COVERED, PROVEN, UNRESOLVED,
                                            Covered, Outcome)
from checker.rule4_coverage.device import Device, pose_error
from checker.rule4_coverage.estimate import Tally, estimate
from checker.rule4_coverage.information import tool_box
from checker.rule4_coverage.intervals import Interval
from checker.rule4_coverage.reach import (NEAREST_FREE, URDF_ZERO, FlangeReach, Roadmap,
                                          find_home, travel_from_home, witness_box)
from checker.rule4_coverage.search import WitnessSearch
from checker.rule4_coverage.targets import DISTRIBUTION, Batch, Robot, Target

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CHECK = sys.modules['checker.rule4_coverage.check']
_CHEAP = {}


def cheap_check(key, gen='gen-v0', meshes=False):
    """check(stored arm, CHEAP), computed once per arm for the tests that only read it."""
    if (key, gen, meshes) not in _CHEAP:
        kw = {'robot_meshes': mesh_dir(key)} if meshes else {}
        _CHEAP[(key, gen, meshes)] = check(stored_arm(key, gen, **kw), CHEAP)
    return _CHEAP[(key, gen, meshes)]


FROZEN = os.path.join(RULE_DIR, 'tests', 'fixtures', 'frozen_inputs')
FROZEN_URDF = {'arx_l5': 'arx_l5_L5.urdf', 'koch_v11': 'koch_v11_koch_follower.urdf'}


def frozen_arm(key):
    """The stored gen-v0 plan of `key` judged against the URDF and corpus entry it was made
    for, frozen in fixtures/frozen_inputs (ARX L5's placeholder limits were replaced in
    557a573, Koch v1.1's are next: the live corpus must not move these tests)."""
    return arm_of(stored_dump(key), key, urdf_path=os.path.join(FROZEN, FROZEN_URDF[key]),
                  corpus_path=os.path.join(FROZEN, 'corpus.json'))


def fixture_arm(name):
    fx = load_fixture(RULE_DIR, name)
    return arm_of(patched_dump(fx), fx['base']['arm'])


def steps(arm, s=CHEAP):
    """Steps 1 and 2 on one arm: device, robot, home, contacts."""
    device, robot = Device(arm), Robot(arm)
    contacts = Contacts(arm.model, s.resolution_mm, s.coarse_mm)
    return device, robot, find_home(device, robot, contacts, s), contacts


def measure(arm, s=CHEAP):
    """Step 3's parts on one arm: (device, robot, home, contacts, travel, search, Covered)."""
    device, robot, home, contacts = steps(arm, s)
    travel = travel_from_home(device, contacts, home)
    search = WitnessSearch(device, witness_box(travel, robot, home), robot.in_limits, s)
    roadmap = Roadmap(contacts, home, search.box, s.roadmap_tries)
    return device, robot, home, contacts, travel, search, Covered(device, search, contacts,
                                                                   roadmap, travel, s)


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


def plant_wall(arm, pin_body, fin_half_width=0.25, phi=20.0):
    """Fable EXO-716: a pin (cylinder r 1, 30 mm) on module A3's axis, 5 mm clear of every
    part, booked on `pin_body`, and a fin on body 1 where the pin passes at joint 2 = phi: with
    joint 2 alone they meet near phi at any joint 3."""
    m = arm.model
    a2, p2, a3, p3 = unit(m.axis[1]), m.points[1], unit(m.axis[2]), m.points[2]
    z0 = max(dot(sub(p.c, p3), a3) + p.r for p in m.parts) + 5.0
    u = unit(cross(a3, (0.3, 0.5, 0.8)))
    pin = Part('pin', pin_body, [Prim('cyl', (1.0, z0, z0 + 30.0), from_cols(u, cross(a3, u),
                                                                            a3), p3)], 2, 'strut')
    pin.sym_axis = 2
    c = xf(rot_about_line(m.axis[1], p2, math.radians(phi)), add(p3, mul(a3, z0 + 15.0)))
    rad = sub(c, p2)
    rad = unit(sub(rad, mul(a2, dot(rad, a2))))
    tang = unit(cross(a2, rad))
    m.add_part(pin)
    m.add_part(Part('fin', 1, [Prim('box', (6.0, fin_half_width, 8.0),
                                    from_cols(rad, tang, cross(rad, tang)), c)], 1, 'strut'))
    return arm


def urdf_edit(base, edit, name):
    """A scratch copy of a URDF with `edit(root)` applied; its path."""
    tree = ET.parse(base)
    edit(tree.getroot())
    path = os.path.join(tempfile.mkdtemp(prefix='checker_r4_'), name)
    tree.write(path)
    return path


def cut_of(travel, joint):
    return [c for c in travel.cuts if c['joint'] == joint]


class GenV5PrintedMaterial(unittest.TestCase):
    """R4-37 (EXO-965): the collision model draws what generator v5 prints, over the whole
    range: the buttress under a stator block's overhang (the stator's body), the pad ear over
    a link block's (the link's), a cup (the end link's second body) and a register boss
    standing on the face."""

    def test_R4_37_supports_cups_and_bosses_are_drawn_and_collide(self):
        arm = stored_arm('kuka_iiwa14', 'gen-v5')
        roles = dict((p.name, (p.role, p.body)) for p in arm.model.parts)
        self.assertEqual(roles['A1.buttress'], ('buttress', 0))   # the stator's body
        self.assertEqual(roles['link_A12.pad_ear'], ('pad_ear', 1))   # the rotor's
        self.assertEqual(roles['end_A7.pad_ear'], ('pad_ear', 7))
        self.assertEqual(stored_arm('so101', 'gen-v5').model.end_link['mount']['kind'], 'cup')
        self.assertIn('end_A5.cup', [p.name for p in stored_arm('so101', 'gen-v5').model.parts])
        boss = [p for p in stored_arm('unitree_z1', 'gen-v5').model.parts
                if p.name == 'end_A6.boss'][0]
        self.assertTrue(boss.register)
        # a planted solid on the next body where A1's buttress stands: a collision at home that
        # turning A1 carries away (the buttress turns with nothing but the base)
        bt = [p for p in arm.model.parts if p.name == 'A1.buttress'][0]
        arm.model.add_part(Part('planted.on_the_buttress', 1,
                                [Prim('box', (0.5, 0.5, 0.5), I3, bt.c)], 0, 'ribbon'))
        self.assertTrue(collides(arm.model, [0.0] * arm.model.n))
        hit = M.collision_at(arm.model, [0.0] * arm.model.n)
        self.assertIn('A1.buttress', hit.name)


class PlantedFaults(unittest.TestCase):
    """CHECKLIST "Planted faults and reproductions"."""

    def test_R4_01_link_through_its_stator_at_every_angle(self):
        # no collision-free shape near zero: the rule fails with the value 0
        d = stored_dump('piper')
        [L for L in d['links'] if L['name'] == 'link_34'][0]['section']['thickness'] = 40.0
        r = check(arm_of(d, 'piper'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [NO_FREE_HOME]))
        self.assertEqual(r.numbers['covered_share'], 0.0)
        self.assertTrue(r.numbers['home_in_collision'])
        self.assertIn('link_34', r.information['met_at_urdf_zero'])

    def test_R4_02_strut_through_a_link_at_zero_moves_home(self):
        # decision 9: home is the nearest collision-free shape; the strut pierces link_23 at
        # joint 2 = 0, the end of joint 2's range, so moving off it costs a sliver only
        r = check(add_strut(stored_arm('piper'), 0.0), CHEAP)
        i = r.information
        self.assertEqual(i['home_source'], NEAREST_FREE)
        self.assertIn('strut', i['met_at_urdf_zero'])
        self.assertGreater(i['home_moved_deg'], 0.0)
        self.assertEqual(r.verdict, PASS)

    def test_R4_03_strut_behind_a_blockage(self):
        arm = add_strut(stored_arm('piper'), 20.0)
        device, robot, home, contacts = steps(arm)
        self.assertEqual(home.source, URDF_ZERO)
        j2 = cut_of(travel_from_home(device, contacts, home), 'joint2')
        self.assertTrue(j2 and 'strut' in j2[0]['blocked_above'], j2)
        self.assertLess(j2[0]['reach_deg'][1], 20.0)
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER]))
        self.assertLess(r.numbers['covered_share'], 0.3)        # Fable: real 0.077, not 0.962
        self.assertTrue(any('strut' in k for k in r.information['lost_to_pairs']))

    def test_R4_04_plate_moved_into_a_link_at_home(self):
        r = check(fixture_arm('codex_plate_into_link_at_home.patch.json'), CHEAP)
        self.assertEqual(r.information['home_source'], NEAREST_FREE)
        self.assertIn('link_23.plate', r.information['met_at_urdf_zero'])
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER]))

    def test_R4_05_contact_between_sampling_angles_is_found(self):
        arm = fixture_arm('codex_contact_off_grid.patch.json')
        device, robot, home, contacts = steps(arm)
        for x in (4.0, 4.25):                           # scorer-3's 0.25 deg grid misses it
            self.assertIsNone(contacts.at([0.0, x, 0.0, 0.0, 0.0, 0.0]))
        self.assertIsNotNone(contacts.at([0.0, 4.132102, 0.0, 0.0, 0.0, 0.0]))
        j2 = cut_of(travel_from_home(device, contacts, home), 'joint2')
        self.assertEqual(j2[0]['blocked_above'], 'link_12.plate x link_23.plate')
        self.assertTrue(4.0 < j2[0]['reach_deg'][1] < 4.132102, j2)
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER]))

    def test_R4_06_clear_bore_is_no_contact(self):
        arm = fixture_arm('codex_clear_bore.patch.json')
        m = arm.model
        Ts = m.body_T([0.0] * m.n)
        hits = [(a.name, b.name) for i in range(m.n + 1) for j in range(i + 1, m.n + 1)
                for a, b, _h in m.pair_hits(i, j, Ts)
                if 'link_12' in a.name + b.name and 'link_34.ribbon' in a.name + b.name]
        self.assertEqual(hits, [])
        pair = Contacts(m, 0.01, 60.0).at([0.0] * m.n)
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
        pc = [p for p in m.parts if p.name == 'link_23.plate'][0].prims[0]
        solid = Prim('box', (0.5, 0.5, 0.5), PR, pc.c, erode=False)        # the probe works
        self.assertIn('link_23.plate', envelope_hits(m, solid, Ts[0], skip=set(), Ts=Ts))

    def test_R4_08_chain_that_cannot_move_its_tip(self):
        arm = fixture_arm('codex_empty_vertical_chain.patch.json')
        device, robot, home, _c = steps(arm)
        s = CHEAP._replace(device_samples=500)
        box = [iv.within(lim, h) for iv, lim, h in zip(device.stops, robot.limits, home.q)]
        search = WitnessSearch(device, box, robot.in_limits, s)
        b = robot.draw(random.Random(STORED.seed_targets), 12)
        found = sum(next(search.witnesses(t, random.Random(1)), None) is not None
                    for t in b.targets)
        self.assertLessEqual(found, 1)                      # scorer-2: 2000 of 2000
        # every axis on one line: the flange stays on one circle, so the certified reach
        # proves nearly every target not reachable from home: a FAIL with a value near 0
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER]))
        self.assertLessEqual(r.numbers['covered_share'], 0.05)
        self.assertGreaterEqual(r.numbers['targets_proven_not_covered'], r.numbers['targets'] - 1)

    def test_R4_09_same_angles_confirmed_by_forward_kinematics(self):
        arm = fixture_arm('codex_piper_axis_1000mm.patch.json')
        device, robot, home, _c = steps(arm)
        q = [90.0, 45.0, -80.0, 0.0, 0.0, 0.0]
        T = robot.flange_pose(q)
        same = [iv.fit(v) for v, iv in zip(q, device.stops)]
        self.assertNotIn(None, same)                           # the angles fit the stops ...
        self.assertFalse(device.confirms(same, T, 1.0, 0.5)[0])   # ... the pose does not
        box = [iv.within(lim, h) for iv, lim, h in zip(device.stops, robot.limits, home.q)]
        search = WitnessSearch(device, box, robot.in_limits, CHEAP._replace(device_samples=300))
        for w in search.witnesses(Target(q, T), random.Random(1)):
            self.assertTrue(device.confirms(w, T, 1.0, 0.5)[0])

    def test_R4_10_panda_target_ten_is_covered(self):
        arm = stored_arm('franka_panda')
        covered = measure(arm, STORED)[-1]
        robot = Robot(arm)
        rnd = random.Random(STORED.seed_targets)
        for _ in range(10):
            q = [rnd.uniform(lim.lo, lim.hi) for lim in robot.limits]
        o = covered(Target(q, robot.flange_pose(q)))
        self.assertEqual(o.status, COVERED, o)

    def test_R4_11_seven_joint_arms_search_deeper(self):
        arm = stored_arm('franka_panda')
        device, robot, home, _c = steps(arm)
        search = WitnessSearch(device, device.stops, robot.in_limits, CHEAP)
        q = [10.0, 20.0, 30.0, -60.0, 40.0, 90.0, 0.0]
        rounds = search._seed_rounds(Target(q, robot.flange_pose(q)), random.Random(1))
        self.assertEqual([len(s) for s, _i in rounds], [CHEAP.ik_seeds, 2 * CHEAP.ik_seeds2])
        self.assertEqual([i for _s, i in rounds], [CHEAP.ik_iters, CHEAP.ik_iters2])

    def test_seeds_are_the_nearest_flange_poses(self):
        # EXO-885: the device sample's seeds come from scipy's KDTree: the k returned are of the
        # NEAREST_OVERSAMPLE x k nearest flange positions, ranked by position plus rot_scale_mm
        # per rad, and confirmed by the device's own forward kinematics
        from checker.common.transforms import norm
        from checker.rule4_coverage.search import NEAREST_OVERSAMPLE
        arm = stored_arm('yam')
        device, robot, home, _c = steps(arm)
        s = CHEAP._replace(device_samples=400)
        search = WitnessSearch(device, device.stops, robot.in_limits, s)
        smp = search.sample
        q = [10.0, 40.0, 30.0, -20.0, 10.0, 5.0]
        T = robot.flange_pose(q)
        got = smp.nearest(T, 5)
        self.assertEqual(len(got), 5)
        dist = sorted((norm(sub(smp.shapes[i][1][1], T[1])), i) for i in range(len(smp.shapes)))
        self.assertTrue(set(got) <= set(i for _d, i in dist[:NEAREST_OVERSAMPLE * 5]))
        scores = [norm(sub(smp.shapes[i][1][1], T[1])) + s.rot_scale_mm * math.radians(
            pose_error((T[0], (0.0, 0.0, 0.0)), (smp.shapes[i][1][0], (0.0, 0.0, 0.0)))[1])
            for i in got]
        self.assertEqual(scores, sorted(scores))
        for i in got:
            qi, Ti = smp.shapes[i]
            self.assertLess(pose_error(Ti, device.flange_frame(qi))[0], 1e-9)

    def test_R4_12_arx_joint2_behind_a_blocked_band(self):
        arm = frozen_arm('arx_l5')
        device, robot, home, contacts = steps(arm)
        j2 = cut_of(travel_from_home(device, contacts, home), 'joint2')
        self.assertTrue(j2 and -16.0 < j2[0]['reach_deg'][0] < -14.0, j2)  # Fable: -139..-15
        self.assertIsNotNone(j2[0]['blocked_below'])

    def test_R4_13_placeholder_limits_are_not_checked(self):
        r = check(frozen_arm('koch_v11'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [PLACEHOLDER]))
        self.assertIsNotNone(r.numbers['covered_share'])          # the value is shown

    def test_R4_14_share_of_robot_shapes_inside_the_stops(self):
        base = stored_arm('yam').urdf_path
        path = urdf_with_limits({'joint5': (-2.5, 2.5)}, base)
        arm = arm_of(judged_against(stored_dump('yam'), path), 'yam', urdf_path=path)
        device, robot = Device(arm), Robot(arm)
        rnd = random.Random(1)
        n = 4000
        inside = sum(None not in [iv.fit(rnd.uniform(lim.lo, lim.hi))
                                  for iv, lim in zip(device.stops, robot.limits)]
                     for _ in range(n))
        self.assertAlmostEqual(inside / float(n), 180.0 / math.degrees(5.0), delta=0.03)

    def test_R4_15_contacts_inside_a_joint_range_lower_the_number(self):
        base = stored_arm('yam').urdf_path
        narrow = dict(('joint%d' % k, (-math.radians(5), math.radians(5))) for k in (1, 4, 5, 6))
        narrow.update({'joint2': (0.0, math.radians(5)), 'joint3': (0.0, math.radians(5))})
        path = urdf_with_limits(narrow, base, 'narrow.urdf')
        r = check(arm_of(judged_against(stored_dump('yam'), path), 'yam', urdf_path=path), CHEAP)
        self.assertEqual((r.verdict, r.numbers['covered_share']), (PASS, 1.0))
        path = urdf_with_limits(dict(narrow, joint5=(-math.radians(30), math.radians(5))), base,
                                'j5.urdf')
        r = check(arm_of(judged_against(stored_dump('yam'), path), 'yam', urdf_path=path), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER]))
        j5 = [c for c in r.information['joints_cut_off_from_home'] if c['joint'] == 'joint5']
        self.assertTrue(j5 and -30.0 <= j5[0]['reach_deg'][0] <= -10.0, j5)
        self.assertIn('link_45', j5[0]['blocked_below'])
        self.assertIn('link_56', j5[0]['blocked_below'])
        # module A2 pushed 30 mm toward A1: the stators meet at every shape
        d = stored_dump('yam')
        a1, a2 = [[m for m in d['modules'] if m['label'] == k][0] for k in ('A1', 'A2')]
        dv = [a1['t'][i] - a2['t'][i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in dv))
        a2['t'] = [a2['t'][i] + dv[i] * 30.0 / n for i in range(3)]
        path = urdf_with_limits(narrow, base, 'n2.urdf')
        r = check(arm_of(judged_against(d, path), 'yam', urdf_path=path), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [NO_FREE_HOME]))


class Validation(unittest.TestCase):
    """CHECKLIST "Validation numbers"."""

    def test_R4_16_named_contacts_agree_with_the_shared_collision_test(self):
        # the proxies were checked against exact solids by Fable (519 of 520; the solids are not
        # in the repository); rule 4 adds no proxy: its named contacts equal the shared test
        for arm in (frozen_arm('koch_v11'), stored_arm('franka_panda'), stored_arm('ur5e')):
            key, m = arm.key, arm.model
            c = Contacts(m, 0.01, 60.0)
            rnd = random.Random(16)
            for _ in range(15):
                q = [rnd.uniform(-170.0, 170.0) for _j in range(m.n)]
                self.assertEqual(c.at(q) is not None, collides(m, q), (key, q))

    def test_R4_17_yam_joint_blockages_where_the_solids_put_them(self):
        arm = stored_arm('yam')
        device, robot, home, contacts = steps(arm)
        travel = travel_from_home(device, contacts, home)
        j5 = cut_of(travel, 'joint5')                     # solids -11.25, Fable -11 to -12
        self.assertTrue(j5 and -11.5 < j5[0]['reach_deg'][0] < -11.0, travel.cuts)
        self.assertEqual(j5[0]['blocked_below'], 'link_45.plate x link_56.plate')
        # joint4 at zero meets a body two joints away at -17.0 (solids -17.0): not a cut of its
        # travel (joint 3 can take link_23 away) but a move from home certified blocked
        self.assertFalse(cut_of(travel, 'joint4'))
        self.assertIsNone(contacts.at([0.0, 0.0, 0.0, -16.5, 0.0, 0.0]))
        self.assertEqual(contacts.at([0.0, 0.0, 0.0, -17.0, 0.0, 0.0]),
                         'link_23.pad x link_45.ribbon')
        box = witness_box(travel, robot, home)
        roadmap = Roadmap(contacts, home, box, CHEAP.roadmap_tries)
        self.assertEqual(roadmap.connect([0.0, 0.0, 0.0, -40.0, 0.0, 0.0]),
                         (False, 'link_23.pad x link_45.ribbon'))

    def test_R4_18_robot_self_collision_removes_targets(self):
        robot = Robot(stored_arm('yam', robot_meshes=mesh_dir('yam')))
        self.assertTrue(robot.has_model)
        self.assertTrue(robot.partial_model)                   # the gripper mesh is not vendored
        b = robot.draw(random.Random(18), 300)
        self.assertTrue(0.04 < b.rejected / float(b.draws) < 0.14)   # Fable: 8.5 percent

    def test_R4_19_estimate_stops_when_the_interval_clears_the_mark(self):
        class Fake(object):
            def draw(self, rnd, n):
                return Batch([Target([rnd.random()], None) for _ in range(n)], 0, n)
        s = CHEAP._replace(batch=500, max_targets=4000)
        far = estimate(Fake(), lambda t: judge_p(t, 0.5), s, PASS_MARK)
        self.assertEqual(far.n, 500)                          # clear after one batch
        near = estimate(Fake(), lambda t: judge_p(t, 0.951), s, PASS_MARK)
        self.assertEqual(near.n, 4000)                        # too close: every batch
        lo, hi = near.interval(s.z)
        self.assertTrue(lo < near.share < hi and hi - lo < 0.02)

    def test_R4_20_gen_v2_plans_pass(self):
        r = cheap_check('franka_panda', 'gen-v2')
        self.assertEqual((r.verdict, r.numbers['covered_share']), (PASS, 1.0))
        r = cheap_check('yam', 'gen-v2', meshes=True)           # with YAM's own meshes
        self.assertEqual((r.verdict, r.numbers['covered_share']), (PASS, 1.0))


def judge_p(target, p):
    return Outcome(COVERED if target.q[0] < p else UNRESOLVED, None, None)


class Findings(unittest.TestCase):
    """CHECKLIST "Findings the rule must hold to"."""

    def test_R4_21_every_witness_is_confirmed_and_inside_the_limits(self):
        arm = stored_arm('yam')                     # joint6 has no stop: the free last joint
        device, robot, home, contacts, travel, search, _cov = measure(arm)
        b = robot.draw(random.Random(21), 8)
        n = 0
        for t in b.targets:
            for w in search.witnesses(t, random.Random(2)):
                self.assertTrue(device.confirms(w, t.T, 1.0, 0.5)[0])
                self.assertTrue(robot.in_limits(w), w)      # Fable EXO-718
                n += 1
        self.assertGreater(n, 0)

    def test_R4_22_a_home_in_collision_moves_to_the_nearest_free_shape(self):
        r = cheap_check('unitree_z1')                       # Z1: clashes at URDF zero
        i, n = r.information, r.numbers
        self.assertEqual(i['home_source'], NEAREST_FREE)
        self.assertIn(i['met_at_urdf_zero'], i['touching_at_urdf_zero'])
        self.assertTrue(0.0 < n['home_moved_deg'] <= CHEAP.home_max_deg)
        self.assertTrue(0.0 < n['home_moved_max_deg'] <= n['home_moved_deg'])
        self.assertTrue(i['home_note'].startswith('HOME MOVED'), i['home_note'])
        for pair in i['touching_at_urdf_zero']:
            self.assertIn(pair, i['home_note'])
        self.assertGreater(n['covered_share'], 0.5)              # Fable: 0.875 from there
        self.assertEqual(cheap_check('piper').numbers['home_moved_deg'], 0.0)

    def test_R4_23_the_target_population_is_stated(self):
        robot = Robot(stored_arm('sawyer'))
        self.assertIn('primitive', robot.collision_source)
        self.assertGreater(robot.draw(random.Random(23), 150).rejected, 0)   # Sawyer: 214/2000
        r = cheap_check('piper')
        self.assertEqual(r.information['target_distribution'], DISTRIBUTION)
        self.assertIn('needs robot meshes', r.information['robot_collision_model'])

    def test_R4_24_full_turn_joints_and_other_branches(self):
        arm = stored_arm('ur5e')
        device, robot, home, _c = steps(arm)
        iv = device.stops[0]
        q = [iv.hi - 30.0 - 360.0, -90.0, 60.0, -60.0, 90.0, 20.0]      # a turn away
        same = [s.fit(v) for v, s in zip(q, device.stops)]
        self.assertAlmostEqual(same[0], iv.hi - 30.0)
        self.assertTrue(device.confirms(same, robot.flange_pose(q), 1.0, 0.5)[0])
        q = [iv.hi + 10.0, -90.0, 60.0, -60.0, 90.0, 20.0]              # in the dead wedge
        self.assertIsNone(iv.fit(q[0]))
        box = [s.within(lim, h) for s, lim, h in zip(device.stops, robot.limits, home.q)]
        search = WitnessSearch(device, box, robot.in_limits, CHEAP)
        w = next(search.witnesses(Target(q, robot.flange_pose(q)), random.Random(3)), None)
        self.assertIsNotNone(w, 'another branch reaches it')
        self.assertTrue(iv.lo <= w[0] <= iv.hi)

    def test_R4_25_tool_box_share_is_information(self):
        r = cheap_check('franka_panda', 'gen-v2')
        tb = r.information['C_pose_cf_tool_box']
        self.assertTrue(0.0 < tb <= r.numbers['covered_share'])    # Fable: not always 0
        self.assertNotIn('C_pose_cf_tool_box', r.numbers)

    def test_R4_27_pads_grown_into_the_arm_at_rest_fail(self):
        d = stored_dump('ur5e')
        for L in d['links'][:2]:
            L['pad']['r'] = 100.0
        r = check(arm_of(d, 'ur5e'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [NO_FREE_HOME]))
        self.assertIn('link_23.pad', r.information['met_at_urdf_zero'])

    def test_R4_28_contact_at_rest_everywhere_fails_with_zero(self):
        d = stored_dump('franka_panda', 'gen-v2')
        d['links'][4]['section']['thickness'] = 60.0
        r = check(arm_of(d, 'franka_panda'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [NO_FREE_HOME]))
        self.assertEqual(r.numbers['covered_share'], 0.0)

    def test_R4_30_whole_arm_shapes_are_tested(self):
        # a 4 mm probe on the base where a box of link_45's ribbon passes only with joints 2,
        # 3 and 4 moved together: the whole-arm shape meets it, no part of the move does, and
        # the target at that shape is not covered by it (Fable EXO-719 M09)
        arm = stored_arm('yam')
        m = arm.model
        q = [0.0, 60.0, 60.0, 30.0, 0.0, 0.0]
        part = [p for p in m.parts if p.name == 'link_45.ribbon'][0]
        Ts = m.body_T([math.radians(v) for v in q])
        at = xf(Ts[part.body], part.prims[len(part.prims) // 2].c)
        m.add_part(Part('probe', 0, [Prim('box', (2.0, 2.0, 2.0), I3, at)], 0, 'probe'))
        c = Contacts(m, 0.01, 60.0)
        self.assertEqual(c.at(q), pair_name(part, Part('probe', 0, [])))
        for r in (0, 1, 2):
            for sub_ in itertools.combinations((1, 2, 3), r):
                self.assertIsNone(c.at([q[k] if k in sub_ else 0.0 for k in range(6)]), sub_)
        robot = Robot(arm)
        o = measure(arm)[-1](Target(q, robot.flange_pose(q)))
        self.assertEqual((o.status, o.lost_to), (COLLIDING, 'link_45.ribbon x probe'))

    def test_R4_31_stop_only_bound_on_the_measures_targets(self):
        r = cheap_check('yam')
        b = r.information['stop_only_bound']
        self.assertEqual(b['targets'], r.numbers['targets'])
        self.assertGreaterEqual(b['value'], r.numbers['covered_share'])
        self.assertGreater(b['value'], r.numbers['covered_share'])   # YAM loses to contacts

    def test_R4_32_a_joint_without_travel_fails_with_zero(self):
        d = stored_dump('piper')
        [L for L in d['links'] if L['name'] == 'link_23'][0]['stop_block']['half_deg'] = 179.0
        r = check(arm_of(d, 'piper'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [JAMMED]))
        self.assertEqual(r.numbers['covered_share'], 0.0)
        self.assertNotIn('95', r.reasons[0].text)

    def test_R4_34_stop_solids_overlapping_at_every_angle_jam(self):
        # Codex EXO-877 item 4 (st_jam_both.py): the round 4 iiwa's A2 link stop widened to 350
        # deg and r 22.04: it engages 0.99 mm (rules 2 and 3 fail it) and its solid overlaps
        # the joint stop at every angle; rule 4 counted a free joint and passed 24 of 24
        def edited(**sb):
            d = stored_dump('kuka_iiwa14', 'round-4')
            d['links'][1]['stop_block'].update(sb)
            return arm_of(d, 'kuka_iiwa14', robot_meshes=mesh_dir('kuka_iiwa14'))
        arm = edited(half_deg=175.0, r_out=22.04)
        row = arm.stops()[1]
        self.assertEqual(row['travel_state'], 'not engaged')
        self.assertTrue(row['solids_overlap_all_round'])
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [JAMMED]))
        self.assertEqual(r.numbers['covered_share'], 0.0)
        self.assertIn('0.990 mm radially', r.reasons[0].text)
        # overlapping under the engagement, with a free arc: the joint turns only within it
        arm = edited(r_out=21.5)                                   # 0.45 mm radially
        row = arm.stops()[1]
        self.assertEqual((row['travel_state'], row['solids_meet']), ('not engaged', True))
        iv = Device(arm).stops[1]
        self.assertFalse(iv.free)
        self.assertEqual([iv.lo, iv.hi], row['contacts_deg'])
        arm = edited(r_out=21.1)                                   # 0.05 mm: under the 0.1 mm
        self.assertFalse(arm.stops()[1]['solids_meet'])            # collision tolerance
        self.assertTrue(Device(arm).stops[1].free)

    def test_R4_35_a_model_with_no_pair_to_test_is_no_model(self):
        # Codex EXO-877 item 7 (partial.py): SO-101 meshes on two adjacent chain links (zero
        # eligible pairs) counted as a partial model, so 10 colliding targets decided a FAIL;
        # the same tally without a model is NOT CHECKED
        from checker.common.robot_collision import LINK_FILES, chain_links
        d = tempfile.mkdtemp(prefix='r4_pairless_')
        self.addCleanup(shutil.rmtree, d)
        arm = stored_arm('so101', robot_meshes=d)
        chain = chain_links(arm.urdf, arm.entry)
        stl = sorted(f for f in os.listdir(mesh_dir('so101')) if f.endswith('.stl'))[0]
        shutil.copy(os.path.join(mesh_dir('so101'), stl), os.path.join(d, 'p.stl'))
        with open(os.path.join(d, LINK_FILES), 'w') as fh:
            json.dump(dict((ln, ['p.stl']) for ln in chain[:2]), fh)
        robot = Robot(arm)
        self.assertFalse(robot.has_model)
        self.assertIn('no pair of links it can test', robot.collision_source)
        t = Tally()
        for k in range(100):
            t.add(Target([0.0], None), Outcome(COVERED if k < 90 else COLLIDING, None, None))
        r = decide(arm, robot, t, CHEAP)
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [NO_ROBOT_MODEL]))

    def test_R4_36_a_moved_home_is_a_pose_the_robot_can_take(self):
        # Codex EXO-877 item 8 (home_robot.py): gen-v3 Panda's home moved 38.86 deg off a
        # contact to a shape its own collision model rejects, and passed 24 of 24 from there
        from checker.rule4_coverage.reach import find_home, robot_can_take
        from types import SimpleNamespace
        with open(os.path.join(REPO, 'scores', 'gen-v3__criteria-v0__scorer-3', 'dumps',
                               'franka_panda.plan.json')) as fh:
            arm = arm_of(json.load(fh), 'franka_panda')
        device, robot = Device(arm), Robot(arm)
        contacts = Contacts(arm.model, CHEAP.resolution_mm, CHEAP.coarse_mm)
        first = find_home(device, robot, contacts, CHEAP)
        self.assertEqual(first.source, NEAREST_FREE)
        self.assertAlmostEqual(first.moved_deg, 38.86, places=2)

        def at(q, p):
            return max(abs(a - b) for a, b in zip(q, p)) < 1e-9
        robot.collision = SimpleNamespace(collides=lambda q: at(q, first.q))
        self.assertFalse(robot_can_take(robot, first.q))
        moved = find_home(device, robot, contacts, CHEAP)
        self.assertEqual(moved.source, NEAREST_FREE)
        self.assertFalse(at(moved.q, first.q))
        self.assertTrue(robot_can_take(robot, moved.q))
        self.assertIsNone(contacts.at(moved.q))
        robot.collision = SimpleNamespace(collides=lambda q: True)    # the robot takes none
        none = find_home(device, robot, contacts, CHEAP)
        self.assertIsNone(none.q)
        self.assertIn('poses the robot cannot take', none.why)

    def test_R4_33_planner_claims_and_rule_1_are_not_read(self):
        a = cheap_check('piper')
        d = stored_dump('piper')                 # (its status is the adapter's run record, not
        d['planner_coverage'] = 0.0                # a claim: one that is no plan is NOT CHECKED)
        d['failures'] = ['every link refused']
        b = check(arm_of(d, 'piper'), CHEAP)
        self.assertEqual((a.verdict, a.numbers), (b.verdict, b.numbers))


class FixRound(unittest.TestCase):
    """Every finding of the fix round's reviews (Codex EXO-673, Fable EXO-674 to 722)."""

    def test_FR_01_thin_wall_between_bodies_that_are_not_neighbours(self):
        # Fable EXO-716: the pin booked on body 3 (not body 1's neighbour) was stepped over by
        # the 5 deg move sampling: PASS 0.979; booked on body 2, FAIL 0.125. Both FAIL now.
        for body in (3, 2):
            r = check(plant_wall(stored_arm('piper'), body), CHEAP)
            self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER]), body)
            self.assertLess(r.numbers['covered_share'], 0.3, body)
            self.assertIn('fin x pin', r.information['lost_to_pairs'], body)

    def test_FR_02_moves_from_home_are_tested(self):
        # Fable EXO-719 M06: a thick wall (30 mm fin) on non-neighbour bodies; if moves from
        # home were not tested every target behind it would count
        arm = plant_wall(stored_arm('piper'), 3, fin_half_width=15.0)
        covered = measure(arm)[-1]
        covered.roadmap.connect = lambda q: (True, None)        # the mutant
        robot = Robot(arm)
        q = [0.0, 60.0, 0.0, 0.0, 0.0, 0.0]
        t = Target(q, robot.flange_pose(q))
        self.assertEqual(covered(t).status, COVERED)
        self.assertEqual(measure(arm)[-1](t).status, BLOCKED)    # the rule

    def test_FR_03_two_spheres_meeting_at_one_angle(self):
        # Codex EXO-673 #1: 0.2 mm spheres on bodies 1 and 3 meeting only at joint 2 =
        # 1.234567 deg, every other joint held: PASS 24/24 at a92bce6; at most 1 reachable
        deg = 0.01
        lim = dict(('joint%d' % i, (math.radians(-deg), math.radians(deg))) for i in range(1, 7))
        lim['joint2'] = (0.0, math.radians(20.0))

        def limits(root):
            for e in root.findall('joint'):
                if e.get('name') in lim:
                    e.find('limit').attrib.update(lower=repr(lim[e.get('name')][0]),
                                                  upper=repr(lim[e.get('name')][1]))
        path = urdf_edit(stored_arm('piper').urdf_path, limits, 'thin.urdf')
        d = judged_against(stored_dump('piper'), path)
        for i in (0, 2, 3, 4):
            d['links'][i]['stop_block'].update(centre_deg=348.00225, half_deg=172.5 - deg)
        arm = arm_of(d, 'piper', urdf_path=path)
        m = arm.model
        moving = add(m.points[2], mul(m.axis[2], 1500.0))
        fixed = xf(rot_about_line(m.axis[1], m.points[1], math.radians(1.234567)), moving)
        for name, body, pt in (('fixed', 1, fixed), ('moving', 3, moving)):
            m.add_part(Part(name, body, [Prim('sphere', (0.2,), I3, pt)], role='probe'))
        c = Contacts(m, 0.01, 60.0)
        self.assertEqual(c.on_path([0.0] * 6, [0.0, 10.0, 0.0, 0.0, 0.0, 0.0]),
                         'fixed x moving')
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (FAIL, [UNDER]))
        self.assertLessEqual(r.numbers['targets_covered'], 1)

    def test_FR_04_the_arc_sag_is_in_the_swept_volume(self):
        # Fable EXO-719 M20 (sag.py): plates on bodies 1 and 2, 500 mm from joint 2's axis, the
        # fixed one 0.05 mm outside the mover's radius at 2.5 deg: only the arc meets it
        arm = stored_arm('piper')
        m = arm.model
        a2, p2 = unit(m.axis[1]), m.points[1]
        z = max(dot(sub(p.c, p2), a2) + p.r for p in m.parts) + 20.0
        e0 = sub(m.points[2], p2)
        e0 = unit(sub(e0, mul(a2, dot(e0, a2))))
        o = add(p2, mul(a2, z))

        def at(theta, r):
            T = rot_about_line(m.axis[1], p2, math.radians(theta))
            er = unit(sub(xf(T, add(o, e0)), o))
            return add(o, mul(er, r)), er
        c, er = at(0.0, 500.0)
        m.add_part(Part('mover', 2, [Prim('box', (0.25, 0.25, 5.0),
                                          from_cols(er, cross(a2, er), a2), c)], 1, 'strut'))
        c, er = at(2.5, 500.55)
        m.add_part(Part('lip', 1, [Prim('box', (0.5, 0.25, 5.0),
                                        from_cols(er, cross(a2, er), a2), c)], 1, 'strut'))
        contacts = Contacts(m, 0.01, 60.0)
        self.assertIsNone(contacts.at([0.0] * 6))
        for x in (2.0, 3.0):
            self.assertIsNone(contacts.at([0.0, x, 0.0, 0.0, 0.0, 0.0]))
        hit = contacts.turning(1, [0.0] * 6, 10.0)
        self.assertTrue(hit and 2.3 < hit[1] < 2.6 and hit[2] == 'lip x mover', hit)

    def test_FR_19_the_sag_of_a_move_of_several_joints(self):
        # EXO-893 K406: no sag on moves of several joints survived (FR_04 holds one joint's arc
        # only): FR_04's lip on the base body, the mover on body 2, joints 1 and 2 moving
        arm = stored_arm('piper')
        m = arm.model
        a2, p2 = unit(m.axis[1]), m.points[1]
        z = max(dot(sub(p.c, p2), a2) + p.r for p in m.parts) + 20.0
        e0 = sub(m.points[2], p2)
        e0 = unit(sub(e0, mul(a2, dot(e0, a2))))
        o = add(p2, mul(a2, z))

        def at(theta, r):
            T = rot_about_line(m.axis[1], p2, math.radians(theta))
            er = unit(sub(xf(T, add(o, e0)), o))
            return add(o, mul(er, r)), er
        c, er = at(0.0, 500.0)
        m.add_part(Part('mover', 2, [Prim('box', (0.25, 0.25, 5.0),
                                          from_cols(er, cross(a2, er), a2), c)], 1, 'strut'))
        c, er = at(2.5, 500.55)
        m.add_part(Part('lip', 0, [Prim('box', (0.5, 0.25, 5.0),
                                        from_cols(er, cross(a2, er), a2), c)], 0, 'strut'))
        contacts = Contacts(m, 0.01, 60.0)
        move = [0.001, 5.0, 0.0, 0.0, 0.0, 0.0]
        self.assertIsNone(contacts.at([0.0] * 6))
        self.assertIsNone(contacts.at(move))
        self.assertEqual(contacts.on_path([0.0] * 6, move), 'lip x mover')

    def test_FR_05_home_inside_the_urdf_limits(self):
        # Fable EXO-719 M19: Panda joint 4 [-176, -4] and FR3 joints 4 and 6 exclude zero
        for key, joints in (('franka_panda', (3,)), ('franka_fr3', (3, 5))):
            device, robot, home, _c = steps(stored_arm(key))
            for k in joints:
                self.assertIsNotNone(robot.limits[k].fit(home.q[k]), (key, k, home.q))
                self.assertTrue(any(m['joint'] == robot.names[k] for m in home.moved))
        # the stop wider than the limits near zero: Panda joint 4's URDF limit moved to -10 deg
        # while its stop still turns to -4: home is -10, not the stop's -4
        path = urdf_with_limits({'panda_joint4': (math.radians(-176.0), math.radians(-10.0))},
                                stored_arm('franka_panda').urdf_path, 'j4.urdf')
        arm = arm_of(judged_against(stored_dump('franka_panda'), path), 'franka_panda',
                     urdf_path=path)
        home = steps(arm)[2]
        self.assertAlmostEqual(home.q[3], -10.0, places=6)

    def test_FR_06_targets_over_one_turn_and_the_device_sample_inside_the_limits(self):
        # Fable EXO-719 M13 and M26: a joint over a turn is drawn over one turn; the device
        # sample (the IK seeds) lies inside the URDF limits (YAM joint6 has no stop)
        robot = Robot(stored_arm('ur5e'))
        self.assertTrue(all(b - a <= 360.0 + 1e-9 for a, b in robot.draw_box))
        self.assertTrue(any(lim.hi - lim.lo > 360.0 for lim in robot.limits))
        search = measure(stored_arm('yam'))[5]
        robot = Robot(stored_arm('yam'))
        self.assertTrue(all(robot.in_limits(q) for q, _T in search.sample.shapes))

    def test_FR_07_one_measured_axis_sign(self):
        # Codex EXO-673 #2: the declared axis_sign negated, geometry unchanged: still PASS;
        # the stop then reflected to match the false sign: its travel misses the limits
        d = stored_dump('franka_panda', 'gen-v2')
        d['modules'][3]['axis_sign'] *= -1
        r = check(arm_of(d, 'franka_panda'), CHEAP)
        self.assertEqual(r.verdict, PASS)
        arm0 = arm_of(stored_dump('franka_panda', 'gen-v2'), 'franka_panda')
        js = arm0.stops()[3]['joint_stop']                  # module A4's own joint stop
        st = d['links'][3]['stop_block']
        st['centre_deg'] = (js['hi_deg'] + js['lo_deg'] - st['centre_deg']) % 360.0
        r = check(arm_of(d, 'franka_panda'), CHEAP)
        self.assertEqual((r.verdict, r.codes, r.numbers['covered_share']),
                         (FAIL, [OUTSIDE_LIMITS], 0.0))

    def test_FR_08_no_false_jam(self):
        # Codex EXO-673 #3: a stop block 3 m along the axis holds nothing (the joint turns,
        # its solid kept); a narrow stop's travel is found without a planner window
        d = stored_dump('franka_panda', 'gen-v2')
        d['end_link']['stop_block'].update(half_deg=179.0, z=[3000.0, 3002.0])
        r = check(arm_of(d, 'franka_panda'), CHEAP)
        self.assertEqual(r.verdict, PASS)
        d = stored_dump('franka_panda', 'gen-v2')
        d['end_link']['stop_block'].update(centre_deg=168.00225, half_deg=0.5)
        r = check(arm_of(d, 'franka_panda'), CHEAP)
        self.assertEqual(r.verdict, PASS)                   # turning the long way round

    def test_FR_09_an_empty_target_population_is_not_checked(self):
        # Codex EXO-673 #4: every draw rejected by a robot model of 10 m spheres
        def spheres(root):
            for link in root.findall('link'):
                for node in link.findall('collision'):
                    link.remove(node)
                g = ET.SubElement(ET.SubElement(link, 'collision'), 'geometry')
                ET.SubElement(g, 'sphere', radius='10')
        path = urdf_edit(stored_arm('franka_panda', 'gen-v2').urdf_path, spheres, 'big.urdf')
        arm = arm_of(judged_against(stored_dump('franka_panda', 'gen-v2'), path),
                     'franka_panda', urdf_path=path)
        r = check(arm, CHEAP)
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [NO_TARGET]))

    def test_FR_10_information_never_blocks_the_verdict(self):
        # Codex EXO-673 #5: a zero-width URDF limit raised in C_conf's closed form
        path = urdf_with_limits({'panda_joint1': (0.0, 0.0)},
                                stored_arm('franka_panda', 'gen-v2').urdf_path, 'zero.urdf')
        arm = arm_of(judged_against(stored_dump('franka_panda', 'gen-v2'), path),
                     'franka_panda', urdf_path=path)
        r = check(arm, CHEAP)
        self.assertEqual(r.verdict, PASS)
        self.assertNotIn('information_error', r.information)
        self.assertEqual(Interval(-10.0, 10.0, False).share_of(0.0, 0.0), 1.0)
        # an information step that raises is reported, the verdict kept
        saved = CHECK.report
        CHECK.report = lambda *a: 1 / 0
        try:
            r2 = check(arm, CHEAP)
        finally:
            CHECK.report = saved
        self.assertEqual((r2.verdict, r2.numbers), (r.verdict, r.numbers))
        self.assertIn('ZeroDivisionError', r2.information['information_error'])

    def test_FR_11_placeholder_from_the_corpus_flag_only(self):
        # Codex EXO-673 #5: the word in a note changed PASS into NOT CHECKED
        arm = arm_of(stored_dump('franka_panda', 'gen-v2'), 'franka_panda')
        arm.entry['notes'] = ['The prior placeholder mesh has been replaced. All joint limits '
                              'are measured.']
        self.assertEqual(check(arm, CHEAP).verdict, PASS)

    def test_FR_12_module_counts_are_named_states(self):
        # Codex EXO-673, Fable EXO-674: a missing module raised IndexError
        d = stored_dump('franka_panda', 'gen-v2')
        d['modules'].pop()
        r = check(arm_of(d, 'franka_panda'), CHEAP)
        self.assertEqual((r.verdict, r.codes, r.numbers['covered_share']),
                         (FAIL, [NO_MODULE], 0.0))
        d = stored_dump('franka_panda', 'gen-v2')
        d['modules'].append(dict(d['modules'][-1]))
        r = check(arm_of(d, 'franka_panda'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [EXTRA_MODULE]))

    def test_FR_13_give_ups_and_a_missing_robot_model_do_not_fail(self):
        # decision 7: FAIL only when the losses with a named cause alone keep it under 0.95
        class R(object):
            def __init__(self, has):
                self.has_model, self.collision_source = has, 'test'
        arm = stored_arm('piper')
        arm.entry = dict(arm.entry, limits_placeholder=False)

        def tally(**k):
            t = Tally()
            for status, n in k.items():
                for _ in range(n):
                    t.add(Target([0.0], None), Outcome(status, None, None))
            return t
        cases = ((dict(covered=90, unresolved=10), True, NOT_CHECKED, [GAVE_UP]),
                 (dict(covered=90, blocked=6, unresolved=4), True, FAIL, [UNDER]),
                 (dict(covered=90, colliding=10), False, NOT_CHECKED, [NO_ROBOT_MODEL]),
                 (dict(covered=90, colliding=10), True, FAIL, [UNDER]),
                 (dict(covered=90, proven=10), False, FAIL, [UNDER]),
                 (dict(covered=19, blocked=1), True, PASS, []),          # 19 of 20: the mark
                 (dict(covered=18, blocked=1, unresolved=1), True, NOT_CHECKED, [GAVE_UP]))
        for counts, has, verdict, codes in cases:
            r = decide(arm, R(has), tally(**counts), CHEAP)
            self.assertEqual((r.verdict, r.codes), (verdict, codes), (counts, has))

    def test_FR_14_the_tool_box_is_its_stated_size(self):
        # Codex EXO-673: a 1 x 1 x 1 mm tool box survived the tests; a probe in the outer part
        # of the 60 x 80 x 100 box is met by it and missed by a 1 mm box
        arm = stored_arm('franka_panda', 'gen-v2')
        m, device = arm.model, Device(arm)
        td, _d = tool_direction(arm.urdf, arm.entry, m)
        out = add(device.T_flange_home[1], mul(td, 95.0))
        m.add_part(Part('probe', 0, [Prim('sphere', (1.0,), I3, out)], 0, 'probe'))
        Ts = m.body_T([0.0] * m.n)
        big = tool_box(arm, device, CHEAP)
        small = tool_box(arm, device, CHEAP._replace(tool_box_mm=(1.0, 1.0, 1.0)))
        self.assertIn('probe', envelope_hits(m, big, Ts[-1], skip=set(), Ts=Ts))
        self.assertNotIn('probe', envelope_hits(m, small, Ts[-1], skip=set(), Ts=Ts))

    def test_FR_15_task_region_is_tagged_information(self):
        # decision 10: C_task from the targets already drawn, no new search
        r = cheap_check('franka_panda', 'gen-v2')
        i = r.information
        self.assertLessEqual(i['C_task_targets'], r.numbers['targets'])
        self.assertTrue(i['C_task'] is None or 0.0 <= i['C_task'] <= 1.0)
        self.assertNotIn('C_task', r.numbers)

    def test_FR_17_the_certified_reach_never_excludes_a_reachable_pose(self):
        # coordinator, 2026-12-01: a target outside the flange's certified reach is a proven
        # loss; the bound must hold for every shape of the box (random shapes, three arms)
        for key, gen in (('piper', 'gen-v0'), ('ur5e', 'gen-v0'), ('franka_panda', 'gen-v2')):
            device, robot, home, contacts = steps(stored_arm(key, gen))
            box = witness_box(travel_from_home(device, contacts, home), robot, home)
            reach = FlangeReach(device, box)
            rnd = random.Random(17)
            for _ in range(300):
                q = [rnd.uniform(iv.lo, iv.hi) for iv in box]
                self.assertIsNone(reach.excludes(device.flange_pose(q)[1], 0.0, 0.0), (key, q))
        # and it is tight where the chain is degenerate: one circle for the stuck chain
        arm = fixture_arm('codex_empty_vertical_chain.patch.json')
        device, robot, home, contacts = steps(arm)
        reach = FlangeReach(device, witness_box(travel_from_home(device, contacts, home), robot,
                                                home))
        T0 = device.T_flange_home
        rho = math.hypot(T0[1][0], T0[1][1])
        self.assertAlmostEqual(reach.radius_mm, rho, places=6)

    def test_FR_18_each_module_its_own_joint_stop(self):
        # EXO-736: the joint stop is a per-module block (round 4 iiwa: 15 and 60 deg); the
        # device's travel is the shared row's, measured against the module's own block
        arm = stored_arm('kuka_iiwa14', 'round-4')
        device = Device(arm)
        widths = {}
        for k, row in enumerate(arm.stops()):
            js, sb = row['joint_stop'], row['stop_block']
            self.assertEqual(row['travel_state'], 'held', row['joint'])
            self.assertEqual([device.stops[k].lo, device.stops[k].hi], row['held_travel_deg'])
            arc = js['hi_deg'] - js['lo_deg']
            self.assertAlmostEqual(device.stops[k].hi - device.stops[k].lo,
                                   360.0 - arc - 2.0 * sb['half_deg'], places=6)
            widths[round(arc, 6)] = True
        self.assertEqual(sorted(widths), [15.0, 60.0])

    def test_FR_16_attribution_names_the_cut_the_shape_lies_beyond(self):
        # Codex EXO-673: a shape below a cut got the upper pair when both ends were blocked
        from checker.rule4_coverage.reach import Travel, beyond_a_cut
        from types import SimpleNamespace
        iv = Interval(-10.0, 10.0, False)
        dev = SimpleNamespace(names=['j'], stops=[Interval(-90.0, 90.0, False)],
                              confirms=lambda q, T, a, b: (True, 0.0, 0.0))
        travel = Travel([iv], [{'joint': 'j', 'blocked_above': 'up', 'blocked_below': 'down'}])
        t = Target([-40.0], None)
        self.assertEqual(beyond_a_cut(dev, travel, [iv], t, 1.0, 0.5), 'down')
        self.assertEqual(beyond_a_cut(dev, travel, [iv], Target([40.0], None), 1.0, 0.5), 'up')


class Interface(unittest.TestCase):

    def test_returns_a_result_of_this_rule(self):
        for key, gen in (('piper', 'gen-v0'), ('franka_panda', 'gen-v2')):
            r = cheap_check(key, gen)
            self.assertIsInstance(r, RuleResult)
            self.assertEqual((r.rule, r.title), (RULE, TITLE))
            self.assertIn(r.verdict, VERDICTS)
            self.assertEqual(sorted(r.numbers), sorted(CHECK.NUMBERS))

    def test_no_plan_and_another_urdf_are_not_checked(self):
        d = stored_dump('yam')
        d['urdf_sha256'] = '0' * 64
        r = check(arm_of(d, 'yam'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [NOT_THIS_URDF]))
        d = stored_dump('yam')
        d['modules'] = []
        r = check(arm_of(d, 'yam'), CHEAP)
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [NO_PLAN]))

    def test_settings_built_by_name(self):
        self.assertEqual(STORED.batch, CHECK.BATCH_TARGETS)
        self.assertEqual(STORED.max_targets, CHECK.MAX_TARGETS)
        self.assertEqual(STORED.ik_seeds2, CHECK.IK_SEEDS_DEEP)
        self.assertEqual(STORED.cf_tries, CHECK.WITNESS_TRIES)
        self.assertEqual(STORED.seed_targets, CHECK.SEED_TARGETS)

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

    def test_frozen_inputs_are_the_ones_the_plans_were_made_for(self):
        for key in FROZEN_URDF:
            arm = frozen_arm(key)
            self.assertEqual(arm.urdf_identity, 'matches', key)
            self.assertTrue(arm.entry['limits_placeholder'], key)

    def test_fixtures_rebuild(self):
        for f in sorted(os.listdir(os.path.join(RULE_DIR, 'tests', 'fixtures'))):
            if f.endswith('.patch.json'):
                d = patched_dump(load_fixture(RULE_DIR, f))
                self.assertEqual(d['format'], 'exo-plan-dump/1', f)


if __name__ == '__main__':
    unittest.main()
