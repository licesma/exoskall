"""Rule 3 tests: one per CHECKLIST.md line (test_R3_NN_...), planted faults asserted by reason
code and valid arms that must pass, on the stored dumps (checker.common.testing) and the
fixture patches in fixtures/. 3b is sampled small here (R3B_TEST_SAMPLES); the full count runs
in checker/parity.py against the stored scorer-3 cards.
"""
import math
import os
import unittest

from checker.common.results import FAIL, PASS, RuleResult, VERDICTS
from checker.common.robot_models import mesh_dir
from checker.common.testing import (arm_of, forget_urdf_hash, load_fixture, patched_dump,
                                    stored_arm, stored_dump, urdf_with_limits)
from checker.common.arm import DEFAULT_CORPUS, corpus_entry, urdf_path_of
from checker.rule3_no_extra_reach import RULE, TITLE, check
from checker.rule3_no_extra_reach.check import (NO_PLAN, NO_STOP, NO_STOP_LAST, NO_TRAVEL,
                                                NOT_ENGAGED, OVERTRAVEL, OVERTRAVEL_TOL_DEG,
                                                REASONS)

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
R3B_TEST_SAMPLES = 40
YAM_R3B_SAMPLES = 80          # gen-v2 YAM: the seeded stream's first robot hit is draw 79
YAM_URDF = urdf_path_of(DEFAULT_CORPUS, corpus_entry(DEFAULT_CORPUS, 'yam'))
# Codex EXO-596 robot_witness.log: YAM's base meets link4 here, the device clears it
YAM_ROBOT_ONLY_POSE_DEG = (-77.155, 136.863, 4.917, 13.400, -14.639, -6.728)


def judge(arm, samples=0):
    """Rule 3 on an arm, 3b drawn `samples` times (none by default: 3a tests)."""
    return check(arm, r3b_samples=samples)


def fixture(name):
    """The arm of a fixture patch (its stored dump with the audit's edit)."""
    fx = load_fixture(RULE_DIR, name)
    return arm_of(patched_dump(fx), fx['base']['arm'])


def joint(result, module):
    """The per joint record (3a outcome and information) of one module."""
    return [j for j in result.information['joints'] if j['module'] == module][0]


def reason(result, module):
    """The Reason a joint fails with."""
    return [r for r in result.reasons if r.text.startswith(module + ' (')][0]


def failing(result):
    return [(j['module'], j['code']) for j in result.information['joints'] if not j['passes']]


def link(dump, name):
    return [L for L in dump['links'] if L['name'] == name][0]


class Interface(unittest.TestCase):

    def test_returns_a_result_of_this_rule(self):
        for gen in ('gen-v0', 'gen-v2'):
            r = judge(stored_arm('yam', gen))
            self.assertIsInstance(r, RuleResult)
            self.assertEqual((r.rule, r.title), (RULE, TITLE))
            self.assertIn(r.verdict, VERDICTS)
            self.assertTrue(set(r.codes) <= set(REASONS))

    def test_fixtures_rebuild(self):
        for f in sorted(os.listdir(os.path.join(RULE_DIR, 'tests', 'fixtures'))):
            if f.endswith('.patch.json'):
                d = patched_dump(load_fixture(RULE_DIR, f))
                self.assertEqual(d['format'], 'exo-plan-dump/1', f)

    def test_no_plan_fails(self):
        # a plan made for another URDF is judged as no plan (checker.common.arm)
        d = stored_dump('yam')
        d['urdf_sha256'] = '0' * 64
        r = judge(arm_of(d, 'yam'))
        self.assertEqual((r.verdict, r.codes), (FAIL, [NO_PLAN]))
        self.assertEqual(r.numbers['joints_total'], 0)

    def test_same_result_every_run_and_the_dump_unchanged(self):
        a = stored_arm('sawyer')
        self.assertEqual(judge(a, 5).to_dict(), judge(a, 5).to_dict())
        self.assertEqual(a.dump, stored_dump('sawyer'))


class PlantedFaults(unittest.TestCase):
    """3a, the verdict: CHECKLIST R3-01 to R3-19."""

    def test_R3_01_stop_turned_5_deg(self):
        r = judge(fixture('fable_C1.patch.json'))
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(joint(r, 'A4')['code'], OVERTRAVEL)
        n = reason(r, 'A4').numbers
        self.assertAlmostEqual(n['past_upper_deg'], 5.0, places=6)
        self.assertEqual(n['past_lower_deg'], 0.0)

    def test_R3_02_stop_5_deg_narrower_each_side(self):
        r = judge(fixture('fable_C2.patch.json'))
        n = reason(r, 'A4').numbers
        self.assertEqual(joint(r, 'A4')['code'], OVERTRAVEL)
        self.assertAlmostEqual(n['past_lower_deg'], 5.0, places=6)
        self.assertAlmostEqual(n['past_upper_deg'], 5.0, places=6)
        self.assertAlmostEqual(joint(r, 'A4')['overtravel_deg'], 10.0, places=6)

    def test_R3_03_stop_0_009_deg_past_each_limit(self):
        r = judge(fixture('fable_C2b.patch.json'))
        self.assertEqual(joint(r, 'A4')['code'], OVERTRAVEL)
        n = reason(r, 'A4').numbers
        for k in ('past_lower_deg', 'past_upper_deg'):
            self.assertAlmostEqual(n[k], 0.009, places=9)
            self.assertGreater(n[k], OVERTRAVEL_TOL_DEG)

    def test_R3_04_stop_block_ends_at_r_20_5(self):
        r = judge(fixture('fable_C3.patch.json'))
        self.assertEqual(joint(r, 'A4')['code'], NOT_ENGAGED)
        self.assertAlmostEqual(reason(r, 'A4').numbers['radial_mm'], 20.5 - 21.05, places=9)
        self.assertIsNone(joint(r, 'A4')['overtravel_deg'])

    def test_R3_05_stop_block_0_3_mm_tall(self):
        r = judge(fixture('fable_C4.patch.json'))
        self.assertEqual(joint(r, 'A4')['code'], NOT_ENGAGED)
        self.assertAlmostEqual(reason(r, 'A4').numbers['axial_mm'], -0.1, places=9)

    def test_R3_06_claimed_joint_stop_is_not_read(self):
        # the dump claims r_in 26.5 (no engagement); the checker's own joint stop engages
        a = fixture('fable_C5.patch.json')
        self.assertEqual(a.dump['module']['joint_stop']['r_in'], 26.5)
        r = judge(a)
        self.assertTrue(joint(r, 'A4')['passes'])
        self.assertAlmostEqual(joint(r, 'A4')['engagement_mm']['radial'], 4.95, places=9)
        self.assertEqual(failing(r), [('A6', NO_STOP_LAST)])

    def test_R3_07_claimed_25_deg_joint_stop(self):
        # the link stop is 10 deg narrower to suit the claim; the true joint stop is 15 deg
        r = judge(fixture('fable_C6.patch.json'))
        self.assertEqual(joint(r, 'A4')['code'], OVERTRAVEL)
        self.assertAlmostEqual(joint(r, 'A4')['overtravel_deg'], 10.0, places=6)

    def test_R3_08_ur5e_with_no_stop_at_all(self):
        r = judge(fixture('fable_G4b.patch.json'))
        self.assertEqual(failing(r), [('A%d' % k, NO_STOP) for k in range(1, 6)]
                         + [('A6', NO_STOP_LAST)])
        self.assertEqual(r.numbers['joints_passing'], 0)

    def test_R3_09_ur5e_as_planned_by_gen_v0(self):
        # finite limits are finite: wrist 3 (+-360, no stop) fails; shoulder pan (+-360, a
        # single-turn stop at +-165) passes
        r = judge(stored_arm('ur5e'))
        wrist3, pan = joint(r, 'A6'), joint(r, 'A1')
        self.assertEqual((wrist3['joint'], wrist3['class'], wrist3['code']),
                         ('wrist_3_joint', 'turns', NO_STOP_LAST))
        self.assertEqual(wrist3['urdf_limits_deg'], [-360.0, 360.0])
        self.assertTrue(pan['passes'])
        self.assertAlmostEqual(pan['contacts_deg'][0], -165.0, places=6)
        self.assertAlmostEqual(pan['contacts_deg'][1], 165.0, places=6)

    def test_R3_10_ur5e_elbow_stop_turned_20_deg(self):
        r = judge(fixture('codex_ur5e_elbow_five_over.patch.json'))
        elbow = joint(r, 'A3')
        self.assertEqual((elbow['joint'], elbow['code']), ('elbow_joint', OVERTRAVEL))
        self.assertAlmostEqual(elbow['contacts_deg'][0], -185.0, places=6)
        self.assertAlmostEqual(elbow['overtravel_deg'], 5.0, places=6)

    def test_R3_11_gen3_stop_turned_5_deg(self):
        r = judge(fixture('codex_gen3_stop_five_degrees.patch.json'))
        self.assertEqual(failing(r), [('A2', OVERTRAVEL)])
        self.assertAlmostEqual(joint(r, 'A2')['overtravel_deg'], 5.0, places=6)

    def test_R3_12_gen3_stop_turned_0_005_deg(self):
        r = judge(fixture('codex_gen3_stop_small_over.patch.json'))
        self.assertEqual(failing(r), [('A2', OVERTRAVEL)])
        self.assertAlmostEqual(joint(r, 'A2')['overtravel_deg'], 0.005, places=9)

    def test_R3_13_gen3_stop_misses_its_partner(self):
        r = judge(fixture('codex_gen3_stop_no_contact.patch.json'))
        self.assertEqual(failing(r), [('A2', NOT_ENGAGED)])

    def test_R3_14_gen3_as_planned_passes(self):
        r = judge(fixture('codex_gen3_control.patch.json'))
        self.assertEqual((r.verdict, r.codes), (PASS, []))
        free = [j for j in r.information['joints'] if j['urdf_limits_deg'] is None]
        self.assertEqual([j['module'] for j in free], ['A1', 'A3', 'A5', 'A7'])
        self.assertTrue(all(j['carrier'] is None and j['overtravel_deg'] == 0.0 for j in free))

    def test_R3_15_counterfeit_piper(self):
        # as Codex edited it: the extra link is labelled A6 but its geometry sits on A5's rotor
        # (placement is measured), so A6 still has nothing on its rotor
        r = judge(fixture('codex_counterfeit_piper.patch.json'))
        self.assertEqual(r.verdict, FAIL)
        self.assertIn(('A6', NO_STOP_LAST), failing(r))
        # moved onto A6's rotor, its stop (r 12 to 15) misses the joint stop (r 21.05) by 6.05
        a = fixture('codex_counterfeit_piper.patch.json')
        m6 = a.dump['modules'][-1]
        a.dump['links'][-1]['frame_a'] = {'R': m6['R'], 't': m6['t']}
        r = judge(arm_of(a.dump, 'piper'))
        self.assertEqual(joint(r, 'A6')['code'], NOT_ENGAGED)
        self.assertAlmostEqual(reason(r, 'A6').numbers['radial_mm'], -6.05, places=9)

    def test_R3_16_refused_carrier(self):
        d = stored_dump('yam')
        link(d, 'link_34')['status'] = 'refused'
        r = judge(arm_of(d, 'yam'))
        self.assertEqual(joint(r, 'A3')['code'], NO_STOP)
        self.assertIn('carrier was refused', reason(r, 'A3').text)

    def test_R3_17_limits_come_from_the_urdf(self):
        # the plan unchanged; joint4 narrowed to +-90 in the URDF: stops at -97 fail by 7 deg;
        # joint1 widened to (-3.0, 3.2) rad (over the cap): its stops lie inside, it passes
        u = urdf_with_limits({'joint4': (-math.radians(90), math.radians(90)),
                              'joint1': (-3.0, 3.2)}, YAM_URDF, 'r3_17.urdf')
        r = judge(arm_of(forget_urdf_hash(stored_dump('yam')), 'yam', urdf_path=u))
        self.assertEqual(joint(r, 'A4')['code'], OVERTRAVEL)
        self.assertAlmostEqual(reason(r, 'A4').numbers['past_lower_deg'], 7.0, places=3)
        self.assertEqual((joint(r, 'A1')['class'], joint(r, 'A1')['passes']),
                         ('over_cap', True))
        self.assertEqual(failing(r), [('A4', OVERTRAVEL), ('A6', NO_STOP_LAST)])

    def test_R3_18_index_notch_is_not_a_stop(self):
        # gen-v3: an index notch on the end link is a zero reference (rule 2b), not a stop;
        # planted on gen-v2 Panda, whose end link stop holds joint7 (R3-22)
        d = stored_dump('franka_panda', 'gen-v2')
        d['end_link']['stop_block'] = None
        d['end_link']['index'] = {'angle_deg': 0.0, 'kind': 'a notch on the pad rim'}
        r = judge(arm_of(d, 'franka_panda'))
        a7 = joint(r, 'A7')
        self.assertEqual((a7['code'], a7['carrier'], a7['carrier_status']),
                         (NO_STOP, None, 'planned'))
        self.assertEqual(failing(r), [('A7', NO_STOP)])

    def test_R3_19_planner_window_picks_the_turn(self):
        # UR5e shoulder lift (+-360): its stop turned 180 deg puts the dead wedge on 0, the
        # mid-range; the travel is [15, 345] on the turn the planner states
        def arm(window=None):
            d = stored_dump('ur5e')
            link(d, 'link_23')['stop_block']['centre_deg'] += 180.0
            if window is not None:
                d['planner_stop_windows_deg'] = {'A2': window}
            return arm_of(d, 'ur5e')
        a2 = joint(judge(arm([15.0, 345.0])), 'A2')
        self.assertTrue(a2['passes'])
        self.assertAlmostEqual(a2['contacts_measured_from_deg'], 180.0, places=9)
        self.assertAlmostEqual(a2['contacts_deg'][0], 15.0, places=6)
        self.assertTrue(a2['planner_window_matches'])
        self.assertTrue(joint(judge(arm([-345.0, -15.0])), 'A2')['passes'])
        # no window, or one reaching past a limit (ignored): every reference is in the wedge
        for window in (None, [200.0, 530.0]):
            a2 = joint(judge(arm(window)), 'A2')
            self.assertEqual(a2['code'], NO_TRAVEL, window)
            self.assertIsNone(a2['planner_window_deg'])
        # a window inside the limits that is not the stops' own: the contacts are measured on
        # its turn and fail there (checker/common/tests/golden.py planted_windows, A4)
        d = stored_dump('ur5e')
        d['planner_stop_windows_deg'] = {'A4': [-360.0, -359.0]}
        a4 = joint(judge(arm_of(d, 'ur5e')), 'A4')
        self.assertEqual(a4['code'], OVERTRAVEL)
        self.assertAlmostEqual(a4['contacts_deg'][0], -525.0, places=6)
        self.assertFalse(a4['planner_window_matches'])

    def test_R3_19_capped_window_off_the_midpoint(self):
        # Panda gen-v2 joint7 (+-166.003, capped to 330): a window turned 1 deg off the
        # midpoint stays inside and passes; turned 2 deg, its upper contact passes the limit
        for turn, window, ok in ((1.0, [-164.0, 166.0], True), (2.0, [-163.0, 167.0], False)):
            d = stored_dump('franka_panda', 'gen-v2')
            sb = d['end_link']['stop_block']
            sign = d['modules'][-1]['axis_sign']
            sb['centre_deg'] -= sign * turn                     # contacts move by +turn
            d['planner_stop_windows_deg'] = {'A7': window}
            a7 = joint(judge(arm_of(d, 'franka_panda')), 'A7')
            self.assertAlmostEqual(a7['contacts_deg'][0], -165.0 + turn, places=6)
            self.assertEqual(a7['passes'], ok, turn)
            if not ok:
                self.assertEqual(a7['code'], OVERTRAVEL)
                self.assertIsNone(a7['planner_window_deg'])     # past a limit: ignored


class Findings(unittest.TestCase):
    """What the rule must hold to: CHECKLIST R3-20 to R3-22."""

    def test_R3_20_finite_limits_whatever_the_range(self):
        # gen-v0 on the 20 headline arms: only UR3e, Gen3 and Jaco2 hold every joint
        import json
        with open(DEFAULT_CORPUS) as fh:
            headline = [e['key'] for e in json.load(fh)['arms'] if e['headline']]
        self.assertEqual(len(headline), 20)
        held = sorted(k for k in headline if judge(stored_arm(k)).verdict == PASS)
        self.assertEqual(held, ['kinova_gen3', 'kinova_jaco2', 'ur3e'])
        for k in ('ur5e', 'ur10e', 'xarm6', 'xarm7'):          # +-360 wrists, no stop
            last = judge(stored_arm(k)).information['joints'][-1]
            self.assertEqual((last['class'], last['code']), ('turns', NO_STOP_LAST), k)

    def test_R3_21_engagement_is_measured(self):
        # the shared definition (checker.common.stops): both overlaps at least 1.0 mm
        for r_out, engaged in ((21.05 + 1.0, True), (21.05 + 0.99, False)):
            d = stored_dump('yam')
            link(d, 'link_45')['stop_block']['r_out'] = r_out
            a4 = joint(judge(arm_of(d, 'yam')), 'A4')
            self.assertEqual(a4['engaged'], engaged)
            self.assertEqual(a4['code'], None if engaged else NOT_ENGAGED)

    def test_R3_22_gen_v2_positive_control(self):
        yam = judge(stored_arm('yam', 'gen-v2'))
        self.assertEqual((yam.verdict, yam.codes), (PASS, []))
        a6 = joint(yam, 'A6')
        self.assertEqual(a6['carrier'], 'end_A6')
        self.assertAlmostEqual(a6['engagement_mm']['radial'], 4.95, places=6)
        self.assertAlmostEqual(a6['engagement_mm']['axial'], 3.2, places=6)
        self.assertAlmostEqual(a6['contacts_deg'][0], -120.00028, places=4)
        self.assertAlmostEqual(a6['contacts_deg'][1], 120.00028, places=4)
        so = judge(stored_arm('so101', 'gen-v2'))
        self.assertEqual(failing(so), [('A4', NO_STOP)])         # wrist_flex: carrier refused
        roll = joint(so, 'A5')
        self.assertTrue(roll['passes'])
        self.assertAlmostEqual(roll['contacts_deg'][0], -157.21102, places=4)
        self.assertAlmostEqual(roll['contacts_deg'][1], 162.78934, places=4)
        panda = judge(stored_arm('franka_panda', 'gen-v2'))
        self.assertEqual(panda.verdict, PASS)
        a7 = joint(panda, 'A7')
        self.assertEqual(a7['class'], 'over_cap')
        self.assertAlmostEqual(a7['contacts_deg'][1], 165.0, places=4)
        self.assertAlmostEqual(a7['urdf_range_lost_deg'], 2 * (166.0031 - 165.0), places=3)


class SoftwareHalf(unittest.TestCase):
    """3b, information only: CHECKLIST R3-23 to R3-26. Never the verdict."""

    @classmethod
    def setUpClass(cls):
        # gen-v2 YAM with its vendored meshes; the mesh model (about 10 s) is built once
        cls.yam = stored_arm('yam', 'gen-v2', robot_meshes=mesh_dir('yam'))

    def test_R3_23_sawyer_urdf_primitives(self):
        r = judge(stored_arm('sawyer'), R3B_TEST_SAMPLES)
        b = r.information['3b']
        self.assertTrue(b['computed'])
        self.assertIn('primitive <collision> geometry', b['model'])
        self.assertEqual(b['samples'], R3B_TEST_SAMPLES)
        self.assertLess(b['robot_also_free'], b['device_collision_free'])
        self.assertEqual(r.numbers['robot_also_reaches_share'], b['share_robot_also_reaches'])
        robot, _src = stored_arm('sawyer').robot_collision()
        self.assertTrue(all(robot.collides(q) for q in b['witnesses_robot_hits_itself_deg']))
        self.assertEqual(r.codes, [NO_STOP_LAST])                # the verdict is 3a alone

    def test_R3_24_yam_pose_the_robot_cannot_take(self):
        a = self.yam
        robot, _src = a.robot_collision()
        self.assertTrue(robot.collides(YAM_ROBOT_ONLY_POSE_DEG))
        from checker.common.model import collides
        self.assertFalse(collides(a.model, YAM_ROBOT_ONLY_POSE_DEG))
        rows = a.stops()
        self.assertTrue(all(r['contacts_deg'][0] <= q <= r['contacts_deg'][1]
                            for r, q in zip(rows, YAM_ROBOT_ONLY_POSE_DEG)))

    def test_R3_25_yam_with_its_meshes(self):
        r = judge(self.yam, YAM_R3B_SAMPLES)
        b = r.information['3b']
        self.assertTrue(b['computed'])
        self.assertTrue(b['model'].startswith('robot meshes in %s' % mesh_dir('yam')))
        self.assertIn('links without a mesh there: gripper', b['model'])
        self.assertLess(b['robot_also_free'], b['device_collision_free'])
        self.assertTrue(0.0 < r.numbers['robot_also_reaches_share'] < 1.0)
        self.assertEqual(r.verdict, PASS)                       # 3b never fails an arm

    def test_R3_26_without_meshes_not_computed_never_a_pass(self):
        r = judge(stored_arm('yam'), R3B_TEST_SAMPLES)
        self.assertEqual(r.information['3b'], {'computed': False,
                                               'why': 'not computed, needs robot meshes'})
        self.assertIsNone(r.numbers['robot_also_reaches_share'])
        self.assertIn('3b: not computed, needs robot meshes', r.not_checked)
        self.assertEqual(os.path.basename(mesh_dir('yam')), 'yam')    # vendored (SOURCE.md)


class Information(unittest.TestCase):
    """CHECKLIST R3-27 and R3-28."""

    def test_R3_27_class_range_lost_dead_wedge(self):
        ur = judge(stored_arm('ur5e'))
        pan = joint(ur, 'A1')                                   # +-360, stops +-165
        self.assertEqual(pan['class'], 'turns')
        self.assertAlmostEqual(pan['urdf_range_lost_deg'], 720.0 - 330.0, places=6)
        self.assertAlmostEqual(pan['dead_wedge_centre_deg'], -180.0, places=6)
        self.assertAlmostEqual(pan['travel_deg'], 330.0, places=6)
        yam = judge(stored_arm('yam'))
        a1 = joint(yam, 'A1')                                   # -150 / 180: wedge at -165
        self.assertEqual(a1['class'], 'stop')
        self.assertEqual(a1['urdf_angles_lost_deg'], [])
        self.assertAlmostEqual(a1['dead_wedge_centre_deg'], -165.0, places=3)
        self.assertAlmostEqual(joint(yam, 'A6')['urdf_range_lost_deg'], 0.0)   # turns freely
        self.assertTrue(all(j['stop_block_cut_by_pad_chord'] in (False, None)
                            for j in yam.information['joints']))
        # a pad outline that leaves the stop block outside it (information, never the verdict)
        d = stored_dump('yam')
        sq = [[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]]
        link(d, 'link_45')['pad']['outline_xy'] = sq
        r = judge(arm_of(d, 'yam'))
        self.assertTrue(joint(r, 'A4')['stop_block_cut_by_pad_chord'])
        self.assertTrue(joint(r, 'A4')['passes'])
        # criteria v0's "would pass at a 340 or 350 deg cap" is not ported: under v1 a
        # capped joint passes 3a whatever the cap; its range lost is reported instead

    def test_R3_28_single_turn_stop_on_a_joint_of_360_or_more(self):
        # no version plans a multi-turn stop: a joint of 360 deg or more with finite limits
        # passes with a single-turn stop inside them and fails with none
        ur = judge(stored_arm('ur5e'))
        self.assertEqual(joint(ur, 'A2')['class'], 'turns')
        self.assertTrue(joint(ur, 'A2')['passes'])
        self.assertEqual(joint(ur, 'A6')['code'], NO_STOP_LAST)
        sawyer = judge(stored_arm('sawyer'))
        a7 = joint(sawyer, 'A7')                                 # right_j6, 540 deg
        self.assertEqual((a7['class'], a7['code']), ('turns', NO_STOP_LAST))
        self.assertAlmostEqual(a7['urdf_range_deg'], 540.0, places=2)


if __name__ == '__main__':
    unittest.main()
