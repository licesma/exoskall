"""Rule 3 tests: one per CHECKLIST.md line (test_R3_NN_...), planted faults asserted by reason
code and valid arms that must pass, on the stored dumps (checker.common.testing) and the
fixture patches in fixtures/. The checks of 7051a5b (Codex EXO-642, Fable EXO-643) are lines
R3-29 to R3-46, each built from the reviewer's reproduction (copies in
fixtures/audit_scripts/codex_exo642, fable_exo643). 3b is drawn small here and its seeded counts
pinned; the full count runs in checker/parity.py against the stored scorer-3 cards.
"""
import copy
import gzip
import inspect
import json
import math
import os
import tempfile
import unittest
import xml.etree.ElementTree as ET

from checker.common.arm import (DEFAULT_CORPUS, LoadedArm, URDF_HASH_MISMATCH,
                                URDF_HASH_MISSING, corpus_entry, load_arm, urdf_path_of)
from checker.common.model import collides
from checker.common.results import FAIL, NOT_CHECKED, PASS, RuleResult, VERDICTS
from checker.common.robot_models import mesh_dir
from checker.common.sampling import rng, uniform_vector
from checker.common.testing import (arm_of, documented_joint_stops, judged_against, load_fixture,
                                    patched_dump, stored_arm, stored_dump, urdf_with_limits)
from checker.common.urdf import Urdf
from checker.rule3_no_extra_reach import RULE, TITLE, check
from checker.rule3_no_extra_reach import software
from checker.rule3_no_extra_reach.check import (
    DETACHED, EXTRA_MODULE, FILLS_CIRCLE, LIMITS_UNKNOWN, NO_MODULE, NO_PLAN, NO_STOP,
    NO_STOP_LAST, NOT_COVERED, NOT_ENGAGED, NOT_SOLID, NOT_THIS_URDF, NOT_TURNING, OVERTRAVEL,
    OVERTRAVEL_TOL_DEG, PLACEHOLDER, REASONS)

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(RULE_DIR))
SAWYER_DRAWS = 40             # 3b draws pinned on Sawyer (URDF primitives)
YAM_DRAWS = 80                # 3b draws pinned on gen-v2 YAM (the seeded stream's first robot
                              # hit is draw 79)
# Codex EXO-596 robot_witness.log: YAM's base meets link4 here, the device clears it
YAM_ROBOT_ONLY_POSE_DEG = (-77.155, 136.863, 4.917, 13.400, -14.639, -6.728)
# the joint stop's centre (checker.common.module, EXO-208)
JOINT_STOP_CENTRE_DEG = 168.00225
# the two arms whose URDF limits were placeholders, frozen with their gen-v0 plans so the tests
# do not follow the live corpus as their limits are replaced (fixtures/placeholder_limits)
PLACEHOLDER_DIR = os.path.join(RULE_DIR, 'tests', 'fixtures', 'placeholder_limits')
PLACEHOLDER_ARMS = ('arx_l5', 'koch_v11')
# the corpus headline set when R3-20 was written (EXO-579: 3 of these 20 hold at gen-v0)
HEADLINE = ('franka_panda', 'wx250s', 'ur5e', 'so101', 'vx300s', 'kuka_iiwa14', 'sawyer',
            'xarm7', 'kinova_gen3', 'franka_fr3', 'piper', 'kinova_jaco2', 'koch_v11',
            'flexiv_rizon4', 'ur10e', 'ur3e', 'xarm6', 'kuka_iiwa7', 'arx_l5', 'unitree_z1')


def judge(arm, samples=0):
    """Rule 3 on an arm, 3b drawn `samples` times (none by default: 3a tests)."""
    return check(arm, r3b_samples=samples)


def fixture(name):
    """The arm of a fixture patch (its stored dump with the audit's edit)."""
    fx = load_fixture(RULE_DIR, name)
    return arm_of(patched_dump(fx), fx['base']['arm'])


def joint(result, key):
    """The per joint record of one module label (or corpus joint name)."""
    return [j for j in result.information['joints'] if key in (j.get('module'), j['joint'])][0]


def reason(result, module):
    """The Reason a joint fails with."""
    return [r for r in result.reasons if r.text.startswith(module + ' (')][0]


def failing(result):
    return [(j.get('module'), j['code']) for j in result.information['joints']
            if not j['passes']]


def link(dump, name):
    return [L for L in dump['links'] if L['name'] == name][0]


def urdf_of(key):
    return urdf_path_of(DEFAULT_CORPUS, corpus_entry(DEFAULT_CORPUS, key))


def edited_urdf(key, edit, name):
    """A scratch copy of arm `key`'s URDF with edit(root) applied; its path."""
    tree = ET.parse(urdf_of(key))
    edit(tree.getroot())
    path = os.path.join(tempfile.mkdtemp(prefix='r3_'), name)
    tree.write(path)
    return path


def urdf_joint(root, name):
    """The kinematic <joint> element of that name (not a ros2_control one)."""
    return [j for j in root.findall('joint') if j.get('name') == name][0]


def against(dump, key, urdf_path):
    """The arm of `dump` judged against an edited URDF (the dump stamped with its hash)."""
    return arm_of(judged_against(dump, urdf_path), key, urdf_path=urdf_path)


def plant_end_link(dump, centre_deg=348.00225):
    """An end link on the last module's rotor with a 15 deg single-turn stop (Fable EXO-684)."""
    m = dump['modules'][-1]
    dump['end_link'] = {'name': 'end_' + m['label'], 'a': m['label'], 'status': 'planned',
                        'frame_a': {'R': m['R'], 't': m['t']}, 'pad': {'r': 26.0, 'z': [0.0, 8.0]},
                        'stop_block': {'centre_deg': centre_deg, 'half_deg': 7.5, 'r_in': 20.0,
                                       'r_out': 26.0, 'z': [-3.6, 0.0]}, 'mount': None}
    return dump


def frozen_dump(key):
    """The frozen gen-v0 plan of a placeholder-limits arm (a fresh copy)."""
    with gzip.open(os.path.join(PLACEHOLDER_DIR, key + '.plan.json.gz'), 'rt') as fh:
        return json.load(fh)


def placeholder_arm(key, dump=None, **fields):
    """A placeholder-limits arm from the frozen fixtures: its corpus entry (with `fields`
    changed), its URDF and, unless given, its gen-v0 plan."""
    entry = dict(corpus_entry(os.path.join(PLACEHOLDER_DIR, 'corpus.json'), key), **fields)
    path = os.path.join(PLACEHOLDER_DIR, key + '.urdf')
    return LoadedArm(frozen_dump(key) if dump is None else dump, Urdf(path), entry,
                     urdf_path=path)


def with_entry(arm_key, dump, **fields):
    """A LoadedArm whose corpus entry has `fields` changed (the corpus file is not touched)."""
    entry = dict(corpus_entry(DEFAULT_CORPUS, arm_key), **fields)
    path = urdf_of(arm_key)
    return LoadedArm(dump, Urdf(path), entry, urdf_path=path)


class GenV5Supports(unittest.TestCase):
    """Generator v5's lanes (EXO-916 2, EXO-965): a block standing out past its part is carried
    by a buttress (the stator) or a pad ear (the link); its root still stands on its part.
    R3-54 to R3-56."""

    def test_R3_54_lanes_as_planned_hold(self):
        r = judge(stored_arm('kuka_iiwa14', 'gen-v5'))
        self.assertEqual(r.verdict, PASS, [x.text for x in r.reasons])

    def test_R3_55_a_support_that_carries_nothing_is_no_stop(self):
        for edit, words in (
                (lambda d: d['modules'][0]['joint_stop'].update(buttress=None), 'no buttress'),
                (lambda d: d['modules'][0]['joint_stop']['buttress'].update(r_out=30.0),
                 'its buttress'),
                (lambda d: link(d, 'link_A12')['stop_block'].update(pad_ear=None),
                 'no pad ear'),
                (lambda d: link(d, 'link_A12')['stop_block']['pad_ear'].update(
                    z=[0.0, 4.0]), 'its pad ear')):
            d = stored_dump('kuka_iiwa14', 'gen-v5')
            edit(d)
            r = judge(arm_of(d))
            self.assertEqual(r.verdict, FAIL)
            self.assertEqual(reason(r, 'A1').code, 'R3a stop is not a solid')
            self.assertIn(words, reason(r, 'A1').text)

    def test_R3_56_a_root_must_stand_on_its_part(self):
        # the ear adds to the root, never replaces it: a block moved out to r 26.5 to 38 (its
        # ear r 26 to 38) leaves its pad
        d = stored_dump('kuka_iiwa14', 'gen-v5')
        link(d, 'link_A12')['stop_block'].update(r_in=26.5)
        r = judge(arm_of(d))
        self.assertEqual(reason(r, 'A1').code, 'R3a stop not attached to its link')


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

    def test_no_plan_is_not_checked(self):
        # decided 2026-12-01 (as rule 4): rule 1 fails a missing plan, rule 3 cannot judge one
        d = stored_dump('yam')
        d['modules'] = 'not a list of modules'
        r = judge(arm_of(d, 'yam'))
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [NO_PLAN]))
        self.assertEqual(r.numbers['joints_total'], 0)
        d = stored_dump('yam')
        for k in ('modules', 'links'):
            d.pop(k)
        self.assertEqual(judge(arm_of(d, 'yam')).verdict, NOT_CHECKED)

    def test_same_result_every_run_and_the_dump_unchanged(self):
        a = stored_arm('sawyer')
        self.assertEqual(judge(a, 5).to_dict(), judge(a, 5).to_dict())
        self.assertEqual(a.dump, stored_dump('sawyer'))

    def test_default_draws(self):
        # parity with the stored cards depends on scorer-3's count and seed
        self.assertEqual((software.R3B_SAMPLES, software.R3B_SEED, software.R3B_WITNESSES),
                         (1000, 5353, 5))
        self.assertEqual(inspect.signature(check).parameters['r3b_samples'].default, 1000)
        self.assertEqual(inspect.signature(software.robot_also_reaches).parameters[
            'samples'].default, 1000)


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
        self.assertEqual(n['tolerance_deg'], 1e-6)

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
        self.assertEqual(r.codes, [NO_STOP] * 5 + [NO_STOP_LAST])     # every failing joint
        self.assertEqual(failing(r), [('A%d' % k, NO_STOP) for k in range(1, 6)]
                         + [('A6', NO_STOP_LAST)])
        self.assertEqual((r.numbers['joints_passing'], r.numbers['joints_total']), (0, 6))
        self.assertEqual(r.reasons[0].numbers, {'urdf_lower_deg': -360.0, 'urdf_upper_deg': 360.0})

    def test_R3_09_ur5e_as_planned_by_gen_v0(self):
        # finite limits are finite: wrist 3 (+-360, no stop) fails; shoulder pan (+-360, a
        # single-turn stop at +-165) passes
        r = judge(stored_arm('ur5e'))
        wrist3, pan = joint(r, 'A6'), joint(r, 'A1')
        self.assertEqual((wrist3['joint'], wrist3['code']), ('wrist_3_joint', NO_STOP_LAST))
        self.assertAlmostEqual(wrist3['urdf_range_deg'], 720.0, places=6)
        self.assertNotIn('class', wrist3)              # the 330 deg class label is gone
        self.assertEqual(wrist3['urdf_limits_deg'], [-360.0, 360.0])
        self.assertTrue(pan['passes'])
        self.assertAlmostEqual(pan['travel_deg'][0], -165.0, places=6)
        self.assertAlmostEqual(pan['travel_deg'][1], 165.0, places=6)
        self.assertEqual(r.numbers, {'joints_passing': 5, 'joints_total': 6,
                                     'overtravel_deg': [0.0] * 5 + [None],
                                     'robot_also_reaches_share': None})

    def test_R3_10_ur5e_elbow_stop_turned_20_deg(self):
        r = judge(fixture('codex_ur5e_elbow_five_over.patch.json'))
        elbow = joint(r, 'A3')
        self.assertEqual((elbow['joint'], elbow['code']), ('elbow_joint', OVERTRAVEL))
        self.assertAlmostEqual(elbow['travel_deg'][0], -185.0, places=6)
        self.assertAlmostEqual(elbow['overtravel_deg'], 5.0, places=6)
        self.assertEqual(elbow['turns_that_fit'], [])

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
        free = [j for j in r.information['joints'] if j['motion'] == 'continuous']
        self.assertEqual([j['module'] for j in free], ['A1', 'A3', 'A5', 'A7'])
        self.assertTrue(all(j['carrier'] is None and j['overtravel_deg'] == 0.0 for j in free))
        self.assertEqual(r.not_checked[:len(NOT_COVERED)], list(NOT_COVERED))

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
                              'joint1': (-3.0, 3.2)}, urdf_of('yam'), 'r3_17.urdf')
        r = judge(against(stored_dump('yam'), 'yam', u))
        self.assertEqual(joint(r, 'A4')['code'], OVERTRAVEL)
        self.assertAlmostEqual(reason(r, 'A4').numbers['past_lower_deg'], 7.0, places=3)
        self.assertEqual((joint(r, 'A1')['urdf_range_deg'] > 330.0, joint(r, 'A1')['passes']),
                         (True, True))
        self.assertEqual(failing(r), [('A4', OVERTRAVEL), ('A6', NO_STOP_LAST)])

    def test_R3_18_index_notch_is_not_a_stop(self):
        # gen-v3: an index notch on the end link is a zero reference (rule 2b), not a stop;
        # planted on gen-v2 Panda, whose end link stop holds joint7 (R3-22)
        d = stored_dump('franka_panda', 'gen-v2')
        d['end_link']['stop_block'] = None
        d['end_link']['index'] = {'angle_deg': 0.0, 'kind': 'a notch on the pad rim',
                                  'r_in': 19.0, 'r_out': 40.0, 'width': 1.0, 'z': [0.0, 8.0]}
        r = judge(arm_of(d, 'franka_panda'))
        a7 = joint(r, 'A7')
        self.assertEqual((a7['code'], a7['carrier'], a7['carrier_status']),
                         (NO_STOP, None, 'planned'))
        self.assertEqual(failing(r), [('A7', NO_STOP)])

    def test_R3_19_any_turn_window_is_information(self):
        # decided 2026-12-01: a free arc that fits the limits on some turn passes, the turn
        # reported; the planner window never changes the verdict. UR5e shoulder lift (+-360),
        # its stop turned 180 deg: the dead wedge sits on 0, the mid-range
        def a2(window=None):
            d = stored_dump('ur5e')
            link(d, 'link_23')['stop_block']['centre_deg'] += 180.0
            if window is not None:
                d['planner_stop_windows_deg'] = {'A2': window}
            return joint(judge(arm_of(d, 'ur5e')), 'A2')
        base = a2()
        self.assertTrue(base['passes'])
        self.assertAlmostEqual(base['travel_deg'][0], -345.0, places=6)
        self.assertEqual(len(base['turns_that_fit']), 2)      # the assembly picks one of two
        for window in ([15.0, 345.0], [-345.0, -15.0], [200.0, 530.0], [None, None], [10.0],
                       'x'):
            got = a2(window)
            self.assertEqual((got['passes'], got['travel_deg']),
                             (True, base['travel_deg']), window)
        self.assertTrue(a2([-345.0, -15.0])['planner_window_matches'])
        self.assertFalse(a2([15.0, 345.0])['planner_window_matches'])
        # golden.py's planted A4 window [-360, -359]: not the stops' own, the arm unchanged
        d = stored_dump('ur5e')
        d['planner_stop_windows_deg'] = {'A4': [-360.0, -359.0]}
        a4 = joint(judge(arm_of(d, 'ur5e')), 'A4')
        self.assertTrue(a4['passes'])
        self.assertFalse(a4['planner_window_matches'])

    def test_R3_19_capped_window_off_the_midpoint(self):
        # Panda gen-v2 joint7 (+-166.0031, capped to 330): turned 1.003 deg off the midpoint
        # it still fits (margin 6e-5 deg); 1.004 deg passes the upper limit by 0.00094 deg;
        # a stated window changes neither
        for turn, ok in ((1.003, True), (1.004, False)):
            for window in (None, [-165.0 + turn, 165.0 + turn]):
                d = stored_dump('franka_panda', 'gen-v2')
                d['end_link']['stop_block']['centre_deg'] -= d['modules'][-1]['axis_sign'] * turn
                if window:
                    d['planner_stop_windows_deg'] = {'A7': window}
                a7 = joint(judge(arm_of(d, 'franka_panda')), 'A7')
                self.assertAlmostEqual(a7['travel_deg'][0], -165.0 + turn, places=6)
                self.assertEqual(a7['passes'], ok, (turn, window))
        self.assertAlmostEqual(a7['overtravel_deg'], 0.0009380167, places=8)


class Findings(unittest.TestCase):
    """What the rule must hold to: CHECKLIST R3-20 to R3-22."""

    def test_R3_20_finite_limits_whatever_the_range(self):
        # gen-v0 on the 20 headline arms: only UR3e, Gen3 and Jaco2 hold every joint; Koch
        # v1.1 and ARX L5 (placeholder limits, frozen: R3-39) fail on their unstopped last joint
        verdicts = dict((k, judge(placeholder_arm(k) if k in PLACEHOLDER_ARMS else
                                  stored_arm(k)).verdict) for k in HEADLINE)
        self.assertEqual(sorted(k for k, v in verdicts.items() if v == PASS),
                         ['kinova_gen3', 'kinova_jaco2', 'ur3e'])
        self.assertEqual(sorted(k for k, v in verdicts.items() if v == NOT_CHECKED), [])
        for k in ('ur5e', 'ur10e', 'xarm6', 'xarm7'):          # +-360 wrists, no stop
            last = judge(stored_arm(k)).information['joints'][-1]
            self.assertEqual((last['urdf_range_deg'] >= 360.0, last['code']),
                             (True, NO_STOP_LAST), k)

    def test_R3_21_engagement_is_measured(self):
        # the shared definition (checker.common.stops): both overlaps at least 1.0 mm, radial
        # (r_out) and axial (z), each at the boundary
        for edit, engaged in (({'r_out': 21.05 + 1.0}, True), ({'r_out': 21.05 + 0.99}, False),
                              ({'z': [-1.4, 0.0]}, True), ({'z': [-1.39, 0.0]}, False)):
            d = stored_dump('yam')
            link(d, 'link_45')['stop_block'].update(edit)
            a4 = joint(judge(arm_of(d, 'yam')), 'A4')
            self.assertEqual(a4['engaged'], engaged, edit)
            self.assertEqual(a4['code'], None if engaged else NOT_ENGAGED, edit)

    def test_R3_22_gen_v2_positive_control(self):
        yam = judge(stored_arm('yam', 'gen-v2'))
        self.assertEqual((yam.verdict, yam.codes), (PASS, []))
        a6 = joint(yam, 'A6')
        self.assertEqual(a6['carrier'], 'end_A6')
        self.assertAlmostEqual(a6['engagement_mm']['radial'], 4.95, places=6)
        self.assertAlmostEqual(a6['engagement_mm']['axial'], 3.2, places=6)
        self.assertAlmostEqual(a6['travel_deg'][0], -120.00028, places=4)
        self.assertAlmostEqual(a6['travel_deg'][1], 120.00028, places=4)
        so = judge(stored_arm('so101', 'gen-v2'))
        self.assertEqual(failing(so), [('A4', NO_STOP)])         # wrist_flex: carrier refused
        roll = joint(so, 'A5')
        self.assertTrue(roll['passes'])
        self.assertAlmostEqual(roll['travel_deg'][0], -157.21102, places=4)
        self.assertAlmostEqual(roll['travel_deg'][1], 162.78934, places=4)
        panda = judge(stored_arm('franka_panda', 'gen-v2'))
        self.assertEqual(panda.verdict, PASS)
        a7 = joint(panda, 'A7')
        self.assertTrue(330.0 < a7['urdf_range_deg'] < 360.0)
        self.assertAlmostEqual(a7['travel_deg'][1], 165.0, places=4)
        self.assertAlmostEqual(a7['urdf_range_lost_deg'], 2 * (166.0031 - 165.0), places=3)
        # UR5e with an end link stop (Codex's control, planted: no stored gen-v2 UR5e):
        # +-165 inside +-360
        ur = judge(arm_of(plant_end_link(stored_dump('ur5e')), 'ur5e'))
        self.assertEqual((ur.verdict, joint(ur, 'A6')['carrier']), (PASS, 'end_A6'))
        self.assertAlmostEqual(joint(ur, 'A6')['travel_deg'][1], 165.0, places=6)


class SoftwareHalf(unittest.TestCase):
    """3b, information only: CHECKLIST R3-23 to R3-26. Never the verdict."""

    @classmethod
    def setUpClass(cls):
        # gen-v2 YAM with its vendored meshes; the mesh model is built once
        cls.yam = stored_arm('yam', 'gen-v2', robot_meshes=mesh_dir('yam'))

    def test_R3_23_sawyer_urdf_primitives(self):
        # Codex counted 214 robot self-collisions in 2000 of rule 4's target draws with
        # scorer-3's model; the shared model now folds the geometry fixed to each body in
        # (EXO-653 fix 6: pedestal and controller box under the base): 588
        a = stored_arm('sawyer')
        robot, source = a.robot_collision()
        self.assertIn('primitive <collision> geometry', source)
        box = []
        for jn in a.entry['arm_joints']:
            j = a.urdf.joints[jn]
            lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
            box.append((lo, min(hi, lo + 360.0)))
        stream = rng(5354)
        self.assertEqual(sum(1 for _ in range(2000) if robot.collides(
            uniform_vector(stream, box))), 588)
        # 3b on 40 draws, pinned: counts, ratio, witnesses
        r = judge(a, SAWYER_DRAWS)
        b = r.information['3b']
        self.assertEqual((b['robot_model'], b['samples'], b['device_collision_free'],
                          b['robot_also_free']), ('complete', 40, 39, 29))
        self.assertEqual(r.numbers['robot_also_reaches_share'], 29 / 39.0)
        self.assertEqual(len(b['witnesses_robot_hits_itself_deg']), 5)
        self.assertEqual(b['witnesses_robot_hits_itself_deg'][0],
                         [98.92, 79.1, 127.29, -25.11, 56.9, -66.85, -114.17])
        self.assertTrue(all(robot.collides(q) for q in b['witnesses_robot_hits_itself_deg']))
        self.assertEqual(r.codes, [NO_STOP_LAST])                # the verdict is 3a alone

    def test_R3_24_yam_pose_the_robot_cannot_take(self):
        # one of Codex's 23 witnesses (the other 22 came from a planner-format input that
        # was not kept): the robot hits itself, the device is free and inside its stops
        robot, _src = self.yam.robot_collision()
        self.assertTrue(robot.collides(YAM_ROBOT_ONLY_POSE_DEG))
        self.assertFalse(collides(self.yam.model, YAM_ROBOT_ONLY_POSE_DEG))
        rows = self.yam.stops()
        self.assertTrue(all(r['held_travel_deg'][0] <= q <= r['held_travel_deg'][1]
                            for r, q in zip(rows, YAM_ROBOT_ONLY_POSE_DEG)))

    def test_R3_25_yam_with_its_meshes(self):
        r = judge(self.yam, YAM_DRAWS)
        b = r.information['3b']
        self.assertTrue(b['model'].startswith('robot meshes in %s' % mesh_dir('yam')))
        self.assertEqual(b['robot_model'], software.PARTIAL)      # no gripper mesh
        self.assertIn('optimistic', b['note'])
        self.assertEqual((b['device_collision_free'], b['robot_also_free']), (78, 77))
        self.assertEqual(b['witnesses_robot_hits_itself_deg'],
                         [[75.16, 164.15, 37.41, -73.5, -40.58, 26.19]])
        self.assertEqual(r.verdict, PASS)                       # 3b never fails an arm

    def test_R3_26_without_meshes_not_computed_never_a_pass(self):
        r = judge(stored_arm('yam'), SAWYER_DRAWS)
        b = r.information['3b']
        self.assertEqual((b['computed'], b['robot_model'], b['why']),
                         (False, software.UNAVAILABLE, 'not computed, needs robot meshes'))
        self.assertIsNone(r.numbers['robot_also_reaches_share'])
        self.assertIn('3b: not computed, needs robot meshes', r.not_checked)
        # load_arm takes the vendored meshes by default (SOURCE.md, MIT)
        a = load_arm(os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps',
                                  'yam.plan.json'))
        self.assertEqual(a.robot_meshes, mesh_dir('yam'))


class Information(unittest.TestCase):
    """CHECKLIST R3-27 and R3-28."""

    def test_R3_27_class_range_lost_dead_wedge(self):
        ur = judge(stored_arm('ur5e'))
        pan = joint(ur, 'A1')                                   # +-360, stops +-165
        self.assertAlmostEqual(pan['urdf_range_deg'], 720.0, places=6)
        self.assertAlmostEqual(pan['urdf_range_lost_deg'], 720.0 - 330.0, places=6)
        self.assertAlmostEqual(pan['dead_wedge_centre_deg'], -180.0, places=6)
        self.assertAlmostEqual(pan['margin_to_limits_deg'][0], 195.0, places=6)
        yam = judge(stored_arm('yam'))
        a1 = joint(yam, 'A1')                                   # -150 / 180: wedge at -165
        self.assertAlmostEqual(a1['urdf_range_deg'], 330.0, places=3)   # 329.99963
        self.assertEqual(a1['urdf_angles_lost_deg'], [])
        self.assertAlmostEqual(a1['dead_wedge_centre_deg'], -165.0, places=3)
        self.assertAlmostEqual(joint(yam, 'A6')['urdf_range_lost_deg'], 0.0)   # turns freely
        self.assertTrue(all(j.get('stop_block_cut_by_pad_chord') in (False, None)
                            for j in yam.information['joints']))
        # a stop that does not engage loses nothing (it turns freely); blocks that fill the
        # circle lose the whole range
        d = stored_dump('yam')
        link(d, 'link_45')['stop_block']['r_out'] = 20.5
        a4 = joint(judge(arm_of(d, 'yam')), 'A4')
        self.assertEqual((a4['travel_deg'], a4['urdf_range_lost_deg']), (None, 0.0))
        d = stored_dump('yam')
        link(d, 'link_45')['stop_block']['half_deg'] = 172.5
        a4 = joint(judge(arm_of(d, 'yam')), 'A4')
        self.assertAlmostEqual(a4['urdf_range_lost_deg'], a4['urdf_range_deg'], places=9)
        # a pad outline that leaves the stop block (r 20 to 25.95) outside it by under 1 mm:
        # information, never the verdict; an outline round the whole block cuts nothing
        for half, cut in ((25.0, True), (26.0, False)):
            d = stored_dump('yam')
            link(d, 'link_45')['pad']['outline_xy'] = [[-half, -half], [half, -half],
                                                       [half, half], [-half, half]]
            r = judge(arm_of(d, 'yam'))
            self.assertEqual(joint(r, 'A4')['stop_block_cut_by_pad_chord'], cut, half)
            self.assertTrue(joint(r, 'A4')['passes'])

    def test_R3_28_single_turn_stop_on_a_joint_of_360_or_more(self):
        # no version plans a multi-turn stop: a joint of 360 deg or more with finite limits
        # passes with a single-turn stop inside them and fails with none
        ur = judge(stored_arm('ur5e'))
        self.assertGreaterEqual(joint(ur, 'A2')['urdf_range_deg'], 360.0)
        self.assertTrue(joint(ur, 'A2')['passes'])
        sawyer = judge(stored_arm('sawyer'))
        a7 = joint(sawyer, 'A7')                                 # right_j6, 540 deg
        self.assertEqual(a7['code'], NO_STOP_LAST)
        self.assertAlmostEqual(a7['urdf_range_deg'], 540.0, places=2)
        # with a planted single-turn stop it holds on the turns that fit +-270, and fails on
        # the placements no turn holds (Fable EXO-686)
        for x, ok in ((0, True), (104, True), (255, True), (106, False), (180, False),
                      (200, False)):
            d = plant_end_link(stored_dump('sawyer'), 348.00225 + x)
            a7 = joint(judge(arm_of(d, 'sawyer')), 'A7')
            self.assertEqual((a7['carrier'], a7['passes']), ('end_A7', ok), x)
            self.assertEqual(a7['code'], None if ok else OVERTRAVEL, x)


class CodexEXO642(unittest.TestCase):
    """Codex's must fix list for 7051a5b (EXO-642): CHECKLIST R3-29 to R3-38."""

    def test_R3_29_the_axis_sign_is_measured(self):
        # gen-v2 YAM, modules[0].axis_sign flipped on unchanged geometry: still holds
        d = stored_dump('yam', 'gen-v2')
        d['modules'][0]['axis_sign'] = -1
        r = judge(arm_of(d, 'yam'))
        self.assertEqual(r.verdict, PASS)
        self.assertFalse(joint(r, 'A1')['sign_matches_declared'])
        # the block mirrored to suit the declared sign: lower contact -180 against -150
        d['links'][0]['stop_block']['centre_deg'] = 363.00228507652495
        a1 = joint(judge(arm_of(d, 'yam')), 'A1')
        self.assertEqual(a1['code'], OVERTRAVEL)
        self.assertAlmostEqual(a1['travel_deg'][0], -179.99985, places=4)
        # Fable W3a: the sign set to +1 and A2's block moved to suit it: 210 deg below 0
        d = stored_dump('yam', 'gen-v2')
        d['modules'][1]['axis_sign'] = 1
        link(d, 'link_A23')['stop_block']['centre_deg'] = (2 * JOINT_STOP_CENTRE_DEG
                                                           - 93.00220905677705)
        a2 = joint(judge(arm_of(d, 'yam')), 'A2')
        self.assertEqual(a2['code'], OVERTRAVEL)
        self.assertAlmostEqual(a2['overtravel_deg'], 150.0, places=3)

    def test_R3_30_carrier_and_joint_by_module_index(self):
        # Gen3: joint_2's stop removed and its module relabelled joint_1 (continuous)
        d = stored_dump('kinova_gen3')
        d['links'][1]['stop_block'] = None
        d['modules'][1]['joint'] = 'joint_1'
        r = judge(arm_of(d, 'kinova_gen3'))
        a2 = joint(r, 'A2')
        self.assertEqual((a2['joint'], a2['declared_joint'], a2['code']),
                         ('joint_2', 'joint_1', NO_STOP))
        # A4 relabelled A2 with its stop removed: it does not borrow A2's link
        d = stored_dump('kinova_gen3')
        d['modules'][3]['label'] = 'A2'
        d['links'][3]['stop_block'] = None
        r = judge(arm_of(d, 'kinova_gen3'))
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(joint(r, 'joint_4')['code'], NO_STOP)
        # Fable W3b: A5's stop 30 deg too wide, the module relabelled joint6: still fails
        d = stored_dump('yam', 'gen-v2')
        link(d, 'link_A56')['stop_block']['half_deg'] -= 30.0
        d['modules'][4]['joint'] = 'joint6'
        self.assertEqual(joint(judge(arm_of(d, 'yam')), 'A5')['code'], OVERTRAVEL)

    def test_R3_31_a_stop_with_no_volume(self):
        d = stored_dump('ur3e')
        d['links'][0]['stop_block']['half_deg'] = 0
        r = judge(arm_of(d, 'ur3e'))
        self.assertEqual(failing(r), [('A1', NOT_SOLID)])
        self.assertIn('half width 0', reason(r, 'A1').text)
        d = stored_dump('yam')
        link(d, 'link_45')['stop_block']['half_deg'] = -7.4      # Fable EXO-688: negative
        self.assertEqual(joint(judge(arm_of(d, 'yam')), 'A4')['code'], NOT_SOLID)

    def test_R3_32_a_stop_off_its_pad(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['stop_block']['z'] = [-3.6, -1.0]            # 1 mm below its pad
        r = judge(arm_of(d, 'yam'))
        self.assertEqual(failing(r), [('A6', DETACHED)])
        self.assertAlmostEqual(reason(r, 'A6').numbers['gap_mm'], 1.0, places=9)

    def test_R3_33_the_travel_on_the_turn_that_fits(self):
        # Panda gen-v2 A4 (-176.001 / -3.999): a 20 deg travel -160 / -140 holds (it read as
        # "travel undefined" when both references lay in the wedge)
        d = stored_dump('franka_panda', 'gen-v2')
        d['links'][3]['stop_block'].update(centre_deg=138.00225, half_deg=162.5)
        a4 = joint(judge(arm_of(d, 'franka_panda')), 'A4')
        self.assertTrue(a4['passes'])
        self.assertEqual([round(v, 6) for v in a4['travel_deg']], [-160.0, -140.0])
        # Fable EXO-686: UR5e shoulder lift, every placement of its 330 deg arc fits +-360
        for x in (164, 166, 170, 180, 194, 196):
            d = stored_dump('ur5e')
            link(d, 'link_23')['stop_block']['centre_deg'] += x
            self.assertTrue(joint(judge(arm_of(d, 'ur5e')), 'A2')['passes'], x)
        # a +-200 deg joint with a travel [10, 190]
        u = urdf_with_limits({'shoulder_lift_joint': (-math.radians(200), math.radians(200))},
                             urdf_of('ur5e'), 'ur5e_200.urdf')
        d = stored_dump('ur5e')
        link(d, 'link_23')['stop_block'].update(half_deg=82.5,
                                                centre_deg=JOINT_STOP_CENTRE_DEG - 280.0)
        a2 = joint(judge(against(d, 'ur5e', u)), 'A2')
        self.assertTrue(a2['passes'])
        self.assertEqual([round(v, 6) for v in a2['travel_deg']], [10.0, 190.0])

    def test_R3_34_a_planner_window_never_decides(self):
        # Fable EXO-687 W6: UR5e A4 unedited holds; windows claimed around it change nothing,
        # malformed ones never raise
        for window in ([195.0, 360.0], [100.0, 300.0], [-360.0, -359.0], [None, None], [10.0],
                       'x', None):
            d = stored_dump('ur5e')
            d['planner_stop_windows_deg'] = {'A4': window}
            r = judge(arm_of(d, 'ur5e'))
            self.assertEqual((r.codes, joint(r, 'A4')['passes']), ([NO_STOP_LAST], True), window)

    def test_R3_35_a_revolute_joint_missing_a_bound_is_limited(self):
        # the URDF default for a bound left out is 0 (Codex, Fable W1): joint6 [0, 120] or
        # [-120, 0], still without a stop on gen-v0
        for bound, limits in (('lower', [0.0, 120.0002806121996]),
                              ('upper', [-120.0002806121996, 0.0])):
            u = edited_urdf('yam', lambda root: urdf_joint(root, 'joint6').find(
                'limit').attrib.pop(bound), 'no_%s.urdf' % bound)
            r = judge(against(stored_dump('yam'), 'yam', u))
            a6 = joint(r, 'A6')
            self.assertEqual((a6['code'], a6['urdf_limits_deg']), (NO_STOP_LAST, limits), bound)
        # without <limit>, a revolute joint's limits are unknown: NOT CHECKED, and the
        # arm with every other joint holding is not a pass
        u = edited_urdf('yam', lambda root: urdf_joint(root, 'joint6').remove(
            urdf_joint(root, 'joint6').find('limit')), 'no_limit.urdf')
        r = judge(against(stored_dump('yam', 'gen-v2'), 'yam', u))
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [LIMITS_UNKNOWN]))

    def test_R3_36_a_prismatic_joint_is_not_judged(self):
        u = edited_urdf('kinova_gen3', lambda root: urdf_joint(root, 'joint_2').set(
            'type', 'prismatic'), 'gen3_prismatic.urdf')
        r = judge(against(stored_dump('kinova_gen3'), 'kinova_gen3', u))
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [NOT_TURNING]))
        self.assertEqual(r.information['3b']['why'],
                         'not computed, joints that cannot be drawn: joint_2')
        a2 = joint(r, 'A2')
        self.assertEqual((a2['urdf_range_deg'], a2['urdf_limits_deg']), (None, None))
        # a FAIL elsewhere is still a FAIL
        d = stored_dump('kinova_gen3')
        d['links'][3]['stop_block'] = None
        r = judge(against(d, 'kinova_gen3', u))
        self.assertEqual((r.verdict, sorted(r.codes)), (FAIL, sorted([NOT_TURNING, NO_STOP])))

    def test_R3_37_a_bad_robot_mesh_leaves_3a_alone(self):
        folder = tempfile.mkdtemp(prefix='r3_mesh_')
        with open(os.path.join(folder, 'base.stl'), 'w') as fh:
            fh.write('solid base\nvertex BAD 0 0\nendsolid\n')
        r = judge(stored_arm('yam', 'gen-v2', robot_meshes=folder), 4)
        self.assertEqual((r.verdict, r.codes), (PASS, []))
        b = r.information['3b']
        self.assertEqual((b['computed'], b['robot_model']), (False, software.UNAVAILABLE))
        self.assertTrue(b['why'].startswith('robot model unavailable'))
        # Codex's partial mesh set (base and link4 only): PARTIAL, the two bodies still not
        # neighbours (the known base x link4 collision is found), the share said optimistic
        folder = tempfile.mkdtemp(prefix='r3_mesh_')
        for name in ('base.stl', 'link4.stl'):
            os.symlink(os.path.join(mesh_dir('yam'), name), os.path.join(folder, name))
        a = stored_arm('yam', 'gen-v2', robot_meshes=folder)
        robot, _src = a.robot_collision()
        self.assertTrue(robot.collides(YAM_ROBOT_ONLY_POSE_DEG))
        b = judge(a, 2).information['3b']
        self.assertEqual(b['robot_model'], software.PARTIAL)
        self.assertIn('optimistic', b['note'])

    def test_R3_38_a_plan_not_shown_to_be_for_this_urdf(self):
        d = stored_dump('yam', 'gen-v2')
        d['urdf_sha256'] = '0' * 64
        r = judge(arm_of(d, 'yam'))
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [NOT_THIS_URDF]))
        self.assertEqual(r.information['urdf_identity'], URDF_HASH_MISMATCH)
        d.pop('urdf_sha256')
        r = judge(arm_of(d, 'yam'))
        self.assertEqual((r.verdict, r.information['urdf_identity']),
                         (NOT_CHECKED, URDF_HASH_MISSING))


class FableEXO643(unittest.TestCase):
    """Fable's findings and tests for 7051a5b (EXO-684 to EXO-692): CHECKLIST R3-39 to
    R3-46."""

    def test_R3_39_placeholder_limits(self):
        # the corpus flag (limits_placeholder, EXO-527), never the wording of the notes; only
        # the comparison against the limits is NOT CHECKED (decided 2026-12-01): a joint its
        # stops hold is not judged against them, every other fault still FAILS
        # (the two arms frozen in fixtures/placeholder_limits: the live corpus is replacing
        # their limits)
        r = judge(placeholder_arm('arx_l5'))               # gen-v0: no stop on the last joint
        self.assertEqual((r.verdict, r.codes), (FAIL, [PLACEHOLDER] * 5 + [NO_STOP_LAST]))
        self.assertEqual(r.numbers['joints_passing'], 0)
        r = judge(placeholder_arm('arx_l5', plant_end_link(frozen_dump('arx_l5'))))
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [PLACEHOLDER] * 6))
        self.assertEqual(reason(r, 'A6').numbers['verdict_against_placeholders'], PASS)
        d = plant_end_link(frozen_dump('koch_v11'))
        d['end_link']['stop_block']['r_out'] = 20.5          # misses the joint stop
        r = judge(placeholder_arm('koch_v11', d))
        self.assertEqual((r.verdict, r.codes), (FAIL, [PLACEHOLDER] * 4 + [NOT_ENGAGED]))
        r = judge(placeholder_arm('arx_l5', plant_end_link(frozen_dump('arx_l5')),
                                  limits_placeholder=False))
        self.assertEqual(r.verdict, PASS)
        r = judge(with_entry('yam', stored_dump('yam', 'gen-v2'), limits_placeholder=True,
                             notes=['nothing about limits']))
        self.assertEqual(r.codes, [PLACEHOLDER] * 6)

    def test_R3_40_modules_missing_or_beyond_the_robot(self):
        d = stored_dump('yam')
        d['modules'] = d['modules'][:-1]
        r = judge(arm_of(d, 'yam'))
        self.assertEqual((r.verdict, r.codes), (FAIL, [NO_MODULE]))
        self.assertEqual((r.numbers['joints_passing'], r.numbers['joints_total']), (5, 6))
        self.assertEqual(joint(r, 'joint6')['travel_state'], 'no module')
        d = stored_dump('yam', 'gen-v2')
        d['modules'].append(copy.deepcopy(d['modules'][-1]))
        d['modules'][-1]['label'] = 'A7'
        r = judge(arm_of(d, 'yam'))
        self.assertEqual((r.verdict, r.codes), (FAIL, [EXTRA_MODULE]))

    def test_R3_41_3b_population(self):
        # Codex's three Sawyer cases: blocks filling the circle, a stop that does not engage,
        # and a travel off the limits
        d = stored_dump('sawyer')
        d['links'][0]['stop_block']['half_deg'] = 173.0
        r = judge(arm_of(d, 'sawyer'), 4)
        self.assertEqual(joint(r, 'A1')['code'], FILLS_CIRCLE)
        b = r.information['3b']
        self.assertEqual((b['computed'], b['share_robot_also_reaches']), (False, None))
        self.assertEqual(b['population'][0]['drawn'], software.EMPTY)
        d = stored_dump('sawyer')
        d['links'][0]['stop_block'].update(r_out=20.5, half_deg=160.0)
        b = judge(arm_of(d, 'sawyer'), 4).information['3b']
        self.assertEqual((b['population'][0]['drawn'], b['population'][0]['interval_deg']),
                         (software.FREE_RANGE, (-174.76931624875502, 174.76931624875502)))
        u = urdf_with_limits({'right_j0': (math.radians(170), math.radians(175))},
                             urdf_of('sawyer'), 'sawyer_j0.urdf')
        b = judge(against(stored_dump('sawyer'), 'sawyer', u), 4).information['3b']
        self.assertEqual((b['computed'], b['population'][0]['drawn']), (False, software.EMPTY))
        self.assertIn('undefined', b['why'])
        # a held stop: its travel inside the limits; a continuous joint: one turn
        b = judge(stored_arm('sawyer'), 1).information['3b']
        self.assertEqual(b['population'][1]['drawn'], software.BOUNDED)
        self.assertEqual(b['population'][1]['interval_deg'],
                         (-209.0002938770715, 120.9997061229285))
        self.assertEqual(b['population'][6]['interval_deg'],
                         (-270.0006313774491, 270.0006313774491))
        b = judge(stored_arm('kinova_gen3'), 1).information['3b']
        self.assertEqual(b['population'][0], {'joint': 'joint_1', 'drawn': software.FREE_RANGE,
                                              'interval_deg': (-180.0, 180.0)})
        self.assertIn('conditioned_on', b)

    def test_R3_42_tolerance_from_both_sides(self):
        # YAM gen-v0 joint4 sits exactly on both limits: 5e-7 deg past one holds, 2e-6 fails
        self.assertEqual(OVERTRAVEL_TOL_DEG, 1e-6)
        for delta, ok in ((5e-7, True), (-5e-7, True), (2e-6, False), (-2e-6, False)):
            d = stored_dump('yam')
            link(d, 'link_45')['stop_block']['centre_deg'] += delta
            a4 = joint(judge(arm_of(d, 'yam')), 'A4')
            self.assertAlmostEqual(a4['overtravel_deg'], abs(delta), places=12)
            self.assertEqual(a4['code'], None if ok else OVERTRAVEL, delta)

    def test_R3_43_a_middle_joint_with_nothing_on_its_rotor(self):
        d = stored_dump('yam')
        d['links'] = [L for L in d['links'] if L['name'] != 'link_34']
        r = judge(arm_of(d, 'yam'))
        self.assertEqual(r.codes, [NO_STOP, NO_STOP_LAST])
        self.assertIn('no link sits on its rotor', reason(r, 'A3').text)

    def test_R3_44_a_continuous_joint_with_a_stop(self):
        d = stored_dump('kinova_gen3')
        d['links'][0]['stop_block'] = {'centre_deg': 348.00225, 'half_deg': 7.5, 'r_in': 20.0,
                                       'r_out': 26.0, 'z': [-3.6, 0.0]}
        r = judge(arm_of(d, 'kinova_gen3'))
        a1 = joint(r, 'A1')
        self.assertEqual((r.verdict, a1['travel_state'], a1['overtravel_deg']),
                         (PASS, 'held', 0.0))
        self.assertAlmostEqual(a1['urdf_range_lost_deg'], 30.0, places=9)

    def test_R3_45_a_refused_end_link_is_its_carrier(self):
        # gen-v3 Panda: the planner refused its end link (EXO-653 names it as the carrier)
        r = judge(load_arm(os.path.join(REPO, 'scores', 'gen-v3__criteria-v0__scorer-3',
                                        'dumps', 'franka_panda.plan.json')))
        self.assertEqual(r.codes, [NO_STOP])
        self.assertIn('carrier was refused', reason(r, 'A7').text)
        # gen-v3 YAM: every stated window matches the measured travel, 6 of 6 hold
        r = judge(load_arm(os.path.join(REPO, 'scores', 'gen-v3__criteria-v0__scorer-3',
                                        'dumps', 'yam.plan.json'), robot_meshes=False))
        self.assertEqual(r.verdict, PASS)
        self.assertTrue(all(j['planner_window_matches'] for j in r.information['joints']))

    def test_R3_46_every_joint_reports_its_turn_and_margin(self):
        r = judge(stored_arm('yam', 'gen-v2'))
        for j in r.information['joints']:
            self.assertEqual((j['turn_index'], len(j['turns_that_fit'])), (0, 1), j['module'])
            self.assertTrue(all(abs(m) < 1e-9 for m in j['margin_to_limits_deg']), j['module'])



def own_joint_stop(d, i, a, b, sign, lower, carrier):
    """Module i's own joint stop of arc a deg (EXO-736) and its carrier's link block of arc b
    deg, placed so the lower contact is `lower` (closed form: c = m - s (lower - (a + b) / 2))."""
    m = JOINT_STOP_CENTRE_DEG
    d['modules'][i]['joint_stop'] = {'centre_deg': m, 'arc_deg': a, 'lo_deg': m - a / 2.0,
                                     'hi_deg': m + a / 2.0, 'r_in': 21.05, 'r_out': 27.0,
                                     'z': [-4.0, -0.4], 'shape': 'plain'}
    sb = carrier['stop_block']
    sb['half_deg'] = b / 2.0
    sb['centre_deg'] = (m - sign * (lower - (a + b) / 2.0)) % 360.0
    return documented_joint_stops(d)            # once one module has a record, all must


class PerJointStops(unittest.TestCase):
    """3a on each module's own joint stop (EXO-736: the 330 deg cap removed, the module an
    output of the generator)."""

    def test_R3_47_a_332_deg_joint_held_at_its_limits_by_equal_blocks(self):
        base = stored_arm('franka_panda', 'gen-v2')
        r0 = base.stops()[0]
        lo, hi = r0['urdf_lower_deg'], r0['urdf_upper_deg']
        a = (360.0 - (hi - lo)) / 2.0
        d = stored_dump('franka_panda', 'gen-v2')
        own_joint_stop(d, 0, a, a, r0['sign'], lo, d['links'][0])
        r = judge(arm_of(d, 'franka_panda'))
        self.assertEqual(r.verdict, PASS, r.codes)
        self.assertTrue(all(abs(m) < 1e-9 for m in joint(r, 'A1')['margin_to_limits_deg']))
        # declared 30 deg, drawn 20: the joint stop is no block, nothing holds the joint
        d['modules'][0]['joint_stop']['arc_deg'] = 30.0
        r = judge(arm_of(d, 'franka_panda'))
        self.assertEqual(joint(r, 'A1')['code'], NOT_SOLID)
        self.assertIn('joint stop of module A1', reason(r, 'A1').text)

    def test_R3_48_a_350_deg_joint_and_two_90_deg_blocks(self):
        base = stored_arm('yam', 'gen-v2')
        u = urdf_with_limits({'joint1': (-math.radians(175.0), math.radians(175.0))},
                             base.urdf_path, 'yam_350.urdf')
        d = stored_dump('yam', 'gen-v2')
        own_joint_stop(d, 0, 5.0, 5.0, base.stops()[0]['sign'], -175.0, d['links'][0])
        own_joint_stop(d, 4, 90.0, 90.0, base.stops()[4]['sign'], -90.0, d['links'][4])
        r = judge(arm_of(judged_against(d, u), 'yam', urdf_path=u))
        self.assertEqual(r.verdict, PASS, r.codes)
        self.assertEqual(joint(r, 'A1')['travel_deg'], [-175.0, 175.0])
        a5 = joint(r, 'A5')['travel_deg']
        self.assertAlmostEqual(a5[0], -90.0, places=9)
        self.assertAlmostEqual(a5[1], 90.0, places=9)
        # the same blocks one degree wider apart: 3a sees the overtravel
        own_joint_stop(d, 0, 4.0, 5.0, base.stops()[0]['sign'], -175.0, d['links'][0])
        r = judge(arm_of(judged_against(d, u), 'yam', urdf_path=u))
        self.assertEqual(joint(r, 'A1')['code'], OVERTRAVEL)

    def test_R3_49_blocks_filling_the_circle_named_with_their_own_arcs(self):
        d = stored_dump('franka_panda', 'gen-v2')
        own_joint_stop(d, 0, 200.0, 170.0, 1, 0.0, d['links'][0])
        r = judge(arm_of(d, 'franka_panda'))
        self.assertEqual(joint(r, 'A1')['code'], FILLS_CIRCLE)
        self.assertIn('the joint stop (200.000 deg)', reason(r, 'A1').text)

    def test_R3_50_a_real_round_4_plan(self):
        # iiwa 14 planned by the planner after the cap (fixtures/dumps_round4 in common): equal
        # blocks of 15 and 60 deg; read as the fixed 15 deg block it would pass its limits
        d = stored_dump('kuka_iiwa14', 'round-4')
        self.assertEqual(judge(arm_of(d, 'kuka_iiwa14')).verdict, PASS)
        for m in d['modules']:
            del m['joint_stop']
        r = judge(arm_of(d, 'kuka_iiwa14'))
        self.assertEqual(sorted(m for m, c in failing(r)), ['A2', 'A4', 'A6'])
        self.assertEqual(set(c for _m, c in failing(r)), set([OVERTRAVEL]))

    def test_R3_52_a_malformed_mesh_scale_leaves_3a_alone(self):
        # Codex EXO-877 item 7 (lib_scale.py): scale="1 1" on YAM's base mesh turned 3a's PASS
        # into ERROR (IndexError in the robot model); now 3b is unavailable, named
        base = stored_arm('yam', 'gen-v2')
        with open(base.urdf_path) as fh:
            text = fh.read()
        u = os.path.join(tempfile.mkdtemp(prefix='r3_scale_'), 'yam.urdf')
        with open(u, 'w') as fh:
            fh.write(text.replace('filename="assets/base.stl" scale="1 1 1"',
                                  'filename="assets/base.stl" scale="1 1"'))
        arm = arm_of(judged_against(stored_dump('yam', 'gen-v2'), u), 'yam', urdf_path=u,
                     robot_meshes=mesh_dir('yam'))
        r = judge(arm, 4)
        self.assertEqual((r.verdict, r.codes), (PASS, []))
        b = r.information['3b']
        self.assertEqual((b['computed'], b['robot_model']), (False, software.UNAVAILABLE))
        self.assertIn('mesh scale', b['why'])
        # an error inside 3b itself is reported there, never raised past 3a
        saved = software.draw
        software.draw = lambda *a: 1 / 0
        try:
            r = judge(stored_arm('yam', 'gen-v2', robot_meshes=mesh_dir('yam')), 4)
        finally:
            software.draw = saved
        self.assertEqual((r.verdict, r.codes), (PASS, []))
        self.assertIn('ZeroDivisionError', r.information['3b']['why'])

    def test_R3_53_one_module_without_its_record_is_no_stop(self):
        # EXO-845 W2 (make_missing_record_dump.py): A1's stator block 3 deg wide holds the
        # joint at -171 / +171 against the URDF's -170 / +170: FAIL; with that record deleted
        # (six modules keep theirs) A1 was read as the documented 15 deg block, -165 / +165,
        # and the arm was REPRODUCED
        d = stored_dump('kuka_iiwa14', 'round-4')
        js = d['modules'][0]['joint_stop']
        js.update(arc_deg=3.0, lo_deg=js['centre_deg'] - 1.5, hi_deg=js['centre_deg'] + 1.5)
        self.assertEqual(failing(judge(arm_of(d, 'kuka_iiwa14'))), [('A1', OVERTRAVEL)])
        del d['modules'][0]['joint_stop']
        r = judge(arm_of(d, 'kuka_iiwa14'))
        self.assertEqual(failing(r), [('A1', NOT_SOLID)])
        self.assertIn('no joint_stop record while 6 other modules', reason(r, 'A1').text)

    def test_R3_51_a_joint_stop_in_the_bearing_seat_holds_nothing(self):
        # Codex EXO-877 item 3 (st_stops.py): A2's joint stop at r 19.5 to 21.04 stands in the
        # bearing seat (r 21.05), on no stator material; it passed 3a
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop'].update(r_in=19.5, r_out=21.04)
        d['links'][1]['stop_block'].update(r_in=20.0, r_out=21.04)
        r = judge(arm_of(d, 'kuka_iiwa14'))
        self.assertEqual(failing(r), [('A2', NOT_SOLID)])
        self.assertIn('stands off the stator', reason(r, 'A2').text)
        # its centre written 360 deg round is the same block (Codex item 6: it failed 3a)
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop']['centre_deg'] -= 360.0
        self.assertEqual(judge(arm_of(d, 'kuka_iiwa14')).verdict, PASS)


if __name__ == '__main__':
    unittest.main()
