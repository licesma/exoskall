"""EXO-535: planted faults the criteria v0 scorer must catch, on the real YAM plan.

    python3 -I tools/test_score_arm.py [-v]

Base: the gen-v0 YAM plan dump committed under scores/gen-v0__criteria-v0/dumps/yam.plan.json
(override with EXO535_YAM_DUMP). Each test changes ONE thing in a copy of the dump or of
the URDF and checks that the rule it breaks now fails, by name, while the base passed that
rule. Rule 4 runs with fewer samples here (stated in `setUpModule`); the planted collision
sits where those samples reach it.
"""
import copy
import json
import math
import os
import re
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import score_arm as S  # noqa: E402

DUMP = os.environ.get('EXO535_YAM_DUMP', os.path.join(
    REPO, 'scores', 'gen-v0__criteria-v0', 'dumps', 'yam.plan.json'))
CORPUS = os.path.join(REPO, 'arms', 'corpus.json')
YAM_URDF = os.path.join(REPO, 'yam', 'yam.urdf')
BASE, ENTRY = None, None
TMP = tempfile.mkdtemp(prefix='exo535_test_')


def setUpModule():
    global BASE, ENTRY
    with open(DUMP) as fh:
        BASE = json.load(fh)
    with open(CORPUS) as fh:
        ENTRY = [a for a in json.load(fh)['arms'] if a['key'] == 'yam'][0]
    # smaller rule 4 sample for the tests (the corpus run uses the module defaults)
    S.RANDOM_POSES = 40
    S.PAIR_STEP_DEG = 30.0


def urdf_with(limits, name='t.urdf'):
    """A scratch copy of yam.urdf with some joints' limits replaced (rad)."""
    with open(YAM_URDF) as fh:
        t = fh.read()
    for jn, (lo, hi) in limits.items():
        i = t.index('<joint name="%s"' % jn)
        j = t.index('</joint>', i)
        seg = re.sub(r'lower="[^"]*"', 'lower="%r"' % lo, t[i:j])
        seg = re.sub(r'upper="[^"]*"', 'upper="%r"' % hi, seg)
        t = t[:i] + seg + t[j:]
    p = os.path.join(TMP, name)
    with open(p, 'w') as fh:
        fh.write(t)
    return p


NARROW = dict(('joint%d' % k, (-math.radians(5), math.radians(5))) for k in (1, 4, 5, 6))
NARROW.update({'joint2': (0.0, math.radians(5)), 'joint3': (0.0, math.radians(5))})


def model_of(dump, urdf=YAM_URDF):
    u = S.Urdf(urdf)
    return S.Model(dump, u, ENTRY), u


def link(dump, name):
    return [L for L in dump['links'] if L['name'] == name][0]


def mod(dump, lab):
    return [m for m in dump['modules'] if m['label'] == lab][0]


class Base(unittest.TestCase):
    """What the unmodified plan scores, rule by rule (the YAM validation, EXO-535)."""

    def test_base(self):
        d = copy.deepcopy(BASE)
        m, u = model_of(d)
        self.assertTrue(S.rule1(d, m, None)['pass'])
        r2 = S.rule2(d, m, u, ENTRY)
        self.assertTrue(r2['axes']['pass'])
        self.assertFalse(r2['end_mount']['pass'])          # gen-v0 has no end mount
        self.assertFalse(r2['encoder']['pass'])            # joint6: no stop, no zero reference
        r3 = S.rule3(d, m, u)
        self.assertEqual([j['pass'] for j in r3['joints']], [True] * 5 + [False])
        r5 = S.rule5(d, m)
        covered = [r for r in r5['reasons'] if 'M3' in r]
        self.assertEqual(len(covered), 2)                  # link_Y12 over two rotor screws
        self.assertTrue(all('link_12' in r for r in covered))
        self.assertTrue(any('90 deg' in r for r in covered))
        self.assertTrue(any('180 deg' in r for r in covered))


class PlantedFaults(unittest.TestCase):

    def test_axis_moved_off_its_line(self):
        d = copy.deepcopy(BASE)
        m3 = mod(d, 'A3')
        x = [m3['R'][i][0] for i in range(3)]            # module x, square to its axis
        m3['t'] = [m3['t'][i] + 0.5 * x[i] for i in range(3)]
        m, u = model_of(d)
        r2 = S.rule2(d, m, u, ENTRY)
        self.assertFalse(r2['axes']['pass'])
        self.assertTrue(any('A3' in r and 'off its axis line' in r for r in r2['axes']['reasons']))

    def test_axis_tilted(self):
        d = copy.deepcopy(BASE)
        m5 = mod(d, 'A5')
        R = tuple(tuple(r) for r in m5['R'])
        m5['R'] = [list(r) for r in S.mm(S.rod((1.0, 0.0, 0.0), 0.002), R)]
        m, u = model_of(d)
        self.assertFalse(S.rule2(d, m, u, ENTRY)['axes']['pass'])

    def test_link_cut_short_face_entry(self):
        d = copy.deepcopy(BASE)
        sg = link(d, 'link_56')['centre_line'][-1]
        v = [sg['p1'][i] - sg['p0'][i] for i in range(3)]
        L = math.sqrt(sum(c * c for c in v))
        sg['p1'] = [sg['p1'][i] - v[i] * 10.0 / L for i in range(3)]
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertFalse(r1['pass'])
        self.assertTrue(any('link_56' in r and 'outside the landing plate' in r
                            for r in r1['reasons']))

    def test_link_cut_short_edge_entry(self):
        d = copy.deepcopy(BASE)
        sg = link(d, 'link_23')['centre_line'][-1]
        v = [sg['p1'][i] - sg['p0'][i] for i in range(3)]
        L = math.sqrt(sum(c * c for c in v))
        sg['p1'] = [sg['p1'][i] - v[i] * 60.0 / L for i in range(3)]
        m, u = model_of(d)
        self.assertFalse(S.rule1(d, m, None)['pass'])

    def test_link_with_a_gap(self):
        d = copy.deepcopy(BASE)
        cl = link(d, 'link_45')['centre_line']
        del cl[1]                                          # drop the plan turn
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertFalse(r1['pass'])
        self.assertTrue(any('breaks' in r for r in r1['reasons']))

    def test_refusal_and_crash_fail_rule1(self):
        d = copy.deepcopy(BASE)
        link(d, 'link_34')['status'] = 'refused'
        d['failures'] = [{'kind': 'refusal', 'where': 'link_34', 'message': 'planted'},
                         {'kind': 'crash', 'where': 'first module seed', 'message': 'planted'}]
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertFalse(r1['pass'])
        self.assertIn('R1 link refused', r1['codes'])
        self.assertIn('R1 crash: first-joint seed (first_hint, EXO-524)', r1['codes'])
        r3 = S.rule3(d, m, u)
        self.assertFalse([j for j in r3['joints'] if j['module'] == 'A3'][0]['pass'])

    def test_collision_inside_a_joint_range(self):
        # baseline: every joint narrowed to a few degrees, rule 4 finds nothing
        d = copy.deepcopy(BASE)
        m, u = model_of(d, urdf_with(NARROW, 'narrow.urdf'))
        r4 = S.rule4(d, m, u, S.rule3(d, m, u))
        self.assertTrue(r4['pass'], r4['reasons'][:3])
        # planted: joint5's range opened to -30 deg, where link_45 and link_56 meet
        lim = dict(NARROW)
        lim['joint5'] = (-math.radians(30), math.radians(5))
        m, u = model_of(d, urdf_with(lim, 'j5.urdf'))
        r4 = S.rule4(d, m, u, S.rule3(d, m, u))
        self.assertFalse(r4['pass'])
        self.assertEqual(r4['home_collisions'], [])
        self.assertTrue(any('link_45' in w['pair'] and 'link_56' in w['pair']
                            and -30 <= w['pose_deg'][4] <= -10 for w in r4['witnesses']))

    def test_body_placed_in_collision(self):
        d = copy.deepcopy(BASE)
        a1, a2 = mod(d, 'A1'), mod(d, 'A2')
        # module A2's stator side pushed 30 mm toward module A1
        dv = [a1['t'][i] - a2['t'][i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in dv))
        a2['t'] = [a2['t'][i] + dv[i] * 30.0 / n for i in range(3)]
        m, u = model_of(d, urdf_with(NARROW, 'narrow.urdf'))
        r4 = S.rule4(d, m, u, S.rule3(d, m, u))
        self.assertFalse(r4['pass'])
        self.assertTrue(r4['home_collisions'])

    def test_web_under_3(self):
        d = copy.deepcopy(BASE)
        P = link(d, 'link_23')['plate']
        k = 0.97
        P['outline_xy'] = [[x * k, y * k] for x, y in P['outline_xy']]
        for sg in P['outline']:
            for key in ('p0', 'pm', 'p1', 'c'):
                if key in sg:
                    sg[key] = [sg[key][0] * k, sg[key][1] * k]
            if 'r' in sg:
                sg['r'] = sg['r'] * k
        m, u = model_of(d)
        r5 = S.rule5(d, m)
        self.assertTrue(any('link_23: web' in r for r in r5['reasons']))
        self.assertIn('R5 web under 3.0', r5['codes'])

    def test_ring_under_2(self):
        d = copy.deepcopy(BASE)
        d['module']['inserts']['radius'] = 27.0
        m, u = model_of(d)
        self.assertIn('R5 screw ring under 2.0', S.rule5(d, m)['codes'])

    def test_bend_radius(self):
        d = copy.deepcopy(BASE)
        link(d, 'link_45')['section']['width'] = 54.0     # inside wall 5.0 -> 4.0
        m, u = model_of(d)
        self.assertIn('R5 bend radius', S.rule5(d, m)['codes'])

    def test_missing_stop(self):
        d = copy.deepcopy(BASE)
        link(d, 'link_12')['stop_block'] = None
        m, u = model_of(d)
        r3 = S.rule3(d, m, u)
        j1 = [j for j in r3['joints'] if j['module'] == 'A1'][0]
        self.assertFalse(j1['pass'])
        self.assertIn('R3 no stop block', j1['codes'])
        self.assertFalse(S.rule2(d, m, u, ENTRY)['encoder']['pass'])

    def test_stop_at_the_wrong_angle(self):
        d = copy.deepcopy(BASE)
        link(d, 'link_45')['stop_block']['centre_deg'] += 3.0
        m, u = model_of(d)
        j4 = [j for j in S.rule3(d, m, u)['joints'] if j['module'] == 'A4'][0]
        self.assertFalse(j4['pass'])
        self.assertIn('R3 stop not at the URDF limit', j4['codes'])

    def test_stop_that_does_not_engage(self):
        d = copy.deepcopy(BASE)
        link(d, 'link_45')['stop_block']['r_out'] = 20.5   # Codex EXO-516: misses 21.05
        m, u = model_of(d)
        j4 = [j for j in S.rule3(d, m, u)['joints'] if j['module'] == 'A4'][0]
        self.assertIn('R3 stop blocks do not engage', j4['codes'])

    def test_limits_come_from_the_urdf(self):
        # the plan is unchanged; the URDF asks for less travel than the stops give
        d = copy.deepcopy(BASE)
        m, u = model_of(d, urdf_with({'joint4': (-math.radians(90), math.radians(90))},
                                     'j4.urdf'))
        j4 = [j for j in S.rule3(d, m, u)['joints'] if j['module'] == 'A4'][0]
        self.assertFalse(j4['pass'])
        # and a joint over the 330 deg cap fails by its class, with the degrees lost
        m, u = model_of(d, urdf_with({'joint1': (-3.0, 3.0)}, 'j1.urdf'))
        j1 = [j for j in S.rule3(d, m, u)['joints'] if j['module'] == 'A1'][0]
        self.assertIn('R3 over the 330 deg cap, under 360', j1['codes'])
        self.assertGreater(j1['range_lost_deg'], 21.0)

    def test_screw_head_covered(self):
        # a wall planted on link_23's own rotor pad, over the M3 hole at 0 deg
        d = copy.deepcopy(BASE)
        m, u = model_of(d)
        before = [r for r in S.rule5(d, m)['reasons'] if 'link_23' in r and 'M3' in r]
        self.assertEqual(before, [])
        L = link(d, 'link_23')
        fa = L['frame_a']
        R, t = fa['R'], fa['t']

        def w(p):
            return [t[i] + sum(R[i][k] * p[k] for k in range(3)) for i in range(3)]
        # a short ribbon piece standing on the pad over the hole at 0 deg (z 8 .. 16)
        L['centre_line'].insert(0, {'type': 'line', 'p0': w([11.0, 0.0, 8.0]),
                                    'p1': w([11.0, 0.0, 16.0]),
                                    'n0': [R[i][0] for i in range(3)],
                                    'n1': [R[i][0] for i in range(3)]})
        m, u = model_of(d)
        r5 = S.rule5(d, m)
        self.assertTrue(any('link_23' in r and 'M3 at 0 deg' in r for r in r5['reasons']))

    def test_end_mount_checked_both_ways(self):
        d = copy.deepcopy(BASE)
        u = S.Urdf(YAM_URDF)
        T = u.link_frame(ENTRY['tip_link'], {})
        d['end_mount'] = {'joint': 'A6', 'R': [list(r) for r in T[0]], 't': list(T[1])}
        m, _u = model_of(d)
        self.assertTrue(S.rule2(d, m, u, ENTRY)['end_mount']['pass'])
        d['end_mount']['t'] = [T[1][0] + 1.0, T[1][1], T[1][2]]
        self.assertFalse(S.rule2(d, m, u, ENTRY)['end_mount']['pass'])

    def test_configuration_coverage_is_exact(self):
        # joint5 widened to +-2.5 rad: the device keeps [-90, 90] of 286.5 deg
        d = copy.deepcopy(BASE)
        m, u = model_of(d, urdf_with({'joint5': (-2.5, 2.5)}, 'j5w.urdf'))
        r3 = S.rule3(d, m, u)
        ws = S.Workspace(m, u, ENTRY, r3)
        rnd = S.random.Random(1)
        n = 4000
        inside = sum(1 for _ in range(n) if ws.to_box(
            [rnd.uniform(a, b) for a, b in ws.robot_iv]) is not None)
        self.assertAlmostEqual(inside / float(n), 180.0 / math.degrees(5.0), delta=0.03)

    def test_rule3a_overtravel_v1(self):
        # criteria v1: no stop may let a joint pass a URDF limit; a capped joint is inside
        d = copy.deepcopy(BASE)
        m, u = model_of(d, urdf_with({'joint4': (-math.radians(90), math.radians(90)),
                                      'joint1': (-3.0, 3.2)}, 'v1.urdf'))
        r3a = S.rule3a(S.rule3(d, m, u))
        by = dict((j['module'], j) for j in r3a['joints'])
        self.assertFalse(by['A4']['passes'])                 # stops at -97, URDF -90
        self.assertAlmostEqual(by['A4']['overtravel_deg'], 7.0, places=3)
        self.assertTrue(by['A1']['passes'])                  # stops -150 / 180 inside -172 / 183
        self.assertFalse(by['A6']['passes'])                 # last joint: no stop at all
        self.assertFalse(r3a['pass'])
        m, u = model_of(d)
        by = dict((j['module'], j) for j in S.rule3a(S.rule3(d, m, u))['joints'])
        self.assertEqual([by['A%d' % k]['passes'] for k in range(1, 7)], [True] * 5 + [False])

    def test_roll_turns_the_section(self):
        # gen-v1 routes may roll the section along a straight (one twist zone)
        d = copy.deepcopy(BASE)
        L = link(d, 'link_23')
        sg = L['centre_line'][0]
        sg['roll_rad'] = [0.0, 0.5]
        (n0, n1), = S.transported(L)
        tt = S.unit(S.sub(tuple(sg['p1']), tuple(sg['p0'])))
        self.assertAlmostEqual(S.dot(n0, n1), math.cos(0.5), places=9)
        self.assertAlmostEqual(S.dot(S.cross(n0, n1), tt), math.sin(0.5), places=9)
        self.assertGreaterEqual(len(S.ribbon_pieces(L)), 29)      # one piece per degree
        walk = S.section_walk(L, 10.0)
        self.assertAlmostEqual(S.dot(walk[-1][2], n1), 1.0, places=9)

    def test_gjk_basics(self):
        I = S.I3
        a = S.Prim('box', (1.0, 1.0, 1.0), I, (0.0, 0.0, 0.0))
        b = S.Prim('box', (1.0, 1.0, 1.0), I, (1.85, 0.0, 0.0))     # 0.15 deep
        c = S.Prim('box', (1.0, 1.0, 1.0), I, (1.95, 0.0, 0.0))     # 0.05 deep: under tol
        T = (I, (0.0, 0.0, 0.0))
        self.assertTrue(S.prims_overlap(a, T, b, T))
        self.assertFalse(S.prims_overlap(a, T, c, T))
        cyl = S.Prim('cyl', (1.0, -1.0, 1.0), I, (0.0, 0.0, 0.0))
        far = S.Prim('cyl', (1.0, -1.0, 1.0), I, (1.5, 1.5, 0.0))     # 2.12 apart, r 1 + 1
        self.assertFalse(S.prims_overlap(cyl, T, far, T))
        near = S.Prim('cyl', (1.0, -1.0, 1.0), I, (1.3, 1.3, 0.0))    # 1.84 apart
        self.assertTrue(S.prims_overlap(cyl, T, near, T))


if __name__ == '__main__':
    unittest.main()
