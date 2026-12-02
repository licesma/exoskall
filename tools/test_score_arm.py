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
        # every link plans and is one body; gen-v0 plans no end link: rule 2c's (owner, 2026-12-01)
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
        self.assertTrue(any('link_56' in r and 'no material joins' in r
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
        d['failures'] = []                  # the scorer must not need the failure list
        d['seed'] = {'crash_without_seed': 'planted', 'events': [{'joint': 'A1'}]}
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
        # the plate rim pulled in toward the inserts (plan geometry; the module dimensions are
        # the scorer's own, a changed module record in the dump moves nothing)
        d = copy.deepcopy(BASE)
        P = link(d, 'link_45')['plate']
        k = 0.8
        P['outline_xy'] = [[x * k, y * k] for x, y in P['outline_xy']]
        for sg in P['outline']:
            for key in ('p0', 'pm', 'p1', 'c'):
                if key in sg:
                    sg[key] = [sg[key][0] * k, sg[key][1] * k]
            if 'r' in sg:
                sg['r'] = sg['r'] * k
        m, u = model_of(d)
        self.assertIn('R5 screw ring under 2.0', S.rule5(d, m)['codes'])
        d2 = copy.deepcopy(BASE)
        d2['module']['inserts']['radius'] = 27.0
        m2, _u = model_of(d2)
        self.assertNotIn('R5 screw ring under 2.0', S.rule5(d2, m2)['codes'])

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
        # a declared frame is not a mount (Codex EXO-579 finding 4)
        d = copy.deepcopy(BASE)
        u = S.Urdf(YAM_URDF)
        T = u.link_frame(S.flange_link(u, ENTRY), {})
        d['end_mount'] = {'joint': 'A6', 'R': [list(r) for r in T[0]], 't': list(T[1])}
        m, _u = model_of(d)
        self.assertFalse(S.rule2(d, m, u, ENTRY)['end_mount']['pass'])
        # a physical one: a pad on the last rotor and a ribbon reaching the flange frame
        F = m.frames[-1]
        tip = S.mtv(F[0], S.sub(T[1], F[1]))
        n = S.col(F[0], 0)
        d['end_mount'] = {
            'joint': 'A6', 'frame_a': {'R': [list(r) for r in F[0]], 't': list(F[1])},
            'pad': {'r': 26.0, 'z': [0.0, 8.0]},
            'section': {'width': 20.0, 'thickness': 8.0},
            'centre_line': [{'type': 'line', 'p0': list(S.xf(F, (0.0, 0.0, 4.0))),
                             'p1': list(T[1]), 'n0': list(n), 'n1': list(n)}],
            'flange': {'R': [list(r) for r in T[0]], 't': list(T[1])}}
        r = S.rule2(d, m, u, ENTRY)['end_mount']
        self.assertTrue(r['pass'], r)
        d['end_mount']['flange']['t'] = [T[1][0] + 1.0, T[1][1], T[1][2]]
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


DUMPS = os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps')


def corpus_dump(key):
    with open(os.path.join(DUMPS, key + '.plan.json')) as fh:
        d = json.load(fh)
    with open(CORPUS) as fh:
        e = [a for a in json.load(fh)['arms'] if a['key'] == key][0]
    u = S.Urdf(os.path.join(REPO, e['urdf']))
    return d, e, u


class CodexAudit(unittest.TestCase):
    """Regression fixtures from the Codex scorer audit (EXO-579, EXO-581), each built the way
    its reproduction script in /tmp/codex_exo/scratch_scorer builds it."""

    def test_counterfeit_piper_fails(self):
        # false_verdict.py: failures removed, an extra A6-to-A6 link, a declared mount, a stop
        # 6 mm short of its partner
        d, e, u = corpus_dump('piper')
        d['failures'] = []
        m0 = d['modules'][-1]
        f = S.frame_of(m0)
        tip = u.link_frame(e['tip_link'], {})
        d['end_mount'] = dict(joint=m0['label'], R=tip[0], t=tip[1])
        L = copy.deepcopy(d['links'][-1])
        L.update(name='counterfeit', a=m0['label'], b=m0['label'], attach='edge')
        L['section'].update(width=4, thickness=4)
        L['pad'].update(outline=None, outline_xy=None, r=26, z=[0, 8])
        normal = S.mv(f[0], (1, 0, 0))
        L['centre_line'] = [dict(type='line', p0=S.xf(f, (22, 10, 4)), p1=S.xf(f, (22, 10, 52)),
                                 n0=normal, n1=normal)]
        L['plate'].update(R=m0['R'], origin=m0['t'], z=[48, 56], free_face_z=48,
                          mating_face_z=56, outline=None,
                          outline_xy=[[-34, -34], [34, -34], [34, 34], [-34, 34]])
        L['stop_block'].update(m0['planner_stop'], r_in=12, r_out=15)
        d['links'].append(L)
        m = S.Model(d, u, e)
        r1 = S.rule1(d, m, None)
        r2 = S.rule2(d, m, u, e)
        r3a = S.rule3a(S.rule3(d, m, u))
        self.assertFalse(r1['pass'])
        self.assertNotIn('R1 budget: axis-sign enumeration not finished', r1['codes'])
        self.assertTrue(set(r1['codes']) & {'R1 extra link',
                                            'R1 link not between consecutive modules'})
        self.assertFalse(r2['end_mount']['pass'])
        self.assertFalse(r3a['pass'])
        self.assertEqual(r1['provenance']['label'], 'native, stopped by budget')

    def test_missing_and_extra_links(self):
        d = copy.deepcopy(BASE)
        del d['links'][1]
        m, u = model_of(d)
        self.assertIn('R1 link missing', S.rule1(d, m, None)['codes'])
        d = copy.deepcopy(BASE)
        d['links'] = []
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertFalse(r1['pass'])
        self.assertEqual(r1['links_planned'], 0)
        d = copy.deepcopy(BASE)
        g = copy.deepcopy(d['links'][-1])
        g.update(a='A6', b='A6', name='ghost')
        d['links'].append(g)
        m, u = model_of(d)
        self.assertIn('R1 extra link', S.rule1(d, m, None)['codes'])

    def test_connected_off_centre_ribbon_passes(self):
        # probes.py connected_off_centre: the centre line ends 2.41 mm outside the outline,
        # the material overlaps the plate
        d = copy.deepcopy(BASE)
        L = d['links'][1]
        P = L['plate']
        F = (tuple(tuple(r) for r in P['R']), tuple(P['origin']))
        sg = L['centre_line'][0]
        sg['p1'] = list(S.xf(F, (32, 0, -28.5)))
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertEqual([x for x in r1['reasons'] if 'link_23' in x], [])

    def test_twist_exported_flat(self):
        # probes.py twist: a straight whose end normal turns 90 deg with no recorded roll
        d = copy.deepcopy(BASE)
        sg = d['links'][1]['centre_line'][0]
        direction = S.unit(S.sub(tuple(sg['p1']), tuple(sg['p0'])))
        sg['n1'] = list(S.mv(S.rod(direction, math.pi / 2), tuple(sg['n0'])))
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertTrue(any('turns 90.00 deg with no recorded roll' in x for x in r1['reasons']))

    def test_finite_limits_are_finite(self):
        # UR5e: wrist 3 (+-360, no stop) and a stopped elbow moved 20 deg (contact -185 against
        # -180) both fail; Gen3's continuous joints pass with no stop
        d, e, u = corpus_dump('ur5e')
        m = S.Model(d, u, e)
        by = dict((j['joint'], j) for j in S.rule3a(S.rule3(d, m, u))['joints'])
        self.assertFalse(by['wrist_3_joint']['passes'])
        self.assertTrue(by['shoulder_pan_joint']['passes'])
        d['links'][2]['stop_block']['centre_deg'] += 20
        m = S.Model(d, u, e)
        by = dict((j['joint'], j) for j in S.rule3a(S.rule3(d, m, u))['joints'])
        self.assertFalse(by['elbow_joint']['passes'])
        self.assertAlmostEqual(by['elbow_joint']['overtravel_deg'], 5.0, places=3)
        d, e, u = corpus_dump('kinova_gen3')
        m = S.Model(d, u, e)
        r3a = S.rule3a(S.rule3(d, m, u))
        self.assertTrue(r3a['pass'])
        d['links'][1]['stop_block']['r_out'] = 20.5        # probes.py no_contact
        m = S.Model(d, u, e)
        by = dict((j['joint'], j) for j in S.rule3a(S.rule3(d, m, u))['joints'])
        self.assertFalse(by['joint_2']['passes'])
        self.assertFalse(S.rule2(d, m, u, e)['encoder']['pass'])

    def test_flange_pinned(self):
        for key, want in (('franka_panda', 'panda_link8'), ('ur5e', 'flange'),
                          ('flexiv_rizon4', 'flange'), ('yam', 'gripper'),
                          ('so101', 'gripper_link')):
            d, e, u = corpus_dump(key)
            self.assertEqual(S.flange_link(u, e), want)

    def test_buried_screw_head(self):
        # collide/foreign_plate_buried.py: link_23's plate grows a tongue 2 mm into the head
        # of A5's 0 deg rotor M3 (seated z 6 to 9, below the pad face)
        d, e, u = corpus_dump('piper')
        m = S.Model(d, u, e)
        P = d['links'][1]['plate']
        fa = m.frames[4]
        xy = S.mtv(tuple(tuple(r) for r in P['R']),
                   S.sub(S.xf(fa, (11.0, 0.0, 7.0)), tuple(P['origin'])))[:2]
        poly = [(x * 1.001, y * 1.001) for x, y in P['outline_xy']]
        start = next(k for k in range(len(poly)) if abs(poly[k][0] - 22.0) < .1
                     and poly[k][1] > 40.)
        end = next(k for k in range(start + 1, len(poly)) if abs(poly[k][0] - 18.0) < .1
                   and poly[k][1] > 40.)
        path = [(20., poly[start][1]), (100., 145.), (100., 212.), (xy[0], xy[1] - 6.),
                (xy[0], xy[1] + 6.)]
        P['outline_xy'] = poly[:start] + [(x + 2., y) for x, y in path] + \
            [(x - 2., y) for x, y in reversed(path)] + poly[end + 1:]
        P.pop('outline')
        m = S.Model(d, u, e)
        r5 = S.rule5(d, m)
        self.assertTrue(any('link_56' in x and 'M3 at 0 deg' in x and 'link_23.plate' in x
                            for x in r5['reasons']), r5['reasons'])

    def test_clear_bore(self):
        # collide/false_pose.py: a 4 mm probe in the 13.8 mm through bore of link_12's pad
        # (4.9 mm clearance) and a 4 x 4 ribbon passing through it touch nothing
        d, e, u = corpus_dump('piper')
        m = S.Model(d, u, e)
        Ts = m.body_T([0.0] * m.n)
        fa = m.frames[0]
        probe = S.Prim('cyl', (2.0, -1.0, 1.0), fa[0], S.xf(fa, (0.0, 0.0, 4.0)))
        I = Ts[0]
        hits = [p.name for p in m.parts if any(S.prims_overlap(b, Ts[p.body], probe, I)
                                                for b in p.prims)]
        self.assertEqual(hits, [])
        dd = copy.deepcopy(d)
        inc = dd['links'][2]
        inc['section']['width'] = inc['section']['thickness'] = 4.
        n = S.col(fa[0], 0)
        inc['centre_line'] = [{'type': 'line', 'p0': list(S.xf(fa, (0, 0, 3.))),
                               'p1': list(S.xf(fa, (0, 0, 5.))), 'n0': list(n), 'n1': list(n)}]
        mo = S.Model(dd, u, e)
        ts = mo.body_T([0.0] * mo.n)
        hits = [(a.name, b.name) for i in range(mo.n + 1) for j in range(i + 1, mo.n + 1)
                for a, b, _h in mo.pair_hits(i, j, ts)
                if 'link_12' in a.name + b.name and 'link_34.ribbon' in a.name + b.name]
        self.assertEqual(hits, [])

    def test_label_does_not_move_a_measurement(self):
        # baseline_evidence.py: attach face -> edge changed xArm6's web from 3.0 to 11.0
        d, e, u = corpus_dump('xarm6')
        m = S.Model(d, u, e)
        a = dict((L['name'], L.get('web_min')) for L in S.rule5(d, m)['links'])
        for L in d['links']:
            if 'attach' in L:
                L['attach'] = 'edge' if L['attach'] == 'face' else 'face'
        m = S.Model(d, u, e)
        b = dict((L['name'], L.get('web_min')) for L in S.rule5(d, m)['links'])
        self.assertEqual(a, b)

    def test_coverage_confirms_every_witness(self):
        # repro/empty_chain.py: all axes vertical, no links: the flange height never changes,
        # so almost no target can be covered (same joint angles included)
        d, e, u = corpus_dump('piper')
        d['links'] = []
        for i, mo in enumerate(d['modules']):
            mo['R'] = [list(r) for r in S.I3]
            mo['t'] = [0., 0., 2000. * (i + 1)]
        m = S.Model(d, u, e)
        ws = S.Workspace(m, u, e, S.rule3(d, m, u))
        saved = S.C_DEVICE_SAMPLES
        S.C_DEVICE_SAMPLES = 500
        try:
            ws.prepare()
        finally:
            S.C_DEVICE_SAMPLES = saved
        rnd = S.random.Random(5354)
        covered = 0
        for _ in range(12):
            q = [rnd.uniform(a, b) for a, b in ws.target_iv]
            T, _ax = ws.robot_fk(q)
            covered += ws.pose_test(q, T, with_collisions=False)['status'] == 'covered'
        self.assertLessEqual(covered, 1)

    def test_panda_target_ten_is_covered(self):
        # repro/panda_attempts.py: target 10 of seed 5354 is reachable without collisions
        d, e, u = corpus_dump('franka_panda')
        m = S.Model(d, u, e)
        ws = S.Workspace(m, u, e, S.rule3(d, m, u))
        ws.prepare()
        rng = S.random.Random(5354)
        for _ in range(10):
            q = [rng.uniform(a, b) for a, b in ws.robot_iv]
        T, _ax = ws.robot_fk(q)
        self.assertEqual(ws.pose_test(q, T)['status'], 'covered')



def add_strut(model, q0_deg, dump):
    """Fable's tunnel.py strut (EXO-590): a 30 x 4 x 4 mm box fixed to the body carrying module
    A2's stator, parallel to joint 2's axis, 270 mm along link_23's first straight, turned
    q0_deg about joint 2 from link_23's home direction."""
    L23 = [L for L in dump['links'] if L['name'] == 'link_23'][0]
    sg = L23['centre_line'][0]
    p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
    t = S.unit(S.sub(p1, p0))
    axis, pt = model.axis[1], model.frames[1][1]
    T = S.rot_about_line(axis, pt, math.radians(q0_deg))
    c = S.xf(T, S.add(p0, S.mul(t, 270.0)))
    tq = S.mv(T[0], t)
    R = S.from_cols(axis, tq, S.cross(axis, tq))
    model._add(S.Part('strut', 1, [S.Prim('box', (15.0, 2.0, 2.0), R, c)], 1, 'strut'))
    model.body_sphere = []
    for parts in model.body_parts:
        if not parts:
            model.body_sphere.append(None)
            continue
        cc = tuple(sum(p.c[k] for p in parts) / len(parts) for k in range(3))
        model.body_sphere.append((cc, max(S.norm(S.sub(p.c, cc)) + p.r for p in parts)))


class FableAudit(unittest.TestCase):
    """Planted faults of the Fable audit (EXO-580, EXO-590) the scorer missed at 59fabb6,
    built the way /tmp/exo580/work/fp_run*.py, tunnel.py and r4_always.py build them."""

    def test_stop_that_does_not_engage_fails_3a_and_encoder(self):
        # fp_run2 C3 (stop block ends at r 20.5, the joint stop starts at 21.05) and C4
        # (stop block 0.3 mm tall, passes over the joint stop)
        for change in ({'r_out': 20.5}, {'z': [-0.3, 0.0]}):
            d = copy.deepcopy(BASE)
            link(d, 'link_45')['stop_block'].update(change)
            m, u = model_of(d)
            by = dict((j['module'], j) for j in S.rule3a(S.rule3(d, m, u))['joints'])
            self.assertFalse(by['A4']['passes'], change)
            enc = [j for j in S.rule2(d, m, u, ENTRY)['encoder']['joints']
                   if j['module'] == 'A4'][0]
            self.assertFalse(enc['pass'], change)

    def test_ur5e_without_any_stop_fails_3a(self):
        # fp_run7 G4b
        d, e, u = corpus_dump('ur5e')
        for L in d['links']:
            L['stop_block'] = None
        m = S.Model(d, u, e)
        r3a = S.rule3a(S.rule3(d, m, u))
        self.assertFalse(r3a['pass'])
        self.assertEqual([j['passes'] for j in r3a['joints']], [False] * 6)

    def test_module_dimensions_that_lie_fail_rule1(self):
        # fp_run2 C6 (a 25 deg joint stop claimed) and fp_run3 E2 (a smaller opening claimed)
        d = copy.deepcopy(BASE)
        d['module']['joint_stop']['lo_deg'] -= 5.0
        d['module']['joint_stop']['hi_deg'] += 5.0
        link(d, 'link_45')['stop_block']['half_deg'] -= 5.0
        m, u = model_of(d)
        self.assertIn('R1 module dimensions differ from the doc', S.rule1(d, m, None)['codes'])
        self.assertFalse([j for j in S.rule3a(S.rule3(d, m, u))['joints']
                          if j['module'] == 'A4'][0]['passes'])
        d = copy.deepcopy(BASE)
        d['module']['actuator_box']['x'] = [-9.0, 9.0]
        m, u = model_of(d)
        self.assertIn('R1 module dimensions differ from the doc', S.rule1(d, m, None)['codes'])

    def test_link_through_its_own_landing_module(self):
        # fp_run6 B3b: link_56 down the axis of A6, through rotor seat, stator and actuator
        d = copy.deepcopy(BASE)
        L = link(d, 'link_56')
        F = (tuple(tuple(r) for r in mod(d, 'A6')['R']), tuple(mod(d, 'A6')['t']))
        n0 = L['centre_line'][0]['n0']
        pts = [(0.0, 64.5, -64.0), (0.0, 64.5, -60.0), (0.0, 110.0, -60.0), (0.0, 110.0, 60.0),
               (0.0, 0.0, 60.0), (0.0, 0.0, -28.5)]
        L['centre_line'] = [{'type': 'line', 'p0': list(S.xf(F, pts[i])),
                             'p1': list(S.xf(F, pts[i + 1])), 'n0': n0, 'n1': n0}
                            for i in range(len(pts) - 1)]
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertTrue(any('link_56.ribbon runs into A6.stator' in r for r in r1['reasons']),
                        r1['reasons'])

    def test_sharp_corner_fails_rule1(self):
        # fp_run3 B4: link_45's bend replaced by the corner where its two straights meet
        d = copy.deepcopy(BASE)
        cl = link(d, 'link_45')['centre_line']
        a, b = cl[0], cl[2]
        da = S.unit(S.sub(tuple(a['p1']), tuple(a['p0'])))
        db = S.unit(S.sub(tuple(b['p1']), tuple(b['p0'])))
        w = S.sub(tuple(a['p1']), tuple(b['p0']))
        a12 = -S.dot(da, db)
        b1, b2 = -S.dot(w, da), S.dot(w, db)
        s = (b1 - a12 * b2) / (1.0 - a12 * a12)
        corner = list(S.add(tuple(a['p1']), S.mul(da, s)))
        a['p1'] = corner
        b['p0'] = corner
        del cl[1]
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertTrue(any('link_45' in r and 'sharp corner' in r for r in r1['reasons']),
                        r1['reasons'])

    def test_planned_section_rolled_against_the_swept_one(self):
        # fp_run4 F1: the planner's section rolled 30 deg at the plate, no roll recorded
        d = copy.deepcopy(BASE)
        sg = link(d, 'link_23')['centre_line'][-1]
        tt = S.unit(S.sub(tuple(sg['p1']), tuple(sg['p0'])))
        sg['n1'] = list(S.mv(S.rod(tt, math.radians(30.0)), tuple(sg['n1'])))
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertFalse(r1['pass'])
        self.assertTrue(any('link_23' in r and ('no recorded roll' in r or 'swept section' in r)
                            for r in r1['reasons']), r1['reasons'])

    def test_section_under_the_smallest_printed_link(self):
        # fp_run3 E5 (52 x 1) and E6 (6 x 2)
        for w, th in ((52.0, 1.0), (6.0, 2.0)):
            d = copy.deepcopy(BASE)
            for L in d['links']:
                L['section'].update(width=w, thickness=th)
            m, u = model_of(d)
            self.assertIn('R5 section under the smallest printed link', S.rule5(d, m)['codes'])

    def test_urdf_hash_mismatch_is_no_plan(self):
        d = copy.deepcopy(BASE)
        d['urdf_sha256'] = '0' * 64
        card, v1 = S.score(d, YAM_URDF, ENTRY, coverage=False)
        self.assertIn('R1 plan made for another URDF', v1['rules']['1']['codes'])
        self.assertEqual(v1['verdict'], 'FAILED')

    def test_placeholder_limits_are_not_scoreable(self):
        # Koch v1.1 as it was while its limits were placeholders (+-180 deg): the frozen corpus
        # entry, URDF and gen-v0 plan the checker's rule 3 tests keep (their README has the
        # sha256 of each); the live corpus has real limits since fe11917
        fx = os.path.join(REPO, 'checker', 'rule3_no_extra_reach', 'tests', 'fixtures',
                          'placeholder_limits')
        with open(os.path.join(fx, 'corpus.json')) as fh:
            e = [a for a in json.load(fh)['arms'] if a['key'] == 'koch_v11'][0]
        import gzip
        with gzip.open(os.path.join(fx, 'koch_v11.plan.json.gz'), 'rt') as fh:
            d = json.load(fh)
        card, v1 = S.score(d, os.path.join(REPO, e['urdf']), e, coverage=False)
        self.assertNotIn('R1 plan made for another URDF', v1['rules']['1']['codes'])
        self.assertFalse(v1['rules']['4']['scoreable'])
        self.assertFalse(v1['rules']['4']['pass'])
        self.assertIn('R4 not scoreable: placeholder URDF limits', v1['reason_codes'])

    def test_clash_at_home_scores_zero(self):
        # r4_always.py: link_34 40 mm thick cuts into module A3's stator at every angle
        d, e, u = corpus_dump('piper')
        [L for L in d['links'] if L['name'] == 'link_34'][0]['section']['thickness'] = 40.0
        m = S.Model(d, u, e)
        ws = S.Workspace(m, u, e, S.rule3(d, m, u)).run(with_collisions=True)
        self.assertTrue(ws['home_in_collision'])
        self.assertEqual(ws['C_pose_cf'], 0.0)
        # tunnel.py P1: the strut through link_23 at home
        d, e, u = corpus_dump('piper')
        m = S.Model(d, u, e)
        add_strut(m, 0.0, d)
        ws = S.Workspace(m, u, e, S.rule3(d, m, u)).run(with_collisions=True)
        self.assertTrue(ws['home_in_collision'])

    def test_shapes_behind_a_blockage_are_not_counted(self):
        # tunnel.py P2: the strut 20 deg along joint 2 from home; joint 2 reaches 0 to about
        # 13 deg (Fable: real coverage 0.077, scored 0.962 at 59fabb6)
        d, e, u = corpus_dump('piper')
        m = S.Model(d, u, e)
        add_strut(m, 20.0, d)
        ws = S.Workspace(m, u, e, S.rule3(d, m, u))
        ws.home = ws.clamp([0.0] * ws.n)
        ivs, narrowed = ws.reach_from_home()
        j2 = [x for x in narrowed if x['joint'] == e['arm_joints'][1]]
        self.assertTrue(j2 and j2[0]['blocked_above'], narrowed)
        self.assertLess(j2[0]['reach_deg'][1], 20.0)
        saved = (S.C_POSE_SAMPLES, S.C_POSE_MAX, S.C_TASK_SAMPLES, S.C_POS_ROBOT_SAMPLES,
                 S.C_DEVICE_SAMPLES)
        S.C_POSE_SAMPLES, S.C_POSE_MAX, S.C_TASK_SAMPLES = 60, 60, 0
        S.C_POS_ROBOT_SAMPLES, S.C_DEVICE_SAMPLES = 30, 4000
        try:
            ws = S.Workspace(m, u, e, S.rule3(d, m, u)).run(with_collisions=True)
        finally:
            (S.C_POSE_SAMPLES, S.C_POSE_MAX, S.C_TASK_SAMPLES, S.C_POS_ROBOT_SAMPLES,
             S.C_DEVICE_SAMPLES) = saved
        self.assertLess(ws['C_pose_cf'], 0.3)



class EndLink(unittest.TestCase):
    """gen-v2's end link (EXO-578): the scorer models it as a body on the last rotor, takes
    the last joint's stop from it, and checks the mount face against the robot's own flange
    frame (Panda: link8, 107 mm out along the last axis)."""

    def make(self, face=107.0, solid=False, status='planned', hub_half=7.0):
        d, e, u = corpus_dump('franka_panda')
        m0 = S.Model(d, u, e)
        F = m0.frames[-1]
        h = hub_half
        hub = [[-h, -h], [h, -h], [h, h], [-h, h]]
        corners = [[[sx * x, sy * y] for x, y in ((10.5, 10.5), (20.0, 10.5), (20.0, 20.0),
                                                  (10.5, 20.0))] for sx in (1, -1)
                   for sy in (1, -1)]
        corners = [pc if (pc[1][0] - pc[0][0]) * (pc[2][1] - pc[1][1]) > 0 else pc[::-1]
                   for pc in corners]
        big = [[-22.0, -22.0], [22.0, -22.0], [22.0, 22.0], [-22.0, 22.0]]
        d['end_link'] = {
            'name': 'end_A7', 'a': 'A7', 'joint': 'panda_joint7', 'status': status,
            'reason': None if status == 'planned' else 'planted refusal',
            'frame_a': {'R': [list(r) for r in F[0]], 't': list(F[1])},
            'pad': {'r': 26.0, 'z': [0.0, 8.0]},
            'stop_block': {'centre_deg': -10.0, 'half_deg': 5.0, 'r_in': 20.0, 'r_out': 26.0,
                           'z': [-3.6, 0.0]},
            'mount': {'outline_xy': big if solid else hub,
                      'pieces_xy': [big] if solid else [hub] + corners, 'z': [8.0, face]}}
        return d, e, u

    def test_mount_face_on_the_flange(self):
        d, e, u = self.make()
        m = S.Model(d, u, e)
        r2 = S.rule2(d, m, u, e)
        self.assertTrue(r2['end_mount']['pass'], r2['end_mount'])
        self.assertEqual(r2['end_mount']['flange_link'], 'panda_link8')
        enc = r2['encoder']['joints'][-1]
        self.assertTrue(enc['pass'], enc)
        self.assertAlmostEqual(enc['engagement_mm']['radial'], 4.95, places=6)
        self.assertAlmostEqual(enc['engagement_mm']['axial'], 3.2, places=6)
        self.assertEqual([x for x in S.rule5(d, m)['reasons'] if 'end_A7' in x], [])

    def test_mount_face_off_the_flange_or_refused(self):
        d, e, u = self.make(face=106.0)
        m = S.Model(d, u, e)
        r = S.rule2(d, m, u, e)['end_mount']
        self.assertFalse(r['pass'])
        self.assertTrue(any('1.000 mm above the mount face' in x for x in r['reasons']), r)
        d, e, u = self.make(status='refused')
        m = S.Model(d, u, e)
        self.assertFalse(S.rule2(d, m, u, e)['end_mount']['pass'])
        self.assertFalse(S.rule2(d, m, u, e)['encoder']['joints'][-1]['pass'])

    def test_index_notch_is_a_zero_reference(self):
        # gen-v3: a last joint with no stop carries an index notch; rule 2b takes it as the
        # encoder zero, rule 3a still fails a limited joint without a stop
        d, e, u = self.make()
        d['end_link']['stop_block'] = None
        d['end_link']['index'] = {'angle_deg': 0.0, 'kind': 'a notch on the pad rim'}
        m = S.Model(d, u, e)
        enc = S.rule2(d, m, u, e)['encoder']['joints'][-1]
        self.assertTrue(enc['pass'], enc)
        self.assertIn('index notch of end_A7', enc['zero_reference'])
        by = dict((j['module'], j) for j in S.rule3a(S.rule3(d, m, u))['joints'])
        self.assertFalse(by['A7']['passes'])

    def test_flat_ring_to_the_mount_block(self):
        # Codex EXO-596: gen-v2's slots leave 3.5 mm from each hole centre to the block, a flat
        # ring of 3.5 - 1.6 = 1.90 mm on the pad's outer face (armgen.HOLE_FLAT_RING 2.0)
        d, e, u = self.make(hub_half=7.5)
        m = S.Model(d, u, e)
        bad = [x for x in S.rule5(d, m)['reasons'] if 'end_A7' in x]
        self.assertEqual(len(bad), 1, bad)
        self.assertIn('screw ring 1.900 mm', bad[0])
        self.assertIn('bounded by the mount block (4 holes under 2.0)', bad[0])

    def test_mount_face_turned_back_into_the_arm(self):
        # Codex EXO-596: a legal axis sign turns the last module over; slid 123 mm out along
        # the tool direction its face still holds the flange origin, but faces the arm
        d, e, u = self.make()
        m0 = S.Model(d, u, e)
        mod7 = d['modules'][-1]
        F = m0.frames[-1]
        R = S.mm(F[0], ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)))
        tool = S.unit(m0.axis[-1])
        t_new = S.add(F[1], S.mul(tool, 123.0))
        mod7['R'] = [list(r) for r in R]
        mod7['t'] = list(t_new)
        mod7['axis_sign'] = -mod7['axis_sign']            # the legal opposite sign
        d['end_link']['frame_a'] = {'R': [list(r) for r in R], 't': list(t_new)}
        d['end_link']['mount']['z'] = [8.0, 16.0]
        m = S.Model(d, u, e)
        r = S.rule2(d, m, u, e)
        self.assertTrue(r['axes']['pass'], r['axes']['reasons'])
        em = r['end_mount']
        self.assertFalse(em['pass'])
        self.assertTrue(any('points back into the arm' in x for x in em['reasons']), em)
        self.assertTrue(any('tool side of the mount face is not free' in x
                            for x in em['reasons']), em)

    def test_solid_block_over_the_rotor_screws(self):
        d, e, u = self.make(solid=True)
        m = S.Model(d, u, e)
        bad = [x for x in S.rule5(d, m)['reasons'] if 'end_A7: rotor pad M3' in x]
        self.assertEqual(len(bad), 4, bad)
        self.assertTrue(all('end_A7.mount' in x for x in bad))
        self.assertTrue(any('end_A7: screw ring' in x for x in S.rule5(d, m)['reasons']))



class OwnerRule1(unittest.TestCase):
    """Rule 1 as the owner set it on 2026-12-01: the plan returned within the budget must be
    complete and valid, end link included; the search status is information."""

    def with_end_link(self, status='planned'):
        d = copy.deepcopy(BASE)
        m0, _u = model_of(d)
        F = m0.frames[-1]
        hub = [[-7.5, -7.5], [7.5, -7.5], [7.5, 7.5], [-7.5, 7.5]]
        d['end_link'] = {'name': 'end_A6', 'a': 'A6', 'status': status,
                         'reason': None if status == 'planned' else 'planted refusal',
                         'frame_a': {'R': [list(r) for r in F[0]], 't': list(F[1])},
                         'pad': {'r': 26.0, 'z': [0.0, 8.0]}, 'stop_block': None,
                         'mount': {'outline_xy': hub, 'pieces_xy': [hub], 'z': [8.0, 20.0]}}
        return d

    def test_stopped_by_budget_passes_with_a_complete_plan(self):
        d = self.with_end_link()
        d['status'] = 'partial'
        d['solve'] = dict(d.get('solve') or {}, combos_tried=4, combos_total=32,
                          stopped_by_budget=True)
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertTrue(r1['pass'], r1['reasons'])
        self.assertEqual(r1['provenance']['label'], 'native, stopped by budget')
        self.assertTrue(r1['provenance']['counts_in_headline'])
        self.assertEqual(r1['provenance']['search']['combos_fully_solved'], 4)

    def test_end_link_refused_or_off_its_pad_fails(self):
        d = self.with_end_link('refused')
        m, u = model_of(d)
        self.assertIn('R1 end link refused', S.rule1(d, m, None)['codes'])
        d = self.with_end_link()
        d['end_link']['mount']['z'] = [9.0, 20.0]          # a 1 mm gap over the pad
        m, u = model_of(d)
        self.assertIn('R1 link not one connected body', S.rule1(d, m, None)['codes'])

    def test_rescued_plan_still_fails(self):
        d = self.with_end_link()
        d['seed'] = {'crash_without_seed': 'planted', 'events': [{'joint': 'A1'}]}
        m, u = model_of(d)
        r1 = S.rule1(d, m, None)
        self.assertIn('R1 crash: first-joint seed (first_hint, EXO-524)', r1['codes'])
        self.assertFalse(r1['provenance']['counts_in_headline'])


if __name__ == '__main__':
    unittest.main()
