"""EXO-527: tests for tools/corpus_stats.py.

    python3 tools/test_corpus_stats.py

The parser and zero pose FK are checked against yam/README.md, which I2RT generated from the
same URDF with its own tooling (global joint frames at home and the DH table), and the pair
classes against small synthetic URDFs; the last test runs the corpus sanity check.
"""
import math
import os
import re
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import corpus_stats as cs  # noqa: E402

REPO = os.path.dirname(HERE)
YAM = os.path.join(REPO, 'yam', 'yam.urdf')
YAM_README = os.path.join(REPO, 'yam', 'README.md')


def readme_global_frames():
    """{joint: (xyz, axis)} from yam/README.md 'Global link and joint frames at home'."""
    with open(YAM_README, encoding='utf-8') as f:
        text = f.read()
    sec = text.split('## Global link and joint frames at home', 1)[1].split('\n## ', 1)[0]
    out = {}
    for m in re.finditer(r'^\| `\w+ / (joint\d)` \| `([^`]*)` \| `[^`]*` \| `([^`]*)` \|$', sec,
                         re.M):
        out[m.group(1)] = (tuple(float(v) for v in m.group(2).split()),
                           tuple(float(v) for v in m.group(3).split()))
    return out


def urdf_file(body):
    fd, path = tempfile.mkstemp(suffix='.urdf')
    with os.fdopen(fd, 'w') as f:
        f.write('<robot name="t">%s</robot>' % body)
    return path


def two_joint(xyz, rpy, t1='revolute', t2='revolute'):
    """base -j1(z axis)-> a -j2 (z axis of a frame at xyz/rpy)-> b."""
    lim = '<limit lower="-1" upper="1" effort="1" velocity="1"/>'
    return urdf_file(
        '<link name="base"/><link name="a"/><link name="b"/>'
        '<joint name="j1" type="%s"><parent link="base"/><child link="a"/>'
        '<origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>%s</joint>'
        '<joint name="j2" type="%s"><parent link="a"/><child link="b"/>'
        '<origin xyz="%s" rpy="%s"/><axis xyz="0 0 1"/>%s</joint>'
        % (t1, lim, t2, xyz, rpy, lim))


def pair_of(path):
    m = cs.parse_urdf(path)
    ch = cs.chain(m, 'base', 'b')
    fr = cs.zero_pose_frames(ch)
    return cs.pair_metrics(m['joints']['j1'], m['joints']['j2'], fr['j1'], fr['j2'])


class TestYam(unittest.TestCase):
    def setUp(self):
        m = cs.parse_urdf(YAM)
        self.frames = cs.zero_pose_frames(cs.chain(m, 'base', 'gripper'))
        self.model = m

    def test_global_frames_match_readme(self):
        ref = readme_global_frames()
        self.assertEqual(sorted(ref), ['joint%d' % i for i in range(1, 7)])
        # the README prints any component below 1e-4 as 0 (its stated rounding rule)
        for j, (p, u) in ref.items():
            f = self.frames[j]
            for a, b in zip(f['p'], p):
                self.assertAlmostEqual(a, b, delta=1e-4 if b == 0 else 1e-6, msg=j)
            for a, b in zip(f['u'], u):
                self.assertAlmostEqual(a, b, delta=1e-4 if b == 0 else 1e-6, msg=j)

    def test_dh_link_lengths_match_readme(self):
        # README classical DH a_i (m): a1 0.02, a2 0.264, a3 0.252239, a4 0.073999, a5 0
        arm = [self.model['joints']['joint%d' % i] for i in range(1, 7)]
        dist = [cs.pair_metrics(arm[k], arm[k + 1], self.frames[arm[k]['name']],
                                self.frames[arm[k + 1]['name']])['dist'] / 1000.0
                for k in range(5)]
        for got, want in zip(dist, (0.02, 0.264, 0.252239, 0.073999, 0.0)):
            self.assertAlmostEqual(got, want, delta=2e-6)

    def test_parallel_pitch_axes(self):
        e = {'urdf': 'yam/yam.urdf', 'base_link': 'base', 'tip_link': 'gripper',
             'arm_joints': ['joint%d' % i for i in range(1, 7)]}
        cls = [p['class'] for p in cs.analyse(e)['pairs']]
        self.assertEqual(cls, ['square', 'parallel', 'parallel', 'square', 'square'])


class TestPairs(unittest.TestCase):
    def test_classes(self):
        h = math.pi / 2
        cases = [
            ('0 0 0.1', '%r 0 0' % h, 'square', 0.0),
            ('0.2 0 0.1', '%r 0 0' % h, 'square', 200.0),
            ('0.3 0 0', '0 0 0', 'parallel', 300.0),
            ('0 0 0.05', '0 0 0', 'coaxial', 0.0),
            ('0 0 0.05', '3.141592653589793 0 0', 'coaxial', 0.0),
            ('0 0 0.1', '%r 0 0' % (math.pi / 3), 'int-obl', 0.0),
            ('0.05 0 0.1', '%r 0 0' % (math.pi / 3), 'skew-obl', 50.0),
        ]
        for xyz, rpy, want, dist in cases:
            p = pair_of(two_joint(xyz, rpy))
            self.assertEqual(p['class'], want, (xyz, rpy))
            self.assertAlmostEqual(p['dist'], dist, delta=1e-6, msg=(xyz, rpy))
        self.assertEqual(pair_of(two_joint('0 0 0.1', '0 0 0', t2='prismatic'))['class'],
                         'prismatic')

    def test_along_and_indicators(self):
        # j2 axis along base x at height 0.1: intersects j1's axis 100 mm up
        p = pair_of(two_joint('0 0 0.1', '0 %r 0' % (math.pi / 2)))
        self.assertAlmostEqual(p['along_i'], 100.0, delta=1e-6)
        self.assertAlmostEqual(p['along_j'], 0.0, delta=1e-6)
        self.assertIn('INT', p['ind'])
        q = pair_of(two_joint('0.04 0 0', '0 0 0'))           # parallel, 40 mm apart
        self.assertEqual(q['ind'], ['PAR<56'])
        r = pair_of(two_joint('0.01 0 0.02', '0 0 0'))        # near coaxial, 20 mm along
        self.assertEqual(r['ind'], ['PAR<56', 'D<27', 'COAX', 'GAP<32.5'])
        self.assertAlmostEqual(r['gap'], 20.0, delta=1e-6)

    def test_fixed_transform(self):
        lim = '<limit lower="-1" upper="1" effort="1" velocity="1"/>'
        path = urdf_file(
            '<link name="base"/><link name="a"/><link name="f"/>'
            '<joint name="j1" type="revolute"><parent link="base"/><child link="a"/>'
            '<axis xyz="0 0 1"/>%s</joint>'
            '<joint name="jf" type="fixed"><parent link="a"/><child link="f"/>'
            '<origin xyz="0 0 0.107" rpy="0 0 -0.785398163397448"/></joint>' % lim)
        m = cs.parse_urdf(path)
        T = cs.fixed_transform(m, 'a', 'f')
        self.assertEqual(T['translation_mm'], [0.0, 0.0, 107.0])
        self.assertAlmostEqual(T['rpy'][2], -math.pi / 4, places=9)
        with self.assertRaises(cs.UrdfError):
            cs.fixed_transform(m, 'base', 'f')          # crosses the revolute j1

    def test_rpy_convention(self):
        R = cs.rpy_matrix(0.3, -0.2, 1.1)
        Rz = cs.rpy_matrix(0, 0, 1.1)
        Ry = cs.rpy_matrix(0, -0.2, 0)
        Rx = cs.rpy_matrix(0.3, 0, 0)
        want = cs.mat_mul(cs.mat_mul(Rz, Ry), Rx)
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(R[i][j], want[i][j], places=12)
        self.assertAlmostEqual(cs.mat_vec(Rz, (1, 0, 0))[1], math.sin(1.1), places=12)


class TestCorpus(unittest.TestCase):
    def test_every_arm_passes_the_check(self):
        for e in cs.load_index()['arms']:
            self.assertEqual(cs.check_entry(e), [], e['key'])

    def test_placeholder_and_pin_rules(self):
        arms = {e['key']: e for e in cs.load_index()['arms']}
        # no arm is flagged since ARX L5 (EXO-848) and Koch v1.1 (EXO-849) got limits
        self.assertEqual(sorted(k for k, e in arms.items() if e['limits_placeholder']), [])
        # one symmetric full range on every arm joint must be flagged: the Koch v1.1 URDF with
        # its upstream +-pi limits put back
        with open(os.path.join(REPO, arms['koch_v11']['urdf'])) as f:
            text = re.sub(r'lower="[^"]*" upper="[^"]*"',
                          'lower="%r" upper="%r"' % (-math.pi, math.pi), f.read())
        fd, path = tempfile.mkstemp(suffix='.urdf')
        with os.fdopen(fd, 'w') as f:
            f.write(text)
        try:
            bad = dict(arms['koch_v11'], urdf=path, limits_basis='URDF only: test')
            self.assertTrue(any('looks like placeholder' in p for p in cs.check_entry(bad)))
        finally:
            os.unlink(path)
        flagged = dict(arms['koch_v11'], limits_placeholder=True)
        self.assertTrue(any('does not say placeholder' in p for p in cs.check_entry(flagged)))
        # a pin whose basis names no document is refused (the corpus pins are sourced, EXO-822)
        guess = dict(arms['ur5e'], flange_pin_direction=[1.0, 0.0, 0.0],
                     flange_pin_basis='not verified: a guess')
        self.assertTrue(any('without a document' in p for p in cs.check_entry(guess)))

    def test_headline_is_top_20_in_scope(self):
        arms = [e for e in cs.load_index()['arms'] if e['set'] == 'test']
        ins = sorted((e for e in arms if e['in_scope']), key=lambda e: e['popularity_rank'])
        self.assertEqual({e['key'] for e in arms if e['headline']},
                         {e['key'] for e in ins[:20]})
        for e in arms:
            self.assertEqual(e['in_scope'], not e['flags']['prismatic'], e['key'])


if __name__ == '__main__':
    unittest.main()
