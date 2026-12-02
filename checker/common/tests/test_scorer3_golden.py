"""checker.common computes exactly what scorer-3 computed, on stored dumps.

fixtures/scorer3_golden.json holds digests of scorer-3's own outputs (tools/score_arm.py at
df7949b, run once outside the package by EXO-614), for ten stored plans (gen-v0 and gen-v2):
URDF joints and posed link frames, the proxy model (every part and primitive, exempt pairs,
axes, placement), body transforms and every body pair's hits at six poses, the measured stop
intervals, flange, tool direction, joint classes and swept intervals, module record
differences, ribbons and plate pieces, robot primitive collisions, device collisions at twelve
poses, and 400 random primitive pairs (since EXO-885 S4 their two overlap decisions). A digest
is a sha256 of the repr, so equal digests mean bit-identical numbers. The stops are also
compared with planner stop windows planted: since EXO-653 they change no interval (they no
longer pick the branch), and the contacts, now solved in closed form, are held to scorer-3's
within 1e-12 deg.
Since EXO-653 the robot's primitive model folds in the geometry of links fixed to a chain link;
for an arm where that adds geometry (Sawyer) every pose scorer-3 found colliding must still
collide, for the others the outputs are compared as before.

EXO-885 (the checker on Python 3.13 and standard libraries): a digest that no longer matches
scorer-3's bit for bit is re-pinned in REPINNED, the reason beside it; every other digest is
still scorer-3's. From the repository root, the environment's
`python -m checker.common.tests.test_scorer3_golden --repin` prints the digests that differ
from what is pinned.
"""
import copy
import json
import math
import os
import random
import unittest

from checker.common import (collision as C, flange, geometry2d as g2, joint_ranges, model as M,
                            module, ribbon, robot_collision, stops, transforms as tf)
from checker.common.testing import stored_arm
from . import golden as G

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, 'fixtures', 'scorer3_golden.json')) as fh:
    GOLD = json.load(fh)


STOP_CONTACT_TOL_DEG = 1e-12  # closed-form contacts against scorer-3's walk (worst 1.2e-13)

# Why a digest was re-pinned (EXO-885), one reason per step that moved it:
PY313 = ('S0, Python 3.13: from 3.12 the float sum() is compensated (Neumaier), so sums of '
         'more than two terms differ in their last bits (at most 1.3e-12 mm); on gen-v0 Sawyer '
         'a Douglas-Peucker split of a plate outline flips on such a tie (a vertex moves '
         '0.25 mm)')
PIN_URDF = ('S2, the robot posed by pinocchio instead of the own walk of the URDF tree: link '
            'and joint frames agree to 9.1e-13 mm on the 30 corpus URDFs, so the posed link '
            'frames and the tool direction move in their last bits (the URDF digests of UR5e, '
            'Gen3, Sawyer and SO-101 had moved at S0 already)')
PIN_DEVICE = ('S3, the device posed by pinocchio instead of the own product of '
              'exponentials: body transforms agree to 4.6e-13 mm on these arms and the hits '
              'of every body pair at the six poses are identical, so the posed digests move in '
              'their last bits')
COAL = ('S4, the primitives tested by coal: the overlap depth (no production caller) is gone, '
        'so the digest is of the two decisions per pair, pinned from scorer-3\'s own GJK '
        'before S4; coal decides all 400 pairs the same')
# (arm or 'prims', digest key): (digest, reason)
REPINNED = {
    ('gen-v0/yam', 'model'):
        ('d0240eadf5b37a9a7c33fe7497f9b9169c647fd15771662f55655368b9e231e8', PY313),
    ('gen-v0/yam', 'posed'):
        ('bfe039ec0f76ff33bc2ef361871f5e675169388f0e189ef7a903cd9ff4b31a57', PIN_DEVICE),
    ('gen-v0/piper', 'model'):
        ('6815ffea68ecb9ad4e40fd9962fa0f3adeb0160e5765e4671605fe661759f385', PY313),
    ('gen-v0/piper', 'posed'):
        ('4b258fc0825d2f7af2f9c027863ca018adfe39d7564de293b916f72a7c2e970d', PIN_DEVICE),
    ('gen-v0/franka_panda', 'model'):
        ('a5280e1e32175c4360546fe161f50aa6a7414f49efe228bcd055283b58d09ce7', PY313),
    ('gen-v0/franka_panda', 'posed'):
        ('154f0dd0421db826fba960dc53b86786c30597cf77477b45a4b47e648671f576', PIN_DEVICE),
    ('gen-v0/ur5e', 'model'):
        ('2be2b0cecbafec8ad40e59ed081b5eea337514d92a47b0cce76b514019bbcff9', PY313),
    ('gen-v0/ur5e', 'posed'):
        ('4a949cde0a7564bddb2449455acbf0eb5493d7cbc2d21aba9ed90b175a2d0037', PIN_DEVICE),
    ('gen-v0/ur5e', 'urdf'):
        ('b8b0bfe43cef7e2995756f68c1e4aa074f3e32fd11faee82f5df97ffccf9b702', PIN_URDF),
    ('gen-v0/kinova_gen3', 'model'):
        ('9414a4f7d572cc89c9dedc8e0dc9b554a4f975f8d1b0eaa8afeb800cf7d04e00', PY313),
    ('gen-v0/kinova_gen3', 'posed'):
        ('dbc136457afcae9c3ad786e20c5aab4cbd7c296459275f2143efcc4eada4ebad', PIN_DEVICE),
    ('gen-v0/kinova_gen3', 'urdf'):
        ('023ff46d163d365cc9b56e6586b187e40ac46a5c809d6a3698e4616f0128ba0a', PIN_URDF),
    ('gen-v0/sawyer', 'model'):
        ('f898224cf5b307427806c96cffba1bf210e2723be285f1cd16a8479fa4968a2c', PY313),
    ('gen-v0/sawyer', 'posed'):
        ('5d34b496b619a4169dd02a232336bed42fa8e4c30d6ab521e1c0b8ca01242543', PIN_DEVICE),
    ('gen-v0/sawyer', 'ribbon_and_outlines'):
        ('6b7b63824b70d08680429ffd124faaef80ac9399d46ead5f29141e28189ed391', PY313),
    ('gen-v0/sawyer', 'urdf'):
        ('6566c310c5477e711d922a67d07634011d57a6bcc5670f4cca41860224a2d629', PIN_URDF),
    ('gen-v0/xarm6', 'model'):
        ('536cfe7248fb2781a2f49a9e2ae07ff196f0e9f00739c96feb664b7b57120dc4', PY313),
    ('gen-v0/xarm6', 'posed'):
        ('e6e3968f22698e0c95d845de0954e21c519fc9d092ac0fff95cfae3e9ddbf9c3', PIN_DEVICE),
    ('gen-v2/yam', 'model'):
        ('12e2abe38c6026b2180ce05d811542605a4e523539969fc49a62767818d12265', PY313),
    ('gen-v2/yam', 'posed'):
        ('2b0544700c58b46d95a660f37172afaf87c354c35c147afc0488e20d4e2def5f', PIN_DEVICE),
    ('gen-v2/so101', 'model'):
        ('3bb58b8e1325b6d3d7a68facac6f493fbc3feb267712bc6bebf755e4096df82a', PY313),
    ('gen-v2/so101', 'posed'):
        ('dc6c9d4aba5bfb3e805bd4bde593b55c6134f9b076e5bc3ffcf334cb174cbe54', PIN_DEVICE),
    ('gen-v2/so101', 'urdf'):
        ('d4f85455229b6006c2789f0f87b0db399da713c107e6016ce761474fe43360cd', PIN_URDF),
    ('gen-v2/franka_panda', 'model'):
        ('7bda20b8db00909aed80128a23c2e18b03ebe61548943ffd2e2fc94e06cd4daf', PY313),
    ('gen-v2/franka_panda', 'posed'):
        ('934c99a0e205522f96f42d7533ffbc45cc9f21711f90ad5340c0d66170f71c0c', PIN_DEVICE),
    ('prims', 'digest'):
        ('d5ecd10906dd809a2b79659cae98a3355b252410d2ade3a2d7ce0a3cbe2a7679', COAL),
    ('gen-v0/yam', 'tool_direction'):
        ('2e44fd4c05352ffefe8369ed1bda94daa05d7f011d5e920c62f69f2bff46f7f1', PIN_URDF),
    ('gen-v0/yam', 'urdf'):
        ('aa47d0b7fc25c77cdc3daea8254d0d890e1e7d555188ef10895cd2dd03bd0bbf', PIN_URDF),
    ('gen-v0/piper', 'tool_direction'):
        ('5fc6ebf9e683ef43088b544f90ec072bd139760fc291936d734abfa7d33f5af0', PIN_URDF),
    ('gen-v0/piper', 'urdf'):
        ('dcdadc90ecdbe8df8fe6388d5520badebb1c3b11c6cbc7585d8fdebb2540a0ba', PIN_URDF),
    ('gen-v0/franka_panda', 'tool_direction'):
        ('89815befcf76871ee3b8efdda94e191d0986de938a353c3d680c8cea0eae3dc2', PIN_URDF),
    ('gen-v0/franka_panda', 'urdf'):
        ('45f70aef0b5f467956ee784548d4a2354dbc61b68e9310bfdb3fcf2734472239', PIN_URDF),
    ('gen-v0/kinova_gen3', 'tool_direction'):
        ('980e6bbe47edc54074bf6fd935aa7eb997dfa1ae988a44ad7fda3c6df906b61c', PIN_URDF),
    ('gen-v0/sawyer', 'tool_direction'):
        ('0eae171c0739860a6167e311413b3ceb1c7f538185f520a8839f64b6b3b6d656', PIN_URDF),
    ('gen-v0/xarm6', 'tool_direction'):
        ('8144ccd8135e7b89e663b8e95eea66dc41564b4051b19d3fa157efa8c6d62ba7', PIN_URDF),
    ('gen-v0/xarm6', 'urdf'):
        ('dcc5ce31ba55a387b6f7b0a7d4627f4090a80072817dab18ff04e958ae92d995', PIN_URDF),
    ('gen-v2/yam', 'tool_direction'):
        ('2e44fd4c05352ffefe8369ed1bda94daa05d7f011d5e920c62f69f2bff46f7f1', PIN_URDF),
    ('gen-v2/yam', 'urdf'):
        ('aa47d0b7fc25c77cdc3daea8254d0d890e1e7d555188ef10895cd2dd03bd0bbf', PIN_URDF),
    ('gen-v2/so101', 'tool_direction'):
        ('dde7dd65639ca3e35e0f0079f559e8ee75e13dee1d1fb08db6842b7cd1229be5', PIN_URDF),
    ('gen-v2/franka_panda', 'tool_direction'):
        ('89815befcf76871ee3b8efdda94e191d0986de938a353c3d680c8cea0eae3dc2', PIN_URDF),
    ('gen-v2/franka_panda', 'urdf'):
        ('45f70aef0b5f467956ee784548d4a2354dbc61b68e9310bfdb3fcf2734472239', PIN_URDF),
}


def wanted(label, key):
    """The digest a form must have: the re-pinned one (REPINNED), else scorer-3's."""
    if (label, key) in REPINNED:
        return REPINNED[(label, key)][0]
    return (GOLD['prims'] if label == 'prims' else GOLD['arms'][label])[key]


def scorer3_class(j):
    """scorer-3's joint class (score_arm.urdf_class at df7949b, against its 330 deg cap), kept
    here only to read its golden outputs: the checker no longer has it (EXO-880)."""
    from checker.common.urdf import CONTINUOUS, REVOLUTE, REVOLUTE_WITHOUT_LIMITS, joint_motion
    motion = joint_motion(j)
    if motion == CONTINUOUS:
        return 'turns', None
    if motion == REVOLUTE_WITHOUT_LIMITS:
        return 'limits_unknown', None
    if motion != REVOLUTE:
        return 'unsupported', None
    rng = math.degrees(j['upper'] - j['lower'])
    if rng >= 360.0 - 1e-9:
        return 'turns', rng
    return ('over_cap' if rng > 330.0 + 1e-6 else 'stop'), rng


def intervals_close(got, want):
    """Are two lists of stop intervals ([lo, hi] or None) the same within the tolerance?"""
    if len(got) != len(want):
        return False
    for g, w in zip(got, want):
        if (g is None) != (w is None):
            return False
        if g is not None and max(abs(a - b) for a, b in zip(g, w)) > STOP_CONTACT_TOL_DEG:
            return False
    return True


def folds_fixed_geometry(urdf, entry):
    """Does any chain link of the robot carry <collision> geometry of a link fixed to it
    (checker.common.robot_collision.rigid_group, EXO-653)?"""
    chain = robot_collision.chain_links(urdf, entry)
    for k, ln in enumerate(chain):
        for gl, _T in robot_collision.rigid_group(urdf, ln, follow_parents=(k == 0))[1:]:
            el = urdf.links.get(gl)
            if el is not None and el.findall('collision'):
                return True
    return False


def digests(arm, label):
    """{key: digest} of every form test_every_golden_arm compares by digest, for one stored arm
    (its stop rows with scorer-3's own intervals put back: the contacts are compared within
    STOP_CONTACT_TOL_DEG instead)."""
    u, e, m, d = arm.urdf, arm.entry, arm.model, arm.dump
    put_back = [dict(r, device_interval_deg=w)
                for r, w in zip(arm.stops(), GOLD['arms'][label]['stop_intervals'])]
    rib = []
    for L in d['links']:
        if L['status'] != 'planned':
            continue
        ia = m.link_module(L)[0]
        FA = m.frames[ia] if ia is not None else m.frames[0]
        rib.append((ribbon.transported(L),
                    ribbon.ribbon_pieces(L, skip_start=ribbon.bore_skip(L, FA)),
                    ribbon.section_walk(L, 5.0), ribbon.centre_samples(L, 1.0)))
        poly = g2.ensure_ccw(g2.simplify_ring(
            [tuple(p) for p in L['plate']['outline_xy']], 0.05))
        rib.append((poly, g2.convex_pieces(poly)))
    return {'urdf': G.digest(G.urdf_form(u, e)), 'model': G.digest(G.model_form(m, d)),
            'posed': G.digest(G.posed_form(m)), 'stops': G.digest(G.stops_form(put_back)),
            'tool_direction': G.digest(flange.tool_direction(u, e, m)),
            'ranges': G.digest([(scorer3_class(u.joints[j]), joint_ranges.sweep_interval(
                u.joints[j])) for j in e['arm_joints']]),
            'ribbon_and_outlines': G.digest(rib)}


def primitive_pairs():
    """The 400 random primitive pairs, as scorer-3 drew them: (eroded copies overlap, the
    primitives overlap) of each (EXO-885: coal's test; scorer-3's overlap depth, which no
    production code read, is gone)."""
    rnd = random.Random(G.POSE_SEED)
    res = []
    for _ in range(GOLD['prims']['pairs']):
        def rp():
            k = rnd.choice(['box', 'cyl', 'prism', 'sphere'])
            R = tf.rod(tf.unit((rnd.uniform(-1, 1), rnd.uniform(-1, 1),
                                rnd.uniform(-1, 1) + 1e-3)), rnd.uniform(0, 3))
            t = (rnd.uniform(-6, 6), rnd.uniform(-6, 6), rnd.uniform(-6, 6))
            if k == 'box':
                dd = (rnd.uniform(0.2, 5), rnd.uniform(0.2, 5), rnd.uniform(0.2, 5))
            elif k == 'cyl':
                dd = (rnd.uniform(0.2, 4), -rnd.uniform(0.1, 3), rnd.uniform(0.1, 3))
            elif k == 'prism':
                ang = sorted(rnd.uniform(0, 2 * math.pi) for _ in range(rnd.randint(3, 7)))
                rr = rnd.uniform(0.5, 4)
                dd = ([(rr * math.cos(a), rr * math.sin(a)) for a in ang],
                      -rnd.uniform(0.1, 3), rnd.uniform(0.1, 3))
            else:
                dd = (rnd.uniform(0.2, 4),)
            return (k, dd, R, t)
        a, b = rp(), rp()
        pa, pb = C.Prim(*a), C.Prim(*b)
        T = tf.IDENTITY
        res.append((C.prims_overlap(pa, T, pb, T), C.prims_overlap(pa, T, pb, T, eroded=False)))
    return res


def differing():
    """[(label, key, digest now)] of every digest that is not the one `wanted` names."""
    out = []
    for gen, key in G.GOLDEN_ARMS:
        label = '%s/%s' % (gen, key)
        for k, v in sorted(digests(stored_arm(key, gen), label).items()):
            if v != wanted(label, k):
                out.append((label, k, v))
    v = G.digest(primitive_pairs())
    if v != wanted('prims', 'digest'):
        out.append(('prims', 'digest', v))
    return out


class Scorer3Golden(unittest.TestCase):

    def test_every_golden_arm(self):
        for gen, key in G.GOLDEN_ARMS:
            with self.subTest(arm='%s/%s' % (gen, key)):
                label = '%s/%s' % (gen, key)
                want = GOLD['arms'][label]
                arm = stored_arm(key, gen)
                u, e, m, d = arm.urdf, arm.entry, arm.model, arm.dump
                dg = digests(arm, label)
                for k in ('urdf', 'model', 'posed'):
                    self.assertEqual(dg[k], wanted(label, k), k)
                # EXO-653: the stop contacts are solved in closed form; they equal scorer-3's
                # walk within STOP_CONTACT_TOL_DEG, and with scorer-3's own intervals put back
                # every other part of the stop rows is bit for bit scorer-3's
                rows = arm.stops()
                self.assertTrue(intervals_close(
                    [r['device_interval_deg'] for r in rows], want['stop_intervals']))
                self.assertEqual(dg['stops'], wanted(label, 'stops'))
                # EXO-653: a planner window no longer picks the branch the contacts are measured
                # from (scorer-3's `stops_with_windows` digest is retired); planting windows
                # changes no interval, and each window is only reported and compared
                dw = copy.deepcopy(d)
                dw['planner_stop_windows_deg'] = G.planted_windows(dw, u, e)
                rw = stops.joint_stops(M.Model(dw, u, e), u)
                self.assertEqual([r['device_interval_deg'] for r in rw],
                                 [r['device_interval_deg'] for r in rows])
                for r in rw:
                    if r.get('planner_window_deg') and r['contacts_deg']:
                        self.assertIn('planner_window_matches', r)
                self.assertEqual([flange.flange_link(u, e), flange.flange_source(u, e)],
                                 want['flange'])
                self.assertEqual(dg['tool_direction'], wanted(label, 'tool_direction'))
                self.assertEqual(dg['ranges'], wanted(label, 'ranges'))
                m2 = copy.deepcopy(d['module'])
                m2['joint_stop']['lo_deg'] -= 5.0
                m2['actuator_box']['x'] = [-9.0, 9.0]
                self.assertEqual([module.module_differences(d['module']),
                                  module.module_differences(m2)], want['module_differences'])
                self.assertEqual(dg['ribbon_and_outlines'],
                                 wanted(label, 'ribbon_and_outlines'))
                rm = robot_collision.RobotModel(u, e)
                self.assertEqual([rm.usable, rm.why], want['robot_primitives'])
                if rm.usable:
                    got = [rm.collides(q) for q in G.poses(len(e['arm_joints']), 20)]
                    if not folds_fixed_geometry(u, e):
                        self.assertEqual(got, want['robot_collides'])
                    else:
                        # EXO-653: geometry on links FIXED to a chain link (Sawyer's
                        # right_l1_2, the pedestal under its base) is now part of that body;
                        # scorer-3 left it out, so every pose it found colliding still collides
                        self.assertTrue(all(g for g, w in zip(got, want['robot_collides'])
                                            if w))
                self.assertEqual([M.collides(m, q) for q in G.poses(m.n, 12)],
                                 want['device_collides'])

    def test_primitive_pairs(self):
        res = primitive_pairs()
        self.assertEqual(sum(1 for r in res if r[0]), GOLD['prims']['overlapping'])
        self.assertEqual(G.digest(res), wanted('prims', 'digest'))

    def test_engaged_is_scorer3_engagement(self):
        # scorer-3: rad >= STOP_ENGAGE_MIN_MM and axl >= STOP_ENGAGE_MIN_MM (rule3, rule3a)
        for gen, key in G.GOLDEN_ARMS:
            for r in stored_arm(key, gen).stops():
                eng = r['engagement_mm']
                self.assertEqual(r['engaged'], bool(eng) and eng['radial'] >= 1.0 and
                                 eng['axial'] >= 1.0)
        self.assertEqual(stops.STOP_ENGAGE_MIN_MM, 1.0)


if __name__ == '__main__':
    import sys
    if '--repin' in sys.argv:
        for label, key, v in differing():
            print('    (%r, %r): (%r, REASON),' % (label, key, v))
    else:
        unittest.main()
