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
SHAPELY = ('S6, plane geometry on Shapely: plate and pad outlines simplified by the '
           'Douglas-Peucker of GEOS and cut into convex pieces from its constrained Delaunay '
           'triangles (scorer-3 split, ear-clipped and merged them its own way), so the pieces, '
           'the model built from them and its posed primitives differ; their union is the '
           'simplified outline less the opening, within 0.05 mm of scorer-3, and the device '
           'collisions at the twelve poses are still those of scorer-3')
SHAPELY_OFFSET = ('S6, a convex polygon offset by the mitred buffer of Shapely: the offset of '
                  'scorer-3 gave no eroded copy when an edge of the inset collapses (2 of the '
                  '400 random prisms, quadrilaterals with a short edge), Shapely gives the true '
                  'inset (a triangle), so those two eroded pairs now overlap; on every prism of '
                  'the 68 stored plans the two offsets agree at the collision erosion')
PRIMS_OVERLAPPING = 2         # eroded random pairs that overlap beyond scorer-3 (SHAPELY_OFFSET)
# (arm or 'prims', digest key): (digest, reason)
REPINNED = {
    ('gen-v0/yam', 'model'):
        ('b0c69720ef166379c5c614103c3e8dfb38e812ee888cc0ec1b2321a23eafbc7a', SHAPELY),
    ('gen-v0/yam', 'posed'):
        ('bb7419d11644c080dea4b4c35dc7efac4291d56444128132b564339c853ed60d', SHAPELY),
    ('gen-v0/piper', 'model'):
        ('f6d448be266c3bc2f3e4a7bbaa1d1c7c4334b706e1c7a04c2b8d100a55fa4e16', SHAPELY),
    ('gen-v0/piper', 'posed'):
        ('b94c9382782163a30bc5fe4f9d77d3bdfc303eae90ea80ecea625b3fa53a2e87', SHAPELY),
    ('gen-v0/franka_panda', 'model'):
        ('baca78cdfc97b11ea4caf663232c391a699e9d291f5c9c879dcefcbe3fd3a756', SHAPELY),
    ('gen-v0/franka_panda', 'posed'):
        ('f82d8ce5980bdecbf0095b5cd28fb48574967c846b4545d6f1087a4d017afacb', SHAPELY),
    ('gen-v0/ur5e', 'model'):
        ('de59b2828a0e93ca07516b3ac364c1690bb8d9254b18f16c74415ea692c3f170', SHAPELY),
    ('gen-v0/ur5e', 'posed'):
        ('c5f7975d54fda4578be906394bae8b85441eaf5ee9d820afe7c4d23ff44503be', SHAPELY),
    ('gen-v0/ur5e', 'urdf'):
        ('b8b0bfe43cef7e2995756f68c1e4aa074f3e32fd11faee82f5df97ffccf9b702', PIN_URDF),
    ('gen-v0/kinova_gen3', 'model'):
        ('9d9c7867948daf1b0b7e042566b4b78986acd58b4f18f3048aec3f07cca06d9e', SHAPELY),
    ('gen-v0/kinova_gen3', 'posed'):
        ('ab06ae915ab560462658be2ca6861cc2d36ee79857b582cfcef21b8286c5c5bd', SHAPELY),
    ('gen-v0/kinova_gen3', 'urdf'):
        ('023ff46d163d365cc9b56e6586b187e40ac46a5c809d6a3698e4616f0128ba0a', PIN_URDF),
    ('gen-v0/sawyer', 'model'):
        ('2c6a27c9c88fd8fadb5c3e553ea512a7b2dd665e96a1aff3200e3b1b75a45612', SHAPELY),
    ('gen-v0/sawyer', 'posed'):
        ('5d34b496b619a4169dd02a232336bed42fa8e4c30d6ab521e1c0b8ca01242543', PIN_DEVICE),
    ('gen-v0/sawyer', 'ribbon_and_outlines'):
        ('f6565da70446d2db64017182c2ac557a431918e884d17d6a7951a155d3961941', SHAPELY),
    ('gen-v0/sawyer', 'urdf'):
        ('6566c310c5477e711d922a67d07634011d57a6bcc5670f4cca41860224a2d629', PIN_URDF),
    ('gen-v0/xarm6', 'model'):
        ('6a179c6f7257a85e9fe40ab1984783b850d86df6f77613c7429fea1bc17250bd', SHAPELY),
    ('gen-v0/xarm6', 'posed'):
        ('5eb9ef40d63275b1280ad103415d3aafbbb73f72dd908154e51ef727f8886c98', SHAPELY),
    ('gen-v2/yam', 'model'):
        ('b7617e95fb57cbd3ca0814d8a0ac67d4faa276e4a0b35b0b397b50e2003c5f10', SHAPELY),
    ('gen-v2/yam', 'posed'):
        ('2397d6634c6b4105327b42ef4e4f04ef884cc52057b4c1dc1ae09505962c6561', SHAPELY),
    ('gen-v2/so101', 'model'):
        ('3d45444f00482825e42d2b31aee4f09b6dea17cda1bbf28d1a27fb15f5d6cf84', SHAPELY),
    ('gen-v2/so101', 'posed'):
        ('dc6c9d4aba5bfb3e805bd4bde593b55c6134f9b076e5bc3ffcf334cb174cbe54', PIN_DEVICE),
    ('gen-v2/so101', 'urdf'):
        ('d4f85455229b6006c2789f0f87b0db399da713c107e6016ce761474fe43360cd', PIN_URDF),
    ('gen-v2/franka_panda', 'model'):
        ('071f576692fc5fc9a1b11550013171344950eab053051f56f07ff900ef26aec7', SHAPELY),
    ('gen-v2/franka_panda', 'posed'):
        ('8affe35d20395b324cbf825c6898185379ec71955aed955ea238d95286493c41', SHAPELY),
    ('prims', 'digest'):
        ('5d02f2c9ee66ce2c80fd7506e4bae6b1690ed10dd58344bf2a492824690a9d9c', SHAPELY_OFFSET),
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
    ('gen-v0/yam', 'ribbon_and_outlines'):
        ('637a9df6305b0c89c261a6be7bae653948a48a44bfaaa60ee0d6df1cfdba1c77', SHAPELY),
    ('gen-v0/piper', 'ribbon_and_outlines'):
        ('a9bc5c0837f54cd36169345e2ecd8b10b5848e42b344f18fcb2c817ee2f102b0', SHAPELY),
    ('gen-v0/franka_panda', 'ribbon_and_outlines'):
        ('e4b665f9de3128bee72f4c54c8648a99b3e6800c39d800b31df44dadb06b7cee', SHAPELY),
    ('gen-v0/ur5e', 'ribbon_and_outlines'):
        ('52b7da953e4022283903a0a1c853114132b26b1f4e83c33867917b7a59814753', SHAPELY),
    ('gen-v0/kinova_gen3', 'ribbon_and_outlines'):
        ('5a64725cf34ef0c9888f5200c10bc5c1c9132a2300bf3e18bd9f78a2771e88e7', SHAPELY),
    ('gen-v0/xarm6', 'ribbon_and_outlines'):
        ('7b7a6ae5238045ef654c36a18875968862f2d2b5f88b6b9e54dae3d1f8121a8e', SHAPELY),
    ('gen-v2/yam', 'ribbon_and_outlines'):
        ('020ea83ccbb01ac9c7aa1118525213999560dfcc36caeb07c7444945509c68f3', SHAPELY),
    ('gen-v2/so101', 'ribbon_and_outlines'):
        ('b4cfa440f72a7bbb03144545c6eaaade8a3f168aa04e6c819e2a6b226b3504c8', SHAPELY),
    ('gen-v2/franka_panda', 'ribbon_and_outlines'):
        ('ac387b24982aed16ce77153b663515d350ddb28a33b92d1bd91db9622323e9c4', SHAPELY),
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
        poly = g2.simplified([tuple(p) for p in L['plate']['outline_xy']], 0.05)
        rib.append((poly, g2.convex_pieces(g2.polygon(poly))))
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
        self.assertEqual(sum(1 for r in res if r[0]),
                         GOLD['prims']['overlapping'] + PRIMS_OVERLAPPING)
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
