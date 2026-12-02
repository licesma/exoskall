"""checker.common computes exactly what scorer-3 computed, on stored dumps.

fixtures/scorer3_golden.json holds digests of scorer-3's own outputs (tools/score_arm.py at
df7949b, run once outside the package by EXO-614), for ten stored plans (gen-v0 and gen-v2):
URDF joints and posed link frames, the proxy model (every part and primitive, exempt pairs,
axes, placement), body transforms and every body pair's hits at six poses, the measured stop
intervals, flange, tool direction, joint classes and swept intervals, module record
differences, ribbons and plate pieces, robot primitive collisions, device collisions at twelve
poses, and 400 random primitive pairs through GJK and the overlap depth. A digest is a sha256 of
the repr, so equal digests mean bit-identical numbers. The stops are also compared with planner
stop windows planted: since EXO-653 they change no interval (they no longer pick the branch),
and the contacts, now solved in closed form, are held to scorer-3's within 1e-12 deg.
Since EXO-653 the robot's primitive model folds in the geometry of links fixed to a chain link;
for an arm where that adds geometry (Sawyer) every pose scorer-3 found colliding must still
collide, for the others the outputs are compared as before.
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


class Scorer3Golden(unittest.TestCase):

    def test_every_golden_arm(self):
        for gen, key in G.GOLDEN_ARMS:
            with self.subTest(arm='%s/%s' % (gen, key)):
                want = GOLD['arms']['%s/%s' % (gen, key)]
                arm = stored_arm(key, gen)
                u, e, m, d = arm.urdf, arm.entry, arm.model, arm.dump
                self.assertEqual(G.digest(G.urdf_form(u, e)), want['urdf'])
                self.assertEqual(G.digest(G.model_form(m, d)), want['model'])
                self.assertEqual(G.digest(G.posed_form(m)), want['posed'])
                # EXO-653: the stop contacts are solved in closed form; they equal scorer-3's
                # walk within STOP_CONTACT_TOL_DEG, and with scorer-3's own intervals put back
                # every other part of the stop rows is bit for bit scorer-3's
                rows = arm.stops()
                self.assertTrue(intervals_close(
                    [r['device_interval_deg'] for r in rows], want['stop_intervals']))
                put_back = [dict(r, device_interval_deg=w)
                            for r, w in zip(rows, want['stop_intervals'])]
                self.assertEqual(G.digest(G.stops_form(put_back)), want['stops'])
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
                self.assertEqual(G.digest(flange.tool_direction(u, e, m)),
                                 want['tool_direction'])
                self.assertEqual(G.digest([(scorer3_class(u.joints[j]),
                                            joint_ranges.sweep_interval(u.joints[j]))
                                           for j in e['arm_joints']]), want['ranges'])
                m2 = copy.deepcopy(d['module'])
                m2['joint_stop']['lo_deg'] -= 5.0
                m2['actuator_box']['x'] = [-9.0, 9.0]
                self.assertEqual([module.module_differences(d['module']),
                                  module.module_differences(m2)], want['module_differences'])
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
                self.assertEqual(G.digest(rib), want['ribbon_and_outlines'])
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
            res.append((C.prims_overlap(pa, T, pb, T), C.prims_overlap(pa, T, pb, T, eroded=False),
                        C.overlap_depth(pa, T, pb, T)))
        self.assertEqual(sum(1 for r in res if r[0]), GOLD['prims']['overlapping'])
        self.assertEqual(G.digest(res), GOLD['prims']['digest'])

    def test_engaged_is_scorer3_engagement(self):
        # scorer-3: rad >= STOP_ENGAGE_MIN_MM and axl >= STOP_ENGAGE_MIN_MM (rule3, rule3a)
        for gen, key in G.GOLDEN_ARMS:
            for r in stored_arm(key, gen).stops():
                eng = r['engagement_mm']
                self.assertEqual(r['engaged'], bool(eng) and eng['radial'] >= 1.0 and
                                 eng['axial'] >= 1.0)
        self.assertEqual(stops.STOP_ENGAGE_MIN_MM, 1.0)


if __name__ == '__main__':
    unittest.main()
