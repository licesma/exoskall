"""What the rule builders asked of checker.common in their fix rounds (EXO-762): the run record
on LoadedArm (rule 1), plan problems as fields (rule 1), two parts overlapping at home (rule 1),
the join width of a sliver (rule 1), the stop state measured before the limits (rule 2), the
four rotor positions (rule 2), an exact and fast outline deviation (rule 5), probes by part
identity (rule 5), the collision named by its pair (rule 4)."""
import json
import math
import os
import random
import re
import shutil
import tempfile
import time
import unittest

from checker.common import boundary as B
from checker.common import model as M
from checker.common import stops
from checker.common.arm import load_arm
from checker.common.collision import Prim
from checker.common.material import join_width_mm, one_connected_body
from checker.common.proxies import Part
from checker.common.testing import (arm_of, documented_joint_stops, judged_against, stored_arm,
                                    stored_dump, stored_dump_path)
from checker.common.transforms import add, cross, mul, sub, unit, xf
from checker.common.validate import (DUMP, END_LINK, INVALID, LINK, MISSING, MODULE,
                                     UNREADABLE, Problem)

# the selection rule 1 made with a regex before EXO-762, kept here as the reference the fields
# must reproduce
OLD_RULE1_REGEX = re.compile(r'^dump: no |: no (frame_a|label|joint|name|a|b)$')


def owned_by_fields(p):
    return p.kind == MISSING and (p.record == DUMP or p.field in
                                  ('frame_a', 'label', 'joint', 'name', 'a', 'b'))


def turned_xy(p, deg):
    """(x, y) turned by deg, a multiple of 90 (exact)."""
    a = math.radians(deg)
    c, s = round(math.cos(a)), round(math.sin(a))
    return [p[0] * c - p[1] * s, p[0] * s + p[1] * c]


def turn_end_link(d, deg):
    """The same physical end link drawn in the rotor position `deg` away: frame_a turned by
    +deg about its z, every coordinate in that frame turned by -deg (stop centre, mount pieces
    and outline, holes, pin)."""
    E = d['end_link']
    R = E['frame_a']['R']
    a = math.radians(deg)
    c, s = round(math.cos(a)), round(math.sin(a))
    Rz = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    E['frame_a']['R'] = [[sum(R[i][k] * Rz[k][j] for k in range(3)) for j in range(3)]
                         for i in range(3)]
    E['stop_block']['centre_deg'] -= deg
    mo = E['mount']
    mo['pieces_xy'] = [[turned_xy(p, -deg) for p in pc] for pc in mo['pieces_xy']]
    mo['outline_xy'] = [turned_xy(p, -deg) for p in mo['outline_xy']]
    for h in mo.get('holes') or []:
        h['x'], h['y'] = turned_xy((h['x'], h['y']), -deg)
    if mo.get('pin'):
        mo['pin']['x'], mo['pin']['y'] = turned_xy((mo['pin']['x'], mo['pin']['y']), -deg)
    return d


class RunRecord(unittest.TestCase):
    """Rule 1 (EXO-761): run.json's returncode on LoadedArm."""

    def copy_with_run(self, record):
        d = tempfile.mkdtemp(prefix='checker_run_')
        self.addCleanup(shutil.rmtree, d)
        p = os.path.join(d, 'yam.plan.json')
        shutil.copy(stored_dump_path('yam'), p)
        if record is not None:
            with open(os.path.join(d, 'yam.run.json'), 'w') as fh:
                json.dump(record, fh)
        return p

    def test_returncode_from_the_run_record(self):
        arm = load_arm(self.copy_with_run({'returncode': -9, 'killed_at_s': None}))
        self.assertEqual((arm.returncode, arm.timeout_s), (-9, None))
        self.assertEqual(arm.run_record['returncode'], -9)
        arm = load_arm(self.copy_with_run({'returncode': None, 'killed_at_s': 5400.2}))
        self.assertEqual((arm.returncode, arm.timeout_s), (None, 5400.2))

    def test_no_record_says_nothing(self):
        arm = load_arm(self.copy_with_run(None))
        self.assertEqual((arm.returncode, arm.run_record, arm.timeout_s), (None, None, None))
        self.assertIsNone(arm_of(stored_dump('yam')).returncode)
        self.assertEqual(arm_of(stored_dump('yam'), returncode=1).returncode, 1)

    def test_stored_records(self):
        self.assertEqual(load_arm(stored_dump_path('franka_panda')).returncode, 0)
        self.assertEqual(load_arm(stored_dump_path('yam', 'gen-v2')).returncode, 0)   # .gz

    def test_a_record_that_is_no_number(self):
        arm = load_arm(self.copy_with_run({'returncode': True}))
        self.assertIsNone(arm.returncode)


class PlanProblemFields(unittest.TestCase):
    """Rule 1 (EXO-761): plan_problems as records with fields, still (where, what) pairs."""

    def planted(self):
        d = stored_dump('yam', 'gen-v2')
        del d['urdf_sha256']                                   # top level
        del d['modules'][1]['label']                           # owned elsewhere
        d['modules'][2]['axis_sign'] = 1.5                     # invalid sign
        d['modules'][3]['R'] = [[2.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]   # no rotation
        del d['links'][0]['frame_a']                           # owned elsewhere
        del d['links'][1]['section']['width']                  # nested
        d['links'][2]['plate']['R'] = [[1, 0, 0], [0, 1, 0], [0, 0, -1]]  # reflected
        del d['links'][3]['centre_line'][0]['n1']
        d['links'][4]['pad']['r'] = 'abc'                      # the model cannot read it
        del d['end_link']['a']
        d['modules'][4]['joint_stop'] = {'centre_deg': 168.0, 'arc_deg': 30.0,
                                         'lo_deg': 158.0, 'hi_deg': 178.0, 'r_in': 21.05,
                                         'r_out': 27.0, 'z': [-4.0, -0.4]}
        documented_joint_stops(d)                   # the others carry theirs (EXO-845 W2)
        return arm_of(d, 'yam')

    def test_fields(self):
        probs = self.planted().plan_problems()
        self.assertTrue(all(isinstance(p, Problem) and len(p) == 2 for p in probs))
        got = dict(((p.record, p.field, p.kind), p) for p in probs)
        for key in ((DUMP, 'urdf_sha256', MISSING), (MODULE, 'label', MISSING),
                    (MODULE, 'axis_sign', INVALID), (MODULE, 'R', INVALID),
                    (LINK, 'frame_a', MISSING), (LINK, 'section.width', MISSING),
                    (LINK, 'plate', INVALID), (LINK, 'centre_line.0.n1', MISSING),
                    (LINK, None, UNREADABLE), (END_LINK, 'a', MISSING),
                    (MODULE, 'joint_stop', INVALID)):
            self.assertIn(key, got)
        self.assertEqual(got[(MODULE, 'axis_sign', INVALID)].name, '3 (A3)')
        self.assertEqual(got[(LINK, None, UNREADABLE)].name, 'link_A56')
        where, what = got[(MODULE, 'axis_sign', INVALID)]          # still a pair
        self.assertEqual((where, what), ('module 3 (A3)', 'axis_sign 1.5 is not +1 or -1'))
        self.assertEqual(got[(MODULE, 'axis_sign', INVALID)], (where, what))

    def test_the_fields_select_what_the_regex_did(self):
        probs = self.planted().plan_problems()
        self.assertEqual([bool(OLD_RULE1_REGEX.search(p.what)) for p in probs],
                         [owned_by_fields(p) for p in probs])
        self.assertTrue(any(owned_by_fields(p) for p in probs))
        self.assertTrue(any(not owned_by_fields(p) for p in probs))

    def test_a_complete_plan_has_none(self):
        for gen, key in (('gen-v0', 'yam'), ('gen-v2', 'franka_panda')):
            self.assertEqual(stored_arm(key, gen).plan_problems(), [])


class OverlapAndJoin(unittest.TestCase):
    """Rule 1 (EXO-761): a public test of two parts overlapping at home; a join width."""

    def test_parts_overlap_at_home(self):
        m = stored_arm('yam').model
        stator = m.module_parts(0, ('stator',))[0]
        inside = Part('inside', 0, [Prim('box', (2.0, 2.0, 2.0), m.frames[0][0],
                                         xf(m.frames[0], (0.0, 0.0, -10.0)))], 0, 'probe')
        far = Part('far', 0, [Prim('box', (2.0, 2.0, 2.0), m.frames[0][0],
                                   add(m.frames[0][1], (500.0, 0.0, 0.0)))], 0, 'probe')
        self.assertTrue(M.parts_overlap(stator, inside))
        self.assertIsNotNone(M.part_hit(stator, inside))
        self.assertFalse(M.parts_overlap(stator, far))

    def sliver(self, shift_mm):
        """gen-v0 YAM, link_56's straight moved across its width (Fable EXO-675 #3: at 51.3 mm
        the ribbon meets its pad in a 0.69 mm cap)."""
        d = stored_dump('yam')
        L = [x for x in d['links'] if x['name'] == 'link_56'][0]
        sg = L['centre_line'][0]
        w = unit(cross(unit(sub(tuple(sg['p1']), tuple(sg['p0']))), tuple(sg['n0'])))
        for k in ('p0', 'p1'):
            sg[k] = list(add(tuple(sg[k]), mul(w, shift_mm)))
        arm = arm_of(d, 'yam')
        return arm.model, [x for x in d['links'] if x['name'] == 'link_56'][0]

    def test_join_width_of_a_sliver(self):
        m, L = self.sliver(51.3)
        self.assertFalse(one_connected_body(m, L, 1.0).one_body)
        w = join_width_mm(m, L, 1.0)
        self.assertTrue(0.6 < w < 0.8, w)
        self.assertTrue(one_connected_body(m, L, w).one_body)
        self.assertFalse(one_connected_body(m, L, w + 0.011).one_body)

    def test_join_width_of_a_sound_link_is_the_bound(self):
        m, L = self.sliver(0.0)
        self.assertEqual(join_width_mm(m, L, 1.0), 1.0)

    def test_join_width_of_pieces_apart_is_zero(self):
        m, L = self.sliver(200.0)
        self.assertEqual(join_width_mm(m, L, 1.0), 0.0)


class StopStateBeforeLimits(unittest.TestCase):
    """Rule 2 (EXO-733): a revolute joint without URDF limits is measured by its stop."""

    def test_limits_unknown_joint_keeps_its_stop_state(self):
        src = stored_arm('yam').urdf_path
        with open(src) as fh:
            text = fh.read()
        i = text.index('<joint name="joint4"')
        j = text.index('</joint>', i)
        seg = re.sub(r'<limit[^>]*/>', '', text[i:j])
        d = tempfile.mkdtemp(prefix='checker_limits_')
        self.addCleanup(shutil.rmtree, d)
        path = os.path.join(d, 'yam.urdf')
        with open(path, 'w') as fh:
            fh.write(text[:i] + seg + text[j:])
        arm = arm_of(judged_against(stored_dump('yam'), path), 'yam', urdf_path=path)
        row = arm.stops()[3]
        self.assertEqual(row['travel_state'], stops.LIMITS_UNKNOWN)
        self.assertEqual(row['stop_state'], stops.HELD)
        self.assertIsNotNone(row['contacts_deg'])
        self.assertIsNone(row['held_travel_deg'])                # no limits to judge against
        other = arm.stops()[2]
        self.assertEqual(other['stop_state'], other['travel_state'])

    def test_stop_state_equals_travel_state_with_limits(self):
        for key, gen in (('yam', 'gen-v0'), ('franka_panda', 'gen-v2'), ('ur5e', 'gen-v0')):
            for row in stored_arm(key, gen).stops():
                self.assertEqual(row['stop_state'], row['travel_state'])


class RotorPositions(unittest.TestCase):
    """Rule 2 (EXO-733): an end link drawn in another of the rotor's four positions is placed
    on its rotor, its parts and its stop the same as in position 0."""

    def test_the_same_end_link_in_every_position(self):
        base = arm_of(stored_dump('franka_panda', 'gen-v2'), 'franka_panda')
        m0 = base.model
        E0 = base.dump['end_link']
        world0 = sorted(tuple(round(v, 6) for v in p.c) for p in m0.link_parts[id(E0)])
        row0 = base.stops()[-1]
        for deg in (90, 180, 270):
            arm = arm_of(turn_end_link(stored_dump('franka_panda', 'gen-v2'), deg),
                         'franka_panda')
            m, E = arm.model, arm.dump['end_link']
            self.assertIs(m.end_link, E)
            self.assertEqual((m.end_attach, m.rotor_turn_deg(E)), (m0.end_attach, float(deg)))
            self.assertEqual(m.placement_of(E), M.PLACED_BY_FRAME)
            world = sorted(tuple(round(v, 6) for v in p.c) for p in m.link_parts[id(E)])
            self.assertEqual(world, world0)
            row = arm.stops()[-1]
            self.assertEqual(row['rotor_turn_deg'], float(deg))
            self.assertEqual(row['travel_state'], stops.HELD)
            for a, b in zip(row['contacts_deg'], row0['contacts_deg']):
                self.assertAlmostEqual(a, b, places=9)
            self.assertEqual(arm.plan_problems(), [])

    def test_a_frame_turned_45_deg_is_on_no_rotor(self):
        d = stored_dump('franka_panda', 'gen-v2')
        E = d['end_link']
        R = E['frame_a']['R']
        c = s = math.sqrt(0.5)
        Rz = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
        E['frame_a']['R'] = [[sum(R[i][k] * Rz[k][j] for k in range(3)) for j in range(3)]
                             for i in range(3)]
        m = arm_of(d, 'franka_panda').model
        self.assertIsNone(m.end_link)
        self.assertEqual(m.placement_of(E), M.UNPLACED)

    def test_position_0_is_the_module_frame_itself(self):
        arm = stored_arm('yam')
        for L in arm.dump['links']:
            ia = arm.model.link_module(L)[0]
            self.assertIs(arm.model.record_frame(L), arm.model.frames[ia])
            self.assertEqual(arm.model.rotor_turn_deg(L), 0.0)
        self.assertEqual(M.ROTOR_TURNS_DEG, (0.0, 90.0, 180.0, 270.0))


def brute_outline_deviation(P, step):
    """Every walked point's distance to every edge, by hand: the polygon's edges and the exact
    segments (an arc: its circle through its three points, or its nearer end) walked at `step`,
    each point measured to every edge or segment of the other."""
    poly = B._points(P.get('outline_xy') or [])
    segs = P.get('outline') or []
    n = len(poly)

    def seg_dist(p, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-24 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy)
                                                / L2))
        return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)

    def to_segment(p, sg):
        arc = B.arc2d(sg) if sg['type'] != 'line' else None
        if arc is None:
            return seg_dist(p, sg['p0'], sg['p1'])
        (ux, uy), r, a0, sweep = arc
        off = (math.atan2(p[1] - uy, p[0] - ux) - a0) % (2 * math.pi)
        if (off if sweep >= 0 else (2 * math.pi - off) % (2 * math.pi)) <= abs(sweep):
            return abs(math.hypot(p[0] - ux, p[1] - uy) - r)
        return min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in (sg['p0'], sg['p1']))

    def walk(a, b):
        k = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
        return [(a[0] + (b[0] - a[0]) * j / k, a[1] + (b[1] - a[1]) * j / k) for j in range(k)]

    worst = 0.0
    for i in range(n):
        for p in walk(poly[i], poly[(i + 1) % n]):
            worst = max(worst, min(to_segment(p, sg) for sg in segs))
    for sg in segs:
        pts = B.segment_points(sg, 1e-6)
        for a, b in zip(pts, pts[1:]):
            for p in walk(a, b):
                worst = max(worst, min(seg_dist(p, poly[i], poly[(i + 1) % n])
                                       for i in range(n)))
    return worst


class OutlineDeviation(unittest.TestCase):
    """Rule 5 (EXO-792, on Shapely since EXO-885 S6): the deviation is every walked point's
    exact distance, arcs measured within boundary.MEASURE_SAGITTA_MM, in milliseconds."""

    def test_the_same_number_as_every_edge_on_stored_plates(self):
        d = stored_dump('franka_panda', 'gen-v2')
        for L in d['links'][:2]:
            P = L['plate']
            self.assertAlmostEqual(B.outline_deviation_mm(P, step=0.5),
                                   brute_outline_deviation(P, 0.5),
                                   delta=B.MEASURE_SAGITTA_MM)
        P = dict(d['links'][0]['plate'])
        P['outline_xy'] = P['outline_xy'][::7]                   # a coarse polygon: far off
        self.assertAlmostEqual(B.outline_deviation_mm(P, step=0.5),
                               brute_outline_deviation(P, 0.5), delta=B.MEASURE_SAGITTA_MM)

    def test_fast(self):
        d = stored_dump('franka_panda', 'gen-v2')
        t = time.process_time()
        for L in d['links']:
            B.outline_deviation_mm(L['plate'])
        self.assertLess(time.process_time() - t, 0.5 * len(d['links']))   # was 2 to 6 s each


class ProbeByIdentity(unittest.TestCase):
    """Rule 5 (EXO-792): probes keep or leave out parts by identity, never by name."""

    def test_two_parts_of_one_name(self):
        m = stored_arm('yam').model
        F = m.frames[0]
        a = m.add_part(Part('twin', 0, [Prim('box', (3.0, 3.0, 3.0), F[0], add(
            F[1], (0.0, 0.0, -60.0)))], 0, 'probe'))
        b = m.add_part(Part('twin', 0, [Prim('box', (3.0, 3.0, 3.0), F[0], add(
            F[1], (0.0, 0.0, -60.5)))], 0, 'probe'))
        Ts = m.body_T([0.0] * m.n)
        probe = Prim('cyl', (2.0, -62.0, -58.0), F[0], F[1], erode=False)
        hit = M.envelope_parts(m, probe, Ts[0], Ts)
        self.assertTrue(any(p is a for p in hit) and any(p is b for p in hit))
        left = M.envelope_parts(m, probe, Ts[0], Ts, exclude=[a])
        self.assertTrue(any(p is b for p in left) and not any(p is a for p in left))
        self.assertEqual(M.envelope_parts(m, probe, Ts[0], Ts, only=[b]), [b])
        self.assertEqual(M.envelope_hits(m, probe, Ts[0], [a], Ts).count('twin'), 1)


class CollisionNamed(unittest.TestCase):
    """Rule 4 (EXO-797): common.model names the pair it found."""

    def test_the_pair_and_the_answer(self):
        m = stored_arm('yam').model
        self.assertIsNone(M.collision_at(m, [0.0] * 6))
        q = [0, 0, 0, 0, -30.0, 0]
        hit = M.collision_at(m, q)
        self.assertEqual(hit.name, M.pair_name(hit.part_a, hit.part_b))
        Ts = m.body_T([math.radians(v) for v in q])
        pairs = [(i, j) for i in range(m.n + 1) for j in range(i + 1, m.n + 1)]
        first = [ij for ij in pairs if m.pair_hits(ij[0], ij[1], Ts, first_only=True)][0]
        self.assertEqual(hit.bodies, first)                       # the first pair in body order
        a, b, _prims = m.pair_hits(first[0], first[1], Ts, first_only=True)[0]
        self.assertEqual((hit.part_a, hit.part_b), (a, b))
        hint = [(4, 5)]
        hinted = M.collision_at(m, q, hint=hint)                 # the hint pair is tried first
        self.assertEqual(hinted.bodies, (4, 5))
        self.assertIn('link_45', hinted.name)              # link_45 meets body 5 (A6, link_56)
        rnd = random.Random(797)
        for _ in range(10):
            q = [rnd.uniform(-90, 90) for _ in range(6)]
            self.assertEqual(M.collides(m, q), M.collision_at(m, q) is not None)


if __name__ == '__main__':
    unittest.main()
