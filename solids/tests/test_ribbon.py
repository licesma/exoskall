"""The ribbon is drawn with the section the scorer judges: the first n0 carried along the path
(EXO-713 item 1). Judged against analytic geometry, against checker/common/ribbon.transported
when that module can be imported, and on the stepped junction of gen-v0 Panda link_45."""
import math
import os
import sys
import unittest

import numpy as np

import probe as T  # noqa: F401  (puts solids/ on the path)
from exosolid import check as CK, dump as D, geom as G, parts as P

REPO = os.path.normpath(os.path.join(T.HERE, '..', '..'))


def transported_or_none():
    """checker.common.ribbon.transported, or None (another session's code: optional)."""
    try:
        sys.path.insert(0, REPO)
        from checker.common import ribbon
        return ribbon.transported
    except Exception:
        return None
    finally:
        if sys.path and sys.path[0] == REPO:
            sys.path.pop(0)


def s_bend():
    """A straight along +x, an arc of 60 deg (r 20) about +y (the path rises), then a straight.
    n0 = +z at the start: carried, n turns with the tangent about +y by 60 deg. The stored n0
    of the last straight is written 15 deg off (as gen-v0 Panda's dump has it)."""
    r, a = 20.0, math.radians(60.0)
    p0 = [0.0, 0.0, 0.0]
    p1 = [30.0, 0.0, 0.0]
    c = [30.0, 0.0, r]                 # the centre above p1: the path bends up, about -y

    def arc_pt(f):
        return [c[0] + r * math.sin(f), 0.0, c[2] - r * math.cos(f)]
    pm, pe = arc_pt(a / 2), arc_pt(a)
    d_end = [math.cos(a), 0.0, math.sin(a)]
    n_end = [-math.sin(a), 0.0, math.cos(a)]
    p2 = [pe[0] + 40.0 * d_end[0], 0.0, pe[2] + 40.0 * d_end[2]]
    wrong = T.rodrigues(d_end, math.radians(15.0), n_end).tolist()
    cl = [{'type': 'line', 'p0': p0, 'p1': p1, 'n0': [0, 0, 1], 'n1': [0, 0, 1]},
          {'type': 'arc', 'p0': p1, 'pm': pm, 'p1': pe, 'c': c, 'r': r, 'n0': [0, 0, 1], 'n1': wrong},
          {'type': 'line', 'p0': pe, 'p1': p2, 'n0': wrong, 'n1': wrong}]
    return {'name': 'link_s', 'centre_line': cl, 'section': {'width': 52.0, 'thickness': 8.0}}, d_end, n_end


class CarriedFrame(unittest.TestCase):
    def test_s_bend_carried_against_analytic(self):
        L, d_end, n_end = s_bend()
        car = G.carried_normals(L['centre_line'])
        self.assertLess(T.line_angle_deg(car[2][0], n_end), 1e-9)       # not the stored 15 deg one
        self.assertAlmostEqual(T.line_angle_deg(L['centre_line'][2]['n0'], car[2][0]), 15.0, places=6)

    def test_s_bend_solid_follows_the_carried_frame(self):
        """Slice the built straight after the bend: its width direction is d x n_end, not the
        stored normal's (15 deg off)."""
        L, d_end, n_end = s_bend()
        car = G.carried_normals(L['centre_line'])
        s2 = L['centre_line'][2]
        sol, info = G.ribbon_segment(s2, 26.0, 4.0, car[2][0])
        mid = [0.5 * (s2['p0'][i] + s2['p1'][i]) for i in range(3)]
        L_, wdir = T.section_long_edge(sol, mid, d_end)
        want = np.cross(d_end, n_end)
        self.assertAlmostEqual(L_, 52.0, places=6)
        self.assertLess(T.line_angle_deg(wdir, want), 1e-6)
        self.assertAlmostEqual(info['dump_n0_off_carried_deg'], 15.0, places=6)

    def test_against_the_checker(self):
        tr = transported_or_none()
        if tr is None:
            self.skipTest('checker/common/ribbon.py cannot be imported here')
        L, _d, _n = s_bend()
        cases = [L]
        rolled = {'name': 'r', 'section': {'width': 52.0, 'thickness': 8.0}, 'centre_line': [
            {'type': 'line', 'p0': [0, 0, 0], 'p1': [60, 0, 0], 'n0': [0, 0.3, 1], 'n1': [0, 0, 1], 'roll_rad': [0.1, 0.7]},
            {'type': 'line', 'p0': [60, 0, 0], 'p1': [60, 50, 0], 'n0': [0, 0, 1], 'n1': [0, 0, 1]}]}
        cases.append(rolled)
        panda = T.fixture('gen-v0_panda_link45.plan.json')
        cases += [x for x in panda['links'] if x['status'] == 'planned']
        for v3 in ('gen-v3_yam.plan.json', 'gen-v2_so101.plan.json'):
            cases += [x for x in T.fixture(v3)['links'] if x['status'] == 'planned']
        worst = 0.0
        for link in cases:
            ours = G.carried_normals(link['centre_line'])
            theirs = tr(link)
            self.assertEqual(len(ours), len(theirs))
            for (a0, a1), (b0, b1) in zip(ours, theirs):
                worst = max(worst, T.line_angle_deg(a0, b0), T.line_angle_deg(a1, b1))
        self.assertLess(worst, 1e-9)


class Twist(unittest.TestCase):
    """A straight along +x with roll_rad (0, +30 deg): the section turns about +x by +30 deg
    (right hand), so at the end n = (0, -sin 30, cos 30) and the width runs d x n."""

    def test_twist_sense_on_the_solid(self):
        roll = math.radians(30.0)
        seg = {'type': 'line', 'p0': [0, 0, 0], 'p1': [60, 0, 0], 'n0': [0, 0, 1],
               'n1': [0.0, -math.sin(roll), math.cos(roll)], 'roll_rad': [0.0, roll]}
        sol, info = G.ribbon_segment(seg, 26.0, 4.0, seg['n0'])
        self.assertTrue(sol.is_valid)
        n_end = np.array([0.0, -math.sin(roll), math.cos(roll)])
        for x, n_want in ((0.05, np.array([0.0, 0.0, 1.0])), (59.95, n_end),
                          (30.0, np.array([0.0, -math.sin(roll / 2), math.cos(roll / 2)]))):
            L_, wdir = T.section_long_edge(sol, [x, 0.0, 0.0], [1.0, 0.0, 0.0])
            want = np.cross([1.0, 0.0, 0.0], n_want)
            self.assertAlmostEqual(L_, 52.0, delta=2e-3)
            self.assertLess(T.line_angle_deg(wdir, want), 0.05, x)
            # and the signed sense: the width line's y, z slope has the sign of the turn
        L_, wdir = T.section_long_edge(sol, [59.95, 0.0, 0.0], [1.0, 0.0, 0.0])
        self.assertGreater(wdir[1] * wdir[2], 0.0)       # turned toward +z from +y: +30, not -30


class Arc(unittest.TestCase):
    def test_bend_volume_and_end_frame(self):
        r = 15.0
        seg = {'type': 'arc', 'p0': [0, 0, 0], 'pm': [r * math.sin(math.pi / 4), 0, r - r * math.cos(math.pi / 4)],
               'p1': [r, 0, r], 'c': [0, 0, r], 'r': r, 'n0': [0, 0, 1], 'n1': [-1, 0, 0]}
        sol, info = G.ribbon_segment(seg, 26.0, 4.0, seg['n0'])
        self.assertAlmostEqual(sol.volume, 52.0 * 8.0 * r * math.pi / 2, places=5)    # Pappus
        L_, wdir = T.section_long_edge(sol, [r, 0.0, r - 0.05], [0.0, 0.0, 1.0])
        self.assertLess(T.line_angle_deg(wdir, [0, 1, 0]), 1e-6)
        self.assertLess(info['dump_n1_off_carried_deg'], 1e-9)


@unittest.skipUnless(os.path.isfile(T.fixture_path('gen-v0_panda_link45.plan.json')), 'no fixture')
class PandaStepRegression(unittest.TestCase):
    """gen-v0 Panda link_45: the dump's stored normals turn 14.744 deg away from the carried
    frame after the first arc; drawn per segment the section stepped 14.744 deg at two
    junctions (EXO-704 M1). Drawn carried, it is flush."""

    @classmethod
    def setUpClass(cls):
        cls.d = D.load(T.fixture_path('gen-v0_panda_link45.plan.json'))
        cls.L = cls.d['links'][0]
        cls.p = P.build_link(cls.d, cls.L, D.module_by_label(cls.d))

    def test_reported_dump_disagreement(self):
        self.assertAlmostEqual(self.p.checks['dump_normals_off_carried_max_deg'], 14.7444, places=3)

    def test_junctions_flush_on_the_solid(self):
        cl = self.L['centre_line']
        car = G.carried_normals(cl)
        for j in (1, 2):
            pa, da, _na = G.seg_point_frame(cl[j], 1.0 - 0.05 / G.seg_length(cl[j]), car[j][0])
            pb, db, _nb = G.seg_point_frame(cl[j + 1], 0.05 / G.seg_length(cl[j + 1]), car[j + 1][0])
            ea = T.section_long_edge(self.p.shape, pa, da)
            eb = T.section_long_edge(self.p.shape, pb, db)
            self.assertAlmostEqual(ea[0], 52.0, places=4)
            self.assertLess(T.line_angle_deg(ea[1], eb[1]), 1e-6, 'junction after segment %d' % j)

    def test_builder_measure_agrees(self):
        m = CK.link_measures(self.d, self.p, self.L)
        s = m['section']
        self.assertEqual(s['segments_measured'], s['segments'])
        self.assertLess(s['junction_step_max_deg'], 1e-6)
        self.assertLess(s['turn_from_carried_max_deg'], 1e-6)


if __name__ == '__main__':
    unittest.main()
