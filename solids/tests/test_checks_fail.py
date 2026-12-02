"""Every check of the build made to FAIL by a planted fault (EXO-816; EXO-788/EXO-812: no test made
a check fail, and seven planted faults passed the suite). Each test plants one fault in the
solid, the meshes, the package or the dump, runs the builder (or the check) and expects that
check to fail with the measured value."""
import math
import os
import shutil
import tempfile
import unittest
from unittest import mock

import numpy as np

import probe as T
from exosolid import build as B, check as CK, dump as D, export as X, geom as G, meshes as MS, parts as P
from test_outcomes import small_dump


def build(d, **kw):
    tmp = tempfile.mkdtemp(prefix='exosolid_fail_')
    path = os.path.join(tmp, 'd.json')
    import json
    with open(path, 'w') as fh:
        json.dump(d, fh)
    try:
        return B.build(path, os.path.join(tmp, 'out'), render=False, log=lambda *a: None, **kw)
    finally:
        shutil.rmtree(tmp, True)


def turned(deg, step=False):
    """carried_normals with every segment's start normal turned by `deg` about its tangent
    (step=True: by deg x the segment's index, a frame that jumps at every junction)."""
    real = G.carried_normals

    def planted(cl):
        out = []
        for i, (seg, (n0, n1)) in enumerate(zip(cl, real(cl))):
            _p, t, _n = G.seg_point_frame(seg, 0.0, n0)
            a = math.radians(deg * (i if step else 1))
            out.append((G.rot_about(t, a, n0), G.rot_about(t, a, n1)))
        return out
    return planted


def web_across(shape, F, x, y, z0, z1, r=2.0):
    """A plug of material across a bore at (x, y) in frame F, z0 .. z1."""
    return shape.fuse(G.place(G.cylinder(r, z0, z1, x, y), F)).clean()


class LinkFeatures(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = T.fixture('gen-v3_yam.plan.json')
        cls.d['_path'] = T.fixture_path('gen-v3_yam.plan.json')
        cls.L = [L for L in cls.d['links'] if L['name'] == 'link_A23'][0]
        cls.mods = D.module_by_label(cls.d)
        cls.part = P.build_link(cls.d, cls.L, cls.mods)

    def test_control_passes(self):
        m = CK.link_measures(self.d, self.part, self.L)
        self.assertAlmostEqual(m['journal_r_mm'], self.d['module']['fused_top']['journal_r'], places=6)
        self.assertEqual([m[k]['missing'] for k in ('rotor_holes', 'counterbores', 'insert_holes')], [0, 0, 0])

    def test_journal_radius_is_measured_not_echoed(self):
        """EXO-812 survivor 1: a journal 0.2 mm larger in the solid must read 15.25, not the plan's 15.05."""
        import copy
        d2 = copy.deepcopy(self.d)
        d2['module']['fused_top']['journal_r'] += 0.2
        p = P.build_link(d2, self.L, D.module_by_label(d2))
        m = CK.link_measures(self.d, p, self.L)
        self.assertAlmostEqual(m['journal_r_mm'], self.d['module']['fused_top']['journal_r'] + 0.2, places=6)

    def test_web_across_a_rotor_bore(self):
        """EXO-812 survivor 2 and Codex: a 1 mm web across a rotor screw bore (two blind holes
        from opposite sides) must not read as one clear bore."""
        rh = self.d['module']['rotor_holes']
        FA = self.part.meta['frame_a']
        x, y = rh['radius'] * math.cos(math.radians(rh['angles_deg'][0])), rh['radius'] * math.sin(math.radians(rh['angles_deg'][0]))
        zm = 0.5 * (self.d['module']['fused_top']['journal_z'][0] + rh['seat_z'])
        p = P.Part(self.part.name, 'link', web_across(self.part.shape, FA, x, y, zm - 0.5, zm + 0.5), self.part.body,
                   **self.part.meta)
        m = CK.link_measures(self.d, p, self.L)
        self.assertEqual(m['rotor_holes']['missing'], 1, m['rotor_holes'])
        self.assertEqual(len(m['rotor_holes']['runs_measured_mm'][0]), 2)

    def test_bore_through_a_pocket_stays_one(self):
        """The other side of the rule: air between two faces of one bore keeps it one run."""
        s = G.box(-10, 10, -10, 10, 0, 10).cut(G.cylinder(1.6, -1, 11)).cut(G.box(-10, 10, -3, 3, 4, 6))
        g = [c for c in CK.coaxial_cylinders(s, (T.I3, [0.0, 0.0, 0.0])) if abs(c['r'] - 1.6) < 1e-9]
        self.assertEqual(len(g), 1)
        self.assertEqual(len(g[0]['runs']), 1, g)

    def test_section_turned_one_degree_fails(self):
        """EXO-812 survivor 4 (a 30 deg tolerance passed): the ribbon drawn 1 deg off its frame
        fails the build's ribbon_section check; the check reads 1.000 deg."""
        with mock.patch.object(G, 'carried_normals', turned(1.0)):
            p = P.build_link(self.d, self.L, self.mods)
        s = CK.section_frames(self.d, p, self.L)
        self.assertAlmostEqual(s['turn_from_carried_max_deg'], 1.0, delta=1e-3)
        real = P.build_link

        def planted(d, L, mods):
            with mock.patch.object(G, 'carried_normals', turned(1.0)):
                return real(d, L, mods)
        with mock.patch.object(P, 'build_link', planted):
            rep = build(small_dump(), interference=False)
        c = rep['checks']['ribbon_section']
        self.assertEqual(c['state'], 'FAIL', c)
        self.assertIn('section turned 1', c['why'])


class Junction(unittest.TestCase):
    """EXO-788 PL20: a frame that jumps 10 deg at each junction read 9.9e-14."""

    def test_planted_jump_reads_ten_degrees(self):
        d = D.load(T.fixture_path('gen-v0_panda_link45.plan.json'))
        L = d['links'][0]
        with mock.patch.object(G, 'carried_normals', turned(10.0, step=True)):
            p = P.build_link(d, L, D.module_by_label(d))
            s = CK.section_frames(d, p, L)
        steps = [j['step_deg'] for j in s['junctions'] if 'step_deg' in j]
        self.assertGreaterEqual(len(steps), 3)
        for x in steps:
            self.assertAlmostEqual(x, 10.0, delta=0.01)

    def test_control_is_flush(self):
        d = D.load(T.fixture_path('gen-v0_panda_link45.plan.json'))
        L = d['links'][0]
        p = P.build_link(d, L, D.module_by_label(d))
        s = CK.section_frames(d, p, L)
        self.assertLess(s['junction_step_max_deg'], 1e-6)


class SectionSize(unittest.TestCase):
    """EXO-788 PL16, PL06: a section swapped to 8 x 52, or 0.2 mm wider, passed on short links."""

    def planted(self, swap=False, wider=0.0):
        real = G.ribbon_segment

        def seg(s, hw, ht, n0, *a, **k):
            if swap:
                hw, ht = ht, hw
            return real(s, hw + 0.5 * wider, ht, n0, *a, **k)
        return mock.patch.object(G, 'ribbon_segment', seg)

    def test_swapped_and_wider_fail_where_the_ribbon_shows(self):
        for kw in ({'swap': True}, {'wider': 0.2}):
            with self.planted(**kw):
                rep = build(small_dump(), interference=False)
            self.assertEqual(rep['checks']['ribbon_section']['state'], 'FAIL', (kw, rep['checks']['ribbon_section']))
            self.assertEqual(rep['exit_code'], 1)

    def test_where_the_ribbon_never_shows_it_says_not_measured(self):
        with self.planted(swap=True):
            rep = build(small_dump(('A1', 'A2')), interference=False)
        c = rep['checks']['ribbon_section']
        self.assertIn(c['state'], ('FAIL', 'NOT_PERFORMED'), c)
        self.assertNotEqual(c['state'], 'PASS')
        self.assertFalse(rep['result'].startswith('COMPLETE'))


class EndCarrier(unittest.TestCase):
    """Codex: a 1 mm web across an end-carrier screw bore passed every test."""

    def test_web_in_the_end_link_rotor_bore(self):
        E = T.end_link()
        d = {'module': T.MODULE, 'planner': {'tag': 'gen-v3'},
             'modules': [{'label': 'A1', 'joint': 'j1', 'R': T.I3, 't': [0.0, 0.0, 0.0]},
                         {'label': 'A2', 'joint': 'j2', 'R': T.I3, 't': [0.0, 0.0, 0.0]}]}
        p = P.build_end_link(d, E)
        self.assertEqual(CK.end_link_measures(d, p, E)['rotor_holes']['missing'], 0)
        rh = T.MODULE['rotor_holes']
        zm = 0.5 * (T.MODULE['fused_top']['journal_z'][0] + rh['seat_z'])
        q = P.Part(p.name, 'end_link', web_across(p.shape, p.meta['frame_a'], rh['radius'], 0.0, zm - 0.5, zm + 0.5),
                   p.body, **p.meta)
        m = CK.end_link_measures(d, q, E)
        self.assertEqual(m['rotor_holes']['missing'], 1, m['rotor_holes'])


class BuildChecks(unittest.TestCase):
    def test_flipped_axis_fails_fk_and_axes(self):
        """Codex: a flipped axis must fail. The dump's module A3 turned 180 deg about x (its z and
        so its signed axis flipped): the device URDF moves A3's bodies the other way."""
        d = small_dump()
        m = [x for x in d['modules'] if x['label'] == 'A3'][0]
        R = np.array(m['R']) @ np.diag([1.0, -1.0, -1.0])
        m['R'] = R.tolist()
        rep = build(d, interference=False)
        self.assertEqual(rep['checks']['device_fk_vs_robot']['state'], 'FAIL', rep['checks']['device_fk_vs_robot'])
        self.assertEqual(rep['checks']['axes_vs_urdf']['state'], 'FAIL')
        self.assertEqual(rep['exit_code'], 1)

    def test_shifted_joint_line_fails_fk(self):
        """A joint line moved 0.5 mm off the robot's (module A3's origin moved along its x): no
        rotation differs, only where the bodies go; the device FK check fails on the distance."""
        d = small_dump()
        m = [x for x in d['modules'] if x['label'] == 'A3'][0]
        R = np.array(m['R'])
        m['t'] = (np.array(m['t']) + 0.5 * R[:, 0]).tolist()
        rep = build(d, interference=False)
        c = rep['checks']['device_fk_vs_robot']
        self.assertEqual(c['state'], 'FAIL', c)
        self.assertGreater(c['max_mm'], 0.1)
        self.assertLess(c['max_deg'], 1e-6)

    def test_open_mesh_fails_meshes_and_interference(self):
        real = MS.tessellate
        calls = []

        def planted(shape, *a, **k):
            V, Tr, bad = real(shape, *a, **k)
            calls.append(1)
            return (V, Tr[:-4], bad) if len(calls) == 1 else (V, Tr, bad)
        with mock.patch.object(MS, 'tessellate', planted):
            rep = build(small_dump())
        self.assertEqual(rep['checks']['meshes']['state'], 'FAIL')
        self.assertEqual(rep['checks']['interference']['state'], 'FAIL')
        self.assertIn('NOT CHECKED', rep['checks']['interference']['why'])

    def test_package_with_a_missing_mesh_fails(self):
        real = X.write_package

        def planted(*a, **k):
            out = real(*a, **k)
            meshes = sorted(os.listdir(os.path.join(out['path'], 'meshes')))
            os.remove(os.path.join(out['path'], 'meshes', meshes[0]))
            return out
        with mock.patch.object(X, 'write_package', planted):
            rep = build(small_dump(), interference=False)
        self.assertIn(rep['checks']['urdf_package']['state'], ('FAIL', 'NOT_PERFORMED'))
        self.assertEqual(rep['exit_code'], 1)

    def test_stop_window_off_the_stop_fails(self):
        """The dump's stop window for A2 moved 5 deg past where the stop blocks meet."""
        full = T.fixture('gen-v3_yam.plan.json')
        d = small_dump()
        w = dict(full['planner_stop_windows_deg'])
        d['planner_stop_windows_deg'] = {'A2': [w['A2'][0] - 5.0, w['A2'][1]], 'A3': w['A3']}
        rep = build(d)
        self.assertEqual(rep['checks']['stops']['state'], 'FAIL', rep['checks']['stops'])


if __name__ == '__main__':
    unittest.main()
