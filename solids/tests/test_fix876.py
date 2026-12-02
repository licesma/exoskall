"""EXO-876, the reviews' residual list (Codex EXO-837, Fable EXO-838) and EXO-878: each witness as a
test that fails when the fault it names comes back. Per-module stops (the round 4 iiwa 14 dump),
truthful joint bounds, the three item states, W x T by line probes, outputs, clash wording, the
default sample, zones no larger than their contact, screw gauges, an independent section frame,
the viewer's port, start pose and camera."""
import contextlib
import copy
import gzip
import io
import json
import math
import os
import socket
import tempfile
import unittest

from unittest import mock

import numpy as np
from build123d import Axis, Location, Shell, Solid
from scipy.spatial.transform import Rotation

import probe as T
from exosolid import __main__ as CLI, build as B, check as CK, clash as CL, contacts as CT, dump as D
from exosolid import export as X, geom as G, meshes as MS, parts as P, pose as K, render as RD

REPO = D.REPO
I = (np.eye(3), np.zeros(3))
YAM3 = os.path.join(REPO, 'scores', 'gen-v3__criteria-v0__scorer-3', 'dumps', 'yam.plan.json')
_TMP = tempfile.TemporaryDirectory()


def iiwa_round4():
    """The round 4 iiwa 14 dump (tools/plan_dump.py with carry_stops): A2, A4, A6 plan 60 deg stators."""
    path = os.path.join(_TMP.name, 'iiwa_round4.plan.json')
    if not os.path.isfile(path):
        with gzip.open(T.fixture_path('round4_kuka_iiwa14.plan.json.gz')) as fh, open(path, 'wb') as out:
            out.write(fh.read())
    return D.load(path)


def mrun(parts, entries=None, P_=None):
    rest = [I] * (1 + max(p.body for p in parts))
    ms = MS.MeshSet(parts, rest)
    return CL.run(parts, ms, P_ or rest, CT.by_pair(entries or []), CL.Zones(rest)), ms


def cli(args):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = CLI.main(args)
    return rc, buf.getvalue().strip().split('\n')


def small_dump(labels=('A2', 'A3')):
    d = T.fixture('gen-v3_yam.plan.json')
    d['modules'] = [m for m in d['modules'] if m['label'] in labels]
    d['links'] = [L for L in d['links'] if L['a'] in labels and L['b'] in labels]
    d['end_link'] = None
    d['status'] = 'complete'
    for k in ('planner_range_gate', 'planner_coverage', 'planner_stop_windows_deg', 'planner_modules'):
        d.pop(k, None)
    d['planner_reference_pose_deg'] = dict((lab, 0.0) for lab in labels)
    return d


class PerModuleStops(unittest.TestCase):
    """EXO-878, Codex 6: each module's own stop record is drawn and checked."""

    @classmethod
    def setUpClass(cls):
        cls.d = iiwa_round4()
        cls.src = P.StandInModule(P.module_numbers(cls.d))
        cls.mods = P.build_modules(cls.d, cls.src)

    def test_each_stop_drawn_from_its_own_record(self):
        for p in self.mods:
            if p.kind != 'joint_stop':
                continue
            m = [x for x in self.d['modules'] if x['label'] == p.meta['joint']][0]
            got = CK.joint_stop_measures(p, m['joint_stop'])
            self.assertTrue(got['ok'], (p.name, got))
            self.assertAlmostEqual(got['arc_deg'][0], m['joint_stop']['arc_deg'], places=6)

    def test_shared_block_is_not_the_record(self):
        """The planted fault of EXO-878: A2 drawn with the shared 15 deg block reads off its 60 deg record."""
        a2 = [p for p in self.mods if p.name == 'A2 joint stop'][0]
        shared = P.StandInModule(self.d['module']).bodies(None)
        q = P.Part('A2 joint stop', 'joint_stop', G.place([b for b in shared if b[1] == 'joint_stop'][0][3], a2.meta['frame']),
                   a2.body, joint='A2', side='stator')
        q.meta['frame'] = a2.meta['frame']
        self.assertFalse(CK.joint_stop_measures(q, self.d['modules'][1]['joint_stop'])['ok'])

    def test_first_contact_at_the_planned_window_ends(self):
        """+-120 deg on A2: no overlap 0.25 deg inside, overlap 0.25 deg outside (it touched at +142.5 before)."""
        d = self.d
        parts, _m, _s, inv = B.build_parts(d)
        device, ms, _pkg, robot = T.device(d, parts, inv)
        wins = B.windows_deg(d, robot)
        ref, _ = D.reference_pose_deg(d)
        rows = dict((r['joint'], r) for r in CK.stop_brackets(d, parts, device, ref, ms, wins))
        for lab in ('A2', 'A4', 'A6'):
            self.assertTrue(rows[lab]['pass'], rows[lab])
            self.assertAlmostEqual(rows[lab]['window_deg'][1], 120.0, places=4)

    def test_strong_stop_wider_than_the_pad(self):
        """Codex: an r 33 stator was drawn r 27, and an r 33 link stop made the pad read r 33."""
        d = copy.deepcopy(T.fixture('gen-v3_yam.plan.json'))
        d['modules'][0]['joint_stop'] = dict(d['module']['joint_stop'], r_out=33.0)
        d['links'][0]['stop_block'] = dict(d['links'][0]['stop_block'], r_out=33.0)
        js = [p for p in P.build_modules(d, P.StandInModule(P.module_numbers(d))) if p.name == 'A1 joint stop'][0]
        self.assertEqual(sorted(set(round(c[0], 6) for c in CK.cylinders(js.shape))), [21.05, 33.0])
        part = P.build_link(d, d['links'][0], D.module_by_label(d))
        self.assertAlmostEqual(CK.link_measures(d, part, d['links'][0])['pad_r_mm'], 26.0, places=6)


class JointBounds(unittest.TestCase):
    """Fable 9, Codex 6: a joint with no stop on the device is not given a stop window."""

    def test_bounds_on_gen_v0_kinova_gen3(self):
        d = D.load(os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps', 'kinova_gen3.plan.json'))
        robot = K.Chain(D.urdf_path(d)[0])
        w = B.windows_deg(d, robot)
        self.assertEqual(w['A1'][2], 'none')
        self.assertIsNone(w['A1'][0])
        self.assertEqual(w['A2'][2], 'device stop')
        joints = X.joint_rows(d, robot, w)
        self.assertEqual([j['type'] for j in joints if j['label'] in ('A1', 'A3', 'A5', 'A7')], ['continuous'] * 4)

    def test_last_joint_of_a_gen_v0_arm_is_the_robot_limit(self):
        d = D.load(os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps', 'ur5e.plan.json'))
        robot = K.Chain(D.urdf_path(d)[0])
        w = B.windows_deg(d, robot)
        self.assertEqual(w['A6'][2], 'robot limit')
        self.assertEqual(w['A6'][:2], robot.limits_deg(d['modules'][-1]['joint']))


class ItemStates(unittest.TestCase):
    """Codex 1, Fable 3: COMPLETE only when every check measured every item it covers."""

    def test_partly_measured_axes_are_not_pass(self):
        got = B._items(['A1'], [], [], [('A2', 'no r 27 cylinder on the stator')], 'modules')
        self.assertEqual(got['state'], 'PARTLY_PERFORMED')
        self.assertIn('A2', got['why'])
        self.assertEqual(B._items([], [], [('A6', 'no stop')], [], 'joints')['state'], 'NOT_APPLICABLE')

    def test_enlarged_stator_is_not_complete(self):
        d = small_dump()
        path = os.path.join(_TMP.name, 'stator.json')
        json.dump(d, open(path, 'w'))
        real = B.build_parts

        def big(d_, *a, **k):
            parts, missing, source, inv = real(d_, *a, **k)
            for p in parts:
                if p.name == 'A2 stator':
                    p.shape = G.place(G.cylinder(27.2, *d_['module']['stator_z']), p.meta['frame'])
            return parts, missing, source, inv
        with mock.patch.object(B, 'build_parts', big):
            rc, lines = cli([path, '--out', os.path.join(_TMP.name, 'stator'), '--no-render'])
        rep = json.load(open(os.path.join(_TMP.name, 'stator', 'gen-v3__yam.report.json')))
        self.assertEqual(rep['checks']['axes_vs_urdf']['state'], 'PARTLY_PERFORMED')
        self.assertTrue(rep['result'].startswith('BUILT, NOT ALL CHECKS PERFORMED'), rep['result'])

    def test_skipped_on_request_has_its_own_words(self):
        path = os.path.join(_TMP.name, 'skip.json')
        json.dump(small_dump(), open(path, 'w'))
        rc, lines = cli([path, '--out', os.path.join(_TMP.name, 'skip'), '--no-render', '--no-interference'])
        self.assertEqual(rc, 0)
        self.assertTrue(lines[-1].startswith('BUILT, CHECKS SKIPPED ON REQUEST'), lines[-1])

    def test_fail_line_is_the_last_line(self):
        path = os.path.join(_TMP.name, 'last.json')
        json.dump(small_dump(), open(path, 'w'))
        with mock.patch.object(CK, 'module_axes', side_effect=RuntimeError('planted')):
            rc, lines = cli([path, '--out', os.path.join(_TMP.name, 'last'), '--no-render', '--no-interference'])
        self.assertEqual(rc, 1)
        self.assertTrue(lines[-1].startswith('FAIL:'), lines[-1])


class RibbonProbes(unittest.TestCase):
    """Fable 8, Codex: W x T on links fused with a pad or plate: +0.2, +2 mm width, -0.4 mm thickness."""

    def probe(self, path, name, dw=0.0, dt=0.0):
        d = D.load(path)
        L = [x for x in d['links'] if x['name'] == name][0]
        L2 = copy.deepcopy(L)
        L2['section']['width'] += dw
        L2['section']['thickness'] += dt
        return CK.ribbon_probes(d, P.build_link(d, L2, D.module_by_label(d)), L)

    def test_yam_link_a12(self):
        self.assertTrue(self.probe(YAM3, 'link_A12')['W'].startswith('MEASURED'))
        self.assertEqual(self.probe(YAM3, 'link_A12', dw=2.0)['W'], 'FAIL')
        self.assertEqual(self.probe(YAM3, 'link_A12', dw=0.2)['W'], 'FAIL')

    def test_buried_link_is_not_applicable(self):
        """gen-v0 YAM link_12 lies inside its pad and plate: the faces at W/2 and T/2 there are theirs."""
        path = os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps', 'yam.plan.json')
        r = self.probe(path, 'link_12')
        self.assertEqual((r['W'], r['T']), ('NOT APPLICABLE', 'NOT APPLICABLE'))

    def test_panda_link_12_thinned(self):
        path = os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps', 'franka_panda.plan.json')
        self.assertTrue(self.probe(path, 'link_12')['T'].startswith('MEASURED'))
        self.assertEqual(self.probe(path, 'link_12', dt=-0.4)['T'], 'FAIL')


class Outputs(unittest.TestCase):
    """Fable 4, Codex 2, 7: input errors never leave old outputs looking current, never erase others."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = self.tmp.name
        self.good = os.path.join(self.dir, 'small.json')
        json.dump(small_dump(), open(self.good, 'w'))

    def tearDown(self):
        self.tmp.cleanup()

    def build(self, out, *extra):
        return cli([self.good, '--out', out, '--no-render', '--no-interference'] + list(extra))

    def test_input_errors_clear_this_prefix(self):
        o = os.path.join(self.dir, 'o')
        for bad in (['--module-step', '/nonexistent.step'], ['--no-brep-check']):
            self.build(o, '--prefix', 'p')
            self.assertTrue(os.path.isfile(os.path.join(o, 'p.report.json')))
            rc, _l = self.build(o, '--prefix', 'p', *bad)
            self.assertEqual(rc, 2)
            self.assertEqual(os.listdir(o), [], bad)

    def test_prefix_does_not_take_another_prefix_views(self):
        o = os.path.join(self.dir, 'o')
        os.makedirs(o)
        open(os.path.join(o, 'p_x_iso.png'), 'w').close()
        self.build(o, '--prefix', 'p')
        self.assertTrue(os.path.isfile(os.path.join(o, 'p_x_iso.png')))

    def test_truncated_input_keeps_other_builds(self):
        o = os.path.join(self.dir, 'o')
        self.build(o, '--prefix', 'alpha')
        self.build(o, '--prefix', 'beta')
        tr = os.path.join(self.dir, 'truncated.json')
        open(tr, 'w').write('{"format": "exo-pl')
        rc, _l = cli([tr, '--out', o])
        self.assertEqual(rc, 2)
        self.assertIn('alpha.report.json', os.listdir(o))
        self.assertIn('beta.report.json', os.listdir(o))

    def test_error_trace_cleared_by_a_later_run(self):
        o = os.path.join(self.dir, 'o')
        with mock.patch.object(B, 'build_parts', side_effect=RuntimeError('planted')):
            rc, _l = self.build(o)
        self.assertEqual(rc, 1)
        self.assertEqual([f for f in os.listdir(o) if f.endswith('.error.txt')], ['gen-v3__yam.error.txt'])
        self.build(o)
        self.assertEqual([f for f in os.listdir(o) if f.endswith('.error.txt')], [])

    def test_floating_parts_and_commit(self):
        d = D.load(T.fixture_path('gen-v2_so101.plan.json'))
        parts, _m, _s, inv = B.build_parts(d)
        _dev, _ms, pkg, _r = T.device(d, parts, inv)
        man = json.load(open(os.path.join(pkg['path'], 'manifest.json')))
        g = man['disconnected'][0]
        self.assertNotIn('A4 rotor face', g['floating_parts'])
        self.assertIn('A5 stator', g['floating_parts'])
        want = os.popen('git -C %s log -1 --format=%%h -- solids' % REPO).read().strip()
        self.assertEqual(man['builder']['commit'], want)


class ClashWording(unittest.TestCase):
    """Fable 10, Codex 4: pairs checked and both error directions; an exact fit is UNRESOLVED."""

    def test_exact_fit_is_unresolved_near_the_line(self):
        pin = Solid.make_cylinder(26, 50).rotate(Axis.Z, 360 / 252 / 2)
        bore = Solid.make_cylinder(35, 50).cut(Solid.make_cylinder(26, 50))
        res, _ms = mrun([P.Part('pin', 'link', pin, 0), P.Part('bore', 'link', bore, 0)])
        self.assertTrue(res['rows'][0]['class'].startswith(CL.UNRESOLVED), res['rows'][0])

    def test_real_overlap_stays_a_clash(self):
        a = Solid.make_box(50, 50, 10)
        b = Solid.make_box(50, 50, 10).moved(Location((0, 0, 8)))
        res, _ms = mrun([P.Part('a', 'link', a, 0), P.Part('b', 'link', b, 0)])
        self.assertTrue(res['rows'][0]['class'].startswith('CLASH'))

    def test_thin_overlap_listed_near_the_line(self):
        r, h, depth = 100.0, 500.0, 0.0026
        cyl = Solid.make_cylinder(r, h).rotate(Axis.Z, 360 / 252 / 2)
        border = Solid.make_box(2, 12, h).moved(Location((r - depth, -6, 0)))
        res, _ms = mrun([P.Part('pin', 'link', cyl, 0), P.Part('border', 'link', border, 1)])
        self.assertEqual([(x['a'], x['b']) for x in res['near_line']], [('pin', 'border')])

    def test_open_shell_caption(self):
        box = Solid.make_box(10, 10, 10)
        ps = [P.Part('open', 'probe', Shell(box.faces()[:5]), 0),
              P.Part('inside', 'probe', Solid.make_box(6, 6, 6).translate((2, 2, 2)), 0)]
        res, _ms = mrun(ps)
        rep = {'planner_tag': 'gen-v3', 'arm': 'yam', 'pose': {}, 'interference': {'drawn_pose': res}, 'result': 'FAIL'}
        cap = [c for c, _k in RD.caption_lines(rep, {'modules': []}, None, None)]
        self.assertTrue(any(c.startswith('clashes at this pose: NO pair checked') and '0 of 1 pairs checked' in c
                            for c in cap), cap)
        self.assertTrue(any('a true 1.25 mm3 reads 0' in c and '4.13 mm3' in c for c in cap), cap)


class DefaultSample(unittest.TestCase):
    """Fable 5: the default clash poses: seeded, inside the windows, stated."""

    def test_sample_inside_the_windows_and_seeded(self):
        wins = {'A1': (-10.0, 30.0, 'device stop', ''), 'A2': (None, None, 'none', '')}
        a = B.sampled_poses(['A1', 'A2'], wins)
        self.assertEqual(len(a), len(B.SAMPLE_FRACTIONS) + B.SAMPLE_RANDOM)
        self.assertEqual(a, B.sampled_poses(['A1', 'A2'], wins))
        for _k, q in a:
            self.assertTrue(-10.0 <= q['A1'] <= 30.0 and -180.0 <= q['A2'] <= 180.0)
        self.assertEqual(a[0][1]['A1'], 0.0)

    def test_build_states_its_coverage(self):
        path = os.path.join(_TMP.name, 'cover.json')
        json.dump(small_dump(), open(path, 'w'))
        cli([path, '--out', os.path.join(_TMP.name, 'cover'), '--no-render'])
        rep = json.load(open(os.path.join(_TMP.name, 'cover', 'gen-v3__yam.report.json')))
        cov = rep['interference_coverage']
        self.assertEqual(cov['sampled'], len(B.SAMPLE_FRACTIONS) + B.SAMPLE_RANDOM)
        self.assertEqual(cov['words'], 'sampled, not a proof of clearance')
        self.assertTrue(any('sampled, not a proof of clearance' in c for c, _k in rep['caption']))


class Zones(unittest.TestCase):
    """Fable 6, Codex 3: a zone is no larger than its contact; the class comes from the entry."""

    @classmethod
    def setUpClass(cls):
        cls.d = D.load(T.fixture_path('gen-v3_yam.plan.json'))
        cls.parts, _m, _s, cls.inv = B.build_parts(cls.d)
        cls.F1 = (cls.d['modules'][0]['R'], cls.d['modules'][0]['t'])

    def swap(self, name, shape):
        out = []
        for p in self.parts:
            if p.name == name:
                q = P.Part(p.name, p.kind, shape, p.body, p.color, **p.meta)
                out.append(q)
            else:
                out.append(p)
        return out

    def run_pose(self, parts, q=None):
        device, ms, pkg, _r = T.device(self.d, parts, self.inv)
        ref, _ = D.reference_pose_deg(self.d)
        qq = dict(ref)
        qq.update(q or {})
        return CL.run(parts, ms, device.placements(qq), CT.by_pair(pkg['contacts']), CL.Zones(X.body_frames(self.d)), {})

    def cls_of(self, res, a, b):
        return [r for r in res['rows'] if {r['a'], r['b']} == {a, b}]

    def test_ring_around_the_journal_is_a_clash(self):
        """Fable: 884.8 mm3 inside the old bearing room read intended. Fails with PAD_MM 5."""
        link = [p for p in self.parts if p.name == 'link_A12'][0]
        ring = G.place(G.cylinder(17.9, -8.0, -5.001).cut(G.cylinder(15.05, -8.0, -5.001)), self.F1)
        r = self.cls_of(self.run_pose(self.swap('link_A12', link.shape.fuse(ring).clean())), 'link_A12', 'A1 stator')
        self.assertTrue(r[0]['class'].startswith('CLASH'), r)
        self.assertGreater(r[0]['outside_zone_mm3'], 800.0)

    def test_rotor_pin_into_the_stator_and_through_the_stop(self):
        rotor = [p for p in self.parts if p.name == 'A1 rotor face'][0]
        pin = G.place(G.cylinder(2.0, -20.0, -0.2, 10.0, 0.0), self.F1)
        r = self.cls_of(self.run_pose(self.swap('A1 rotor face', rotor.shape.fuse(pin).clean())), 'A1 rotor face', 'A1 stator')
        self.assertTrue(r[0]['class'].startswith('CLASH'), r)
        js = self.d['module']['joint_stop']
        mid = math.radians(0.5 * (js['lo_deg'] + js['hi_deg']))
        pin2 = G.place(G.cylinder(1.5, -3.9, -0.5, 24.0 * math.cos(mid), 24.0 * math.sin(mid)), self.F1)
        r = self.cls_of(self.run_pose(self.swap('A1 rotor face', rotor.shape.fuse(pin2).clean())), 'A1 rotor face', 'A1 joint stop')
        self.assertTrue(r[0]['class'].startswith('CLASH'), r)

    def test_class_from_the_entry_not_the_kind(self):
        """Codex: a fixed stop's kind from stand-in to imported STEP moved 97.547 mm3 to CLASH."""
        s = self.d['module']['joint_stop']
        lp = self.d['links'][0]
        st = lp['stop_block']
        F = (lp['frame_a']['R'], lp['frame_a']['t'])
        Rf, tf = map(np.array, F)
        ang = .5 * (s['lo_deg'] + s['hi_deg']) - st['centre_deg']
        Wm = Rf @ Rotation.from_euler('z', ang, degrees=True).as_matrix() @ Rf.T
        block = G.sector(st['centre_deg'] - st['half_deg'], st['centre_deg'] + st['half_deg'], st['r_in'], st['r_out'],
                         st['z'][0], st['z'][1] + 1.0)
        jstop = G.sector(s['lo_deg'], s['hi_deg'], s['r_in'], s['r_out'], *s['z'])
        got = []
        for k in ('joint_stop', 'module_step'):
            ps = [P.Part('A1 joint stop', k, G.place(jstop, F), 0, joint='A1', side='stator'),
                  P.Part('link_A12', 'link', G.place(block, F), 1, a='A1', stop=st, frame_a=F)]
            res, _ms = mrun(ps, CT.intended(self.d, ps), [I, (Wm, tf - Wm @ tf)])
            got.append(res['rows'][0]['class'])
        self.assertEqual(got[0], got[1])
        self.assertTrue(got[0].startswith('stop contact'), got)

    def test_module_pair_allowance_is_its_own_overlap(self):
        entries = CT.intended(self.d, self.parts)
        e = dict((frozenset((x['a'], x['b'])), x) for x in entries)
        self.assertEqual(e[frozenset(('A1 stator', 'A1 rotor face'))]['allowance_mm3'], 0.0)
        box = self.d['module']['actuator_box']
        vol = (box['x'][1] - box['x'][0]) * (box['y'][1] - box['y'][0]) * (min(box['z'][1], -4.0) - max(box['z'][0], -24.5))
        self.assertAlmostEqual(e[frozenset(('A1 stator', 'A1 actuator'))]['allowance_mm3'], vol, delta=0.05 * vol)


class Bores(unittest.TestCase):
    """Codex 5, Fable 7: a bore is clear only when a screw gauge meets no material."""

    def test_webs_and_constrictions(self):
        d = D.load(os.path.join(REPO, 'scores', 'gen-v2__criteria-v0__scorer-3', 'dumps', 'franka_panda.plan.json'))
        e = d['end_link']
        p = P.build_end_link(d, e)
        F = p.meta['frame_a']
        rh = d['module']['rotor_holes']
        a = math.radians(rh['angles_deg'][0])
        x, y, r = rh['radius'] * math.cos(a), rh['radius'] * math.sin(a), rh['hole_r']

        def tool(rad, z0, z1):
            return G.place(G.cylinder(rad, z0, z1, x, y), F)
        half = G.place(G.box(x - r - 0.1, x, y - r - 0.1, y + r + 0.1, 3, 4), F)
        self.assertEqual(CK.end_link_measures(d, p, e)['rotor_holes']['missing'], 0)
        for name, shape in (('offset web below a pocket', p.shape.cut(tool(r + .5, .5, 5.5)).fuse(tool(r + .6, 1.3, 2))),
                            ('r 0.8 constriction', p.shape.fuse(tool(r + .1, 3, 4).cut(tool(r * .5, 2, 5)))),
                            ('web with a r 0.3 hole', p.shape.fuse(tool(r + .1, 3, 4).cut(tool(0.3, 2, 5)))),
                            ('half web', p.shape.fuse(half))):
            q = copy.copy(p)
            q.shape = shape.clean()
            self.assertEqual(CK.end_link_measures(d, q, e)['rotor_holes']['missing'], 1, name)


class IndependentFrame(unittest.TestCase):
    """Codex 5: a 1 deg error shared by the builder's frame rule and the check read 0 deg."""

    def test_shared_frame_error_is_read(self):
        d = D.load(os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps', 'yam.plan.json'))
        L = next(x for x in d['links'] if x['name'] == 'link_23')
        s = L['centre_line'][0]
        tau = np.subtract(s['p1'], s['p0'])
        tau = tau / np.linalg.norm(tau)
        carry = G.carried_normals

        def tilt(cl):
            Rt = Rotation.from_rotvec(tau * np.deg2rad(1))
            return [(Rt.apply(a).tolist(), Rt.apply(b).tolist()) for a, b in carry(cl)]
        with mock.patch.object(G, 'carried_normals', tilt):
            part = P.build_link(d, L, D.module_by_label(d))
            sec = CK.section_frames(d, part, L)
        self.assertAlmostEqual(sec['turn_from_carried_max_deg'], 1.0, places=3)


class Viewer(unittest.TestCase):
    """Fable 1 and suggestion 2, Codex suggestion 3: the port bound, the exact start pose, the bound
    labels, a camera that shows the pose."""

    @classmethod
    def setUpClass(cls):
        import viser
        from exosolid import sliders as S
        cls.S = S
        cls.tmp = tempfile.TemporaryDirectory()
        d = D.load(T.fixture_path('gen-v0_panda_link45.plan.json'))
        parts, _m, _s, inv = B.build_parts(d)
        out = os.path.join(cls.tmp.name, 'views', 'gen-v0__franka_panda')
        os.makedirs(out)
        robot = K.Chain(D.urdf_path(d)[0])
        ms = MS.MeshSet(parts, X.body_frames(d))
        ref, src = D.reference_pose_deg(d)
        X.write_package(d, parts, ms, inv, out, 'gen-v0__franka_panda', robot, B.windows_deg(d, robot),
                        {'reference_deg': ref, 'reference_from': src, 'witnesses': []})
        s = socket.socket()
        s.bind(('127.0.0.1', 0))
        cls.port = s.getsockname()[1]
        s.close()
        cls.server = viser.ViserServer(host='127.0.0.1', port=cls.port, verbose=False)
        cls.app = S.App(cls.server, os.path.join(cls.tmp.name, 'views'))
        cls.app.load('franka_panda', 'gen-v0')

    @classmethod
    def tearDownClass(cls):
        cls.server.stop()
        cls.tmp.cleanup()

    def test_start_pose_exact_not_clamped(self):
        q = self.app.q_deg()
        self.assertEqual(q['panda_joint4'], 0.0)
        s, lo, hi = self.app.sliders['panda_joint4']
        self.assertLess(hi, 0.0)
        self.assertIn('drawn exactly', self.app.pose_note)
        self.assertIn('q = 0', self.app.pose_note)

    def test_labels_say_what_bounds_each_joint(self):
        names = dict((n, s.label) for n, (s, _lo, _hi) in self.app.sliders.items())
        self.assertIn('device stop', names['panda_joint4'])
        self.assertIn('robot limit', names['panda_joint1'])

    def test_camera_looks_across_the_bend_plane(self):
        pts = self.app.joint_origins()
        n = np.linalg.svd(pts - pts.mean(axis=0))[2][-1]
        cam = np.subtract(self.server.initial_camera.position, self.server.initial_camera.look_at)
        h = np.array([cam[0], cam[1], 0.0]) / np.linalg.norm(cam[:2])
        nh = np.array([n[0], n[1], 0.0]) / np.linalg.norm(n[:2])
        self.assertGreater(abs(h @ nh), 0.99)

    def test_busy_port_prints_the_port_bound(self):
        import viser
        second = viser.ViserServer(host='127.0.0.1', port=self.port, verbose=False)
        try:
            line = self.S.address_line('127.0.0.1', second, self.port, 'gen-v0', 'franka_panda')
            self.assertNotEqual(second.get_port(), self.port)
            self.assertIn(':%d ' % second.get_port(), line)
            self.assertIn('port %d was busy' % self.port, line)
        finally:
            second.stop()


if __name__ == '__main__':
    unittest.main()
