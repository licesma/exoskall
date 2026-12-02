"""Clash volumes on standard tools (EXO-816): manifold3d on the parts' meshes, posed by pinocchio
on the exported device URDF, intended contacts read from a list (pairs and zones). The
reviewers' witnesses: a real overlap is a CLASH, the stated limits of the mesh chord, an open
mesh is NOT CHECKED, no prefilter skips a pair, a zone holds only what lies inside it (a box far
from any stop, a pin through a stop sector), the gen-v3 YAM pose (0, 5, 5, -70, 0, 0), and the
witness replay credits the side of a mapped module that actually touches."""
import math
import unittest

import numpy as np
from build123d import Axis, Location, Shell, Solid

import probe as T
from exosolid import build as B, clash as CL, contacts as CT, dump as D, geom as G, meshes as MS, parts as P

IDENT = (np.eye(3), np.zeros(3))


def run(parts, P_=None, entries=None):
    rest = [IDENT] * (1 + max(p.body for p in parts))
    ms = MS.MeshSet(parts, rest)
    res = CL.run(parts, ms, P_ or rest, CT.by_pair(entries or []), CL.Zones(rest))
    return res, ms


def row(res, a, b):
    for r in res['rows']:
        if {r['a'], r['b']} == {a, b}:
            return r
    return None


class Overlaps(unittest.TestCase):
    def test_real_overlap_is_a_clash(self):
        """Two boxes 2 mm into each other: 50 x 50 x 2 = 5000 mm3, a CLASH."""
        a = Solid.make_box(50, 50, 10)
        b = Solid.make_box(50, 50, 10).moved(Location((0, 0, 8)))
        res, _ms = run([P.Part('a', 'link', a, 0), P.Part('b', 'link', b, 0)])
        self.assertAlmostEqual(res['rows'][0]['volume_mm3'], 5000.0, places=3)
        self.assertTrue(res['rows'][0]['class'].startswith('CLASH'))

    def test_penetration_deeper_than_the_chord(self):
        """A r 100 cylinder 0.2 mm into a flat (circle segment x height, analytic): found within
        the chord's share of it."""
        r, h, depth = 100.0, 50.0, 0.2
        pin = Solid.make_cylinder(r, h)
        flat = Solid.make_box(2, 60, h).moved(Location((r - depth, -30, 0)))
        want = h * (r * r * math.acos(1 - depth / r) - (r - depth) * math.sqrt(2 * r * depth - depth ** 2))
        res, _ms = run([P.Part('pin', 'link', pin, 0), P.Part('flat', 'link', flat, 0)])
        got = row(res, 'pin', 'flat')
        self.assertTrue(got['class'].startswith('CLASH'), got)
        self.assertAlmostEqual(got['volume_mm3'], want, delta=0.1 * want)

    def test_stated_limit_thin_penetration(self):
        """The stated limit: a 0.0026 mm penetration (1.24992 mm3 true) is thinner than the chord
        and the mesh reads it as nothing (README: an overlap thinner than about the chord can read 0)."""
        r, h, depth = 100.0, 500.0, 0.0026
        pin = Solid.make_cylinder(r, h).rotate(Axis.Z, 360 / 252 / 2)
        border = Solid.make_box(2, 12, h).moved(Location((r - depth, -6, 0)))
        res, _ms = run([P.Part('pin', 'link', pin, 0), P.Part('border', 'link', border, 0)])
        got = row(res, 'pin', 'border')
        self.assertTrue(got is None or got['volume_mm3'] < 1.0, got)

    def test_stated_limit_exact_fit(self):
        """The stated limit the other way: a r 26 pin in a bore of the same radius (true overlap
        0) reads at most its lateral area x chord."""
        pin = Solid.make_cylinder(26, 50).rotate(Axis.Z, 360 / 252 / 2)
        cover = Solid.make_cylinder(35, 50).cut(Solid.make_cylinder(26, 50))
        res, _ms = run([P.Part('pin', 'link', pin, 0), P.Part('cover', 'link', cover, 0)])
        got = row(res, 'pin', 'cover')
        bound = 2 * math.pi * 26 * 50 * MS.TOL
        self.assertTrue(got is None or got['volume_mm3'] <= bound, (got, bound))

    def test_no_prefilter_every_pair_checked(self):
        """Codex's sphere probe: no own box test decides a pair; two r 100 spheres 1 mm into each
        other give the lens volume (two caps of height 0.5 mm)."""
        r, delta = 100.0, 1.0
        a = Solid.make_sphere(r)
        b = Solid.make_sphere(r).moved(Location((2 * r - delta, 0, 0)))
        far = Solid.make_box(1, 1, 1).moved(Location((1000, 0, 0)))
        res, _ms = run([P.Part('a', 'link', a, 0), P.Part('b', 'link', b, 0), P.Part('far', 'link', far, 0)])
        self.assertEqual(res['pairs_checked'], 3)
        want = 2 * math.pi * (delta / 2) ** 2 * (3 * r - delta / 2) / 3
        self.assertAlmostEqual(row(res, 'a', 'b')['volume_mm3'], want, delta=0.1 * want)


class OpenMesh(unittest.TestCase):
    def test_open_shell_is_not_checked(self):
        """Fable: an open shell read 0 mm3 against a cube inside it."""
        box = Solid.make_box(10, 10, 10)
        sh = Shell(box.faces()[:5])
        cube = Solid.make_box(6, 6, 6).moved(Location((2, 2, 2)))
        res, ms = run([P.Part('open', 'link', sh, 0), P.Part('cube', 'link', cube, 0)])
        self.assertFalse(ms.usable[0])
        self.assertEqual(res['rows'][0]['class'], 'NOT CHECKED')
        self.assertIsNone(res['rows'][0]['volume_mm3'])
        self.assertEqual(len(res['not_checked']), 1)


class IntendedContactsAreData(unittest.TestCase):
    """The zones come from the intended contacts list and hold only what lies inside them."""

    def module_parts(self, extra):
        d = {'module': T.MODULE, 'modules': [{'label': 'A1', 'joint': 'j1', 'R': T.I3, 't': [0.0, 0.0, 0.0]}]}
        js = T.MODULE['joint_stop']
        stop = P.Part('A1 joint stop', 'joint_stop', G.sector(js['lo_deg'], js['hi_deg'], js['r_in'], js['r_out'],
                                                             js['z'][0], js['z'][1]), 0, joint='A1', side='stator')
        stop.meta['frame'] = (T.I3, [0.0, 0.0, 0.0])
        return d, [stop] + extra

    def test_box_far_from_any_stop_is_a_clash(self):
        """Codex: a 27 mm3 overlap at (100, 100, 100) read 'stop contact' by its labels."""
        cube = Solid.make_box(3, 3, 3).translate((100, 100, 100))
        d, parts = self.module_parts([])
        stop_far = P.Part('A1 joint stop', 'joint_stop', cube, 0, joint='A1', side='stator')
        link = P.Part('link_A12', 'link', cube, 1, a='A1', stop={'centre_deg': 168.0, 'half_deg': 7.5, 'r_in': 21.05,
                                                                 'r_out': 27.0, 'z': [-3.6, 0.0]})
        link.meta['frame_a'] = (T.I3, [0.0, 0.0, 0.0])
        parts = [stop_far, link]
        entries = CT.intended(d, parts)
        self.assertEqual([[z['name'] for z in e['zones']] for e in entries],
                         [['journal and fused top of link_A12', 'stop block of link_A12']])
        res, _ms = run(parts, entries=entries)
        got = row(res, 'A1 joint stop', 'link_A12')
        self.assertTrue(got['class'].startswith('CLASH'), got)
        self.assertAlmostEqual(got['outside_zone_mm3'], 27.0, delta=1e-6)

    def test_carrier_pin_through_the_stop_sector_is_a_clash(self):
        """Codex: a pin of a carrier with no stop ear through the joint stop sector, 9.42 mm3, was
        omitted as 'stop contact'. No stop block, no intended pair: a CLASH."""
        d, parts = self.module_parts([])
        js = T.MODULE['joint_stop']
        beta = math.radians(0.5 * (js['lo_deg'] + js['hi_deg']))
        pin = Solid.make_cylinder(1, 3).translate((24 * math.cos(beta), 24 * math.sin(beta), -3.8))
        link = P.Part('link_A12', 'link', pin, 1, a='A1', stop=None)
        link.meta['frame_a'] = (T.I3, [0.0, 0.0, 0.0])
        parts = parts + [link]
        entries = CT.intended(d, parts)
        self.assertFalse([z for e in entries if 'link_A12' in (e['a'], e['b']) for z in e['zones']
                          if z['class'] == 'stop contact'])
        res, _ms = run(parts, entries=entries)
        got = row(res, 'A1 joint stop', 'link_A12')
        self.assertTrue(got['class'].startswith('CLASH'), got)
        self.assertAlmostEqual(got['volume_mm3'], 3 * math.pi, delta=0.05)

    def test_stop_block_engaging_is_a_stop_contact(self):
        """The link's own stop block inside the joint stop sector: inside the stop block zone."""
        d, parts = self.module_parts([])
        js = T.MODULE['joint_stop']
        mid = 0.5 * (js['lo_deg'] + js['hi_deg'])
        st = {'centre_deg': mid, 'half_deg': 3.0, 'r_in': js['r_in'], 'r_out': js['r_out'], 'z': [js['z'][0], js['z'][1] - 1.0]}
        block = G.sector(mid - 3.0, mid + 3.0, st['r_in'], st['r_out'], st['z'][0], st['z'][1])
        link = P.Part('link_A12', 'link', block, 1, a='A1', stop=st)
        link.meta['frame_a'] = (T.I3, [0.0, 0.0, 0.0])
        parts = parts + [link]
        res, _ms = run(parts, entries=CT.intended(d, parts))
        got = row(res, 'A1 joint stop', 'link_A12')
        self.assertTrue(got['class'].startswith('stop contact'), got)
        self.assertLess(got['outside_zone_mm3'], 1e-3)

    def test_module_bodies_outside_the_envelope(self):
        """Codex: two bodies of one module overlapping by 27 mm3 far from the module were exempt by
        their side labels; the envelope zone holds none of it."""
        a = Solid.make_box(3, 3, 3).translate((100, 100, 100))
        d = {'module': T.MODULE, 'modules': [{'label': 'A1', 'joint': 'j1', 'R': T.I3, 't': [0.0, 0.0, 0.0]}]}
        for side in ('rotor', 'stator'):
            parts = [P.Part('A1 fixed', 'module_step', a, 0, joint='A1', side='stator'),
                     P.Part('A1 test', 'module_step', a, 0 if side == 'stator' else 1, joint='A1', side=side)]
            entries = CT.intended(d, parts)
            self.assertEqual((entries[0]['zones'], entries[0]['allowance_mm3']), ([], 0.0))
            res, _ms = run(parts, entries=entries)
            self.assertTrue(res['rows'][0]['class'].startswith('CLASH'), res['rows'][0])
            self.assertAlmostEqual(res['rows'][0]['outside_zone_mm3'], 27.0 - CT.ALLOW_TOL_MM3, places=6)


class ReplaySide(unittest.TestCase):
    """Codex: the mapped stator was 18 mm clear, only the output shaft touched the link (24 mm3),
    yet replay credited 'A1.stator'."""

    def test_replay_credits_the_touching_side(self):
        stator = Solid.make_box(2, 2, 2).translate((-1, -1, -1))
        shaft = Solid.make_box(2, 3, 4).translate((19, -1.5, -2))
        link = Solid.make_box(2, 3, 4).translate((20, -1.5, -2))
        parts = [P.Part('A1 stator_screw', 'module_step', stator, 0, joint='A1', side='stator'),
                 P.Part('A1 output_shaft', 'module_step', shaft, 1, joint='A1', side='rotor'),
                 P.Part('link_A23', 'link', link, 2, a='A2')]
        res, _ms = run(parts)
        self.assertEqual(B.proxy_parts('A1.stator', parts), ['A1 stator_screw'])
        self.assertEqual(B.proxy_parts('A1.rotorface', parts), ['A1 output_shaft'])
        out = B.replay(res, [['A1.stator', 'link_A23.plate']], parts)
        self.assertEqual(out[0]['solids'], 'no overlap on the solids')
        out = B.replay(res, [['A1.rotorface', 'link_A23.plate']], parts)
        self.assertIn('A1 output_shaft x link_A23', out[0]['solids'])


class YamGenV3Witness(unittest.TestCase):
    """Codex EXO-661: gen-v3 YAM at (0, 5, 5, -70, 0, 0) deg, link_A12 x end_A6 3,424.94 mm3 and
    link_A12 x link_A56 454.51 mm3 (independent FK on the STEP). The builder replays it from
    solids/witness_poses.json; posed here by pinocchio on the exported URDF."""

    def test_witness_pose(self):
        d = D.load(T.fixture_path('gen-v3_yam.plan.json'))
        parts, _m, _s, inv = B.build_parts(d)
        device, ms, pkg, _robot = T.device(d, parts, inv)
        ref, _src = D.reference_pose_deg(d)
        w = [x for x in B.witness_poses(d, ref) if 'witness_poses.json' in x['source']]
        self.assertEqual(len(w), 1)
        q = w[0]['pose_deg']
        self.assertEqual([q[lab] for lab in device.labels], [0, 5, 5, -70, 0, 0])
        res = CL.run(parts, ms, device.placements(q), CT.by_pair(pkg['contacts']), CL.Zones(B.X.body_frames(d)))
        got = dict((frozenset((r['a'], r['b'])), r) for r in res['rows'])
        a = got[frozenset(('link_A12', 'end_A6'))]
        b = got[frozenset(('link_A12', 'link_A56'))]
        self.assertAlmostEqual(a['volume_mm3'], 3424.94, delta=2.0)
        self.assertAlmostEqual(b['volume_mm3'], 454.51, delta=1.0)
        self.assertTrue(a['class'].startswith('CLASH') and b['class'].startswith('CLASH'))
        gate = [x for x in B.witness_poses(d, ref) if 'planner_range_gate' in x['source']]
        self.assertGreater(len(gate), 0)


if __name__ == '__main__':
    unittest.main()
