"""The end link from synthetic dumps, judged by point membership against analytic geometry:
the flange pattern, dowel pin, index notch, the mount's handedness, the per-part pad interval,
the tool box, and which body the end link rides (EXO-713 item 7)."""
import math
import os
import tempfile
import unittest

import numpy as np

import probe as T
from exosolid import check as CK, parts as P, pose as K

# a module frame turned 30 deg about z and moved, so a mirror or a swapped axis shows
C30, S30 = math.cos(math.radians(30.0)), math.sin(math.radians(30.0))
RA = [[C30, -S30, 0.0], [S30, C30, 0.0], [0.0, 0.0, 1.0]]
TA = [10.0, -5.0, 3.0]
FA = (RA, TA)


def d_of(E):
    return {'module': T.MODULE, 'planner': {'tag': 'gen-v3'},
            'modules': [{'label': 'A1', 'joint': 'j1', 'R': T.I3, 't': [0.0, 0.0, 0.0]},
                        {'label': 'A2', 'joint': 'j2', 'R': RA, 't': TA}]}


class FlangePattern(unittest.TestCase):
    """ISO 9409-1-50-4-M6: four M6 insert bores on a 50 mm circle at 45 + 90 k + 30 deg, a
    dowel bore at 30 deg, an index notch at 33 deg."""

    @classmethod
    def setUpClass(cls):
        rp, phi = 25.0, 30.0
        cls.holes = [{'x': rp * math.cos(math.radians(phi + 45 + 90 * k)), 'y': rp * math.sin(math.radians(phi + 45 + 90 * k)),
                      'r': 4.05} for k in range(4)]
        cls.pin = {'x': rp * math.cos(math.radians(phi)), 'y': rp * math.sin(math.radians(phi)), 'r': 3.0}
        cls.E = T.end_link(R=RA, t=TA, holes=cls.holes, pin=cls.pin, index={'angle_deg': 33.0})
        cls.p = P.build_end_link(d_of(cls.E), cls.E)

    def test_one_valid_solid(self):
        v = CK.validity(self.p.shape)
        self.assertTrue(v['valid'] and v['solids'] == 1 and v['closed'])

    def test_holes_and_pin_by_points(self):
        for h in self.holes + [self.pin]:
            for z in (9.0, 14.0, 19.5):
                self.assertFalse(T.inside(self.p.shape, T.local(FA, [h['x'], h['y'], z])), (h, z))
            # the wall just outside the bore is material
            u = np.array([h['x'], h['y']]) / math.hypot(h['x'], h['y'])
            q = np.array([h['x'], h['y']]) + u * (h['r'] + 0.3)
            self.assertTrue(T.inside(self.p.shape, T.local(FA, [q[0], q[1], 14.0])))

    def test_builder_measure_finds_the_pattern(self):
        m = CK.end_link_measures(d_of(self.E), self.p, self.E)
        self.assertEqual(m['flange_holes']['missing'], 0)
        self.assertEqual(m['flange_holes']['found'], 4)
        self.assertAlmostEqual(m['flange_holes']['pcd_measured_mm'], 50.0, places=6)
        self.assertEqual(m['pin']['missing'], 0)
        self.assertEqual(m['rotor_holes']['missing'], 0)
        self.assertAlmostEqual(m['mount_face_z_mm'], 20.0, places=6)

    def test_index_notch_on_its_side(self):
        r = 34.0
        a = math.radians(33.0)
        notch = [(r - 0.5) * math.cos(a), (r - 0.5) * math.sin(a), 4.0]
        other = [-(r - 0.5) * math.cos(a), -(r - 0.5) * math.sin(a), 4.0]
        self.assertFalse(T.inside(self.p.shape, T.local(FA, notch)))
        self.assertTrue(T.inside(self.p.shape, T.local(FA, other)))


class MountHandedness(unittest.TestCase):
    """An L-shaped mount block on the +y side only: a mirror (y negated) puts it on -y."""

    def test_block_on_plus_y(self):
        L_shape = [(-20.0, 5.0), (20.0, 5.0), (20.0, 15.0), (-5.0, 15.0), (-5.0, 30.0), (-20.0, 30.0)]
        E = T.end_link(R=RA, t=TA, outline=L_shape)
        p = P.build_end_link(d_of(E), E)
        self.assertTrue(T.inside(p.shape, T.local(FA, [-12.0, 25.0, 15.0])))
        self.assertFalse(T.inside(p.shape, T.local(FA, [-12.0, -25.0, 15.0])))
        self.assertFalse(T.inside(p.shape, T.local(FA, [12.0, 25.0, 15.0])))     # the L's notch


class ThinEndPad(unittest.TestCase):
    """Codex finding 6: a 6 mm end pad under an 8 mm module pad. The pad is the end link's own
    interval (z 0 .. 6); a channel of the mount at +x stays open at local (20, 0, 7)."""

    def test_channel_open_above_a_thin_pad(self):
        ring = []
        for k in range(0, 361, 5):
            a = math.radians(k)
            ring.append((34.0 * math.cos(a), 34.0 * math.sin(a)))
        # a C-shaped block: the ring minus a 10 mm wide channel along +x
        outline = [(34.0 * math.cos(math.radians(a)), 34.0 * math.sin(math.radians(a))) for a in range(15, 346, 5)]
        outline += [(12.0, -5.0), (12.0, 5.0)]
        E = T.end_link(R=RA, t=TA, pad_z=(0.0, 6.0), mount_z=(6.0, 20.0), outline=outline)
        p = P.build_end_link(d_of(E), E)
        self.assertFalse(T.inside(p.shape, T.local(FA, [20.0, 0.0, 7.0])))
        self.assertTrue(T.inside(p.shape, T.local(FA, [20.0, 0.0, 5.0])))       # the pad below it
        self.assertTrue(T.inside(p.shape, T.local(FA, [20.0, 12.0, 7.0])))      # the block beside it


class ToolBox(unittest.TestCase):
    """The gen-v3 tool stand-in: its eight corners (given in frame A) are the built box's."""

    def test_corners(self):
        sx, sy, sz = (-30.0, 30.0), (-40.0, 40.0), (27.7, 127.7)
        corners = [[x, y, z] for x in sx for y in sy for z in sz]
        E = T.end_link(R=RA, t=TA, tool={'corners': corners, 'why': 'test'})
        t = P.build_tool(d_of(E), E)
        got = sorted([round(v.X, 6), round(v.Y, 6), round(v.Z, 6)] for v in t.shape.vertices())
        want = sorted([round(c, 6) for c in T.local(FA, q)] for q in corners)
        self.assertEqual(len(got), 8)
        for g, w in zip(got, want):
            self.assertLess(max(abs(a - b) for a, b in zip(g, w)), 1e-6, (g, w))
        self.assertAlmostEqual(t.shape.volume, 60 * 80 * 100, places=3)


class EndLinkBody(unittest.TestCase):
    """The end link rides module A2's ROTOR: turning joint 2 turns it about joint 2's axis."""

    def test_rides_the_rotor(self):
        with tempfile.TemporaryDirectory() as tmp:
            E = T.end_link(R=T.I3, t=[200.0, 0.0, 0.0])
            d = T.two_module_dump(tmp, end=E)
            d['_path'] = os.path.join(tmp, 'd.json')
            with open(d['_path'], 'w') as fh:
                fh.write('{}')
            p = P.build_end_link(d, E)
            device = T.device(d, [p], [{'part': p.name, 'kind': 'end_link', 'state': 'BUILT'}])[0]
            self.assertEqual(p.body, 2)
            q = {'A1': 0.0, 'A2': 90.0}
            M = device.motions(q)
            pt = [200.0 + 30.0, 0.0, 14.0]            # on the end link at q = 0
            self.assertTrue(T.inside(p.shape, pt))
            got = K.se3(M[p.body]).act(np.asarray(pt, float))
            want = [200.0, 30.0, 14.0]                # turned +90 deg about z through (200, 0)
            self.assertLess(max(abs(a - b) for a, b in zip(got, want)), 1e-9)


if __name__ == '__main__':
    unittest.main()
