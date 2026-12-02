"""Which body each part rides, the stand-in module's shape, the assembly mark: judged on the
gen-v3 YAM fixture by the ROBOT's URDF chain (pinocchio on the robot's own file, independent of
the device URDF the builder exports) and by point membership (EXO-713 item 7, EXO-816)."""
import math
import unittest

import numpy as np

import probe as T
from exosolid import build as B, dump as D, geom as G, pose as K


class Fixture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = D.load(T.fixture_path('gen-v3_yam.plan.json'))
        cls.parts, _missing, _src, cls.inv = B.build_parts(cls.d)
        cls.by = dict((p.name, p) for p in cls.parts)
        cls.labels = [m['label'] for m in cls.d['modules']]
        cls.device = T.device(cls.d, cls.parts, cls.inv)[0]
        cls.robot = K.Chain(D.urdf_path(cls.d)[0])
        cls.names = dict((m['label'], m['joint']) for m in cls.d['modules'])

    def chain_motion(self, k, q):
        """The ROBOT URDF's motion of joint k's child link (1-based) at q {label: deg}: its joint
        frame at q after the inverse of its frame at 0 (pinocchio on the robot's file)."""
        n = self.names[self.labels[k - 1]]
        Pq = self.robot.placements(dict((self.names[lab], v) for lab, v in q.items()), [n])[n]
        P0 = self.robot.placements({}, [n])[n]
        M = K.se3(Pq) * K.se3(P0).inverse()
        return lambda p: M.act(np.asarray(p, float))


class Bodies(Fixture):
    def test_stand_in_sides(self):
        for k, lab in enumerate(self.labels):
            self.assertEqual(self.by['%s stator' % lab].body, k)
            self.assertEqual(self.by['%s joint stop' % lab].body, k)
            self.assertEqual(self.by['%s actuator' % lab].body, k)
            self.assertEqual(self.by['%s rotor face' % lab].body, k + 1)

    def test_rotor_face_turns_with_its_joint(self):
        """Joint A3 alone turned 40 deg: A3's rotor face moves as URDF link 3, its stator does not."""
        q = dict((lab, 0.0) for lab in self.labels)
        q['A3'] = 40.0
        M = self.device.motions(q)
        f3 = self.chain_motion(3, q)
        for nm, moves in (('A3 rotor face', True), ('A3 stator', False)):
            p = self.by[nm]
            c = p.shape.center()
            pt = [c.X + 13.0, c.Y + 7.0, c.Z]           # an off-axis point fixed to the body
            got = K.se3(M[p.body]).act(np.asarray(pt, float))
            want = f3(pt) if moves else np.array(pt)
            self.assertLess(np.abs(got - want).max(), 1e-6, nm)

    def test_heads_ride_their_carrier(self):
        """Rotor heads ride the link on that rotor; insert heads ride the link whose plate they
        hold (= module b's stator side), so turning joint b moves neither them nor that plate."""
        for p in self.parts:
            if p.kind == 'rotor_head':
                self.assertEqual(p.body, self.by[p.meta['carrier']].body, p.name)
            if p.kind == 'insert_head':
                L = self.by[p.meta['carrier']]
                self.assertEqual(p.body, L.body, p.name)
                self.assertEqual(p.body, self.by['%s stator' % p.meta['joint']].body, p.name)

    def test_end_link_on_the_last_rotor(self):
        E = self.by['end_A6']
        self.assertEqual(E.body, len(self.labels))
        tool = [p for p in self.parts if p.kind == 'tool_box'][0]
        self.assertEqual(tool.body, E.body)


class StandInShape(Fixture):
    def test_stator_is_the_dumps_cylinder(self):
        m = self.d['module']
        for k, lab in enumerate(self.labels):
            st = self.by['%s stator' % lab]
            z0, z1 = m['stator_z']
            self.assertAlmostEqual(st.shape.volume, math.pi * m['stator_r'] ** 2 * (z1 - z0), places=3)
            F = (self.d['modules'][k]['R'], self.d['modules'][k]['t'])
            zs = [G.world_to_frame(F, [v.X, v.Y, v.Z])[2] for v in st.shape.vertices()]
            self.assertAlmostEqual(min(zs), z0, places=6)
            self.assertAlmostEqual(max(zs), z1, places=6)


class AssemblyMark(Fixture):
    """The mark: a 0.6 x 0.4 groove from r 23.5 to 27.6 at 90 deg in module b's frame, on the
    plate's mating face (z = stator_z0)."""

    def test_mark_at_90_deg(self):
        under = self.d['module']['stator_z'][0]
        n_checked = 0
        for L in self.d['links']:
            if L['status'] != 'planned':
                continue
            p = self.by[L['name']]
            mb = D.module_by_label(self.d)[L['b']]
            F = (mb['R'], mb['t'])
            r = 25.5
            at = T.local(F, [0.0, r, under - 0.2])
            beside = T.local(F, [r * math.sin(math.radians(3.0)), r * math.cos(math.radians(3.0)), under - 0.2])
            opposite = T.local(F, [0.0, -r, under - 0.2])
            if not (T.inside(p.shape, beside) and T.inside(p.shape, opposite)):
                continue                       # this plate has no material there to show the mark
            self.assertFalse(T.inside(p.shape, at), L['name'])
            n_checked += 1
        self.assertGreater(n_checked, 0)


class Inventory(Fixture):
    def test_every_part_accounted(self):
        states = dict((r['part'], r['state']) for r in self.inv)
        for L in self.d['links']:
            self.assertEqual(states[L['name']], 'BUILT' if L['status'] == 'planned' else 'REFUSED_BY_PLANNER')
        self.assertEqual(states['end_A6'], 'BUILT')
        self.assertEqual(states['end_A6 tool box (reference)'], 'BUILT')


if __name__ == '__main__':
    unittest.main()
