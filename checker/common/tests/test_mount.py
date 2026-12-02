"""checker.common.mount and checker.common.fasteners (EXO-965): the end link's mount read once
for every rule, on real generator v5 plans (fixtures/dumps_gen_v5)."""
import math
import unittest

import shapely

from checker.common import fasteners, mount
from checker.common.boundary import mount_outline_deviation_mm
from checker.common.testing import arm_of, scalloped, stored_dump


class Kinds(unittest.TestCase):

    def test_the_three_kinds_and_older_blocks(self):
        for key, kind in (('ur5e', mount.KIND_BORE), ('kinova_gen3', mount.KIND_CHANNELS),
                          ('so101', mount.KIND_CUP)):
            self.assertEqual(mount.kind(stored_dump(key, 'gen-v5')['end_link']['mount']), kind)
        self.assertEqual(mount.kind(stored_dump('yam', 'gen-v2')['end_link']['mount']),
                         mount.KIND_BLOCK)

    def test_a_bore_is_one_solid_with_a_hole(self):
        mo = stored_dump('ur5e', 'gen-v5')['end_link']['mount']
        body = mount.solid(mo)
        self.assertEqual((body.geom_type, len(body.interiors)), ('Polygon', 1))
        reach, _ring = mount.hole_at(body, 0.0, 0.0)
        self.assertAlmostEqual(reach, 15.75, places=6)
        self.assertLess(mount_outline_deviation_mm(mo), 0.05)       # outer and inner loops
        mo['bore'] = None                                           # the hole undeclared
        self.assertGreater(mount_outline_deviation_mm(mo), 10.0)

    def test_the_reach_round_a_point(self):
        mo = stored_dump('so101', 'gen-v5')['end_link']['mount']
        self.assertAlmostEqual(mount.reach_mm(mount.solid(mo), 0.0, 0.0),
                               26.0 * math.cos(math.radians(2.5)), places=6)
        self.assertEqual(mount.reach_mm(mount.solid(mo), 100.0, 0.0), 0.0)

    def test_a_register_boss_proud_of_the_face(self):
        mo = stored_dump('unitree_z1', 'gen-v5')['end_link']['mount']
        boss = mount.register_boss(mo, 16.0)
        self.assertEqual((boss.shape, boss.d, boss.z0, boss.z1), ('round', 56.0, 16.0, 23.0))
        hexa = dict(mo['register'], shape='hex')
        self.assertAlmostEqual(mount.register_boss(dict(mo, register=hexa), 16.0).r_out,
                               28.0 / math.cos(math.radians(30.0)), places=9)
        so = stored_dump('so101', 'gen-v5')['end_link']['mount']   # the face's own top
        self.assertIsNone(mount.register_boss(so, 76.2))

    def test_a_boss_cut_back_round_the_holes(self):
        # EXO-983: generator v5 (c179ffa) cuts Z1's 56 mm boss r 4.1 round its eight M3 bores
        from shapely.geometry import Point
        d = scalloped(stored_dump('unitree_z1', 'gen-v5'))
        mo = d['end_link']['mount']
        boss = mount.register_boss(mo, 16.0)
        self.assertEqual((len(boss.cuts), mount.cut_problems(boss, mount.face_holes(mo))),
                         (8, []))
        shape = mount.boss_shape(boss)
        for x, y, r in boss.cuts:                  # nothing of the boss left within a cut-out
            inner = r * math.cos(math.pi / mount.CUT_SIDES)       # (its inscribed polygon)
            self.assertLess(shape.intersection(Point(x, y).buffer(inner * 0.999)).area, 1e-9)
        self.assertGreater(shape.area, 0.9 * math.pi * 28.0 ** 2 - 8 * math.pi * 4.1 ** 2)
        left, widest = mount.rim_left(boss)
        self.assertAlmostEqual(widest, 14.7, delta=0.1)           # 2 x 7.36 deg each
        self.assertAlmostEqual(left, 1.0 - 8 * widest / 360.0, places=3)
        # an arc across the rim walk's start (angle 0) is one arc
        mo['register']['scallops'] = [{'x': 28.0, 'y': 0.0, 'r': 3.0}]
        self.assertAlmostEqual(mount.rim_left(mount.register_boss(mo, 16.0))[1],
                               2.0 * math.degrees(math.acos(1.0 - 9.0 / (2.0 * 28.0 ** 2))),
                               delta=0.1)
        # what a cut-out record may not do: be unreadable, cut nothing, cut round no hole
        mo['register']['scallops'] = [{'x': 'a', 'y': 0.0, 'r': 1.0},
                                      {'x': 90.0, 'y': 0.0, 'r': 3.0},
                                      {'x': 0.0, 'y': 0.0, 'r': 3.0}]
        boss = mount.register_boss(mo, 16.0)
        got = mount.cut_problems(boss, mount.face_holes(mo))
        self.assertEqual(len(boss.cuts), 2)
        self.assertEqual([('not finite' in g, 'cuts nothing' in g, 'round no hole' in g)
                          for g in got], [(True, False, False), (False, True, False),
                                          (False, False, True)])

    def test_the_model_draws_the_cut_boss(self):
        from shapely.geometry import Polygon
        d = scalloped(stored_dump('unitree_z1', 'gen-v5'))
        m = arm_of(d, 'unitree_z1').model
        part = [p for p in m.parts if p.name.endswith('.boss')][0]
        boss = mount.register_boss(d['end_link']['mount'], 16.0)
        drawn = shapely.union_all([Polygon(p.dims[0]) for p in part.prims])
        self.assertLess(drawn.symmetric_difference(mount.boss_shape(boss)).area, 1e-6)
        self.assertTrue(part.register and len(part.prims) > 1)

    def test_a_hexagon_turned_any_way(self):
        from shapely.geometry import Polygon
        R = 35.54 / 2.0 / math.cos(math.radians(30.0))
        hexagon = Polygon([(R * math.cos(math.radians(17.0 + 60.0 * k)),
                            R * math.sin(math.radians(17.0 + 60.0 * k))) for k in range(6)])
        self.assertLess(mount.hex_deviation_mm(hexagon.exterior, 0.0, 0.0, 35.54), 0.05)
        disc = Polygon([(26.0 * math.cos(math.radians(a)), 26.0 * math.sin(math.radians(a)))
                        for a in range(0, 360, 5)])
        self.assertGreater(mount.hex_deviation_mm(disc.exterior, 0.0, 0.0, 35.54), 5.0)


class Cup(unittest.TestCase):

    def test_the_cup_record_agrees_with_what_is_drawn(self):
        for key in ('so101', 'vx300s'):
            E = stored_dump(key, 'gen-v5')['end_link']
            cp, problems = mount.cup(E)
            self.assertEqual(problems + mount.cup_problems(E, cp), [], key)
            self.assertTrue(all(mount.pocket_clears(cp, x, y) for x, y in mount.rotor_heads()))
        E = stored_dump('vx300s', 'gen-v5')['end_link']
        sb = E['mount']['second_body']
        sb['R'] = 30.0
        sb['dowel']['x'] = 40.0
        sb['assembly'] = []
        cp, _p = mount.cup(E)
        problems = mount.cup_problems(E, cp)
        for words in ('its R 30', 'the dowel at', 'no assembly stages'):
            self.assertTrue(any(words in p for p in problems), (words, problems))

    def test_the_screws_reach(self):
        d = stored_dump('vx300s', 'gen-v5')
        E = d['end_link']
        rows = mount.screw_reach(E, mount.cup(E)[0])
        self.assertEqual([round(r['engage_mm'], 6) for r in rows], [4.0] * 4)
        self.assertFalse(any(r['bottoms'] for r in rows))
        E = stored_dump('so101', 'gen-v5')['end_link']
        rows = mount.screw_reach(E, mount.cup(E)[0])
        self.assertAlmostEqual(rows[0]['engage_mm'], -34.2, places=6)
        self.assertGreater(mount.cup_seat_mm2(arm_of(d).model, d['end_link']), 100.0)


class Fasteners(unittest.TestCase):

    def test_the_insert_table_and_nut_heights(self):
        self.assertEqual(fasteners.insert_of('M3'), fasteners.Insert(4.0, 5.7, 1.6))
        self.assertIsNone(fasteners.insert_of('M8'))
        self.assertEqual(fasteners.thread_of_bore(8.1), 'M6')
        self.assertEqual(fasteners.thread_of_bore(3.3), 'M2')
        self.assertIsNone(fasteners.thread_of_bore(7.0))
        self.assertEqual(fasteners.NUT_HEIGHT_MM['M3'], 2.4)


if __name__ == '__main__':
    unittest.main()
