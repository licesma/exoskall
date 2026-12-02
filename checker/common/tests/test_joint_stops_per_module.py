"""Each module's own joint stop (EXO-736): the owner removed the 330 deg cap and the module is an
output of the generator, so a module record may carry its stator stop block (`joint_stop`,
tools/plan_dump.py carry_stops). checker.common reads it (module.module_joint_stop), draws it
(model) and measures the travel against it in closed form (stops); a module without it has the
documented 15 deg block; a record that is no block is named (validate.plan_problems) and holds
nothing (NOT_SOLID)."""
import math
import unittest

from checker.common import model as M
from checker.common import module as MOD
from checker.common import stops
from checker.common.collision import Prim
from checker.common.testing import (arm_of, judged_against, stored_arm, stored_dump,
                                    urdf_with_limits)
from checker.common.transforms import xf
from checker.common.validate import MODULE

MID = 168.00225               # the stator block's measured centre (exo-joint.md, EXO-208)


def carrier(d, i):
    """The record on module i's rotor in a gen-v2 dump: planned link i, else the end link."""
    links = [L for L in d['links'] if L['status'] == 'planned']
    return links[i] if i < len(links) else d['end_link']


def joint_stop(arc, r_out=27.0, r_in=21.05, z=(-4.0, -0.4), shape='plain', centre=MID):
    """A module's joint_stop record as the planner's plan_data states it."""
    return {'centre_deg': centre, 'arc_deg': arc, 'lo_deg': centre - arc / 2.0,
            'hi_deg': centre + arc / 2.0, 'r_in': r_in, 'r_out': r_out, 'z': list(z),
            'shape': shape, 'frame': 'module (stator side), at q = 0'}


def documented_records(d):
    """Every module without its own joint_stop given the documented block as a record: once one
    module carries a record, all must (EXO-845 W2)."""
    for m in d['modules']:
        if m.get('joint_stop') is None:
            m['joint_stop'] = joint_stop(15.0)
    return d


def set_stops(d, i, a, b, sign, lower, **js):
    """Module i's own joint stop of arc a deg and its carrier's link stop of arc b deg, the link
    block placed so the lower contact is `lower` (closed form: c = m - s (lower - (a + b) / 2)).
    The travel is then 360 - a - b. The other modules carry the documented block as records."""
    d['modules'][i]['joint_stop'] = joint_stop(a, **js)
    documented_records(d)
    sb = carrier(d, i)['stop_block']
    sb['half_deg'] = b / 2.0
    sb['centre_deg'] = (MID - sign * (lower - (a + b) / 2.0)) % 360.0
    return d


def row_of(d, i, key, urdf_path=None):
    arm = arm_of(d, key, urdf_path=urdf_path)
    return arm, arm.stops()[i]


class OldDumps(unittest.TestCase):

    def test_a_dump_without_the_fields_has_the_documented_block(self):
        for key, gen in (('yam', 'gen-v0'), ('franka_panda', 'gen-v2')):
            arm = stored_arm(key, gen)
            for row in arm.stops():
                self.assertEqual(row['joint_stop_source'], MOD.DOCUMENTED)
                self.assertIs(row['joint_stop'], MOD.DOC_JOINT_STOP_BLOCK)
                self.assertIsNone(row['joint_stop_problem'])
            js = MOD.DOC_JOINT_STOP_BLOCK
            self.assertEqual((js['arc_deg'], js['centre_deg'], js['r_in'], js['r_out'], js['z']),
                             (15.0, MID, 21.05, 27.0, [-4.0, -0.4]))
            self.assertEqual(arm.plan_problems(), [])

    def test_the_documented_record_written_out_is_the_same_block(self):
        d = stored_dump('franka_panda', 'gen-v2')
        base = arm_of(stored_dump('franka_panda', 'gen-v2'), 'franka_panda')
        for m in d['modules']:
            m['joint_stop'] = joint_stop(15.0)
        arm = arm_of(d, 'franka_panda')
        for r0, r1 in zip(base.stops(), arm.stops()):
            self.assertEqual(r1['joint_stop_source'], MOD.MODULE_RECORD)
            self.assertEqual(r0['travel_state'], r1['travel_state'])
            for a, b in zip(r0['contacts_deg'], r1['contacts_deg']):
                self.assertAlmostEqual(a, b, places=9)
        self.assertEqual(arm.plan_problems(), [])


class AnyArc(unittest.TestCase):
    """The travel in closed form from the two blocks, whatever their arcs."""

    def test_a_332_deg_joint_with_equal_blocks(self):
        d = stored_dump('franka_panda', 'gen-v2')
        _arm, r0 = row_of(stored_dump('franka_panda', 'gen-v2'), 0, 'franka_panda')
        lo, hi = r0['urdf_lower_deg'], r0['urdf_upper_deg']
        self.assertAlmostEqual(hi - lo, 332.006, places=3)
        a = (360.0 - (hi - lo)) / 2.0                             # 13.997 deg each
        arm, row = row_of(set_stops(d, 0, a, a, r0['sign'], lo), 0, 'franka_panda')
        self.assertEqual(row['travel_state'], stops.HELD)
        self.assertAlmostEqual(row['held_travel_deg'][0], lo, places=9)
        self.assertAlmostEqual(row['held_travel_deg'][1], hi, places=9)
        self.assertAlmostEqual(row['joint_stop']['arc_deg'], a, places=12)
        self.assertEqual(arm.plan_problems(), [])
        # read as the documented 15 deg block, the same link block stops the joint early
        d['modules'][0]['joint_stop'] = joint_stop(15.0)
        _arm, old = row_of(d, 0, 'franka_panda')
        early = (15.0 - a) / 2.0
        self.assertAlmostEqual(old['held_travel_deg'][0], lo + early, places=9)
        self.assertAlmostEqual(old['held_travel_deg'][1], hi - early, places=9)

    def test_a_350_deg_joint_with_equal_blocks(self):
        base = stored_arm('yam', 'gen-v2')
        path = urdf_with_limits({'joint1': (-math.radians(175.0), math.radians(175.0))},
                                base.urdf_path)
        sign = base.stops()[0]['sign']
        d = judged_against(set_stops(stored_dump('yam', 'gen-v2'), 0, 5.0, 5.0, sign, -175.0),
                           path)
        arm, row = row_of(d, 0, 'yam', urdf_path=path)
        self.assertEqual(row['travel_state'], stops.HELD)
        self.assertAlmostEqual(row['held_travel_deg'][0], -175.0, places=9)
        self.assertAlmostEqual(row['held_travel_deg'][1], 175.0, places=9)
        self.assertEqual(arm.plan_problems(), [])

    def test_a_180_deg_joint_with_two_90_deg_blocks(self):
        d = stored_dump('yam', 'gen-v2')
        _arm, r0 = row_of(stored_dump('yam', 'gen-v2'), 4, 'yam')
        arm, row = row_of(set_stops(d, 4, 90.0, 90.0, r0['sign'], -90.0), 4, 'yam')
        self.assertEqual(row['travel_state'], stops.HELD)
        self.assertAlmostEqual(row['held_travel_deg'][0], -90.0, places=9)
        self.assertAlmostEqual(row['held_travel_deg'][1], 90.0, places=9)
        self.assertTrue(r0['urdf_lower_deg'] <= -90.0 and 90.0 <= r0['urdf_upper_deg'])
        part = arm.model.module_parts(4, ('joint_stop',))[0]
        self.assertEqual(len(part.prims), 9)                     # 90 deg in 10 deg pieces

    def test_a_5_deg_block_is_measured_as_drawn(self):
        # no floor is encoded: a 5 deg stator block and the link block that fills the rest
        d = stored_dump('franka_panda', 'gen-v2')
        _arm, r0 = row_of(stored_dump('franka_panda', 'gen-v2'), 1, 'franka_panda')
        lo, hi = r0['urdf_lower_deg'], r0['urdf_upper_deg']
        arm, row = row_of(set_stops(d, 1, 5.0, 360.0 - (hi - lo) - 5.0, r0['sign'], lo), 1,
                          'franka_panda')
        self.assertEqual(row['travel_state'], stops.HELD)
        self.assertAlmostEqual(row['held_travel_deg'][0], lo, places=9)
        self.assertAlmostEqual(row['held_travel_deg'][1], hi, places=9)
        self.assertEqual(arm.plan_problems(), [])
        part = arm.model.module_parts(1, ('joint_stop',))[0]
        self.assertEqual(len(part.prims), 1)

    def test_blocks_filling_the_circle_jam(self):
        d = stored_dump('franka_panda', 'gen-v2')
        _arm, r0 = row_of(stored_dump('franka_panda', 'gen-v2'), 0, 'franka_panda')
        _arm, row = row_of(set_stops(d, 0, 200.0, 170.0, r0['sign'], 0.0), 0, 'franka_panda')
        self.assertEqual(row['travel_state'], stops.BLOCKED)


class Supports(unittest.TestCase):
    """EXO-965: the buttress and pad ear records, read and checked (common.module
    .support_sector, support_covers; common.stops.pad_ear) on a real generator v5 plan."""

    def test_the_records_draw_and_cover(self):
        arm = stored_arm('kuka_iiwa14', 'gen-v5')
        self.assertEqual(arm.plan_problems(), [])
        bt = arm.model.joint_stops[0]['buttress']
        js = arm.model.joint_stops[0]
        self.assertEqual((bt['r_in'], bt['r_out'], bt['z']), (27.0, 38.0, [-15.0, -4.0]))
        self.assertAlmostEqual(bt['centre_deg'], js['centre_deg'], places=9)
        ear, bad = stops.pad_ear(arm.dump['links'][0])
        self.assertIsNone(bad)
        self.assertEqual((ear['r_in'], ear['r_out'], ear['z']), (26.0, 38.0, [0.0, 8.0]))
        for rec, why in (({'r_in': 27.0, 'r_out': 38.0, 'arc_deg': 0.0, 'z': [-1, 0]}, 'arc'),
                         ({'r_in': 27.0, 'r_out': 20.0, 'arc_deg': 5.0, 'z': [-1, 0]}, 'radial'),
                         ({'r_in': 27.0, 'r_out': 38.0, 'arc_deg': 5.0, 'z': [0, -1]}, 'axial'),
                         ({'r_in': 'x', 'r_out': 38.0, 'arc_deg': 5.0, 'z': [0, 1]}, 'finite'),
                         ('a buttress', 'record')):
            self.assertIn(why, MOD.support_sector(rec, 0.0)[1])
        sec = MOD.support_sector({'r_in': 27.0, 'r_out': 38.0, 'arc_deg': 10.0,
                                  'z': [-15.0, -4.0]}, 100.0)[0]
        self.assertIsNone(MOD.support_covers(sec, 5.0, 38.0, 27.0))
        self.assertIn('narrower', MOD.support_covers(sec, 6.0, 38.0, 27.0))
        self.assertIn('carried only to', MOD.support_covers(sec, 5.0, 39.0, 27.0))
        self.assertIn('off its part', MOD.support_covers(dict(sec, r_in=28.0), 5.0, 38.0, 27.0))

    def test_a_support_under_no_overhang_is_named(self):
        d = stored_dump('kuka_iiwa14', 'gen-v5')
        d['modules'][0]['joint_stop'].update(r_out=27.0, lane_r_out=27.0)
        what = [p.what for p in arm_of(d).plan_problems()]
        self.assertTrue(any('carries no overhang' in w for w in what), what)


class StrongStop(unittest.TestCase):
    """A stop grown to r 33 (the stator's block a lug out of the shell), drawn as a plain sector
    (a `strong` shape's tapered flanks are refused: AllOrNone), its overhang carried by a
    buttress down the stator wall and its link block's by a pad ear (EXO-965, generator v5's
    lanes)."""

    def strong(self, supported=True):
        d = stored_dump('franka_panda', 'gen-v2')
        _arm, r0 = row_of(stored_dump('franka_panda', 'gen-v2'), 1, 'franka_panda')
        lo, hi = r0['urdf_lower_deg'], r0['urdf_upper_deg']
        a = (360.0 - (hi - lo)) / 2.0
        set_stops(d, 1, a, a, r0['sign'], lo, r_out=33.0, shape='plain')
        carrier(d, 1)['stop_block'].update(r_out=33.0, shape='plain')
        if supported:
            d['modules'][1]['joint_stop'].update(
                lane_r_out=33.0, buttress={'r_in': 27.0, 'r_out': 33.0, 'arc_deg': a,
                                           'z': [-10.0, -4.0]})
            carrier(d, 1)['stop_block']['pad_ear'] = {'r_in': 26.0, 'r_out': 33.0,
                                                      'arc_deg': a, 'z': [0.0, 8.0]}
        return d, lo, hi

    def test_a_lug_carried_by_nothing_is_no_stop(self):
        # EXO-965: the overhang past the stator's r 27 and the pad's r 26 carried by nothing
        d, _lo, _hi = self.strong(supported=False)
        arm, row = row_of(d, 1, 'franka_panda')
        self.assertEqual(row['travel_state'], stops.NOT_SOLID)
        self.assertIn('no pad ear', row['stop_problem'])
        what = [p.what for p in arm.plan_problems()]
        self.assertTrue(any('no buttress' in w for w in what), what)
        self.assertTrue(any('no pad ear' in w for w in what), what)

    def test_engaged_and_held(self):
        d, lo, hi = self.strong()
        arm, row = row_of(d, 1, 'franka_panda')
        self.assertEqual(row['travel_state'], stops.HELD)
        self.assertAlmostEqual(row['engagement_mm']['radial'], 33.0 - 21.05, places=9)
        self.assertTrue(row['attached'])
        self.assertAlmostEqual(row['held_travel_deg'][0], lo, places=9)
        self.assertAlmostEqual(row['held_travel_deg'][1], hi, places=9)
        self.assertEqual(row['joint_stop']['shape'], 'plain')
        self.assertEqual(arm.plan_problems(), [])

    def test_the_lug_is_a_solid_of_the_model(self):
        d, _lo, _hi = self.strong()
        for strong, expect in ((True, True), (False, False)):
            arm = arm_of(d if strong else stored_dump('franka_panda', 'gen-v2'), 'franka_panda')
            m = arm.model
            F = m.frames[1]
            a = math.radians(MID)
            probe = Prim('cyl', (0.5, -2.5, -1.5), F[0],
                         xf(F, (30.0 * math.cos(a), 30.0 * math.sin(a), 0.0)), erode=False)
            Ts = m.body_T([0.0] * m.n)
            hit = M.envelope_parts(m, probe, Ts[1], Ts)
            self.assertEqual(any(p.role == 'joint_stop' and p.joint == 1 for p in hit), expect)
        part = arm_of(d, 'franka_panda').model.module_parts(1, ('joint_stop',))[0]
        reach = max(math.hypot(x, y) for p in part.prims for x, y in p.dims[0])
        self.assertAlmostEqual(reach, 33.0, places=9)

    def test_stator_volume_counts_the_lug(self):
        d, _lo, _hi = self.strong()
        js = arm_of(d, 'franka_panda').model.joint_stops[1]
        self.assertGreater(MOD.stator_cm3(js), MOD.STATOR_CM3)
        self.assertEqual(MOD.stator_cm3(MOD.DOC_JOINT_STOP_BLOCK), MOD.STATOR_CM3)


class Malformed(unittest.TestCase):
    """A plan cannot declare one block and draw another: every record is checked against sane
    bounds and against itself, and anything malformed is named."""

    def judged(self, js, i=2):
        d = stored_dump('franka_panda', 'gen-v2')
        d['modules'][i]['joint_stop'] = js
        for k, m in enumerate(d['modules']):
            if k != i:
                m['joint_stop'] = joint_stop(15.0)
        arm = arm_of(d, 'franka_panda')
        probs = [p for p in arm.plan_problems() if p.record == MODULE and p.field == 'joint_stop']
        return arm, arm.stops()[i], probs

    def test_a_block_declared_wider_than_it_is_drawn(self):
        js = joint_stop(20.0)
        js['arc_deg'] = 30.0                                     # declared 30, drawn 20
        arm, row, probs = self.judged(js)
        self.assertEqual(len(probs), 1)
        self.assertIn('two blocks', probs[0].what)
        self.assertEqual(probs[0].where, 'module 3 (A3) joint_stop')
        self.assertEqual(row['travel_state'], stops.NOT_SOLID)
        self.assertIn('joint stop of module A3', row['stop_problem'])
        self.assertIsNone(row['held_travel_deg'])
        drawn = arm.model.joint_stops[2]                        # the widest reading is drawn
        self.assertAlmostEqual(drawn['lo_deg'], MID - 15.0, places=9)
        self.assertAlmostEqual(drawn['hi_deg'], MID + 15.0, places=9)

    def test_sane_bounds(self):
        cases = {
            'floats': dict(joint_stop(15.0), z=[-2.0, -0.4]),
            'sinks into the stator': dict(joint_stop(15.0), z=[-9.0, -5.0]),
            'inside the rotor top': joint_stop(15.0, r_in=15.0),
            'off the stator': joint_stop(15.0, r_in=27.5, r_out=33.0),
            'a ring': joint_stop(360.0),
            'nothing': joint_stop(0.0),
            'inside out': joint_stop(15.0, r_in=26.0, r_out=22.0),
            'strings': dict(joint_stop(15.0), r_out='NaN'),
            'no extent': {'r_in': 21.05, 'r_out': 27.0, 'z': [-4.0, -0.4]},
            'not a record': 15.0,
            'flat': dict(joint_stop(15.0), z=[-4.0, -4.0]),
        }
        for what, js in sorted(cases.items()):
            _arm, row, probs = self.judged(js)
            self.assertEqual(len(probs), 1, what)
            self.assertEqual(row['travel_state'], stops.NOT_SOLID, what)

    def test_one_description_is_enough(self):
        for keep in (('lo_deg', 'hi_deg'), ('centre_deg', 'arc_deg')):
            js = dict((k, v) for k, v in joint_stop(15.0).items()
                      if k not in ('lo_deg', 'hi_deg', 'centre_deg', 'arc_deg') or k in keep)
            _arm, row, probs = self.judged(js)
            self.assertEqual(probs, [], keep)
            self.assertEqual(row['travel_state'], stops.HELD, keep)

    def test_never_raises_and_a_free_joint_stays_free(self):
        d = stored_dump('franka_panda', 'gen-v2')
        d['links'][2]['stop_block'] = None                       # no link block on A3
        documented_records(d)
        d['modules'][2]['joint_stop'] = {'centre_deg': 'x'}
        arm = arm_of(d, 'franka_panda')
        self.assertEqual(arm.stops()[2]['travel_state'], stops.FREE)
        self.assertEqual(len([p for p in arm.plan_problems() if p.field == 'joint_stop']), 1)
        self.assertEqual(arm.model.module_parts(2, ('joint_stop',)), [])

    def test_a_chord_root_link_block(self):
        # the planner moves a narrow link block's root out (r 20.63 at 5 deg): measured as drawn
        d = stored_dump('franka_panda', 'gen-v2')
        carrier(d, 0)['stop_block']['r_in'] = 20.633
        _arm, row = row_of(d, 0, 'franka_panda')
        self.assertEqual(row['travel_state'], stops.HELD)
        self.assertAlmostEqual(row['engagement_mm']['radial'], 26.0 - 21.05, places=9)


class OnStatorMaterial(unittest.TestCase):
    """EXO-880 (Codex EXO-877 item 3): a joint stop stands on the stator's material, the top
    face's ring outside the bearing seat (module.DOC_SEAT_R, r 21.05); one wholly inside the seat
    floats over the bearing and holds nothing."""

    def judged(self, **js):
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop'].update(js)
        arm = arm_of(d, 'kuka_iiwa14')
        probs = [p for p in arm.plan_problems() if p.record == MODULE and p.field == 'joint_stop']
        return arm.stops()[1], probs

    def test_codex_block_in_the_bearing_seat(self):
        # Codex's edit (st_stops.py): A2's joint stop at r 19.5 to 21.04, its link stop at r 20
        # to 21.04: they engage 1.04 mm, and all five rules passed
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop'].update(r_in=19.5, r_out=21.04)
        d['links'][1]['stop_block'].update(r_in=20.0, r_out=21.04)
        arm = arm_of(d, 'kuka_iiwa14')
        row = arm.stops()[1]
        self.assertAlmostEqual(row['engagement_mm']['radial'], 1.04, places=9)
        self.assertEqual(row['travel_state'], stops.NOT_SOLID)
        self.assertIn('stands off the stator', row['stop_problem'])
        self.assertIsNone(row['held_travel_deg'])
        probs = [p for p in arm.plan_problems() if p.field == 'joint_stop']
        self.assertEqual(len(probs), 1)
        self.assertIn('outside the bearing seat', probs[0].what)

    def test_the_foot_on_the_ring(self):
        self.assertEqual(MOD.DOC_SEAT_R, 21.05)
        for (r_in, r_out), ok in (((19.5, 21.05), False),       # in the seat: no foot
                                  ((19.5, 21.1), False),        # 0.05 mm of ring: 0.27 mm2
                                  ((19.5, 21.5), True),         # 0.45 mm of ring: 2.5 mm2
                                  ((19.5, 23.0), True),         # straddles the seat edge
                                  ((21.05, 27.0), True)):       # as planned
            row, probs = self.judged(r_in=r_in, r_out=r_out, arc_deg=15.0,
                                     lo_deg=MID - 7.5, hi_deg=MID + 7.5, centre_deg=MID)
            self.assertEqual(probs == [], ok, (r_in, r_out, probs))
            self.assertEqual(row['travel_state'] == stops.NOT_SOLID, not ok, (r_in, r_out))


class TurnRound(unittest.TestCase):
    """EXO-880 (Codex EXO-877 item 6): a joint stop's angles are compared modulo a turn: its
    centre written a whole turn round is the same block (it failed rules 1 to 3)."""

    def test_centre_a_turn_round(self):
        base = arm_of(stored_dump('kuka_iiwa14', 'round-4'), 'kuka_iiwa14').stops()[1]
        for turns in (-1, 1, 2):
            d = stored_dump('kuka_iiwa14', 'round-4')
            d['modules'][1]['joint_stop']['centre_deg'] += 360.0 * turns
            arm = arm_of(d, 'kuka_iiwa14')
            self.assertEqual(arm.plan_problems(), [], turns)
            row = arm.stops()[1]
            self.assertEqual(row['travel_state'], stops.HELD, turns)
            self.assertEqual(row['held_travel_deg'], base['held_travel_deg'], turns)
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop']['centre_deg'] += 180.0          # half a turn: two blocks
        probs = [p for p in arm_of(d, 'kuka_iiwa14').plan_problems() if p.field == 'joint_stop']
        self.assertIn('two blocks', probs[0].what)


class AllOrNone(unittest.TestCase):
    """EXO-845 (W2, W3, I): the records read as a whole and every number of a record checked."""

    def test_one_record_missing_among_records(self):
        # make_missing_record_dump.py: A1's stator block 3 deg (travel -171 to 171 against the
        # URDF's -170 to 170, FAILED); its record deleted, A1 read as the documented 15 deg
        # block, -165 to 165, and the arm REPRODUCED
        d = stored_dump('kuka_iiwa14', 'round-4')
        js = d['modules'][0]['joint_stop']
        js.update(arc_deg=3.0, lo_deg=js['centre_deg'] - 1.5, hi_deg=js['centre_deg'] + 1.5)
        self.assertEqual(arm_of(d, 'kuka_iiwa14').stops()[0]['travel_state'], stops.HELD)
        del d['modules'][0]['joint_stop']
        arm = arm_of(d, 'kuka_iiwa14')
        row = arm.stops()[0]
        self.assertEqual(row['travel_state'], stops.NOT_SOLID)
        self.assertIn('no joint_stop record while 6 other modules', row['stop_problem'])
        self.assertIsNone(arm.model.joint_stops[0])
        probs = [p for p in arm.plan_problems() if p.field == 'joint_stop']
        self.assertEqual([p.where for p in probs], ['module 1 (A1) joint_stop'])
        for m in d['modules']:                       # no record anywhere: the documented block
            m.pop('joint_stop', None)
        self.assertEqual(arm_of(d, 'kuka_iiwa14').stops()[0]['joint_stop_source'],
                         MOD.DOCUMENTED)

    def test_every_angular_number_agrees(self):
        # W3 (probe partial_disagreement): no centre_deg, arc_deg 60 beside lo and hi 15 apart
        for drop, field, value in (('centre_deg', 'arc_deg', 60.0),
                                   ('arc_deg', 'centre_deg', MID + 20.0)):
            d = stored_dump('kuka_iiwa14', 'round-4')
            js = d['modules'][0]['joint_stop']
            js.pop(drop)
            js[field] = value
            arm = arm_of(d, 'kuka_iiwa14')
            probs = [p.what for p in arm.plan_problems() if p.field == 'joint_stop']
            self.assertEqual(len(probs), 1, drop)
            self.assertIn('two blocks', probs[0])
            self.assertEqual(arm.stops()[0]['travel_state'], stops.NOT_SOLID)

    def test_a_shape_the_dump_does_not_draw_is_refused(self):
        # EXO-845 I: a strong stop's tapered flanks were drawn as plain sectors
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop']['shape'] = 'strong'
        arm = arm_of(d, 'kuka_iiwa14')
        self.assertIn("shape 'strong'", arm.stops()[1]['stop_problem'])
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['links'][1]['stop_block']['shape'] = 'strong'
        row = arm_of(d, 'kuka_iiwa14').stops()[1]
        self.assertEqual(row['travel_state'], stops.NOT_SOLID)
        self.assertIn("shape 'strong'", row['stop_problem'])


class AttachedByAFace(unittest.TestCase):
    """EXO-845 (EXO-893 S05): a link stop is attached by a shared face, not by being flush."""

    def test_flush_under_the_pad_but_beside_it_is_detached(self):
        d = stored_dump('kuka_iiwa14', 'round-4')
        pad_r = d['links'][0]['pad']['r']
        sb = d['links'][0]['stop_block']
        sb.update(r_in=pad_r + 1.0, r_out=pad_r + 4.0)   # z -3.6..0
        row = arm_of(d, 'kuka_iiwa14').stops()[0]       # its overhang carried by nothing
        self.assertEqual(row['travel_state'], stops.NOT_SOLID)
        sb['pad_ear'] = {'r_in': pad_r, 'r_out': pad_r + 4.0, 'arc_deg': 2.0 * sb['half_deg'],
                         'z': [0.0, 8.0]}               # an ear over it (EXO-965): the ear
        row = arm_of(d, 'kuka_iiwa14').stops()[0]       # adds to a root, never replaces it
        self.assertLessEqual(row['attachment_mm']['gap'], 0.0)        # flush: z ranges meet
        self.assertEqual(row['attachment_mm']['contact_mm2'], 0.0)    # no face shared
        self.assertEqual(row['travel_state'], stops.DETACHED)


class RoundFour(unittest.TestCase):
    """A real round 4 plan (fixtures/dumps_round4: iiwa 14 by the planner at 1da0e77 through
    tools/plan_dump.py carry_stops): blocks of 15 and 60 deg, equal on each joint."""

    def test_each_module_measured_against_its_own_block(self):
        arm = arm_of(stored_dump('kuka_iiwa14', 'round-4'), 'kuka_iiwa14')
        self.assertTrue(arm.urdf_verified)
        self.assertEqual(arm.plan_problems(), [])
        arcs = []
        for m, row in zip(arm.dump['modules'], arm.stops()):
            self.assertEqual(row['joint_stop_source'], MOD.MODULE_RECORD)
            self.assertEqual(row['travel_state'], stops.HELD)
            a = row['joint_stop']['arc_deg']
            b = 2.0 * float(row['stop_block']['half_deg'])
            dn, up = row['held_travel_deg']
            self.assertAlmostEqual(up - dn, 360.0 - a - b, places=9)      # closed form
            self.assertTrue(row['urdf_lower_deg'] - 1e-6 <= dn and
                            up <= row['urdf_upper_deg'] + 1e-6, row['module'])
            self.assertTrue(row['planner_window_matches'], row['module'])
            arcs.append(round(a, 6))
        self.assertEqual(sorted(set(arcs)), [15.0, 60.0])

    def test_read_as_the_documented_block_it_passes_its_limits(self):
        # what a reader of the fixed 15 deg block (scorer-3) sees: A2, A4, A6 travel 285 deg
        # against 240, past both limits by 22.5 deg, and the planner's windows disagree
        d = stored_dump('kuka_iiwa14', 'round-4')
        for m in d['modules']:
            del m['joint_stop']
        rows = arm_of(d, 'kuka_iiwa14').stops()
        for i in (1, 3, 5):
            dn, up = rows[i]['held_travel_deg']
            self.assertAlmostEqual(up - dn, 285.0, places=6)
            self.assertFalse(rows[i]['planner_window_matches'])


if __name__ == '__main__':
    unittest.main()
