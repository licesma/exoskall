"""One connected body, measured after the cuts; arcs from all three points (EXO-653 fix 5).

Codex EXO-645 (rule 1) passed a plate cut away entirely, a ribbon 1,000 mm off and a stop
500 mm off, failed a 35.5 mm straight split into 100 records, hid a 90 deg corner behind a
zero-length straight and passed an arc whose end left its plane (a 17 deg entry kink). Codex
EXO-648 (rule 2) passed an end mount 12 mm above its pad and a mount with no material. Scripts:
fixtures/audit_scripts/codex_exo645_rule1/, codex_exo648_rule2/.
"""
import os
import unittest

from checker.common import material as MT
from checker.common.ribbon import arc_defects, path_turns_deg, ribbon_core
from checker.common.testing import arm_of, load_fixture, patched_dump, stored_dump
from checker.common.transforms import add, cross, dot, mul, sub, unit

OVERLAP_MM = 0.5             # rule 1's CONNECT_OVERLAP_MM (each rule passes its own)
SQUARE = [[-1, -1], [1, -1], [1, 1], [-1, 1]]
RULE1 = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'rule1_builds')


def body(dump, k=None, end=False):
    """The BodyReport of link k (or the end link) of a dump."""
    arm = arm_of(dump)
    rec = dump['end_link'] if end else dump['links'][k]
    return MT.one_connected_body(arm.model, rec, OVERLAP_MM)


class StoredPlansAreOneBody(unittest.TestCase):

    def test_every_yam_link_and_end_link(self):
        for gen in ('gen-v0', 'gen-v2'):
            d = stored_dump('yam', gen)
            for k in range(len(d['links'])):
                r = body(d, k)
                self.assertTrue(r.one_body, (gen, k, r))
                self.assertEqual(r.missing, [])
                self.assertLessEqual({'link_stop', 'pad', 'plate', 'top'}, set(r.pieces))
        r = body(stored_dump('yam', 'gen-v2'), end=True)
        self.assertTrue(r.one_body, r)
        self.assertEqual(sorted(r.pieces), ['link_stop', 'mount', 'pad', 'top'])


class AfterTheCuts(unittest.TestCase):

    def test_plate_cut_away_entirely_is_missing(self):
        d = stored_dump('yam')
        p = d['links'][1]['plate']
        p['outline_xy'] = SQUARE
        p['outline'] = [dict(type='line', p0=a, p1=b) for a, b in zip(SQUARE, SQUARE[1:] + SQUARE[:1])]
        r = body(d, 1)
        self.assertFalse(r.one_body)
        self.assertEqual(r.missing, ['plate'])

    def test_ribbon_1000_mm_off_is_a_second_body(self):
        d = stored_dump('yam')
        for point in ('p0', 'p1'):
            d['links'][0]['centre_line'][0][point][2] += 1000
        r = body(d, 0)
        self.assertFalse(r.one_body)
        self.assertIn(['ribbon'], r.components)

    def test_stop_500_mm_off_is_a_second_body(self):
        d = stored_dump('yam')
        d['links'][2]['stop_block']['z'] = [500, 505]
        r = body(d, 2)
        self.assertFalse(r.one_body)
        self.assertIn(['link_stop'], r.components)


class Segmentation(unittest.TestCase):

    def split(self, n):
        d = stored_dump('yam')
        line = d['links'][4]['centre_line'][0]

        def at(f):
            return [a + f * (b - a) for a, b in zip(line['p0'], line['p1'])]
        d['links'][4]['centre_line'] = [dict(line, p0=at(i / float(n)), p1=at((i + 1) / float(n)))
                                        for i in range(n)]
        return d

    def test_a_straight_split_into_100_records_is_still_one_body(self):
        r = body(self.split(100), 4)
        self.assertTrue(r.one_body, r)

    def test_the_core_does_not_depend_on_the_split(self):
        def extent(d):
            boxes = [b for b in ribbon_core(d['links'][4], OVERLAP_MM / 2.0) if b is not None]
            t = unit(sub(d['links'][4]['centre_line'][-1]['p1'],
                         d['links'][4]['centre_line'][0]['p0']))
            ends = [dot(add(c, mul(tuple(R[i][0] for i in range(3)), s * h[0])), t)
                    for c, R, h in boxes for s in (-1, 1)]
            return min(ends), max(ends), boxes[0][2][1:]
        a, b = extent(stored_dump('yam')), extent(self.split(100))
        for x, y in zip(a[:2], b[:2]):
            self.assertAlmostEqual(x, y, places=9)
        self.assertEqual(a[2], b[2])


class EndMount(unittest.TestCase):

    def mount(self, **change):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount'].update(change)
        return body(d, end=True)

    def test_mount_off_its_pad_is_a_second_body(self):
        for z in ([-30, -20], [20, 30]):                 # below the pad; 12 mm above it
            r = self.mount(z=z)
            self.assertFalse(r.one_body, z)
            self.assertIn(['mount'], r.components)

    def test_mount_over_the_bore_only_touches_nothing(self):
        r = self.mount(outline_xy=SQUARE, pieces_xy=[SQUARE])
        self.assertFalse(r.one_body)

    def test_mount_without_material_is_missing(self):
        r = self.mount(pieces_xy=[[]])
        self.assertEqual(r.missing, ['mount'])
        self.assertFalse(r.one_body)

    def test_a_wider_mount_still_stands_on_its_pad(self):
        d = stored_dump('yam', 'gen-v2')
        m = d['end_link']['mount']
        m['outline_xy'] = [[1.05 * x, 1.05 * y] for x, y in m['outline_xy']]
        m['pieces_xy'] = [[[1.05 * x, 1.05 * y] for x, y in pc] for pc in m['pieces_xy']]
        self.assertTrue(body(d, end=True).one_body)


def square_at(r, deg, side, split=False):
    """A square mount of this side centred r mm out at deg (the end link's own frame), whole or
    split in two rectangles: (outline_xy, pieces_xy)."""
    import math
    cx, cy = r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))
    h = side / 2.0

    def rect(lo, hi):
        return [[cx + lo, cy - h], [cx + hi, cy - h], [cx + hi, cy + h], [cx + lo, cy + h]]
    return rect(-h, h), ([rect(-h, 0.0), rect(0.0, h)] if split else [rect(-h, h)])


class OneRoleAndInterfaces(unittest.TestCase):
    """EXO-845 (EXO-893 A04, A05): pieces of one role join only where they touch, and a stop
    block is an interface its link must carry."""

    def test_two_pieces_of_one_role_apart_are_two_bodies(self):
        # A04: a second mount piece 40 mm off the pad, at the mount's height: its own body
        d = stored_dump('yam', 'gen-v2')
        m = d['end_link']['mount']
        far = [[60.0, -2.0], [64.0, -2.0], [64.0, 2.0], [60.0, 2.0]]
        m['pieces_xy'] = m['pieces_xy'] + [far]
        r = body(d, end=True)
        self.assertFalse(r.one_body)
        self.assertEqual(len(r.components), 2)

    def test_the_stop_block_is_a_required_interface(self):
        # A05: a link with a stop block must carry its material
        d = stored_dump('yam')
        self.assertIn('link_stop', MT.required_interfaces(d['links'][0]))
        d['links'][0]['stop_block'] = None
        self.assertNotIn('link_stop', MT.required_interfaces(d['links'][0]))


class FacesAfterTheHoles(unittest.TestCase):
    """EXO-880 (Codex EXO-877 item 9, mat_body.py on gen-v2 YAM's end mount): the face a mount
    shares with its pad is measured after the pad's screw holes, and one face split across
    proxy pieces is one face (the 1 mm2 join near its threshold misjudged mounts 1.2 to 1.9
    mm across)."""

    def mount(self, *square):
        d = stored_dump('yam', 'gen-v2')
        outline, pieces = square_at(*square)
        d['end_link']['mount'].update(outline_xy=outline, pieces_xy=pieces)
        return body(d, end=True)

    def test_a_mount_over_an_empty_counterbore_stands_on_nothing(self):
        # 1.9 mm square at the rotor screw r 11, 0 deg: inside its r 3.1 counterbore (OpenCascade
        # built two solids); the pad's proxy face counted 3.61 mm2
        self.assertFalse(self.mount(11.0, 0.0, 1.9).one_body)
        self.assertTrue(self.mount(11.0, 45.0, 1.9).one_body)       # between two screws
        self.assertEqual(MT.pad_holes(([], 0.0, 8.0), ([], 8.0, 20.0))[0], (11.0, 0.0, 3.1))
        self.assertEqual(MT.pad_holes(([], 0.0, 8.0), ([], -3.6, 0.0))[1][2], 1.6)

    def test_one_face_split_across_pieces_is_one_face(self):
        # 1.2 mm square (1.44 mm2) at r 18: across the pad's proxy seam at 0 deg, and split in
        # two rectangles at 7.5 deg; each piece pair shares 0.72 mm2 (both built one solid)
        for square in ((18.0, 0.0, 1.2), (18.0, 7.5, 1.2), (18.0, 7.5, 1.2, True)):
            self.assertTrue(self.mount(*square).one_body, square)
        self.assertFalse(self.mount(18.0, 7.5, 0.9, True).one_body)   # 0.81 mm2 in all


class Arcs(unittest.TestCase):

    def test_stored_arcs_agree_with_themselves(self):
        for L in stored_dump('yam')['links']:
            for sg in L['centre_line']:
                if sg['type'] == 'arc':
                    dd = arc_defects(sg)
                    self.assertLess(max(dd['end_off_mm'], dd['centre_off_mm'],
                                        dd['radius_off_mm']), 1e-6)

    def test_arc_end_out_of_its_plane_is_measured(self):
        d = stored_dump('yam')                           # EXO-645, rule1_review_probes.py
        incoming, arc, outgoing = d['links'][3]['centre_line']
        new_end = [59.49731739853682, 11.054132530802264, 204.50075723081406]
        delta = [b - a for a, b in zip(arc['p1'], new_end)]
        arc['p1'] = new_end
        for key in ('p0', 'p1'):
            outgoing[key] = [a + b for a, b in zip(outgoing[key], delta)]
        dd = arc_defects(arc)
        self.assertGreater(dd['end_off_mm'], 1.0)
        self.assertGreater(dd['centre_off_mm'], 1.0)
        normal = unit(cross(sub(arc['pm'], arc['p0']), sub(arc['p1'], arc['p0'])))
        t_in = unit(sub(incoming['p1'], incoming['p0']))
        self.assertGreater(abs(dot(t_in, normal)), 0.29)  # the 17 deg kink the builder makes

    def test_degenerate_arc_is_named_not_raised(self):
        d = stored_dump('yam')
        arc = d['links'][3]['centre_line'][1]
        arc['pm'] = arc['p0']
        self.assertEqual(arc_defects(arc), {'degenerate': True})

    def test_a_zero_length_straight_does_not_hide_a_corner(self):
        d = patched_dump(load_fixture(RULE1, 'fable_B4.patch.json'))
        before = max(t for _k, t in path_turns_deg(d['links'][3]))
        segments = d['links'][3]['centre_line']
        segments.insert(1, dict(segments[0], p0=segments[0]['p1']))
        after = max(t for _k, t in path_turns_deg(d['links'][3]))
        self.assertGreater(before, 45.0)
        self.assertAlmostEqual(after, before, places=9)


if __name__ == '__main__':
    unittest.main()
