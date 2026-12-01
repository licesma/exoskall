"""Replay the independent review against 369c29d. Standard library only.

From scratch: PYTHONDONTWRITEBYTECODE=1 python3 -B reproduce_rule5.py [export-directory]
The assertions describe what the reviewed commit returns. The report gives the corrections.
"""
import copy
import sys
from pathlib import Path

export = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / 'review-369c29d'
sys.path.insert(0, str(export.resolve()))

from checker.common.geometry2d import clip_halfplane, convex_pieces, poly_boundary_dist
from checker.common.ribbon import seg_tangent
from checker.common.testing import arm_of, load_fixture, patched_dump, stored_dump
from checker.common.transforms import add, col, cross, mul, sub, unit
from checker.rule5_printable import check
from checker.rule5_printable.tests.test_check import RULE_DIR, link, yam_v2_channelled


def observe(case, dump, verdict, count):
    result = check(arm_of(dump))
    print(case, result.verdict, result.codes, flush=True)
    assert (result.verdict, len(result.codes)) == (verdict, count)
    return result


def piper():
    return stored_dump('piper', 'gen-v0')


def shift_downstream(dump):
    plate = link(dump, 'link_34')['plate']
    delta = mul(col(plate['R'], 1), 5.9)

    def shift(record, key):
        record[key] = add(record[key], delta)

    for module in dump['modules'][3:]:
        shift(module, 't')
    shift(plate, 'origin')
    for part in dump['links'][3:]:
        shift(part['plate'], 'origin')
        shift(part['frame_a'], 't')
        for segment in part['centre_line']:
            for key in ('p0', 'p1', 'pm', 'c'):
                if key in segment:
                    shift(segment, key)


def coincident_pads(name):
    dump = piper()
    part = dump['links'][0]
    straight = part['centre_line'][0]
    direction = unit(sub(straight['p1'], straight['p0']))
    straight['p0'] = add(straight['p0'], mul(direction, 16))
    end = {k: copy.deepcopy(part[k]) for k in ('a', 'status', 'frame_a', 'pad', 'stop_block')}
    square = [[-5, -5], [5, -5], [5, 5], [-5, 5]]
    end.update(name=name, mount={'outline_xy': square, 'pieces_xy': [square], 'z': [8, 12]})
    dump['end_link'] = end
    return dump


def review():
    observe('PiPER control', piper(), 'pass', 0)

    dump = piper()
    shift_downstream(dump)
    result = observe('Perpendicular ribbon', dump, 'pass', 0)
    print(result.information['parts']['link_34']['web_mm'])

    dump = piper()
    plate = link(dump, 'link_23')['plate']
    plate['outline_xy'] = [v for v in plate['outline_xy'] if not (v[0] < -1 and v[1] < -1)]
    result = observe('Shortcut through an exact arc', dump, 'pass', 0)
    print(result.information['parts']['link_23']['outline_gap_mm'],
          poly_boundary_dist((-20.92526012, -20.92526012), plate['outline_xy']))

    dump = stored_dump('yam', 'gen-v0')
    observe('YAM control', dump, 'fail', 2)
    link(dump, 'link_12')['plate']['outline_xy'] = []
    observe('Plate with exact segments only', dump, 'pass', 0)

    dump = stored_dump('yam', 'gen-v2')
    observe('YAM end-link control', dump, 'fail', 1)
    del dump['end_link']['mount']['outline_xy']
    result = observe('End link with convex pieces only', dump, 'pass', 0)
    print(result.numbers['ring_min_mm']['end_A6'])

    dump = yam_v2_channelled([(12, 12, 2)], (12, 12, 1.5))
    mount = dump['end_link']['mount']
    mount['pieces_xy'] = convex_pieces([tuple(p) for p in mount['outline_xy']])
    result = observe('Coincident flange hole and dowel', dump, 'pass', 0)
    print([ring for ring in result.information['parts']['end_A6']['rings']
           if ring['face'] == 'mount face'])

    dump = piper()
    part = link(dump, 'link_34')
    del part['frame_a']
    observe('Placement by A3 label', dump, 'pass', 0)
    part['a'] = 'A1'
    observe('Placement by A1 label', dump, 'fail', 8)

    observe('Coincident pads with distinct names', coincident_pads('end'), 'fail', 8)
    observe('Coincident pads with duplicate names', coincident_pads('link_12'), 'pass', 0)

    dump = patched_dump(load_fixture(RULE_DIR, 'codex_buried_head_own_plate.patch.json'))
    plate = link(dump, 'link_23')['plate']
    plate['outline_xy'] = clip_halfplane(plate['outline_xy'], 0, -1, -271.23142221511555)
    observe('Head with radial air gap', dump, 'fail', 1)

    dump = piper()
    part = link(dump, 'link_23')
    straight = part['centre_line'][0]
    straight['n0'] = straight['n1'] = cross(seg_tangent(straight, 0), straight['n0'])
    part['section'].update(width=8, thickness=52)
    observe('Same rectangular section', dump, 'fail', 1)

    dump = piper()
    link(dump, 'link_34')['centre_line'][1]['r'] = 14
    observe('Same three-point CAD arc', dump, 'fail', 1)

    dump = piper()
    part = link(dump, 'link_34')
    part['frame_a']['t'][0] += 1
    part['section']['width'] = 0.2
    observe('Measurable fault on unplaced link', dump, 'not checked', 1)


if __name__ == '__main__':
    review()
