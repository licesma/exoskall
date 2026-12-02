import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
# C2: ring 1.9 mm on the end link (gen-v2's real fault). Base: stored gen-v2 YAM (FAIL, 1.900).
d = stored_dump('yam', 'gen-v2')
r = check(arm_of(d, 'yam')); print('base:', r.verdict, codes(r), r.numbers['ring_min_mm'].get('end_A6'))
# (a) delete the optional mount.outline_xy (schema needs only pieces_xy and z): the block's pieces still leave 1.9
d = stored_dump('yam', 'gen-v2'); del d['end_link']['mount']['outline_xy']
r = check(arm_of(d, 'yam')); print('a) no mount.outline_xy:', r.verdict, codes(r), r.numbers['ring_min_mm'].get('end_A6'))
print('   rings', [(x['screw'], x['face'], round(x['ring_mm'], 3), x['bound']) for x in r.information['parts']['end_A6']['rings']][:4])
# (b) outline_xy widened to 3.7 (ring 2.1) while pieces_xy, the solid, keeps 3.5 (1.9): the suite's own R5-25 fixture
def widen(v):
    for was, now in ((3.5, 3.7), (7.5, 7.3)):
        if abs(abs(v) - was) < 1e-6:
            return math.copysign(now, v)
    return v
d = stored_dump('yam', 'gen-v2'); mo = d['end_link']['mount']
mo['outline_xy'] = [[widen(x), widen(y)] for x, y in mo['outline_xy']]
r = check(arm_of(d, 'yam')); print('b) outline 3.7, pieces 3.5:', r.verdict, codes(r), r.numbers['ring_min_mm'].get('end_A6'), 'gaps', r.information['parts']['end_A6']['outline_gap_mm'])
# (c) the reverse: pieces widened (solid 3.7), outline keeps 3.5
d = stored_dump('yam', 'gen-v2'); mo = d['end_link']['mount']
mo['pieces_xy'] = [[[widen(x), widen(y)] for x, y in pc] for pc in mo['pieces_xy']]
r = check(arm_of(d, 'yam')); print('c) pieces 3.7, outline 3.5:', r.verdict, codes(r), r.numbers['ring_min_mm'].get('end_A6'))
# (d) slot narrowed in the pieces only to 1.7 from the hole centre (0.1 mm ring; inside the r 3.1 head volume)
def narrow(v):
    if abs(abs(v) - 3.5) < 1e-6: return math.copysign(1.7, v)
    return v
d = stored_dump('yam', 'gen-v2'); mo = d['end_link']['mount']
mo['outline_xy'] = [[widen(x), widen(y)] for x, y in mo['outline_xy']]
mo['pieces_xy'] = [[[narrow(x), narrow(y)] for x, y in pc] for pc in mo['pieces_xy']]
r = check(arm_of(d, 'yam')); print('d) outline 3.7, pieces 1.7:', r.verdict, codes(r), r.numbers['ring_min_mm'].get('end_A6'))
# (e) pieces slot 3.2 (0.1 mm outside the r 3.1 head): ring 1.6 by the solid
def narrow2(v):
    if abs(abs(v) - 3.5) < 1e-6: return math.copysign(3.2, v)
    return v
d = stored_dump('yam', 'gen-v2'); mo = d['end_link']['mount']
mo['outline_xy'] = [[widen(x), widen(y)] for x, y in mo['outline_xy']]
mo['pieces_xy'] = [[[narrow2(x), narrow2(y)] for x, y in pc] for pc in mo['pieces_xy']]
r = check(arm_of(d, 'yam')); print('e) outline 3.7, pieces 3.2:', r.verdict, codes(r), r.numbers['ring_min_mm'].get('end_A6'))
