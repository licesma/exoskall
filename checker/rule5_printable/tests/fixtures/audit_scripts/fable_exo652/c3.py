import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
from checker.common.transforms import mtv, sub
from checker.rule5_printable.outline import Outline, segment_middle
from checker.rule5_printable.screw_heads import rotor_screws
from checker.common.geometry2d import poly_area
# C3: the plate polygon chorded through the exact outline's own segment ends and middles: gap() reads 0.
d = stored_dump('yam')
arm = arm_of(copy.deepcopy(d), 'yam')
part = [p for p in printed_parts(arm.model) if p.name == 'link_12'][0]
P = link(d, 'link_12')['plate']
for sg in P['outline']:
    print(sg['type'], [round(v, 3) for v in sg['p0']], [round(v, 3) for v in sg['p1']], 'r', round(sg.get('r', 0), 3), 'c', [round(v, 3) for v in sg.get('c', [])])
pose = reference_pose(arm.model)
for name, c in rotor_screws(part):
    cw = xf(pose[part.body], c)   # world at reference pose (same body as plate)
    loc = mtv(part.plate.R, sub(c, part.plate.origin))
    print(name, 'in plate frame', [round(v, 3) for v in loc], 'inside outline', part.plate.outline.contains(loc[:2]), 'dist', round(part.plate.outline.distance(loc[:2]), 3))
coarse = []
for sg in P['outline']:
    coarse.append(list(sg['p0'])); coarse.append(list(segment_middle(sg)))
print('coarse polygon', len(coarse), 'area', round(abs(poly_area(coarse)), 1), 'full', round(abs(poly_area(P['outline_xy'])), 1))
print('gap of coarse', Outline(P['outline'], coarse).gap())
d2 = stored_dump('yam'); link(d2, 'link_12')['plate']['outline_xy'] = coarse
r0 = check(arm_of(stored_dump('yam'), 'yam')); r = check(arm_of(d2, 'yam'))
print('base', r0.verdict, [(x.numbers.get('part'), x.numbers.get('screw'), x.numbers.get('under')) for x in r0.reasons])
print('coarse', r.verdict, [(x.code, x.numbers.get('part'), x.numbers.get('screw'), x.numbers.get('under')) for x in r.reasons], r.information['parts']['link_12']['outline_gap_mm'])
print('web', r0.numbers['web_min_mm']['link_12'], r.numbers['web_min_mm']['link_12'])
