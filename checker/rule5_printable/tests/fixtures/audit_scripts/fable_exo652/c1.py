import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
from checker.common.transforms import add, mul, sub, col, mtv
# C1: a web of 2.9 mm on ONE face only: Panda gen-v0 link_45, whose ribbon stands on the plate's free face
# 3.000002 mm from the opening. Move the whole centre line 0.1 mm toward the opening (plate frame).
d = stored_dump('franka_panda')
arm = arm_of(copy.deepcopy(d), 'franka_panda')
res0 = check(arm)
part = [p for p in printed_parts(arm.model) if p.name == 'link_45'][0]
faces = part.plate.faces(arm.model, part.record, 0.05, 0.01)
free = [f for f in faces if f.name == 'free'][0]
print('opening quad', [tuple(round(v, 3) for v in q) for q in free.opening])
xs = [p[0] for s in free.ribbon for p in s]; ys = [p[1] for s in free.ribbon for p in s]
print('ribbon footprint bbox x %.4f..%.4f y %.4f..%.4f' % (min(xs), max(xs), min(ys), max(ys)), 'n', len(free.ribbon))
print('base web', res0.information['parts']['link_45']['web_mm'])
# direction from footprint to opening in plate frame
ox = [q[0] for q in free.opening]; oy = [q[1] for q in free.opening]
print('opening bbox x %.3f..%.3f y %.3f..%.3f' % (min(ox), max(ox), min(oy), max(oy)))
import json
json.dump({'fx': [min(xs), max(xs)], 'fy': [min(ys), max(ys)], 'ox': [min(ox), max(ox)], 'oy': [min(oy), max(oy)]}, open('/tmp/exo652/scratch/c1_geom.json', 'w'))
def shifted(delta_plate_xy):
    d2 = stored_dump('franka_panda')
    L = link(d2, 'link_45')
    R = part.plate.R
    v = add(mul(col(R, 0), delta_plate_xy[0]), mul(col(R, 1), delta_plate_xy[1]))
    for sg in L['centre_line']:
        for k in ('p0', 'pm', 'p1', 'c'):
            if k in sg:
                sg[k] = list(add(tuple(sg[k]), v))
    return d2
# which way is the opening from the footprint?
if min(ys) > max(oy): dirv = (0.0, -1.0)
elif max(ys) < min(oy): dirv = (0.0, 1.0)
elif min(xs) > max(ox): dirv = (-1.0, 0.0)
else: dirv = (1.0, 0.0)
print('dir', dirv)
for dist in (0.05, 0.1, 0.5):
    r = check(arm_of(shifted((dirv[0] * dist, dirv[1] * dist)), 'franka_panda'))
    print('shift %.2f:' % dist, r.verdict, codes(r, 'link_45'), r.information['parts']['link_45']['web_mm'])
    for x in r.reasons:
        if x.numbers.get('part') == 'link_45': print('    ', x.text)
