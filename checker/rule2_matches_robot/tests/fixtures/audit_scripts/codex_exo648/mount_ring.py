from checker.common.geometry2d import point_in_poly
from checker.rule2_matches_robot.tests.test_gripper_mount import drilled_panda,checked
d=drilled_panda()
m=d['end_link']['mount']
def rect(x0,y0,x1,y1): return [[x0,y0],[x1,y0],[x1,y1],[x0,y1]]
# A single annular plate with an 8mm square central pass-through.
m.pop('outline_xy')
m['pieces_xy']=[rect(-32,-32,32,-4),rect(-32,4,32,32),rect(-32,-4,-4,4),rect(4,-4,32,4)]
r=checked(d); print(r.verdict,r.codes,r.numbers['dowel_pin_off_mm'],r.numbers['flange_hole_worst_off_mm'])
print([any(point_in_poly((h['x'],h['y']),pc) for pc in m['pieces_xy']) for h in m['holes']+[m['pin']]])
