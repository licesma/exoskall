import sys; sys.path.insert(0, "/tmp/exo646/scratch")
from h import *
from checker.common.ribbon import transported, seg_tangent

d = fixture('fable_B4.patch.json')
L = link(d, 'link_45')
for k, sg in enumerate(L['centre_line']):
    print(k, sg['type'], [round(v, 3) for v in sg['p0']], [round(v, 3) for v in sg['p1']], 'n0', [round(v, 3) for v in sg['n0']], 'n1', [round(v, 3) for v in sg['n1']])
print('transported', [[tuple(round(v, 3) for v in n) for n in pair] for pair in transported(L)])
show('fable_B4 as is', d)

# the same sharp corner with a zero-length straight between its two straights
d = fixture('fable_B4.patch.json'); L = link(d, 'link_45'); cl = L['centre_line']
corner = list(cl[0]['p1'])
tr = transported(L)
zero = {'type': 'line', 'p0': corner, 'p1': list(corner), 'n0': list(cl[0]['n1']), 'n1': list(cl[0]['n1'])}
cl.insert(1, zero)
print('transported with the zero-length straight', [[tuple(round(v, 3) for v in n) for n in pair] for pair in transported(L)])
both('B4 sharp corner + zero-length straight at the corner', d)

# original yam link_45: replace the arc by a zero-length line (so tangents jump) keeping the planner normals as transported gives
d = stored_dump('yam'); L = link(d, 'link_45'); cl = L['centre_line']
print('orig link_45', [(sg['type'], [round(v, 2) for v in sg['p0']], [round(v, 2) for v in sg['p1']], [round(v, 3) for v in sg['n0']], [round(v, 3) for v in sg['n1']]) for sg in cl])
