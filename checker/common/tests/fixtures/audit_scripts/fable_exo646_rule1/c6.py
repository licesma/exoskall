import sys; sys.path.insert(0, "/tmp/exo646/scratch")
from h import *

print('--- micro-polyline corner: 200 straights of 0.001 mm, each turning 0.45 deg')
d = fixture('fable_B4.patch.json'); L = link(d, 'link_45'); cl = L['centre_line']
a, b = cl[0], cl[1]
ta = unit(sub(tuple(a['p1']), tuple(a['p0']))); tb = unit(sub(tuple(b['p1']), tuple(b['p0'])))
n = unit(tuple(a['n0']))
axis = unit(cross(ta, tb))
N = 200; step = math.radians(90.0 / N)
p = tuple(a['p1']); segs = []
for k in range(1, N):
    t = mv(rod(axis, step * k), ta)
    q = add(p, mul(t, 0.001))
    segs.append({'type': 'line', 'p0': list(p), 'p1': list(q), 'n0': list(n), 'n1': list(n)})
    p = q
off = sub(p, tuple(a['p1']))
b['p0'] = list(p); b['p1'] = list(add(tuple(b['p1']), off))
cl[1:1] = segs
r = both('B4 corner as %d straights of 1 micron (0.45 deg each)' % len(segs), d)

print('--- links swapped')
d = stored_dump('yam'); d['links'][1], d['links'][3] = d['links'][3], d['links'][1]
show('link records 1 and 3 swapped in the list (same plan)', d)
d = stored_dump('yam'); A, B = link(d, 'link_23'), link(d, 'link_45')
A['name'], B['name'] = B['name'], A['name']; A['a'], B['a'] = B['a'], A['a']; A['b'], B['b'] = B['b'], A['b']
show('names and labels of link_23 and link_45 swapped', d)
d = stored_dump('yam'); A, B = link(d, 'link_23'), link(d, 'link_45'); A['frame_a'], B['frame_a'] = B['frame_a'], A['frame_a']
show('frame_a of link_23 and link_45 swapped', d)
d = stored_dump('yam'); A, B = link(d, 'link_23'), link(d, 'link_45'); A['plate'], B['plate'] = B['plate'], A['plate']
show('plates of link_23 and link_45 swapped', d)
d = stored_dump('yam'); A, B = link(d, 'link_23'), link(d, 'link_34'); A['centre_line'], B['centre_line'] = B['centre_line'], A['centre_line']
show('centre lines of link_23 and link_34 swapped', d)
d = stored_dump('yam'); A, B = link(d, 'link_23'), link(d, 'link_34')
for k in ('frame_a', 'plate', 'centre_line', 'pad', 'stop_block', 'section'):
    A[k], B[k] = B[k], A[k]
show('all geometry of link_23 and link_34 swapped (labels stay)', d)
d = stored_dump('yam'); d['modules'][2], d['modules'][3] = d['modules'][3], d['modules'][2]
show('module records A3 and A4 swapped in the list', d)

print('--- duplicates and refusals')
d = stored_dump('yam'); d['links'].append(copy.deepcopy(link(d, 'link_34')))
show('link_34 duplicated (exact copy)', d)
d = stored_dump('yam'); g = copy.deepcopy(link(d, 'link_34')); g['status'] = 'refused'; g['reason'] = 'planted'; d['links'].append(g)
show('a refused twin of link_34 beside the planned one', d)
d = stored_dump('yam'); d['links'].append({'name': 'link_34', 'a': 'A3', 'b': 'A4', 'status': 'refused', 'reason': 'no route'})
show('a bare refused record link_34 beside the planned one', d)
d = stored_dump('yam'); link(d, 'link_45')['status'] = 'refused'; d['links'] = [L for L in d['links'] if L['name'] != 'link_23']
r = show('link_45 refused, link_23 absent', d)
d = stored_dump('yam'); link(d, 'link_45')['status'] = 'skipped'
show('link_45 status "skipped"', d)
d = stored_dump('yam'); link(d, 'link_45')['status'] = 'Planned'
show('link_45 status "Planned" (capital)', d)
