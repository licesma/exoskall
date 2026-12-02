"""Run python3 -B rule1_review_probes.py PATH_TO_EA240EE_EXPORT."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(sys.argv[1]).resolve()))
from checker.common.testing import arm_of, load_fixture, patched_dump, stored_dump
from checker.rule1_builds import check

def yam(version='gen-v0'):
    return stored_dump('yam', version)

def show(label, dump, expected, timeout=None):
    result = check(arm_of(dump, timeout_s=timeout))
    print(f'{label}: {result.verdict} {result.codes}; required {expected}')
    return result

square = [[-1, -1], [1, -1], [1, 1], [-1, 1]]

d = yam()
d['links'].append(dict(name='link_12', a='A1', b='A2', status='refused', reason='bad'))
show('refused record on complete chain', d, 'fail')

d = stored_dump('unitree_z1')
show('native evidence before deleting seed', d, 'fail')
del d['seed']
show('missing seed with explicit seed-crash record', d, 'fail')

d = yam()
d['arm'] = 'piper'
del d['urdf_sha256']
show('YAM plan judged against PiPER', d, 'fail')

d = yam()
d.update(status='partial', time_s=61, cpu_s=61)
s = d['solve']
s.update(combos_tried=1, per_combo_s=[61], per_combo_cpu_s=[61],
         budget_s=60, budget_clock='process CPU time', stopped_by_budget=True)
s['scores'] = s['scores'][:1]
assert s['taken']['k'] == 0
show('sole candidate returned after deadline', d, 'fail')
show('saved in-budget candidate, later process kill', yam('gen-v2'), 'pass', timeout=4050)

d = yam()
p = d['links'][1]['plate']
p['outline_xy'] = square
p['outline'] = [dict(type='line', p0=a, p1=b) for a, b in zip(square, square[1:] + square[:1])]
show('plate entirely inside actuator cut', d, 'fail')
parts = arm_of(d).model.link_parts[id(d['links'][1])]
print('plate primitives remaining:', sum(len(p.prims) for p in parts if p.role == 'plate'))

d = yam()
for point in ('p0', 'p1'):
    d['links'][0]['centre_line'][0][point][2] += 1000
show('detached ribbon', d, 'fail')
d = yam()
d['links'][2]['stop_block']['z'] = [500, 505]
show('detached printed stop', d, 'fail')

d = yam()
line = d['links'][4]['centre_line'][0]
def at(f):
    return [a + f * (b - a) for a, b in zip(line['p0'], line['p1'])]
d['links'][4]['centre_line'] = [
    dict(line, p0=at(i / 100), p1=at((i + 1) / 100)) for i in range(100)]
show('same straight split into 100', d, 'pass')

d = yam('gen-v2')
d['end_link']['mount']['z'] = [-30, -20]
show('end mount entirely below pad', d, 'fail')
d = yam('gen-v2')
d['end_link']['mount'].update(outline_xy=square, pieces_xy=[square])
show('end mount wholly over central bore', d, 'fail')
d = yam('gen-v2')
mount = d['end_link']['mount']
def enlarge(polygon):
    return [[1.05 * x, 1.05 * y] for x, y in polygon]
mount['outline_xy'] = enlarge(mount['outline_xy'])
mount['pieces_xy'] = [enlarge(p) for p in mount['pieces_xy']]
show('attached end mount with small overhang', d, 'pass')

rule_dir = Path(sys.argv[1]) / 'checker' / 'rule1_builds'
d = patched_dump(load_fixture(str(rule_dir), 'fable_B4.patch.json'))
segments = d['links'][3]['centre_line']
segments.insert(1, dict(segments[0], p0=segments[0]['p1']))
show('90-degree corner flanking a zero-length straight', d, 'fail')
d = yam()
arc = d['links'][3]['centre_line'][1]
arc['pm'] = arc['p1']
show('arc with two identical defining points', d, 'fail')
d = yam()
arc = d['links'][3]['centre_line'][1]
arc['pm'] = arc['p0']
try:
    show('degenerate arc with repeated start', d, 'fail')
except ValueError as exc:
    print('degenerate arc with repeated start:', type(exc).__name__, str(exc))

d = yam()
d['modules'][2]['label'] = d['modules'][1]['label']
show('unchanged solids sharing display label', d, 'pass')
d = yam()
F = d['links'][0]['frame_a']
F['R'] = [[2*x for x in row] for row in F['R']]
show('determinant-eight pad frame', d, 'fail')
d = yam()
d['module']['stator_r'] = 'NaN'
show('nonfinite module dimension', d, 'fail')

d = yam()
segments = d['links'][3]['centre_line']
incoming, arc, outgoing = segments
new_end = [59.49731739853682, 11.054132530802264, 204.50075723081406]
delta = [b - a for a, b in zip(arc['p1'], new_end)]
arc['p1'] = new_end
for key in ('p0', 'p1'):
    outgoing[key] = [a + b for a, b in zip(outgoing[key], delta)]
show('out-of-plane arc end', d, 'fail')
# Any tangent to the three-point arc lies in its plane; the incoming tangent misses
# that entire plane by this angle. The builder uses the three points.
import math
from checker.common.transforms import cross, dot, sub, unit
normal = unit(cross(sub(arc['pm'], arc['p0']), sub(arc['p1'], arc['p0'])))
incoming_tangent = unit(sub(incoming['p1'], incoming['p0']))
print('minimum entry kink, degrees:', math.degrees(math.asin(abs(dot(incoming_tangent, normal)))))
