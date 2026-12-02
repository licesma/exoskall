"""EXO-636 scratch: every MUST FIX reproduction of Codex EXO-645 and Fable EXO-646/675/676."""
import sys, copy, math
sys.path.insert(0, '/Users/esteban/repos/exo')
from checker.common.testing import arm_of, load_fixture, patched_dump, stored_dump
from checker.common.transforms import add, cross, dot, mul, mv, rod, sub, unit
from checker.rule1_builds import check
R1 = '/Users/esteban/repos/exo/checker/rule1_builds'
def show(label, d, want, **kw):
    try:
        r = check(arm_of(d, **kw))
        print('%-48s %-11s want %-5s %s' % (label, r.verdict, want, [(x.code, x.text[:110]) for x in r.reasons][:3]))
    except Exception as e:
        import traceback; traceback.print_exc(); print(label, 'RAISED', e)
sq = [[-1, -1], [1, -1], [1, 1], [-1, 1]]
link = lambda d, n: [L for L in d['links'] if L['name'] == n][0]
d = stored_dump('yam'); p = d['links'][1]['plate']; p['outline_xy'] = sq
p['outline'] = [dict(type='line', p0=a, p1=b) for a, b in zip(sq, sq[1:] + sq[:1])]
show('C1a plate cut away', d, 'fail')
d = stored_dump('yam')
for k in ('p0', 'p1'): d['links'][0]['centre_line'][0][k][2] += 1000
show('C1b ribbon 1000 mm off', d, 'fail')
d = stored_dump('yam')
for sg in link(d, 'link_12')['centre_line']: sg['p0'][0] += 500.0; sg['p1'][0] += 500.0
show('F1 ribbon touching nothing', d, 'fail')
d = stored_dump('yam'); d['links'][2]['stop_block']['z'] = [500, 505]
show('C1c stop 500 mm off', d, 'fail')
d = stored_dump('yam'); link(d, 'link_34')['stop_block']['z'] = [-3.6, -1.0]
show('F5a stop detached', d, 'fail')
d = stored_dump('yam'); line = d['links'][4]['centre_line'][0]
at = lambda f: [a + f * (b - a) for a, b in zip(line['p0'], line['p1'])]
d['links'][4]['centre_line'] = [dict(line, p0=at(i / 100.), p1=at((i + 1) / 100.)) for i in range(100)]
show('C2 straight split in 100', d, 'pass')
d = stored_dump('yam', 'gen-v2'); d['end_link']['mount']['z'] = [-30, -20]
show('C3a mount below pad', d, 'fail')
d = stored_dump('yam', 'gen-v2'); d['end_link']['mount']['z'] = [-50, -40]
show('F4b mount z -50..-40', d, 'fail')
d = stored_dump('yam', 'gen-v2'); d['end_link']['mount'].update(outline_xy=sq, pieces_xy=[sq])
show('C3b mount over the bore (1)', d, 'fail')
s4 = [[-4, -4], [4, -4], [4, 4], [-4, 4]]
d = stored_dump('yam', 'gen-v2'); d['end_link']['mount'].update(outline_xy=s4, pieces_xy=[s4])
show('F4a mount in the bore (4)', d, 'fail')
for f in (1.02, 1.05):
    d = stored_dump('yam', 'gen-v2'); m = d['end_link']['mount']
    m['outline_xy'] = [[f * x, f * y] for x, y in m['outline_xy']]
    m['pieces_xy'] = [[[f * x, f * y] for x, y in pc] for pc in m['pieces_xy']]
    show('C3c/F4c mount scaled %.2f' % f, d, 'pass')
d = patched_dump(load_fixture(R1, 'fable_B4.patch.json')); segs = d['links'][3]['centre_line']
segs.insert(1, dict(segs[0], p0=segs[0]['p1']))
show('C4a/F2 corner behind zero-length straight', d, 'fail')
d = stored_dump('yam'); segs = d['links'][3]['centre_line']; inc, arc, out = segs
new_end = [59.49731739853682, 11.054132530802264, 204.50075723081406]
delta = [b - a for a, b in zip(arc['p1'], new_end)]; arc['p1'] = new_end
for k in ('p0', 'p1'): out[k] = [a + b for a, b in zip(out[k], delta)]
show('C4b out-of-plane arc end', d, 'fail')
d = stored_dump('yam'); arc = d['links'][3]['centre_line'][1]; arc['pm'] = arc['p1']
show('C4c arc pm = p1', d, 'fail')
d = stored_dump('yam'); d['links'].append(dict(name='link_12', a='A1', b='A2', status='refused', reason='bad'))
show('C5 refused record beside full chain', d, 'fail')
d = stored_dump('yam'); d['arm'] = 'piper'; del d['urdf_sha256']
show('C6a YAM plan against PiPER, no hash', d, 'n/c')
d = stored_dump('unitree_z1'); del d['seed']
show('C6b unitree_z1 seed deleted', d, 'n/c')
d = stored_dump('yam'); d['solve'] = d['seed'] = d['failures'] = None
show('F6b no run records', d, 'n/c')
d = stored_dump('yam'); d.update(status='partial', time_s=61, cpu_s=61)
s = d['solve']; s.update(combos_tried=1, per_combo_s=[61], per_combo_cpu_s=[61], budget_s=60, stopped_by_budget=True); s['scores'] = s['scores'][:1]
show('C7a 61 s against 60 (clock not judged)', d, 'pass')
show('C7b gen-v2 YAM, run killed later', stored_dump('yam', 'gen-v2'), 'fail', timeout_s=4050)
d = stored_dump('yam'); d['status'] = 'partial'; d['solve'].pop('stopped_by_budget'); d['solve']['combos_tried'] = 1
show('F6a interim candidate of a dead run', d, 'fail')
d = stored_dump('yam'); d['modules'][2]['label'] = d['modules'][1]['label']
show('C8a duplicated display label', d, 'pass')
d = stored_dump('yam'); F = d['links'][0]['frame_a']; F['R'] = [[2 * x for x in row] for row in F['R']]
show('C8b frame_a scaled by two', d, 'fail')
d = stored_dump('yam'); d['module']['stator_r'] = 'NaN'
show('C8c NaN stator radius', d, 'fail')
d = stored_dump('yam'); L = link(d, 'link_56'); sg = L['centre_line'][0]
t = unit(sub(tuple(sg['p1']), tuple(sg['p0']))); w = unit(cross(t, tuple(sg['n0'])))
for k in ('p0', 'p1'): sg[k] = list(add(tuple(sg[k]), mul(w, 51.3)))
show('F3 sliver 0.7 mm', d, 'fail')
d = stored_dump('yam'); P = link(d, 'link_12')['plate']; P['z'] = [P['z'][1] - 1.0, P['z'][1]]
show('F5b plate 1 mm thick (link_12)', d, 'fail')
d = stored_dump('yam'); d['failures'] = [{'kind': 'crash'}]; d['status'] = 'crash'
show('crash record without message', d, 'fail')
d = stored_dump('yam'); d['links'][1]['plate'] = None
show('plate None', d, 'fail')
d = stored_dump('yam'); del d['links'][1]['frame_a']
show('R1-45 no frame_a', d, 'fail')
