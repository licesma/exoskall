import sys; sys.path.insert(0, "/tmp/exo646/scratch")
import os, tempfile, shutil, json
from h import *
from checker.common.arm import load_arm
def v(r): return '%s %s' % (r.verdict.upper(), sorted(set(r.codes)))
# 1
d = stored_dump('yam')
for sg in link(d, 'link_12')['centre_line']:
    sg['p0'][0] += 500.0; sg['p1'][0] += 500.0
print('1 floating ribbon:', v(judge(d)))
# 2
d = fixture('fable_B4.patch.json'); cl = link(d, 'link_45')['centre_line']; c = list(cl[0]['p1']); cl.insert(1, dict(cl[0], p0=c, p1=list(c)))
print('2 corner behind zero-length straight:', v(judge(d)))
# 3
for s in (51.3, 51.5):
    d = stored_dump('yam'); sg = link(d, 'link_56')['centre_line'][0]
    t = unit(sub(tuple(sg['p1']), tuple(sg['p0']))); w = cross(t, unit(tuple(sg['n0'])))
    for k in ('p0', 'p1'):
        sg[k] = list(add(tuple(sg[k]), mul(w, s)))
    print('3 sliver %.1f:' % s, v(judge(d)))
# 4
d = stored_dump('yam', 'gen-v2'); sq = [[-4, -4], [4, -4], [4, 4], [-4, 4]]; d['end_link']['mount'].update(pieces_xy=[sq], outline_xy=sq)
r = judge(d); print('4a mount in the bore:', v(r), r.numbers['end_link'])
d = stored_dump('yam', 'gen-v2'); d['end_link']['mount']['z'] = [-50.0, -40.0]
r = judge(d); print('4b mount below:', v(r), r.numbers['end_link'])
# 5
d = stored_dump('yam'); link(d, 'link_34')['stop_block']['z'] = [-3.6, -1.0]
print('5 stop block detached:', v(judge(d)))
# 6
tmp = tempfile.mkdtemp(prefix='exo646_v_')
d = stored_dump('yam'); d['status'] = 'partial'; d['solve'].pop('stopped_by_budget'); d['solve']['combos_tried'] = 1
json.dump(d, open(os.path.join(tmp, 'yam.plan.json'), 'w')); json.dump({'returncode': -9, 'killed_at_s': None}, open(os.path.join(tmp, 'yam.run.json'), 'w'))
r = check(load_arm(os.path.join(tmp, 'yam.plan.json'))); print('6 process died:', v(r), r.information['provenance']['label']); shutil.rmtree(tmp)
# 7
d = stored_dump('yam'); P = link(d, 'link_12')['plate']; P['z'] = [P['z'][1] - 1.0, P['z'][1]]
print('7 plate 1 mm on link_12:', v(judge(d)))
d = stored_dump('yam', 'gen-v2'); d['end_link']['pad']['z'] = [0.0, 1.0]; d['end_link']['mount']['z'][0] = 1.0
print('7b end link pad 1 mm:', v(judge(d)))
# 8, 9
d = stored_dump('yam'); P = link(d, 'link_56')['plate']; P['z'] = [P['z'][1], P['z'][0]]
print('8 plate z top first:', v(judge(d)))
d = stored_dump('yam', 'gen-v2'); E = d['end_link']; E['mount']['pieces_xy'] = [[[x * 1.02, y * 1.02] for x, y in pc] for pc in E['mount']['pieces_xy']]
print('9 mount 2 percent wider:', v(judge(d)))
# others
d = stored_dump('yam'); m = module(d, 'A3'); m['R'] = [[-r[0], r[1], r[2]] for r in m['R']]; link(d, 'link_34')['frame_a']['R'] = [list(r) for r in m['R']]
print('reflected module A3:', v(judge(d)))
d = stored_dump('yam'); d['solve'] = d['seed'] = d['failures'] = None
r = judge(d); print('no run records:', v(r), r.information['provenance']['label'])
d = stored_dump('yam'); d['failures'] = [{'kind': 'crash', 'where': 'planted', 'message': 'claimed'}]
print('crash record only in the failure list:', v(judge(d)))
d = stored_dump('yam'); d['seed'] = {'crash_without_seed': None, 'events': []}; d['failures'] = [{'kind': 'crash', 'where': 'first module seed', 'message': 'x'}]
print('seed crash record only in the failure list:', v(judge(d)))
d = stored_dump('yam'); A, B = link(d, 'link_23'), link(d, 'link_45'); A['plate'], B['plate'] = B['plate'], A['plate']
r = judge(d); print('plates swapped:', v(r), [x.text for x in r.reasons][:2])
d = stored_dump('yam'); del link(d, 'link_23')['frame_a']
print('link without frame_a:', v(judge(d)))
d = stored_dump('yam', 'gen-v2'); del d['end_link']['frame_a']
print('end link without frame_a:', v(judge(d)))
