import sys, json, os, glob
sys.path.insert(0, '/tmp/exo646/src')
from checker.common.testing import stored_dump
d = stored_dump('yam')
print({k: (v if not isinstance(v, (list, dict)) else type(v).__name__) for k, v in d.items()})
print('planner', d['planner']); print('seed', d['seed']); print('solve', {k: v for k, v in d['solve'].items() if k != 'taken'})
print('failures', d['failures'][:3]); print('module', json.dumps(d['module'])[:600])
for L in d['links']:
    print(L['name'], L['a'], L['b'], L['status'], 'attach', L.get('attach'), 'landing', L.get('landing'), 'section', L['section'], 'pad', {k: (v if k != 'outline_xy' and k != 'outline' else (len(v) if v else v)) for k, v in L['pad'].items()}, 'stop', L['stop_block'])
    print('   plate z', L['plate']['z'], 'n outline', len(L['plate']['outline_xy']), 'segs', [(s['type'], round(sum((a-b)**2 for a, b in zip(s['p0'], s['p1']))**.5, 2)) for s in L['centre_line']], 'end_in_plate', L.get('end_in_plate'))
print('end_mount', d.get('end_mount'), d.get('end_mount_why'))
d2 = stored_dump('yam', 'gen-v2')
E = d2['end_link']
print('gen-v2 end link', {k: v for k, v in E.items() if k not in ('frame_a',)})
print('gen-v2 seed', d2['seed'], 'status', d2['status'], 'solve', {k: v for k, v in d2['solve'].items() if k not in ('taken',)})
for L in d2['links']:
    print(L['name'], L['status'], L.get('section'), 'segs', [(s['type'], round(sum((a-b)**2 for a, b in zip(s['p0'], s['p1']))**.5, 2), s.get('roll_rad')) for s in L.get('centre_line', [])])
