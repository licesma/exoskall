import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
import os, time
p = '/Users/esteban/repos/exo/scores/gen-v3__criteria-v0__scorer-3/dumps/%s.plan.json' % sys.argv[1]
print(os.path.getsize(p), time.ctime(os.path.getmtime(p)))
d = load_json(p)
print(d.get('status'), d.get('planner'), d.get('planner_plan_status'), 'failures', len(d.get('failures') or []))
for L in d['links']:
    if L['status'] != 'planned':
        print('  ', L['name'], L['status'], (L.get('reason') or '')[:100]); continue
    P = L['plate']
    print('  ', L['name'], 'sec', L['section']['width'], L['section']['thickness'], 'pad r', L['pad']['r'],
          'pad outline', bool(L['pad'].get('outline_xy')), 'segs', [(s['type'], round(s.get('r', 0), 2)) for s in L['centre_line']])
E = d.get('end_link')
if E:
    mo = E.get('mount') or {}
    print('  END', E.get('name'), E.get('status'), 'pad', E.get('pad'), 'mount keys', sorted(mo.keys()), 'z', mo.get('z'))
    print('   holes', mo.get('holes'), 'pin', mo.get('pin'), 'pattern', mo.get('pattern'), 'channels', mo.get('channels'))
    print('   index', E.get('index'), 'planner_rings', json.dumps(E.get('planner_rings'))[:600])
    print('   outline_xy n', len(mo.get('outline_xy') or []), 'pieces', len(mo.get('pieces_xy') or []))
t = time.time()
arm = arm_of(d, sys.argv[1])
res = check(arm)
print('check %.1f s' % (time.time() - t))
show(res)
for name, det in res.information['parts'].items():
    rings = det.get('rings', [])
    print(name, 'rings:', [(r['screw'], r['face'], round(r['ring_mm'], 3), r['bound']) for r in sorted(rings, key=lambda r: r['ring_mm'])[:4]])
    print('    driver', det.get('driver_path_blocked'), 'gaps', det.get('outline_gap_mm'), 'web', det.get('web_mm'))
print(json.dumps(res.information['bed_fit'].get('fits_no_printer')), res.information['part_count'], res.information['printed_mass'])
