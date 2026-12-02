import sys, json, os, glob
sys.path.insert(0, '/tmp/exo646/src')
from checker.common.arm import load_arm
from checker.rule1_builds import check
p = '/tmp/exo646/src/scores/gen-v3__criteria-v0__scorer-3/dumps/yam.plan.json'
d = json.load(open(p))
print('status', d['status'], 'time_s', d.get('time_s'), 'cpu_s', d.get('cpu_s'))
print('solve', json.dumps({k: v for k, v in d['solve'].items() if k not in ('taken', 'wedges')})[:1500])
print('seed', d['seed']); print('failures', d['failures'])
for k in ('planner_plan_status', 'planner_refused', 'planner_joints_without_stop'):
    print(k, d.get(k))
E = d['end_link']
print('end', {k: (v if k not in ('mount', 'frame_a', 'planner_rings', 'planner_tool') else '...') for k, v in E.items()})
mo = E['mount']
import math
print('mount keys', list(mo), 'z', mo['z'], 'max r', max(math.hypot(x, y) for pc in mo['pieces_xy'] for x, y in pc), 'pad', E['pad'])
r = check(load_arm(p))
print(r.verdict, r.codes, r.numbers, r.information['provenance'], r.information['model_notes'])
# all stored dumps: budget vs cpu
for gen, dd in (('gen-v0', '/tmp/exo646/src/scores/gen-v0__criteria-v0/dumps'), ('gen-v2', '/tmp/exo646/src/scores/gen-v2__criteria-v0__scorer-3/dumps')):
    for q in sorted(glob.glob(dd + '/*.plan.json')):
        x = json.load(open(q)); s = x.get('solve') or {}
        run = json.load(open(q.replace('.plan.json', '.run.json')))
        print(gen, x['arm'], x['status'], 'time_s %.0f' % (x.get('time_s') or -1), 'cpu_s', x.get('cpu_s'), 'budget', s.get('budget_s'), s.get('budget_clock'), 'stopped', s.get('stopped_by_budget'), 'tried', s.get('combos_tried'), '/', s.get('combos_total'), 'crashes', len(s.get('crashes') or []), 'seed', bool((x.get('seed') or {}).get('events')), bool((x.get('seed') or {}).get('crash_without_seed')), 'fail kinds', sorted(set((f.get('kind'), f.get('where')) for f in x.get('failures') or []))[:4], 'wall %.0f' % run['wall_s'])
