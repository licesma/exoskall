"""EXO-597 scratch: plan one corpus arm with the v2 planner at a CPU budget, dump plan_data.
    python3 -B plan_v2.py <export root> <corpus key> <budget s> <out json> [nogate]
"""
import json, os, sys, time
root, key, budget, outp = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
gate = not (len(sys.argv) > 5 and sys.argv[5] == 'nogate')
sys.path.insert(0, os.path.join(root, 'tools', '_adsk_stub'))
sys.path.insert(0, os.path.join(root, 'fusion_scripts', 'BuildArm'))
import sweepgen
corpus = os.path.join(root, 'arms', 'corpus.json')
entry = sweepgen.corpus_entry(key, corpus)
spec = sweepgen.spec_from_entry(entry, corpus)
t0, c0 = time.time(), time.process_time()
lines = []
plan = sweepgen.plan_arm(spec, rep=lines.append, gate=gate, budget_s=budget)
cpu, wall = time.process_time() - c0, time.time() - t0
data = sweepgen.plan_data(plan)
data['review'] = {'budget_s': budget, 'cpu_s': cpu, 'wall_s': wall, 'report': lines,
                  'mount_link': spec.get('mount_link'), 'tip_link': spec.get('tip_link'),
                  'base_link': spec.get('base_link')}
json.dump(data, open(outp, 'w'))
s = data.get('search') or {}
print('%s budget %.0f: cpu %.0f s, wall %.0f s; combos %s, quick %d, full %d, taken k=%s from %s, stopped_by_budget %s; phases %s'
      % (key, budget, cpu, wall, s.get('combos_total'), len(s.get('quick') or []), len(s.get('full') or []), s.get('taken_k'), s.get('taken_from'), s.get('stopped_by_budget'),
         dict((k, round(v)) for k, v in (s.get('phase_cpu_s') or {}).items())))
print('  links: %s' % ', '.join('%s:%s' % (L['name'], L['status'] if L['status'] != 'planned' else (L.get('attach') or '') + '/' + str(L.get('family') or L.get('solver'))) for L in data['links']))
E = data.get('end_link')
print('  end link: %s; coverage (planner) %s' % (None if E is None else E.get('status'), (data.get('coverage') or {}).get('share')))
print('  modules: %s' % ', '.join('%s %+d %+.1f' % (m['label'], m['axis_sign'], m['slide']) for m in data['modules']))
