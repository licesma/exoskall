"""EXO-597 scratch: plan_at for a dumped plan with one module's slide changed; plain data out."""
import json, os, sys, time
root, data_p, lab, ds, outp = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), sys.argv[5]
sys.path.insert(0, os.path.join(root, 'tools', '_adsk_stub')); sys.path.insert(0, os.path.join(root, 'fusion_scripts', 'BuildArm'))
import sweepgen as s, rangegate
d = json.load(open(data_p))
corpus = os.path.join(root, 'arms', 'corpus.json')
spec = s.spec_from_entry(s.corpus_entry(d['key'], corpus), corpus)
combo = dict((m['label'], m['axis_sign']) for m in d['modules'])
slides = dict((m['label'], m['slide']) for m in d['modules'])
slides[lab] += ds
c0 = time.process_time()
plan = s.plan_at(spec, combo, slides)
cov, st = rangegate.coverage(plan, n=200)
plan['coverage'] = {'share': cov, 'stats': st, 'what': 'rangegate.coverage, 200'}
plan['slide_rows'] = []; plan['search'] = {'phase_cpu_s': {}}
data = s.plan_data(plan)
data['review'] = dict(d['review'], budget_s=None, cpu_s=time.process_time() - c0)
json.dump(data, open(outp, 'w'))
print('%s %s %+.0f mm: links %s; end %s; planner coverage (200) %.3f; %.0f s CPU' % (d['key'], lab, ds, ', '.join('%s:%s' % (L['name'][-3:], L['status'][:4]) for L in data['links']), (data.get('end_link') or {}).get('status'), cov, time.process_time() - c0))
