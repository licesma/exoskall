"""EXO-597 scratch: ONE full (route-aware) sign combination of the v2 planner, no budget: what
plan_arm's 'full' phase does for combination k, then plan_at and plan_data. Tells what a larger
budget would return for that combination and what it costs.
    python3 -B full_one.py <export root> <corpus key> <k> <out json>
"""
import json, os, sys, time
root, key, k, outp = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
sys.path.insert(0, os.path.join(root, 'tools', '_adsk_stub'))
sys.path.insert(0, os.path.join(root, 'fusion_scripts', 'BuildArm'))
import armgen as g, sweepgen as s, rangegate
corpus = os.path.join(root, 'arms', 'corpus.json')
spec = s.spec_from_entry(s.corpus_entry(key, corpus), corpus)
joints, by_child = g.parse_urdf(spec['urdf'])
origin, _a = g.joint_world_pose(spec['origin_at'], joints, by_child)
shift = list(origin)
links = s.spec_links(spec)
order = [j['label'] for j in s.spec_joints(spec)]
_seed, _labels, table = s.seed_frames(spec, joints, by_child, shift)
c0 = time.process_time()
sc = []
_f, combo, slides, rows = s.solve_axis_signs(spec, joints, by_child, shift, links, table, lambda line: None, order, only=[k], scores=sc)
c1 = time.process_time()
plan = s.plan_at(spec, combo, slides)
cov, st = rangegate.coverage(plan)
plan['coverage'] = {'share': cov, 'stats': st, 'what': 'rangegate.coverage'}
plan['slide_rows'] = rows
plan['search'] = {'budget_s': None, 'combos_total': None, 'quick': [], 'full': [[k, []]], 'taken_k': k, 'taken_from': 'full (one combination, review)', 'stopped_by_budget': False, 'phase_cpu_s': {'full': c1 - c0}}
data = s.plan_data(plan)
data['review'] = {'budget_s': None, 'cpu_s': time.process_time() - c0, 'wall_s': None, 'report': [], 'mount_link': spec.get('mount_link'), 'tip_link': spec.get('tip_link'), 'base_link': spec.get('base_link')}
json.dump(data, open(outp, 'w'))
print('%s k=%d full solve: %.0f s CPU; links: %s; end link %s; planner coverage %.3f; slides %s' % (key, k, c1 - c0, ', '.join('%s:%s' % (L['name'], L['status']) for L in data['links']), (data.get('end_link') or {}).get('status'), cov, dict((m['label'], round(m['slide'], 1)) for m in data['modules'])))
