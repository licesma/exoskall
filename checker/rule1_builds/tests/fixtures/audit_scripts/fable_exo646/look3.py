import sys, json
p = '/tmp/exo646/src/scores/gen-v3__criteria-v0__scorer-3/dumps/yam.plan.json'
d = json.load(open(p))
s = d['solve']
for k, v in s.items():
    if k in ('improved', 'taken', 'wedges', 'setback'):
        print(k, '...', str(v)[:150]); continue
    print(k, json.dumps(v)[:400])
print('planner', d['planner'])
print(d.get('planner_search') and json.dumps(d['planner_search'])[:600])
