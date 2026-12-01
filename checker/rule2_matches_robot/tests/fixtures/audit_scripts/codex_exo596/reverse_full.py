from bench import obj,s
import json, math
p=json.load(open('results/franka_panda-constructed.json'))
c={m['label']:m['axis_sign'] for m in p['modules']}; slides={m['label']:m['slide'] for m in p['modules']}
c['A7']=-1
for off in [-123,-135,-150,-165]:
    slides['A7']=off
    x=s.plan_at(obj('franka_panda'),c,slides)
    print('A7',off,'intermediate',[(l['name'],l['refused'] is None) for l in x['links']],'end',x['end_link']['refused'],flush=True)
    if all(l['refused'] is None for l in x['links']):break
