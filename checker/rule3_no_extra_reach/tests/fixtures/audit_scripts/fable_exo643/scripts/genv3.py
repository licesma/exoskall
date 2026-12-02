import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
a = load_arm('/tmp/exo643_fable/work/genv3/yam.plan.json', key='yam')
r = judge(a)
show(r)
for j in r.information['joints']:
    print('  ', j['module'], 'window', j.get('planner_window_deg'), 'matches', j.get('planner_window_matches'), 'overtravel', j['overtravel_deg'], 'lost', j['urdf_range_lost_deg'])
print(r.numbers)
