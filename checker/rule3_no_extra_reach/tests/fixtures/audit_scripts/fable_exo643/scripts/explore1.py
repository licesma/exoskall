import sys; sys.path.insert(0, '/tmp/exo643_fable/scripts')
from h import *
for key, gen in (('ur5e', 'gen-v0'), ('sawyer', 'gen-v0'), ('franka_panda', 'gen-v2'), ('yam', 'gen-v2'), ('ur10e','gen-v0'), ('xarm6','gen-v0')):
    print(key, gen)
    a = stored_arm(key, gen)
    show(judge(a))
    for L in a.dump['links']:
        print('    link', L['name'], L.get('a'), L.get('b'), L['status'], 'stop', L.get('stop_block'))
    E = a.dump.get('end_link')
    if E: print('    end', E.get('name'), E.get('status'), E.get('stop_block'))
    print('    signs', [m['axis_sign'] for m in a.dump['modules']], 'windows', a.dump.get('planner_stop_windows_deg'))
