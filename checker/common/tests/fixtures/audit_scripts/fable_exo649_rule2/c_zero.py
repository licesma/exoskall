import sys; sys.path.insert(0,'/tmp/exo649/scratch')
from h import *

def zero_rows(r):
    return [(j['module'], j.get('zero_reference') or ('NONE: ' + j.get('why', ''))) for j in r.information['encoder_zero']['joints']]

# Z1 notch record with no content on the end link of a joint without stop
for idx in ({'kind': 'none: there is no notch'}, {'angle_deg': 0.0}, {'foo': 1}):
    d = stored_dump('franka_panda', 'gen-v2'); d['end_link']['stop_block'] = None; d['end_link']['index'] = idx
    r = run('Z1 panda gen-v2 end link without stop, index=%r' % (idx,), d)
    print('   ', zero_rows(r)[-1])
for idx in ('yes', True, {'angle_deg': 'east'}):
    d = stored_dump('franka_panda', 'gen-v2'); d['end_link']['stop_block'] = None; d['end_link']['index'] = idx
    run('Z1 index=%r' % (idx,), d)

# Z2 notch on a part that is not on the joint's rotor: gen-v0 yam, A6 rotor is bare; notch on link_56 (pad on A5, plate under A6)
d = stored_dump('yam')
print([(L['name'], L['a'], L['b']) for L in d['links']])
link(d, 'link_56')['index'] = {'angle_deg': 0.0, 'kind': 'a notch'}
r = run('Z2 yam gen-v0 notch on link_56 (on A5 rotor), A6 rotor bare', d); print('   ', zero_rows(r))
# Z2b notch on a link with an engaging stop removed -> counted; notch on a link whose stop does not engage
d = stored_dump('yam'); link(d, 'link_12')['stop_block']['r_out'] = 20.5; link(d, 'link_12')['index'] = {'angle_deg': 0.0, 'kind': 'a notch'}
r = run('Z2b yam link_12 stop that misses, plus a notch', d); print('   ', zero_rows(r)[0])

# Z3 stop block degenerate: zero / negative angular width, tiny
for h_ in (0.0, -5.0, 0.001):
    d = stored_dump('yam'); link(d, 'link_12')['stop_block']['half_deg'] = h_
    r = run('Z3 yam link_12 stop half_deg=%r' % h_, d); print('   ', zero_rows(r)[0])
# Z4 stop block radial 1.0 exactly / 0.99
for rout in (22.05, 22.04):
    d = stored_dump('yam'); link(d, 'link_12')['stop_block']['r_out'] = rout
    r = run('Z4 yam link_12 stop r_out=%r' % rout, d); print('   ', zero_rows(r)[0])
# Z5 stop block of a refused link (status refused, block still in record)
d = stored_dump('yam'); link(d, 'link_12')['status'] = 'refused'
r = run('Z5 yam link_12 refused (record keeps its stop block)', d); print('   ', zero_rows(r)[0])
# Z6 two parts on the same rotor: an extra copy of link_23 placed on A1 rotor without stop, listed first
d = stored_dump('yam'); L = copy.deepcopy(link(d, 'link_12')); L['name'] = 'ghost'; L['stop_block'] = None
d['links'].insert(0, L)
r = run('Z6 yam ghost copy of link_12 without stop listed first', d); print('   ', zero_rows(r)[0])
# Z7 planner window branch: a window that puts ref inside overlap? contacts at odd angle; stop centred to overlap at zero and mid
d = stored_dump('yam'); sb = link(d, 'link_12')['stop_block']; print('link_12 stop', sb)
