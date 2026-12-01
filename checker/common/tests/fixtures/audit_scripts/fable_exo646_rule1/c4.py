import sys; sys.path.insert(0, "/tmp/exo646/scratch")
from h import *

def shift_line(L, vec):
    for sg in L['centre_line']:
        for k in ('p0', 'p1', 'pm', 'c'):
            if k in sg:
                sg[k] = list(add(tuple(sg[k]), vec))

def wd_of(L):
    sg = L['centre_line'][0]
    t = unit(sub(tuple(sg['p1']), tuple(sg['p0'])))
    return unit(cross(t, unit(tuple(sg['n0']))))

d = stored_dump('yam'); shift_line(link(d, 'link_12'), (500.0, 0.0, 0.0))
both('link_12 ribbon moved 500 mm in x', d)
d = stored_dump('yam'); L = link(d, 'link_56'); shift_line(L, mul(wd_of(L), 51.3))
both('link_56 shifted 51.3 mm sideways', d)
d = stored_dump('yam'); link(d, 'link_56')['section']['thickness'] = 1.0
both('link_56 section thickness 1.0', d)
d = stored_dump('yam'); link(d, 'link_56')['section']['width'] = 1.0
both('link_56 section width 1.0', d)
d = stored_dump('yam'); P = link(d, 'link_12')['plate']; P['z'] = [P['z'][1] - 1.0, P['z'][1]]
both('link_12 plate 1 mm thick', d)
d = stored_dump('yam'); link(d, 'link_34')['pad']['z'] = [0.0, 1.0]
both('link_34 pad 1 mm thick', d)
print('--- stop block detached from its pad')
d = stored_dump('yam'); link(d, 'link_34')['stop_block']['z'] = [-3.6, -1.0]
both('link_34 stop block 1 mm below the pad', d)
d = stored_dump('yam'); sb = link(d, 'link_34')['stop_block']; sb['r_in'], sb['r_out'] = 27.0, 33.0
both('link_34 stop block r 27..33, pad r 26', d)
