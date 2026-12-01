import sys; sys.path.insert(0, "/tmp/exo646/scratch")
from h import *
from checker.rule1_builds import link_body
from checker.rule1_builds.check import CONNECT_OVERLAP_MM

def shift_line(L, vec):
    for sg in L['centre_line']:
        for k in ('p0', 'p1', 'pm', 'c'):
            if k in sg:
                sg[k] = list(add(tuple(sg[k]), vec))

def wd_of(L):
    sg = L['centre_line'][0]
    t = unit(sub(tuple(sg['p1']), tuple(sg['p0'])))
    return unit(cross(t, unit(tuple(sg['n0']))))

def both(tag, d):
    r = show(tag, d)
    try:
        s = scorer3(d)
        print('      scorer-3: R1 %s %s | R2 axes %s enc %s | R5 %s %s' % (s['1'][0], sorted(set(s['1'][1])), s['2']['axes'][0], s['2']['encoder'][0], s['5'][0], s['5'][2][:2]))
    except Exception as e:
        print('      scorer-3 raises %s: %s' % (type(e).__name__, str(e)[:100]))
    return r

d = stored_dump('yam'); arm = arm_of(d)
for L in d['links']:
    ia, ib = arm.model.link_module(L)
    print(L['name'], 'joins', link_body.material_joins(L, arm.model, ia, CONNECT_OVERLAP_MM))

print('--- ribbon moved far away')
for name in ('link_12', 'link_56'):
    d = stored_dump('yam'); shift_line(link(d, name), (500.0, 0.0, 0.0))
    both('%s ribbon moved 500 mm in x' % name, d)
d = stored_dump('yam'); link(d, 'link_12')['centre_line'] = []
both('link_12 with no centre line at all', d)
print('--- sliver')
d = stored_dump('yam'); L = link(d, 'link_56'); shift_line(L, mul(wd_of(L), 51.3))
both('link_56 shifted 51.3 mm sideways', d)
print('--- thin section')
d = stored_dump('yam'); link(d, 'link_56')['section']['thickness'] = 1.0
both('link_56 section thickness 1.0', d)
d = stored_dump('yam'); link(d, 'link_56')['section']['width'] = 1.0
both('link_56 section width 1.0', d)
d = stored_dump('yam'); link(d, 'link_56')['section']['thickness'] = 0.0
both('link_56 section thickness 0.0', d)
print('--- thin plate / pad')
d = stored_dump('yam'); P = link(d, 'link_12')['plate']; P['z'] = [P['z'][1] - 1.0, P['z'][1]]
both('link_12 plate 1 mm thick', d)
d = stored_dump('yam'); link(d, 'link_34')['pad']['z'] = [0.0, 1.0]
both('link_34 pad 1 mm thick', d)
d = stored_dump('yam'); link(d, 'link_34')['pad']['r'] = 5.0
both('link_34 pad r 5', d)
