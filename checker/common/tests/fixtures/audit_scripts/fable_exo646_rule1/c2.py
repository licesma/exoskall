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

print('--- C1b sliver joint: whole centre line shifted sideways (along the width direction)')
for name in ('link_56', 'link_12', 'link_45'):
    last = None
    for s in (1, 5, 10, 20, 30, 40, 45, 48, 50, 51, 51.3, 51.5, 51.8, 52, 53):
        d = stored_dump('yam'); L = link(d, name)
        shift_line(L, mul(wd_of(L), s))
        r = judge(d)
        if last is None or r.verdict != last:
            print('  %s shifted %5.1f mm sideways: %s %s' % (name, s, r.verdict, [x.text[:200] for x in r.reasons]))
        last = r.verdict

print('--- C4 zero or thin section')
for name in ('link_56', 'link_23'):
    for key, vals in (('thickness', (0.0, 0.4, 0.6, 1.0, 2.9)), ('width', (0.0, 0.4, 0.6, 1.0, 2.9))):
        for v in vals:
            d = stored_dump('yam'); link(d, name)['section'][key] = v
            show('%s section %s %.1f' % (name, key, v), d)
print('--- C4b plate thickness, pad thickness')
for name in ('link_12', 'link_23', 'link_34', 'link_45', 'link_56'):
    for t in (0.0, 0.3, 1.0):
        d = stored_dump('yam'); P = link(d, name)['plate']; P['z'] = [P['z'][1] - t, P['z'][1]]
        show('%s plate thinned from below to %.1f mm' % (name, t), d)
    for t in (0.0, 0.3, 1.0):
        d = stored_dump('yam'); link(d, name)['pad']['z'] = [0.0, t]
        show('%s pad %.1f mm thick' % (name, t), d)
