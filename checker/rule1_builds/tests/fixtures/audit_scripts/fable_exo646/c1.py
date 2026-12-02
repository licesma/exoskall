import sys; sys.path.insert(0, "/tmp/exo646/scratch")
from h import *
print('--- baseline'); show('yam gen-v0', stored_dump('yam'))
print('--- C1 link cut short of its plate: threshold')
for name in ('link_56', 'link_23', 'link_12', 'link_45', 'link_34'):
    last = None
    for mm in (0.5, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 20, 26, 27, 30, 40, 52, 60):
        d = stored_dump('yam'); L = link(d, name)
        sg = L['centre_line'][-1]
        ln = norm(sub(tuple(sg['p1']), tuple(sg['p0'])))
        if mm >= ln: break
        shorten_last_segment(L, mm)
        r = judge(d)
        if last is None or r.verdict != last:
            print('  %s shortened %5.1f of %.1f mm: %s %s' % (name, mm, ln, r.verdict, [x.text[:150] for x in r.reasons]))
        last = r.verdict
