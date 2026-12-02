import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
for key, name in (('ur5e', 'link_23'), ('yam', 'link_34'), ('piper', 'link_12')):
    d = stored_dump(key)
    L = link(d, name)
    ln = sum(math.dist(s['p0'], s['p1']) for s in L['centre_line'])
    L['centre_line'] = []
    try:
        r = check(arm_of(copy.deepcopy(d), key))
        print(key, name, 'chord length sum %.0f mm; centre_line [] -> R5' % ln, r.verdict, codes(r, name), '| rule 1', others(d, key, (1,)))
        print('    details', {k: v for k, v in r.information['parts'][name].items() if k in ('section_mm', 'bends')}, 'mass', r.information['printed_mass']['parts_g'].get(name))
    except Exception as e:
        import traceback; traceback.print_exc()
