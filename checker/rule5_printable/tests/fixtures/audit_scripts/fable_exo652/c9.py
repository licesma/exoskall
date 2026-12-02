import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
key = 'piper'
def run(label, edit, rules=(1,), part=None, key=key, gen='gen-v0'):
    d = stored_dump(key, gen); edit(d)
    try:
        r = check(arm_of(copy.deepcopy(d), key))
        print('%-52s R5 %s %s' % (label, r.verdict, sorted(set(codes(r, part)))), '| others', others(d, key, rules) if rules else '')
        return r
    except Exception as e:
        print('%-52s R5 ERR %s: %s' % (label, type(e).__name__, str(e)[:150]))
# C9 plate thickness: mating face kept on the stator (-24.5), free face raised
for name in ('link_12', 'link_23', 'link_34', 'link_45', 'link_56'):
    for t in (1.0, 2.9):
        def thin(d, name=name, t=t):
            P = link(d, name)['plate']; P['z'] = [-24.5 - t, -24.5]
            if 'free_face_z' in P: P['free_face_z'] = -24.5 - t
        r = run('%s plate %.1f mm thick (z %.1f..-24.5)' % (name, t, -24.5 - t), thin, part=name)
        if r and codes(r, name):
            for x in r.reasons:
                if x.numbers.get('part') == name: print('      ', x.text[:170])
