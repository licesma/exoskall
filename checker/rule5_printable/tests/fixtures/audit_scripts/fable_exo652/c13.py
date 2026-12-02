import sys, os
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
from checker.rule5_printable.bends import bend_measures
# (1) arcs whose r FIELD lies. PiPER passes rules 1 and 5 as planned.
print('piper base: R5', check(arm_of(stored_dump('piper'), 'piper')).verdict, '| rule 1', others(stored_dump('piper'), 'piper', (1,))[1])
d = stored_dump('piper'); sg = [s for s in link(d, 'link_34')['centre_line'] if s['type'] == 'arc'][0]; sg['r'] = 40.0
r = check(arm_of(copy.deepcopy(d), 'piper'))
print('link_34 arc r field 31 -> 40 (points on r 31): R5', r.verdict, codes(r, 'link_34'), 'bend_r', r.numbers['bend_r_min_mm']['link_34'], 'wall', round(r.numbers['bend_wall_min_mm']['link_34'], 3), '| rule 1', others(d, 'piper', (1,))[1])
d = stored_dump('piper'); L = link(d, 'link_56')
arcs = [s for s in L['centre_line'] if s['type'] == 'arc']
sg = arcs[0]; k = 10.0 / 15.0; p0 = sg['p0']
for key_ in ('pm', 'p1', 'c'): sg[key_] = [p0[i] + (sg[key_][i] - p0[i]) * k for i in range(3)]
r = check(arm_of(copy.deepcopy(d), 'piper'))
print('link_56 first arc points scaled to r 10, r field left at 15: R5', r.verdict, codes(r, 'link_56'), 'bend_r', r.numbers['bend_r_min_mm']['link_56'], '| rule 1', others(d, 'piper', (1,))[1])
# (2) stored arcs: inside walls at exactly 5.0
D = '/tmp/exo652/src/scores/gen-v0__criteria-v0/dumps'; walls = []
for f in sorted(os.listdir(D)):
    if not f.endswith('.plan.json'): continue
    d = load_json(os.path.join(D, f))
    for L in d.get('links') or []:
        if L['status'] == 'planned':
            walls += [round(b['inside_wall_mm'], 6) for b in bend_measures(L)]
import collections
print('stored arcs', len(walls), 'inside walls', sorted(collections.Counter(walls).items())[:8])
