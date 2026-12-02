import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
from checker.rule5_printable.outline import Outline, segment_middle
for key in ('doosan_m1013', 'fanuc_lrmate200id', 'flexiv_rizon4', 'koch_v11', 'sawyer', 'so101', 'unitree_z1', 'yam'):
    d = stored_dump(key)
    r0 = check(arm_of(copy.deepcopy(d), key))
    for L in d['links']:
        if L['status'] != 'planned' or not L['plate'].get('outline'): continue
        coarse = []
        for sg in L['plate']['outline']:
            coarse.append(list(sg['p0'])); coarse.append(list(segment_middle(sg)))
        L['plate']['outline_xy'] = coarse
    r = check(arm_of(d, key))
    gaps = max(v['outline_gap_mm']['plate'] for v in r.information['parts'].values())
    print('%-18s base %s %d heads -> coarse polygons %s %d heads, codes %s, max gap %.2g' % (key, r0.verdict, len(r0.reasons), r.verdict, len(r.reasons), sorted(set(r.codes)), gaps))
    b = set((x.numbers.get('part'), x.numbers.get('screw'), tuple(x.numbers.get('under', []))) for x in r0.reasons)
    a = set((x.numbers.get('part'), x.numbers.get('screw'), tuple(x.numbers.get('under', []))) for x in r.reasons)
    if a != b: print('     lost', sorted(b - a), 'new', sorted(a - b))
