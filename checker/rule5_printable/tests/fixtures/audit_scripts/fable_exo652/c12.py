import sys, os
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
from checker.common.transforms import rod, mm, col
from checker.common.joint_ranges import sweep_interval
from checker.rule5_printable.screw_heads import covered_heads
def run(label, d, key, part=None, texts=False):
    try:
        r = check(arm_of(copy.deepcopy(d), key))
    except Exception as e:
        print('%-60s RAISES %s %s' % (label, type(e).__name__, str(e)[:80])); return None
    print('%-60s R5 %s %s' % (label, r.verdict, sorted(set(codes(r, part)))))
    if texts:
        for x in r.reasons:
            if part is None or x.numbers.get('part') == part: print('       ', x.text[:190])
    return r
print('--- (a) web thin on the MATING face only: PiPER link_12 plate tilted about a plate axis')
for ax in (0, 1):
    for deg in (0.9, -0.9):
        d = stored_dump('piper'); P = link(d, 'link_12')['plate']
        R = tuple(tuple(float(v) for v in row) for row in P['R'])
        R2 = mm(rod(col(R, ax), math.radians(deg)), R)
        P['R'] = [list(row) for row in R2]
        r = run('link_12 plate tilted %+.1f deg about its %s axis' % (deg, 'xy'[ax]), d, 'piper', 'link_12')
        if r and 'link_12' in r.information['parts']:
            w = r.information['parts']['link_12']['web_mm']
            print('        free %.4f mating %.4f | rule 1 %s' % (w['free']['to_outline'], w['mating']['to_outline'], others(d, 'piper', (1,))[1]))
print('--- (b) own stop block reaching in to the rotor holes: PiPER link_23 stop_block.r_in = 13')
d = stored_dump('piper'); link(d, 'link_23')['stop_block']['r_in'] = 13.0
run('link_23 stop r_in 13 (ring 0.4 on the rotor side)', d, 'piper', 'link_23', True)
print('--- (c) mount material 2.9 mm from a rotor screw axis (inside the r 3.1 counterbore, outside the r 2.75 head)')
def remap(v, was, now): return math.copysign(now, v) if abs(abs(v) - was) < 1e-6 else v
d = stored_dump('yam', 'gen-v2'); mo = d['end_link']['mount']
mo['outline_xy'] = [[remap(x, 3.5, 2.9), remap(y, 3.5, 2.9)] for x, y in mo['outline_xy']]
mo['pieces_xy'] = [[[remap(x, 3.5, 2.9), remap(y, 3.5, 2.9)] for x, y in pc] for pc in mo['pieces_xy']]
run('gen-v2 YAM slots narrowed 3.5 -> 2.9 (outline and pieces)', d, 'yam', 'end_A6', True)
print('--- (d) gen-v3 YAM (real dump, passes): flange holes, then a pin concentric with a hole')
p3 = '/Users/esteban/repos/exo/scores/gen-v3__criteria-v0__scorer-3/dumps/yam.plan.json'
s = 15.75 / math.sqrt(2.0)
holes = [{'x': sx * s, 'y': sy * s, 'r': 2.0} for sx in (1, -1) for sy in (1, -1)]
for label, pin in (('4 holes on a 31.5 circle, no pin', None), ('same, pin r 1.5 concentric with hole 1', {'x': s, 'y': s, 'r': 1.5}),
                   ('same, pin r 1.5 0.5 mm from hole 1 centre', {'x': s + 0.5, 'y': s, 'r': 1.5})):
    d = load_json(p3); d['end_link']['mount']['holes'] = copy.deepcopy(holes); d['end_link']['mount']['pin'] = pin
    r = run('gen-v3 YAM ' + label, d, 'yam', 'end_A6')
    if r: print('        mount face:', [(x['screw'], round(x['ring_mm'], 3), x['bound']) for x in r.information['parts']['end_A6']['rings'] if x['face'] == 'mount face'])
print('--- (e) arcs: a radius LABEL that lies, and a real r 14 bend with a thick inside wall')
d = stored_dump('yam'); sg = [s_ for s_ in link(d, 'link_45')['centre_line'] if s_['type'] == 'arc'][0]; sg['r'] = 40.0
r = run('YAM link_45 arc r field 31 -> 40, points unchanged', d, 'yam', 'link_45')
if r: print('        bend_r', r.numbers['bend_r_min_mm'].get('link_45'), 'wall', r.numbers['bend_wall_min_mm'].get('link_45'), '| rule 1', others(d, 'yam', (1,))[1])
d = stored_dump('yam', 'gen-v2'); L = link(d, 'link_A23')
r0 = check(arm_of(copy.deepcopy(d), 'yam')); print('        base link_A23 bends', [(b['segment'], round(b['r_mm'], 2), round(b['inside_wall_mm'], 2), round(b['turn_deg'], 1)) for b in r0.information['parts']['link_A23']['bends']])
sg = [s_ for s_ in L['centre_line'] if s_['type'] == 'arc'][0]; k = 14.0 / 15.0; p0 = sg['p0']
for key_ in ('pm', 'p1', 'c'): sg[key_] = [p0[i] + (sg[key_][i] - p0[i]) * k for i in range(3)]
sg['r'] *= k
r = run('gen-v2 YAM link_A23 first arc scaled to r 14 about its start', d, 'yam', 'link_A23', True)
if r: print('        bends', [(b['segment'], round(b['r_mm'], 2), round(b['inside_wall_mm'], 2)) for b in r.information['parts']['link_A23']['bends']])
print('--- (f) heads covered by a part on ANOTHER body in the stored arms; does the cover go away at another pose?')
for key in ('doosan_m1013', 'fanuc_lrmate200id', 'flexiv_rizon4', 'koch_v11', 'sawyer', 'so101', 'unitree_z1', 'yam'):
    arm = stored_arm(key); m = arm.model; body = dict((p.name, p.body) for p in m.parts)
    r = check(arm); parts = dict((p.name, p) for p in printed_parts(m))
    for x in r.reasons:
        pb = parts[x.numbers['part']].body; ub = sorted(set(body[u] for u in x.numbers['under']))
        cross = [b for b in ub if b != pb]
        line = '%-18s %s %s under %s (bodies %s, own body %d)' % (key, x.numbers['part'], x.numbers['screw'], x.numbers['under'], ub, pb)
        if cross:
            ref = [sweep_interval(m.urdf.joints[mm_['joint']]) for mm_ in m.mods]
            q0 = [s_[2] for s_ in ref]; free = []
            lo, hi = min(pb, min(cross)), max(pb, max(cross))
            for j in range(lo, hi):               # module j turns body j + 1 against body j
                for dq in (-90, -45, -20, 20, 45, 90):
                    q = list(q0); q[j] = q0[j] + dq
                    if not (ref[j][0] <= q[j] <= ref[j][1]): continue
                    cov = covered_heads(parts[x.numbers['part']], m.body_T([math.radians(v) for v in q]), 0.25, 0.01)
                    if not any(c['screw'] == x.numbers['screw'] for c in cov): free.append((j, dq))
            line += ' CROSS-BODY; free of it with joint (index, deg off the reference): %s' % (free[:4] if free else 'never in the tried poses')
        print(line[:330])
print('--- (g) reference angles that are not 0 (a joint label can then move the pose)')
import json as _j
corpus = _j.load(open('/tmp/exo652/src/arms/corpus.json'))
for e in corpus['arms']:
    p = '/tmp/exo652/src/scores/gen-v0__criteria-v0/dumps/%s.plan.json' % e['key']
    if not os.path.isfile(p): continue
    d = load_json(p)
    if not d.get('modules'): continue
    arm = arm_of(d, e['key'])
    if arm.model is None: continue
    refs = [round(sweep_interval(arm.urdf.joints[mm_['joint']])[2], 2) for mm_ in arm.model.mods]
    if any(refs): print('   ', e['key'], refs)
