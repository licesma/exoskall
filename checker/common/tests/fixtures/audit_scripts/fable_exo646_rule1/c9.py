import sys; sys.path.insert(0, "/tmp/exo646/scratch")
import glob, os, json
from h import *
from checker.common.arm import load_arm
from checker.common.collision import share_material
from checker.rule1_builds import link_body
from checker.rule1_builds.check import CONNECT_OVERLAP_MM

print('--- join margins on every stored plan: the largest overlap at which each join still holds')
STEPS = (0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0)
direct, total, weakest = [], 0, []
sets = [('gen-v0', p) for p in sorted(glob.glob('/tmp/exo646/src/scores/gen-v0__criteria-v0/dumps/*.plan.json'))]
sets += [('gen-v2', p) for p in sorted(glob.glob('/tmp/exo646/src/scores/gen-v2__criteria-v0__scorer-3/dumps/*.plan.json'))]
sets += [('gen-v3', p) for p in sorted(glob.glob('/tmp/exo646/src/scores/gen-v3__criteria-v0__scorer-3/dumps/*.plan.json'))]
rolls = 0
for gen, p in sets:
    try:
        arm = load_arm(p)
    except Exception as e:
        print('  cannot load', gen, os.path.basename(p), e); continue
    if arm.model is None:
        continue
    r = check(arm)
    for L in arm.dump['links']:
        if L.get('status') != 'planned':
            continue
        rolls += sum(1 for sg in L['centre_line'] if sg.get('roll_rad'))
        ia, ib = arm.model.link_module(L)
        if ia is None or ib is None:
            continue
        total += 1
        pad, ribbon, plate = link_body.link_material(L, arm.model, ia)
        best = {}
        for nm, A, Bm in (('pad_ribbon', pad, ribbon), ('ribbon_plate', ribbon, plate), ('pad_plate', pad, plate)):
            ok = 0.0
            for s in STEPS:
                if A and Bm and share_material(A, Bm, s):
                    ok = s
                else:
                    break
            best[nm] = ok
        if best['pad_plate'] >= 0.5:
            direct.append('%s %s %s' % (gen, arm.key, L['name']))
        via = min(best['pad_ribbon'], best['ribbon_plate'])
        weakest.append((max(via, best['pad_plate']), via, gen, arm.key, L['name'], best))
print('  links placed on consecutive modules: %d; segments with a recorded roll: %d' % (total, rolls))
print('  links whose pad and plate share material directly (the ribbon then decides nothing): %d' % len(direct))
print('   ', direct)
from collections import Counter
print('  ribbon path margin (min of pad_ribbon, ribbon_plate) histogram:', sorted(Counter(w[1] for w in weakest).items()))
for w in sorted(weakest)[:12]:
    print('   ', w[2], w[3], w[4], w[5])
