"""parity.py's loop for rule 2 only (checker.rules is broken by another builder's edit)."""
import json, os, sys, types
REPO = '/Users/esteban/repos/exo'
sys.path.insert(0, REPO)
# stub checker.rules so parity imports without the other rule packages
import checker
stub = types.ModuleType('checker.rules'); stub.RULES = (); sys.modules['checker.rules'] = stub
from checker import parity
from checker.common.arm import load_arm
import checker.rule2_matches_robot as R2
details = '--details' in sys.argv
cells = {}
for gen, (d1, d0) in sorted(parity.card_sets().items()):
    for f in sorted(os.listdir(d1)):
        if not f.endswith('.json'):
            continue
        key = f[:-5]
        v1 = json.load(open(os.path.join(d1, f)))
        if v1.get('scorer_failed') or 'rules' not in v1:
            print(gen, key, 'scorer failure / not a card'); continue
        p0 = os.path.join(d0, f); v0 = json.load(open(p0)) if os.path.isfile(p0) else {}
        dp = parity.dump_path(gen, key)
        arm = load_arm(dp, key=key, robot_meshes=False)
        why = parity.dump_matches_card(arm.dump, v1)
        if why:
            print(gen, key, 'dump is not the one scored', why); continue
        cell, diffs = parity.compare(R2, R2.check(arm), v0, v1)
        cells[cell] = cells.get(cell, 0) + 1
        print('%s %-20s %s' % (gen, key, cell))
        if details:
            for x in diffs:
                print('    ', x)
print(cells)
