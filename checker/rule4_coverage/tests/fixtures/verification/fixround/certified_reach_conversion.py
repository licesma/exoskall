"""DATA, not a test (EXO-639). Share of give-ups the certified flange reach converts, on every stored arm: the 500 stored
targets (seed 5354), home, exact travel and witness box as the rule builds them; a target the
bound excludes cannot have a witness, so it was a give-up (or already proven)."""
import glob, json, os, random, sys, time
sys.path.insert(0, '/Users/esteban/repos/exo')
from checker.common.arm import load_arm
from checker.rule4_coverage.check import STORED, validate_plan
from checker.rule4_coverage.contacts import Contacts
from checker.rule4_coverage.device import Device
from checker.rule4_coverage.reach import FlangeReach, find_home, travel_from_home, witness_box
from checker.rule4_coverage.targets import Robot
rows = []
for gen in ('gen-v0', 'gen-v2'):
    for d in sorted(glob.glob('/Users/esteban/repos/exo/scores/%s__criteria-v0%s/dumps/*.plan.json' % (gen, '' if gen == 'gen-v0' else '__scorer-3'))):
        key = os.path.basename(d)[:-10]
        arm = load_arm(d)
        card = '/Users/esteban/repos/exo/scores/%s__criteria-v1__scorer-3/%s.json' % (gen, key)
        un = None
        if os.path.isfile(card):
            v1 = json.load(open(card)); r4 = (v1.get('rules') or {}).get('4') or {}
            un = (r4.get('outcomes') or {}).get('unresolved')
        if validate_plan(arm) is not None:
            rows.append((gen, key, 'stopped at step 1', un)); continue
        device, robot = Device(arm), Robot(arm)
        c = Contacts(arm.model, STORED.resolution_mm, STORED.coarse_mm)
        home = find_home(device, robot, c, STORED)
        if home.q is None:
            rows.append((gen, key, 'no free home', un)); continue
        box = witness_box(travel_from_home(device, c, home), robot, home)
        reach = FlangeReach(device, box)
        ts = robot.draw(random.Random(STORED.seed_targets), 500).targets
        old = sum(device.beyond_reach(t.T, 1.0) for t in ts)
        new = sum(reach.excludes(t.T, 1.0, 0.5) is not None for t in ts)
        rows.append((gen, key, 'proven %d (reach sphere alone %d) of %d; ball r %.0f mm, angle %.0f deg' % (new, old, len(ts), reach.radius_mm, reach.angle_rad * 57.2958), un))
        print(rows[-1], flush=True)
print(json.dumps(rows))
