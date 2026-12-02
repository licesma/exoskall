"""DATA, not a test (it imports scorer-3 from tools/). How rule 4 is compared with scorer-3 target
by target (EXO-639): scorer-3's own Workspace.pose_test and this rule's Covered on the same
targets and small settings.

    python3 -I compare_scorer3.py ARM GEN N DEVICE_SAMPLES [inject|exact] [MESH_DIR]

inject: the checker is given scorer-3's sampled travel intervals; exact: its own exact travel.
It asserts the same number of targets and the same target shapes, prints every outcome that
differs with its explanation where one applies, and exits 1 on a difference it cannot explain.
Explained since the fix round (EXO-639): scorer-3 covered a target with a witness outside the
robot's URDF limits (decision 2: a witness must be a shape the robot can take); the device
sample, hence the IK seeds, differs where the witness box is narrower than the travel (a joint
without a stop: every gen-v0 plan); a move scorer-3 sampled every 5 deg is certified (decision 1).
"""
import json
import os
import random
import sys
import time

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                     *(['..'] * 5)))
sys.path.insert(0, REPO)
sys.path.insert(0, REPO + '/tools')
import score_arm as S  # noqa: E402
from checker.common.testing import stored_arm, stored_dump  # noqa: E402
from checker.rule4_coverage.check import PASS_MARK, STORED  # noqa: E402
from checker.rule4_coverage.contacts import Contacts  # noqa: E402
from checker.rule4_coverage.covered import COVERED, OUTCOMES, Covered  # noqa: E402
from checker.rule4_coverage.device import Device  # noqa: E402
from checker.rule4_coverage.estimate import estimate  # noqa: E402
from checker.rule4_coverage.intervals import Interval  # noqa: E402
from checker.rule4_coverage.reach import (Roadmap, Travel, find_home,  # noqa: E402
                                          travel_from_home, witness_box)
from checker.rule4_coverage.search import WitnessSearch  # noqa: E402
from checker.rule4_coverage.targets import Robot  # noqa: E402

key, gen, N, NDEV = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
mode = sys.argv[5] if len(sys.argv) > 5 else 'inject'
mesh = sys.argv[6] if len(sys.argv) > 6 else None

# ---- scorer-3, its own run() main loop without the information lines ----
S.C_POSE_SAMPLES, S.C_POSE_MAX, S.C_DEVICE_SAMPLES = N, N, NDEV
arm = stored_arm(key, gen, robot_meshes=mesh)
dump = stored_dump(key, gen)
u = S.Urdf(arm.urdf_path)
m = S.Model(dump, u, arm.entry)
ws = S.Workspace(m, u, arm.entry, S.rule3(dump, m, u), robot=S.robot_model(u, arm.entry,
                                                                            mesh)[0])
t0 = time.time()
ws.home = ws.clamp([0.0] * ws.n)
ws.home_ok = ws.free_at(ws.home)
ws.nodes = [ws.home]
s3 = []
if ws.home_ok:
    ws.stop_iv = list(ws.dev_iv)
    ws.dev_iv, narrowed = ws.reach_from_home()
    ws.reach_done = True
    ws.prepare()
    trng, rng = random.Random(S.C_SEED + 2), random.Random(S.C_SEED + 4)
    batch, _rej, _d = ws.draw_targets(trng, S.C_POSE_SAMPLES)
    for qd, T, _ax in batch:
        r = ws.pose_test(qd, T, True, rng)
        s3.append((qd, r['status'], r['q']))
print('scorer-3 %.1f s, home free %s' % (time.time() - t0, ws.home_ok))

# ---- the checker ----
st = STORED._replace(batch=N, max_targets=N, device_samples=NDEV)
t0 = time.time()
device, robot = Device(arm), Robot(arm)
contacts = Contacts(arm.model, st.resolution_mm, st.coarse_mm)
home = find_home(device, robot, contacts, st)
mine = []
if home.q is not None:
    if mode == 'inject' and ws.home_ok:
        travel = Travel([Interval(iv[0], iv[1], iv[2]) for iv in ws.dev_iv], [])
    else:
        travel = travel_from_home(device, contacts, home)
    search = WitnessSearch(device, witness_box(travel, robot, home), robot.in_limits, st)
    roadmap = Roadmap(contacts, home, search.box, st.roadmap_tries)
    tally = estimate(robot, Covered(device, search, contacts, roadmap, travel, st), st,
                     PASS_MARK)
    mine = [(t.q, o.status, o.lost_to) for t, o in zip(tally.targets, tally.outcomes)]
print('checker %.1f s, home %s' % (time.time() - t0, home.source))

assert len(s3) == len(mine), (len(s3), len(mine))
assert all(x[0] == y[0] for x, y in zip(s3, mine)), 'different target shapes'
explained, unexplained = [], []
for i, (x, y) in enumerate(zip(s3, mine)):
    if x[1] == y[1]:
        continue
    why = None
    if x[1] == COVERED and x[2] is not None and not robot.in_limits(x[2]):
        why = 'scorer-3 witness outside the URDF limits'
    elif any(not b.free and (a.free or (b.lo, b.hi) != (a.lo, a.hi))
             for a, b in zip(travel.intervals, search.box)):
        why = 'device sample in the narrower witness box (other IK seeds)'
    (explained if why else unexplained).append((i, x[1], y[1], y[2], why))
count = dict((k, [sum(1 for v in s3 if v[1] == k), sum(1 for v in mine if v[1] == k)])
             for k in OUTCOMES)
print(json.dumps({'arm': key, 'gen': gen, 'mode': mode, 'targets': len(mine),
                  'outcomes_scorer3_checker': count, 'explained': explained,
                  'unexplained': unexplained}))
sys.exit(1 if unexplained else 0)
