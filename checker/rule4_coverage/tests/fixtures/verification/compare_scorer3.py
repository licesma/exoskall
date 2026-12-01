"""DATA, not a test (it imports scorer-3 from tools/). How rule 4's port was checked (EXO-639):
scorer-3's own Workspace.pose_test against the checker's Judge, target by target, on the same
small settings (the logs beside this file hold the results: 0 differences).

    python3 -I compare_scorer3.py ARM GEN N DEVICE_SAMPLES [inject|exact] [MESH_DIR]

inject: the checker is given scorer-3's sampled travel intervals (isolates the port);
exact: the checker's own exact travel (shows what the fix changes)."""
import importlib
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
from checker.rule4_coverage import estimate as E  # noqa: E402
from checker.rule4_coverage.contacts import Contacts  # noqa: E402
from checker.rule4_coverage.device import Device, Interval  # noqa: E402
from checker.rule4_coverage.reach import Travel, valid_home  # noqa: E402
from checker.rule4_coverage.targets import RobotTargets  # noqa: E402
C = importlib.import_module('checker.rule4_coverage.check')

key, gen, N, NDEV = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
mode = sys.argv[5] if len(sys.argv) > 5 else 'inject'
mesh = sys.argv[6] if len(sys.argv) > 6 else None

# ---- scorer-3, its own run() main loop without the information lines ----
S.C_POSE_SAMPLES, S.C_POSE_MAX, S.C_DEVICE_SAMPLES = N, N, NDEV
arm = stored_arm(key, gen, robot_meshes=mesh)
dump = stored_dump(key, gen)
u = S.Urdf(arm.urdf_path)
m = S.Model(dump, u, arm.entry)
rob = S.robot_model(u, arm.entry, mesh)[0]
ws = S.Workspace(m, u, arm.entry, S.rule3(dump, m, u), robot=rob)
t0 = time.time()
ws.home = ws.clamp([0.0] * ws.n)
ws.home_ok = ws.free_at(ws.home)
ws.nodes = [ws.home]
print('scorer-3 home', ws.home, 'free', ws.home_ok)
s3 = []
if ws.home_ok:
    ws.stop_iv = list(ws.dev_iv)
    ws.dev_iv, narrowed = ws.reach_from_home()
    ws.reach_done = True
    ws.prepare()
    trng, rng = random.Random(S.C_SEED + 2), random.Random(S.C_SEED + 4)
    batch, rej, _d = ws.draw_targets(trng, S.C_POSE_SAMPLES)
    for qd, T, _ax in batch:
        s3.append((qd, ws.pose_test(qd, T, True, rng)['status']))
    print('scorer-3 travel', [(x['joint'], x['reach_deg']) for x in narrowed])
print('scorer-3 %.1f s' % (time.time() - t0))

# ---- the checker ----
st = C.STORED._replace(batch=N, max_targets=N, device_samples=NDEV)
if mode == 'inject' and ws.home_ok:
    ivs = [Interval(iv[0], iv[1], iv[2]) for iv in ws.dev_iv]
    E.travel_from_home = lambda device, contacts, home: Travel(ivs, [])
t0 = time.time()
device = Device(arm)
targets = RobotTargets(arm)
home = valid_home(device, targets.limits)
contacts = Contacts(arm.model, st.path_step_deg, st.reach_step_deg, st.reach_resolution_mm)
print('checker home', home.q, home.moved, 'met', contacts.at(home.q))
mine = []
if contacts.at(home.q) is None:
    cov = E.coverage(device, targets, contacts, home, st, C.RULE4_PASS)
    mine = [(t.q, o.status, o.lost_to) for t, o in zip(cov.tally.targets, cov.tally.outcomes)]
    print('checker travel', [(x['joint'], x['reach_deg']) for x in cov.travel.cuts])
print('checker %.1f s' % (time.time() - t0))
same_q = all(max(abs(a - b) for a, b in zip(x[0], y[0])) == 0.0 for x, y in zip(s3, mine))
diff = [(i, x[1], y[1], y[2]) for i, (x, y) in enumerate(zip(s3, mine)) if x[1] != y[1]]
cnt3 = dict((k, sum(1 for x in s3 if x[1] == k)) for k in E.OUTCOMES)
cntm = dict((k, sum(1 for x in mine if x[1] == k)) for k in E.OUTCOMES)
print(json.dumps({'arm': key, 'gen': gen, 'mode': mode, 'targets': [len(s3), len(mine)],
                  'same_targets': same_q, 'scorer3': cnt3, 'checker': cntm,
                  'differences': diff}))
