import sys; sys.path.insert(0, "/tmp/exo646/scratch")
import os, tempfile, shutil
from h import *
from checker.common.arm import load_arm

print('--- frames')
d = stored_dump('yam'); m = module(d, 'A3')
m['R'] = [[-row[0], row[1], row[2]] for row in m['R']]            # x column negated: a reflection
for L in d['links']:
    if L['name'] == 'link_34':
        L['frame_a']['R'] = [list(r) for r in m['R']]
both('module A3 frame reflected (x column negated), link_34 frame_a with it', d)
d = stored_dump('yam'); P = link(d, 'link_56')['plate']
Rz = rod((0.0, 0.0, 1.0), math.radians(20.0))
PR = tuple(tuple(r) for r in P['R'])
# rotate the plate frame 20 deg about its own z: new R = R * Rz
newR = [[sum(PR[i][k] * Rz[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
P['R'] = newR
both('link_56 plate frame turned 20 deg about the module axis (outline with it)', d)
d = stored_dump('yam'); P = link(d, 'link_56')['plate']; PR = tuple(tuple(r) for r in P['R'])
Rz = rod((0.0, 0.0, 1.0), math.radians(90.0)); P['R'] = [[sum(PR[i][k] * Rz[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
both('link_56 plate frame turned 90 deg about the module axis', d)
d = stored_dump('yam'); P = link(d, 'link_56')['plate']; P['R'] = [[v * 1.0005 for v in row] for row in P['R']]
show('link_56 plate frame scaled by 1.0005', d)
d = stored_dump('yam'); P = link(d, 'link_56')['plate']; P['z'] = [P['z'][1], P['z'][0]]
show('link_56 plate z written [top, bottom] (same slab)', d)
d = stored_dump('yam'); P = link(d, 'link_56')['pad']; P['z'] = [P['z'][1], P['z'][0]]
show('link_56 pad z written [8, 0] (same slab)', d)

print('--- run records')
d = stored_dump('yam'); del d['links']
r = show('modules but no link list', d); print('      provenance:', r.information['provenance']['label'], 'counts_in_headline', r.information['provenance']['counts_in_headline'])
d = stored_dump('yam'); d['status'] = 'running'
r = show('status running with a whole plan', d); print('      provenance:', r.information['provenance']['label'])
d = stored_dump('yam'); d['failures'] = [{'kind': 'crash', 'where': 'somewhere'}]
show('a crash record without a message', d)
d = stored_dump('yam'); d['failures'] = [{'kind': 'crash', 'where': 'planted', 'message': 'claimed crash'}]
show('status complete, solve.crashes empty, a crash record in the failure list', d)
d = stored_dump('yam'); d['seed'] = {'crash_without_seed': None, 'events': []}; d['failures'] = [{'kind': 'crash', 'where': 'first module seed', 'message': 'x'}]
show('seed record emptied, the seed crash record left in failures', d)
d = stored_dump('yam'); d['module'] = None
show('no module record', d)
d = stored_dump('yam'); d['solve'] = None; d['seed'] = None; d['failures'] = None
r = show('solve, seed, failures all None', d); print('      provenance:', r.information['provenance']['label'])

print('--- a run record beside the dump (load_arm)')
tmp = tempfile.mkdtemp(prefix='exo646_run_')
def with_run(tag, d, run):
    p = os.path.join(tmp, 'yam.plan.json')
    json.dump(d, open(p, 'w')); json.dump(run, open(os.path.join(tmp, 'yam.run.json'), 'w'))
    r = check(load_arm(p))
    print('%-58s %s %s provenance %r' % (tag, r.verdict.upper(), sorted(set(r.codes)), r.information['provenance']['label']))
d = stored_dump('yam')
with_run('complete dump, run.json killed_at_s 5400', d, {'returncode': -9, 'killed_at_s': 5400.0})
d = stored_dump('yam'); d['status'] = 'partial'; d['solve'].pop('stopped_by_budget'); d['solve']['combos_tried'] = 1
with_run('mid-run partial dump, run.json returncode -9 (not the hard limit)', d, {'returncode': -9, 'killed_at_s': None})
with_run('same, returncode 1', d, {'returncode': 1, 'killed_at_s': None})
shutil.rmtree(tmp)

print('--- malformed')
d = stored_dump('yam'); del link(d, 'link_34')['centre_line']
show('link_34 planned, no centre_line key', d)
d = stored_dump('yam'); link(d, 'link_34')['plate'] = None
show('link_34 planned, plate None', d)
d = stored_dump('yam'); del link(d, 'link_34')['name']
show('link_34 without a name', d)
d = stored_dump('yam'); link(d, 'link_34')['centre_line'][0]['n0'] = [0.0, 0.0, 0.0]
show('link_34 first normal zero', d)
d = stored_dump('yam'); link(d, 'link_34')['centre_line'][0]['type'] = 'spline'
show('link_34 segment type spline', d)
