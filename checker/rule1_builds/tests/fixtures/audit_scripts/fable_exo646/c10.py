import sys; sys.path.insert(0, "/tmp/exo646/scratch")
import os, tempfile, shutil, subprocess
from h import *

print('--- fine arms that must pass')
d = stored_dump('yam')
for sg in link(d, 'link_45')['centre_line']:
    sg['n0'] = [-v for v in sg['n0']]; sg['n1'] = [-v for v in sg['n1']]
show('link_45 every planner normal written with the opposite sign (same section)', d)
d = stored_dump('yam'); sg = link(d, 'link_45')['centre_line'][2]
sg['n0'] = [-v for v in sg['n0']]; sg['n1'] = [-v for v in sg['n1']]
show('link_45 last straight only: normal with the opposite sign', d)
d = stored_dump('yam'); cl = link(d, 'link_23')['centre_line']; sg = cl[0]
mid = list(mul(add(tuple(sg['p0']), tuple(sg['p1'])), 0.5))
cl[0:1] = [dict(sg, p1=mid), dict(sg, p0=mid)]
show('link_23 straight written as two collinear straights', d)
d = stored_dump('yam'); cl = link(d, 'link_23')['centre_line']; sg = cl[0]
cl.append(dict(sg, p0=list(sg['p1']), p1=list(sg['p1'])))
show('link_23 with a zero-length straight after its end', d)
d = stored_dump('yam'); P = link(d, 'link_34')['plate']
P['R'] = [[-row[0], -row[1], row[2]] for row in P['R']]; P['outline_xy'] = [[-x, -y] for x, y in P['outline_xy']]
if P.get('outline'):
    P['outline'] = None
show('link_34 plate frame turned 180 deg about its z, outline turned back (same solid)', d)
d = stored_dump('yam'); d.pop('urdf_sha256')
show('dump without urdf_sha256', d)
d = stored_dump('yam')
for m in d['modules']:
    m['label'] = 'J' + m['label'][1:]
show('modules relabelled J1..J6 (links keep a, b = A1..A6)', d)

print('--- stop blocks')
d = stored_dump('yam'); link(d, 'link_34')['stop_block'] = None
both('link_34 without a stop block', d)
d = stored_dump('yam', 'gen-v2'); d['end_link']['stop_block']['z'] = [-3.6, -1.0]
both('gen-v2 end link stop block 1 mm below its pad', d, 'yam', 'gen-v2')

print('--- run.py on a directory with one malformed dump')
tmp = tempfile.mkdtemp(prefix='exo646_dumps_')
d = stored_dump('yam'); link(d, 'link_34')['plate'] = None
json.dump(d, open(os.path.join(tmp, 'yam.plan.json'), 'w'))
json.dump(stored_dump('so101'), open(os.path.join(tmp, 'so101.plan.json'), 'w'))
p = subprocess.run([sys.executable, '-I', '/tmp/exo646/src/checker/run.py', '--dumps', tmp, '--rules', '1'],
                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True,
                   env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'))
print('  exit code', p.returncode); print('  ' + '\n  '.join(p.stdout.strip().splitlines()[-6:]))
d = stored_dump('yam'); del link(d, 'link_34')['centre_line']
json.dump(d, open(os.path.join(tmp, 'yam.plan.json'), 'w'))
p = subprocess.run([sys.executable, '-I', '/tmp/exo646/src/checker/run.py', '--dumps', tmp, '--rules', '1'],
                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True,
                   env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'))
print('  exit code', p.returncode); print('  ' + '\n  '.join(p.stdout.strip().splitlines()[-5:]))
shutil.rmtree(tmp)
