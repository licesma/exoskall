"""Run Fable's planted-fault scripts (/tmp/exo580/work/fp_run1..7.py) against scorer-3 (tools/),
recording every edited dump they build and what scorer-3 says of it, so each fault can become a
patch fixture against the committed gen-v0 dump."""
import copy
import inspect
import io
import json
import sys
import types
from contextlib import redirect_stdout

REPO = '/Users/esteban/repos/exo'
src = open('/tmp/exo580/work/fp.py').read()
src = src.replace("sys.path.insert(0, '/tmp/exo580/head')", "sys.path.insert(0, '%s/tools')" % REPO)
src = src.replace("'/tmp/exo580/dumps/%s.plan.json' % arm",
                  "'%s/scores/gen-v0__criteria-v0/dumps/%%s.plan.json' %% arm" % REPO)
fp = types.ModuleType('fp')
fp.__file__ = '/tmp/exo580/work/fp.py'
exec(compile(src, 'fp.py', 'exec'), fp.__dict__)
sys.modules['fp'] = fp
real_quick = fp.quick
RECORDS = []
CUR = {'script': None, 'k': 0}


def quick(dump, entry, urdf_path=None):
    caller = inspect.currentframe().f_back
    tag = caller.f_locals.get('tag')
    CUR['k'] += 1
    r = real_quick(dump, entry, urdf_path)
    RECORDS.append({'script': CUR['script'], 'call': CUR['k'], 'tag': tag, 'arm': entry['key'],
                    'urdf': urdf_path, 'dump': copy.deepcopy(dump),
                    'scorer3': {'R1': r['r1']['pass'], 'R1_codes': r['r1'].get('codes'),
                                'R2_axes': r['r2']['axes']['pass'],
                                'R2_encoder': r['r2']['encoder']['pass'],
                                'R2_end_mount': r['r2']['end_mount']['pass'],
                                'R3a': r['r3a']['pass'], 'R3a_codes': r['r3a']['codes'],
                                'R5': r['r5']['pass'], 'R5_codes': r['r5'].get('codes')}})
    return r


fp.quick = quick
for k in range(1, 8):
    path = '/tmp/exo580/work/fp_run%d.py' % k
    CUR['script'], CUR['k'] = path, 0
    buf = io.StringIO()
    ns = {'__name__': '__main__', '__file__': path}
    try:
        with redirect_stdout(buf):
            exec(compile(open(path).read(), path, 'exec'), ns)
    except Exception as e:
        print('script', path, 'raised', type(e).__name__, e)
    open('/tmp/exo614/fp_run%d.out' % k, 'w').write(buf.getvalue())
    print(path, 'calls', CUR['k'], flush=True)
json.dump(RECORDS, open('/tmp/exo614/fp_records.json', 'w'))
for r in RECORDS:
    print(r['script'].split('/')[-1], r['call'], r['arm'], r['urdf'], (r['tag'] or '')[:60],
          json.dumps(r['scorer3'])[:200])
