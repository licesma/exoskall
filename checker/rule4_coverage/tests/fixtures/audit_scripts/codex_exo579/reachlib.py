from pathlib import Path
import math, sys, json, random, inspect, textwrap
R = Path('/Users/esteban/repos/exo')
sys.path.insert(0,str(R/'tools'))
import score_arm as s
def workspace(key, change=None):
    dump = json.loads((R/'scores/gen-v0__criteria-v0/dumps'/(key+'.plan.json')).read_text())
    if change: change(dump)
    entry = next(e for e in json.loads((R/'arms/corpus.json').read_text())['arms'] if e['key']==key)
    u = s.Urdf(str(R/entry['urdf']))
    m = s.Model(dump,u,entry)
    return s.Workspace(m,u,entry,s.rule3(dump,m,u))
# Execute verbatim the coverage-specific part of the scorer, omitting its independent
# position, configuration and task diagnostics. Expose query for collecting nested prefixes.
def query(ws,seed, ndev=None):
    src = textwrap.dedent(inspect.getsource(s.Workspace.run))
    sub=src[src.index('    # device samples'):src.index('    # C_conf and C_pose')]
    ns=dict(vars(s),C_SEED=seed,C_DEVICE_SAMPLES=s.C_DEVICE_SAMPLES if ndev is None else ndev)
    exec('def prepare(self, with_collisions=True):\n'+sub+'    return pose_reached, nearest, dev\n',ns)
    return ns['prepare'](ws)
def draw(ws,rnd):
    return [rnd.uniform(a,b) for a,b in ws.robot_iv]
