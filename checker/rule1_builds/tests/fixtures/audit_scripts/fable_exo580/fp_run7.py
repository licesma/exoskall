import sys, json, copy, math
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
e, base = fp.load('yam')
# G1: a link silently missing from the dump (no failure recorded)
d = copy.deepcopy(base)
d['links'] = [L for L in d['links'] if L['name'] != 'link_34']
r = fp.quick(d, e)
print('G1 link_34 absent from the dump, no failure recorded:', fp.brief(r), '| links planned %d of %d needed' % (r['r1']['links_planned'], r['r1']['links_needed']), '| R1 reasons', r['r1']['reasons'])
print('    3a rows:', [(j['module'], j['passes']) for j in r['r3a']['joints']])
# G2: status says planned but the failure list is emptied (crash and budget records dropped) on a failing arm
e2, d2 = fp.load('franka_panda')
r = fp.quick(d2, e2)
print('G2a panda as dumped:', fp.brief(r), r['r1']['codes'])
d3 = copy.deepcopy(d2); d3['failures'] = []; d3['status'] = 'complete'
r = fp.quick(d3, e2)
print('G2b panda, failure records removed from the dump:', fp.brief(r), r['r1']['codes'])
# G3: end mount echoing the URDF tip frame, no geometry
d = copy.deepcopy(base)
u = S.Urdf(fp.REPO + '/' + e['urdf'])
T = u.link_frame(e['tip_link'], {})
d['end_mount'] = {'joint': 'A6', 'R': [list(x) for x in T[0]], 't': list(T[1])}
r = fp.quick(d, e)
print('G3 end mount = the URDF tip frame written into the dump, no part:', 'end mount pass =', r['r2']['end_mount']['pass'])
# G4: every link's stop removed except engagement... all joints of a 360 deg robot: use ur5e, drop every stop block
e4, d4 = fp.load('ur5e')
r = fp.quick(d4, e4)
print('G4a ur5e as dumped:', fp.brief(r), [(j['module'], j['passes'], j['why'][:40]) for j in r['r3a']['joints']][:2])
d5 = copy.deepcopy(d4)
for L in d5['links']:
    L['stop_block'] = None
r = fp.quick(d5, e4)
print('G4b ur5e with NO stop on any joint (URDF +-360 and +-180):', fp.brief(r), '| 3a', [(j['module'], j['passes']) for j in r['r3a']['joints']])
