"""Count baseline provenance and test the xArm 6 representation with identical geometry."""
import collections, json, pathlib, sys
root=pathlib.Path('/Users/esteban/repos/exo')
sys.path.insert(0,str(root/'tools'))
import score_arm as s
v0=root/'scores/gen-v0__criteria-v0'
v1=root/'scores/gen-v0__criteria-v1'
entries={v['key']: v for v in json.loads((root/'arms/corpus.json').read_text())['arms']}
groups=collections.defaultdict(list)
for k,e in entries.items():
    if not e['headline']: continue
    c=json.loads((v1/f'{k}.json').read_text())
    groups[c['seed_rule_applied'],c['solve']['stopped_by_budget']].append(c)
    assert all(l['status']=='planned' for l in c['rules']['1']['links'])
    assert c['rules']['1']['links_planned']==c['rules']['1']['links_needed']
    for lim in c['rules']['3']['3a']['joints']:
        if c['rules']['3']['pass'] and 'no stop' in lim['why']:
            j=next(x for x in e['joints'] if x['name']==lim['joint'])
            print('3a checks',k,lim['joint'],j['type'],j.get('lower'),j.get('upper'))
for (seed,budget),cs in groups.items():
    print('SEED, BUDGET, N, R3a, R4, R5',seed,budget,len(cs),*[sum(c['rules'][k]['pass'] for c in cs) for k in '345'])
key='xarm6'; e=entries[key]
d=json.loads((v0/'dumps'/f'{key}.plan.json').read_text())
u=s.Urdf(str(root/e['urdf']))
def test():
    m=s.Model(d,u,e)
    v=s.rule5(d,m)
    print('R5',v['pass'],v['links'][-1]['web_min'])
test()
d['links'][-1]['attach']='edge'
pathlib.Path('relabeled-xarm6.json').write_text(json.dumps(d))
test()
