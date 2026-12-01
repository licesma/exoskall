"""EXO-580 false-pass experiments on rules 1, 2, 3a, 5 (fast rules). Scratch only."""
import sys, json, copy, math
sys.path.insert(0, '/tmp/exo580/head')
import score_arm as S
REPO = '/Users/esteban/repos/exo'
corpus = json.load(open(REPO + '/arms/corpus.json'))

def load(arm):
    entry = [e for e in corpus['arms'] if e['key'] == arm][0]
    dump = json.load(open('/tmp/exo580/dumps/%s.plan.json' % arm))
    return entry, dump

def quick(dump, entry, urdf_path=None):
    urdf = S.Urdf(urdf_path or (REPO + '/' + entry['urdf']))
    d = copy.deepcopy(dump)
    d.setdefault('arm_joints', list(entry['arm_joints']))
    model = S.Model(d, urdf, entry)
    r1 = S.rule1(d, model, None)
    r2 = S.rule2(d, model, urdf, entry)
    r3 = S.rule3(d, model, urdf)
    r3a = S.rule3a(r3)
    r5 = S.rule5(d, model)
    return dict(model=model, urdf=urdf, r1=r1, r2=r2, r3=r3, r3a=r3a, r5=r5, dump=d)

def brief(res):
    return 'R1 %s | R2 axes %s enc %s | R3(v0) %s | R3a %s | R5 %s' % (
        res['r1']['pass'], res['r2']['axes']['pass'], res['r2']['encoder']['pass'],
        res['r3']['pass'], res['r3a']['pass'], res['r5']['pass'])

def link(d, name):
    return [L for L in d['links'] if L['name'] == name][0]

def mod(d, lab):
    return [m for m in d['modules'] if m['label'] == lab][0]

def home_hits(model, urdf, names):
    iv = [S.sweep_interval(urdf.joints[jn]) for jn in names]
    ref = [math.radians(v[2]) for v in iv]
    Ts = model.body_T(ref)
    out = []
    n = model.n
    for i in range(n + 1):
        for j in range(i + 1, n + 1):
            for pa, pb, hit in model.pair_hits(i, j, Ts):
                out.append(' x '.join(sorted((pa.name, pb.name))))
    return sorted(set(out))
