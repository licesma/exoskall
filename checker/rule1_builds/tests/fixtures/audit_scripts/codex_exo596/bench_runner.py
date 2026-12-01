import sys,os,time,json,pickle,hashlib,pathlib
src=pathlib.Path(__file__).resolve().parent
export=src/'export'
sys.path[:0]=[str(export/'tools/_adsk_stub'),str(export/'fusion_scripts/BuildArm')]
import sweepgen as s, armgen as g
def obj(key):
    cp=str(export/'arms/corpus.json')
    return s.spec_from_entry(s.corpus_entry(key,cp),cp,prefix='Y' if key=='yam' else 'A')
def bench():
    key,budget=sys.argv[1],int(sys.argv[2])
    tag=sys.argv[3] if len(sys.argv)>3 else '1'
    prefix=src/'results'/f'{key}-{budget}-{tag}'
    print('start',prefix,flush=True)
    spec=obj(key)
    t=time.process_time()
    p=s.plan_arm(spec,budget_s=budget)
    dt=time.process_time()-t
    d=s.plan_data(p)
    binary=json.dumps(d,sort_keys=True,allow_nan=False)
    pathlib.Path(str(prefix)+'.json').write_text(binary)
    geom={k:p[k] for k in ('slides','signs','combo','spins')}
    r={'key':key,'budget':budget,'cpu':dt,'links':{i['name']:i['refused'] for i in p['links']},'end':p['end_link']['refused'],'coverage':p['coverage']['share'],'search':p['search'],'phash':hashlib.sha256(json.dumps(geom,sort_keys=True).encode()).hexdigest()[:16]}
    pathlib.Path(str(prefix)+'.meta').write_text(json.dumps(r,indent=2))
    import pairgen
    class SerializablePlatePredicate:
        def __init__(self,route): self.args=(route['numbers'],route['R_t'],route['flange'])
        def __reduce__(self): return pairgen.in_plate_fn,self.args
    for row in p['links']:
        route=row.get('route')
        if route and route.get('in_plate'):
            route['in_plate']=SerializablePlatePredicate(route)
    with open(str(prefix)+'.pkl','wb') as f: pickle.dump(p,f)
    print(key,budget,round(dt,1),r['links'],r['end'],r['coverage'],r['phash'],r['search']['taken_from'],r['search']['taken_k'],r['search']['phase_cpu_s'],flush=True)
if __name__=='__main__': bench()
