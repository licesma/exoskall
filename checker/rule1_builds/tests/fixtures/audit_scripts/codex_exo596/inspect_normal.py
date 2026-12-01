from bench import *
from math import dist,degrees,acos
for path in (src/'results').glob('*.pkl'):
    if path.stat().st_size < 200:continue
    pp=pickle.load(open(path,'rb'))
    for L in pp['links']:
        if not L['route']:continue
        r=L['route']
        for a,b in zip(r['path'],r['path'][1:]):
            ea=a[2] if a[0]=='line' else a[3]
            pa=b[1]
            da,na=s._seg_frame(a,ea);db,nb=s._seg_frame(b,pa)
            if abs(g.dot(da,db))<.99:continue
            mis=degrees(acos(min(1,abs(g.dot(na,nb)))))
            if mis>2:print(path.stem,L['name'],a[0],b[0],round(mis,4),'vertical',round(da[2],3),round(db[2],3))
