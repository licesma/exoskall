"""Unedited stored gen-v2 YAM, gen-v0 Sawyer and gen-v2 Panda. YAM supplies only base/link4;
Sawyer moves three fixed children's collisions to their coincident parents; Panda keeps its
same physical triangles while declaring a link map. Also supply null/broken manifest records.
"""
import sys
sys.dont_write_bytecode = True
import json
import random
import tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from checker.common.testing import stored_arm
from checker.common.robot_models import mesh_dir
from checker.rule3_no_extra_reach.check import check

def rule_summary(arm):
    r = check(arm,r3b_samples=4)
    sw = r.information['3b']
    print('mechanical',r.verdict,[x.code for x in r.reasons],'3b',sw.get('robot_model'),
          r.numbers.get('robot_also_reaches_share'),'samples',sw.get('samples'))

def status(arm):
    rm,source=arm.robot_collision()
    if rm is None:
        return ('UNAVAILABLE',source)
    return ('PARTIAL' if rm.partial else 'COMPLETE',len(rm.links), len(rm._pairs()),
            rm.missing,rm.missing_files,len(rm.disabled))
    
def sawyer():
    a=stored_arm('sawyer')
    b=stored_arm('sawyer')
    names=('right_l1','right_l2','right_l4')
    for p in names:
        ch=b.urdf.links[p+'_2']
        c=ch.find('collision')
        ch.remove(c)
        b.urdf.links[p].append(c)
    r1,_=a.robot_collision()
    r2,_=b.robot_collision()
    rng=random.Random(844)
    qs=[[rng.uniform(-170,170) for j in range(7)] for k in range(12)]
    print('S6 Sawyer shapes per folded body',[len(r1.prims[p]) for p in names],'collisions',
          sum(r1.collides(q) for q in qs),'disagreements/12',sum(r1.collides(q)!=r2.collides(q) for q in qs))

def yam(folder):
    for name in ('base.stl','link4.stl'):
        (folder/name).symlink_to(Path(mesh_dir('yam'))/name)
    a=stored_arm('yam','gen-v2',robot_meshes=str(folder))
    rm,src=a.robot_collision()
    print('S6 YAM',status(a),'witness collision',rm.collides((-77.155,136.863,4.917,13.400,-14.639,-6.728)),'expected 1 pair TRUE')
    rule_summary(a)
    print('missing',status(stored_arm('yam','gen-v2')),'expected UNAVAILABLE')
    (folder/'links.json').write_text('[')
    a=stored_arm('yam','gen-v2',robot_meshes=str(folder))
    print('broken JSON',status(a),'expected UNAVAILABLE')
    rule_summary(a)

def panda(folder):
    source=Path(mesh_dir('franka_panda'))
    for f in source.glob('*.stl'):
        (folder/f.name).symlink_to(f)
    pf=folder/'disabled_pairs.json'
    pf.write_text((source/pf.name).read_text())
    def changed(label,expect):
        a=stored_arm('franka_panda','gen-v2',robot_meshes=str(folder))
        print(label,status(a),'expected',expect)
        rule_summary(a)
    changed('no file map','PARTIAL')
    mapping={'panda_link%d'%i: ['link%d.stl'%i] for i in range(8)}
    (folder/'links.json').write_text(json.dumps(mapping))
    changed('same geometry, file map','PARTIAL (the fixed hand geometry is still absent)')
    mapping['spelling_error']=['typo.stl']
    (folder/'links.json').write_text(json.dumps(mapping))
    changed('unknown map link','UNAVAILABLE')
    (folder/'links.json').unlink()
    pf.write_text('null')
    changed('JSON null disabled-pairs file','UNAVAILABLE')
    
if __name__=='__main__':
    if not sys.argv[1:] or sys.argv[1]=='s6':
        sawyer()
        with tempfile.TemporaryDirectory(dir=ROOT/'_review') as tmp:
            yam(Path(tmp))
    if not sys.argv[1:] or sys.argv[1]=='panda':
        with tempfile.TemporaryDirectory(dir=ROOT/'_review') as tmp:
            panda(Path(tmp))
