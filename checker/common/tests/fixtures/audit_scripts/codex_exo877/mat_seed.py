"""gen-v0 Unitree Z1, replace only seed with {}, keeping the independent adapter crash record."""
import pathlib,sys
sys.dont_write_bytecode = True
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]))
from checker.common.testing import arm_of,stored_dump
from checker.rule1_builds import check
d=stored_dump('unitree_z1')
for name in ('original','no fields'):
    if name=='no fields':
        d['seed']={}
    r=check(arm_of(d))
    print(name,r.verdict,r.codes,'expected FAIL R1 rescued by the adapter seed or at least NOT CHECKED R1 run record missing')
    print('retained adapter evidence', [x for x in d['failures'] if x.get('where')=='first module seed'])
