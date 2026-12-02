"""Base gen-v0 YAM. Stand-ins isolate aggregation. Also change only planner to a
string in stored YAM, and inject legal/invalid rule-id assignments and an absent result."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from _env import ROOT
from types import SimpleNamespace as NS
from checker import run, parity
from checker.common.results import *
from checker.common.testing import stored_arm
a = stored_arm('yam')
def result(k,v=PASS):
    return RuleResult(k,'test',v,[Reason('planted','planted')] if v in (FAIL,NOT_CHECKED) else [])
def packages(values):
    return [NS(RULE=i,TITLE='test',check=lambda a,r=r:r) for i,r in enumerate(values,1)]
base = [result(i) for i in range(1,6)]
for label,objs,selected,expected in [('all',base,[1,2,3,4,5],REPRODUCED),('subset',base,[1,2,5],NOT_JUDGED),
   ('fail',base[:2]+[result(3,FAIL)]+base[3:],[1,2,3,5],FAILED),
   ('stub',[result(1,NOT_IMPLEMENTED)]+base[1:],range(1,6),NOT_JUDGED),
   ('bad_result',[None]+base[1:],range(1,6),'ERROR'),
   ('swapped_id',[base[1],base[0]]+base[2:],range(1,6),'ERROR')]:
    try:
        card=run.check_arm(a,rule_numbers=selected,rules=packages(objs))
        print(label,card['verdict'],card['not_judged'],'expected',expected)
    except Exception as e:
        print(label,type(e).__name__,str(e),'expected',expected)
def boom(arm):
    raise ValueError('planted')
pkgs=packages(base)
pkgs[1].check=boom
print('raises',run.check_arm(a,rules=pkgs)['verdict'],'expected ERROR')
a.dump['planner']='string'
try:
    print(run.check_arm(a,rule_numbers=[]))
except Exception as e:
    print('bad planner on stored dump',type(e).__name__,str(e),'expected structured input error')
for label, rows in [('failed-first',(result(1,FAIL),)+tuple(base[1:])),
                    ('uncertain-first',(result(1,NOT_CHECKED),)+tuple(base[1:]))]:
    print('arm_verdict(iterator)',label,arm_verdict(iter(rows)),'expected',arm_verdict(rows))
print('parity strict empty selection exit', parity.main(['--sets','no_such_set','--strict']))
print('parity not implemented',parity.compare(pkgs[0],result(1,NOT_IMPLEMENTED),{},{}),'expected unjudged')
for no,verdict,why in [(1,'maybe',[]),(1,'fail',[]),(6,'pass',[])]:
    try:
        RuleResult(no,'invalid',verdict,why)
        print('malformed constructor',no,verdict,'accepted, expected ValueError')
    except ValueError as e:
        print('malformed constructor',no,verdict,type(e).__name__,'expected ValueError')
