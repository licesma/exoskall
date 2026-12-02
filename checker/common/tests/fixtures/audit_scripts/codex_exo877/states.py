"""Round-4 iiwa, no edits except as selected: remove modules/links, remove or replace hash,
set modules[0].joint_stop.r_in to -1, or add 360 degrees to centre_deg alone. The latter
is the identical physical circular sector. Koch and ARX use their archived gen-v0 plans.
One invocation checks R4 alone on one arm or checks the four other rules."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from _env import ROOT
from checker.common.testing import arm_of, stored_dump
from checker.rules import RULES
from checker.rule4_coverage.check import CHEAP
from checker.common.module import module_joint_stop
def make(case):
    if case in ('koch','arx','yam_missing'):
        key = {'koch':'koch_v11','arx':'arx_l5','yam_missing':'yam'}[case]
        d = stored_dump(key)
        if case == 'yam_missing':
            del d['urdf_sha256']
    else:
        d = stored_dump('kuka_iiwa14','round-4')
        if case == 'no_plan':
            d.update(modules=[],links=[])
        elif case == 'mismatch':
            d['urdf_sha256'] = '0'*64
        elif case == 'missing':
            del d['urdf_sha256']
        elif case == 'malformed':
            d['modules'][0]['joint_stop']['r_in'] = -1
        elif case == 'wrapped':
            js = d['modules'][0]['joint_stop']
            js['centre_deg'] += 360
            print('angular extent in degrees',js,'module_joint_stop',module_joint_stop(d['modules'][0])[2])
    return arm_of(d)
def run(case,group):
    a = make(case)
    print('case',case,'identity',a.urdf_identity,'placeholder',a.entry.get('limits_placeholder'),flush=True)
    for pkg in RULES:
        if (group == '4') != (pkg.RULE == 4):
            continue
        result = pkg.check(a,settings=CHEAP) if pkg.RULE==4 else pkg.check(a)
        print('R',pkg.RULE,result.verdict, list(dict.fromkeys(result.codes)), 
              'covered',result.numbers.get('targets_covered'),'of',result.numbers.get('targets'),
              'expected',({'no_plan':['fail']+['not checked']*4,'mismatch':['not checked']*5,
                   'missing':['not checked']*5,'yam_missing':['identity unverified']*5,
                   'malformed':['fail','fail','fail','not checked','unaffected/other printed parts'],
                   'wrapped':['pass']*5}.get(case,['judge applicable features']*5))[pkg.RULE-1], flush=True)
if __name__=='__main__':
    run(sys.argv[1] if len(sys.argv)>1 else 'wrapped',sys.argv[2] if len(sys.argv)>2 else 'other')
