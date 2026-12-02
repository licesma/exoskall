"""Gen-v3 SO-101 unedited; no robot meshes or only meshes on two adjacent chain links
(0 testable pairs), selected by command-line. Run only R4 CHEAP or only R3/32.
Compare identical evidence with the rule's decision on the same 90 covered/10 colliding
target outcomes (no search giveups). This final decision probe uses a controlled tally."""
from pathlib import Path
import sys
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parent))
from _env import ROOT
import json,tempfile,shutil,struct
from checker.common.testing import arm_of
from checker.common.robot_models import mesh_dir
from checker.common.robot_collision import chain_links
from checker.rule4_coverage.check import CHEAP, decide
from checker.rule4_coverage.estimate import Tally
from checker.rule4_coverage.targets import Robot,Target
from checker.rule4_coverage.covered import COVERED,COLLIDING,Outcome
def main():
    d=json.loads((ROOT/'scores/gen-v3__criteria-v0__scorer-3/dumps/so101.plan.json').read_text())
    mode=sys.argv[1] if len(sys.argv)>1 else 'partial'
    group=sys.argv[2] if len(sys.argv)>2 else '3'
    with tempfile.TemporaryDirectory() as tmp:
        a=arm_of(d,robot_meshes=tmp if mode=='partial' else None)
        if mode=='partial':
            chain=chain_links(a.urdf,a.entry)
            mesh_path=next(Path(mesh_dir('so101')).glob('*.stl'))
            shutil.copy(mesh_path,Path(tmp)/'p.stl')
            (Path(tmp)/'links.json').write_text(json.dumps({link:['p.stl'] for link in chain[:2]}))
        model,why=a.robot_collision()
        print(mode,why,'pairs',0 if model is None else len(model._pairs()),flush=True)
        if group=='4':
            from checker.rule4_coverage.check import check
            r=check(a,CHEAP);print('R4',r.verdict,r.codes,r.numbers)
            tally=Tally()
            for i in range(100):
                tally.add(Target([],None),Outcome(COVERED if i<90 else COLLIDING,None,None))
            r=decide(a,Robot(a),tally,CHEAP)
            print('same 90 covered 10 colliding controlled tally',r.verdict,r.codes,'expected NOT CHECKED')
        else:
            from checker.rule3_no_extra_reach.check import check
            r=check(a,r3b_samples=32);print('R3',r.verdict,r.codes,r.numbers,r.information.get('3b'))
if __name__=='__main__':main()
