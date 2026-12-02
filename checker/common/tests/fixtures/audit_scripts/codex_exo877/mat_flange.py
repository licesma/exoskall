"""Base: stored round-4 KUKA iiwa14. Edit only its four M6 insert-bore radii, 4.05 to 0.01 mm.
Default runs R1/2/3/5. Pass 4 to run R4 alone, with CHEAP settings.
"""
import pathlib
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from checker.common.robot_models import mesh_dir
from checker.common.testing import arm_of, stored_dump

def arm():
    d = stored_dump('kuka_iiwa14', 'round-4')
    for h in d['end_link']['mount']['holes']:
        assert h['r'] == 4.05
        h['r'] = 0.01
    return arm_of(d, robot_meshes=mesh_dir(d["arm"]))

if __name__ == '__main__':
    a = arm()
    print('4 M6 insert holes, expected nominal bore diameter 8.10 mm, actual diameter 0.02 mm', flush=True)
    if sys.argv[1:] == ['4']:
        from checker.rule4_coverage.check import check, CHEAP
        res = check(a, settings=CHEAP)
        print('R4',res.verdict,res.codes,res.numbers, 'expected unchanged coverage')
    else:
        from checker.rule1_builds import check as r1
        from checker.rule2_matches_robot import check as r2
        from checker.rule3_no_extra_reach import check as r3
        from checker.rule5_printable import check as r5
        for rid, rule in [(1, r1),(2,r2),(3,r3),(5,r5)]:
            res = rule(a)
            print(f'R{rid}', res.verdict,res.codes,'expected', 'FAIL, flange bore incompatible with M6 insert' if rid==2 else 'PASS, unchanged criteria', flush=True)
