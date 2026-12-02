"""Base: round-4 KUKA iiwa14. Three separate edits: set units to metres, rename module 3 to
module 2's label (without changing a frame), or change link_12.b to a nonexistent module.
Rule 1 and the project solid builder's real preflight read the same edited geometry.
"""
import pathlib,sys
sys.dont_write_bytecode = True
root=pathlib.Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root),str(root/'solids')]
from checker.common.testing import arm_of,stored_dump
from checker.rule1_builds import check
from exosolid.dump import preflight,DumpError
for what in ('unchanged','units','duplicate label','unknown link endpoint'):
    d=stored_dump('kuka_iiwa14','round-4')
    if what=='units':
        d['units']='metres and radians'
    elif what=='duplicate label':
        d['modules'][2]['label']=d['modules'][1]['label']
    elif what=='unknown link endpoint':
        d['links'][0]['b']='unknown'
    try:
        preflight(d)
        actual='accepted'
    except DumpError as e:
        actual='refused: '+str(e)
    r=check(arm_of(d))
    print(what, 'R1', r.verdict,r.codes,'builder preflight',actual,'expected','PASS []' if actual=='accepted' else 'FAIL (builder cannot build this dump)')
