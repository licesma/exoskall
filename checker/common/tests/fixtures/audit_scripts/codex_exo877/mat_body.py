"""Base: gen-v2 YAM. Replace only the end mount outline and matching pieces by a square; preserve mount z=[8.0, 27.747070312499996] mm.
First square sits wholly over a rotor screw counterbore. The next square has area 1.44 mm2 on
uncut pad material, once at a mesh sector seam, once away from it. Last case splits the
same square at the same location into equal rectangles without changing its material.
"""
import os
import subprocess
import math
import pathlib
import sys
sys.dont_write_bytecode = True
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from checker.common.material import stacked_contact
from checker.common.testing import arm_of, stored_dump
from checker.rule1_builds import check

def run(name, r, deg, side, split, expected):
    d = stored_dump('yam', 'gen-v2')
    end = d['end_link']
    m = end['mount']
    a = math.radians(deg)
    cx, cy = r*math.cos(a), r*math.sin(a)
    h = side/2
    def rect(lo,hi):
        return [[cx+lo,cy-h],[cx+hi,cy-h],[cx+hi,cy+h],[cx+lo,cy+h]]
    m.update(outline_xy=rect(-h,h),pieces_xy=[rect(-h,0),rect(0,h)] if split else [rect(-h,h)])
    if 'brep' in sys.argv:
        sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/'solids'))
        from exosolid.parts import build_end_link
        solids = build_end_link(d,end).shape.solids()
        print(name,'BRep solids',len(solids),'mm3', [round(float(p.volume),4) for p in solids], flush=True)
        return
    arm=arm_of(d)
    result=check(arm)
    pp=arm.model.link_parts[id(end)]
    pad=next(p for p in pp if p.role=='pad')
    mount=next(p for p in pp if p.role=='mount')
    common=stacked_contact(pad.prims,mount.prims)[1]
    pair=max(stacked_contact([p],[q])[1] for p in pad.prims for q in mount.prims)
    print(name,'area %.6f mm2, max single intersection %.6f mm2'%(common,pair),result.verdict,result.codes,'expected',expected)
if __name__ == '__main__':
    run('over empty rotor counterbore',11,0,1.9,False,'FAIL R1 link not one connected body (zero pad material)')
    run('pad area across proxy seam',18,0,1.2,False,'PASS []')
    run('uncut square, one piece',18,7.5,1.2,False,'PASS []')
    run('same square, two pieces',18,7.5,1.2,True,'PASS []')
    if 'brep' not in sys.argv:
        root = pathlib.Path(__file__).resolve().parents[1]
        tmp = str(root/'_review/mat_tmp')
        env = dict(os.environ, TMPDIR=tmp, XDG_CACHE_HOME=tmp, MPLCONFIGDIR=tmp, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
        subprocess.run([str(root.parent/'venv/bin/python'),'-B','-I',__file__,'brep'],env=env,check=True)
