"""Base: gen-v0 Unitree Z1. For the joints between the blocked insert head and its covering part,
enlarge their link stop sectors so the whole free interval is 0.0001 deg wide, centred on the
same reference angle. The stators, heads and original covering part keep their geometry.
"""
import math
import pathlib
import sys
sys.dont_write_bytecode = True
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]))
from checker.common.testing import arm_of, stored_dump
from checker.common.module import DOC_JOINT_STOP_BLOCK
from checker.rule5_printable import check
from checker.rule5_printable.parts import Poses, printed_parts, pose
from checker.rule5_printable.screw_heads import screws,solids_on
from checker.rule5_printable.check import FLUSH_TOL_MM
from checker.common.module import M3_HEAD_R
from itertools import product
d=stored_dump('unitree_z1')
arm=arm_of(d)
model=arm.model
parts=printed_parts(model)
target=next(p for p in parts if p.name=='link_45')
base=check(arm)
orig=base.information['parts'][target.name]['heads_freed_by_turning'][0]
head=orig['screw']
obstacle=orig['under'][0]
print('base',base.verdict,orig, flush=True)
other=next(p for p in model.parts if p.name==obstacle)
indices=list(range(min(target.body,other.body),max(target.body,other.body)))
poses=Poses(model,arm.stops())
width=0.0001
for k in indices:
    link=next(l for l in d['links'] if model.link_module(l)[0]==k)
    sb=link['stop_block']
    if not sb:
        raise ValueError('cannot narrow a missing stop')
    sign=model.axis_sign[k]
    sb['centre_deg']=DOC_JOINT_STOP_BLOCK['centre_deg']-sign*(poses.reference_deg[k]-180.0)
    sb['half_deg']=(360.0-width-2*DOC_JOINT_STOP_BLOCK['half_deg'])/2
arm=arm_of(d)
r=check(arm)
poses=Poses(arm.model,arm.stops())
print('modified R5',r.verdict,r.codes,'expected FAIL R5 plate or wall on a screw head')
print('reported freeing angles',r.information['parts'][target.name]['heads_freed_by_turning'])
p=next(p for p in printed_parts(arm.model) if p.name==target.name)
s=next(s for s in screws(p,FLUSH_TOL_MM) if s.name==head)
values=[]
for k in indices:
    row=arm.stops()[k]
    print('joint',k+1,'held',row['held_travel_deg'],'sampled range', [min(poses.swept(k,5)),max(poses.swept(k,5))])
    lo,hi=row['held_travel_deg']
    values.append([lo,(lo+hi)/2,hi])
count=hit=0
for vals in product(*values):
    angles=list(poses.reference_deg)
    for k,val in zip(indices,vals):
        angles[k]=val
    covers=solids_on(p,s,M3_HEAD_R,pose(arm.model,angles),FLUSH_TOL_MM)
    count+=1
    hit+=obstacle in [q.name for q in covers]
print('physical box corners, midpoints, and face centres with this obstacle',hit,'of',count)
# Bound the displacement of every obstacle material point relative to the screw frame over
# the whole physical box. The chain length plus endpoint radii bounds its distance to any
# intervening axis at every pose, and arc length bounds the displacement from a joint turn.
from checker.common.transforms import norm,sub
from checker.common.model import envelope_parts
other=next(q for q in arm.model.parts if q.name==obstacle)
pts=arm.model.points
L=sum(norm(sub(x,y)) for x,y in zip(pts[:-1],pts[1:]))+max(norm(sub(other.c,x)) for x in pts)+other.r
bound=sum(math.radians(max(abs(v-poses.reference_deg[k]) for v in vals))*L for k,vals in zip(indices,values))
margin=0.01
T=poses.reference
lo,hi=s.head_z
probe=s.cylinder(M3_HEAD_R-margin,lo+margin,hi-margin)
deep=bool(envelope_parts(arm.model,probe,T[p.body],T,only=[other]))
print('RAN conservative maximum motion from reference mm',bound,'intersects head shrunk',margin,'mm',deep,'continuous obstruction proven',deep and bound < margin)
