import math
from checker.common.testing import stored_dump, arm_of
from checker.common.transforms import norm,add,sub,mul,unit
from checker.common.ribbon import arc_info
from checker.rule1_builds.check import check
from checker.rule1_builds.link_body import material_joins
def one(case,gen='gen-v0'):
 d=stored_dump('yam',gen); L=d['links']; E=d.get('end_link')
 if case=='looseRibbon':
  for k in ('p0','p1'): L[0]['centre_line'][0][k][2]+=1000
 if case=='noPlate': L[1]['plate']['outline_xy']=[[-1,-1],[1,-1],[1,1],[-1,1]]
 if case=='endUnder': E['mount']['z']=[-30,-20]
 if case=='endBore' or case=='endPoint':
  xy=[[-1,-1],[1,-1],[1,1],[-1,1]] if case=='endBore' else [[1,1]]
  E['mount'].update(outline_xy=xy,pieces_xy=[xy])
 if case=='endOverhang':
  # keep physical support on annulus, extend beyond pad instead of balancing near central bore
  xy=[[14,-4],[27,-4],[27,4],[14,4]]
  E['mount'].update(outline_xy=xy,pieces_xy=[xy])
 if case=='endOverhangFull':
  m=E['mount']; m['outline_xy']=[[x*1.05,y*1.05] for x,y in m['outline_xy']]
  m['pieces_xy']=[[[x*1.05,y*1.05] for x,y in pc] for pc in m['pieces_xy']]
 if case=='split':
  s=L[4]['centre_line'][0]; L[4]['centre_line']=[dict(s,p0=add(s['p0'],mul(sub(s['p1'],s['p0']),i/100.)),p1=add(s['p0'],mul(sub(s['p1'],s['p0']),(i+1)/100.))) for i in range(100)]
 if case=='degenerateArc' or case=='badMidArc':
  arc=L[3]['centre_line'][1]; c,r,k,ea,eb,th=arc_info(arc)
  if case=='degenerateArc': arc['pm']=arc['p0']
  else: arc['pm']=add(c,add(mul(ea,r*math.cos(th/12)),mul(eb,r*math.sin(th/12))))
 if case=='repeatModuleLabel': d['modules'][2]['label']=d['modules'][1]['label']
 if case=='floatStop': L[2]['stop_block']['z']=[500,505]
 if case=='scaledFrame': L[3]['frame_a']['R']=[[10*v for v in row] for row in L[3]['frame_a']['R']]
 a=arm_of(d); result=check(a); print(case,result.verdict,[(r.code,r.text[:170]) for r in result.reasons])
 if case=='noPlate': print('roles for link', [p.role for p in a.model.link_parts[id(L[1])]])
 if case=='looseRibbon': print('joins',material_joins(L[0],a.model,0,0.5))
 if case=='endPoint': print('modelled end parts',[p.role for p in a.model.link_parts[id(E)]])
if __name__=='__main__':
 import sys
 for arg in sys.argv[1:]:
  one(arg, 'gen-v2' if arg.startswith('end') else 'gen-v0')
