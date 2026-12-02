import sys,copy,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'review-369c29d'))
from checker.common.testing import stored_dump,arm_of,patched_dump,load_fixture
from checker.common.transforms import add,sub,unit,mul,col
from checker.rule5_printable.tests.test_check import RULE_DIR,link,yam_v2_channelled
from checker.rule5_printable import check
def names(label):
 d=stored_dump('piper'); L=d['links'][0];s=L['centre_line'][0]
 s['p0']=add(s['p0'],mul(unit(sub(s['p1'],s['p0'])),16))
 E=d['end_link']={f:copy.deepcopy(L[f]) for f in ('status','frame_a','pad','stop_block')}
 q=[[-5,-5],[5,-5],[5,5],[-5,5]]
 E.update(name=label,mount={'outline_xy':q,'pieces_xy':[q],'z':[8,12]})
 return d
def moved():
 d=stored_dump('piper'); delta=mul(col(link(d,'link_34')['plate']['R'],1),5.9)
 def shift(obj,field):
  obj[field]=add(obj[field],delta)
 for m in d['modules'][3:]:shift(m,'t')
 shift(link(d,'link_34')['plate'],'origin')
 for L in d['links'][3:]:
  shift(L['plate'],'origin');shift(L['frame_a'],'t')
  for s in L['centre_line']:
   for key in ('p0','p1','pm','c'):
    if key in s:shift(s,key)
 return d
def channelled():
 d=yam_v2_channelled([(12,12,2)],(12,12,1.5))
 m=d['end_link']['mount']
 from checker.common.geometry2d import convex_pieces
 m['pieces_xy']=convex_pieces([tuple(p) for p in m['outline_xy']])
 return d
for name, d in [('dup-diff',names('end')),('dup-same',names('link_12')),('suffix',moved()),('consistent-duplicate',channelled())]:
 r=check(arm_of(d));print(name,r.verdict, r.codes,r.information['parts'].get('link_34',{}).get('web_mm'),flush=True)
