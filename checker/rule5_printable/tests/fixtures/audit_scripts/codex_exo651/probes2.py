import math,os,sys
sys.path.insert(0,os.path.join(os.path.dirname(__file__),'review-369c29d'))
from checker.common.testing import stored_dump,arm_of,patched_dump,load_fixture
from checker.common.geometry2d import clip_halfplane
from checker.common.transforms import col,mul,add
from checker.rule5_printable.tests.test_check import link,RULE_DIR
from checker.rule5_printable import check
for case in sys.argv[1:]:
 d=stored_dump('piper')
 if case=='head':
  d=patched_dump(load_fixture(RULE_DIR,'codex_buried_head_own_plate.patch.json'))
  p=d['links'][1]['plate']
  p['outline_xy']=clip_halfplane(p['outline_xy'],0,-1,-271.23142221511555)
 if case=='perp':
  L=link(d,'link_34'); s=L['centre_line'][-1]
  for k in ('p0','p1'):s[k]=add(s[k],mul(col(L['plate']['R'],1),-5.9))
 if case=='radius':
  L=link(d,'link_34');L['centre_line'][1]['r']=14.0
 if case=='nosection':
  L=link(d,'link_34');L['section']['width']=0.2
  L['frame_a']['t'][0]+=1
 if case=='noJoint':
  d['modules'][1]['joint']='unknown'
 try:
  r=check(arm_of(d))
  print(case,r.verdict,[x.text for x in r.reasons],flush=True)
  print('web34',r.information['parts'].get('link_34',{}).get('web_mm'),flush=True)
 except Exception as exc:
  print(case,type(exc),exc)
