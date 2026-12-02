import os,sys,math
sys.path.insert(0,os.path.join(os.path.dirname(__file__),'review-369c29d'))
from checker.rule5_printable.tests.test_check import link,yam_v2_channelled, panda_end_link
from checker.rule5_printable import check
from checker.common.testing import arm_of,stored_dump
from checker.common.ribbon import seg_tangent
from checker.common.transforms import cross
from checker.rule5_printable.outline import Outline
def run(case):
 k='piper'
 d=stored_dump(k)
 L=link(d,'link_23')
 if case=='swap':
  s=L['centre_line'][0]
  s['n0']=s['n1']=cross(seg_tangent(s,0),s['n0'])
  L['section'].update(width=8,thickness=52)
 if case=='shortcut':
  p=L['plate']
  p['outline_xy']=[v for v in p['outline_xy'] if not(v[0]<-1 and v[1]<-1)]
 if case.startswith('missing'):
  L=link(d,'link_34')
  del L['frame_a']
  if case.endswith('1'): L['a']='A1'
 if case=='overlaid':
  k='yam'
  d=yam_v2_channelled([(12,12,2)],(12,12,1.5))
 if case=='mismatch':
  k='yam'
  d=yam_v2_channelled([(12,12,2)])
  d['end_link']['mount']['pieces_xy']=[[[-7,-7],[7,-7],[7,7],[-7,7]]]
 if case=='nooutline':
  k='yam'
  d=stored_dump(k,'gen-v2')
  del d['end_link']['mount']['outline_xy']
 if case=='nooutline-good':
  k='yam'
  d=yam_v2_channelled([(22/math.sqrt(2),22/math.sqrt(2),2)])
  del d['end_link']['mount']['outline_xy']
 res=check(arm_of(d,k))
 print(case,res.verdict,res.codes,res.numbers.get('ring_min_mm'),flush=True)
 if case in ['overlaid','mismatch','nooutline-good']:
  print([r for r in res.information['parts']['end_A6']['rings'] if r['face']=='mount face'],flush=True)
 if case=='shortcut':print(res.information['parts'][L['name']]['outline_gap_mm'],flush=True)
for arg in sys.argv[1:]:run(arg)
