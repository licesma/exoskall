"""Base gen-v3 Panda, stock device and stops. Replace robot collision geometry by
1 mm spheres, one per chain link. Choose positions so base and last link coincide at
the selected moved home and every other sphere is remote. Stamp edited URDF hash.
Only the collision-geometry input has changed. R4 should start in a legal shared home."""
import sys
from pathlib import Path
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parent))
from _env import ROOT
import math,json,tempfile
import xml.etree.ElementTree as ET
from checker.common.testing import arm_of,judged_against
from checker.common.transforms import sub,mtv
from checker.rule4_coverage.reach import find_home
from checker.rule4_coverage.targets import Robot
from checker.rule4_coverage.device import Device
from checker.rule4_coverage.contacts import Contacts
from checker.rule4_coverage.check import CHEAP,check
path=ROOT/'scores/gen-v3__criteria-v0__scorer-3/dumps/franka_panda.plan.json'
d=json.loads(path.read_text()); old=arm_of(d)
dev=Device(old)
home=find_home(dev,Robot(old),Contacts(old.model,.01,60),CHEAP)
angles=dict(zip(dev.names,map(math.radians,home.q)))
chain=[old.entry['base_link']]+[old.urdf.joints[j]['child'] for j in dev.names]
tree=ET.parse(old.urdf_path)
for k,l in enumerate(tree.findall('link')):
    name=l.get('name')
    for c in l.findall('collision'): l.remove(c)
    if name not in chain: continue
    c=ET.SubElement(l,'collision')
    R,t=old.urdf.link_frame(name,angles)
    world=(6000,300,4000) if name in (chain[0],chain[-1]) else (100000.*(k+1),300,4000)
    p=mtv(R,sub(world,t))
    ET.SubElement(c,'origin',xyz=' '.join(str(x*0.001) for x in p))
    ET.SubElement(ET.SubElement(c,'geometry'),'sphere',radius='0.001')
with tempfile.TemporaryDirectory() as tmp:
    path=str(Path(tmp)/'robot.urdf');tree.write(path)
    a=arm_of(judged_against(d,path),urdf_path=path)
    r=check(a,CHEAP); print(r.verdict,r.codes,'covered',r.numbers['targets_covered'],'of',r.numbers['targets'])
    q=r.information['home_deg']
    print('selected',q,r.information['home_note'],'robot collides',a.robot_collision()[0].collides(q),
          'expected robot collision False; nearest shared free home')
