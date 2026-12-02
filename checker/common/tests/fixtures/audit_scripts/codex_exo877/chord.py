"""Take link and stator radii, overlap height and cross-section from the unedited
round-4 iiwa at A1. Compare the proposed root chords analytically. No load testing."""
import sys,math
from pathlib import Path
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parent))
from _env import ROOT
from checker.common.testing import stored_arm
row=stored_arm('kuka_iiwa14','round-4').stops()[0]
for name,rec in (('carrier',row['stop_block']),('stator',row['joint_stop'])):
    r,R=rec['r_in'],rec['r_out'];print(name,'radii',r,R)
    for c in [1.8,3.0]:
        theta=2*math.asin(c/(2*r))
        print('chord',c,'arc_deg',round(math.degrees(theta),5),'sector base mm2',round(.5*theta*(R**2-r**2),5))
e=row['engagement_mm']
print('overlap',e,'nominal radial-face contact area mm2',round(e['radial']*e['axial'],5))
