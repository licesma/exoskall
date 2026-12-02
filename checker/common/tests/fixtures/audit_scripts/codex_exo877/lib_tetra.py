"""Base real round-4 iiwa dump, unchanged. Provide a complete valid links.json and replace
all eight robot link meshes with one closed tetrahedron each, with vertices (±2, ±2, ±2) m
and even minus parity. Each contains its link origin's 1.1547 m ball. At all poses the
iiwa_link_0 and iiwa_link_2 balls overlap. No robot target can be free. The optional r4
argument runs Rule 4 CHEAP alone, never invoke concurrently or together with Rule 3.
"""
import sys
sys.dont_write_bytecode = True
import json
import math
import struct
import tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from checker.common.testing import stored_arm
from checker.common.robot_collision import chain_links
from checker.common.transforms import norm

def make_arm(directory):
    arm = stored_arm('kuka_iiwa14', 'round-4', robot_meshes=str(directory))
    chain = chain_links(arm.urdf, arm.entry)
    (directory / 'links.json').write_text(json.dumps({b:['tetra.stl'] for b in chain}))
    verts = [(2.,2.,2.), (2.,-2.,-2.), (-2.,2.,-2.), (-2.,-2.,2.)]
    faces = [(0,1,2),(0,3,1),(0,2,3),(1,3,2)]
    with (directory / 'tetra.stl').open('wb') as f:
        f.write(bytes(80)+struct.pack('<I', 4))
        for a,b,c in faces:
            f.write(struct.pack('<12fH', 0.,0.,0., *verts[a], *verts[b], *verts[c], 0))
    upper = sum(norm(arm.urdf.joints[n]['xyz']) for n in arm.urdf.chain(chain[2]))
    print('two inscribed ball radii sum mm',round(4000./math.sqrt(3),3),'centre separation bound mm',
          round(upper,3))
    return arm

if __name__ == '__main__':
    with tempfile.TemporaryDirectory(dir=ROOT/'_review') as tmp:
        arm = make_arm(Path(tmp))
        rm,source = arm.robot_collision()
        eroded = [p.ero for pieces in rm.pieces.values() for p in pieces]
        print('links',len(rm.links),'partial',rm.partial,'pieces',len(eroded),'nonempty after erosion',
              sum(p is not None for p in eroded),'baseline skips',len(rm.baseline),
              'home collides',rm.collides([0.]*7),'expected True')
        if sys.argv[1:] == ['r4']:
            from checker.rule4_coverage.check import check, CHEAP
            r = check(arm, settings=CHEAP)
            print('R4',r.verdict,[x.code for x in r.reasons],r.numbers,
                  'expected NOT_CHECKED, R4 not checked: no target, 0 targets')
        else:
            from checker.rule3_no_extra_reach.check import check
            r = check(arm, r3b_samples=32)
            print('R3',r.verdict,[x.code for x in r.reasons],'expected mechanical PASS',r.numbers,
                  'expected share_robot_also_reaches 0')
