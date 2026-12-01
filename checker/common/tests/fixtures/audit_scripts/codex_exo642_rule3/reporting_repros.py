"""Run with PYTHONDONTWRITEBYTECODE=1 python3 reporting_repros.py path/to/export."""
import math
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(sys.argv[1]).resolve()))
from checker.common.testing import arm_of, forget_urdf_hash, stored_arm, stored_dump, urdf_with_limits
from checker.rule3_no_extra_reach.check import check
from checker.run import check_arm


def report(arm):
    r = check(arm, r3b_samples=4)
    joint = r.information['joints'][0]
    b = r.information['3b']
    print(r.verdict, joint['code'], joint['contacts_deg'], b['sample_box_deg'][0],
          b['device_collision_free'], b['robot_also_free'], b['share_robot_also_reaches'])


for edit in ({'half_deg': 173}, {'r_out': 20.5, 'half_deg': 160}):
    d = stored_dump('sawyer')
    d['links'][0]['stop_block'].update(edit)
    report(arm_of(d))

with TemporaryDirectory() as tmp:
    limits = {'right_j0': (math.radians(170), math.radians(175))}
    urdf = urdf_with_limits(limits, stored_arm('sawyer').urdf_path, directory=tmp)
    report(arm_of(forget_urdf_hash(stored_dump('sawyer')), urdf_path=urdf))

    Path(tmp, 'base.stl').write_text('solid base\nvertex BAD 0 0\nendsolid\n')
    r = check_arm(stored_arm('yam', 'gen-v2', robot_meshes=tmp), (3,))
    print(r['verdict'], r['rules']['3']['error'])
