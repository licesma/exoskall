from pathlib import Path
import os
import subprocess
import sys

file = Path("checker/rule1_builds/check.py")
original = file.read_text()
mutants = [
    ("orthogonality", "if err <= FRAME_TOL and abs(det - 1.0) <= FRAME_TOL:", "if abs(det - 1.0) <= FRAME_TOL:"),
    ("mount overhang", "if gap <= CONNECT_TOL_MM and overhang <= CONNECT_TOL_MM:", "if gap <= CONNECT_TOL_MM:"),
    ("corpus last", "last = len(arm.entry['arm_joints']) - 1", "last = arm.model.n - 1"),
    ("signed rotor gap", "if abs(z) <= CONNECT_TOL_MM:", "if z <= CONNECT_TOL_MM:"),
    ("missing module dimensions", "if not d.get('modules'):", "if not d.get('modules') or not d.get('module'):"),
    ("tangent x10", "TANGENT_TOL_DEG = 0.5", "TANGENT_TOL_DEG = 5.0"),
    ("section x10", "SECTION_TOL_DEG = 0.1", "SECTION_TOL_DEG = 1.0"),
    ("overlap /10", "CONNECT_OVERLAP_MM = 0.5", "CONNECT_OVERLAP_MM = 0.05"),
    ("no arc check", "if e > CONNECT_TOL_MM]", "if False]"),
    ("only complete status", "d.get('status') not in PLAN_STATUSES", "d.get('status') != 'complete'"),
    ("skip pair check", "+ one_link_per_joint_pair(arm, links)", "+ []"),
    ("skip end check", "end = planned_end_link_valid(arm)", "end = []"),
]
for n, before, after in mutants:
    assert original.count(before) == 1, (n, original.count(before))
    file.write_text(original.replace(before, after))
    try:
        with open("../mutation_output.log", "a") as log:
            res = subprocess.run([sys.executable, "-B", "-m", "unittest", "-f", "checker.rule1_builds.tests.test_check"], capture_output=True, text=True)
            print(n, res.stderr, file=log)
        print(n, "survived" if res.returncode == 0 else "killed", res.stderr.strip().splitlines()[-3:], flush=True)
    finally:
        file.write_text(original)
