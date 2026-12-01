"""Run from the private mutation copy, never the pristine export."""
from pathlib import Path
import subprocess
import sys

p = Path('checker/rule2_matches_robot/check.py')
source = p.read_text()
mutants = [
    ('positive overlap replaces 1 mm minimum',
     "if not st['engaged']:",
     "if min(st['engagement_mm']['radial'], st['engagement_mm']['axial']) <= 0:"),
    ('1e-4 rad replaces 1e-6 rad home tolerance',
     'AXIS_ANG_TOL_RAD = 1e-6', 'AXIS_ANG_TOL_RAD = 1e-4'),
    ('1 rad replaces 1e-3 rad face tolerance',
     'FACE_ALONG_TOOL_TOL_RAD = 1e-3', 'FACE_ALONG_TOOL_TOL_RAD = 1.0'),
]
try:
    for label, before, after in mutants:
        assert source.count(before) == 1
        p.write_text(source.replace(before, after))
        run = subprocess.run([sys.executable, '-B', '-m', 'unittest', 'discover', '-s',
                              'checker/rule2_matches_robot/tests', '-t', '.'],
                             capture_output=True, text=True)
        assert 'Ran 45 tests' in run.stderr
        print('KILLED' if run.returncode else 'SURVIVED', label, flush=True)
finally:
    p.write_text(source)
