from pathlib import Path
import os, re, subprocess, sys
p = Path('checker/rule2_matches_robot/check.py')
original = p.read_text()
mutants = [
    ("one sample", "FK_CHECK_POSES = 25", "FK_CHECK_POSES = 1"),
    ("only home samples", "q = [math.radians(v) for v in uniform_vector(rnd, box)]", "q = [0.0] * len(names)"),
    ("skip missing module", "found.fail('R2a module not on its corpus joint', 'joint %s has no module' % jn)", "pass"),
    ("skip extra module", "for m in mods[len(names):]:", "for m in ():"),
    ("skip joint sign", "if row['axis_sign'] != int(m['axis_sign']):", "if False:"),
    ("skip engagement", "if not st['engaged']:", "if False:"),
    ("skip contact rejection", "if st['contacts_deg'] is None:", "if st['contacts_deg'] is None:\n        return 'unmeasured zero', None\n    if False:"),
    ("remove notch check", "if not notch:", "if not notch or notch:"),
    ("face one-sided", "if abs(off) > FLANGE_ON_FACE_TOL_MM:", "if off > FLANGE_ON_FACE_TOL_MM:"),
    ("skip tool side", "        tool_side_free(arm, flange, tool, found)", "        pass"),
    ("1mm probe radius", "TOOL_PROBE_R_MM = 20.0", "TOOL_PROBE_R_MM = 1.0"),
    ("1mm probe length", "TOOL_PROBE_MM = 20.0", "TOOL_PROBE_MM = 1.0"),
    ("drop hole count", "if len(holes) != pat['n'] or worst is None or worst > FLANGE_PATTERN_TOL_MM:", "if worst is None or worst > FLANGE_PATTERN_TOL_MM:"),
    ("loose hole tolerances", "FLANGE_PATTERN_TOL_MM = 0.1", "FLANGE_PATTERN_TOL_MM = 1.0"),
    ("skip missing pin", "if pin_off is None or pin_off > FLANGE_PATTERN_TOL_MM:", "if pin_off is not None and pin_off > FLANGE_PATTERN_TOL_MM:"),
    ("absolute rule4 import", "from ..common.collision import Prim", "from checker.rule4_coverage import check as other_rule\nfrom ..common.collision import Prim"),
    ("all unjudged pass", "verdict = NOT_CHECKED if reasons else PASS", "verdict = PASS"),
    ("no module validation", "if diffs:", "if False:"),
]
try:
    for name, before, after in mutants:
        assert original.count(before) == 1, (name,before)
        p.write_text(original.replace(before, after))
        run = subprocess.run([sys.executable, '-B', '-m', 'unittest', 'discover', '-s', 'checker/rule2_matches_robot/tests', '-t', '.'], capture_output=True, text=True)
        assert 'Ran 45 tests' in run.stderr, run.stderr
        print(('SURVIVED' if run.returncode == 0 else 'KILLED'), name, re.findall(r'^(?:FAIL|ERROR): (\w+)',run.stderr,re.M), flush=True)
finally:
    p.write_text(original)
