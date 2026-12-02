from pathlib import Path
import os
import subprocess
import sys
import time
from collections import OrderedDict
source = Path("checker/rule3_no_extra_reach/check.py")
full_suite = "checker.rule3_no_extra_reach.tests.test_check"
original = source.read_text()
mutations = OrderedDict([
 ("AND_to_OR", ("if below <= OVERTRAVEL_TOL_DEG and above", "if below <= OVERTRAVEL_TOL_DEG or above")),
 ("without_engagement", ("or stop_does_not_engage(row) or", "or")),
 ("early_pass", ("    if is_continuous(row):\n        return None", "    if True:\n        return None")),
 ("without_overtravel", ("\n            or past_a_limit(row))", ")")),
 ("threshold_0.001", ("OVERTRAVEL_TOL_DEG = 1e-6", "OVERTRAVEL_TOL_DEG = 1e-3")),
 ("constant_share_0.5", ("(device_free - robot_hits) / float(device_free)", "0.5")),
 ("zero_witnesses", ("R3B_WITNESSES = 5", "R3B_WITNESSES = 0")),
 ("no_device_collision_filter", ("if collides(arm.model, q, hint=hint):", "if False:")),
 ("one_default_draw", ("R3B_SAMPLES = 1000", "R3B_SAMPLES = 1")),
])
try:
    for name, (before, after) in mutations.items():
        assert original.count(before) == 1, name
        source.write_text(original.replace(before, after))
        start = time.monotonic()
        r = subprocess.run([sys.executable, "-B", "-m", "unittest", "-f", full_suite], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"))
        Path(name+".log").write_text(r.stdout)
        lines=r.stdout.splitlines()
        cause=next((s for s in lines if s.startswith(("FAIL:","ERROR:"))),"")
        tests=next((s for s in lines if s.startswith("Ran ")),"")
        print(name, r.returncode, tests, cause, flush=True)
finally:
    source.write_text(original)
