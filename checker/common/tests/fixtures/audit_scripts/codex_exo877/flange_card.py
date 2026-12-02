"""Aggregate only the independently recorded mat_flange.py standard and '4' runs.
Both arms are built by mat_flange.arm(). This step does not re-run any rule."""
import hashlib
import json
import re
import sys
from pathlib import Path
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parent))
from _env import ROOT
from mat_flange import arm
from checker.common.results import RuleResult, arm_verdict
files = [ROOT/'_review/mat_flange.log', ROOT/'_review/flange4.log']
results=[]
for f in files:
    for line in f.read_text().splitlines():
        m = re.match(r'^R([1-5]) (pass) \[\]', line)
        if m: results.append(RuleResult(int(m[1]),'recorded',m[2]))
assert sorted(r.rule for r in results)==[1,2,3,4,5]
digest = hashlib.sha256(json.dumps(arm().dump,sort_keys=True).encode()).hexdigest()
print('edited dump canonical sha256',digest,'measured rules',len(results),'arm verdict',arm_verdict(results),'expected FAILED [R2c incompatible mount bores]')
