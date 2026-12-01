import sys; sys.path.insert(0, "/tmp/exo646/scratch")
import glob, os
from h import *
from checker.common.arm import load_arm
n = {'pass': 0, 'fail': 0}
for gen, pat in (('gen-v0', '/tmp/exo646/src/scores/gen-v0__criteria-v0/dumps/*.plan.json'), ('gen-v2', '/tmp/exo646/src/scores/gen-v2__criteria-v0__scorer-3/dumps/*.plan.json'), ('gen-v3', '/tmp/exo646/src/scores/gen-v3__criteria-v0__scorer-3/dumps/*.plan.json')):
    for p in sorted(glob.glob(pat)):
        r = check(load_arm(p))
        n[r.verdict] += 1
        if gen != 'gen-v0' or r.verdict == 'pass' or 'piper' in p:
            print(gen, os.path.basename(p)[:-10], r.verdict, sorted(set(r.codes)), r.information['provenance']['label'])
print(n)
