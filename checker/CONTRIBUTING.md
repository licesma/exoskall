# Contributing a rule

## The interface

Each rule directory exposes, from `check.py`:

```python
RULE = 3                       # its number
TITLE = 'Reaches nothing the robot cannot'
REASONS = {code: meaning}      # every failure reason by name ('R3a stop does not engage')
NUMBERS = (names,)             # the measurements it always reports
def check(arm) -> RuleResult   # the one entry point
```

`arm` is a `checker.common.arm.LoadedArm`: `arm.dump` (the plan dump, raw dict), `arm.urdf`
(parsed), `arm.entry` (corpus), `arm.model` (the proxy model, None without a plan for this
URDF), `arm.urdf_mismatch`, `arm.timeout_s`, `arm.robot_meshes`, and the shared derived data
`arm.stops()` and `arm.robot_collision()`. `check` returns a `checker.common.results.RuleResult`:
verdict PASS, FAIL or NOT_CHECKED; `reasons` (each a `Reason(code, text,
numbers)`); `numbers`; `not_checked`; `information`.

## Conventions

- Pure functions: `check` reads the arm and returns a result; it changes nothing (not the
  dump, not module constants), writes no file, and gives the same result every run (seeded
  streams from `checker.common.sampling`, each seed a named constant).
- Tolerances, thresholds, sample counts and seeds are named constants at the top of the rule's
  `check.py`, each with its reason, and listed in its README (a package test checks the README
  names every one). No bare number in the logic.
- Every failure has a named reason (a code in `REASONS`) and the numbers that make it
  (measured value, threshold). A FAIL without a reason cannot be built.
- "Not checked" is a distinct outcome from "pass": NOT_CHECKED with its reason when the rule
  cannot be judged on this arm; `not_checked` lists what a PASS does not cover.
- Information is reported in `information`, never in the verdict.
- No rule reads another rule's internals or result. What two rules need is in
  `checker/common/` (the stops, the flange, the proxy model, device collisions).
- The standard library and the libraries pinned in checker/requirements.txt (EXO-885: pinocchio,
  coal, numpy, scipy, shapely, manifold3d, trimesh), in the environment of
  checker/environment.py; where one of them does the job, it is used, not rebuilt. environment.py,
  the package `__init__` files and common/results.py stay standard library only (they run before
  the environment, or under tools/run_corpus.py). Nothing from tools/ or fusion_scripts/ is
  imported. The checker is independent of the generator.
- Tests are planted faults that must be caught (asserted by reason code) plus valid arms that
  must pass, built on stored dumps (`checker.common.testing`): one test per CHECKLIST line,
  named after its id. A rule that samples takes its sample counts as parameters so a test can
  run small.
- No em dashes; the owner's words for the rules.

## What a rule builder may and may not touch

May: everything in its own rule directory (check.py, README.md, CHECKLIST.md, scorer3.py,
tests/, more modules beside check.py when the rule needs them), keeping the interface above.

May not, without the other builders and the EXO-613 owner agreeing: `checker/common/` (a
change there changes five rules; propose it in the issue; a port of scorer-3 machinery must
keep `common/tests/test_scorer3_golden.py` passing), another rule's directory,
`checker/run.py`, `checker/parity.py`, `checker/rules.py`. Never: tools/, scores/, arms/,
fusion_scripts/ (scoring runs and the planner use them).

## Done for a rule

Its README states the exact definition; every CHECKLIST line has a test or a written reason why
not; `python3 -I checker/environment.py test` passes; `python3 -I checker/parity.py
--rules N --details` shows no difference, or each difference is explained in the README
("Parity with scorer-3") as a fix.
