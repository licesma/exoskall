# The five-rule checker

Judges one planned exoskeleton arm against the owner's five rules (Esteban, criteria v1,
EXO-528), one directory per rule, so the code reads as the rules. It replaces scorer-3
(tools/score_arm.py) step by step (EXO-613): the shared code, the five rule directories with
their definitions, interfaces and audit checklists, a runner and a parity harness; every rule is
implemented.

## The five rules, in the owner's words

1. **Builds**: every link gets built.
2. **Matches the robot**: every joint axis, the encoder zero and the gripper mount match the
   robot's URDF.
3. **Reaches nothing the robot cannot**: mechanically, no joint can pass the robot's limit (the
   stops guarantee it); in software, the recorder rejects poses where the robot would hit
   itself (reported, not a mechanical requirement; links shaped differently from the robot's
   are expected and encouraged).
4. **Covers the robot's reach**: at least 95 percent of the robot's end effector positions and
   orientations, counting only poses free of the device's own collisions.
5. **Printable and assemblable**: web at least 3 mm, 2 mm of material around screws, bend
   radius, nothing on a screw head.

An arm is **REPRODUCED** only if all five pass. One FAIL makes it FAILED. A rule that could not
be judged (NOT CHECKED, with its reason) is never a pass: the arm is then NOT CHECKED.

## Decisions already taken (owner, 2026-12-01)

- A plan returned complete within the budget passes rule 1 even if the search was stopped by
  the budget (the search status is information).
- The end link is judged under rule 2 unless a version plans one that is refused or invalid
  (then rule 1).
- Rule 3's verdict is the mechanical half; the software half is reported.
- Screwdriver access is not a rule.
- Bed fit is information only (printers: Bambu P1S 256 x 256 mm, Bambu H2S 340 x 320 x 340 mm).

## Plan level

Every verdict judges the PLAN: the generator's geometry as data, written by tools/plan_dump.py
into a neutral JSON dump (modules, centre lines, sections, pads, plates, stops, the end link),
measured with the checker's own module dimensions (.knuth/docs/exo-joint.md) and its own convex
proxies of the parts. No CAD is opened, nothing is printed, and the Fusion build path does not
draw the end link yet (Codex EXO-596), so nothing judged here is buildable as is. The proxies
are approximate (fillets, labels and counterbores are not modelled; overlaps under 0.1 mm are
not counted), and the sampled rules (2's posed axes, 3's software half, 4) are samples, not
certificates. What the planner says about its own plan (its failure list, module record,
coverage estimate, claimed mount frame, labels) is never trusted (`checker/common/dump.py`). A
dump whose `units` are not the millimetres and degrees every adapter states is refused, not
loaded (`checker.common.dump.UNITS`). Whether a dump holds a plan has one definition for every
rule (`checker.common.dump.holds_a_plan`: status complete or partial, modules, a link list):
rule 1 fails a dump without one, rules 2 to 5 call it NOT CHECKED, whatever geometry it keeps.

## Layout

```
checker/
  README.md            this file
  CONTRIBUTING.md      the interface, the conventions, what a rule builder may touch
  rules.py             the five rule packages, in order
  run.py               one arm or a directory of dumps: a card and a table row per arm
  parity.py            each rule against the stored scorer-3 cards, per rule and arm
  common/              code more than one rule needs (one small module each, see its __init__)
    transforms.py urdf.py kinematics.py geometry2d.py collision.py module.py validate.py
    boundary.py ribbon.py proxies.py model.py material.py stops.py flange.py joint_ranges.py
    robot_collision.py sampling.py dump.py arm.py results.py testing.py mount.py fasteners.py
    tests/             unit tests; fixtures/scorer3_golden.json (scorer-3's own outputs),
                       fixtures/dumps_gen_v2/ (the stored gen-v2 plans), fixtures/audit_scripts/
  rule1_builds/  rule2_matches_robot/  rule3_no_extra_reach/  rule4_coverage/  rule5_printable/
    README.md          the exact definition, every tolerance with its reason, every failure
                       reason by name, numbers, information only, not checked, scorer-3 source
    CHECKLIST.md       every audit finding the rule must cover, one line each, with its fixture
    check.py           the agreed constants, REASONS, NUMBERS and the entry `check(arm)`
    scorer3.py         where the rule sits on a stored scorer-3 card (for parity.py)
    tests/             test_check.py; fixtures/*.patch.json (planted faults), audit_scripts/
  tests/               the package's own tests (layout, documents, independence, fixtures)
```

## Running

Python 3.13 with the libraries pinned in `checker/requirements.txt` (EXO-885), in an environment
outside any checkout: by default `~/.local/share/exo-checker/venv-<first 12 hex digits of the
requirements' sha256>`, or where `EXO_CHECKER_VENV` says. One command makes it, from the
repository root or a `git archive` export of any commit (any python3 runs it; it builds from
Homebrew's python3.13, or `--python P`):

```
python3 -I checker/environment.py setup                            # once per pin set
python3 -I checker/environment.py test                             # every test (about 8 min)
python3 -I checker/run.py --dump scores/gen-v0__criteria-v0/dumps/yam.plan.json
python3 -I checker/run.py --dumps scores/gen-v0__criteria-v0/dumps --rules 1,2,3,5
python3 -I checker/run.py --dump D --out /tmp/cards                  # vendored meshes by default
python3 -I checker/parity.py --details                             # rules 1, 2, 3, 5
python3 -I checker/parity.py --rules 4 --arms yam                  # rule 4: slow, one arm
```

run.py and parity.py may be started by any Python (tools/run_corpus.py uses the system 3.9):
they re-execute themselves with the environment's interpreter and check every pin there; with
no environment, or one whose versions differ, they exit 2 naming the setup command (never a
fallback). `checker/environment.py check` says whether it is there. Every card records the
interpreter and each pinned library's version (`provenance.environment`).

A dump is written by `python3 -I tools/plan_dump.py --planner-root <export of a tag>
--planner-tag gen-v3 --arm <key> --out <arm>.plan.json` (tools/plan_dump.py docstring; the dump
reader supports gen-v0 to gen-v3, the round 4 records gen-v4 writes and generator v5's stop
lanes, notches and mounts (`--planner-tag gen-v5`, EXO-965), `checker/common/dump.py`).
run.py reads `<arm>.plan.json` and `<arm>.plan.json.gz`; it exits 0 when every arm was judged
(FAILED and NOT CHECKED are judgements), 1 when one could not be (ERROR: a rule raised; NOT
LOADED) and 2 without its environment. Each card carries its provenance: the checker's git
commit (None in an export) and the sha256 over its files, the environment, the sha256 of the
dump, URDF and corpus files, each rule's settings; and,
on its front, where rule 4 moved home off the URDF zero. The stored dumps:
scores/gen-v0__criteria-v0/dumps/ (all 29 corpus arms, committed) and
scores/gen-v2__criteria-v0__scorer-3/dumps/ (YAM, SO-101, Panda); seven generator v5 plans are
test fixtures (checker/common/tests/fixtures/dumps_gen_v5). Rule 4 runs minutes to hours
per arm; keep to one CPU-heavy process on the shared laptop.

## Where things are

- A rule's definition, tolerances, reasons: `checker/<rule>/README.md`; the same constants and
  reason codes in `checker/<rule>/check.py` (a package test keeps the two in step).
- What the audits found and how to plant each fault: `checker/<rule>/CHECKLIST.md` and
  `checker/<rule>/tests/fixtures/`.
- Shared measurements: the stops (`common/stops.py`: engagement, contact angles, the device's
  stop intervals used by rules 2, 3 and 4), the flange (`common/flange.py`), the proxy model and
  device collisions (`common/model.py`), the robot's own collision model
  (`common/robot_collision.py`), the end link's mount (`common/mount.py`: its kind, solid,
  inner loop, register boss, second body), the bought fasteners (`common/fasteners.py`).
- The robot's tool interface (the corpus `tool_interface`): `rule2_matches_robot/tool_interface.py`.
- How common was checked against scorer-3: `common/tests/test_scorer3_golden.py`.

## Not ported (information outside the five rules)

scorer-3's card-level `graded` block (mass estimate, parts and screw counts, longest link:
`graded`, `link_volume`, PLA_G_CM3, XL330_G, BEARING_G; the volumes STATOR_CM3 and BOTTOM_CM3
are kept in `common/module.py`), the criteria v0 card, `rederive_rule1` (re-deriving stored
cards) and the summary tables of tools/run_corpus.py. tools/ keeps them until the switch-over
(EXO-613 step 3).
