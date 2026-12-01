# How the shared code and the fixtures were checked against scorer-3 (EXO-614)

These scripts are DATA kept for the record: they import scorer-3 (tools/score_arm.py at
df7949b) read-only, which the checker itself never does, so no test runs them. Run from
/tmp copies, one process, with `python3 -I -B`.

- `equiv_scorer3.py` (log `equiv_scorer3.log`): scorer-3 and checker.common side by side on
  every stored dump (29 gen-v0, 3 gen-v2, plus three older gen-v1 and gen-v2 dumps from /tmp),
  with exact equality (floats bit for bit): URDF joints, chains, joint and link frames at random
  poses; the proxy model (every part and primitive, exempt pairs, axes, frames, placement, notes,
  end link); body transforms, every body pair's hits and device collisions at random poses;
  envelope probes; the stop rows of rule 3 against `joint_stops`, `stop_of`, `stop_contacts`;
  flange, tool direction; joint classes and swept intervals; ribbons with and without a
  synthetic roll, centre samples, tangents; plate and pad outlines (simplification, convex
  pieces, point in polygon, distances, clipping); module record differences; shared material;
  URDF primitive and YAM mesh robot collisions; 3000 random primitive pairs through GJK and the
  overlap depth; rotations; Wilson intervals and grids. Result: 81,794 checks, 0 differences.
- `make_golden.py`: wrote `../scorer3_golden.json`, scorer-3's digests that
  `test_scorer3_golden.py` checks the port against on every test run.
- `mkpatch.py`: turned the audits' edited dumps into the `*.patch.json` fixtures of the rules,
  verifying that each patch rebuilds the edited dump exactly.
- `capture_fable_faults.py`: ran Fable's planted-fault scripts (/tmp/exo580/work/fp_run1..7.py)
  against scorer-3, recording every edited dump and scorer-3's verdicts (`scorer3_today` in
  each `fable_*.patch.json`).
