Commit 7051a5b. One change at a time in a scratch copy of the checker, the rule's 33 tests after each. 72 mutations, 50 caught (69 percent); on the verdict path (3a and common/stops.py) 40 of 49.

**Caught**: every sub-check deleted, both comparisons flipped, `and` to `or`, check always passing, no plan passing, first or last joint skipped, engagement judged on one axis only, tolerance 0.01 or 0, limits or the joint stop read from the dump, the carrier found by its label, the end link or a refused carrier ignored, the window ignored or used past the limits.

**Survivors, 3a in check.py (8 of 31)**
- `<=` to `<` in `past_a_limit` (equivalent in practice).
- OVERTRAVEL_TOL_DEG 1e-3; 1e-12.
- `(last joint)` on any joint with nothing on its rotor.
- Only the first failing joint kept in `reasons`.
- `not_checked` without NOT_COVERED.
- The no stop reason without numbers.
- A continuous joint carrying a stop judged against limits (would raise).

**Numbers (2 of 7)**: `overtravel_deg` emptied; `joints_total` off by one. Parity compares these; no unit test does.

**3b (8 of 10)**: device collisions not filtered; the seed; default count 10; no witness kept; box never narrowed to the URDF; box never narrowed to the travel; the continuous box halved; the share over all draws.

**Information (3 of 6)**: pad edge tolerance 5 mm; a stop that does not engage counted as holding; no travel gives range lost 0.

**common/stops.py (1 of 18)**: the zero fallback reference dropped.

**Weak CHECKLIST lines**: R3-23 and R3-25 assert only "computed, share under 1"; R3-24 never calls check(); R3-28 repeats R3-09; R3-19's last block asserts a fail I dispute (W6); R3-03 and R3-12 bound the tolerance from above only. Eleven kills rest on one corpus snapshot (R3-20).

Scratch (temporary): /tmp/exo643_fable/scripts/mutate.py, /tmp/exo643_fable/work/mutation_results.json and mutation_results2.json.
