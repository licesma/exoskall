# Audit reproduction scripts (reference copies)

Copied on 2026-12-01 (EXO-614) from the audits' temporary folders, by audit:
`codex_exo579/` from /tmp/codex_exo/scratch_scorer (Codex, scorer audit, EXO-579 / EXO-581),
`fable_exo580/` from /tmp/exo580/work (Fable, scorer audit, EXO-580 and children),
`codex_exo596/` from /tmp/codex_exo/scratch_review3 (Codex, generator v2, EXO-596 / EXO-601),
`fable_exo597/` from /tmp/exo597_review/scratch and out (Fable, generator v2, EXO-597 / EXO-603).
Added by EXO-653 (the Codex checks of the rules, whose shared-code findings EXO-653 fixes):
`codex_exo642_rule3/` from /tmp/codex_exo/scratch_rule3 (rule 3, EXO-642), `codex_exo645_rule1/`
from /tmp/codex_exo/scratch_rule1 (rule 1, EXO-645), `codex_exo648_rule2/` from
/tmp/codex_exo/scratch_rule2 (rule 2, EXO-648), each with the review text (`rule*_out.md`).
Also `codex_exo651_rule5/` (/tmp/codex_exo/scratch_rule5, rule 5, EXO-651), and the Fable checks
`fable_exo643_rule3/` (/tmp/exo643_fable/scripts, EXO-643), `fable_exo646_rule1/`
(/tmp/exo646/scratch, EXO-646), `fable_exo649_rule2/` (/tmp/exo649/scratch, EXO-649).
They import a rule's `check` from an export of the commit reviewed; the cases that belong to
checker/common are tests in checker/common/tests/ (test_stops_measured.py and the others named
in each test's docstring).

These files are DATA. No test runs them: they import scorer-3 from tools/ (or an old copy), or a
planner export, and read /tmp paths that will disappear. They show how each planted fault was
built and what number the audit measured; the `.log` and `judge_*.json` files hold those numbers.
The edited dumps they wrote are kept one directory up as `*.patch.json` (a stored dump plus the
fields the audit changed; `checker.common.testing.patched_dump` rebuilds them exactly).
Added by EXO-880 (the fix round after the final Codex check of the whole package, EXO-844,
findings EXO-877): `codex_exo877/` from /tmp/codex_exo/final/scratch/_review, the scripts behind
the tests of that round with their logs and the review text (`review.md`). The seven-hole iiwa
mount Codex built (st_good.py) is kept as
checker/rule2_matches_robot/tests/fixtures/codex_exo877_iiwa_seven_holes.patch.json.
