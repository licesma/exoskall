# Audit reproduction scripts (reference copies)

Copied on 2026-12-01 (EXO-614) from the audits' temporary folders, by audit:
`codex_exo579/` from /tmp/codex_exo/scratch_scorer (Codex, scorer audit, EXO-579 / EXO-581),
`fable_exo580/` from /tmp/exo580/work (Fable, scorer audit, EXO-580 and children),
`codex_exo596/` from /tmp/codex_exo/scratch_review3 (Codex, generator v2, EXO-596 / EXO-601),
`fable_exo597/` from /tmp/exo597_review/scratch and out (Fable, generator v2, EXO-597 / EXO-603).
Added 2026-12-01 (EXO-638, the checks of rule 3 at 7051a5b): `codex_exo642/` from
/tmp/codex_exo/scratch_rule3 and /tmp/codex_exo/rule3_out.md (Codex, EXO-642: the reproduction
scripts, the review text, the mutation run in mreview/); `fable_exo643/` from
/tmp/exo643_fable (Fable, EXO-643 and EXO-684 to EXO-693: scripts/, the mutation results and
edited URDFs in work/, the issue texts in issues/). The tests rebuild every case they use from
the stored dumps (tests/test_check.py, R3-29 to R3-46).

These files are DATA. No test runs them: they import scorer-3 from tools/ (or an old copy), or a
planner export, and read /tmp paths that will disappear. They show how each planted fault was
built and what number the audit measured; the `.log` and `judge_*.json` files hold those numbers.
The edited dumps they wrote are kept one directory up as `*.patch.json` (a stored dump plus the
fields the audit changed; `checker.common.testing.patched_dump` rebuilds them exactly).
