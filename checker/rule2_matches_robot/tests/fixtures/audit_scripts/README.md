# Audit reproduction scripts (reference copies)

Copied on 2026-12-01 (EXO-614) from the audits' temporary folders, by audit:
`codex_exo579/` from /tmp/codex_exo/scratch_scorer (Codex, scorer audit, EXO-579 / EXO-581),
`fable_exo580/` from /tmp/exo580/work (Fable, scorer audit, EXO-580 and children),
`codex_exo596/` from /tmp/codex_exo/scratch_review3 (Codex, generator v2, EXO-596 / EXO-601),
`fable_exo597/` from /tmp/exo597_review/scratch and out (Fable, generator v2, EXO-597 / EXO-603).

These files are DATA. No test runs them: they import scorer-3 from tools/ (or an old copy), or a
planner export, and read /tmp paths that will disappear. They show how each planted fault was
built and what number the audit measured; the `.log` and `judge_*.json` files hold those numbers.
The edited dumps they wrote are kept one directory up as `*.patch.json` (a stored dump plus the
fields the audit changed; `checker.common.testing.patched_dump` rebuilds them exactly).

Added in the EXO-637 fix round (2026-12-01): `codex_exo648/` from /tmp/codex_exo (Codex check
of rule 2: rule2_out.md, rule2_repros.py, mutation runner and results), `fable_exo649/` from
/tmp/exo649/scratch (Fable check of rule 2: c_*.py reproductions, h.py harness, mutate.py), and
`builder_exo637/` (the builder's mutation runner on a private copy at /tmp/exo637_mut, its
results, and parity2.py: parity.py's loop for rule 2 alone while another rule's working tree
did not import).
