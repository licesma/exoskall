# scores/

Scorecards of planned exoskeleton arms (EXO-535, EXO-846), plan level only: every verdict judges
the planner's geometry as data, nothing here is built.

Directories are `<generator>__criteria-<v0|v1>__<scorer>/`: `scorer-3` cards come from
`tools/score_arm.py` (kept, no longer the judge); `checker-1` cards come from the `checker/`
package (EXO-613), the judge from EXO-846 on. Plan dumps (`<arm>.plan.json`, written by
`tools/plan_dump.py`, committed) sit in a `dumps/` directory: gen-v0 in
`gen-v0__criteria-v0/dumps/`, gen-v2 and gen-v3 in `<gen>__criteria-v0__scorer-3/dumps/`, gen-v4
in `gen-v4__criteria-v1__checker-1/dumps/` (each card's `dump` and `generator_commit` name its
plan and the commit it was planned at). A candidate that is not a tag is named by its commit:
`gen-v5-cand-67f66e3__criteria-v1__checker-1/` holds generator v5's candidate 67f66e3 on the 20
headline arms and YAM (EXO-966, table EXO-974), checker 0056134: the cards, `dumps/` (written by
`tools/plan_dump.py`'s gen-v5 adapter; the cards' `dump` paths are where they were written, in
/tmp), `answers/` (each plan's answer, for `tools/test_gen_focus.py`), `plan_logs/`;
`gen-v5-cand-c114b62__criteria-v1__checker-1/` the same for candidate c114b62 (EXO-966 round 2):
all 20 headline arms and YAM planned at c114b62, checker ac9b967. Each `summary.md` says how it
was made; the focus-set table (the six best ranked arms and YAM) is at its top.

## Score a plan with the checker

One command, from the repository root, for a dump `D/<arm>.plan.json` (C is an export of the
checker at a commit, made once with `mkdir C && git archive <commit> checker arms yam | tar -x -C C
&& git rev-parse <commit> > C/COMMIT`):

```
caffeinate -i -s python3 -I tools/run_corpus.py --planner-root <planner export> \
  --planner-tag <gen> --dumps D --out O --out-v1 O --checker-root C --phase check --arms <arm>
```

It runs `checker/run.py` twice (rules 1, 2, 3, 5, then rule 4 alone at its stored settings) and
writes the merged card `O/<arm>.json`; `--phase summary --scorer checker-1 --out-v1 O` then
writes `O/summary.md` (`--scorer3-v1` for scorer-3's verdicts beside it, `--focus
label=dir,...` for the focus table). To plan and score: `--phase plan` first with the same
`--out O` (the dump lands in `O/dumps/`), then `--phase check` without `--dumps`.
