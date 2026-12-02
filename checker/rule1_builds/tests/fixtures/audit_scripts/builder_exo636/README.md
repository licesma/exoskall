# Builder's verification scripts (EXO-636 fix round), reference copies

DATA, run by no test; they import the checker (and verify_r1b.py imports scorer-3 from tools/).

- `mutate_new.py`, `mutate_final.log`: Fable's 91 (EXO-680) and Codex's 12 (EXO-645) mutations
  ported to the restructured rule 1: 90 run, 86 killed in the full run; the 4 survivors (a point
  arc, a section off at an arc's end, a normal turned over on part of a link, the refusal
  reason in the link rows) killed after their tests were added; the rest not applicable (listed
  in the script: logic moved to checker.common or removed by an owner decision).
- `join_margin.py`: the largest join overlap at which each stored link stays one body
  (minimum 1.856 mm, unitree_z1 link_45) and Fable's sliver (0.688 mm): why CONNECT_OVERLAP_MM
  is 1.0.
- `verify_r1b.py`: scorer-3's rule1 beside check on 128 inputs (3 verdicts differ, README).
- `probes.py`: every MUST FIX reproduction of both checks with its required verdict.
- `calibrate.py`: the just-inside and just-outside cases of each tolerance.
- `parity_r1.py`: checker/parity.py with only rule 1 imported (when another rule's work in
  progress does not import).
