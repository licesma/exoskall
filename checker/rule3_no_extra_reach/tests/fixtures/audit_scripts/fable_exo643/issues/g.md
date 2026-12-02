Commit 7051a5b, check.py (341 lines).

**Reads well**: the docstring table, `check`, and `joint_fault` (four lines: the first failing of four named sub-checks). That part is the rule.

**In the way**
1. The rule's key words, "unwrapped" and "past the limit", are decided in common/stops.py:134 to 148 (which reference, which turn), not here. The sub-checks only read row keys.
2. One gating written three times: `total_overtravel` (193), `held_travel` (292; returns 'free', None or a list) and `sample_interval` (246). They disagree: a stop that does not engage is "free" for the range lost and still narrows 3b's box.
3. `overtravel`, `total_overtravel`, `past_a_limit`: three functions for one quantity.
4. The verdict is 100 lines; 3b and the per joint report are 130. `joint_information` (271) copies ten row keys through.
5. `name(row)`, `limits(row)` are vague; `is_last` is threaded through two functions to pick a label.
6. Left over from scorer-3: `stop_block_cut_by_pad_chord` and PAD_EDGE_TOL_MM (question 4); the classes 'stop', 'over_cap', 'turns' ('turns' lumps continuous with a finite +-360, scorer-1's confusion); row keys `device_free`, `device_interval_deg`; the 3b `note` repeating `r3b_not_covered`; `.get('planner_window_deg')` for a key present only sometimes.

**Proposed**
- `check.py` (about 150 lines): constants, REASONS, `check`, `no_plan`, `joint_fault`, `is_continuous` (URDF type), `no_stop`, `stop_does_not_engage`, `past_a_limit` with `turn_inside_limits(arc, limits)`: the unwrapped comparison in the open. One `stop_state(row)` in ('continuous', 'no stop', 'not engaged', 'held') for verdict, numbers, report and 3b. Delete `no_travel`, `total_overtravel`, `held_travel`.
- `software_half.py`: `robot_also_reaches`, `sample_box`, its not covered line.
- `joint_report.py`: `joint_information`, `range_lost`. The pad chord test moves to rule 5 or goes.
- common/stops.py (EXO-613 owner): `free_arc(stop_block, sign)` in closed form; joint by index; sign measured.
- Rename `name` to `joint_label`, `limits` to `urdf_limits`.
