Commit 7051a5b.

**Correct**
- Radial yes, axial no: YAM gen-v0 `link_45` stop `z = [0.6, 4.2]`: radial 4.95, axial -1.0, `R3a stop does not engage`. `z = [-1.39, 0]`: axial 0.99, fails. `z = [0, -3.6]` (reversed): fails.
- `half_deg` -8, 172.5, 180: `R3a stop travel undefined`. Inverted or zero width URDF limits: overtravel.
- The real gen-v3 YAM dump (scores/gen-v3__criteria-v0__scorer-3/dumps/yam.plan.json, written today 12:57, read from a copy): PASS 6 of 6; its six planner windows equal the measured contacts within 0.01 deg. YAM has no capped joint, so the off-midpoint branch is still untested on a real dump.
- Same result every run; the dump is unchanged.

**Small defects**
- `engages` compares without a tolerance: `z = [-1.4, 0]` gives 0.9999999999999999 mm and fails; `r_out = 22.05` gives exactly 1.0 and passes. Give the comparison a named numerical tolerance.
- Panda gen-v2 with `end_link.status = 'refused'`: the reason says "nothing sits on its rotor (the last joint, no end link)". The end link exists and was refused; `stop_of` looks for refused links only in `links`.
- A stop that does not engage still narrows 3b's box (`device_interval_deg`, stops.py:153): Sawyer `link_23` `r_out = 20.5`: box [-209, 121] though the joint turns freely, while `urdf_range_lost_deg` says 0.
- `half_deg = -7.4` (a block of negative width) is measured as a stop: contacts [-183.4, 176.4]. It fails on overtravel only by luck; nothing rejects the record.
- The whole suite at this commit: 111 tests, 1 failure, `checker/tests/test_package.py` `test_run_card_of_a_stub` (expects NOT CHECKED, gets FAILED). Declared in EXO-641; the EXO-613 owner has to change it.
