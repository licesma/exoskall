Companion of the wrong verdicts issue (same parent). Commit 7051a5b, judged from an export.

## A. Choices the code makes that the owner did not
| choice | where | effect |
|---|---|---|
| a joint is "continuous" when the parser found no lower and upper | check.py:124, urdf.py:47 | a revolute joint with an incomplete limit tag passes (wrong verdicts, W1) |
| the turn: planner window midpoint if inside the limits within 0.01 deg, else mid-range, else zero | stops.py:134 to 146 | a claim in the verdict; false fails on 360 deg joints (W5, W6) |
| the joint and the turning direction come from two dump labels | stops.py:118, 129 | W3 |
| placeholder limits judged as real | none | W2; rule 4 says NOT CHECKED for the same arms |
| OVERTRAVEL_TOL_DEG 1e-6 deg | check.py:37 | numerical only: any planned overtravel fails; no print margin (question 1) |
| STOP_ENGAGE_MIN_MM 1.0 mm, radial and axial, no tolerance in the comparison | stops.py:26, 60 | 0.9999999999999999 fails, 1.0 passes |
| a stop is a `stop_block` record on the planned link or end link measured on the rotor; a notch or a refused link is not | stops.py:31 | agrees with the owner (stops that physically engage) |
| the joint stop is the checker's own 15 deg sector at 168.00225 | module.py:35 | right: the dump's claim is not read (R3-06) |
| contacts by a 0.25 deg walk and 60 bisections | stops.py:23, 76 | exact to 1e-13 on the stored dumps; a closed form gives the same |
| no plan is FAIL | check.py:102 | as rules 2 and 5; rule 4 says NOT CHECKED |
| 3b: 1000 poses, seed 5353, 5 witnesses, box narrowed to the stop travel, self-collision only, YAM without its gripper | check.py:41 to 43, 246 | information only, as the owner asked; the share is optimistic (question 3) |

In the verdict, should not be: the planner window (a claim) and `R3a stop travel undefined` (an artefact of where the search starts). Not in the verdict, rightly: 3b, class, range lost, dead wedge. The pad chord: see question 4.

## B. Does check.py read as the rule
The top does: the docstring table, `check`, and `joint_fault` (four lines, the first failing of four named sub-checks) are the rule. What gets in the way:
1. The rule's key words, "in unwrapped angles" and "past the limit", are decided in common/stops.py:134 to 148 (which reference, which turn), not in check.py. The sub-checks only read row keys.
2. One gating written three times: `total_overtravel` (check.py:193), `held_travel` (292, returns 'free', None or a list) and `sample_interval` (246). They disagree: a stop that does not engage is "free" for the range lost and still narrows 3b's box.
3. `overtravel`, `total_overtravel`, `past_a_limit`: three functions for one quantity.
4. The verdict is 100 lines; 3b and the per joint report are 130. `joint_information` (271) copies ten row keys through.
5. Names: `name(row)`, `limits(row)` are vague; `is_last` is threaded through two functions to pick a label.
6. Left over from scorer-3: `stop_block_cut_by_pad_chord` and PAD_EDGE_TOL_MM (not this rule's subject, question 4); the classes 'stop', 'over_cap', 'turns' ('turns' lumps a continuous joint with a finite +-360 one, the confusion Codex found in scorer-1); the row keys `device_free`, `device_interval_deg`; the `note` in the 3b record that repeats `r3b_not_covered`; `.get('planner_window_deg')` because the row has the key only sometimes.

Proposed layout (CONTRIBUTING allows modules beside check.py):
- `check.py` (about 150 lines): constants, REASONS, `check`, `no_plan`, `joint_fault`, `is_continuous` (by URDF type), `no_stop`, `stop_does_not_engage`, `past_a_limit`; plus `travel_on_a_turn_inside(arc, limits)`, the unwrapped comparison in the open. Delete `no_travel`, `total_overtravel`, `held_travel`; one `stop_state(row)` in ('continuous', 'no stop', 'not engaged', 'held') that the verdict, the numbers, the report and 3b all switch on.
- `software_half.py`: `robot_also_reaches`, `sample_box`, the not covered line.
- `joint_report.py`: `joint_information`, `range_lost`, the dead wedge. The pad chord test moves to rule 5 or goes.
- common/stops.py (needs the EXO-613 owner): `free_arc(stop_block, sign)` in closed form instead of `stop_contacts` and the reference list; the joint by index from the corpus entry; the sign from `model.axis`. Rules 2 and 4 read the same rows, not checked here.
- Rename `name` to `joint_label`, `limits` to `urdf_limits`.

## D. Tests
Every CHECKLIST line has a test. Mutation run: one change at a time in a scratch copy, the rule's 33 tests after each. 72 mutations, 50 caught (69 percent).
| group | n | caught | survivors |
|---|---|---|---|
| 3a in check.py | 31 | 23 | `<=` to `<` (equivalent in practice); tolerance 1e-3; tolerance 1e-12; `(last joint)` on any joint with nothing on its rotor; only the first failing joint in `reasons`; `not_checked` without NOT_COVERED; no stop reason without numbers; a continuous joint that carries a stop judged against limits (would raise) |
| numbers | 7 | 5 | `overtravel_deg` list emptied; `joints_total` off by one |
| 3b | 10 | 2 | device collisions not filtered; seed; default count 10; no witness kept; box never narrowed to the URDF; box never narrowed to the travel; continuous box halved; share over all draws |
| information | 6 | 3 | pad edge tolerance 5 mm; a stop that does not engage counted as holding; no travel gives range lost 0 |
| common/stops.py | 18 | 17 | the zero fallback reference dropped |

Caught on the verdict path (3a and stops): 40 of 49. Sub-checks deleted, comparisons flipped, an early pass, limits or the joint stop read from the dump: all caught. Eleven kills rest on one corpus snapshot (R3-20).

Weak lines: R3-23 and R3-25 assert only "computed, share under 1" (8 of 10 3b mutations survive); R3-24 never calls check(); R3-28 repeats R3-09; R3-19's last block asserts a fail I dispute (W6); R3-03 and R3-12 bound the tolerance from above only.

Tests to add (each checked against the current code):
1. Tolerance from both sides: YAM `link_45` stop `centre_deg += 5e-7` passes; `+= 2e-6` fails (also with a minus sign).
2. `r.codes` on fable_G4b: five NO_STOP then NO_STOP_LAST. YAM with link_34 deleted from `links`: A3 is NO_STOP, text "no link sits on its rotor".
3. Numbers on stored UR5e: `joints_passing 5, joints_total 6, overtravel_deg [0.0] * 5 + [None]`.
4. A PASS lists every NOT_COVERED line; a NO_STOP reason carries both limits.
5. Gen3 with a stop planted on continuous joint_1 (`links[0].stop_block`, centre 348.00225, half 7.5, r 20 to 26, z -3.6 to 0): passes, overtravel 0.0, range lost 30.
6. 3b pinned: Sawyer, 40 draws: 39 device free, 37 robot free, share 37 / 39; witnesses 2; the box equals the contacts, the last joint +-270.001. `sample_interval` alone: continuous gives (-180, 180); Sawyer `link_23` turned 180 gives [-29.0003, 130.2677].
7. Range lost: a stop that does not engage gives 0 and travel None; no travel gives the whole range.
8. The wrong verdict cases W1 to W6.

The whole suite at 7051a5b: 111 tests, 1 failure, `checker/tests/test_package.py` `test_run_card_of_a_stub` (expects NOT CHECKED, gets FAILED). The builder declared it (EXO-641); the EXO-613 owner has to change it.

## E. Parity
`python3 -I checker/parity.py --rules 3 --details`, rerun: 31 arms, verdicts and numbers the same on all, 3b shares included; 19 codes the same, 12 differ; 203 s, 98 of them gen-v2 YAM.
The 12 are one relabel: the last joint, nothing on its rotor, range 360 deg or more. Scorer-3 took "(last joint)" from a criteria v0 sentence written only for joints under 360 deg (tools/score_arm.py:2377 to 2380 and 3915 to 3917). Same joint, same verdict. A fix, not a regression.
Improve: teach `scorer3.stored_codes` this one relabel, so parity reads zero differences and `--strict` can guard the rule; today a real code difference would hide among the 12.

## F. The four questions (EXO-641)
1. Print margin: yes, in the planner (0.5 deg is 0.2 mm at r 24). The checker keeps "not past the limit" and reports each joint's margin inside its limits; the owner sets a pass mark later if he wants one.
2. Any turn: yes. The stop cannot know the turn; the arc is the same. Pass when it fits on some turn, report the turn (rule 2's encoder zero reads it). This also takes the planner's window out of the verdict.
3. Gripper mesh: not until the cards are re-scored at the switch-over (parity). Then add it and say so in the model sentence; without it the share is optimistic.
4. Pad chord: not a 3a failure. The builder draws the stop as its own sketch and joins it whole whatever the pad outline (fusion_scripts/BuildArm/BuildArmGen.py:980 to 988), so the contacts are as measured; the planner refuses a chord within 1.0 mm of the stop (sweepgen.py:609 to 612). A block overhanging the chord is a print question: rule 5. The NOT_COVERED sentence on it should go. Read from the code, not run in Fusion.

## Unverified
Nothing run in Fusion, nothing printed. Rule 2 and rule 1 were not run on the edited arms. The closed form was compared on the stored dumps and my cases only; rules 2 and 4 share the rows. No stored gen-v3 dump has a capped joint. Codex's result and EXO-653 not read.
