## How to read
Each case: the base dump (checker.common.testing), the exact edit, what `check(arm, r3b_samples=0)` returns at 7051a5b, what it should return. All run in a scratch export (scripts, temporary: /tmp/exo643_fable/scripts/break1.py to break4.py, closed_form.py).

`plant_end_link(d, centre=348.00225)` means: `m = d['modules'][-1]; d['end_link'] = {'name': 'end_' + m['label'], 'a': m['label'], 'status': 'planned', 'frame_a': {'R': m['R'], 't': m['t']}, 'pad': {'r': 26.0, 'z': [0.0, 8.0]}, 'stop_block': {'centre_deg': centre, 'half_deg': 7.5, 'r_in': 20.0, 'r_out': 26.0, 'z': [-3.6, 0.0]}, 'mount': None}` (a single-turn stop on the last rotor, travel +-165 deg).

## Passes that should not pass

**W1. A revolute joint with an incomplete `<limit>` is taken for continuous.**
Base `forget_urdf_hash(stored_dump('yam'))` (gen-v0). URDF: a copy of the YAM URDF with joint6's `lower="-2.0944"` removed (URDF default: lower 0), or with its whole `<limit .../>` removed; pass it as `urdf_path`.
Returns: PASS, 6 of 6; A6 has `urdf_limits_deg None`, class `turns` (unedited: FAIL, A6 has no stop).
Should: A6 fails (limits 0 to 120 deg, no stop); a revolute joint with no `<limit>` is a named failure or NOT CHECKED.
Cause: `is_continuous` (check.py:124) tests `urdf_lower_deg is None`; urdf.py:47 gives None unless both attributes are present. The owner: only a truly continuous joint has no limit, so test the URDF type. None of the 29 arms with a stored dump has such a joint today (checked).

**W2. Placeholder limits are judged as the robot's.**
Base `plant_end_link(stored_dump('arx_l5'))`; the same on `'koch_v11'`.
Returns: PASS 6 of 6 (contacts +-165 inside +-572.958 deg) and PASS 5 of 5 (+-165 inside +-180).
The corpus notes say every limit of both URDFs is a placeholder (ARX: MuJoCo Menagerie gives joint2 0 to 3.14 rad, joint4 +-1.7 rad). Rule 4 answers NOT CHECKED for these two arms (`R4 not scoreable: placeholder URDF limits`).
Should: NOT CHECKED with a named reason (owner to confirm), never PASS. Today both fail only because gen-v0 plans no end link.

**W3. Two labels decide the verdict.**
`joint_stops` takes the joint from `modules[i].joint` (stops.py:118) and the turning direction from the dumped `axis_sign` (stops.py:129 and 143); the model measures both (model.py:71 to 76).
a. `d = stored_dump('yam', 'gen-v2')`; `d['modules'][1]['axis_sign'] = 1` (was -1); `link_A23` stop_block `centre_deg = 2 * 168.00225 - 93.00220905677705`.
Returns: PASS; A2 (joint2, 0 to 210 deg) contacts [0, 210]. The frame is untouched: its z is against the URDF axis (measured sign -1). With that sign the same two blocks give contacts [-210, 0] (`stop_contacts` with sign -1): the device turns 210 deg below the lower limit. Should: FAIL, overtravel 210.
b. `d = stored_dump('yam', 'gen-v2')`; `link_A56` stop_block `half_deg -= 30` (travel +-120 on joint5, +-90): FAIL overtravel, correct. Then `d['modules'][4]['joint'] = 'joint6'`: PASS (judged against joint6's +-120). Should: still FAIL.
Rule 2 in the working tree has a check for each (rule2_matches_robot/check.py:200 and 215; read, not run), so neither arm should come out REPRODUCED; rule 3's own verdict and its 3b box are still wrong, and CONTRIBUTING says no rule leans on another's result. Fix in common, two lines: the joint by index from the corpus entry, the sign from `model.axis` against the frame's z. Label and measurement agree on the 31 stored dumps and on the gen-v3 YAM dump (checked), so parity holds.

**W4. A plan with a module missing passes on the joints it has.**
`d = stored_dump('yam')`; `d['modules'] = d['modules'][:-1]`.
Returns: PASS, joints 5 of 5 (unedited: FAIL, A6 no stop). Should: FAIL or NOT CHECKED naming joint6; `joints_total` is the robot's 6. Cause: check walks the dump's modules, not the robot's joints.

## Fails that should not fail (question 2 of EXO-641)

**W5. A joint of 360 deg or more fails when its dead wedge covers the reference.**
`d = stored_dump('ur5e')`; `link_23` stop_block `centre_deg += x` (shoulder_lift, +-360).
x = 164: passes, contacts [-329, 1]. x = 166, 170, 180, 194: `R3a stop travel undefined`. x = 196: passes, [-1, 329].
For every x the travel is one 330 deg arc that lies inside +-360 (x = 180: [-345, -15]). A 30 deg band of placements fails for no mechanical reason.
Same on a 400 deg joint: UR5e URDF shoulder_lift set to +-200 deg (`urdf_with_limits`), `link_23` stop `half_deg = 82.5`, `centre_deg = 168.00225 - 280` (travel [10, 190]): `R3a stop travel undefined`. Should: PASS.
Sawyer right_j6 (+-270.001), `plant_end_link(stored_dump('sawyer'), 348.00225 + x)`: x = 104 passes [-269, 61]; x = 106 fails by 1 deg; x = 200 fails; x = 255 passes [-60, 270]: all correct. x = 180: `stop travel undefined`; the verdict is right, the reason is not (the travel is [15, 345], 75 deg past +270).

**W6. A planner claim flips the verdict of unchanged geometry.**
`d = stored_dump('ur5e')`, unedited (A4 contacts +-165 inside +-360: passes). `d['planner_stop_windows_deg'] = {'A4': [195.0, 360.0]}` (or [100, 300], or [-360, -359]): A4 fails, `R3a overtravel past a URDF limit`, contacts [195, 525].
`planner_stop_windows_deg` is in dump.CLAIM_FIELDS (never a verdict's input). test_R3_19 (test_check.py:251 to 258) asserts this fail; I think that expected value is wrong. A malformed window (`[None, None]`, `[10.0]`, a string) makes `arm.stops()` raise TypeError or IndexError.

**One fix for W5 and W6: the travel in closed form, on any turn.**
The two blocks leave exactly one free arc. With m the joint stop's centre (168.00225), H = 7.5 + the link stop's half width, s the sign:
lower contact = s (m - centre_deg) + H; upper contact = lower + 360 - 2 H; both plus 360 k.
3a holds when some integer k puts both inside the limits; report k (the turn the recorder must read, rule 2's encoder zero). No walk, no bisection, no reference, no window in the verdict (the window stays as `planner_window_matches`); `no_travel` goes (H of 180 or more: the blocks fill the circle).
Checked: on the 160 stopped joints of the 31 stored dumps the formula equals the measured contacts within 1.2e-13 deg modulo a turn, and gives the same 160 verdicts; it passes every W5 case and fails Sawyer x = 106, 180, 200.

## Tried and correct
- A stop that engages radially but not axially: YAM `link_45` stop `z = [0.6, 4.2]`: radial 4.95, axial -1.0, `R3a stop does not engage`. `z = [-1.39, 0]`: axial 0.99, fails.
- Panda gen-v2 joint7 (capped to 330), stop turned 1.003 deg: passes; 1.004: fails by 0.00094 deg; no window needed.
- half_deg -8, 172.5, 180; inverted or zero-width URDF limits: FAIL.
- The real gen-v3 YAM dump (scores/gen-v3__criteria-v0__scorer-3/dumps/yam.plan.json, written 12:57 today, read from a copy): PASS 6 of 6; all six planner windows equal the measured contacts within 0.01 deg. YAM has no capped joint, so the off-midpoint branch is still untested on a real dump.

## Small
- `engages` compares without a tolerance: a block 1.4 mm tall (`z = [-1.4, 0]`) gives 0.9999999999999999 and fails; `r_out = 22.05` gives exactly 1.0 and passes.
- Panda gen-v2 with `end_link.status = 'refused'`: the reason says "nothing sits on its rotor (the last joint, no end link)"; the end link exists and was refused.
- A stop that does not engage still narrows 3b's box (`device_interval_deg` is the contacts whenever a block exists, stops.py:153): Sawyer `link_23` `r_out = 20.5`: box [-209, 121] though the joint turns freely.
