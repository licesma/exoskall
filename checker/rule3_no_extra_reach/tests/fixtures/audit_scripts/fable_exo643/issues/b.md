Commit 7051a5b. `joint_stops` takes the joint from `modules[i].joint` (common/stops.py:118) and the turning direction from the dumped `axis_sign` (stops.py:129, 143). The model measures both (model.py:71 to 76).

**a. The sign.** `d = stored_dump('yam', 'gen-v2')`; `d['modules'][1]['axis_sign'] = 1` (was -1); `link_A23` stop_block `centre_deg = 2 * 168.00225 - 93.00220905677705`.
Returns PASS; A2 (joint2, 0 to 210 deg) contacts [0, 210].
The frame is untouched: its z points against the URDF axis (measured sign -1). With that sign the same two blocks give contacts [-210, 0] (`stop_contacts`, sign -1): the device turns 210 deg below the lower limit. Should: FAIL, overtravel 210.

**b. The joint.** `d = stored_dump('yam', 'gen-v2')`; `link_A56` stop_block `half_deg -= 30` (travel +-120 on joint5, +-90): FAIL overtravel, correct. Then `d['modules'][4]['joint'] = 'joint6'`: PASS (judged against joint6's +-120). Should: still FAIL.

Rule 2 in the working tree has a check for each (rule2_matches_robot/check.py:200 and 215; read, not run), so neither arm should come out REPRODUCED. Rule 3's own verdict and its 3b box are still wrong, and CONTRIBUTING says no rule leans on another's result.

Fix, in common (EXO-613 owner): the joint by index from the corpus entry; the sign from `model.axis` against the frame's z. Label and measurement agree on all 31 stored dumps and on the gen-v3 YAM dump (checked), so parity holds.
