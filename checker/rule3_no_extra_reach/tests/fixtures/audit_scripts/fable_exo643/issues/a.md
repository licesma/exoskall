Commit 7051a5b. `check(arm, r3b_samples=0)`; arms built with checker.common.testing.

**W1. A revolute joint with an incomplete `<limit>` is taken for continuous.**
Base `forget_urdf_hash(stored_dump('yam'))`. URDF: a copy of YAM's with joint6's `lower="-2.0944"` removed (URDF default: 0), or its whole limit tag removed; passed as `urdf_path`.
Returns PASS, 6 of 6; A6 `urdf_limits_deg None`, class `turns`. Unedited: FAIL, A6 has no stop.
Should: A6 fails (0 to 120 deg, no stop); a revolute joint with no limit tag: a named failure or NOT CHECKED.
Cause: `is_continuous` (check.py:124) tests `urdf_lower_deg is None`; urdf.py:47 gives None unless both attributes exist. Owner: only a truly continuous joint has no limit. Fix: test the URDF type. No arm of the 29 stored dumps has such a joint today.

**W2. Placeholder limits judged as the robot's.**
`plant_end_link(stored_dump('arx_l5'))`; same on `'koch_v11'`.
Returns PASS 6 of 6 (contacts +-165 inside +-572.958 deg) and PASS 5 of 5 (+-165 inside +-180). The corpus notes call every limit of both a placeholder; rule 4 answers NOT CHECKED for them.
Should: NOT CHECKED with a named reason (owner to confirm). Today both fail only because gen-v0 plans no end link.

**W4. A module missing from the plan.**
`d = stored_dump('yam'); d['modules'] = d['modules'][:-1]`.
Returns PASS, joints 5 of 5. Should: FAIL or NOT CHECKED naming joint6, `joints_total` 6. Cause: check walks the dump's modules, not the robot's joints.

`plant_end_link(d, centre=348.00225)`: `m = d['modules'][-1]; d['end_link'] = {'name': 'end_' + m['label'], 'a': m['label'], 'status': 'planned', 'frame_a': {'R': m['R'], 't': m['t']}, 'pad': {'r': 26.0, 'z': [0.0, 8.0]}, 'stop_block': {'centre_deg': centre, 'half_deg': 7.5, 'r_in': 20.0, 'r_out': 26.0, 'z': [-3.6, 0.0]}, 'mount': None}`.
