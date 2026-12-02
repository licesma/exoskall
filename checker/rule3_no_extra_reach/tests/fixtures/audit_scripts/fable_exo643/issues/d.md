Commit 7051a5b.

**W6.** `d = stored_dump('ur5e')`, geometry unedited: A4 (wrist_1, +-360) contacts +-165, passes. Add `d['planner_stop_windows_deg'] = {'A4': [195.0, 360.0]}` (or [100, 300], or [-360, -359]): A4 fails, `R3a overtravel past a URDF limit`, contacts [195, 525].
`planner_stop_windows_deg` is in `dump.CLAIM_FIELDS`: never a verdict's input. Here a claim fails an arm whose stops hold. test_R3_19 (test_check.py:251 to 258) asserts this fail; I think the expected value is wrong.
A malformed window (`[None, None]`, `[10.0]`, `'x'`) makes `arm.stops()` raise TypeError or IndexError.

**One fix for W5 and W6: the travel in closed form, on any turn.**
Two blocks leave exactly one free arc. With m the joint stop's centre (168.00225), H = 7.5 + the link stop's half width, s the measured sign:
lower contact = s (m - centre_deg) + H; upper = lower + 360 - 2 H; both plus 360 k.
3a holds when some integer k puts both inside the limits: k = ceil((lower limit - lower contact) / 360), then test the upper. Report k: the turn the recorder reads, rule 2's encoder zero. H of 180 or more: the blocks fill the circle, a named failure.
No walk, no bisection, no reference, no window in the verdict (keep `planner_window_matches` as information); `no_travel` and CONTACT_STEP_DEG go.

Checked: on the 160 stopped joints of the 31 stored dumps the formula equals the measured contacts within 1.2e-13 deg modulo a turn, with the same 160 verdicts; it passes every W5 case and fails Sawyer x = 106, 180, 200. Not checked: rules 2 and 4, which read the same rows.
