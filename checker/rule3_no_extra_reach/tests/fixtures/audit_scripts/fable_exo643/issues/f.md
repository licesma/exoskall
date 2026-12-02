Commit 7051a5b. Each: where, effect.

**In the verdict**
- "Continuous" means the parser found no lower and upper (check.py:124, urdf.py:47): W1.
- The turn: planner window midpoint if inside the limits within WINDOW_TOL_DEG 0.01, else mid-range, else zero (stops.py:134 to 146): a claim in the verdict, false fails on 360 deg joints (W5, W6).
- The joint and the turning direction come from two dump labels (stops.py:118, 129): W3.
- Placeholder limits are judged as real: W2.
- A joint counts once per dump module, not per robot joint: W4.
- OVERTRAVEL_TOL_DEG 1e-6 deg (check.py:37): numerical only; any planned overtravel fails; no print margin (question 1).
- STOP_ENGAGE_MIN_MM 1.0 mm radial and axial (stops.py:26), shared with rule 2: the owner said "physically engage", the number is the audits'.
- A stop is a `stop_block` on the planned link or end link measured on the rotor (stops.py:31); a notch or a refused link is not. Agrees with the owner.
- The joint stop is the checker's own 15 deg sector at 168.00225 (module.py:35), never the dump's. Right.
- Contacts by a 0.25 deg walk and 60 bisections (stops.py:23): exact to 1e-13 here.
- No plan is FAIL (check.py:102), as rules 2 and 5; rule 4 says NOT CHECKED.

**Information only**
- 3b: 1000 poses, seed 5353, 5 witnesses, box narrowed to the stop travel, self-collision only, YAM without its gripper. Never the verdict, as the owner asked; "not computed" is never a pass.
- Class, range lost, dead wedge, pad chord.

**Misplaced**
- In the verdict, should not be: the planner window; `R3a stop travel undefined` (an artefact of where the search starts).
- Not in the verdict, should be: nothing the owner's words ask for. The pad chord is not (question 4).
