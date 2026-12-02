Commit 7051a5b.

**E. Parity.** `checker/parity.py --rules 3 --details`, rerun: 31 arms; verdicts and numbers the same on all, 3b shares included; 19 codes the same, 12 differ; 203 s.
The 12 are one relabel: the last joint, nothing on its rotor, range 360 deg or more. Scorer-3 took "(last joint)" from a criteria v0 sentence written only for joints under 360 deg (tools/score_arm.py:2377 to 2380, 3915 to 3917). Same joint, same verdict: a fix, not a regression.
Improve: teach `scorer3.stored_codes` this relabel, so parity reads zero and `--strict` can guard the rule.

**F. The four questions (EXO-641)**
1. Print margin: yes, in the planner (0.5 deg is 0.2 mm at r 24). The checker keeps "not past the limit" and reports each joint's margin.
2. Any turn: yes. The stop cannot know the turn. Pass when the arc fits on some turn, report the turn. It also takes the planner's window out of the verdict.
3. Gripper mesh: not before the cards are re-scored at the switch-over (parity). Then add it and say so in the model sentence; without it the share is optimistic.
4. Pad chord: not a 3a failure. The builder sketches the stop on its own and joins it whole, whatever the pad outline (fusion_scripts/BuildArm/BuildArmGen.py:980 to 988), so the contacts are as measured; the planner refuses a chord within 1.0 mm of the stop (sweepgen.py:609 to 612). An overhanging block is a print question: rule 5. Drop the NOT_COVERED sentence on it.

**Unverified.** Nothing run in Fusion (question 4 is from reading the code). Rules 1 and 2 not run on the edited arms. The closed form compared on stored dumps and my cases only. No stored gen-v3 dump has a capped joint. Codex's result and EXO-653 not read.
