**Verdict: needs rework.** At `1a21f22`, rule 2 passes a detached gripper mount and a joint with no physical zero. It also rejects a correctly registered flange and a stop with two reachable contacts.

## MUST FIX

Each edit below starts from an independent copy of gen-v2 YAM or Panda unless stated otherwise. The scratch script runs them through the public `check(arm)` entry point. [Executable reproductions](/tmp/codex_exo/scratch_rule2/rule2_repros.py)

| Finding | Reproduction, actual result, and required change |
|---|---|
| **A matching frame substitutes for physical attachment.** | On YAM set `end_link.mount.z[0]=20`. The pad ends at 8 mm. A 12 mm air gap gets **PASS**, expected **FAIL**. Independently, `mount.pieces_xy=[[]]` also passes with zero mount primitives. Require a positive-volume mount connected to rotor material, and reconcile the outline with the solids used by the checker. `check.py:389,413,418`, `common/model.py:310`. |
| **Flange registration tests the wrong material.** | On `drilled_panda()`, replace the outline and pieces with one centered 14 mm square. All five bore centers are in air. **PASS**, expected **FAIL**. Conversely, remove `outline_xy` and use four rectangles forming a 64 mm square plate with an 8 mm central opening. All five centers are supported and within `6e-15` mm of target. **FAIL** solely for `flange outside the mount face`, expected **PASS**. Register the flange by its plane and features. Require material at each drilled feature and allow a central aperture. The existing positive test already puts the pin outside every piece. `check.py:437,508`, `tests/test_gripper_mount.py:193`. |
| **The device supplies its own target normal.** | On Panda rotate fixed `panda_joint8` by 30° about x and update `flange_from_tip` consistently. Checker FK measures 30° between the flange and mount normals. Rule 2 reports **0° and PASS**, expected **FAIL**. Derive the target normal from the robot’s flange convention and evaluate outward sense separately. An unreadable direction also suppresses independent failures: the synthetic OMX case with one of four required bores returns **NOT CHECKED**, expected **FAIL**. `common/flange.py:62`, `check.py:356,455`. |
| **A stop can float or have zero volume.** | On YAM change `end_link.stop_block.z` to `[-3.6,-1.4]`. It clears the pad by 1.4 mm and lies outside the fused disk. Alternatively set only `half_deg=0`. Each gets **PASS**, expected **FAIL**. Require a solid connected to the rotor carrier before measuring partner overlap. `common/stops.py:51`, `common/model.py:276`. |
| **A planner hint changes whether a real contact exists.** | On Panda set `links[3].stop_block` to `centre_deg=138.00225, half_deg=147.5`, keeping its other fields. **FAIL** solely for no contact angle. The checker’s own `stop_contacts` from −150° finds −175° and −125°, both inside the URDF limits. Adding only `planner_stop_windows_deg={'A4':[-175,-125]}` changes it to **PASS**. Both should pass. Solve the angular contact interval independently of the hint. `common/stops.py:135,140`. |
| **The notch alternative fails in both directions.** | On YAM remove `links[0].stop_block` and set `index={'made_up':True}` on that link. **PASS**, expected **FAIL**. Separately give the end link the tested pad-rim notch at 0° and set its stop’s `r_out=20.5`. **FAIL** solely for disengagement, expected **PASS** under 2b. Validate a supported physical feature with a finite location, and accept either valid reference. `check.py:304,327`. |
| **One joint borrows another’s zero.** | On YAM rename the last module `A1` and remove `end_link.stop_block`. **PASS** with six references, expected **FAIL**. Scorer-3 fails this same edit. `common/stops.py:123` looks up the first matching label. Use the measured module index. Also iterate corpus joints in 2b: popping the last module currently reports `encoder_zero_pass=True` for five of six joints, although 2a fails. `check.py:286`. |
| **Invalid axes and dimensions pass.** | On YAM add `0.005 * row[0]` to `row[2]` in each row of the last module’s `R`, then copy `R` to `end_link.frame_a.R`. The axis tilts 0.2865° but reports zero home error and **PASS**. Independently, first `axis_sign=1.5`, `module.stator_r="NaN"`, and `module.pad_t=999` each pass. All should fail. Validate finite rigid frames, exact signs and documented dimensions, including plate thickness. `check.py:215,243,263`, `common/module.py:78,90`, `tools/plan_dump.py:186`. |

## SHOULD FIX

`check.py:112` reads as the rule. Keep that entry point. Move the implementation starting at line 185 into `axes.py`, `encoder_zero.py` and `gripper_mount.py`. Have the shared stop measurement return its measured carrier once, eliminating the second lookup at line 322. Keep `scorer3.py` as the parity mapping. Replace the stale card text at line 104: `BuildArmGen.py:1810` calls the planned end-link builder, whose execution in Fusion is unverified.

Keep optional claims out of error handling. On otherwise passing YAM, `end_mount.t=[1,2]` raises `IndexError` instead of preserving **PASS**. Setting the first module’s joint to `nonexistent` raises `KeyError` after 2a has identified the mismatch. Return the named failure and skip dependent measurements. `check.py:377`, `common/stops.py:119`.

Make the following implementation choices visible together so the owner can assess their effects.

| Area | Choices affecting the verdict |
|---|---|
| Module and axes | Absolute `0.001` per documented numeric field. Corpus order, revolute/continuous only. Home limits `1e-6` rad and `0.001` mm. Posed limits 10× larger, 25 uniform samples, seed 536, finite limits inset 0.5°, full turns sampled over ±180°. Rotor attachment requires origin agreement within `0.001` mm and three basis-column dots ≥ `1−1e-9`. `check.py:33`, `common/joint_ranges.py:48`, `common/model.py:111`. |
| Zero | First matching planned carrier. At least 1 mm overlap both radially and axially. Window tolerance 0.01°, then midpoint and zero, contact walk 0.25° with 60 bisections. Four rotor positions and the built encoder offset correctly remain informational. `common/stops.py:23,36,79,135`. |
| Mount | Home only, top face at maximum z, module +z outward, plane tolerance 0.1 mm, normal tolerance `0.001` rad. Outward projection under 1 mm is unknown. Clearance probe has **20 mm radius**, 20 mm length, 0.1 mm offset, ordinarily 0.05 mm erosion on device solids. Hole/pin centers get 0.1 mm tolerance. Only the 50 mm circle is tabulated. Clocking uses the next cyclic flange axis and half-spacing for bolts. Holes without a corpus pattern are informational. `check.py:39,388,471,490`, `iso9409.py:23,47,61`. |

## COULD

For a posed-axis failure, report the joint and sampled pose that produced each maximum. `check.py:263` currently retains only two scalars, potentially from different joints.

## Mutation tests and parity

**45/45 baseline tests passed. The suite killed 8/21 targeted mutations (38%).** All 27 checklist IDs have named tests. Thirteen mutations survived individually:

- Reduce 25 poses to one, replay only home, suppress missing-module detection, suppress extra-module detection, or loosen home angular tolerance to `1e-4` rad.
- Accept any positive stop overlap, check flange height on only one side, loosen face tolerance to 1 rad, or shrink either probe radius or length to 1 mm.
- Drop hole-count equality, widen pattern tolerance to 1 mm, or import rule 4 by absolute path.

Add a posed-only fault, a fifth hole on an otherwise correct pattern, isolated probe obstructions near each boundary, and cases immediately either side of each threshold. R2-27’s AST check examines only relative imports. [Mutation results](/tmp/codex_exo/scratch_rule2/mutants.XExcMF/mutation-results.txt) · [Additional mutations](/tmp/codex_exo/scratch_rule2/additional_mutants.py)

Strict parity on Python 3.9 matched **28/28** comparable gen-v0 cards. PiPER’s stored card is a scorer failure. On Python 3.15, three posed-angle numbers differed by under `4e-9` rad, with identical verdicts and codes. Direct scorer-3 comparison matched all three compressed gen-v2 dumps. Removing declared mounts, checking module disagreement and missing modules, distinguishing unknown direction, and splitting reason codes are justified. Extending notch eligibility is justified for physical features. The duplicate-label regression came from switching to shared stop rows.

## Owner questions and verification limits

- **Blank face:** Keep PASS under the current conditional wording. If a named pattern must accept the gripper as printed, explicitly require drilling it.
- **Pin clocking:** Store a maker-verified pin direction per flange variant. Agreement with UR `tool0` establishes a frame convention; it does not locate every maker’s pin.
- **Gen-v3 evidence:** EXO-637 records this as unverified. Preserve one genuine drilled dump and one notch-bearing dump as acceptance fixtures.

The export contains neither genuine gen-v3 end-link dumps nor stored gen-v2 scorecards. Hardware clocking, encoder calibration and Fusion execution were unverified.