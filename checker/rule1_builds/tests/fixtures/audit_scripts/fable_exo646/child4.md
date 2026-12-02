## D. The tests: mutation run

Scratch copy of ea240ee; 91 single edits of check.py, link_body.py and provenance.py (13 constants changed, 78 comparisons flipped, conditions dropped, sub-checks deleted, early returns); the rule's 63 tests run on each (script and log: /tmp/exo646/scratch/mutate.py, mutate.log).

**54 of 91 caught (59 percent); 37 survive.** Every edit that switches off a whole step or sub-check is caught (the builder's claim holds). What is not held are thresholds and branches:

| Group | Survive | What survives | Test to add |
|---|---|---|---|
| Tolerances | 9 of 13 | CONNECT_TOL_MM 1e-2; TANGENT_TOL_DEG 5 and 89; SECTION_TOL_DEG 1 and 29; CONNECT_OVERLAP_MM 0.05; FRAME_TOL 0.1 and 1.9; PLATE_SEAT_TOL_MM 0.9. No constant is held from both sides: faults are planted far from the threshold (90 deg corners, 30 to 90 deg sections, 1 mm seats) | per constant, one case just inside (pass) and one just outside (fail): kink of 0.3 and 1 deg; section 0.05 and 0.2 deg off; link_56 cut to 0.3 and 0.7 mm of overlap (it flips between 3 and 4 mm of shortening); plate frame scaled by 1.0005; seat 0.05 and 0.2 mm off |
| Run records | 10 | rescue read from `events` alone or from `crash_without_seed` alone (tests plant both); status crash unread; failure list crash records unread; `tried < total` flipped; status partial unread; provenance never "no plan"; a crash or "no plan" counting in the headline; step 1 with `modules` unread | one test per seed key; status crash with an empty failure list; provenance of a crash dump and of a 4 of 32 search with `stopped_by_budget` False; status complete with `modules: []` |
| Placement | 2 | any two modules count as consecutive: no test puts a link on two modules that are not neighbours (the ghosts of R1-11, R1-12 are copies of link_56 by geometry) | plates of link_23 and link_45 swapped: "link_23: it joins module 2 to module 5" |
| Link body | 8 | arc end points unmeasured; only a segment's start section compared; a normal and its opposite told apart; pad to plate directly not accepted; plate frame orthonormality unread; seat at one insert only; a pad below the rotor face; joint stop left out of sub-check h | arc p1 moved 0.01 mm; section off at a segment's end only; a link with every normal negated passes; plate tilted 0.5 deg about the first insert's radius; pad z [-0.5, 7.5]; a link part planted in the landing module's joint stop |
| End link | 3 | declared fix 4 (last corpus joint, not last module) has no test that tells the two apart; an end link without mount pieces; the overhang | a seventh module with the end link on it; `pieces_xy: []` |
| Step 3 | 2 | a dump without a module record passes (README says it fails); one near equivalent | `d['module'] = None` |
| Numbers, information | 3 | `end_link` 'invalid' without a model; `connected` always True; a refused link's reason | assert them in R1-28, R1-01, R1-37 |

CHECKLIST: every line R1-01 to R1-45 has a test that fails when its whole sub-check is off. Weak or wrong lines: R1-23 asserts `corner_turn_deg > TANGENT_TOL_DEG` on a 90 deg corner; R1-29 and R1-34 plant both seed keys; R1-35 says the failure list is read "only to quote a crash message" while provenance.py:34 lets it decide, and the test does not look; R1-07's expected reason is not the one found. Add the nine cases of the "wrong verdicts" child issue as tests.

## E. Parity

`python3 -I checker/parity.py --rules 1 --details` on ea240ee: 31 of 31 the same (28 gen-v0, 3 gen-v2; Piper's stored card is a scorer failure, rule 1 passes its dump). The builder's own comparison (/tmp/exo636/verify_r1.py, pointed at the export) reproduces: 125 inputs, 0 differences. Rule 1 on all 33 stored dumps: 11 pass, 22 fail.

New since the builder's report: a real gen-v3 dump (YAM, scores/gen-v3__criteria-v0__scorer-3/dumps, no card yet). Rule 1: PASS, 5 of 5, end link planned and valid, 'native, stopped by budget'. None of the 168 stored placed links records a roll, so the roll branch of sub-check c is still unverified on real data.

The four declared differences are fixes, none a regression:
1. Reflected plate frame fails: fix. Its orthonormal half is untested.
2. No link list is no plan: fix (scorer-3 passed it at 0 of 5). Provenance still calls it 'native, finished', in the headline.
3. A link onto a module beyond the arm joints is reported: fix (was a KeyError).
4. End link on the last corpus joint, pad on the rotor face: fix; the first half is untested.

Aside, not rule 1's doing: at ea240ee the whole suite is 171 of 172. `checker.tests.test_package.Parity.test_run_card_of_a_stub` expects NOT CHECKED and gets FAILED, already at 7051a5b (rule 3 fails the arm). The working tree has uncommitted edits to that file: not judged.

## F. The builder's two questions (EXO-644)

1. **A link without `frame_a`: fail** (`R1 link not between consecutive modules`). All four adapters write it, no stored dump lacks it, it is the one place a label decides a verdict, and the end link without `frame_a` already fails.
2. **Crash evidence: status and solve only**; the failure list for the message text. Every crash record the adapters write also sets status crash or `solve.crashes` (tools/plan_dump.py 244, 261, 276 to 297, 621, 653, 817), `failures` is in CLAIM_FIELDS, and today's rule is uneven: a planted crash record fails, the seed's crash record left after the seed record is emptied passes.

## Unverified

- "Others silent" was measured with scorer-3's rules 1, 2, 3, 5 (the checker's rules 2 and 5 are stubs at ea240ee); rule 4 was not run.
- The bore through an end link's pad is the checker's model; no CAD of an end link exists.
- No CAD, no Fusion; proxies only.
- Whether a real planner process has ever died after writing an interim plan: not looked for; the path exists in the adapter's code.
