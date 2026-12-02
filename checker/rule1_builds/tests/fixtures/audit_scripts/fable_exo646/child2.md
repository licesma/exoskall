## A. Is `check(arm)` the owner's rule, no more and no less?

In the main it is: the eight steps are the decisions of 2026-12-01, the count and topology come from the corpus entry, labels are not read, a budget stop passes, the provenance is information. Below, every choice the code makes that the owner did not, with its effect (file:line at ea240ee; reproductions in the "wrong verdicts" child issue).

### What counts as connected
| Choice | Where | Effect |
|---|---|---|
| Two pieces share material when any pair of convex proxies still meets after each loses 0.25 mm (CONNECT_OVERLAP_MM 0.5) | common/collision.py:260, check.py:41 | a 0.7 mm sliver is a joint (false pass 3) |
| Only pad and plate must be in one component | link_body.py:113 | the ribbon may float when pad and plate touch (false pass 1; 61 of the 168 stored links are of that kind; every one of the 168 also holds through its ribbon at 1 mm, so requiring the ribbon changes no stored verdict) |
| The stop block, the screw heads and the fused top are not part of the body judged | check.py:267 | a detached stop block passes (false pass 5) |
| End link: a different definition, face contact within CONNECT_TOL_MM (one sided) and every vertex inside the pad radius | check.py:412, link_body.py:191 | mount over the bore or below the pad passes (false pass 4); a wider mount fails (false fail 9) |
| A corner is judged joint by joint, TANGENT_TOL_DEG 0.5, no length | link_body.py:67 | zero-length or micron straights hide a corner (false pass 2) |
| A normal and its opposite are one section; a recorded roll is honoured for every generator version | link_body.py:37, common/ribbon.py:42 | none seen; gen-v0's builder sweeps without twist, so a `roll_rad` in a gen-v0 dump would be believed |
| Plate frame a rotation within FRAME_TOL 1e-6; module frames and `frame_a` are not tested | check.py:343 | a reflected module frame passes rule 1 and scorer-3's rules 2, 3, 5 (`m['R'] = [[-r[0], r[1], r[2]] for r in m['R']]` on A3, link_34's frame_a with it): the model then builds that module's stop and actuator mirrored |
| Plate seat: the mating face only, 0.1 mm at three inserts; pad: the underside only | check.py:355, 366 | pad top and plate free face are free (false pass 7) |

### What counts as a plan, a crash, a rescue, complete
| Choice | Where | Effect |
|---|---|---|
| Plan: status complete or partial, modules, a link list | check.py:122 | provenance.py:57 uses another definition (no link list: `R1 no plan` beside provenance 'native, finished', counts_in_headline True) |
| Crash: status crash, `solve.crashes`, or any crash record of the failure list but the seed's | provenance.py:29 | the failure list decides a verdict, against check.py:18 and CHECKLIST R1-35; a planner process that died (run.json returncode) is not a crash (false pass 6) |
| Rescue: `seed.crash_without_seed` or `seed.events`; a dump with no seed or solve record at all is "native" | provenance.py:22 | `d['solve'] = d['seed'] = d['failures'] = None` passes, 'native, stopped by budget'. Every adapter writes both records: their absence should fail or be NOT CHECKED |
| "Unmodified generator" is: no adapter seed, no crash, no kill | check.py:136 | nothing in the dump identifies the generator's code (`planner` is tag, root, adapter: labels). The step name promises more than it can see; have tools/plan_dump.py record the export's commit, or rename the step |
| "Within the budget" is never measured; only the runner's hard kill fails (`R1 timeout`) | check.py:149 | the first real gen-v3 dump (YAM, scores/gen-v3__criteria-v0__scorer-3/dumps, written 12:57 today) passes rule 1 with cpu_s 3946 against budget_s 1800 (its own clock: 2352 of 2700 work units). Owner question below |
| A missing `urdf_sha256` is taken as "made for this URDF" | common/arm.py:50 | a dump without the hash passes step 1 |
| Complete: one planned link per corpus pair; refused records only name an empty pair | check.py:239 | a refused record beside a valid link of the same pair passes; with one refusal anywhere every empty pair reads "refused" |
| A link without `frame_a` is placed by its label | common/model.py:168 | builder's question 1; the end link without `frame_a` already fails |
| Module record: absent fails, extra fields ignored, 1e-3 | check.py:158 | as decided |
| `R1 timeout` fails a complete valid plan written before the kill | check.py:149 | consistent with "returned within the budget"; say so in the README |

### Verdict against information
- In the verdict, should not be: the end link mount's overhang beyond the pad radius.
- Information, should be in the verdict: a link placed by its label (model note), if the owner says fail.
- Information that is missing: whether the plan came back within its budget (cpu_s and budget_s are printed, nothing says "over").

### Between the rules
- Nothing here belongs to rule 2: step 8 keeps to refused, on its rotor, one body.
- No rule has: plate and pad thickness; a stop block's attachment to its link; module frames being rotations (proposal: `rotation_errors` moves to common/transforms.py; rule 1 step 4 or rule 2a applies it to every module frame).
- Thin sections (0.6 mm thick, 1 mm wide) pass rule 1 by design; scorer-3's rule 5 has the minimum body 25.0 x 7.8: confirm the rule 5 builder kept it.

### Owner question added by this check
Does a plan that came back after its budget fail rule 1 ("returned within the budget"), and on which clock (CPU seconds, or gen-v3's work units)? Today it passes and nothing flags it.
