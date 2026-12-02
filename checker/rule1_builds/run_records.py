"""What the dump's run records say about how the judged plan came to be.

The adapter (tools/plan_dump.py) writes, beside the plan, `status`, a `seed` record (the first
module it seeded, if any), a `solve` record (the search: sign combinations, crashes, budget,
how the search ended) and a failure list. These are the RUN's records; what the planner says of
its own plan (refusal list, plan status, coverage) is not read. Every function here reads only
`status`, `seed` and `solve`; the failure list is read for its messages, as explanation only.

    holds_a_plan     the one definition of "the dump holds a plan"
    missing_records  which of the records the adapter always writes are absent
    rescued_by_seed  the plan exists only because the adapter seeded the first module
    crash_messages   the generator raised: status crash or a crashed sign combination
    died             the planner process exited with a status other than 0 (its run record)
    interim          a candidate written while the search ran, never returned as the result
    search_state     finished, stopped by budget, or unknown
    provenance       the information block of every rule 1 result

Why `stopped_by_budget` marks the returned plan: the gen-v0 and gen-v1 adapters write each
better candidate as 'partial' during the sweep (plan_dump.py GenV0Adapter.run) and record
`solve.stopped_by_budget` only once the sweep has ended, just before the final write; the
gen-v2 and gen-v3 adapters write the plan only after the planner returned, with the same
record. Every stored final dump (gen-v0 to gen-v3) has it; the provisional gen-v1 dumps of
runs that were stopped (/tmp/exo535/old) do not.

Source: score_arm.provenance (tools/score_arm.py at df7949b), rewritten (EXO-636 fix round,
owner's decisions of 2026-12-01): crashes from status and solve only; a missing run record is
unknown, never "native"; the budget is information, a plan not returned is a failure.
"""

PLAN_STATUSES = ('complete', 'partial')     # the statuses of a dump that holds a plan
RUN_RECORDS = ('seed', 'solve')             # what the adapter writes on every run that starts
SEED_FIELDS = ('crash_without_seed', 'events')   # what its seed record always says (every
                                            # stored dump, gen-v0 to round 4): a seed record
                                            # without them says nothing (EXO-880: an emptied
                                            # record turned a rescued plan into a PASS)
SEED_CRASH_WHERE = 'first module seed'      # the adapter's failure record of its own seed
UNKNOWN = 'unknown'


def holds_a_plan(dump):
    """Does the dump hold a plan: status complete or partial, modules, and a link list?"""
    return (dump.get('status') in PLAN_STATUSES and bool(dump.get('modules'))
            and isinstance(dump.get('links'), list))


def missing_records(dump):
    """The run records (RUN_RECORDS) the dump lacks, a seed record without its SEED_FIELDS
    counted as lacking: without them nothing says how the plan was made."""
    return [k for k in RUN_RECORDS if not isinstance(dump.get(k), dict) or (
        k == 'seed' and any(f not in dump[k] for f in SEED_FIELDS))]


def rescued_by_seed(dump):
    """True when the seed record says the adapter seeded the first module (gen-v0 first_hint,
    EXO-524): either of its two fields; None when there is no seed record, or one without its
    SEED_FIELDS (it says nothing either way)."""
    seed = dump.get('seed')
    if not isinstance(seed, dict) or any(f not in seed for f in SEED_FIELDS):
        return None
    return bool(seed.get('crash_without_seed') or seed.get('events'))


def crash_messages(dump):
    """The generator's crashes, as messages ([] when it did not crash). A crash is status
    'crash' or a crashed sign combination in `solve.crashes`; the messages come from those
    records and from the failure list's crash records (explanation only)."""
    solve = dump.get('solve') if isinstance(dump.get('solve'), dict) else {}
    crashes = [c for c in solve.get('crashes') or [] if isinstance(c, dict)]
    if dump.get('status') != 'crash' and not crashes:
        return []
    said = [str(f.get('message'))[:200] for f in dump.get('failures') or []
            if isinstance(f, dict) and f.get('kind') == 'crash'
            and f.get('where') != SEED_CRASH_WHERE and f.get('message')]
    said += ['sign combination %s: %s' % (c.get('k'), str(c.get('error'))[:200])
             for c in crashes]
    return said or ['status %s' % dump.get('status')]


def died(returncode):
    """Did the planner process die: an exit status other than 0 in its run record
    (checker.common.arm.LoadedArm.returncode; None, no record, says nothing)? tools/plan_dump.py
    catches every planner exception and exits 0, so any other status is a process that did not
    finish: a signal, the interpreter killed, an error outside the adapter."""
    return returncode is not None and returncode != 0


def interim(dump):
    """Is this plan a candidate the search wrote while running, never returned as its result?
    True when the dump holds a plan but its solve record does not say how the search ended
    (no `stopped_by_budget`)."""
    solve = dump.get('solve')
    return holds_a_plan(dump) and isinstance(solve, dict) and 'stopped_by_budget' not in solve


def search_state(dump):
    """'finished' (every sign combination solved in full), 'stopped by budget', or UNKNOWN
    (no solve record, or its counts missing)."""
    solve = dump.get('solve')
    if not isinstance(solve, dict):
        return UNKNOWN
    tried, total = solve.get('combos_tried'), solve.get('combos_total')
    known = isinstance(tried, int) and isinstance(total, int)
    if solve.get('stopped_by_budget') or dump.get('status') == 'partial' or (
            known and tried < total):
        return 'stopped by budget'
    return 'finished' if known else UNKNOWN


def provenance(dump, killed_at_s=None, returncode=None):
    """Where the judged plan came from (information, never the verdict): `label` 'no plan', or
    'native' / 'rescued' / 'seed unknown' and the search state; the search record (sign
    combinations solved in full of the total, real CPU against the budget and by how much it
    went over, gen-v3's work units); whether the run was killed (`killed_at_s`) and the
    process's exit status (`returncode`, None without a run record)."""
    solve = dump.get('solve') if isinstance(dump.get('solve'), dict) else {}
    rescued = rescued_by_seed(dump)
    if not holds_a_plan(dump):
        label = 'no plan'
    else:
        origin = 'seed unknown' if rescued is None else 'rescued' if rescued else 'native'
        label = '%s, %s' % (origin, search_state(dump))
    cpu, budget = dump.get('cpu_s'), solve.get('budget_s')
    over = (cpu - budget) if isinstance(cpu, (int, float)) and isinstance(
        budget, (int, float)) else None
    return {'label': label, 'rescued': rescued, 'crashed': bool(crash_messages(dump)),
            'interim': interim(dump), 'killed_at_s': killed_at_s, 'returncode': returncode,
            'search': {'state': search_state(dump),
                       'combos_fully_solved': solve.get('combos_tried'),
                       'combos_total': solve.get('combos_total'),
                       'stopped_by_budget': solve.get('stopped_by_budget'),
                       'cpu_s': cpu, 'budget_s': budget,
                       'budget_clock': solve.get('budget_clock'),
                       'cpu_over_budget_s': over,
                       'budget_units': solve.get('budget_units'),
                       'work_used': solve.get('planner_work')}}
