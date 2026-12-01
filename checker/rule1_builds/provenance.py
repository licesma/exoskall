"""How the judged plan came to be, from the dump's run records (status, seed, solve), never from
the planner's account of its plan.

    rescued_by_seed   the plan exists only because the adapter seeded the first module
    crash_messages    the unmodified generator raised (status crash, a crashed sign combination,
                      a crash record other than the first-module seed)
    search_stopped    the search did not finish every sign combination (the budget stopped it)
    provenance        the information block every rule 1 result carries

The failure list is read only for crash records, which the adapter writes when the generator
raises (tools/plan_dump.py); every one of them also shows in `status` or `solve.crashes`, so an
emptied failure list hides no crash (CHECKLIST R1-29, R1-35). A rescue is the seed record alone:
the first-module seed's own crash record is not counted again as a crash (R1-42).

Source: score_arm.provenance (tools/score_arm.py at df7949b, line 1508), same keys and values.
"""

PLAN_STATUSES = ('complete', 'partial')     # statuses a dump with a plan carries
SEED_CRASH_WHERE = 'first module seed'      # the adapter's record of the seed it supplied


def rescued_by_seed(dump):
    """True when the adapter seeded the first module (gen-v0 first_hint, EXO-524): without that
    seed the unmodified generator raises on this arm."""
    seed = dump.get('seed') or {}
    return bool(seed.get('crash_without_seed') or seed.get('events'))


def crash_messages(dump):
    """The messages of the generator's crashes ([] when it did not crash): the crash records
    other than the first-module seed, else the status when that alone says crash."""
    records = [f for f in dump.get('failures') or [] if f.get('kind') == 'crash' and
               f.get('where') != SEED_CRASH_WHERE]
    crashed = (dump.get('status') == 'crash' or bool((dump.get('solve') or {}).get('crashes'))
               or bool(records))
    if not crashed:
        return []
    return [f['message'][:200] for f in records] or ['status %s' % dump.get('status')]


def search_stopped(dump):
    """True when the search did not solve every sign combination in full: fewer tried than
    the total (or either unknown), status partial, or stopped_by_budget recorded."""
    solve = dump.get('solve') or {}
    tried, total = solve.get('combos_tried'), solve.get('combos_total')
    return (tried is None or total is None or tried < total or dump.get('status') == 'partial'
            or bool(solve.get('stopped_by_budget')))


def provenance(dump):
    """Where the judged plan came from (information, never the verdict): 'native' or 'rescued',
    'finished' or 'stopped by budget' (or 'no plan'), the search record, and whether the plan
    counts in the headline (native and not crashed)."""
    solve = dump.get('solve') or {}
    tried, total = solve.get('combos_tried'), solve.get('combos_total')
    rescued, cut, crashed = rescued_by_seed(dump), search_stopped(dump), bool(crash_messages(dump))
    if dump.get('status') not in PLAN_STATUSES or not dump.get('modules'):
        label = 'no plan'
    else:
        label = '%s, %s' % ('rescued' if rescued else 'native',
                            'stopped by budget' if cut else 'finished')
    return {'label': label, 'rescued': rescued, 'cut_short': cut, 'crashed': crashed,
            'combos_tried': tried, 'combos_total': total,
            'search': {'combos_fully_solved': tried, 'combos_total': total,
                       'cpu_s': dump.get('cpu_s'), 'budget_s': solve.get('budget_s'),
                       'stopped_by_budget': cut},
            'counts_in_headline': label != 'no plan' and not rescued and not crashed}
