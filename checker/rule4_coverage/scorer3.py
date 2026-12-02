"""Where rule 4's verdict, numbers and reasons sit on a stored scorer-3 card pair (v0: criteria
v0 card, v1: criteria v1 card of the same run). Used by checker/parity.py only; kept in step
with the names check() reports."""

# checker reason code -> scorer-3 code, where the checker renames one
CODE_MAP = {
    'R4 covered share under 95 percent': 'R4 C_pose (collision-free) under 95 percent',
    'R4 not checked: placeholder URDF limits': 'R4 not scoreable: placeholder URDF limits',
    'R4 a joint cannot move': 'R4 not evaluated',
}


def stored_verdict(v0, v1):
    """'pass', 'fail', or 'not checked' (placeholder URDF limits) as scorer-3 judged rule 4."""
    r = v1['rules']['4']
    if r.get('scoreable') is False:
        return 'not checked'
    return 'pass' if r['pass'] else 'fail'


def stored_numbers(v0, v1):
    """Rule 4's numbers on the stored card, under the names check() reports them."""
    r = v1['rules']['4']
    out = {'covered_share': r.get('value'), 'targets': r.get('targets'),
           'home_in_collision': r.get('home_in_collision'),
           'unresolved_share': r.get('unresolved_share')}
    ci = r.get('ci95')
    if ci:
        out['ci95_low'], out['ci95_high'] = ci[0], ci[1]
    return out


def stored_codes(v0, v1):
    """Rule 4's reason codes on the stored card (sorted, with repeats)."""
    return sorted(c for c, n in (v1.get('reason_code_counts') or {}).items()
                  if c.startswith('R4 ') for _ in range(n))
