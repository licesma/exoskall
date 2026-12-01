"""Where rule 3's verdict, numbers and reasons sit on a stored scorer-3 card pair (v0: criteria
v0 card, v1: criteria v1 card of the same run). Used by checker/parity.py only; the rule's
builder keeps it in step with the names check() reports."""

# checker reason code -> scorer-3 code, where the checker renames one (none yet)
CODE_MAP = {}


def stored_verdict(v0, v1):
    """'pass' or 'fail' as scorer-3 judged rule 3 (its verdict is 3a)."""
    return 'pass' if v1['rules']['3']['pass'] else 'fail'


def stored_numbers(v0, v1):
    """Rule 3's numbers on the stored card, under the names check() reports them."""
    r3a = v1['rules']['3'].get('3a') or {}
    joints = r3a.get('joints') or []
    out = {'joints_passing': sum(1 for j in joints if j.get('passes')),
           'joints_total': len(joints),
           'overtravel_deg': [j.get('overtravel_deg') for j in joints]}
    r3b = v1['rules']['3'].get('3b') or {}
    if r3b.get('computed'):
        out['robot_also_reaches_share'] = r3b.get('share_robot_also_reaches')
    return out


def stored_codes(v0, v1):
    """Rule 3's reason codes on the stored card (sorted, with repeats)."""
    return sorted((v1['rules']['3'].get('3a') or {}).get('codes', []))
