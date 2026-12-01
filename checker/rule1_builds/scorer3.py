"""Where rule 1's verdict, numbers and reasons sit on a stored scorer-3 card pair (v0: criteria
v0 card, v1: criteria v1 card of the same run). Used by checker/parity.py only; the rule's
builder keeps it in step with the names check() reports."""

# checker reason code -> scorer-3 code, where the checker renames one (none: rule 1 reports
# scorer-3's own codes)
CODE_MAP = {}


def stored_verdict(v0, v1):
    """'pass' or 'fail' as scorer-3 judged rule 1."""
    return 'pass' if v1['rules']['1']['pass'] else 'fail'


def stored_numbers(v0, v1):
    """Rule 1's numbers on the stored card, under the names check() reports them."""
    r = v1['rules']['1']
    return {'links_planned': r['links_planned'], 'links_needed': r['links_needed'],
            'end_link': r['end_link']}


def stored_codes(v0, v1):
    """Rule 1's reason codes on the stored card (sorted, with repeats)."""
    return sorted(v1['rules']['1'].get('codes', []))
