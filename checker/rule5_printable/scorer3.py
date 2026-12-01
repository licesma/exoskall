"""Where rule 5's verdict, numbers and reasons sit on a stored scorer-3 card pair (v0: criteria
v0 card, v1: criteria v1 card of the same run). Used by checker/parity.py only; the rule's
builder keeps it in step with the names check() reports."""

# checker reason code -> scorer-3 code, where the checker renames one: none. scorer-3's six codes
# are kept; the checker's three new ones ('R5 outlines disagree', 'R5 bend over 135 deg',
# 'R5 part not on its modules') have no scorer-3 counterpart and occur on no stored dump.
CODE_MAP = {}


def stored_verdict(v0, v1):
    """'pass' or 'fail' as scorer-3 judged rule 5."""
    return 'pass' if v1['rules']['5']['pass'] else 'fail'


def stored_numbers(v0, v1):
    """Rule 5's numbers on the stored card, under the names check() reports them: per link
    (the end link included) by name."""
    links = v1['rules']['5'].get('links') or []
    web, ring, bend_r, wall, cov = {}, {}, {}, {}, {}
    for L in links:
        n = L['name']
        if 'web_min' in L:
            web[n] = L['web_min']
        if L.get('rings'):
            ring[n] = min(r['ring'] for r in L['rings'])
        if L.get('bends'):
            bend_r[n] = min(b['r'] for b in L['bends'])
            wall[n] = min(b['inside_wall_r'] for b in L['bends'])
        if 'screws_covered' in L:
            cov[n] = len(L['screws_covered'])
    return {'web_min_mm': web, 'ring_min_mm': ring, 'bend_r_min_mm': bend_r,
            'bend_wall_min_mm': wall, 'screws_covered': cov}


def stored_codes(v0, v1):
    """Rule 5's reason codes on the stored card (sorted, with repeats)."""
    return sorted(v1['rules']['5'].get('codes', []))
