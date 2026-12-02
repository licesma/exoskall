"""Where rule 1's verdict, numbers and reasons sit on a stored scorer-3 card pair (v0: criteria
v0 card, v1: criteria v1 card of the same run). Used by checker/parity.py only; the rule's
builder keeps it in step with the names check() reports."""

ONE_BODY_S3 = 'R1 link not one connected body'

# checker reason code -> scorer-3 code. scorer-3 gave one code to every problem of a link's
# body; the checker names each sub-check (README "Failure reasons").
CODE_MAP = {
    'R1 rescued by the adapter seed': 'R1 crash: first-joint seed (first_hint, EXO-524)',
    'R1 plan not returned': 'R1 timeout',
    'R1 URDF not verified': 'R1 plan made for another URDF',
    'R1 centre line broken': ONE_BODY_S3,
    'R1 sharp corner': ONE_BODY_S3,
    'R1 section not the one swept': ONE_BODY_S3,
    'R1 plate not seated': ONE_BODY_S3,
    'R1 link runs into its own module': ONE_BODY_S3,
    'R1 part dimensions differ from the doc': ONE_BODY_S3,
    'R1 second body not seated': ONE_BODY_S3,
}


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
