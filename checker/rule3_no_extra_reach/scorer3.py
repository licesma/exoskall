"""Where rule 3's verdict, numbers and reasons sit on a stored scorer-3 card pair (v0: criteria
v0 card, v1: criteria v1 card of the same run). Used by checker/parity.py only; kept in step
with the names check() reports.

One relabel is taught here (`stored_codes`), the checker's fix (README "Parity with
scorer-3"): the checker names the last joint by what is on its rotor. Scorer-3 took "(last
joint)" from a criteria v0 sentence it wrote only for joints under 360 deg and only when no
record named the joint, so:
  * a last joint of 360 deg or more with nothing on its rotor (no end link planned) got the
    plain code on its card: read as `... (last joint)`;
  * a last joint whose end link the planner refused got `(last joint)` (scorer-3 did not look
    for a refused end link): the checker names the refused end link as the carrier (EXO-653),
    so it is read as the plain code.
"""

NO_STOP = 'R3a no stop: the device passes a URDF limit'
NO_STOP_LAST = 'R3a no stop: the device passes a URDF limit (last joint)'
NO_END_LINK = 'none planned'          # rule 1's end_link entry on a card without an end link

# checker reason code -> scorer-3 code, where the checker renames one
CODE_MAP = {'R3a not checked: no plan': 'R3a no plan'}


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
    """Rule 3's reason codes on the stored card (sorted, with repeats), the last joint's
    relabelled as the checker names it (module docstring)."""
    r3a = v1['rules']['3'].get('3a') or {}
    codes = list(r3a.get('codes', []))
    joints = r3a.get('joints') or []
    if codes and joints and not joints[-1].get('passes'):
        # rule3a appends one code per failing joint in joint order: the last is the last
        end_link = str((v1['rules'].get('1') or {}).get('end_link') or '')
        if codes[-1] == NO_STOP and end_link.startswith(NO_END_LINK):
            codes[-1] = NO_STOP_LAST
        elif codes[-1] == NO_STOP_LAST and not end_link.startswith(NO_END_LINK):
            codes[-1] = NO_STOP
    return sorted(codes)
