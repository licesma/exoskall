"""Where rule 2's verdict, numbers and reasons sit on a stored scorer-3 card pair (v0: criteria
v0 card, v1: criteria v1 card of the same run). Used by checker/parity.py only; the rule's
builder keeps it in step with the names check() reports."""

# checker reason code -> scorer-3 code, where the checker renames or splits one (none yet)
CODE_MAP = {}


def stored_verdict(v0, v1):
    """'pass' or 'fail' as scorer-3 judged rule 2 (axes, encoder and end mount)."""
    return 'pass' if v1['rules']['2']['pass'] else 'fail'


def stored_numbers(v0, v1):
    """Rule 2's numbers on the stored card, under the names check() reports them."""
    r = v1['rules']['2']
    ax, enc, em = r.get('axes') or {}, r.get('encoder') or {}, r.get('end_mount') or {}
    out = {'axes_pass': ax.get('pass'), 'encoder_pass': enc.get('pass'),
           'end_mount_pass': em.get('pass')}
    joints = ax.get('joints') or []
    if joints:
        out['axes_worst_angle_rad'] = max(j['angle_rad'] for j in joints)
        out['axes_worst_off_line_mm'] = max(j['off_line_mm'] for j in joints)
    for k in ('fk_worst_angle_rad', 'fk_worst_off_line_mm'):
        if k in ax:
            out[k] = ax[k]
    if 'face_off_mm' in em:
        out['end_mount_face_off_mm'] = em['face_off_mm']
    if 'face_to_tool_direction_deg' in em:
        out['end_mount_face_to_tool_direction_deg'] = em['face_to_tool_direction_deg']
    return out


def stored_codes(v0, v1):
    """Rule 2's reason codes on the stored card (sorted, with repeats)."""
    return sorted(c for c, n in (v1.get('reason_code_counts') or {}).items()
                  if c.startswith('R2 ') for _ in range(n))
