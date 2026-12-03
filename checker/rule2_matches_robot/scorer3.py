"""Where rule 2's verdict, numbers and reasons sit on a stored scorer-3 card pair (v0: criteria
v0 card, v1: criteria v1 card of the same run). Used by checker/parity.py only; kept in step
with the names check() reports."""

# checker reason code -> scorer-3 code. scorer-3 counted one code per reason line under three
# names (score_arm.card_v1); the checker names each fault. scorer-3 had no code for a URDF
# without its hash, a module record that differs (its rule 1 failed it), nor a part it could
# not judge: those codes are not in this map.
CODE_MAP = {
    'R2 not checked: no plan': 'R2 no plan',
    'R2a joint without a module': 'R2 axis off the URDF axis',
    'R2a module without a corpus joint': 'R2 axis off the URDF axis',
    'R2a module names another joint': 'R2 axis off the URDF axis',
    'R2a URDF joint does not turn': 'R2 axis off the URDF axis',
    'R2a module frame is not a rotation': 'R2 axis off the URDF axis',
    'R2a axis not parallel to the URDF axis': 'R2 axis off the URDF axis',
    'R2a axis off the URDF axis line': 'R2 axis off the URDF axis',
    'R2a axis sign against the frame': 'R2 axis off the URDF axis',
    'R2a posed axes leave the robot\'s': 'R2 axis off the URDF axis',
    'R2b no zero reference': 'R2 encoder zero undefined (joint without a stop)',
    'R2b stop is not a solid': 'R2 encoder zero undefined (joint without a stop)',
    'R2b stop not attached': 'R2 encoder zero undefined (joint without a stop)',
    'R2b stop does not engage': 'R2 encoder zero undefined (joint without a stop)',
    'R2b stop has no contact angle': 'R2 encoder zero undefined (joint without a stop)',
    'R2c no end link': 'R2 no end mount',
    'R2c end link refused': 'R2 no end mount',
    'R2c end link malformed': 'R2 no end mount',
    'R2c end link not on the last rotor': 'R2 no end mount',
    'R2c no mount block': 'R2 no end mount',
    'R2c mount not attached to its pad': 'R2 no end mount',
    'R2c mount runs into its module': 'R2 no end mount',
    'R2c flange off the mount face': 'R2 no end mount',
    'R2c flange outside the mount face': 'R2 no end mount',
    'R2c mount face not along the flange': 'R2 no end mount',
    'R2c tool side not free': 'R2 no end mount',
    'R2c flange pattern not drilled': 'R2 no end mount',
    'R2c flange holes not at the pattern': 'R2 no end mount',
    'R2c flange hole not in material': 'R2 no end mount',
    'R2c pin hole not at its place': 'R2 no end mount',
    'R2c pin hole not the pin\'s size': 'R2 no end mount',
    'R2c flange hole not the thread\'s size': 'R2 no end mount',
    # EXO-965: the tool interface's parts (scorer-3 judged none of them)
    'R2c hole shallower than the robot\'s': 'R2 no end mount',
    'R2c radial hole not drilled': 'R2 no end mount',
    'R2c hole depth not given': 'R2 no end mount',
    'R2c pin hole shallower than the robot\'s': 'R2 no end mount',
    'R2c pin not drawn': 'R2 no end mount',
    'R2c register not reproduced': 'R2 no end mount',
    'R2c face smaller than the robot\'s': 'R2 no end mount',
}

# scorer-3 read angles as acos(a . b), which cannot resolve an angle under a few ulps of 1:
# its stored home and posed angles of 1.49e-8 to 3.94e-8 rad are acos(1 - k 2^-53), k = 1..7,
# not measurements. The checker measures atan2(|a x b|, a . b) (exact near zero). A stored angle
# under ACOS_RESOLUTION_RAD is therefore compared as 0; anything larger is compared as stored.
ACOS_RESOLUTION_RAD = 1e-7


def resolved(angle_rad):
    """A stored scorer-3 angle as a measurement: 0 below acos resolution, else as stored."""
    return 0.0 if angle_rad < ACOS_RESOLUTION_RAD else angle_rad


def stored_verdict(v0, v1):
    """'pass' or 'fail' as scorer-3 judged rule 2 (axes, encoder and end mount); a card that
    failed it for no plan reads 'not checked', the checker's verdict for no plan (scorer-3
    failed it; rule 1 is the one rule that fails a missing plan)."""
    r = v1['rules']['2']
    if (r.get('axes') or {}).get('reasons') == ['no plan']:
        return 'not checked'
    return 'pass' if r['pass'] else 'fail'


def stored_numbers(v0, v1):
    """Rule 2's numbers on the stored card, under the names check() reports them."""
    r = v1['rules']['2']
    ax, enc, em = r.get('axes') or {}, r.get('encoder') or {}, r.get('end_mount') or {}
    out = {'axes_pass': ax.get('pass'), 'encoder_zero_pass': enc.get('pass'),
           'gripper_mount_pass': em.get('pass')}
    joints = ax.get('joints') or []
    if joints:
        out['axes_worst_angle_rad'] = resolved(max(j['angle_rad'] for j in joints))
        out['axes_worst_off_line_mm'] = max(j['off_line_mm'] for j in joints)
    for k in ('fk_poses', 'fk_worst_off_line_mm'):
        if k in ax:
            out[k] = ax[k]
    if 'fk_worst_angle_rad' in ax:
        out['fk_worst_angle_rad'] = resolved(ax['fk_worst_angle_rad'])
    if enc.get('joints'):
        out['joints'] = len(enc['joints'])
        out['joints_with_zero_reference'] = sum(1 for j in enc['joints'] if j.get('pass'))
    if 'face_off_mm' in em:
        out['mount_face_off_mm'] = em['face_off_mm']
    if 'face_to_tool_direction_deg' in em:
        out['mount_face_to_flange_deg'] = em['face_to_tool_direction_deg']
    return out


def stored_codes(v0, v1):
    """Rule 2's reason codes on the stored card (sorted, with repeats)."""
    return sorted(c for c, n in (v1.get('reason_code_counts') or {}).items()
                  if c.startswith('R2 ') for _ in range(n))
