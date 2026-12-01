"""The mechanical stops, measured: where each joint's link stop meets its joint stop.

Each module carries the joint stop (a 15 deg sector on the stator rim, checker constants). The
link (or end link) on the module's rotor carries the link stop (`stop_block` in the dump:
centre and half width in deg at q = 0, r_in, r_out, z range, all in the module frame). As the
joint turns by q, the link stop's centre moves to c + s q (s the axis sign). The two blocks
touch where their angular gap closes; that contact pair is the joint's travel ("stop
interval"), which rules 2 (the encoder zero is a stop contact), 3 (no joint passes a URDF
limit) and 4 (the device's joint box) all need, so it is measured once, here.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): stop_of, stop_engagement,
stop_contacts, STOP_ENGAGE_MIN_MM, and the measurement part of `rule3` (per joint: carrier,
engagement, contacts from the planner's stop window, mid-range or zero, device interval) as
`joint_stops`, whose rows carry the
same keys scorer-3's rule 3 rows give to rule 4 and rule 3b ('joint', 'device_free',
'device_interval_deg'). No verdict is made here; `engaged` is the one shared definition two
rules need (2b: a physical zero; 3a: a stop that holds the limit).
"""
import math

from .transforms import wrap180

CONTACT_STEP_DEG = 0.25       # stop_contacts walks in these steps, then bisects 60 times
WINDOW_TOL_DEG = 0.01         # a planner stop window this close inside the URDF limits picks the
                              # branch the contacts are measured from (scorer-3: STOP_TOL_DEG)
STOP_ENGAGE_MIN_MM = 1.0      # a stop ENGAGES when the two blocks overlap by at least this
                              # radially and axially (scorer-3 rules 2b and 3a; Codex EXO-516:
                              # a block ending at r 20.5 misses the joint stop at r 21.05)


def stop_of(model, i):
    """(link, stop block) on module i's rotor, found by measured geometry; (refused link or
    None, None) when there is none. `i` may also be a module label. Source: score_arm.stop_of."""
    if not isinstance(i, int):
        i = model._label_index(i)
    for L in model.links:
        if L['status'] == 'planned' and model.link_module(L)[0] == i:
            return L, L.get('stop_block')
    if getattr(model, 'end_link', None) is not None and model.end_attach == i:
        return model.end_link, model.end_link.get('stop_block')
    lab = model.mods[i]['label']
    for L in model.links:
        if L['status'] != 'planned' and L.get('a') == lab:
            return L, None
    return None, None


def stop_engagement(sb, js):
    """(radial, axial) overlap in mm of a link stop block with the joint stop js (negative:
    they miss each other by that much). Source: score_arm.stop_engagement."""
    rad = min(sb['r_out'], js['r_out']) - max(sb['r_in'], js['r_in'])
    axl = min(sb['z'][1], js['z'][1]) - max(sb['z'][0], js['z'][0])
    return rad, axl


def engages(radial, axial):
    """Do two stop blocks overlapping by (radial, axial) mm engage? Both overlaps at least
    STOP_ENGAGE_MIN_MM (scorer-3: `rad >= STOP_ENGAGE_MIN_MM and axl >= STOP_ENGAGE_MIN_MM`
    in rule3 and rule3a; rule2's encoder check is its negation)."""
    return radial >= STOP_ENGAGE_MIN_MM and axial >= STOP_ENGAGE_MIN_MM


def stop_contacts(c, h, s, js, ref):
    """URDF angles (deg) where the link stop (centre c, half h at q = 0, module frame, turning
    by s * q) meets the joint stop js, going down and up from `ref`. Returns (down, up,
    gap at ref); (None, None, gap) when the blocks already overlap at `ref`. Angles are
    unwrapped (a contact may lie beyond +-180). Source: score_arm.stop_contacts."""
    m = (js['lo_deg'] + js['hi_deg']) / 2.0
    half_sum = (js['hi_deg'] - js['lo_deg']) / 2.0 + h

    def gap(q):
        return abs(wrap180(c + s * q - m)) - half_sum
    if gap(ref) < 0:
        return None, None, gap(ref)

    def walk(sign):
        prev = ref
        q = ref
        for _ in range(int(360.0 / CONTACT_STEP_DEG) + 2):
            q = q + sign * CONTACT_STEP_DEG
            if gap(q) < 0:
                a, b = prev, q
                for _k in range(60):
                    mid = (a + b) / 2.0
                    if gap(mid) < 0:
                        b = mid
                    else:
                        a = mid
                return a
            prev = q
        return None
    return walk(-1.0), walk(1.0), gap(ref)


def joint_stops(model, urdf):
    """One row per module, in module order, of what its stops do (no verdict):
      module, joint, urdf_lower_deg / urdf_upper_deg (None for a joint without limits),
      carrier (the link whose stop block is on this rotor, else None), carrier_status,
      stop_block (the dumped record or None), engagement_mm {'radial', 'axial'} or None,
      engaged (both overlaps at least STOP_ENGAGE_MIN_MM; False without a stop block),
      contacts_deg [down, up] or None (the blocks overlap at every reference: no travel),
      contacts_measured_from_deg (the reference the contacts were searched from, see below),
      planner_window_deg, planner_window_matches (information, when the dump states a window),
      device_free (no stop block: the joint turns freely),
      device_interval_deg (the stop contacts, None when free or overlapping),
      sign (the axis sign used: the DUMPED `axis_sign`, as scorer-3's rule 3; rule 2 measures
      the sign from the frames, and the two agree whenever rule 2's axis check passes).
    The contacts are unwrapped angles, searched from the first of these references at which the
    blocks do not overlap: the planner's own stop window (gen-v3 `planner_stop_windows_deg`,
    its midpoint, only when the window lies inside the URDF limits within WINDOW_TOL_DEG: a
    capped joint's dead wedge may sit off the midpoint), the URDF mid-range, zero. The window
    only picks the branch; the contacts themselves are always measured.
    Source: the measurement lines of score_arm.rule3 at df7949b (same numbers)."""
    js = model.M['joint_stop']
    windows = model.dump.get('planner_stop_windows_deg') or {}
    rows = []
    for i, m in enumerate(model.mods):
        lab, jn = m['label'], m['joint']
        j = urdf.joints[jn]
        lo = hi = None
        if j['lower'] is not None:
            lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
        L, sb = stop_of(model, lab)
        row = {'module': lab, 'joint': jn, 'urdf_lower_deg': lo, 'urdf_upper_deg': hi,
               'carrier': L['name'] if sb else None,
               'carrier_status': None if L is None else L.get('status'),
               'stop_block': sb, 'engagement_mm': None, 'engaged': False,
               'contacts_deg': None, 'contacts_measured_from_deg': None,
               'sign': int(m['axis_sign'])}
        if sb is not None:
            rad, axl = stop_engagement(sb, js)
            row['engagement_mm'] = {'radial': rad, 'axial': axl}
            row['engaged'] = engages(rad, axl)
            refs = []
            win = windows.get(lab)
            if win and lo is not None and win[0] >= lo - WINDOW_TOL_DEG and \
                    win[1] <= hi + WINDOW_TOL_DEG:
                refs.append((win[0] + win[1]) / 2.0)
                row['planner_window_deg'] = list(win)
            refs += [0.0 if lo is None else (lo + hi) / 2.0, 0.0]
            for ref in refs:
                dn, up, _g = stop_contacts(sb['centre_deg'], sb['half_deg'],
                                           int(m['axis_sign']), js, ref)
                if dn is not None:
                    break
            row['contacts_measured_from_deg'] = ref
            if dn is not None:
                row['contacts_deg'] = [dn, up]
                if win:
                    row['planner_window_matches'] = (abs(dn - win[0]) <= WINDOW_TOL_DEG and
                                                     abs(up - win[1]) <= WINDOW_TOL_DEG)
        row['device_free'] = sb is None
        row['device_interval_deg'] = None if sb is None else row['contacts_deg']
        rows.append(row)
    return rows
