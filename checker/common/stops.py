"""The mechanical stops, measured: where each joint's link stop meets its joint stop.

Each module carries the joint stop on its stator rim: its OWN block when its record has one
(`joint_stop`, EXO-736: the module is a per-joint output of the generator since the 330 deg cap
went; checker.common.module.module_joint_stop reads and checks it), else the documented 15 deg
sector (checker constants). The link (or end link) on the module's rotor carries the link stop
(`stop_block` in the dump: centre and half width in deg at q = 0, r_in, r_out, z range, in the
frame its frame_a sits in: the module frame turned to one of the rotor's four positions,
checker.common.model.pad_place, so its centre is read in the module frame turned back). As the
joint turns by q, the link stop's centre moves to c + s q (s the axis sign). The two blocks
touch where their angular gap closes; that contact pair is the joint's travel ("stop
interval"), which rules 2 (the encoder zero is a stop contact), 3 (no joint passes a URDF
limit) and 4 (the device's joint box) all need, so it is measured once, here. Nothing here
knows how a planner sizes its blocks: any arcs, radii and heights are measured as drawn.

What is measured and what is trusted (EXO-653, after the Codex checks EXO-642 and EXO-648):
  * the joint: module i is corpus arm joint i (the corpus order); the dump's `joint` name is
    the planner's claim, reported (`declared_joint`, `joint_matches_declared`), never used to
    pick the limits;
  * the carrier: the planned link (or end link) whose pad the model placed on module i's rotor
    (checker.common.model, by its measured frame_a), found by module INDEX; a label is read only
    to name a refused carrier (information); a record without frame_a is placed nowhere, so it
    carries no stop (`carrier_placement` is how the carrier was placed);
  * the block: a solid of positive volume (`stop_block_problem`: finite numbers, a positive
    half width, radial and axial extent) attached to its carrier (`stop_attachment`: its face
    on the carrier's pad as the model builds it, within material.FLUSH_TOL_MM over at least
    material.CONTACT_MIN_MM2);
  * the sign: the MEASURED one (checker.common.model: module z against the URDF axis of the
    corpus joint); the dump's `axis_sign` is a claim, reported (`declared_sign`,
    `sign_matches_declared`) for rule 2 to judge;
  * the travel: the free arc solved from the geometry alone in closed form (`free_arc`: the
    lower contact s (m - c) + H, the upper 360 - 2 H further, m the joint stop's centre, H the
    two half widths), put on one turn of the joint (`place_turn`: the turn holding the URDF
    mid-range when that angle is free, else the turn overlapping the URDF range most; so the
    travel fits inside the limits on some turn exactly when the chosen one does), the turn
    reported (`turn`, `turn_index`, `turns_in_range`). No search from a reference angle: the
    contacts equal scorer-3's walk within 1.2e-13 deg on every stored stop. The planner's stop
    window (gen-v3 `planner_stop_windows_deg`) is reported and compared (`planner_window_deg`,
    `planner_window_matches`), never used.

Apart from the engagement (a load-bearing minimum), `solids_meet` says whether the two blocks
overlap at all, radially and axially, by more than the collision tolerance
(checker.common.collision.COLLISION_TOL_MM): the model exempts the pair (they are meant to touch),
so where their solids meet the joint turns only within the free arc, and where they also fill
the circle (`solids_overlap_all_round`) it cannot turn at all, engaged or not (EXO-880: blocks
engaging 0.99 mm and overlapping at every angle counted as a free joint in rule 4).

Each row's `travel_state` names what the stop does to a joint judged against its limits
(TRAVEL_STATES: a revolute joint without <limit> is LIMITS_UNKNOWN before anything else), and
`stop_state` what the stop alone does, measured on every turning joint whatever its limits
(STOP_STATES; EXO-733: rule 2b's zero reference needs no limit). A joint stop record that is no
block (module.module_joint_stop) makes the row NOT_SOLID, its problem named in `stop_problem`.
`engaged` (kept for the rules written against scorer-3) is true only for a solid, attached
block overlapping the joint stop by at least STOP_ENGAGE_MIN_MM radially and axially.

Ported from scorer-3 (tools/score_arm.py at df7949b): stop_engagement (stop_of and
stop_contacts, the reference walk, removed in EXO-880: no caller but tests),
STOP_ENGAGE_MIN_MM, and the measurement part of `rule3` as `joint_stops`; rows keep scorer-3's
keys ('joint', 'device_free', 'device_interval_deg', ...). Fixed in EXO-653: carrier by index,
joint by corpus order, solid and attached blocks, the travel in closed form on the turn that
fits (the window and the zero reference no longer pick it), the measured sign, a named
engagement tolerance, one gating (`travel_state`, `held_travel_deg`).
"""
import math

from .collision import COLLISION_TOL_MM
from .material import CONTACT_MIN_MM2, FLUSH_TOL_MM, stacked_contact
from .module import DOC_MODULE, support_covers, support_sector
from .transforms import wrap180
from .urdf import REVOLUTE, REVOLUTE_WITHOUT_LIMITS, TURNING, joint_motion
from .validate import finite as _finite

WINDOW_TOL_DEG = 0.01         # a planner stop window agrees with the measured contacts when both
                              # ends lie this close (information only since EXO-653)
STOP_ENGAGE_MIN_MM = 1.0      # a stop ENGAGES when the two blocks overlap by at least this
                              # radially and axially (scorer-3 rules 2b and 3a; Codex EXO-516:
                              # a block ending at r 20.5 misses the joint stop at r 21.05)
ENGAGE_TOL_MM = 1e-9          # ... less this, the rounding of the subtraction (Fable EXO-688:
                              # z [-1.4, 0] overlapped 0.9999999999999999 mm and failed)
SOLIDS_MEET_MM = COLLISION_TOL_MM   # the two blocks' solids meet when they overlap by more than
                              # this radially and axially, whatever the engagement: the
                              # overlap every collision of the checker counts (0.1 mm)

# What a joint's stop does, one state per row (`travel_state`), in the order they are decided:
NOT_A_CORPUS_JOINT = 'not a corpus joint'   # module beyond the corpus arm joints, or a corpus
                                            # joint the URDF does not have
UNSUPPORTED_MOTION = 'unsupported motion'   # the URDF joint does not turn (prismatic, ...)
LIMITS_UNKNOWN = 'limits unknown'           # a revolute joint whose URDF has no <limit>
FREE = 'free'                               # no stop block on the rotor: it turns freely
NOT_SOLID = 'not solid'                     # the block record is no solid of positive volume
DETACHED = 'detached'                       # a solid not attached to its carrier's pad
NOT_ENGAGED = 'not engaged'                 # attached, but misses the joint stop
BLOCKED = 'blocked'                         # engaged, the blocks overlap all the way round
HELD = 'held'                               # engaged, with a free arc: contacts_deg is the travel
TRAVEL_STATES = (NOT_A_CORPUS_JOINT, UNSUPPORTED_MOTION, LIMITS_UNKNOWN, FREE, NOT_SOLID,
                 DETACHED, NOT_ENGAGED, BLOCKED, HELD)
# What the stop alone does (`stop_state`), measured whether or not the URDF gives limits:
STOP_STATES = (NOT_A_CORPUS_JOINT, UNSUPPORTED_MOTION, FREE, NOT_SOLID, DETACHED, NOT_ENGAGED,
               BLOCKED, HELD)

STOP_FIELDS = ('centre_deg', 'half_deg', 'r_in', 'r_out')
DOC_JOINT_STOP = DOC_MODULE['joint_stop']   # the documented joint stop: a module without its own
                                            # record (EXO-736) is measured against this one


# ------------------------------------------------------------------------------ the carrier

def stop_carrier(model, i):
    """(record, stop block or None, placement) of what sits on module i's rotor, by module
    index: the planned link whose pad the model placed there, else the end link placed there,
    else a refused link or end link naming module i's label (no geometry: information only, and
    only when that label is not shared), else (None, None, None). `placement` is how the model placed it
    ('frame_a': measured; None for a refused record)."""
    for L in model.links:
        if isinstance(L, dict) and L.get('status') == 'planned' and \
                model.link_module(L)[0] == i:
            return L, L.get('stop_block'), placement_of(model, L)
    if getattr(model, 'end_link', None) is not None and model.end_attach == i:
        return model.end_link, model.end_link.get('stop_block'), 'frame_a'
    lab = model.mods[i].get('label')
    if sum(1 for m in model.mods if m.get('label') == lab) == 1:
        E = model.dump.get('end_link')
        for L in list(model.links) + [E]:
            if isinstance(L, dict) and L.get('status') != 'planned' and L.get('a') == lab:
                return L, None, None
    return None, None, None


def placement_of(model, L):
    """How checker.common.model placed the link ('frame_a': by its measured frame)."""
    return getattr(model, 'placement', {}).get(id(L), 'frame_a')


# ------------------------------------------------------------------------------ the block

def stop_block_problem(sb):
    """None when the dumped stop block is a solid of positive volume (finite numbers, half
    width over 0 and at most 180 deg, r_out > r_in >= 0, z[1] > z[0]) of plain sector shape,
    else what is wrong. Measured from the record's numbers; nothing else is trusted. A
    `shape` other than 'plain' (a strong stop's tapered flanks) is drawn by no number of the
    dump: refused, never drawn as a sector (EXO-845 I)."""
    if not isinstance(sb, dict):
        return 'the stop block is not a record'
    if sb.get('shape') not in (None, 'plain'):
        return ('its shape %r: tapered flanks no number of the dump draws (only a plain sector '
                'is measured)' % (sb.get('shape'),))
    vals = dict((k, _finite(sb.get(k))) for k in STOP_FIELDS)
    z = sb.get('z')
    if not isinstance(z, (list, tuple)) or len(z) != 2:
        return 'its z range is not [z0, z1]'
    z0, z1 = _finite(z[0]), _finite(z[1])
    bad = [k for k, v in vals.items() if v is None] + [k for k, v in (('z0', z0), ('z1', z1))
                                                       if v is None]
    if bad:
        return 'not finite numbers: %s' % ', '.join(bad)
    if not 0.0 < vals['half_deg'] <= 180.0:
        return 'half width %.6g deg (need over 0, at most 180)' % vals['half_deg']
    if not 0.0 <= vals['r_in'] < vals['r_out']:
        return 'radial extent r %.6g to %.6g mm' % (vals['r_in'], vals['r_out'])
    if not z0 < z1:
        return 'axial extent z %.6g to %.6g mm' % (z0, z1)
    return None


def pad_ear(record):
    """(drawn ear sector or None, problem or None) of a planned link's (or the end link's) stop
    block support (EXO-965, generator v5's lanes): a block standing out past its pad's radius
    is carried by its `pad_ear` (the pad grown over the block's arc, an annular sector on the
    block's centre in the record's own frame, checker.common.module.support_sector), whose
    arc and outer radius are at least the block's, its inner face on the pad's rim and its z
    range the pad's; a block overhanging with no ear, or an ear that carries nothing, is named.
    The block's root must still stand on the pad itself (`stop_attachment` measures the pad
    alone). (None, None) for a record without a block of finite numbers. Never raises."""
    sb = record.get('stop_block') if isinstance(record, dict) else None
    pad = record.get('pad') if isinstance(record, dict) else None
    if not has_numbers(sb) or not isinstance(pad, dict):
        return None, None
    pr = _finite(pad.get('r'))
    pz = pad.get('z')
    pz = [_finite(v) for v in pz] if isinstance(pz, (list, tuple)) and len(pz) == 2 else None
    if pr is None or not pz or None in pz:
        return None, None                          # the pad itself is named elsewhere
    r_out, half = float(sb['r_out']), float(sb['half_deg'])
    over = r_out > pr + FLUSH_TOL_MM
    raw = sb.get('pad_ear')
    if raw is None:
        return None, ('its block stands out to r %.6g mm past its pad\'s r %.6g with no pad '
                      'ear over it: the overhang is carried by nothing' % (r_out, pr)
                      if over else None)
    sector, bad = support_sector(raw, float(sb['centre_deg']))
    if bad:
        return None, 'its pad ear is no solid: %s' % bad
    if not over:
        return sector, ('its pad ear carries no overhang: the block ends at r %.6g mm, inside its '
                        'pad\'s r %.6g' % (r_out, pr))
    bad = support_covers(sector, half, r_out, pr)
    if bad is None and max(abs(sector['z'][0] - min(pz)), abs(sector['z'][1] - max(pz))) > \
            FLUSH_TOL_MM:
        bad = ('its z %.6g to %.6g mm is not its pad\'s z %.6g to %.6g'
               % (sector['z'][0], sector['z'][1], min(pz), max(pz)))
    return sector, None if bad is None else 'its pad ear: %s' % bad


def has_numbers(sb):
    """Does the stop block record hold finite numbers for every field (centre, half width,
    radii, z range of two values), so its position can be measured at all?"""
    z = sb.get('z') if isinstance(sb, dict) else None
    return (isinstance(sb, dict) and all(_finite(sb.get(k)) is not None for k in STOP_FIELDS)
            and isinstance(z, (list, tuple)) and len(z) == 2
            and all(_finite(v) is not None for v in z))


def stop_volume_mm3(sb):
    """Volume of a valid stop block (an annular sector), mm3."""
    z0, z1 = sorted(float(v) for v in sb['z'])
    return (math.pi * (float(sb['r_out']) ** 2 - float(sb['r_in']) ** 2)
            * 2.0 * float(sb['half_deg']) / 360.0 * (z1 - z0))


def stop_attachment(model, carrier):
    """(axial gap mm, contact mm2) of the carrier's stop block against its pad, both as the
    model builds them on the rotor (prisms in the module frame; checker.common.material
    .stacked_contact); (None, 0.0) when the model has no such parts."""
    parts = model.link_parts.get(id(carrier), [])
    pad = [p for part in parts if part.role == 'pad' for p in part.prims]
    stop = [p for part in parts if part.role == 'link_stop' for p in part.prims]
    if not pad or not stop:
        return None, 0.0
    return stacked_contact(stop, pad)


def attached(gap_mm, contact_mm2):
    """Is a block with this (gap, contact) attached: face to face within FLUSH_TOL_MM (or
    overlapping) over at least CONTACT_MIN_MM2?"""
    return gap_mm is not None and gap_mm <= FLUSH_TOL_MM and contact_mm2 >= CONTACT_MIN_MM2


def stop_engagement(sb, js):
    """(radial, axial) overlap in mm of a link stop block with the joint stop js (negative:
    they miss each other by that much). Source: score_arm.stop_engagement."""
    rad = min(sb['r_out'], js['r_out']) - max(sb['r_in'], js['r_in'])
    axl = min(sb['z'][1], js['z'][1]) - max(sb['z'][0], js['z'][0])
    return rad, axl


def engages(radial, axial):
    """Do two stop blocks overlapping by (radial, axial) mm engage? Both overlaps at least
    STOP_ENGAGE_MIN_MM less ENGAGE_TOL_MM (scorer-3: `rad >= STOP_ENGAGE_MIN_MM and axl >=
    STOP_ENGAGE_MIN_MM` in rule3 and rule3a, with no tolerance; rule2's encoder check is its
    negation)."""
    need = STOP_ENGAGE_MIN_MM - ENGAGE_TOL_MM
    return radial >= need and axial >= need


# ------------------------------------------------------------------------------ the travel

def free_arc(c, h, s, js):
    """(start, end) deg of the arc of joint angles where the link stop (centre c, half h at
    q = 0, turning by s q) clears the joint stop js, on one turn (end - start = 360 - 2 (half
    of js + h)); None when the two blocks overlap all the way round. Closed form: the blocks
    overlap where |wrap180(c + s q - m)| < half sum, m the joint stop's centre, an arc centred
    on q* = s (m - c); the free arc is the rest of the turn."""
    m = (js['lo_deg'] + js['hi_deg']) / 2.0
    half_sum = (js['hi_deg'] - js['lo_deg']) / 2.0 + h
    if half_sum >= 180.0:
        return None
    q_star = s * (m - c)
    return q_star + half_sum, q_star + 360.0 - half_sum


def place_turn(arc, lo, hi):
    """(start, end, how) of the free arc on the turn of the joint it is judged on: the turn
    holding the URDF mid-range (0 for a joint without limits) when that angle is free; else
    the turn overlapping [lo, hi] most (ties: the one centred nearest the mid-range); a joint
    without limits: the turn centred nearest 0. `how` says which rule chose it."""
    a, b = arc
    width = b - a
    mid = 0.0 if lo is None else (lo + hi) / 2.0
    k = math.floor((mid - a) / 360.0)
    if a + 360.0 * k <= mid <= a + 360.0 * k + width:
        return a + 360.0 * k, a + 360.0 * k + width, 'holds the URDF mid-range'
    if lo is None:
        ks = (k, k + 1)
        how = 'nearest 0 (no limits)'
    else:
        ks = range(int(math.floor((lo - b) / 360.0)), int(math.ceil((hi - a) / 360.0)) + 1)
        how = 'overlaps the URDF range most'

    def score(kk):
        s0, s1 = a + 360.0 * kk, b + 360.0 * kk
        over = 0.0 if lo is None else max(0.0, min(s1, hi) - max(s0, lo))
        return (-over, abs((s0 + s1) / 2.0 - mid))
    best = min(ks, key=score)
    return a + 360.0 * best, b + 360.0 * best, how


def turns_in_range(arc, lo, hi):
    """Every turn [start, end] of the free arc that overlaps the URDF range [lo, hi] (None
    without limits): more than one means the assembly, not the geometry, fixes the turn
    (information; EXO-642 owner question 2: report the ambiguity)."""
    if arc is None or lo is None:
        return None
    a, b = arc
    k0 = int(math.floor((lo - b) / 360.0))
    k1 = int(math.ceil((hi - a) / 360.0))
    return [[a + 360.0 * k, b + 360.0 * k] for k in range(k0, k1 + 1)
            if min(b + 360.0 * k, hi) - max(a + 360.0 * k, lo) > 0.0]


def travel(sb, s, js, lo, hi):
    """The measured travel of a block of finite numbers, in closed form (`free_arc`, placed on
    a turn by `place_turn`): {'free_arc_deg': [down, up] or None (the blocks fill the circle),
    'contacts_deg': the same pair (scorer-3's key), 'turn': how the turn was chosen,
    'turn_index': k, the chosen arc being the one whose lower contact lies in [-180, 180)
    shifted by 360 k, 'turns_in_range', 'contacts_measured_from_deg': the reference the turn
    was chosen by (the URDF mid-range, 0 without limits)}. No search: on the 172 stopped joints
    of the stored dumps this equals scorer-3's 0.25 deg walk and bisection within 1.2e-13 deg
    (Fable EXO-686, EXO-687; checked again here), without its reference-angle fallbacks."""
    c, h = float(sb['centre_deg']), float(sb['half_deg'])
    arc = free_arc(c, h, s, js)
    mid = 0.0 if lo is None else (lo + hi) / 2.0
    if arc is None:
        return {'free_arc_deg': None, 'turn': None, 'turn_index': None,
                'turns_in_range': None, 'contacts_deg': None, 'contacts_measured_from_deg': mid}
    a, b, how = place_turn(arc, lo, hi)
    base = (arc[0] + 180.0) % 360.0 - 180.0
    return {'free_arc_deg': [a, b], 'turn': how, 'turn_index': int(round((a - base) / 360.0)),
            'turns_in_range': turns_in_range(arc, lo, hi), 'contacts_deg': [a, b],
            'contacts_measured_from_deg': mid}


# ------------------------------------------------------------------------------ the rows

def corpus_joint(model, i):
    """The corpus arm joint module i stands for (corpus order), or None beyond them."""
    names = list(model.entry['arm_joints'])
    return names[i] if i < len(names) else None


def limits_deg(j):
    """(lower, upper) deg of a revolute URDF joint; (None, None) for any other (a continuous
    joint has no limits; a prismatic joint's are metres, never degrees)."""
    if j is None or joint_motion(j) != REVOLUTE:
        return None, None
    return math.degrees(j['lower']), math.degrees(j['upper'])


def planner_window(model, i):
    """The planner's stated stop window for module i (gen-v3, keyed by label: a claim) as two
    finite numbers, or None (absent or malformed: never an exception)."""
    windows = model.dump.get('planner_stop_windows_deg') or {}
    win = windows.get(model.mods[i].get('label')) if isinstance(windows, dict) else None
    if not isinstance(win, (list, tuple)) or len(win) != 2:
        return None
    lo, hi = _finite(win[0]), _finite(win[1])
    return None if lo is None or hi is None else [lo, hi]


def joint_stops(model, urdf):
    """One row per module, in module order, of what its stops do (no verdict):
      index, module (its label, for reading only), joint (the CORPUS joint of that index, None
      beyond them), declared_joint, joint_matches_declared, motion (checker.common.urdf
      .joint_motion: only 'revolute' and 'continuous' are judged),
      urdf_lower_deg / urdf_upper_deg (a revolute joint's limits; None for any other joint:
      continuous, prismatic (metres are never reported as degrees), without <limit>),
      joint_stop (the module's own joint stop as measured against, checker.common.module
      ._block: lo_deg, hi_deg, centre_deg, half_deg, arc_deg, r_in, r_out, z, shape, source;
      None when its record cannot be drawn), joint_stop_source ('documented' or 'module
      record'), joint_stop_problem (why its record is no block, else None),
      carrier (the link whose stop block is on this rotor, else None), carrier_status,
      carrier_placement ('frame_a', 'label' or None), rotor_turn_deg (which of the rotor's
      four positions the carrier sits in, 0 to 270; None without a block),
      stop_block (the dumped record or None), stop_problem (why it is no solid, else None),
      stop_volume_mm3, attachment_mm {'gap', 'contact_mm2'} or None, attached,
      engagement_mm {'radial', 'axial'} or None,
      engaged (solid, attached, both overlaps at least STOP_ENGAGE_MIN_MM),
      solids_meet (both blocks solids whose overlaps both exceed SOLIDS_MEET_MM, engaged or
      not), solids_overlap_all_round (they meet and leave no free arc: the joint cannot turn),
      free_arc_deg [start, end] or None (the turn it was placed on: `turn`), turns_in_range
      (every turn of the free arc overlapping the URDF range: more than one is ambiguous),
      contacts_deg [down, up] or None (no free arc), contacts_measured_from_deg,
      planner_window_deg, planner_window_matches (information, when the dump states a window),
      device_free (no stop block: the joint turns freely),
      device_interval_deg (the stop contacts, None when free or overlapping; scorer-3's: a stop
      that does not hold still narrows it), held_travel_deg (the contacts only when the stop
      HOLDS the joint, travel_state HELD; else None: the one gating for every rule),
      turn_index (k: the chosen arc is the one starting in [-180, 180) plus 360 k),
      sign (the MEASURED axis sign), sign_source ('measured', or 'declared' beyond the corpus
      joints), declared_sign (the dump's raw axis_sign), sign_matches_declared,
      stop_state (one of STOP_STATES: what the stop does, limits not needed),
      travel_state (one of TRAVEL_STATES).
    Contacts are unwrapped angles (see `travel`)."""
    return [stop_row(model, urdf, i) for i in range(model.n)]


def stop_row(model, urdf, i):
    """The row of module i (see joint_stops)."""
    m = model.mods[i]
    jn = corpus_joint(model, i)
    j = urdf.joints.get(jn) if jn is not None else None
    lo, hi = limits_deg(j)
    L, sb, how = stop_carrier(model, i)
    sign = model.axis_sign[i]
    declared = m.get('axis_sign')
    turn = model.rotor_turn_deg(L) if sb is not None else None
    row = {'index': i, 'module': m.get('label'), 'joint': jn,
           'declared_joint': m.get('joint'), 'joint_matches_declared': m.get('joint') == jn,
           'motion': None if j is None else joint_motion(j),
           'urdf_lower_deg': lo, 'urdf_upper_deg': hi,
           'joint_stop': model.joint_stops[i], 'joint_stop_source': model.joint_stop_sources[i],
           'joint_stop_problem': model.joint_stop_problems[i],
           'carrier': L['name'] if sb else None,
           'carrier_status': None if L is None else L.get('status'),
           'carrier_placement': how if sb else None, 'rotor_turn_deg': turn,
           'stop_block': sb, 'stop_problem': None, 'stop_volume_mm3': None,
           'attachment_mm': None, 'attached': False,
           'engagement_mm': None, 'engaged': False, 'solids_meet': False,
           'solids_overlap_all_round': False, 'free_arc_deg': None, 'turn': None,
           'turns_in_range': None, 'contacts_deg': None, 'contacts_measured_from_deg': None,
           'sign': sign, 'sign_source': model.axis_sign_source[i], 'declared_sign': declared,
           'sign_matches_declared': _finite(declared) == float(sign)}
    win = planner_window(model, i)
    if win is not None:
        row['planner_window_deg'] = win
    if sb is not None:
        measure_block(row, model, L, sb, lo, hi)
    row['device_free'] = sb is None
    row['device_interval_deg'] = None if sb is None else row['contacts_deg']
    row['stop_state'] = stop_state(row, j)
    row['travel_state'] = travel_state(row, j)
    row['held_travel_deg'] = row['contacts_deg'] if row['travel_state'] == HELD else None
    return row


def in_module_frame(sb, turn):
    """The stop block with its centre in its module's frame: the record's centre is in its
    own frame_a, turned by `turn` deg from the module frame (checker.common.model.pad_place)."""
    if not turn:
        return sb
    return dict(sb, centre_deg=float(sb['centre_deg']) + turn)


def measure_block(row, model, L, sb, lo, hi):
    """Fill a row's block measurements against module i's own joint stop (`row['joint_stop']`:
    the documented block when its record has none): solid (the link block, and a joint stop
    that is a block), attachment, engagement, travel, window match."""
    js = row['joint_stop']
    row['stop_problem'] = stop_block_problem(sb)
    if row['stop_problem'] is None:
        row['stop_problem'] = pad_ear(L)[1]         # its overhang carried (EXO-965)
    if row['stop_problem'] is None and row['joint_stop_problem'] is not None:
        row['stop_problem'] = 'the joint stop of module %s: %s' % (row['module'],
                                                                  row['joint_stop_problem'])
    if not has_numbers(sb):
        return                                       # nothing to measure
    if stop_block_problem(sb) is None:
        row['stop_volume_mm3'] = stop_volume_mm3(sb)
    gap, contact = stop_attachment(model, L)
    row['attachment_mm'] = {'gap': gap, 'contact_mm2': contact}
    row['attached'] = attached(gap, contact)
    if js is None:
        return                                       # no joint stop to measure against
    sb_m = in_module_frame(sb, row['rotor_turn_deg'])
    rad, axl = stop_engagement(sb_m, js)
    row['engagement_mm'] = {'radial': rad, 'axial': axl}
    row['engaged'] = (row['stop_problem'] is None and row['attached'] and engages(rad, axl))
    row.update(travel(sb_m, row['sign'], js, lo, hi))
    row['solids_meet'] = (stop_block_problem(sb) is None and rad > SOLIDS_MEET_MM and
                          axl > SOLIDS_MEET_MM)
    row['solids_overlap_all_round'] = row['solids_meet'] and row['free_arc_deg'] is None
    win = row.get('planner_window_deg')
    if win is not None and row['contacts_deg'] is not None:
        dn, up = row['contacts_deg']
        row['planner_window_matches'] = (abs(dn - win[0]) <= WINDOW_TOL_DEG and
                                         abs(up - win[1]) <= WINDOW_TOL_DEG)


def stop_state(row, j):
    """What the stop alone does to the joint (STOP_STATES), the URDF limits not needed: a
    revolute joint without <limit> is measured like any turning joint (EXO-733: rule 2b's zero
    reference is a stop contact, whatever the limits). Decided in this order."""
    if row['joint'] is None or j is None:
        return NOT_A_CORPUS_JOINT
    if row['motion'] not in TURNING and row['motion'] != REVOLUTE_WITHOUT_LIMITS:
        return UNSUPPORTED_MOTION
    if row['stop_block'] is None:
        return FREE
    if row['stop_problem'] is not None:
        return NOT_SOLID
    if not row['attached']:
        return DETACHED
    if not row['engaged']:
        return NOT_ENGAGED
    if row['contacts_deg'] is None:
        return BLOCKED
    return HELD


def travel_state(row, j):
    """The row's TRAVEL_STATES entry: LIMITS_UNKNOWN for a revolute joint without <limit>
    (its travel cannot be judged against limits), else its `stop_state`."""
    if row['joint'] is None or j is None:
        return NOT_A_CORPUS_JOINT
    if row['motion'] == REVOLUTE_WITHOUT_LIMITS:
        return LIMITS_UNKNOWN
    return stop_state(row, j)
