"""The encoder joint module and its fasteners: the checker's OWN dimensions.

Every number here is taken from the documentation of the printed module
(.knuth/docs/exo-joint.md, "sensor module 2"; the plate from .knuth/docs/exo-link.md), in the
MODULE FRAME: origin at the rotor face centre, z the rotation axis out of the rotor face, +y
the actuator's connector side. Millimetres and degrees.

The dump also carries a `module` record (what the generator planned for). The checker never
reads its dimensions from there: `module_differences(dump['module'])` lists every field that
disagrees with these constants, and a disagreement is a failure for the rules to report (rule 1
in scorer-3: "the module the plan was made for is not the documented module"), never a silent
override.

Ported from scorer-3 (tools/score_arm.py at df7949b): DOC_MODULE, DOC_BORE_R, DOC_RECESS_R,
DOC_PAD_FACE_Z, M3_HEAD_R, M3_HEAD_H, STATOR_CM3, BOTTOM_CM3 (its CAP_DEG, the 330 deg cap, went
with the cap: EXO-530, EXO-880) and
`check_module_dims` (here `module_differences`), values unchanged. EXO-653: a value that is not
a finite number ("NaN" included) never matches, `pad_t` is compared as the rotor pad thickness,
and undocumented fields must still be finite.
"""

import math

# The module as documented. Sources in .knuth/docs/exo-joint.md unless stated:
#   stator r 27, z -24.5 .. -4 (table "Component1 -> stator");
#   actuator (XL330) box x -10..10, y -9.5..24.5, z -36.5..-10.5 ("Actuator" row); the links'
#     opening is that box plus 0.1 mm per side (EXO-419, "XL330" row);
#   joint stop: 15 deg sector centred on the block's measured centre 168.00225 deg (EXO-208),
#     r 21.05..27, z -4..-0.4;
#   link stop: r >= 20, from the rotor face plane z 0 down to -3.6 (stack table, z 0);
#   stator inserts: 3 x M3 heat-set at r 19.25, angles 0 / 180 / 270 deg; hole r 1.6 (O3.2);
#   rotor M3 holes: r 11 at 0 / 90 / 180 / 270 deg, O3.2, O6.2 counterbore, head seat z 6.0;
#   rotor pad 8 thick (outer face z 8.0); stator-side plate z -32.5..-24.5 (exo-link.md
#     "Stator pad disk");
#   fused rotor top: disk r 18 z -5.001..0, journal O30.1 (r 15.05) z -8.0..-5.001.
DOC_MODULE = {
    'stator_r': 27.0, 'stator_z': [-24.5, -4.0],
    'actuator_box': {'x': [-10.0, 10.0], 'y': [-9.5, 24.5], 'z': [-36.5, -10.5]},
    'opening_margin': 0.1,
    'joint_stop': {'lo_deg': 168.00225 - 7.5, 'hi_deg': 168.00225 + 7.5, 'r_in': 21.05,
                   'r_out': 27.0, 'z': [-4.0, -0.4]},
    'link_stop': {'r_in': 20.0, 'z': [-3.6, 0.0]},
    'inserts': {'radius': 19.25, 'angles_deg': [0.0, 180.0, 270.0], 'hole_r': 1.6},
    'rotor_holes': {'radius': 11.0, 'angles_deg': [0.0, 90.0, 180.0, 270.0], 'hole_r': 1.6,
                    'cbore_r': 3.1, 'seat_z': 6.0},
    'rotor_pad_t': 8.0, 'plate_z': [-32.5, -24.5],
    'fused_top': {'disk_r': 18.0, 'disk_z': [-5.001, 0.0], 'journal_r': 15.05,
                  'journal_z': [-8.0, -5.001]},
}

# Not in the dump, from the same doc (stack table): the O13.8 centre hole through rotor pad and
# fused top, the r 8.0 underside recess (to z -5.4), the pad's outer face z 8.0.
DOC_BORE_R = 6.9
DOC_RECESS_R = 8.0
DOC_PAD_FACE_Z = 8.0
# The stator's bearing seat (exo-joint.md part table: "bearing seat r 21.05"; the bearing r 15 to
# 21, z -11 to -4): inside this radius the stator's top face (z -4) is the seat's bore, no
# material, so a joint stop standing there stands on nothing.
DOC_SEAT_R = 21.05

# The M3 socket head (ISO 4762, O5.5 x 3.0): "the M3 head (O5.5 x 3.0) seats here".
M3_HEAD_R = 2.75
M3_HEAD_H = 3.0

# Volumes for a mass estimate (information only): the stator after the 15 deg stop cut
# (25685.1 mm3, EXO-208) and the rotor bottom (3865.869 mm3).
STATOR_CM3 = 25.6851
BOTTOM_CM3 = 3.865869

# Two numbers in a dump's module record are "the same" within this (scorer-3 check_module_dims).
MODULE_MATCH_TOL = 1e-3

# Fields the generator writes under another name for a documented dimension: the rotor pad's
# thickness is also written as `pad_t` (exo-joint.md: "face z = armgen.PAD_T = 8").
DOC_ALIASES = {'pad_t': 'rotor_pad_t'}

# ---- each module's own joint stop (EXO-736) ----
# The owner removed the 330 deg cap (2026-12-01, EXO-530) and the joint module is now an
# OUTPUT of the generator, which may differ per joint (only the actuator is fixed): the
# stator's stop block is sized per joint (EXO-672). A module record may carry it as
# `joint_stop` {centre_deg, arc_deg, lo_deg, hi_deg, r_in, r_out, z [z0, z1], shape, frame}
# (module frame, stator side, at q = 0; tools/plan_dump.py copies the planner's own record).
# A module without it has the documented block above (old dumps, gen-v0 to gen-v3). Nothing
# here knows how the planner sizes a block: the record is read, checked and drawn as given.
JOINT_STOP_AGREE_DEG = 1e-6   # a record's two angular descriptions (centre_deg and arc_deg,
                              # lo_deg and hi_deg) are one block when they agree this closely
                              # (the planner writes all four from one number)
JOINT_STOP_FIELDS = ('centre_deg', 'arc_deg', 'lo_deg', 'hi_deg', 'r_in', 'r_out', 'z')
DOCUMENTED = 'documented'     # `source` of a module without its own record
MODULE_RECORD = 'module record'   # `source` of a module's own record
# EXO-965, generator v5's lanes (EXO-916 2): a block may stand out past the part it stands on
# (the stator's r 27, the link's pad) into a lane; the overhang is carried by printed material
# drawn as its own record, an annular sector over the block's arc: under a joint stop the
# `buttress` down the stator wall, over a link stop the pad's `pad_ear` (checker.common.stops).
# The block's root must still stand on its part (the support adds to it, never replaces it).
SUPPORT_AGREE_MM = 1e-6       # a support's numbers that repeat its block's (the overhang's
                              # radius, the lane) agree this closely (the planner writes both
                              # from one number)
SUPPORT_FIELDS = ('r_in', 'r_out', 'arc_deg')   # a support record: these and z [z0, z1]


def _block(lo, hi, r_in, r_out, z0, z1, shape, source, buttress=None):
    """A joint stop as every consumer reads it: lo_deg, hi_deg (its angular ends), centre_deg
    and half_deg computed from them as the model and the stops always did, arc_deg, r_in,
    r_out, z, shape, source, and `buttress` (the stator material under its overhang, a sector
    {lo_deg, hi_deg, centre_deg, half_deg, r_in, r_out, z} on the block's centre; None)."""
    return {'lo_deg': lo, 'hi_deg': hi, 'centre_deg': (lo + hi) / 2.0, 'half_deg': (hi - lo) / 2.0,
            'arc_deg': hi - lo, 'r_in': r_in, 'r_out': r_out, 'z': [z0, z1], 'shape': shape,
            'source': source, 'buttress': buttress}


def support_sector(rec, centre_deg):
    """(sector, problem) of a support record (a buttress or a pad ear: {r_in, r_out, arc_deg,
    z}) drawn on its block's centre: the sector {lo_deg, hi_deg, centre_deg, half_deg, r_in,
    r_out, z} when its numbers draw a solid (finite, 0 < arc < 360, r_out > r_in >= 0,
    z0 < z1), else (None, what is wrong). Never raises."""
    if not isinstance(rec, dict):
        return None, 'not a record (%r)' % (rec,)
    v = dict((k, _number(rec.get(k))) for k in SUPPORT_FIELDS)
    z = rec.get('z')
    z0, z1 = (_number(z[0]), _number(z[1])) if isinstance(z, (list, tuple)) and len(z) == 2 \
        else (None, None)
    bad = [k for k, x in v.items() if x is None] + (['z'] if None in (z0, z1) else [])
    if bad:
        return None, 'not finite numbers: %s' % ', '.join(bad)
    if not 0.0 < v['arc_deg'] < 360.0:
        return None, 'an arc of %.6g deg (need over 0 and under 360)' % v['arc_deg']
    if not 0.0 <= v['r_in'] < v['r_out']:
        return None, 'radial extent r %.6g to %.6g mm' % (v['r_in'], v['r_out'])
    if not z0 < z1:
        return None, 'axial extent z %.6g to %.6g mm' % (z0, z1)
    h = v['arc_deg'] / 2.0
    return {'lo_deg': centre_deg - h, 'hi_deg': centre_deg + h, 'centre_deg': centre_deg,
            'half_deg': h, 'arc_deg': v['arc_deg'], 'r_in': v['r_in'], 'r_out': v['r_out'],
            'z': [z0, z1]}, None


def support_covers(sector, block_half_deg, block_r_out, part_r):
    """None when a drawn support sector covers its block's overhang past the part's radius
    `part_r` (its arc at least the block's, its outer radius at least the block's, within
    SUPPORT_AGREE_MM, its inner radius reaching the part, within the flush tolerance of
    checker.common.material), else what it leaves unsupported."""
    from .material import FLUSH_TOL_MM          # material imports this module
    if sector['half_deg'] < block_half_deg - JOINT_STOP_AGREE_DEG:
        return ('its arc %.6g deg is narrower than its block\'s %.6g deg'
                % (2.0 * sector['half_deg'], 2.0 * block_half_deg))
    if sector['r_out'] < block_r_out - SUPPORT_AGREE_MM:
        return ('it reaches r %.6g mm, its block r %.6g: the block\'s overhang past r %.6g is '
                'carried only to r %.6g' % (sector['r_out'], block_r_out, part_r,
                                            sector['r_out']))
    if sector['r_in'] > part_r + FLUSH_TOL_MM:
        return ('it starts at r %.6g mm, %.3g mm off its part\'s edge at r %.6g'
                % (sector['r_in'], sector['r_in'] - part_r, part_r))
    return None


DOC_JOINT_STOP_BLOCK = _block(DOC_MODULE['joint_stop']['lo_deg'],
                              DOC_MODULE['joint_stop']['hi_deg'],
                              DOC_MODULE['joint_stop']['r_in'], DOC_MODULE['joint_stop']['r_out'],
                              DOC_MODULE['joint_stop']['z'][0], DOC_MODULE['joint_stop']['z'][1],
                              'documented', DOCUMENTED)


def module_joint_stop(m):
    """(block, source, problem) of one module record's joint stop (the stator's block).
    `block` is the dict `_block` makes (what the proxy model draws and the stops measure
    against), or None when nothing can be drawn; `source` DOCUMENTED or MODULE_RECORD;
    `problem` None, or what is wrong, by name. Never raises.

    A record must be one block standing on the stator, checked against sane bounds and
    against itself, so a plan cannot declare one block and draw another:
      * its angular extent given as lo_deg and hi_deg, or centre_deg and arc_deg, or both
        agreeing within JOINT_STOP_AGREE_DEG (two that disagree are drawn as the widest reading,
        so a collision is never missed, and named);
      * 0 < arc < 360 deg: a block, not nothing and not a ring (which would leave no travel);
        angles are compared modulo a turn (a centre written a turn round is the same block);
      * finite radii with r_out > r_in >= the fused rotor top's disk (DOC_MODULE fused_top
        disk_r, 18 mm): the rotor's top turns inside the stator's block, and the model exempts
        that pair as the bearing seat, so a block reaching inside it would cut the rotor
        unseen;
      * a z range of two finite numbers, z0 < z1;
      * on the stator: its foot within checker.common.material.FLUSH_TOL_MM of the stator's
        top face (DOC_MODULE stator_z) or below it while the block rises above it, over a
        footprint on the stator's material of at least material.CONTACT_MIN_MM2: the top face's
        ring between the bearing seat (DOC_SEAT_R) and the stator's radius. A block that
        floats, stands outside the stator or stands in the bearing bore holds nothing (EXO-880:
        a block at r 19.5 to 21.04 passed all five rules).
      * every angular number present agrees with the others (lo_deg and hi_deg against
        centre_deg, arc_deg or both: EXO-845 W3, an arc_deg of 60 beside lo and hi 15 deg
        apart was not flagged when centre_deg was absent);
      * a plain block: a `shape` other than 'plain' (a strong stop's tapered flanks, EXO-736)
        is drawn by no number of the dump, so it is refused, named, not drawn as a sector
        (EXO-845 I; no stored or gen-v4 plan has one);
      * EXO-965 (generator v5's lanes): a block standing out past the stator's radius is carried
        by its `buttress` (the stator material under the overhang, an annular sector drawn on
        the block's centre, `support_sector`): its arc and outer radius at least the block's,
        its inner face on the stator wall, its top on the block's foot and its z range on the
        stator (`_buttress_problem`); a block overhanging with no buttress, or a buttress that
        carries nothing, is named. A `lane_r_out` the record states is the block's r_out. A
        drawable buttress is drawn (block['buttress']) even when it is misplaced, so the model
        collides what the plan declares.
    A module without a record has the documented block only when no module of the plan carries
    one (`module_joint_stops`)."""
    rec = m.get('joint_stop') if isinstance(m, dict) else None
    if rec is None:
        return DOC_JOINT_STOP_BLOCK, DOCUMENTED, None
    if not isinstance(rec, dict):
        return None, MODULE_RECORD, 'the joint stop is not a record (%r)' % (rec,)
    v = dict((k, _number(rec.get(k))) for k in JOINT_STOP_FIELDS if k != 'z')
    z = rec.get('z')
    z0, z1 = (_number(z[0]), _number(z[1])) if isinstance(z, (list, tuple)) and len(z) == 2 \
        else (None, None)
    shape = rec.get('shape') if isinstance(rec.get('shape'), str) else None
    by_ends = v['lo_deg'] is not None and v['hi_deg'] is not None
    by_arc = v['centre_deg'] is not None and v['arc_deg'] is not None
    if not by_ends and not by_arc:
        return None, MODULE_RECORD, ('the joint stop gives no angular extent of finite numbers '
                                     '(lo_deg and hi_deg, or centre_deg and arc_deg)')
    if by_ends:
        lo, hi = v['lo_deg'], v['hi_deg']
    else:
        lo, hi = v['centre_deg'] - v['arc_deg'] / 2.0, v['centre_deg'] + v['arc_deg'] / 2.0
    problems = []
    if by_ends and (v['centre_deg'] is not None or v['arc_deg'] is not None):
        mid = (lo + hi) / 2.0                                         # what lo and hi say
        c = mid if v['centre_deg'] is None else mid + _wrap180(v['centre_deg'] - mid)
        a = hi - lo if v['arc_deg'] is None else v['arc_deg']        # (modulo a turn)
        if max(abs(c - mid), abs(a - (hi - lo))) > JOINT_STOP_AGREE_DEG:
            problems.append('%s declare %.6g to %.6g deg, lo_deg and hi_deg %.6g to %.6g: two '
                            'blocks' % (' and '.join('%s %.6g' % (k, v[k]) for k in (
                                'centre_deg', 'arc_deg') if v[k] is not None),
                                        c - a / 2.0, c + a / 2.0, lo, hi))
            lo, hi = min(lo, c - a / 2.0), max(hi, c + a / 2.0)    # the widest reading
    if shape not in (None, 'plain'):
        problems.append('its shape %r: tapered flanks no number of the dump draws (only a '
                        'plain sector is measured)' % shape)
    drawable = 0.0 < hi - lo < 360.0
    if not drawable:
        problems.append('an arc of %.6g deg (need over 0 and under 360)' % (hi - lo))
    r_in, r_out = v['r_in'], v['r_out']
    seat = DOC_MODULE['fused_top']['disk_r']
    if r_in is None or r_out is None:
        problems.append('radii r_in %r, r_out %r are not finite numbers'
                        % (rec.get('r_in'), rec.get('r_out')))
        drawable = False
    elif not seat <= r_in < r_out:
        problems.append('radial extent r %.6g to %.6g mm (need r_out > r_in >= %.6g, the rotor '
                        'top it turns round)' % (r_in, r_out, seat))
        drawable = drawable and 0.0 <= r_in < r_out
    if z0 is None or z1 is None:
        problems.append('its z range %r is not two finite numbers' % (z,))
        drawable = False
    elif not z0 < z1:
        problems.append('axial extent z %.6g to %.6g mm' % (z0, z1))
        drawable = False
    if drawable and not problems:
        bad = _off_the_stator(lo, hi, r_in, r_out, z0, z1)
        if bad:
            problems.append(bad)
    buttress = None
    if drawable:
        buttress, bad = _buttress_of(rec, (lo + hi) / 2.0, (hi - lo) / 2.0, r_out, z0)
        if bad:
            problems.append(bad)
        lane = rec.get('lane_r_out')
        if lane is not None and (_number(lane) is None or
                                 abs(_number(lane) - r_out) > SUPPORT_AGREE_MM):
            problems.append('it states the lane r %r, its block reaches r %.6g' % (lane, r_out))
    block = _block(lo, hi, r_in, r_out, z0, z1, shape, MODULE_RECORD, buttress) \
        if drawable else None
    return block, MODULE_RECORD, '; '.join(problems) if problems else None


def _buttress_of(rec, centre, half, r_out, foot_z):
    """(drawn buttress sector or None, problem or None) of a joint stop record whose block
    reaches r_out with its foot at foot_z (`module_joint_stop`, EXO-965)."""
    from .material import FLUSH_TOL_MM          # material imports this module
    r_st = DOC_MODULE['stator_r']
    z_st = DOC_MODULE['stator_z']
    raw = rec.get('buttress')
    over = r_out > r_st + FLUSH_TOL_MM
    if raw is None:
        return None, ('its block stands out to r %.6g mm past the stator\'s r %.6g with no '
                      'buttress under it: the overhang is carried by nothing' % (r_out, r_st)
                      if over else None)
    sector, bad = support_sector(raw, centre)
    if bad:
        return None, 'its buttress is no solid: %s' % bad
    if not over:
        return sector, ('its buttress carries no overhang: the block ends at r %.6g mm, inside '
                        'the stator\'s r %.6g' % (r_out, r_st))
    bad = support_covers(sector, half, r_out, r_st)
    if bad is None and abs(sector['z'][1] - foot_z) > FLUSH_TOL_MM:
        bad = ('its top at z %.6g mm is off its block\'s foot at z %.6g'
               % (sector['z'][1], foot_z))
    if bad is None and (sector['z'][0] < z_st[0] - FLUSH_TOL_MM or
                        sector['z'][1] > z_st[1] + FLUSH_TOL_MM):
        bad = ('its z %.6g to %.6g mm leaves the stator wall (z %.6g to %.6g)'
               % (sector['z'][0], sector['z'][1], z_st[0], z_st[1]))
    return sector, None if bad is None else 'its buttress: %s' % bad


def module_joint_stops(mods):
    """[(block, source, problem)] of every module record (`module_joint_stop`), the plan read as
    a whole: once any module carries its own `joint_stop`, every module must (EXO-845 W2:
    deleting one record of the round 4 iiwa read that module as the documented 15 deg block
    and turned a FAILED arm into REPRODUCED); one without is then no block, named."""
    out = [module_joint_stop(m) for m in mods]
    own = [i for i, m in enumerate(mods) if isinstance(m, dict) and
           m.get('joint_stop') is not None]
    if own:
        for i, m in enumerate(mods):
            if i not in own:
                out[i] = (None, MODULE_RECORD, 'no joint_stop record while %d other modules of '
                          'the plan carry their own: its stator block is not known (the '
                          'documented 15 deg block is read only for a plan without records)'
                          % len(own))
    return out


def _off_the_stator(lo, hi, r_in, r_out, z0, z1):
    """None when the block stands on the stator's material (module_joint_stop), else why not:
    its foot on the top face's ring from the bearing seat (DOC_SEAT_R) to the stator's radius,
    at least CONTACT_MIN_MM2."""
    from .material import CONTACT_MIN_MM2, FLUSH_TOL_MM    # material imports this module
    top, r_st = DOC_MODULE['stator_z'][1], DOC_MODULE['stator_r']
    if not (z0 <= top + FLUSH_TOL_MM and z1 > top):
        return ('its foot at z %.6g mm is off the stator\'s top face z %.6g (the block floats '
                'or sinks into the stator)' % (z0, top))
    foot = math.pi * (_on_ring(r_out) ** 2 - _on_ring(r_in) ** 2) * (hi - lo) / 360.0
    if foot < CONTACT_MIN_MM2:
        return ('its foot on the stator\'s material (r %.6g to %.6g, outside the bearing seat) '
                'is %.3g mm2, under %.3g: the block stands off the stator' % (
                    DOC_SEAT_R, r_st, foot, CONTACT_MIN_MM2))
    return None


def _on_ring(r):
    """r clamped to the stator top face's material ring [DOC_SEAT_R, stator_r]."""
    return min(max(r, DOC_SEAT_R), DOC_MODULE['stator_r'])


def _wrap180(a):
    """An angle (deg) wrapped into [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


def joint_stop_volume_mm3(block):
    """Volume of a joint stop block (an annular sector), mm3."""
    return (math.pi * (block['r_out'] ** 2 - block['r_in'] ** 2) * block['arc_deg'] / 360.0
            * (block['z'][1] - block['z'][0]))


def stator_cm3(block):
    """The printed stator's volume, cm3, with this joint stop block instead of the documented
    one (STATOR_CM3 is the stator after the documented 15 deg cut); STATOR_CM3 for the
    documented block, and for a module whose block cannot be drawn (None). Information only
    (a mass estimate)."""
    if block is None or block is DOC_JOINT_STOP_BLOCK:
        return STATOR_CM3
    extra = joint_stop_volume_mm3(block['buttress']) if block.get('buttress') else 0.0
    return STATOR_CM3 + (joint_stop_volume_mm3(block) + extra
                         - joint_stop_volume_mm3(DOC_JOINT_STOP_BLOCK)) / 1000.0


def _number(v):
    """v as a finite float, or None: a string ("NaN" included), a bool, None, NaN or an
    infinity is not a dimension."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    v = float(v)
    return v if math.isfinite(v) else None


def module_differences(dumped):
    """Every field of DOC_MODULE (and its aliases, DOC_ALIASES) that the dump's `module`
    record does not match, as text ('joint_stop.lo_deg: doc 160.50225, dump 155.50225',
    'inserts.radius missing in the dump', 'stator_r: doc 27.0, dump 'NaN' (not a finite
    number)'); [] when they agree within MODULE_MATCH_TOL. A value that is not a finite number
    never matches. Fields with no documented value are not compared, but any number among them
    that is not finite is listed. Never raises.
    Source: score_arm.check_module_dims (same output on every record it accepted; EXO-653:
    NaN, strings and pad_t were accepted)."""
    diffs = []
    _walk_doc(DOC_MODULE, dumped, '', diffs)          # not a record: every field is missing
    if not isinstance(dumped, dict):
        return diffs
    for alias, field in sorted(DOC_ALIASES.items()):
        if alias in dumped:
            _walk_doc(DOC_MODULE[field], dumped[alias], alias + '.', diffs)
    for path, v in _undocumented_numbers(dumped):
        if _number(v) is None:
            diffs.append('%s: dump %r (not a finite number)' % (path, v))
    return diffs


def _walk_doc(doc, got, path, diffs):
    """Compare one documented value (dict, list or number) with the dumped one."""
    if isinstance(doc, dict):
        for k, v in doc.items():
            if not isinstance(got, dict) or k not in got:
                diffs.append('%s%s missing in the dump' % (path, k))
                continue
            _walk_doc(v, got[k], path + k + '.', diffs)
    elif isinstance(doc, list):
        if not isinstance(got, list) or len(got) != len(doc):
            diffs.append('%s: doc %r, dump %r' % (path[:-1], doc, got))
            return
        for k, (a, b) in enumerate(zip(doc, got)):
            _walk_doc(a, b, path + '%d.' % k, diffs)
    else:
        g = _number(got)
        if g is None:
            diffs.append('%s: doc %r, dump %r (not a finite number)' % (path[:-1], doc, got))
        elif abs(float(doc) - g) > MODULE_MATCH_TOL:
            diffs.append('%s: doc %r, dump %r' % (path[:-1], doc, got))


def _undocumented_numbers(dumped, doc=DOC_MODULE, path=''):
    """(path, value) of every leaf value under the dump's module record that DOC_MODULE (or an
    alias) does not document: lists of lists, numbers, strings."""
    out = []
    items = dumped.items() if isinstance(dumped, dict) else enumerate(dumped) \
        if isinstance(dumped, list) else ()
    for k, v in items:
        if isinstance(dumped, dict) and path == '' and k in DOC_ALIASES:
            continue
        sub_doc = None
        if isinstance(doc, dict) and k in doc:
            sub_doc = doc[k]
        elif isinstance(doc, list) and isinstance(k, int) and k < len(doc):
            sub_doc = doc[k]
        key = '%s%s' % (path, k)
        if isinstance(v, (dict, list)):
            out += _undocumented_numbers(v, sub_doc if isinstance(sub_doc, (dict, list))
                                         else None, key + '.')
        elif sub_doc is None:
            out.append((key, v))
    return out
