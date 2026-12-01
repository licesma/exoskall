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
DOC_PAD_FACE_Z, M3_HEAD_R, M3_HEAD_H, CAP_DEG, STATOR_CM3, BOTTOM_CM3 and
`check_module_dims` (here `module_differences`), values unchanged. EXO-653: a value that is not
a finite number ("NaN" included) never matches, `pad_t` is compared as the rotor pad thickness,
and undocumented fields are named (`module_fields_not_compared`) and must still be finite.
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

# The M3 socket head (ISO 4762, O5.5 x 3.0): "the M3 head (O5.5 x 3.0) seats here".
M3_HEAD_R = 2.75
M3_HEAD_H = 3.0

# The single-turn cap: with a 15 deg joint stop the link stop takes the rest, so the module can
# limit a range of at most 360 - 2 x 15 = 330 deg ("Joint limits are mechanical").
CAP_DEG = 330.0

# Volumes for a mass estimate (information only): the stator after the 15 deg stop cut
# (25685.1 mm3, EXO-208) and the rotor bottom (3865.869 mm3).
STATOR_CM3 = 25.6851
BOTTOM_CM3 = 3.865869

# Two numbers in a dump's module record are "the same" within this (scorer-3 check_module_dims).
MODULE_MATCH_TOL = 1e-3

# Fields the generator writes under another name for a documented dimension: the rotor pad's
# thickness is also written as `pad_t` (exo-joint.md: "face z = armgen.PAD_T = 8").
DOC_ALIASES = {'pad_t': 'rotor_pad_t'}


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
    that is not finite is listed (`module_fields_not_compared` names them). Never raises.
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


def module_fields_not_compared(dumped):
    """Paths of the dump's module record that no documented value covers (the planner's
    `module_profile`, `planner_rules`, `rotor_holes.bolt_l`, ...): information, so a reader
    knows what the comparison left out."""
    if not isinstance(dumped, dict):
        return []
    return [p for p, _v in _undocumented_numbers(dumped)]
