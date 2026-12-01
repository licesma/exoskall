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
`check_module_dims` (here `module_differences`), values and behaviour unchanged.
"""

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


def module_differences(dumped):
    """Every field of DOC_MODULE that the dump's `module` record does not match, as text
    ('joint_stop.lo_deg: doc 160.50225, dump 155.50225', 'inserts.radius missing in the dump');
    [] when they agree within MODULE_MATCH_TOL. Fields the dump has beyond DOC_MODULE are not
    compared. Source: score_arm.check_module_dims (same output)."""
    diffs = []

    def walk(doc, got, path):
        if isinstance(doc, dict):
            for k, v in doc.items():
                if not isinstance(got, dict) or k not in got:
                    diffs.append('%s%s missing in the dump' % (path, k))
                    continue
                walk(v, got[k], path + k + '.')
        elif isinstance(doc, list):
            if not isinstance(got, list) or len(got) != len(doc):
                diffs.append('%s: doc %r, dump %r' % (path[:-1], doc, got))
                return
            for k, (a, b) in enumerate(zip(doc, got)):
                walk(a, b, path + '%d.' % k)
        else:
            if got is None or abs(float(doc) - float(got)) > MODULE_MATCH_TOL:
                diffs.append('%s: doc %r, dump %r' % (path[:-1], doc, got))
    walk(DOC_MODULE, dumped, '')
    return diffs
