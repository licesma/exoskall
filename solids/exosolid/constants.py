"""Numbers the plan dump does not carry, copied from the pure-Python modules.

Every value below was read at HEAD af35375 and is identical at the tags gen-v0, gen-v1,
gen-v2 and gen-v3 (checked with `git show <tag>:<file>`; tests/test_constants.py repeats the
check). Where a dump carries a number itself, the builder uses the dump's number instead.
"""

# fusion_scripts/BuildArm/armgen.py: the rotor end of every link (EXO-370/383/394)
TOP_SHOULDER_R = 16.2            # flat race shoulder r 15.05..16.2, then a 45 deg chamfer to r 18
TOP_CENTRE_R = 6.9               # O13.8 centre hole through pad and top
TOP_RECESS_R = 8.0               # underside recess for the rotor bottom's boss
TOP_RECESS_Z = (-8.0, -5.4)
TOP_PEG_AT = 12.2                # register socket circle
TOP_PEG_ANGLES = tuple(22.5 + 45.0 * k for k in range(8))
TOP_SOCKET_R, TOP_SOCKET_D = 1.65, 2.1
# armgen.py: the assembly mark on the stator-pad face (EXO-341)
ALIGN_MARK_ANGLE = 90.0
ALIGN_MARK_W = 0.6
ALIGN_MARK_D = 0.4
ALIGN_MARK_R_IN, ALIGN_MARK_R_OUT = 23.5, 27.6
# fusion_scripts/BuildArm/BuildArm.py and BuildArmGen.py: how the Fusion builder draws
JOIN_OVERLAP = 1.0               # the fused top's profile starts 1 mm up inside the pad
CUT_EPS = 0.5                    # every cut runs 0.5 past the faces it opens
TOP_PROFILE_R0 = 6.0             # the revolved top starts at r 6 (inside the O13.8 hole anyway)
INDEX_NOTCH = (1.0, 0.5, 0.5)    # end link index: radial depth in, past the rim, half width
# fusion_scripts/BuildArm/rangegate.py: the planner's own screw heads (ISO 4762 M3, O5.5 x 3.0)
HEAD_R = 2.75
HEAD_H = 3.0

PROVENANCE = {
    'armgen.py': ['TOP_SHOULDER_R', 'TOP_CENTRE_R', 'TOP_RECESS_R', 'TOP_RECESS_Z', 'TOP_PEG_AT',
                  'TOP_PEG_ANGLES', 'TOP_SOCKET_R', 'TOP_SOCKET_D', 'ALIGN_MARK_ANGLE',
                  'ALIGN_MARK_W', 'ALIGN_MARK_D', 'ALIGN_MARK_R_IN', 'ALIGN_MARK_R_OUT'],
    'BuildArm.py': ['JOIN_OVERLAP'],
    'BuildArmGen.py': ['CUT_EPS (eps = 0.5 in build_link / _rotor_cuts)',
                       'TOP_PROFILE_R0 (r0 = 6.0 in _rotor_adds)',
                       'INDEX_NOTCH (rect r-1.0 .. r+0.5, +-0.5 in build_planned_end_link)'],
    'rangegate.py': ['HEAD_R', 'HEAD_H'],
    'read_at': 'af35375 (HEAD when EXO-633 started); equal at gen-v0, gen-v1, gen-v2, gen-v3',
}
