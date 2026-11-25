#!/usr/bin/env python3
"""Left arm joints on two P1S plates (EXO-470): 7x stator + 7x bottom, the current pinned nut joint.

    python3 -I tools/bambu_plate_exo470.py --plate joints_left_a            # build + read back
    python3 -I tools/bambu_plate_exo470.py --plate joints_left_b
    python3 -I tools/bambu_plate_exo470.py --plate joints_left_a --check    # read back only

Thin wrapper over tools/bambu_plate_exo343.py (same builder, same standard settings, same --check):
it registers the two plates in that module's PLATES / PLATE_SETTINGS / PLATE_MARGIN at run time, so
the shared builder file stays untouched. One joint = 1 `stator.3mf` + 1 `bottom.3mf` (the rotor top is
fused into each link since EXO-370); the same two parts serve J1..J7 on either arm (the XL330 cannot
be mirrored, so the generator places the unmirrored module at every joint: EXO-42, EXO-111).
Orientation as joints34 / stators6 / link7h: stator as exported (underside on the bed), bottom as
exported (O35 plate down, pegs up). Gaps 12 (as joints34 / joints67), blocks centred, global no_brim.
"""
import os, sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bambu_plate_exo343 as B   # noqa: E402

# joints_left_a: 4 joints. Stators 2 x 2 at 66 pitch on the left, bottoms 2 x 2 at 47 pitch on the
# right; block 214 x 120 (54+12+54+12+35+12+35), centred: x 21..235, y 68..188.
JL_A_LAYOUT = [
    ('stator_1', 'stator', None, (48.0, 161.0)),
    ('stator_2', 'stator', None, (114.0, 161.0)),
    ('stator_3', 'stator', None, (48.0, 95.0)),
    ('stator_4', 'stator', None, (114.0, 95.0)),
    ('bottom_1', 'bottom', None, (170.5, 151.5)),
    ('bottom_2', 'bottom', None, (217.5, 151.5)),
    ('bottom_3', 'bottom', None, (170.5, 104.5)),
    ('bottom_4', 'bottom', None, (217.5, 104.5)),
]
# joints_left_b: 3 joints. Stators in a row at 66 pitch at the back, bottoms in a row at 47 pitch in
# front; block 186 x 101 (54+12+35), centred: x 35..221, y 77.5..178.5.
JL_B_LAYOUT = [
    ('stator_5', 'stator', None, (62.0, 151.5)),
    ('stator_6', 'stator', None, (128.0, 151.5)),
    ('stator_7', 'stator', None, (194.0, 151.5)),
    ('bottom_5', 'bottom', None, (81.0, 95.0)),
    ('bottom_6', 'bottom', None, (128.0, 95.0)),
    ('bottom_7', 'bottom', None, (175.0, 95.0)),
]
NEW = {
    'joints_left_a': (os.path.join(B.PARTS, 'joints_left_a.bambu.3mf'), 'joints_left_a', JL_A_LAYOUT),
    'joints_left_b': (os.path.join(B.PARTS, 'joints_left_b.bambu.3mf'), 'joints_left_b', JL_B_LAYOUT),
}
B.PLATES.update(NEW)
for p in NEW:
    B.PLATE_SETTINGS[p] = B.SUPPORT_EXO405   # standard: PLA-CF Matcha Green, normal supports, no_brim
    B.PLATE_MARGIN[p] = 10.0

if __name__ == '__main__':
    a = sys.argv
    plate = a[a.index('--plate') + 1]
    assert plate in NEW, plate
    if '--check' not in a:
        B.build(plate)
    B.check(B.PLATES[plate][0])
