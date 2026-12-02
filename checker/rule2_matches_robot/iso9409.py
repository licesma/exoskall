"""The robot's tool flange bolt pattern (ISO 9409-1), as rule 2c reads it from the corpus.

The corpus (arms/corpus.json since e3496e2, EXO-822) states, for every robot whose flange has a
bolt pattern: `flange_pattern` (the designation), `flange_bolt_circle_mm` (the pitch circle),
`flange_bolt_count`, `flange_thread`, and `flange_pin_direction`: the locating pin's direction
from the flange origin, a unit vector in the flange link's frame, read from the maker drawing
(null where no drawing settles it). Only these fields are read: the designation text is a label
(it is never parsed: A50 is 4 holes on Franka, 7 on the iiwa). The maker drawings dimension the
threaded holes from the pin (EXO-839 UR, EXO-840 Franka, EXO-841 KUKA), so the holes are placed
from it:
  * 4 holes (UR e-Series 50-4-M6, Franka A50): 45 and 135 deg either side of the pin;
  * 7 holes (KUKA iiwa basic flange 50-7-M6): every 45 deg, the pin in the eighth place.
Where the corpus gives no pin direction, a 4-hole pattern is placed from an axis of the flange
frame in its plane (its four places are the same for any of the four directions); a pattern
whose places need the pin cannot be placed.

Each threaded hole takes the gripper's bolt through a heat-set insert pressed into the printed
face, so its bore is the insert's for the corpus thread (THREAD_HOLE_D_MM).

`corpus_pattern(entry)` reads these fields; `places(pat, centre, pin_deg)` gives where each
threaded hole and the pin hole belong on the mount face. The checker's own reading: nothing here
comes from the generator.
"""
import math

from ..common.transforms import col
from ..common.validate import finite, vector_problem

# Where each threaded hole lies, counted from the locating pin round the pitch circle (deg), by
# hole count, as the maker drawings dimension them (EXO-839, EXO-840, EXO-841).
HOLE_ANGLES_FROM_PIN_DEG = {4: (45.0, 135.0, 225.0, 315.0),
                            7: (45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)}
# The locating pin's diameter by pitch circle (mm): 6 H7 on every 50 mm flange of the corpus (UR
# manual 9.2, Franka handbook p. 45 and FR3 Fig. 5.14, KUKA Fig. 4-1).
PIN_D_MM = {50.0: 6.0}
# The bore of a threaded hole by the corpus thread (mm across): the heat-set insert the gripper's
# bolt screws into is pressed into it. M6: 8.1 mm, the bore the generators drill for an M6 insert
# (gen-v3 and round 4: r 4.05). Provisional, to be confirmed by a printed test piece. A thread not
# listed is not sized (the pattern is then unknown).
THREAD_HOLE_D_MM = {'M6': 8.1}


def corpus_pattern(entry):
    """The robot's flange pattern from its corpus entry, or None when the entry names none:
    {'text', 'pcd', 'n', 'thread', 'hole_d' (the bore its thread needs, THREAD_HOLE_D_MM),
    'pin_d', 'pin_direction' (3 numbers or None), 'unknown' (why the holes cannot be placed or
    sized, or None)}. The pitch circle, count and thread are the corpus numbers alone: the
    designation `text` is never parsed."""
    text = entry.get('flange_pattern')
    if not text:
        return None
    pcd = finite(entry.get('flange_bolt_circle_mm'))
    n = entry.get('flange_bolt_count')
    thread = entry.get('flange_thread')
    pin = entry.get('flange_pin_direction')
    pin = [float(v) for v in pin] if pin is not None and not vector_problem(pin) else None
    pat = {'text': text, 'pcd': pcd, 'n': n, 'thread': thread,
           'hole_d': THREAD_HOLE_D_MM.get(thread) if isinstance(thread, str) else None,
           'pin_d': PIN_D_MM.get(pcd), 'pin_direction': pin, 'unknown': None}
    if pcd is None or pat['pin_d'] is None:
        pat['unknown'] = 'the pitch circle %r is not one the checker knows' % (pcd,)
    elif n not in HOLE_ANGLES_FROM_PIN_DEG:
        pat['unknown'] = 'the corpus bolt count %r is not one the checker places' % (n,)
    elif pin is None and n != 4:
        pat['unknown'] = ('the %d hole places are measured from the pin, whose direction the '
                          'corpus does not give' % n)
    elif pat['hole_d'] is None:
        pat['unknown'] = 'the corpus thread %r is not one the checker sizes' % (thread,)
    return pat


def in_plane_axis(R, axis_name):
    """An axis of the flange frame R (columns) in the flange's plane, its normal being the axis
    `axis_name`: the next in cyclic order. Used only where the corpus gives no pin direction,
    for a 4-hole pattern, whose places do not depend on which in-plane axis is taken."""
    return col(R, ('xyz'.index(axis_name) + 1) % 3)


def places(pat, centre, pin_deg):
    """([(x, y)] of the threaded holes, (x, y) of the pin hole) on a face, in the face's own xy
    frame: on the pitch circle round `centre` (the flange origin on the face), the pin at angle
    `pin_deg`, the holes at HOLE_ANGLES_FROM_PIN_DEG from it."""
    r = pat['pcd'] / 2.0

    def at(deg):
        return (centre[0] + r * math.cos(math.radians(deg)),
                centre[1] + r * math.sin(math.radians(deg)))
    return [at(pin_deg + a) for a in HOLE_ANGLES_FROM_PIN_DEG[pat['n']]], at(pin_deg)
