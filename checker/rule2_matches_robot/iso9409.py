"""The robot's tool flange bolt pattern (ISO 9409-1), as rule 2c reads the corpus `flange_pattern`.

A robot flange of ISO 9409-1 form A carries n threaded holes on a pitch circle of diameter d1
and one dowel pin hole on the same circle that clocks the tool. The checker places them in the
flange's mechanical interface frame (ISO 9787): z out of the flange along the tool, x through
the dowel pin hole; the threaded holes sit half a hole spacing (180 / n deg) off the pin, so
the pattern is symmetric about the pin's radius and needs no handedness. UNVERIFIED: the pin on
x is read from ISO 9787 (x through the orientation feature), not from each maker's drawing.

`pattern(text)` reads a corpus designation ('EN ISO 9409-1-50-4-M6 (UR e-Series datasheet)',
'DIN ISO 9409-1-A50 (Franka datasheet)'); `reference_axis(R, tool)` takes the x axis of that
frame from a URDF flange frame; `places(...)` gives where each hole and the pin belong on the
mount face. The checker's own reading: nothing here comes from the generator.
"""
import math
import re

from ..common.transforms import col, dot

# Pitch circle d1 (mm) -> (threaded holes, thread, dowel pin diameter mm). Only the size the
# corpus names (UR e-Series 50-4-M6, Franka and KUKA iiwa A50: datasheets quoted in
# arms/corpus.json); another size is reported as unknown rather than guessed.
ISO9409_1_SIZES = {50.0: (4, 'M6', 6.0)}

_DESIGNATION = re.compile(r'9409-1-A?(\d+(?:\.\d+)?)(?:-(\d+)-M(\d+))?')


def pattern(text):
    """{'pcd', 'n', 'thread', 'pin_d', 'text'} of a designation, or None when the text names no
    size this module knows (d1 not in ISO9409_1_SIZES)."""
    m = _DESIGNATION.search(text or '')
    if not m or float(m.group(1)) not in ISO9409_1_SIZES:
        return None
    d1 = float(m.group(1))
    n, thread, pin_d = ISO9409_1_SIZES[d1]
    if m.group(2):
        n, thread = int(m.group(2)), 'M%s' % m.group(3)
    return {'pcd': d1, 'n': n, 'thread': thread, 'pin_d': pin_d, 'text': text}


def reference_axis(R, tool):
    """The ISO 9787 x axis (world) of a URDF flange frame R (rotation, columns its axes): the
    frame axis most nearly along the tool direction is its tool axis, the next one in cyclic
    order (z then x, x then y, y then z) is x. A flange whose own z is the tool axis keeps its
    x (Franka link8, KUKA iiwa link_ee); the ROS-Industrial `flange` (UR, ABB, FANUC) has the
    tool along its x and `tool0`'s x along its y."""
    k_tool = max(range(3), key=lambda k: abs(dot(col(R, k), tool)))
    return col(R, (k_tool + 1) % 3)


def places(pat, centre, ref_deg):
    """(holes [(x, y)], pin (x, y)) of pattern `pat` on a face, in the face's own xy frame:
    centred on `centre` (the flange origin on the face), the pin on the pitch circle at angle
    `ref_deg` (the flange's reference axis), the holes 180 / n deg off it and 360 / n apart."""
    r = pat['pcd'] / 2.0

    def at(deg):
        a = math.radians(deg)
        return (centre[0] + r * math.cos(a), centre[1] + r * math.sin(a))
    n = pat['n']
    holes = [at(ref_deg + 180.0 / n + 360.0 * k / n) for k in range(n)]
    return holes, at(ref_deg)
