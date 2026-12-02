"""The robot's tool flange bolt pattern (ISO 9409-1), as rule 2c reads the corpus `flange_pattern`.

A robot flange of ISO 9409-1 form A carries n threaded holes on a pitch circle of diameter d1
and one dowel pin hole on the same circle. ISO 9409-1 clause 4.1 puts the pin on the +Xm axis
of the mechanical interface frame (ISO 9787) and the threaded holes half a hole spacing
(180 / n deg) off it (read by Fable, EXO-702; UR's UR5e drawing agrees). Which axis of a URDF
flange frame is Xm is NOT sourced per robot (owner, 2026-12-01: the pin is not judged). For
the four-hole patterns of the corpus the hole places do not depend on it: a pin on +x, -x, +y
or -y gives the same four places (45 deg off each axis).

`pattern(text)` reads a corpus designation ('EN ISO 9409-1-50-4-M6 (UR e-Series datasheet)',
'DIN ISO 9409-1-A50 (Franka datasheet)'); `reference_axis(R, axis_name)` takes an in-plane
axis of the flange frame; `hole_places(...)` gives where each threaded hole belongs on the
mount face. The checker's own reading: nothing here comes from the generator.
"""
import math
import re

from ..common.transforms import col

# Pitch circle d1 (mm) -> (threaded holes, thread, dowel pin diameter mm). Only the size the
# corpus names (UR e-Series 50-4-M6, Franka and KUKA iiwa A50: datasheets quoted in
# arms/corpus.json); another size is reported as unknown rather than guessed.
ISO9409_1_SIZES = {50.0: (4, 'M6', 6.0)}

_DESIGNATION = re.compile(r'9409-1-A?(\d+(?:\.\d+)?)(?:-(\d+)-M(\d+))?')


def pattern(text):
    """{'pcd', 'n', 'thread', 'pin_d', 'text'} of a designation, or None when the text names no
    size this module knows (d1 not in ISO9409_1_SIZES)."""
    m = _DESIGNATION.search(text if isinstance(text, str) else '')
    if not m or float(m.group(1)) not in ISO9409_1_SIZES:
        return None
    d1 = float(m.group(1))
    n, thread, pin_d = ISO9409_1_SIZES[d1]
    if m.group(2):
        n, thread = int(m.group(2)), 'M%s' % m.group(3)
    return {'pcd': d1, 'n': n, 'thread': thread, 'pin_d': pin_d, 'text': text}


def reference_axis(R, axis_name):
    """An in-plane axis of the flange frame R (columns its axes) whose flange normal is the axis
    `axis_name` (checker.common.flange.flange_axis): the next axis in cyclic order (z then x,
    x then y, y then z). For n = 4 any in-plane axis gives the same hole places."""
    return col(R, ('xyz'.index(axis_name) + 1) % 3)


def hole_places(pat, centre, ref_deg):
    """[(x, y)] of the pattern's threaded holes on a face, in the face's own xy frame: on the
    pitch circle round `centre` (the flange origin on the face), 180 / n deg off the reference
    angle `ref_deg` and 360 / n apart."""
    r, n = pat['pcd'] / 2.0, pat['n']
    angles = [math.radians(ref_deg + 180.0 / n + 360.0 * k / n) for k in range(n)]
    return [(centre[0] + r * math.cos(a), centre[1] + r * math.sin(a)) for a in angles]
