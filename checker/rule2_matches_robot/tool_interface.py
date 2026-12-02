"""The robot's tool interface, as rule 2c reads it from the corpus (`tool_interface`, EXO-917).

The corpus records, for every headline arm and YAM, the arm side of the interface the robot's
real gripper or tool bolts on, from the maker's drawing, manual or CAD (arms/corpus.json
`conventions`, `tool_interface`): a face frame in a URDF link (`frame`: link, outward normal,
x axis in the face, origin on the face plane), the threaded and plain holes in that frame
(`holes`: x, y, thread, diameter, depth, kind, axis normal or radial with z), the register
(`register`: a recess or a boss, round or hex, diameter, fit, depth), the locating pin hole
(`pin`), the face's outer diameter (`face_diameter_mm`) and a confidence per part (holes,
register, pin, face, frame). Only these fields are read; the summary, notes and basis are text.

`interface(entry, urdf)` reads them into an `Interface`: the face frame at home (world mm,
R's columns its x, y and outward normal), each part with whether it can be judged (`known`:
its confidence one of CONFIDENT, its record not null; otherwise why not). A part that cannot be
judged is NOT CHECKED for that part, never a pass; an arm whose corpus entry records no
interface (the extended set) is judged at its flange as before (rule 2c states it).

Where the corpus also states the ISO 9409-1 fields (`flange_pattern`, `flange_bolt_circle_mm`,
`flange_bolt_count`, `flange_thread`, `flange_pin_direction`: set exactly where the interface is
an ISO flange), they must say what `tool_interface` says (`corpus_disagreements`): the count and
thread of the threaded holes, their pitch circle, the pin's direction from the face origin and,
where ISO_PIN_D_MM has the flange's size, the pin's diameter. The checker's own reading:
nothing here comes from the generator.

Fits (ISO 286-2): FIT_DEVIATIONS_MM holds, per fit letter class the corpus uses and per
nominal size range, the (lower, upper) deviation in mm; a hole is accepted from its nominal
size plus the lower deviation to the nominal plus the upper deviation plus PRINT_ALLOWANCE_MM,
a boss from the nominal plus the lower deviation less the allowance to the nominal plus the
upper deviation. A fit the table does not hold is read as the nominal size, the allowance on
the side that eases the fit (stated in the information).
"""
import collections
import math

from ..common.transforms import add, col, cross, dot, mv, norm, sub, unit
from ..common.validate import finite, vector_problem

CONFIDENT = ('high', 'medium')   # a corpus part is judged at these confidences (the generator
                                 # builds at the same ones); low or null: NOT CHECKED
PRINT_ALLOWANCE_MM = 0.2         # a printed hole may be drawn this much over its fit (a print
                                 # closes holes and swells bosses by about this), a boss this much
                                 # under; the pin hole's PIN_HOLE_CLEARANCE_MM of before
FRAME_UNIT_TOL = 1e-6            # the corpus normal and x axis are unit and square within this
# ISO 286-2 deviations (mm) of the fits in the corpus records, by the nominal size range
# (over, up to and including): H7 holes (Table 17: 3 to 6 mm +0.012, 6 to 10 +0.015, 18 to 30
# +0.021, 30 to 50 +0.025, 50 to 80 +0.030; the makers' drawings print the same: Rethink
# 'dia 6 +0.012/0 (H7)' and 'dia 25 +0.021/0 (H7)', UFACTORY 'dia 31.50 +0.025/0'), h8
# shafts (Table 24: 50 to 80 mm -0.046).
FIT_DEVIATIONS_MM = {
    'H7': ((3.0, 6.0, 0.0, 0.012), (6.0, 10.0, 0.0, 0.015), (10.0, 18.0, 0.0, 0.018),
           (18.0, 30.0, 0.0, 0.021), (30.0, 50.0, 0.0, 0.025), (50.0, 80.0, 0.0, 0.030)),
    'h8': ((30.0, 50.0, -0.039, 0.0), (50.0, 80.0, -0.046, 0.0)),
}
# The locating pin's diameter by ISO 9409-1 flange size (the pitch circle, mm): 6 mm on the 50
# mm flanges of the corpus (UR manual 9.2, Franka handbook p. 45 and FR3 Fig. 5.14, KUKA Fig.
# 4-1) and on the 40 mm one (Rethink's 'Standard Tool Plate Dimensions', 'designed per the ISO
# 9409-1-40-4-M6': 'dia 6 +0.012/0 (H7)', EXO-949). The standard's own table was not read (no
# public copy); other sizes are not held, so their pin is not compared with it.
ISO_PIN_D_MM = {40.0: 6.0, 50.0: 6.0}
ISO_AGREE_MM = 0.01              # the flange_* fields and tool_interface agree this closely

Part = collections.namedtuple('Part', 'record known why')


class Face(object):
    """The interface's face at home: `link`, `source`, `R` (world, columns x, y, outward
    normal), `origin` (world mm), `axis_name` ('normal'), `axis` and `normal` (the outward
    normal: the corpus states it), `beyond_previous_mm` (None: the sense is the corpus's) and
    the face's offset from its link's origin (`offset_mm`)."""

    def __init__(self, link, R, origin, offset_mm):
        self.link, self.R, self.origin, self.offset_mm = link, R, origin, offset_mm
        self.source = 'corpus tool_interface face (EXO-917)'
        self.axis_name = 'normal'
        self.axis = self.normal = col(R, 2)
        self.beyond_previous_mm = None

    def point(self, x, y, z=0.0):
        """A point given in the face frame (mm), in the world at home."""
        return add(self.origin, mv(self.R, (x, y, z)))


class Interface(object):
    """The corpus tool interface of one arm: `kind`, `face` (a Face, or None when the frame
    cannot be read: `frame_why`), and the parts `holes`, `register`, `pin`, `face_diameter`
    as `Part(record, known, why)`."""

    def __init__(self, ti, face, frame_why):
        self.record, self.kind, self.face, self.frame_why = ti, ti.get('kind'), face, frame_why
        conf = ti.get('confidence') if isinstance(ti.get('confidence'), dict) else {}
        self.confidence = conf
        self.holes = _part(ti.get('holes'), conf.get('holes'), 'holes')
        self.register = _part(ti.get('register'), conf.get('register'), 'register')
        self.pin = _part(ti.get('pin'), conf.get('pin'), 'pin')
        self.face_diameter = _part(finite(ti.get('face_diameter_mm')), conf.get('face'),
                                   'face diameter')


def _part(record, confidence, what):
    if record is None:
        return Part(None, False, 'the corpus records no %s (unknown)' % what)
    if confidence not in CONFIDENT:
        return Part(record, False, 'the corpus gives its %s at confidence %s (judged at %s)'
                    % (what, confidence, ' or '.join(CONFIDENT)))
    return Part(record, True, None)


def interface(entry, urdf):
    """The arm's Interface from its corpus entry, or None when the entry records none."""
    ti = entry.get('tool_interface')
    if not isinstance(ti, dict):
        return None
    face, why = face_of(ti, urdf)
    return Interface(ti, face, why)


def face_of(ti, urdf):
    """(Face, None) of a tool_interface record's frame at home, or (None, why it cannot be
    read: confidence, link, axes)."""
    fr = ti.get('frame') if isinstance(ti.get('frame'), dict) else {}
    conf = (ti.get('confidence') or {}).get('frame') if isinstance(ti.get('confidence'),
                                                                    dict) else None
    if conf not in CONFIDENT:
        return None, 'its face frame is of confidence %s' % conf
    n, x = fr.get('normal'), fr.get('x_axis')
    o = fr.get('origin_mm') if fr.get('origin_mm') is not None else [0.0, 0.0, 0.0]
    bad = vector_problem(n) or vector_problem(x) or vector_problem(o)
    if bad:
        return None, 'its face frame is not three vectors of finite numbers (%s)' % bad
    n, x, o = tuple(float(v) for v in n), tuple(float(v) for v in x), tuple(float(v) for v in o)
    if abs(norm(n) - 1.0) > FRAME_UNIT_TOL or abs(norm(x) - 1.0) > FRAME_UNIT_TOL or \
            abs(dot(n, x)) > FRAME_UNIT_TOL:
        return None, 'its face normal and x axis are not unit and square'
    try:
        RL, tL = urdf.link_frame(fr.get('link'), {})
    except KeyError:
        return None, 'its face frame link %r is not in the URDF' % (fr.get('link'),)
    y = cross(n, x)
    cols = [mv(RL, v) for v in (x, y, n)]
    R = tuple(tuple(cols[c][r] for c in range(3)) for r in range(3))
    return Face(fr['link'], R, add(tL, mv(RL, o)), norm(o)), None


def fit_range_mm(nominal, fit, is_hole):
    """(least, greatest) diameter accepted for a feature of `nominal` mm and ISO fit `fit` (a
    hole or a boss), with PRINT_ALLOWANCE_MM on the side that eases the fit; and whether the
    fit was read from FIT_DEVIATIONS_MM."""
    for lo, hi, dl, du in FIT_DEVIATIONS_MM.get(fit, ()) if isinstance(fit, str) else ():
        if lo < nominal <= hi:
            if is_hole:
                return (nominal + dl, nominal + du + PRINT_ALLOWANCE_MM), True
            return (nominal + dl - PRINT_ALLOWANCE_MM, nominal + du), True
    if is_hole:
        return (nominal, nominal + PRINT_ALLOWANCE_MM), False
    return (nominal - PRINT_ALLOWANCE_MM, nominal), False


def normal_holes(holes):
    """The recorded holes drilled along the face normal (the default axis)."""
    return [h for h in holes or [] if isinstance(h, dict) and h.get('axis', 'normal') == 'normal']


def radial_holes(holes):
    """The recorded holes into the side of a hub (axis 'radial')."""
    return [h for h in holes or [] if isinstance(h, dict) and h.get('axis') == 'radial']


def corpus_disagreements(entry, iface):
    """[sentences] where the corpus's ISO 9409-1 fields disagree with its tool_interface (both
    from the maker's drawing, corpus_stats --check keeps them in step): [] when they agree or
    the entry has no flange pattern."""
    if not entry.get('flange_pattern') or iface is None:
        return []
    out = []
    threaded = [h for h in normal_holes(iface.holes.record) if h.get('thread')]
    n, th, pcd = entry.get('flange_bolt_count'), entry.get('flange_thread'), \
        finite(entry.get('flange_bolt_circle_mm'))
    if n != len(threaded):
        out.append('flange_bolt_count %r, tool_interface %d threaded holes' % (n, len(threaded)))
    if any(h.get('thread') != th for h in threaded):
        out.append('flange_thread %r, tool_interface threads %s'
                   % (th, sorted(set(str(h.get('thread')) for h in threaded))))
    radii = [math.hypot(float(h['x']), float(h['y'])) for h in threaded
             if finite(h.get('x')) is not None and finite(h.get('y')) is not None]
    if pcd is None or any(abs(2.0 * r - pcd) > ISO_AGREE_MM for r in radii):
        out.append('flange_bolt_circle_mm %r, tool_interface holes on %s' % (
            entry.get('flange_bolt_circle_mm'), sorted(set(round(2.0 * r, 3) for r in radii))))
    pin = iface.pin.record if isinstance(iface.pin.record, dict) else {}
    pdir = entry.get('flange_pin_direction')
    if pin.get('kind') == 'hole' and pdir is not None and not vector_problem(pdir) and \
            iface.face is not None and finite(pin.get('x')) is not None and \
            finite(pin.get('y')) is not None:
        fr = iface.record.get('frame') or {}
        n_, x_ = tuple(float(v) for v in fr['normal']), tuple(float(v) for v in fr['x_axis'])
        y_ = cross(n_, x_)
        d = tuple(float(pin['x']) * a + float(pin['y']) * b for a, b in zip(x_, y_))
        if norm(d) <= 0.0 or norm(sub(unit(d), unit(tuple(float(v) for v in pdir)))) > \
                ISO_AGREE_MM:
            out.append('flange_pin_direction %r, tool_interface pin at (%s, %s)'
                       % (pdir, pin.get('x'), pin.get('y')))
    want = ISO_PIN_D_MM.get(pcd)
    if pin.get('kind') == 'hole' and want is not None and \
            abs((finite(pin.get('diameter_mm')) or 0.0) - want) > ISO_AGREE_MM:
        out.append('the ISO 9409-1 %g mm flange\'s %g mm pin, tool_interface pin %r'
                   % (pcd, want, pin.get('diameter_mm')))
    return out
