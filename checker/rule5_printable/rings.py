"""Screw rings: the material round every screw hole of a printed part, each with what bounds it.

Every ring is a width in mm, measured to the nearest thing that ends or interrupts the flat
material round the hole, as the planner's own `armgen.hole_flat_rings` measures it:

  insert holes (3 per plate, both plate faces): to the plate's outline, the actuator opening,
      the other insert holes and where the ribbon crosses that face;
  rotor pad holes (4 per pad), the pad's OUTER face: the counterbore (r 3.1) opens this face,
      so the wall from the counterbore to the pad's edge and to the next counterbore is the
      material round the screw there (Codex EXO-581: a pad of r 15 leaves 0.9 mm, scorer-3
      measured 2.4 from the hole); from the hole's edge, as the planner does, the flat to
      what rises from the face: the ribbon leaving it, the end link's mount block (gen-v2's
      slots leave 3.5 - 1.6 = 1.90 mm, Codex EXO-596);
  rotor pad holes, the pad's ROTOR SIDE: to the pad's edge, the other holes and the link's
      own stop block, which stands proud of that face;
  the tool's flange holes and dowel pin on the end link's mount face (gen-v3): to the
      block's outline and to each other.

The hole positions and sizes are the checker's own module (checker.common.module.DOC_MODULE),
never the dump's module record. Ported from scorer-3 (tools/score_arm.py at df7949b: `rule5`'s
insert rings, `rotor_pad_rings`, the mount face rings) with two changes: the outer face's walls
are measured from the counterbore, and the distance to the own stop block is exact (scorer-3
sampled the sector's edges every degree and 0.3 mm, up to 0.002 mm long).
"""
import math

from ..common.geometry2d import rect_dist, seg_dist
from ..common.module import DOC_BORE_R, DOC_MODULE
from ..common.proxies import face_point
from .footprint import crossings, distance_to
from .outline import Outline

INSERTS = DOC_MODULE['inserts']
ROTOR = DOC_MODULE['rotor_holes']


def ring(screw, face, bounds):
    """One ring: the smallest of the bounds [(what, mm)], named."""
    what, mm = min(bounds, key=lambda b: b[1])
    return {'screw': screw, 'face': face, 'ring_mm': mm, 'bound': what}


def on_circle(radius, deg):
    return (radius * math.cos(math.radians(deg)), radius * math.sin(math.radians(deg)))


def opening_rect():
    """The actuator opening in the landing module's frame: the XL330 box plus the margin."""
    box, m = DOC_MODULE['actuator_box'], DOC_MODULE['opening_margin']
    return box['x'][0] - m, box['x'][1] + m, box['y'][0] - m, box['y'][1] + m


def insert_rings(part, faces):
    """The three insert holes' rings on both plate faces (none for the end link)."""
    if part.plate is None:
        return []
    plate, hr = part.plate, INSERTS['hole_r']
    out = []
    for face in faces:
        holes = [(a, face_point(plate.module_frame, plate.R, plate.origin,
                                on_circle(INSERTS['radius'], a), face.z),
                  on_circle(INSERTS['radius'], a)) for a in INSERTS['angles_deg']]
        for a, c, in_module in holes:
            bounds = [('plate outline', plate.outline.signed_distance(c) - hr),
                      ('actuator opening', rect_dist(in_module, *opening_rect()) - hr)]
            bounds += [('insert at %.0f deg' % a2, math.hypot(c2[0] - c[0], c2[1] - c[1]) - 2 * hr)
                       for a2, c2, _m in holes if a2 != a]
            if face.ribbon:
                bounds.append(('ribbon crossing the face', distance_to(c, face.ribbon) - hr))
            out.append(ring('insert %.0f deg' % a, 'plate %s face' % face.name, bounds))
    return out


def sector_distance(p, sb):
    """Distance from p (module frame) to a stop block's annular sector (0 inside it)."""
    r = math.hypot(p[0], p[1])
    off = (math.degrees(math.atan2(p[1], p[0])) - sb['centre_deg'] + 180.0) % 360.0 - 180.0
    if abs(off) <= sb['half_deg']:
        return max(0.0, sb['r_in'] - r, r - sb['r_out'])
    return min(seg_dist(p, on_circle(sb['r_in'], e), on_circle(sb['r_out'], e))
               for e in (sb['centre_deg'] - sb['half_deg'], sb['centre_deg'] + sb['half_deg']))


def ribbon_leaving_pad(part, step_mm, flush_mm):
    """Where the ribbon leaves the pad's outer face (2D, pad module frame), outside the bore."""
    if not part.has_ribbon:
        return []
    R, origin = part.pad_frame
    face = max(part.record['pad']['z'])
    return [s for s in crossings(part.record, R, origin, face, step_mm, flush_mm)
            if max(math.hypot(*s[0]), math.hypot(*s[1])) > DOC_BORE_R]


def rotor_pad_rings(part, step_mm, flush_mm):
    """The four rotor holes' rings on the pad's outer face and its rotor side."""
    hr, cr = ROTOR['hole_r'], ROTOR['cbore_r']
    holes = [(a, on_circle(ROTOR['radius'], a)) for a in ROTOR['angles_deg']]
    rising = ribbon_leaving_pad(part, step_mm, flush_mm)
    mount = part.mount().get('outline_xy') or []
    block = Outline(None, mount) if len(mount) >= 3 else None
    stop = part.record.get('stop_block')
    out = []
    for a, c in holes:
        others = [(a2, math.hypot(c2[0] - c[0], c2[1] - c[1])) for a2, c2 in holes if a2 != a]
        outer = [('pad rim (counterbore wall)', part.pad_edge_distance(c) - cr)]
        outer += [('counterbore at %.0f deg' % a2, d - 2 * cr) for a2, d in others]
        if rising:
            outer.append(('ribbon leaving the pad face', distance_to(c, rising) - hr))
        if block is not None:
            outer.append(('mount block', -block.signed_distance(c) - hr))
        out.append(ring('rotor M3 %.0f deg' % a, 'pad outer face', outer))
        side = [('pad rim', part.pad_edge_distance(c) - hr)]
        side += [('hole at %.0f deg' % a2, d - 2 * hr) for a2, d in others]
        if stop:
            side.append(('own stop block', sector_distance(c, stop) - hr))
        out.append(ring('rotor M3 %.0f deg' % a, 'pad rotor side', side))
    return out


def mount_face_rings(part):
    """The tool's flange holes and dowel pin on the end link's mount face (gen-v3 on): each
    one's ring to the block's outline and to the others ([] without them)."""
    mount = part.mount()
    feats = [('flange hole', (h['x'], h['y']), h['r']) for h in mount.get('holes') or []]
    if mount.get('pin'):
        p = mount['pin']
        feats.append(('dowel pin', (p['x'], p['y']), p['r']))
    outline = mount.get('outline_xy') or []
    block = Outline(None, outline) if len(outline) >= 3 else None
    out = []
    for name, c, r in feats:
        bounds = [] if block is None else [('mount block outline', block.signed_distance(c) - r)]
        bounds += [(n2, math.hypot(c[0] - c2[0], c[1] - c2[1]) - r - r2)
                   for n2, c2, r2 in feats if c2 != c]
        if bounds:
            out.append(ring('%s %.0f deg' % (name, math.degrees(math.atan2(c[1], c[0]))),
                            'mount face', bounds))
    return out
