"""Screw rings and counterbore walls: the material round every screw hole of a printed part.

A RING is the flat material from a hole's EDGE to the nearest thing that ends or interrupts
it, as the planner's own `armgen.hole_flat_rings` measures it (HOLE_FLAT_RING 2.0):
  insert holes (3 per plate, both plate faces): to the plate's outline, the actuator opening,
      the other insert holes, where the ribbon crosses that face;
  rotor pad holes (4 per pad), the pad's outer face: to the pad's edge (rim, or chord), the
      other holes, the ribbon leaving the face, the end link's mount block (gen-v2's slots
      leave 3.5 - 1.6 = 1.90 mm, Codex EXO-596);
  rotor pad holes, the rotor side: to the pad's edge, the other holes, the part's own stop
      block (exactly, to its annular sector);
  the tool's flange holes and dowel pin on the end link's mount face (gen-v3): to the block's
      boundary and to every OTHER feature, by index (Fable EXO-682: a pin on a hole's centre
      passed, compared by position).
A COUNTERBORE WALL is the material round a rotor screw's counterbore (r 3.1, the pad's outer
face down to the seat): to the pad's edge, the centre bore (r 6.9) and the other
counterbores. The joint module draws every one 1.0 mm from the centre bore (exo-link.md
"Walls"), so it has its own minimum (Codex EXO-651: a pad of r 15 leaves 0.9 mm).

The hole positions and sizes are the checker's own module (checker.common.module.DOC_MODULE),
never the dump's module record; the plate, pad chord and mount block are the model's boundary
(outline.py); where the ribbon crosses a face is its swept volume (footprint.py). Ported from
scorer-3 (tools/score_arm.py at df7949b: `rule5`'s insert rings, `rotor_pad_rings`, the mount
face rings); new: the counterbore walls, the exact stop block distance (scorer-3 sampled the
sector's edges and read up to 0.001 mm long), the opening as the face's projected opening.
"""
import math

from ..common.geometry2d import point_in_poly, seg_dist
from ..common.module import DOC_BORE_R, DOC_MODULE
from ..common.proxies import face_point
from .footprint import distance_to, ribbon_slices

INSERTS = DOC_MODULE['inserts']
ROTOR = DOC_MODULE['rotor_holes']


def ring(screw, face, bounds):
    """One ring (or wall): the smallest of the bounds [(what, mm)], named."""
    what, mm = min(bounds, key=lambda b: b[1])
    return {'screw': screw, 'face': face, 'ring_mm': mm, 'bound': what}


def on_circle(radius, deg):
    return (radius * math.cos(math.radians(deg)), radius * math.sin(math.radians(deg)))


def rotor_holes():
    """[(angle, centre in the pad module frame)] of the four rotor M3 holes."""
    return [(a, on_circle(ROTOR['radius'], a)) for a in ROTOR['angles_deg']]


def _signed_to_convex(p, quad):
    """Distance from p to a convex polygon's boundary, negative inside it."""
    d = min(seg_dist(p, quad[i], quad[(i + 1) % len(quad)]) for i in range(len(quad)))
    return -d if point_in_poly(p, quad) else d


def insert_rings(part, faces):
    """The three insert holes' rings on both plate faces (none for the end link)."""
    if part.plate is None:
        return []
    plate, hr = part.plate, INSERTS['hole_r']
    out = []
    for face in faces:
        holes = [(a, face_point(plate.module_frame, plate.R, plate.origin,
                                on_circle(INSERTS['radius'], a), face.z))
                 for a in INSERTS['angles_deg']]
        for k, (a, c) in enumerate(holes):
            bounds = [('plate outline', plate.outline.signed_distance(c) - hr),
                      ('actuator opening', _signed_to_convex(c, face.opening) - hr)]
            bounds += [('insert at %.0f deg' % a2, math.hypot(c2[0] - c[0], c2[1] - c[1]) - 2 * hr)
                       for k2, (a2, c2) in enumerate(holes) if k2 != k]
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
    """The ribbon's slices on the pad's outer face (pad module frame), outside the bore."""
    if not part.record.get('centre_line'):
        return []
    R, origin = part.pad_frame
    face = max(part.record['pad']['z'])
    return [s for s in ribbon_slices(part.record, R, origin, face, step_mm, flush_mm)
            if any(math.hypot(*v) > DOC_BORE_R for v in s)]


def rotor_pad_rings(part, step_mm, flush_mm):
    """The four rotor holes' rings, from the hole's edge, on the pad's outer face and its
    rotor side."""
    hr = ROTOR['hole_r']
    rising = ribbon_leaving_pad(part, step_mm, flush_mm)
    stop = part.record.get('stop_block')
    out = []
    for a, c in rotor_holes():
        others = [('hole at %.0f deg' % a2, math.hypot(c2[0] - c[0], c2[1] - c[1]) - 2 * hr)
                  for a2, c2 in rotor_holes() if a2 != a]
        outer = [('pad edge', part.pad_edge_distance(c) - hr)] + others
        if rising:
            outer.append(('ribbon leaving the pad face', distance_to(c, rising) - hr))
        if part.mount is not None and part.mount.pieces:
            outer.append(('mount block', -part.mount.signed_distance(c) - hr))
        out.append(ring('rotor M3 %.0f deg' % a, 'pad outer face', outer))
        side = [('pad edge', part.pad_edge_distance(c) - hr)] + others
        if stop:
            side.append(('own stop block', sector_distance(c, stop) - hr))
        out.append(ring('rotor M3 %.0f deg' % a, 'pad rotor side', side))
    return out


def counterbore_walls(part):
    """The wall round each rotor screw's counterbore: to the pad's edge, the centre bore and
    the other counterbores."""
    cr = ROTOR['cbore_r']
    out = []
    for a, c in rotor_holes():
        bounds = [('pad edge', part.pad_edge_distance(c) - cr),
                  ('centre bore', math.hypot(c[0], c[1]) - cr - DOC_BORE_R)]
        bounds += [('counterbore at %.0f deg' % a2,
                    math.hypot(c2[0] - c[0], c2[1] - c[1]) - 2 * cr)
                   for a2, c2 in rotor_holes() if a2 != a]
        out.append(ring('rotor M3 %.0f deg' % a, 'counterbore wall', bounds))
    return out


def mount_face_features(part):
    """[(name, centre, radius)] of the tool's flange holes and dowel pin on the end link's
    mount face (gen-v3 `mount.holes`, `mount.pin`); [] without them."""
    mount = (part.record.get('mount') or {}) if part.is_end_link else {}
    feats = [('flange hole', (float(h['x']), float(h['y'])), float(h['r']))
             for h in mount.get('holes') or []]
    if mount.get('pin'):
        p = mount['pin']
        feats.append(('dowel pin', (float(p['x']), float(p['y'])), float(p['r'])))
    return feats


def mount_face_rings(part):
    """Each flange hole's and the pin's ring on the mount face: to the block's boundary (the
    union of its pieces; a feature outside every piece is held by nothing) and to every other
    feature."""
    feats = mount_face_features(part)
    out = []
    for k, (name, c, r) in enumerate(feats):
        held = part.mount is not None and part.mount.pieces
        bounds = [('mount block', part.mount.signed_distance(c) - r) if held else
                  ('no mount block to hold it', -r)]
        bounds += [('%s at %.0f deg' % (n2, math.degrees(math.atan2(c2[1], c2[0]))),
                    math.hypot(c[0] - c2[0], c[1] - c2[1]) - r - r2)
                   for k2, (n2, c2, r2) in enumerate(feats) if k2 != k]
        out.append(ring('%s %.0f deg' % (name, math.degrees(math.atan2(c[1], c[0]))),
                        'mount face', bounds))
    return out
