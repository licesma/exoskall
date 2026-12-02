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

from shapely.geometry import LineString, Point, Polygon

from ..common import mount
from ..common import fasteners
from ..common.geometry2d import signed_distance
from ..common.module import DOC_BORE_R, DOC_MODULE
from ..common.proxies import face_point
from ..common.validate import finite
from .footprint import distance_to, ribbon_slices, vertices
from .parts import CUP, PAD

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
    return -signed_distance(Polygon(quad), p)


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
    return min(LineString([on_circle(sb['r_in'], e), on_circle(sb['r_out'], e)]).distance(
        Point(p[0], p[1])) for e in (sb['centre_deg'] - sb['half_deg'],
                                     sb['centre_deg'] + sb['half_deg']))


def ribbon_leaving_pad(part, step_mm, flush_mm):
    """The ribbon's slices on the pad's outer face (pad module frame), outside the bore."""
    if not part.record.get('centre_line'):
        return []
    R, origin = part.pad_frame
    face = max(part.record['pad']['z'])
    return [s for s in ribbon_slices(part.record, R, origin, face, step_mm, flush_mm)
            if any(math.hypot(*v) > DOC_BORE_R for v in vertices(s))]


def rotor_pad_rings(part, step_mm, flush_mm):
    """The four rotor holes' rings, from the hole's edge, on the pad's outer face and its
    rotor side (none on a cup: it has no pad; on the pad under a cup the cup is not yet there
    when they are driven, its pockets are judged by the cup)."""
    if part.piece == CUP:
        return []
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
    if part.piece == CUP:
        return []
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
    """[(name, centre, radius, record)] of the features on the end link's mount face: the tool's
    flange holes (`mount.holes`), the plain locating holes (`mount.pin_holes`) and the dowel pin
    hole (`mount.pin`); on a cup, its own screws' counterbores where they open in its face
    (EXO-965). [] for a link, and for the pad under a cup (its face is not the tool's)."""
    if not part.is_end_link or part.piece == PAD:
        return []
    mo = part.record.get('mount') or {}
    feats = [('flange hole', (float(h['x']), float(h['y'])), float(h['r']), h)
             for h in mo.get('holes') or [] if h.get('axis', 'normal') == 'normal']
    feats += [('locating hole', (float(h['x']), float(h['y'])), float(h['r']), h)
              for h in mo.get('pin_holes') or []]
    if mo.get('pin'):
        p = mo['pin']
        feats.append(('dowel pin', (float(p['x']), float(p['y'])), float(p['r']), p))
    if part.piece == CUP and part.cup is not None:
        face = max(float(v) for v in mo['z'])
        feats += [('cup screw counterbore', (s.x, s.y), s.cbore_r, None)
                  for s in part.cup.screws if s.seat_z < face]
    return feats


def _cut_bound(c, r, centre, radius, what):
    """A pocket cut round `centre` (a recess the face's record declares): a feature wholly
    inside it opens into its floor (no bound), one outside keeps its distance to it, one across
    its edge has none (negative)."""
    d = math.hypot(c[0] - centre[0], c[1] - centre[1])
    if d + r <= radius:
        return None
    return (what, d - radius - r) if d - r >= radius else (what, -min(d + r - radius,
                                                                      radius - d + r))


def mount_face_rings(part):
    """Each feature's ring on the mount face (`mount_face_features`): to the block's boundary
    (the union of its pieces; a feature outside every piece is held by nothing), to every other
    feature, to a recess pocket the face's record cuts (`_cut_bound`) and, where a register boss
    stands on the face (checker.common.mount.register_boss), into the boss as drawn, its disc
    less its cut-outs (EXO-983; a feature it covers in part has none)."""
    feats = mount_face_features(part)
    mo = part.record.get('mount') or {}
    face = max(float(v) for v in mo['z']) if feats else None
    reg = mo.get('register') if isinstance(mo.get('register'), dict) else {}
    pocket = None
    if reg.get('kind') == 'recess' and part.mount is not None and part.mount.pieces:
        v = [finite(reg.get(k)) for k in ('x', 'y', 'r')]
        if None not in v and mount.hole_at(mount.solid(mo), v[0], v[1]) is None:
            pocket = v
    boss = mount.register_boss(mo, face) if feats else None
    boss = mount.boss_shape(boss) if boss is not None else None    # less its cut-outs (EXO-983)
    out = []
    for k, (name, c, r, _rec) in enumerate(feats):
        held = part.mount is not None and part.mount.pieces
        bounds = [('mount block', part.mount.signed_distance(c) - r) if held else
                  ('no mount block to hold it', -r)]
        bounds += [('%s at %.0f deg' % (n2, math.degrees(math.atan2(c2[1], c2[0]))),
                    math.hypot(c[0] - c2[0], c[1] - c2[1]) - r - r2)
                   for k2, (n2, c2, r2, _r2) in enumerate(feats) if k2 != k]
        if pocket:
            b = _cut_bound(c, r, pocket[:2], pocket[2], 'register pocket')
            if b:
                bounds.append(b)
        if boss is not None and not boss.is_empty:
            over = r + signed_distance(boss, c)       # how far the boss reaches into it
            if over > 0.0:
                bounds.append(('register boss over it', -over))
        out.append(ring('%s %.0f deg' % (name, math.degrees(math.atan2(c[1], c[0]))),
                        'mount face', bounds))
    return out


def pad_face_features(part):
    """[(name, centre, radius, record)] on the outer face of the pad under a cup (EXO-965): the
    cup's pad inserts and its dowel hole."""
    if part.piece != PAD or part.cup is None:
        return []
    feats = [('pad insert', (i.x, i.y), i.bore_r, i) for i in part.cup.inserts]
    if part.cup.dowel:
        x, y, d, _depth = part.cup.dowel
        feats.append(('cup dowel', (x, y), d / 2.0, None))
    return feats


def pad_face_rings(part):
    """Each pad insert's and the dowel's ring on the pad's outer face under a cup: to the pad's
    edge, the centre bore, every rotor counterbore and every other such feature."""
    feats = pad_face_features(part)
    out = []
    for k, (name, c, r, _rec) in enumerate(feats):
        bounds = [('pad edge', part.pad_edge_distance(c) - r),
                  ('centre bore', math.hypot(c[0], c[1]) - DOC_BORE_R - r)]
        bounds += [('rotor counterbore at %.0f deg' % a,
                    math.hypot(c[0] - h[0], c[1] - h[1]) - ROTOR['cbore_r'] - r)
                   for a, h in rotor_holes()]
        bounds += [('%s at (%.1f, %.1f)' % (n2, c2[0], c2[1]),
                    math.hypot(c[0] - c2[0], c[1] - c2[1]) - r - r2)
                   for k2, (n2, c2, r2, _r2) in enumerate(feats) if k2 != k]
        out.append(ring('%s at (%.1f, %.1f)' % (name, c[0], c[1]), 'pad outer face', bounds))
    return out


def insert_bore_rows(part, ring_min):
    """One row per heat-set insert bore of the part: a mount face hole whose drilled diameter
    is an insert's bore (common.fasteners.thread_of_bore: read by its size, never its label),
    a pad insert under a cup; each {'bore', 'thread', 'depth_mm' (as the record declares it,
    None when it gives none), 'length_mm' (the insert's), 'material_mm' (the part's material
    under the face there: the mount block and, for a one-piece mount over the pad's ring, the
    pad), 'wall_mm' (its ring), 'wall_need_mm' (the most of ring_min, the insert maker's least
    wall and the record's declared wall)}."""
    rows = []
    mo = (part.record.get('mount') or {}) if part.is_end_link else {}
    feats = [(f, g) for f, g in zip(mount_face_features(part), mount_face_rings(part))
             if f[0] == 'flange hole']
    feats += [(f, g) for f, g in zip(pad_face_features(part), pad_face_rings(part))
              if f[0] == 'pad insert']
    pad = part.record.get('pad') or {}
    pz = sorted(float(v) for v in pad.get('z') or [0.0, 0.0])
    pr = float(pad.get('r') or 0.0)
    for (name, c, r, rec), g in feats:
        if name == 'pad insert':
            thread, depth, top, bottom = rec.thread, rec.depth, pz[1], pz[0]
            declared = None
        else:
            thread = fasteners.thread_of_bore(2.0 * r)
            if thread is None:
                continue
            depth, declared = finite(rec.get('depth')), finite(rec.get('wall'))
            top = max(float(v) for v in mo['z'])
            bottom = min(float(v) for v in mo['z'])
            d = math.hypot(c[0], c[1])
            if part.piece is None and d - r >= DOC_BORE_R and d + r <= pr:
                bottom = pz[0]                  # a one-piece mount: the pad under it too
        ins = fasteners.insert_of(thread)
        if ins is None:
            continue
        rows.append({'bore': '%s at (%.1f, %.1f)' % (name, c[0], c[1]), 'thread': thread,
                     'depth_mm': depth, 'length_mm': ins.length_mm,
                     'material_mm': top - bottom, 'wall_mm': g['ring_mm'],
                     'wall_need_mm': max(ring_min, ins.wall_mm, declared or 0.0),
                     'declared_wall_mm': declared})
    return rows
