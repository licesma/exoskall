"""The end link's mount, read once for every rule: its kind, its solid, its declared outline with
its inner loop, the register boss it draws and its second body (EXO-965; generator v5's mounts,
EXO-916 4). Plane geometry on Shapely, in the frame the end link is drawn in (its module frame
turned to its rotor position, checker.common.model.Model.record_frame), millimetres.

Generator v5 builds the robot's tool interface in one of three kinds (`mount.kind`):
  * 'bore': one printed body, a tube on the pad whose bore is the register recess carried down
    to the pad (the rotor screws are driven down it): `pieces_xy` are convex ring sectors, the
    declared `outline_xy` is the outer loop only and `bore` {x, y, r, inner_xy} the inner one;
  * 'channels': one printed body with channels over the rotor screws (gen-v3 and gen-v4's);
  * 'cup': two printed bodies: the end link's pad, then a printed cup (`pieces_xy`, the mount's
    z range) bolted on after the rotor screws by `second_body` {R, z, screws [{x, y, thread,
    through_r, cbore_r, seat_z, length_mm}], pad_inserts [{x, y, thread, bore_r, depth}],
    head_pockets [{x, y, r, z}], dowel {x, y, d, depth_each}, assembly [stages, in order]}.
A dump without `kind` (gen-v2 to gen-v4) is one printed block: KIND_BLOCK.

What is read, and checked against what is drawn (a plan never passes by declaring what it does
not draw):
  * `solid(mo)`: the union of the convex pieces, the solid the model collides with;
  * `inner_loops(mo)`: the declared inner loops, the bore's circle (its x, y, r; its inner_xy
    must lie on that circle); `outline_deviation_mm(mo)` measures both descriptions of the
    block (`outline_xy` with the inner loops against the solid's boundary): the outer loops by
    their Hausdorff distance, every hole of the solid against a declared circle as a polygon
    circumscribing it (each hole edge tangent to the circle within its distance, no hole vertex
    inside it), a hole or a circle without the other as infinite;
  * `register_boss(mo)`: a register boss the plan says stands proud of the face (the record's
    shape, x, y, d, depth), drawn by the model as printed material over the face, less its
    cut-outs (`scallops` [{x, y, r}], generator v5 at c179ffa: the boss cut back round every
    hole it would cover, as the robot's own boss is): `boss_shape` is the boss as drawn
    (Shapely), `cut_problems` what a cut-out does that is no cut round a hole the boss would
    cover, `rim_left` how much of the register's rim the cut-outs leave (EXO-983);
  * `cup(E)`: the second body, its record checked against the drawn cup and the end link's pad
    (`cup_problems`): its radius and z range the pieces', every screw over a pad insert of its
    thread with its seat in the cup, its clearance hole and counterbore sized for its screw
    (common.fasteners, EXO-1001), every insert and the dowel in the pad's material (a pocket
    over every rotor screw head, `pocket_clears`, is rule 5's: the cup on a screw head).
"""
import collections
import math

import shapely
from shapely.geometry import LineString, Point, Polygon

from .boundary import _points, mount_pieces
from .fasteners import CLEARANCE_D_MM, HEAD_D_MM, insert_of
from .material import stacked_contact
from .module import DOC_BORE_R, DOC_MODULE, M3_HEAD_H, M3_HEAD_R
from .validate import finite

KIND_BORE, KIND_CHANNELS, KIND_CUP = 'bore', 'channels', 'cup'
KIND_BLOCK = 'block'          # a dump that states no kind (gen-v2 to gen-v4): one printed block
KINDS = (KIND_BORE, KIND_CHANNELS, KIND_CUP)
RECORD_AGREE_MM = 0.05        # a declared number of the mount agrees with what is drawn this
                              # closely (the proxies' OUTLINE_TOL_MM, rule 5's outline tolerance)
DENSIFY = 0.02                # Hausdorff distances between outlines walk each edge in fiftieths
GRID_MM = 1e-9                # the pieces are united on this grid: two pieces drawn from one
                              # number meet in the last bits only (a bore's 24 ring sectors
                              # closed round their seam only once snapped)
PROUD = 'proud of the face'   # a register boss's `stands`: printed over the face
CUT_SIDES = 24                # a cut-out is cut as the polygon of this many sides inscribed in its
                              # circle (the boss left is never understated)
RIM_STEP_DEG = 0.05           # the register's rim is walked this finely to measure what is left
SHAPE_SIDES = 720             # the boss as measured: the polygon of this many sides round its
                              # circle (over it by 0.0003 mm at r 28)

Boss = collections.namedtuple('Boss', 'shape x y d r_out z0 z1 cuts cut_problems')
CupScrew = collections.namedtuple('CupScrew', 'x y thread through_r cbore_r seat_z length_mm')
PadInsert = collections.namedtuple('PadInsert', 'x y thread bore_r depth')
Pocket = collections.namedtuple('Pocket', 'x y r z0 z1')
Cup = collections.namedtuple('Cup', 'R z screws inserts pockets dowel assembly')


def kind(mo):
    """The mount's kind (KINDS), KIND_BLOCK for a dump that states none, else the text given."""
    k = (mo or {}).get('kind') if isinstance(mo, dict) else None
    return KIND_BLOCK if k is None else k


def is_cup(E):
    """Is the end link's mount a second printed body (kind 'cup')?"""
    return isinstance(E, dict) and kind(E.get('mount')) == KIND_CUP


def solid(mo):
    """The union of the mount's convex pieces (a Shapely Polygon or MultiPolygon; empty without
    pieces)."""
    polys = [Polygon(pc) for pc in mount_pieces(mo)]
    polys = [p if p.is_valid else p.buffer(0) for p in polys]
    return shapely.union_all(polys, grid_size=GRID_MM) if polys else Polygon()


def bore_circle(mo):
    """(x, y, r) of the mount's declared bore (finite numbers, r > 0), else None."""
    b = (mo or {}).get('bore') if isinstance(mo, dict) else None
    if not isinstance(b, dict):
        return None
    v = [finite(b.get(k)) for k in ('x', 'y', 'r')]
    return None if None in v or v[2] <= 0.0 else tuple(v)


def inner_loops(mo):
    """The declared inner loops of the block: the bore's circle [(x, y, r)] ([] without one)."""
    c = bore_circle(mo)
    return [c] if c else []


def _polygons(geom):
    return list(geom.geoms) if geom.geom_type == 'MultiPolygon' else \
        [geom] if geom.geom_type == 'Polygon' and not geom.is_empty else []


def _hole_off_circle(ring, c):
    """How far a hole of the solid is from being a polygon circumscribing the circle c = (x, y,
    r): the largest distance of an edge's nearest point from the circle, and of a vertex inside
    it."""
    x, y, r = c
    centre = Point(x, y)
    pts = list(ring.coords)
    worst = 0.0
    for a, b in zip(pts, pts[1:]):
        worst = max(worst, abs(LineString([a, b]).distance(centre) - r))
    for p in pts:
        worst = max(worst, r - math.hypot(p[0] - x, p[1] - y))
    return worst


def outline_deviation_mm(mo):
    """The largest disagreement between the block's two descriptions when it declares an inner
    loop: `outline_xy` (outer) and the bore against the solid's boundary (module docstring);
    None without `outline_xy` or pieces."""
    outer = _points((mo or {}).get('outline_xy') or [])
    body = solid(mo)
    polys = _polygons(body)
    if not outer or len(outer) < 3 or not polys:
        return None
    declared = Polygon(outer)
    worst = 0.0 if len(polys) == 1 else float('inf')
    worst = max(worst, shapely.hausdorff_distance(polys[0].exterior, declared.exterior,
                                                  densify=DENSIFY))
    loops = inner_loops(mo)
    holes = [h for p in polys for h in p.interiors]
    for c in loops:
        inside = [h for h in holes if Polygon(h).contains(Point(c[0], c[1]))]
        worst = max(worst, _hole_off_circle(inside[0], c) if inside else float('inf'))
    if len(holes) != len(loops):
        worst = float('inf')
    b = (mo or {}).get('bore') or {}
    ring = _points(b.get('inner_xy') or []) if loops else None
    if loops and ring:
        x, y, r = loops[0]
        worst = max([worst] + [abs(math.hypot(p[0] - x, p[1] - y) - r) for p in ring])
    return worst


def reach_mm(geom, x, y):
    """How far the block reaches round (x, y) in every direction: the distance from it to the
    boundary of the block's convex hull (0 when it lies outside the hull)."""
    hull = geom.convex_hull
    p = Point(x, y)
    return hull.exterior.distance(p) if hull.geom_type == 'Polygon' and hull.contains(p) else 0.0


def hole_at(geom, x, y):
    """(inscribed radius about (x, y), the hole's ring) of the hole of the solid holding (x, y),
    or None when (x, y) is in no hole (in material, or outside the block)."""
    for p in _polygons(geom):
        for h in p.interiors:
            if Polygon(h).contains(Point(x, y)):
                return h.distance(Point(x, y)), h
    return None


def register_boss(mo, face_z):
    """The register boss the mount's record draws over its face (`stands` PROUD), as a Boss
    (shape 'round' or 'hex', centre, d: diameter or across flats, r_out: the radius that holds
    it, z0 the face, z1 its top), or None (no such record, or numbers that draw nothing)."""
    reg = (mo or {}).get('register') if isinstance(mo, dict) else None
    if not isinstance(reg, dict) or reg.get('kind') != 'boss' or reg.get('stands') != PROUD:
        return None
    x, y, depth = finite(reg.get('x')), finite(reg.get('y')), finite(reg.get('depth'))
    d = finite(reg.get('d'))
    if d is None and finite(reg.get('r')) is not None:
        d = 2.0 * finite(reg.get('r'))
    if None in (x, y, depth, d) or d <= 0.0 or depth <= 0.0:
        return None
    shape = reg.get('shape') or 'round'
    r_out = d / 2.0 / math.cos(math.radians(30.0)) if shape == 'hex' else d / 2.0
    cuts, problems = _cuts(reg.get('scallops'))
    return Boss(shape, x, y, d, r_out, face_z, face_z + depth, cuts, problems)


def _cuts(raw):
    """([(x, y, r)] of a boss's cut-outs, [problems]): a cut-out that is not finite numbers with
    r > 0 is named and not cut (the boss is drawn whole there)."""
    if raw is None:
        return [], []
    if not isinstance(raw, list):
        return [], ['its scallops are not a list (%r): nothing is cut' % (raw,)]
    cuts, bad = [], []
    for c in raw:
        v = [finite(c.get(k)) for k in ('x', 'y', 'r')] if isinstance(c, dict) else [None]
        if None in v or v[2] <= 0.0:
            bad.append('a cut-out is not finite numbers with r > 0 (%r): not cut' % (c,))
            continue
        cuts.append(tuple(v))
    return cuts, bad


def hex_deviation_mm(ring, cx, cy, d, step_deg=0.25):
    """The Hausdorff distance from an outline (a Shapely ring) to the nearest hexagon of d
    across flats centred on (cx, cy), its turn searched every step_deg (the record gives none)."""
    R = d / 2.0 / math.cos(math.radians(30.0))
    best = float('inf')
    for k in range(int(round(60.0 / step_deg))):
        t = math.radians(k * step_deg + 30.0)
        hexagon = Polygon([(cx + R * math.cos(t + math.pi * j / 3.0),
                            cy + R * math.sin(t + math.pi * j / 3.0)) for j in range(6)])
        best = min(best, shapely.hausdorff_distance(ring, hexagon.exterior, densify=DENSIFY))
    return best


def boss_polygon(boss, sides=72):
    """The boss's footprint before its cut-outs: its circle (a hex by its corner circle, the
    flats' turn not being recorded), a polygon of `sides` circumscribing it."""
    R = boss.r_out / math.cos(math.pi / sides)
    return [(boss.x + R * math.cos(2.0 * math.pi * k / sides),
             boss.y + R * math.sin(2.0 * math.pi * k / sides)) for k in range(sides)]


def _cut_discs(boss):
    return shapely.union_all([Point(x, y).buffer(r, quad_segs=CUT_SIDES // 4)
                              for x, y, r in boss.cuts])


def boss_shape(boss):
    """The boss as drawn and measured (Shapely): its circle (`boss_polygon` of SHAPE_SIDES)
    less its cut-outs."""
    disc = Polygon(boss_polygon(boss, SHAPE_SIDES))
    return disc.difference(_cut_discs(boss)) if boss.cuts else disc


def face_holes(mo):
    """[(x, y, r)] of the holes the tool needs in the mount's face: the flange holes along its
    normal, the plain locating holes and the dowel pin's hole (rule 5's mount face features)."""
    out = []
    for rec in [h for h in mo.get('holes') or [] if isinstance(h, dict) and
                h.get('axis', 'normal') == 'normal'] + list(mo.get('pin_holes') or []) + \
            ([mo['pin']] if isinstance(mo.get('pin'), dict) else []):
        v = [finite(rec.get(k)) for k in ('x', 'y', 'r')] if isinstance(rec, dict) else [None]
        if None not in v:
            out.append(tuple(v))
    return out


def cut_problems(boss, holes):
    """What the boss's cut-outs do that is no cut round a hole it would cover, [text] ([] when
    every cut-out is one): unreadable cut-outs (`register_boss`), a cut-out that cuts nothing off
    the boss, a cut-out round no hole the whole boss reaches into (`holes`: face_holes)."""
    disc = Polygon(boss_polygon(boss))
    out = list(boss.cut_problems)
    for x, y, r in boss.cuts:
        if Point(x, y).buffer(r, quad_segs=CUT_SIDES // 4).intersection(disc).area <= 1e-9:
            out.append('its cut-out at (%.2f, %.2f) r %.2f cuts nothing off the boss' % (x, y, r))
        elif not any(math.hypot(hx - x, hy - y) < r and disc.distance(Point(hx, hy)) < hr
                     for hx, hy, hr in holes):
            out.append('its cut-out at (%.2f, %.2f) r %.2f is round no hole the boss would '
                       'cover' % (x, y, r))
    return out


def rim_left(boss):
    """(share of the register's rim its cut-outs leave, the widest arc they cut from it, deg) on
    the rim's circle of d / 2 (a round boss's edge, a hex's flats), walked every RIM_STEP_DEG
    (Shapely): (1.0, 0.0) for a boss that is not cut."""
    if not boss.cuts:
        return 1.0, 0.0
    R = boss.d / 2.0
    n = int(round(360.0 / RIM_STEP_DEG))
    walk = [(boss.x + R * math.cos(2.0 * math.pi * k / n),
             boss.y + R * math.sin(2.0 * math.pi * k / n)) for k in range(n)]
    rim = LineString(walk + walk[:1])
    cut = shapely.line_merge(rim.intersection(_cut_discs(boss)))
    pieces = [g for g in getattr(cut, 'geoms', [cut]) if not g.is_empty and g.length > 0.0]
    lengths = [g.length for g in pieces]
    start = rim.coords[0]
    seam = [k for k, g in enumerate(pieces) if start in (g.coords[0], g.coords[-1])]
    if len(seam) == 2:                              # one arc across the walk's start
        lengths = [l for k, l in enumerate(lengths) if k not in seam] + \
            [lengths[seam[0]] + lengths[seam[1]]]
    return 1.0 - sum(lengths) / rim.length, math.degrees(max(lengths + [0.0]) / R)


# ------------------------------------------------------------------------------ the cup

def _num(rec, k):
    return finite(rec.get(k)) if isinstance(rec, dict) else None


def cup(E):
    """(Cup, [problems]) of the end link's second body (kind 'cup'), or (None, [problems])
    when its record cannot be read; (None, []) for any other kind."""
    if not is_cup(E):
        return None, []
    mo = E.get('mount') or {}
    sb = mo.get('second_body')
    if not isinstance(sb, dict):
        return None, ['the mount is a cup and the dump gives no second_body record']
    R = finite(sb.get('R'))
    z = sb.get('z')
    z = [finite(v) for v in z] if isinstance(z, (list, tuple)) and len(z) == 2 else None
    out = []
    screws, inserts, pockets = [], [], []
    for s in sb.get('screws') or []:
        v = [_num(s, k) for k in ('x', 'y', 'through_r', 'cbore_r', 'seat_z')]
        if None in v:
            out.append('a cup screw is not finite numbers (%r)' % (s,))
            continue
        screws.append(CupScrew(v[0], v[1], s.get('thread'), v[2], v[3], v[4],
                               _num(s, 'length_mm')))
    for s in sb.get('pad_inserts') or []:
        v = [_num(s, k) for k in ('x', 'y', 'bore_r', 'depth')]
        if None in v:
            out.append('a pad insert is not finite numbers (%r)' % (s,))
            continue
        inserts.append(PadInsert(v[0], v[1], s.get('thread'), v[2], v[3]))
    for s in sb.get('head_pockets') or []:
        v = [_num(s, k) for k in ('x', 'y', 'r')]
        pz = s.get('z') if isinstance(s, dict) else None
        pz = [finite(w) for w in pz] if isinstance(pz, (list, tuple)) and len(pz) == 2 else None
        if None in v or not pz or None in pz:
            out.append('a head pocket is not finite numbers (%r)' % (s,))
            continue
        pockets.append(Pocket(v[0], v[1], v[2], min(pz), max(pz)))
    dw = sb.get('dowel')
    dowel = None
    if isinstance(dw, dict):
        v = [_num(dw, k) for k in ('x', 'y', 'd', 'depth_each')]
        dowel = None if None in v else tuple(v)
        if dowel is None:
            out.append('its dowel is not finite numbers (%r)' % (dw,))
    stages = sb.get('assembly')
    stages = [s for s in stages if isinstance(s, str) and s.strip()] \
        if isinstance(stages, list) else []
    if R is None or not z or None in z:
        out.append('its R or z is not finite numbers')
        return None, out
    return Cup(R, sorted(z), screws, inserts, pockets, dowel, stages), out


def rotor_heads():
    """[(x, y)] of the four rotor M3 heads under an end link's pad face (its own frame)."""
    rh = DOC_MODULE['rotor_holes']
    return [(rh['radius'] * math.cos(math.radians(a)), rh['radius'] * math.sin(math.radians(a)))
            for a in rh['angles_deg']]


def pocket_clears(cp, hx, hy):
    """Does a head pocket of the cup clear the rotor screw head at (hx, hy): the head's circle
    inside the pocket's, the pocket open from the cup's floor to over the head's top?"""
    head_top = DOC_MODULE['rotor_holes']['seat_z'] + M3_HEAD_H
    return any(math.hypot(p.x - hx, p.y - hy) + M3_HEAD_R <= p.r and p.z1 >= head_top and
               p.z0 <= cp.z[0] + RECORD_AGREE_MM for p in cp.pockets)


def cup_problems(E, cp):
    """Where the cup's record disagrees with what is drawn: the cup's pieces and z, the end
    link's pad (its radius and z), the rotor screws under it (module docstring). [] when it
    agrees."""
    mo = E.get('mount') or {}
    out = []
    body = solid(mo)
    polys = _polygons(body)
    if not polys:
        return ['the cup has no pieces']
    radii = [math.hypot(px, py) for px, py in polys[0].exterior.coords]
    if len(polys) != 1 or max(abs(r - cp.R) for r in radii) > RECORD_AGREE_MM:
        out.append('its R %.6g mm is not the drawn cup (%d piece groups, r %.4g to %.4g)'
                   % (cp.R, len(polys), min(radii), max(radii)))
    mz = sorted(float(v) for v in mo.get('z') or [])
    if not mz or max(abs(a - b) for a, b in zip(mz, cp.z)) > RECORD_AGREE_MM:
        out.append('its z %r is not the mount\'s z %r' % (cp.z, mz))
    pad = E.get('pad') or {}
    pr = finite(pad.get('r'))
    pz = sorted(finite(v) or 0.0 for v in pad.get('z') or [0.0, 0.0])
    if not cp.assembly:
        out.append('it gives no assembly stages')
    if not cp.screws:
        out.append('it gives no screws: nothing holds the cup on its pad')
    by_place = dict(((round(i.x, 6), round(i.y, 6)), i) for i in cp.inserts)
    for s in cp.screws:
        ins = by_place.get((round(s.x, 6), round(s.y, 6)))
        if ins is None:
            out.append('the screw at (%.2f, %.2f) has no pad insert under it' % (s.x, s.y))
        elif ins.thread != s.thread:
            out.append('the screw at (%.2f, %.2f) is %s, its insert %s'
                       % (s.x, s.y, s.thread, ins.thread))
        if s.thread not in CLEARANCE_D_MM:
            out.append('the screw at (%.2f, %.2f) is %r, a thread the checker does not size'
                       % (s.x, s.y, s.thread))
        else:
            if 2.0 * s.through_r < CLEARANCE_D_MM[s.thread] - 1e-6:
                out.append('the screw at (%.2f, %.2f) passes a hole %.3f mm across: an %s needs '
                           '%.1f (ISO 273 fine clearance)' % (s.x, s.y, 2.0 * s.through_r,
                                                              s.thread,
                                                              CLEARANCE_D_MM[s.thread]))
            if 2.0 * s.cbore_r < HEAD_D_MM[s.thread] - 1e-6:
                out.append('the screw at (%.2f, %.2f) seats in a counterbore %.3f mm across: an '
                           '%s head is %.1f (ISO 4762)' % (s.x, s.y, 2.0 * s.cbore_r, s.thread,
                                                          HEAD_D_MM[s.thread]))
        if not body.buffer(-s.through_r).contains(Point(s.x, s.y)):
            out.append('the screw at (%.2f, %.2f) is not through the cup\'s material'
                       % (s.x, s.y))
        if not cp.z[0] < s.seat_z <= cp.z[1]:
            out.append('the screw at (%.2f, %.2f) seats at z %.2f, outside the cup'
                       % (s.x, s.y, s.seat_z))
    for i in cp.inserts:
        r = math.hypot(i.x, i.y)
        if pr is None or r + i.bore_r > pr or r - i.bore_r < DOC_BORE_R or \
                i.depth > pz[1] - pz[0]:
            out.append('the pad insert at (%.2f, %.2f) is not in the pad\'s material'
                       % (i.x, i.y))
    if cp.dowel:
        x, y, d, _dep = cp.dowel
        r = math.hypot(x, y)
        if pr is None or r + d / 2.0 > pr or not body.buffer(-d / 2.0).contains(Point(x, y)):
            out.append('the dowel at (%.2f, %.2f) is not in both parts\' material' % (x, y))
    return out


def cup_seat_mm2(model, E):
    """The face the cup shares with its end link's pad (mm2), both as the model builds them
    (checker.common.material.stacked_contact on the 'cup' and 'pad' parts)."""
    parts = model.link_parts.get(id(E), [])
    cup_prims = [p for part in parts if part.role == 'cup' for p in part.prims]
    pad_prims = [p for part in parts if part.role == 'pad' for p in part.prims]
    if not cup_prims or not pad_prims:
        return 0.0
    return stacked_contact(cup_prims, pad_prims)[1]


def screw_reach(E, cp):
    """How each cup screw meets its pad insert: [{'x', 'y', 'thread', 'tip_z' (the screw's end,
    its head on its seat), 'engage_mm' (how far it runs into the insert, pressed flush with the
    pad's top over its length, common.fasteners; negative: it ends that far above the pad;
    None: no length or no insert of its thread), 'bottoms' (it would end below its bore)}]."""
    pad_top = max(finite(v) or 0.0 for v in (E.get('pad') or {}).get('z') or [0.0])
    by_place = dict(((round(i.x, 6), round(i.y, 6)), i) for i in cp.inserts)
    out = []
    for s in cp.screws:
        ins = by_place.get((round(s.x, 6), round(s.y, 6)))
        spec = insert_of(s.thread)
        row = {'x': s.x, 'y': s.y, 'thread': s.thread, 'length_mm': s.length_mm,
               'tip_z': None, 'engage_mm': None, 'bottoms': False}
        if s.length_mm is not None and ins is not None and spec is not None:
            tip = s.seat_z - s.length_mm
            row['tip_z'] = tip
            row['engage_mm'] = pad_top - max(tip, pad_top - spec.length_mm) \
                if tip < pad_top else pad_top - tip
            row['bottoms'] = tip < pad_top - ins.depth
        out.append(row)
    return out
