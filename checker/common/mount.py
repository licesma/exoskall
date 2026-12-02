"""The end link's mount, read once for every rule: its kind, its solid and the register boss
its record draws (EXO-965; generator v5's mounts, EXO-916 4). Plane geometry on Shapely, in the
frame the end link is drawn in (its module frame turned to its rotor position,
checker.common.model.Model.record_frame), millimetres.

  * `kind(mo)`: 'bore', 'channels' or 'cup' (generator v5), KIND_BLOCK for a dump that states
    none (gen-v2 to gen-v4);
  * `solid(mo)`: the union of the convex pieces, the solid the model collides with;
  * `reach_mm`, `hole_at`: how far the block reaches round a point, the hole it leaves there;
  * `register_boss(mo)`: a register boss the plan says stands proud of the face (the record's
    shape, x, y, d, depth), its footprint `boss_polygon`; `hex_deviation_mm` how far an outline
    is from a hexagon of a size.
"""
import collections
import math

import shapely
from shapely.geometry import Point, Polygon

from .boundary import mount_pieces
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

Boss = collections.namedtuple('Boss', 'shape x y d r_out z0 z1')


def kind(mo):
    """The mount's kind (KINDS), KIND_BLOCK for a dump that states none, else the text given."""
    k = (mo or {}).get('kind') if isinstance(mo, dict) else None
    return KIND_BLOCK if k is None else k


def solid(mo):
    """The union of the mount's convex pieces (a Shapely Polygon or MultiPolygon; empty without
    pieces)."""
    polys = [Polygon(pc) for pc in mount_pieces(mo)]
    polys = [p if p.is_valid else p.buffer(0) for p in polys]
    return shapely.union_all(polys, grid_size=GRID_MM) if polys else Polygon()


def _polygons(geom):
    return list(geom.geoms) if geom.geom_type == 'MultiPolygon' else \
        [geom] if geom.geom_type == 'Polygon' and not geom.is_empty else []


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
    return Boss(shape, x, y, d, r_out, face_z, face_z + depth)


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
    """The boss's footprint as the model draws it: its circle (a hex by its corner circle, the
    flats' turn not being recorded), a polygon of `sides` circumscribing it."""
    R = boss.r_out / math.cos(math.pi / sides)
    return [(boss.x + R * math.cos(2.0 * math.pi * k / sides),
             boss.y + R * math.sin(2.0 * math.pi * k / sides)) for k in range(sides)]
