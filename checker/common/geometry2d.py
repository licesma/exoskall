"""Plane geometry of the plate, pad and mount outlines (millimetres, in the part's own frame), on
Shapely (GEOS).

Every question a rule asks of a polygon is Shapely's: its area, whether a point is in it, how far
a point or another polygon is, intersections, unions, offsets, Douglas-Peucker simplification
and triangulation (EXO-885 S6; scorer-3's own polygon tools are gone). What stays here is the
little Shapely does not do:

  * `convex_pieces(geom)`: a polygon (holes allowed) as convex pieces, the convex primitives
    coal tests (checker.common.collision): Shapely's constrained Delaunay triangulation, its
    triangles then merged across their shared edges while the merged piece stays convex
    (Hertel and Mehlhorn's merge). No pinned library cuts a polygon into convex pieces: GEOS
    only triangulates, and coal takes convex shapes only;
  * adapters between Shapely and the points a primitive holds: `polygon(points)` (mended when
    it crosses itself), `ccw(geom)` (the exterior as a counter-clockwise list of points),
    `ccw_points(points)`, `signed_distance(geom, p)`, `simplified(points, tol)`.

A polygon held by a primitive is a list of (x, y), counter-clockwise ("CCW").
"""
import shapely
from shapely.geometry import LinearRing, Point, Polygon
from shapely.geometry.polygon import orient

AREA_MIN_MM2 = 1e-9           # a piece of less area is no piece (scorer-3's clip_halfplane)
CONVEX_TOL = 1e-9             # a merged piece may turn right by this much (collinear corners)


def polygon(points):
    """A Shapely polygon of (x, y) points (a polygon or multipolygon, mended by Shapely's
    make_valid when the points cross themselves; empty for fewer than three points)."""
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) < 3:
        return Polygon()
    g = Polygon(pts)
    if not g.is_valid:
        g = shapely.make_valid(g)
        polys = [p for p in _polygons(g)]
        g = shapely.union_all(polys) if polys else Polygon()
    return g


def _polygons(geom):
    """The polygons of a geometry (a Polygon, a MultiPolygon or a collection), non-empty."""
    if geom.is_empty:
        return []
    if geom.geom_type == 'Polygon':
        return [geom]
    return [p for g in getattr(geom, 'geoms', []) for p in _polygons(g)]


def ccw(geom):
    """The exterior of a polygon as a CCW list of (x, y), its closing point left out."""
    return [tuple(c) for c in orient(geom, 1.0).exterior.coords[:-1]]


def ccw_points(points):
    """A list of (x, y) in counter-clockwise order (reversed when Shapely finds it is not)."""
    pts = [tuple(p) for p in points]
    return pts if len(pts) >= 3 and shapely.is_ccw(LinearRing(pts)) else pts[::-1]


def simplified(points, tol):
    """The polygon of these points simplified by Douglas-Peucker to `tol` (Shapely, topology
    kept), as a CCW list of (x, y)."""
    g = polygon(points).simplify(tol, preserve_topology=True)
    polys = _polygons(g)
    return ccw(max(polys, key=lambda p: p.area)) if polys else []


def signed_distance(geom, p):
    """Distance from p to the boundary of a polygonal geometry, negative outside it (a point
    on the boundary is at 0)."""
    pt = Point(p[0], p[1])
    d = geom.boundary.distance(pt)
    return d if geom.covers(pt) else -d


def _turns_left(pts):
    """Does a closed CCW ring turn left (or run straight, CONVEX_TOL) at every corner?"""
    n = len(pts)
    for i in range(n):
        a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
        if (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) < -CONVEX_TOL:
            return False
    return True


def _merge(p, q):
    """The index polygon two index polygons make when they share an edge, (u, v) in p and
    (v, u) in q (both CCW); None when they share none."""
    n, m = len(p), len(q)
    for i in range(n):
        u, v = p[i], p[(i + 1) % n]
        for j in range(m):
            if q[j] == v and q[(j + 1) % m] == u:
                return [p[(i + 1 + k) % n] for k in range(n)] + \
                    [q[(j + 2 + k) % m] for k in range(m - 2)]
    return None


def convex_pieces(geom):
    """A polygonal geometry (holes allowed) as convex CCW pieces [[(x, y)]], their union the
    geometry: a convex polygon without holes is its own piece; any other is triangulated by
    Shapely (constrained Delaunay: no corner added) and its triangles merged two at a time across
    a shared edge while the merge stays convex. Pieces of less than AREA_MIN_MM2 are left out."""
    out = []
    for poly in _polygons(geom):
        ring = ccw(poly)
        if not poly.interiors and _turns_left(ring):
            out.append(ring)
            continue
        pts, index, pieces = [], {}, []
        for tri in shapely.constrained_delaunay_triangles(poly).geoms:
            piece = []
            for c in ccw(tri):
                if c not in index:
                    index[c] = len(pts)
                    pts.append(c)
                piece.append(index[c])
            pieces.append(piece)
        merged = True
        while merged:
            merged = False
            for i in range(len(pieces)):
                for j in range(i + 1, len(pieces)):
                    m = _merge(pieces[i], pieces[j])
                    if m is not None and _turns_left([pts[k] for k in m]):
                        pieces[i] = m
                        del pieces[j]
                        merged = True
                        break
                if merged:
                    break
        out += [[pts[k] for k in pc] for pc in pieces]
    return [pc for pc in out if Polygon(pc).area > AREA_MIN_MM2]
