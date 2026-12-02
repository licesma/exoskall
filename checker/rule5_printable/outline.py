"""A part's outline as ONE solid: the boundary the proxy model collides with is the boundary
rule 5 measures (checker.common.boundary, EXO-653).

A plate (or a pad's chord) is dumped twice, as exact segments and as a polygon; the model
builds from `boundary.outline_polygon` and so does every measurement here. How far the two
descriptions stray from each other is `deviation_mm` (`boundary.outline_deviation_mm`, every
edge and arc walked); over the rule's tolerance the intended solid is unknown and the part is
NOT CHECKED, never measured on one of them (Codex EXO-651: deleting `outline_xy` moved two head
hits; an 8 mm shortcut through an arc read as 0.0005 mm). An end link's mount block is its
convex pieces (`boundary.mount_pieces`, the model's solid), measured to the boundary of their
union (Shapely); its `outline_xy` is compared with that boundary the same way (Fable EXO-682: a ring
measured on the outline while the solid was the pieces).

Points are 2D in the part's own frame, millimetres.
"""
from shapely.geometry import Point

from ..common.boundary import (mount_outline_deviation_mm, mount_pieces, outline_deviation_mm,
                               outline_polygon)
from ..common.geometry2d import polygon, signed_distance
from ..common.mount import solid


class Outline(object):
    """A plate's (or pad chord's) outline as the model builds it: `polygon` (its points, None
    when the record has neither description), `shape` (the same as a Shapely polygon),
    `source` ('outline_xy' or 'segments') and `deviation_mm` between its two descriptions
    (None when it has only one)."""

    def __init__(self, record):
        self.polygon, self.source = outline_polygon(record)
        self.shape = polygon(self.polygon) if self.polygon else None
        self.deviation_mm = outline_deviation_mm(record)

    def contains(self, p):
        return self.shape.covers(Point(p[0], p[1]))

    def distance(self, p):
        """Distance from p to the outline."""
        return self.shape.boundary.distance(Point(p[0], p[1]))

    def signed_distance(self, p):
        """Distance from p to the outline, negative outside it."""
        return signed_distance(self.shape, p)


class MountBlock(object):
    """An end link's mount block as the model builds it: its convex `pieces` and their union
    `solid` (Shapely, checker.common.mount.solid: a point on the seam of two pieces is in it),
    and `deviation_mm` of the dumped `outline_xy` (and of a declared inner loop, EXO-965) from
    the solid's boundary."""

    def __init__(self, mount):
        self.pieces = mount_pieces(mount)
        self.solid = solid(mount)
        self.deviation_mm = mount_outline_deviation_mm(mount)

    def contains(self, p):
        return self.solid.covers(Point(p[0], p[1]))

    def signed_distance(self, p):
        """Distance from p to the block's boundary, negative outside the block; minus
        infinity for a block with no pieces (nothing holds a feature)."""
        if self.solid.is_empty:
            return float('-inf')
        return signed_distance(self.solid, p)
