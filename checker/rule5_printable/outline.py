"""A part's outline as ONE solid: the boundary the proxy model collides with is the boundary
rule 5 measures (checker.common.boundary, EXO-653).

A plate (or a pad's chord) is dumped twice, as exact segments and as a polygon; the model
builds from `boundary.outline_polygon` and so does every measurement here. How far the two
descriptions stray from each other is `deviation_mm` (`boundary.outline_deviation_mm`, every
edge and arc walked); over the rule's tolerance the intended solid is unknown and the part is
NOT CHECKED, never measured on one of them (Codex EXO-651: deleting `outline_xy` moved two head
hits; an 8 mm shortcut through an arc read as 0.0005 mm). An end link's mount block is its
convex pieces (`boundary.mount_pieces`, the model's solid), measured to the boundary of their
union; its `outline_xy` is compared with that boundary the same way (Fable EXO-682: a ring
measured on the outline while the solid was the pieces).

Points are 2D in the part's own frame, millimetres.
"""
import json

from ..common.boundary import (boundary_dist, mount_outline_deviation_mm, mount_pieces,
                               outline_deviation_mm, outline_polygon, union_boundary)
from ..common.geometry2d import point_in_poly, poly_boundary_dist

_DEVIATIONS = {}     # outline_deviation_mm is a pure function of the record's two descriptions
                     # and costs seconds on a large plate: computed once per distinct record


def _deviation(record, measure, fields):
    """measure(record), kept by the record's `fields` (the descriptions it compares)."""
    key = json.dumps([measure.__name__] + [record.get(f) for f in fields], sort_keys=True,
                     default=str)
    if key not in _DEVIATIONS:
        _DEVIATIONS[key] = measure(record)
    return _DEVIATIONS[key]


class Outline(object):
    """A plate's (or pad chord's) outline as the model builds it: `polygon` (None when the
    record has neither description), `source` ('outline_xy' or 'segments') and
    `deviation_mm` between its two descriptions (None when it has only one)."""

    def __init__(self, record):
        self.polygon, self.source = outline_polygon(record)
        self.deviation_mm = _deviation(record, outline_deviation_mm,
                                       ('outline', 'outline_xy'))

    def contains(self, p):
        return point_in_poly(p, self.polygon)

    def distance(self, p):
        """Distance from p to the outline."""
        return poly_boundary_dist(p, self.polygon)

    def signed_distance(self, p):
        """Distance from p to the outline, negative outside it."""
        d = self.distance(p)
        return d if self.contains(p) else -d


class MountBlock(object):
    """An end link's mount block as the model builds it: its convex `pieces`, the `boundary`
    of their union, and `deviation_mm` of the dumped `outline_xy` from that boundary."""

    def __init__(self, mount):
        self.pieces = mount_pieces(mount)
        self.boundary = union_boundary(self.pieces)
        self.deviation_mm = _deviation(mount, mount_outline_deviation_mm,
                                       ('outline_xy', 'pieces_xy'))

    def contains(self, p):
        return any(point_in_poly(p, pc) for pc in self.pieces)

    def signed_distance(self, p):
        """Distance from p to the block's boundary, negative outside the block; minus
        infinity for a block with no pieces (nothing holds a feature)."""
        if not self.boundary:
            return float('-inf')
        d = boundary_dist(p, self.boundary)
        return d if self.contains(p) else -d
