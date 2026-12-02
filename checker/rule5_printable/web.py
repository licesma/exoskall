"""The web: plate material between the actuator opening and what ends the plate's flat face,
on each face of the plate.

The opening's edges are walked every `sample_mm` (corners included) and each point's distance
taken to the plate's outline (the model's boundary, checker/rule5_printable/outline.py); an
opening not wholly inside the outline (a corner outside, or an outline edge crossing it)
makes that face's web negative. Where the ribbon's swept volume
crosses the face inside the plate (footprint.py), the opening keeps its web to those slices as
well (the solids measure one on YAM's link_Y45: 9.300, Fable EXO-588); a slice reaching into
the opening makes it negative. Ported from scorer-3 (tools/score_arm.py at df7949b, `rule5`,
the web), measured on one boundary and on the swept volume.
"""
import math

from ..common.geometry2d import point_in_poly, seg_dist
from .footprint import crosses, distance_to


def opening_samples(quad, sample_mm):
    """Points along the opening's four edges, every `sample_mm` at most, corners included."""
    out = []
    for k in range(4):
        a, b = quad[k], quad[(k + 1) % 4]
        steps = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / sample_mm) + 1)
        for s in range(steps):
            f = s / (steps - 1.0)
            out.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
    return out


def _box(points):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return min(xs), max(xs), min(ys), max(ys)


def _box_gap(a, b):
    """The gap between two bounding boxes (0 when they overlap)."""
    return math.hypot(max(a[0] - b[1], 0.0, b[0] - a[1]), max(a[2] - b[3], 0.0, b[2] - a[3]))


def web_to_outline(face, outline, sample_mm):
    """The web from the opening to the plate's outline on one face (negative when the opening
    reaches past the outline): the least distance from the opening's samples to the outline's
    edges (an edge farther from the opening's box than its nearest corner is from the outline
    cannot hold it, so it is not walked), negative unless the opening's corners are inside
    the outline and no outline edge crosses the opening's."""
    poly, quad = outline.polygon, face.opening
    bound = min(outline.distance(c) for c in quad)
    qbox = _box(quad)
    edges = [(poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly))]
    near = [e for e in edges if _box_gap(_box(e), qbox) <= bound + 1e-9]
    least = min(seg_dist(p, a, b) for p in opening_samples(quad, sample_mm) for a, b in near)
    sides = list(zip(quad, quad[1:] + quad[:1]))
    inside = all(outline.contains(c) for c in quad) and not any(
        crosses(a, b, c, d) for c, d in near for a, b in sides)
    return least if inside else -least


def web_to_ribbon(face, sample_mm):
    """The web from the opening to where the ribbon crosses this face (negative when a slice
    reaches into the opening), None when the ribbon does not cross it."""
    if not face.ribbon:
        return None
    pts = opening_samples(face.opening, sample_mm)
    least = min(distance_to(p, face.ribbon) for p in pts)
    inside = any(point_in_poly(v, face.opening) for s in face.ribbon for v in s)
    return -least if inside else least


def plate_webs(plate, faces, sample_mm):
    """Per face name: {'to_outline': mm, 'to_ribbon': mm or None}."""
    return dict((f.name, {'to_outline': web_to_outline(f, plate.outline, sample_mm),
                          'to_ribbon': web_to_ribbon(f, sample_mm)}) for f in faces)
