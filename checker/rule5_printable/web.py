"""The web: plate material between the actuator opening and the plate's edge, on each face.

Ported from scorer-3 (tools/score_arm.py at df7949b, `rule5`, the web part): the opening's
edges are walked every `sample_mm` (corners included) and each point's distance taken to the
outline; any point outside the outline makes that face's web negative. Where the ribbon
crosses the face from outside the plate, the opening keeps its web to that footprint as well
(the solids measure this one on YAM's link_Y45: 9.300, Fable EXO-588). Unchanged except that
the inside test is on the same exact outline as the distance (checker/rule5_printable/outline).
"""
import math

from ..common.geometry2d import point_in_poly
from .footprint import distance_to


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


def web_to_outline(face, outline, sample_mm):
    """The web from the opening to the plate's outline on one face (negative when the opening
    reaches past the outline)."""
    pts = opening_samples(face.opening, sample_mm)
    least = min(outline.distance(p) for p in pts)
    return least if all(outline.contains(p) for p in pts) else -least


def web_to_ribbon(face, sample_mm):
    """The web from the opening to where the ribbon crosses this face (negative when the
    footprint enters the opening), None when the ribbon does not cross it."""
    if not face.ribbon:
        return None
    least = min(distance_to(p, face.ribbon) for p in opening_samples(face.opening, sample_mm))
    inside = any(point_in_poly(a, face.opening) or point_in_poly(b, face.opening)
                 for a, b in face.ribbon)
    return -least if inside else least


def plate_webs(plate, faces, sample_mm):
    """Per face name: {'to_outline': mm, 'to_ribbon': mm or None}."""
    return dict((f.name, {'to_outline': web_to_outline(f, plate.outline, sample_mm),
                          'to_ribbon': web_to_ribbon(f, sample_mm)}) for f in faces)
