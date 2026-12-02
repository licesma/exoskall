"""The web: plate material between the actuator opening and what ends the plate's flat face,
on each face of the plate.

The web to the outline is the exact distance between the opening's edges and the plate's
outline (the model's boundary, checker/rule5_printable/outline.py), Shapely's; an opening not
wholly inside the outline (a corner outside, or an outline edge crossing or touching it) makes
that face's web negative. Where the ribbon's swept volume crosses the face inside the plate
(footprint.py), the opening keeps its web to those slices as well (the solids measure one on
YAM's link_Y45: 9.300, Fable EXO-588); a slice reaching into the opening makes it negative.
Ported from scorer-3 (tools/score_arm.py at df7949b, `rule5`, the web), measured on one
boundary and on the swept volume; exact since EXO-885 S6 (scorer-3 walked the opening's
edges every 0.1 mm).
"""
import shapely
from shapely.geometry import Polygon


def web_to_outline(face, outline):
    """The web from the opening to the plate's outline on one face (negative when the opening
    reaches past the outline or touches it): the distance between the opening's edges and the
    outline's boundary."""
    opening = Polygon(face.opening)
    least = shapely.distance(opening.exterior, outline.shape.boundary)
    return least if outline.shape.contains_properly(opening) else -least


def web_to_ribbon(face):
    """The web from the opening to where the ribbon crosses this face (negative when a slice
    reaches into the opening), None when the ribbon does not cross it."""
    if not face.ribbon:
        return None
    opening = Polygon(face.opening)
    least = min(shapely.distance(opening.exterior, s) for s in face.ribbon)
    inside = any(s.intersects(opening) and not s.touches(opening) for s in face.ribbon)
    return -least if inside else least


def plate_webs(plate, faces):
    """Per face name: {'to_outline': mm, 'to_ribbon': mm or None}."""
    return dict((f.name, {'to_outline': web_to_outline(f, plate.outline),
                          'to_ribbon': web_to_ribbon(f)}) for f in faces)
