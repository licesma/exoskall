"""The printed parts a plan emits, as rule 5 measures them.

Every planned link and the end link is one `PrintedPart`, placed by MEASURED geometry
(checker.common.model.Model.locate: a pad on the module whose frame its frame_a coincides
with, a plate under the module whose origin and axis its plate frame coincides with); the
labels a, b and attach are never read, so relabelling a dump moves no measurement (Codex
EXO-579: face to edge moved xArm6's web from 3.0 to 11.0 mm in scorer-2). A refused link is
not a printed part (rule 1 fails it).

`reference_pose` is the pose screws are checked at: each joint at its URDF zero or the nearest
angle inside its swept range (checker.common.joint_ranges.sweep_interval), scorer-3's choice.
"""
import math

from ..common.joint_ranges import sweep_interval
from .footprint import crossings
from .outline import Outline

FACES = (('free', min), ('mating', max))   # a plate's two faces: the free face (the insert
                                            # screw heads sit on it) and the mating face


class PrintedPart(object):
    """One printed part: `name`, `record` (its dump record), `is_end_link`, `pad_frame` (the
    frame of the module whose rotor carries its pad), `body` (the device body it turns with),
    `proxies` (its parts in the proxy model), `plate` (a `Plate`; None for the end link) and
    `not_placed` (why it cannot be measured, None when it can)."""

    def __init__(self, model, record, pad_module, plate_module, is_end_link):
        self.model, self.record, self.is_end_link = model, record, is_end_link
        self.name = record.get('name') or 'end_link'
        self.pad_frame = self.plate = self.body = None
        self.proxies = model.link_parts.get(id(record), [])
        self.not_placed = None
        if pad_module is None:
            self.not_placed = 'its pad sits on no module rotor'
        elif not is_end_link and plate_module is None:
            self.not_placed = 'its plate sits under no module'
        else:
            self.pad_frame = model.frames[pad_module]
            self.body = pad_module + 1
            if not is_end_link:
                self.plate = Plate(record['plate'], model.frames[plate_module])

    def proxy_names(self, *roles):
        """Names of this part's proxies of the given roles (all of them without roles)."""
        return set(p.name for p in self.proxies if not roles or p.role in roles)

    @property
    def has_ribbon(self):
        return bool(self.record.get('centre_line'))

    def pad_outline(self):
        """The rotor pad's chord outline (an Outline), or None for a round pad."""
        pad = self.record['pad']
        if not pad.get('outline_xy') and not pad.get('outline'):
            return None
        return Outline(pad.get('outline'), pad.get('outline_xy'))

    def pad_edge_distance(self, c):
        """Distance from c (pad module frame) in to the pad's edge: its chord outline when it
        has one, else its rim circle; negative outside."""
        outline = self.pad_outline()
        if outline is not None:
            return outline.signed_distance(c)
        return float(self.record['pad']['r']) - math.hypot(c[0], c[1])

    def mount(self):
        """The end link's mount block record ({} for a link)."""
        return self.record.get('mount') or {}


class Plate(object):
    """A link's landing plate: its frame (R, origin), its faces' z (plate frame), its
    `outline` (an Outline), and the frame of the module it lands on (`module_frame`)."""

    def __init__(self, record, module_frame):
        self.record = record
        self.R = tuple(tuple(float(v) for v in row) for row in record['R'])
        self.origin = tuple(float(v) for v in record['origin'])
        self.outline = Outline(record.get('outline'), record['outline_xy'])
        self.module_frame = module_frame

    def faces(self, model, link, step_mm, flush_mm):
        """Both plate faces as `PlateFace`s: where the actuator opening and the ribbon meet
        each one."""
        out = []
        for name, pick in FACES:
            z = pick(self.record['z'])
            opening = model.opening_quad(self.module_frame, self.R, self.origin, z)
            ribbon = [s for s in crossings(link, self.R, self.origin, z, step_mm, flush_mm)
                      if self.outline.contains(s[0]) or self.outline.contains(s[1])]
            out.append(PlateFace(name, z, opening, ribbon))
        return out


class PlateFace(object):
    """One face of a plate: `name` ('free' or 'mating'), `z` (plate frame), `opening` (the
    actuator opening, the checker's own XL330 box plus margin, projected along the landing
    module's axis onto this face) and `ribbon` (where the ribbon crosses this face inside the
    plate's outline, 2D segments; [] when it does not)."""

    def __init__(self, name, z, opening, ribbon):
        self.name, self.z, self.opening, self.ribbon = name, z, opening, ribbon


def printed_parts(model):
    """Every printed part of the plan, in dump order: each planned link, then the planned end
    link. A name the dump repeats gets '#k' (k parts so far), as the proxy model does."""
    out = []
    for L in model.links:
        if L['status'] == 'planned':
            ia, ib = model.link_module(L)
            out.append(PrintedPart(model, L, ia, ib, is_end_link=False))
    E = model.dump.get('end_link')
    if E and E.get('status') == 'planned':
        placed = model.end_link is E
        out.append(PrintedPart(model, E, model.end_attach if placed else None, None,
                               is_end_link=True))
    seen = set()
    for k, part in enumerate(out):
        if part.name in seen:
            part.name = '%s#%d' % (part.name, k)
        seen.add(part.name)
    return out


def reference_pose(model):
    """Body transforms at the reference pose: each joint at its URDF zero, or the nearest
    swept angle to it."""
    return model.body_T([math.radians(sweep_interval(model.urdf.joints[m['joint']])[2])
                         for m in model.mods])
