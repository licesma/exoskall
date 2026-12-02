"""The printed parts a plan emits, as rule 5 measures them, and the poses screws are judged at.

Every planned link and the end link is one `PrintedPart` (an end link whose mount is a cup,
generator v5's second body, is two: its pad and its cup, each judged on its own, EXO-965),
placed by MEASURED geometry
(checker.common.model: a pad on the module whose frame its frame_a coincides with, a plate
under the module whose origin and axis its plate frame coincides with). A record without
frame_a, or with one on no module, is not placed: no label ever places a part (Codex EXO-651:
label A3 passed and A1 failed the same plan). A refused link is not a printed part (rule 1
fails it). Each part's descriptions are built once, from checker.common.boundary, so they are
the solid the proxy model collides with: its plate outline, its pad's chord, its mount block.

Poses: module i is corpus arm joint i (the corpus order, never the dump's joint label; Fable
EXO-683: a wrong label raised). The reference pose has each joint at its URDF zero, or the
nearest angle inside its swept range (checker.common.joint_ranges.sweep_interval), scorer-3's
choice; a module beyond the corpus joints, or a joint the URDF lacks, stays at 0.
"""
import math

from ..common import mount
from ..common.joint_ranges import sweep_interval
from ..common.model import MALFORMED
from ..common.sampling import grid
from .footprint import meets, ribbon_slices
from .outline import MountBlock, Outline

FACES = (('free', min), ('mating', max))   # a plate's two faces: the free face (the insert
                                            # screw heads sit on it) and the mating face


PAD, CUP = 'pad', 'cup'      # the two printed bodies of an end link printed in two (EXO-965)


class PrintedPart(object):
    """One printed part: `name` (unique on the card), `record` (its dump record),
    `is_end_link`, `piece` (None for a part printed whole; PAD or CUP for the two bodies of an
    end link whose mount is a cup, checker.common.mount), `placement` (how the model placed its
    pad), `pad_frame` and `body` (the rotor it is on and the device body it turns with),
    `proxies` (its parts in the proxy model), `later` (the proxies of the parts assembled
    after this one's screws are driven: the cup over the pad's rotor screws), `cup` (the
    end link's second body record, checker.common.mount.Cup, or None), `plate` (a `Plate`
    once placed; None for the end link), its descriptions (`plate_outline`, `pad_outline`,
    `mount`), `section_mm` (its ribbon's sides, thinner first), `not_placed` (why the checks
    that need its placement cannot run, else None) and `unreadable` (its record cannot be read
    at all)."""

    def __init__(self, model, record, name, is_end_link, piece=None):
        self.model, self.record, self.name, self.is_end_link = model, record, name, is_end_link
        self.piece = piece
        self.placement = model.placement_of(record)
        every = model.link_parts.get(id(record), [])
        self.proxies = [p for p in every if (p.role == 'cup') == (piece == CUP)]
        self.later = [p for p in every if p.role == 'cup'] if piece == PAD else []
        self.cup = mount.cup(record)[0] if piece is not None else None
        self.pad_frame = self.body = self.plate = None
        self.plate_outline = self.pad_outline = self.mount = None
        self.section_mm = None
        self.unreadable = False
        try:
            if self.placement == MALFORMED:
                raise ValueError('the proxy model could not read it')
            self._read_descriptions()
        except (KeyError, TypeError, ValueError, IndexError, AttributeError) as e:
            self.not_placed = 'its record could not be read (%s)' % e
            self.unreadable = True
            return
        pad_module, plate_module = model.link_module(record) if not is_end_link else (
            model.end_attach if model.end_link is record else None, None)
        if pad_module is None:
            self.not_placed = 'its pad is on no module rotor (%s)' % self.placement
        elif not is_end_link and plate_module is None:
            self.not_placed = 'its plate is under no module'
        else:
            self.not_placed = None
            # the frame its pad, chord, stop and mount are drawn in: the pad module's, turned to
            # the rotor position its frame_a sits in (checker.common.model.Model.record_frame)
            self.pad_frame, self.body = model.record_frame(record), pad_module + 1
            if not is_end_link:
                self.plate = Plate(record['plate'], self.plate_outline,
                                   model.frames[plate_module])

    def _read_descriptions(self):
        """Its outlines and section, as the model builds them (raises on a malformed
        record: the model reads only the records it places)."""
        record = self.record
        pad = record['pad']
        float(pad['r'])
        self.pad_outline = Outline(pad) if (pad.get('outline_xy') or pad.get('outline')) \
            and self.piece != CUP else None
        if self.is_end_link:
            if self.piece != PAD:
                self.mount = MountBlock(record.get('mount') or {})
        else:
            self.plate_outline = Outline(record['plate'])
            if self.plate_outline.polygon is None:
                raise ValueError('the plate has no outline')
        if record.get('centre_line') and not self.is_end_link:
            self.section_mm = tuple(sorted((float(record['section']['width']),
                                            float(record['section']['thickness']))))

    def proxies_of(self, *roles):
        """This part's proxies of these roles (the parts themselves: identity, not names)."""
        return [p for p in self.proxies if p.role in roles]

    def descriptions(self):
        """[(what, deviation mm)] for each of its outlines dumped twice: plate, pad, mount."""
        return [(what, d.deviation_mm) for what, d in (('plate', self.plate_outline),
                                                        ('pad chord', self.pad_outline),
                                                        ('mount block', self.mount))
                if d is not None and d.deviation_mm is not None]

    def pad_edge_distance(self, c):
        """Distance from c (pad module frame) in to the pad's edge: its chord outline when it
        has one, else its rim circle; negative outside."""
        if self.pad_outline is not None:
            return self.pad_outline.signed_distance(c)
        return float(self.record['pad']['r']) - math.hypot(c[0], c[1])


class Plate(object):
    """A link's landing plate once placed: its frame (R, origin), its `outline` (the model's
    boundary), the frame of the module it lands on (`module_frame`)."""

    def __init__(self, record, outline, module_frame):
        self.record, self.outline, self.module_frame = record, outline, module_frame
        self.R = tuple(tuple(float(v) for v in row) for row in record['R'])
        self.origin = tuple(float(v) for v in record['origin'])

    def faces(self, model, link, step_mm, flush_mm):
        """Both plate faces as `PlateFace`s: the actuator opening on each, and where the
        ribbon's swept volume crosses each inside the plate's outline."""
        out = []
        for name, pick in FACES:
            z = pick(self.record['z'])
            opening = model.opening_quad(self.module_frame, self.R, self.origin, z)
            ribbon = [s for s in ribbon_slices(link, self.R, self.origin, z, step_mm, flush_mm)
                      if meets(s, self.outline.polygon)]
            out.append(PlateFace(name, z, opening, ribbon))
        return out


class PlateFace(object):
    """One face of a plate: `name` ('free' or 'mating'), `z` (plate frame), `opening` (the
    actuator opening, the checker's XL330 box plus margin, projected along the landing module's
    axis onto this face) and `ribbon` (the ribbon's slices on this face that meet the plate;
    [] when it does not cross it)."""

    def __init__(self, name, z, opening, ribbon):
        self.name, self.z, self.opening, self.ribbon = name, z, opening, ribbon


def printed_parts(model):
    """Every printed part of the plan, in dump order: each planned link, then the planned end
    link; a name the dump repeats gets '#k' (its position), so the card keys stay unique."""
    records = [(L, False) for L in model.links
               if isinstance(L, dict) and L.get('status') == 'planned']
    E = model.dump.get('end_link')
    if isinstance(E, dict) and E.get('status') == 'planned':
        records.append((E, True))
    out, seen = [], set()
    for k, (record, is_end_link) in enumerate(records):
        name = str(record.get('name') or ('end_link' if is_end_link else 'link'))
        if name in seen:
            name = '%s#%d' % (name, k)
        seen.add(name)
        if is_end_link and mount.is_cup(record):       # two printed bodies (EXO-965)
            out.append(PrintedPart(model, record, name, True, PAD))
            out.append(PrintedPart(model, record, name + '.cup', True, CUP))
        else:
            out.append(PrintedPart(model, record, name, is_end_link))
    return out


def corpus_joint(model, i):
    """The URDF joint module i stands for (corpus arm joint i), or None beyond them."""
    names = list(model.entry['arm_joints'])
    return model.urdf.joints.get(names[i]) if i < len(names) else None


def reference_angles_deg(model):
    """Each module's reference angle: its joint's URDF zero, or the nearest swept angle."""
    return [sweep_interval(j)[2] if j else 0.0
            for j in (corpus_joint(model, i) for i in range(model.n))]


def pose(model, angles_deg):
    """Body transforms at these joint angles (deg, one per module)."""
    return model.body_T([math.radians(a) for a in angles_deg])


class Poses(object):
    """The poses screws are judged at: `reference_deg` and its body transforms `reference`;
    `swept(i, step)` the angles module i's joint is sampled at (every `step` deg over the range
    the device turns it: its URDF range less the sweep margin, narrowed to its stop contacts
    where the stop holds it); `joint_name(i)`."""

    def __init__(self, model, stops):
        self.model, self.stops = model, stops or []
        self.reference_deg = reference_angles_deg(model)
        self.reference = pose(model, self.reference_deg)

    def swept(self, i, step_deg):
        j = corpus_joint(self.model, i)
        if j is None:
            return [0.0]
        held = self.stops[i].get('held_travel_deg') if i < len(self.stops) else None
        a, b, _ref, _turn = sweep_interval(j, held)
        return grid(a, b, step_deg) if b > a else [a]

    def joint_name(self, i):
        names = list(self.model.entry['arm_joints'])
        return names[i] if i < len(names) else 'module %d' % (i + 1)
