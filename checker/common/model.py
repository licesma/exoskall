"""The planned arm as rigid bodies of convex proxies at the home pose (world millimetres).

`Model(dump, urdf, entry)` builds, from the plan dump's GEOMETRY only:
  * per module i (body i, the stator side): its stator (solid cylinder) and its actuator (the
    XL330 box) with the checker's own dimensions (checker.common.module.DOC_MODULE; the dump's
    module record is never read here), and its joint stop: the module's own block when its
    record has one (`joint_stop`, read and checked by checker.common.module.module_joint_stop:
    `joint_stops`, `joint_stop_problems`; EXO-736), else the documented 15 deg sector; the
    buttress its record draws under a block's overhang past the stator (part role 'buttress',
    EXO-965);
  * per planned link, on body ia + 1 (the rotor of the module its pad sits on): the rotor side
    (pad as annular pieces round the bore, cut by the pad chord when it has an outline; the
    fused top; the link stop and the pad ear its record draws over a block's overhang past the
    pad, role 'pad_ear', EXO-965; the four rotor M3 heads), the swept ribbon
    (checker.common.ribbon, starting where its centre line leaves the bore), the landing plate
    (outline simplified to OUTLINE_TOL_MM less the actuator opening, convex pieces) and the
    three insert M3 heads under the plate;
  * the end link (gen-v2 on), when planned and on a rotor: the rotor side of a link plus its
    mount block (the dumped convex pieces over the mount's z range; role 'cup' when generator
    v5 prints it as a second body, EXO-965) and the register boss its record stands proud of
    the face (checker.common.mount.register_boss: printed material, drawn round its corner
    circle, less the cut-outs its record makes round the holes it would cover, EXO-983).
A link is placed by MEASURED geometry, not by its labels a / b (`locate`): its pad on the
module whose frame its frame_a coincides with, turned about the module's z to any of the
rotor's four positions (`pad_place`, ROTOR_TURNS_DEG; EXO-733), its rotor side then drawn in
its own frame (`record_frame`, `rotor_turn_deg`) (a frame_a that is no proper rotation places
nothing), its plate under the module whose origin and axis its plate frame coincides with.
`placement` records how each pad was placed (PLACED_BY_FRAME, NO_FRAME_A, UNPLACED,
INVALID_FRAME, MALFORMED): a record without frame_a is NOT placed (no label ever places a part;
scorer-3 placed it by its label `a`, EXO-651 showed label A3 passing and A1 failing the same
plan), and `label_module` keeps, as information only, the module its label names.
Module axis directions are measured too: module z signed to agree with the URDF axis of the
corpus joint in the same place (`axis_sign`; the dump's axis_sign is read only for a module
beyond the corpus joints, `axis_sign_source` 'declared').

What is not checked here and is stated instead: `frame_problems` lists every module frame,
frame_a, plate frame and axis sign of the dump that is not what it must be
(checker.common.validate.plan_problems); the model is still built from them, and a rule must
fail or report them. Module parts are named by `mod_names` (the label, or 'label#k' when two
modules share a label) and found by index and role (`module_parts`), never by a label.

Pairs meant to touch are listed explicitly (a link's fused top inside its own module's
stator, actuator and joint stop; its link stop against that joint stop), by part identity in
`exempt_parts` (`is_exempt`, what the collision queries use) and by name in `exempt` (kept
for the rules written against scorer-3); nothing else is exempt, and nothing is exempted for
touching at home.

Kinematics: `body_T(q)` is the device's own product of exponentials (q in URDF radians, one per
module). Collision queries: `pair_hits` (parts of two bodies), `collision_at` (the first pair of
parts that meet at a configuration in degrees, named: EXO-797) and `collides` (whether one
does), `envelope_parts` (the parts a probe solid meets, kept or left out by part identity:
EXO-792) and `envelope_hits` (their names), `part_hit` and `parts_overlap` (two parts at home:
EXO-761). Every test of two primitives is coal's (checker.common.collision); `collision_at`
asks pinocchio's broadphase over the same shapes and pairs first (`Scene`, EXO-885: the same
answer and the same pair named on 840 shapes of the gen-v3 and gen-v5 plans, 3.6 times
faster).

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): class `Model` (with its methods
locate, opening_quad, _build, _rotor_side, _end_link, link_module, body_T,
pair_hits, _part_hit), function `envelope_hits`, and `Workspace.collides` as `collides`.
Added (not in scorer-3): `points`, `add_part` (planted-fault tests add a part, as the scorer's
tests did by hand) and `LOCATE_TOL_MM` / `PLATE_AXIS_TOL_RAD` naming the two placement
tolerances (scorer-3 used its rule 1 constant CONNECT_TOL_MM = 1e-3 and an inline 1 deg).
EXO-653: `axis_sign`, `placement`, `frame_problems`, `mod_names`, `module_parts`,
`placement_of`, `without_frame_a`, `label_module`, `is_exempt` (exempt pairs by part identity;
part names are unique, the end link's included); a frame_a must be a proper rotation to place
a pad; no label fallback; the plate and pad outlines and the mount pieces come from
checker.common.boundary, the one boundary the rules measure.
"""
import collections
import math

import numpy as np
import pinocchio as pin

from . import mount
from .boundary import mount_pieces, outline_polygon
from .collision import Prim, geometry, overlap, prims_overlap
from .geometry2d import convex_pieces, polygon, simplified
from .kinematics import DeviceModel, body_transforms
from .module import (DOC_BORE_R, DOC_MODULE, DOC_RECESS_R, M3_HEAD_H, M3_HEAD_R,
                     module_joint_stops)
from .proxies import (OUTLINE_TOL_MM, Part, annulus_pieces, face_point, plate_pieces,
                      sector_pieces)
from .ribbon import bore_skip, ribbon_pieces
from .stops import has_numbers, pad_ear
from .transforms import IDENTITY, col, dot, frame_of, mul, norm, sub, xf
from .validate import (END_LINK, LINK, PLACED_ON_TOL_RAD, SAME_DIRECTION_TOL_RAD, UNREADABLE,
                       Problem, finite, frame_problem, plan_problems)

LOCATE_TOL_MM = 1e-3          # a link's frame_a (plate origin) within this of a module's frame
                              # origin places its pad (plate) on that module
PLATE_AXIS_TOL_RAD = PLACED_ON_TOL_RAD   # ... with the plate normal within this of the module
                              # axis (1 deg, checker.common.validate); a frame_a's axes within
                              # SAME_DIRECTION_TOL_RAD of a rotor position's (it was an unnamed
                              # cosine 1 - 1e-9, 4.5e-5 rad: EXO-845)
# The positions a link goes on its rotor in: turned about the module z by the angles between
# the rotor's M3 holes (exo-joint.md, EXO-370: 0, 90, 180, 270 deg). A frame_a turned so is on
# that rotor, its rotor side drawn in its own frame (EXO-733).
_HOLES = DOC_MODULE['rotor_holes']['angles_deg']
ROTOR_TURNS_DEG = tuple(sorted(set(float((a - _HOLES[0]) % 360.0) for a in _HOLES)))


def turned_rotation(R, turn_deg):
    """R (rows) times the turn about z by turn_deg: the frame whose x, y are R's turned by that
    angle about R's z. Exact for multiples of 90 deg (no rounding of cos 90)."""
    if not turn_deg:
        return R
    a = math.radians(turn_deg)
    c, s = math.cos(a), math.sin(a)
    c, s = [round(v) if abs(v - round(v)) < 1e-12 else v for v in (c, s)]
    Rz = ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))
    return tuple(tuple(sum(R[i][k] * Rz[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))

# How the model placed a planned link's pad (`Model.placement`, by id of the record):
PLACED_BY_FRAME = 'frame_a'             # its measured frame_a coincides with a module frame
NO_FRAME_A = 'no frame_a'               # no frame_a in the dump: not placed (a label never places;
                                        # a rule must fail it or report it NOT CHECKED)
UNPLACED = 'on no module'               # its frame_a coincides with no module frame
INVALID_FRAME = 'frame_a not a rotation'  # its frame_a is no rigid frame: not placed
MALFORMED = 'malformed'                 # a field it needs is missing or not a number: not modelled


class Model(object):
    """Bodies, parts and primitives of one plan at its home pose (world mm).

    Module dimensions are the checker's own (DOC_MODULE, from .knuth/docs/exo-joint.md); the
    dump's module record is only cross-checked (checker.common.module.module_differences). A
    link is placed by its measured geometry, not by its labels: its pad on the module whose
    frame its `frame_a` coincides with, its plate under the module whose origin and axis its
    plate frame coincides with. Axis signs are measured (module z against the URDF axis of the
    corpus joint in the same place). Source: score_arm.Model."""

    def __init__(self, dump, urdf, entry):
        self.dump, self.urdf, self.entry = dump, urdf, entry
        self.M = DOC_MODULE
        self.mods = dump['modules']
        self.n = len(self.mods)
        self.frames = [frame_of(m) for m in self.mods]
        names = list(entry['arm_joints'])
        self.axis = []
        self.axis_sign, self.axis_sign_source = [], []
        for i, F in enumerate(self.frames):
            zt = col(F[0], 2)
            if i < len(names) and names[i] in urdf.joints:
                _T, ua = urdf.joint_frame(names[i], {})
                sgn = 1.0 if dot(zt, ua) >= 0.0 else -1.0
                self.axis_sign_source.append('measured')
            else:
                # beyond the corpus joints there is no URDF axis to measure against: the dump's
                # sign, when it is +1 or -1 (else +1, and frame_problems names it)
                sgn = -1.0 if finite(self.mods[i].get('axis_sign')) == -1.0 else 1.0
                self.axis_sign_source.append('declared')
            self.axis_sign.append(int(sgn))
            self.axis.append(mul(zt, sgn))
        self.points = [F[1] for F in self.frames]     # a point on each axis line (module origin)
        self.mod_names = module_names(self.mods)
        # each module's own joint stop (EXO-736; the documented block when the record has
        # none): (block or None, source, problem) per module, checker.common.module
        js = module_joint_stops(self.mods)
        self.joint_stops = [b for b, _s, _p in js]
        self.joint_stop_sources = [s for _b, s, _p in js]
        self.joint_stop_problems = [p for _b, _s, p in js]
        self.rotor_turn = {}
        self.record_frames = {}
        self.frame_problems = plan_problems(dump)
        self.links = dump['links']
        self.link_parts = {}
        self.attach = {}
        self.placement = {}
        self.label_module = {}
        self.problems = []
        self.part_names = set()
        self.notes = []
        self.parts = []
        self.body_parts = [[] for _ in range(self.n + 1)]
        self.exempt = set()
        self._build()

    def _add(self, part):
        if part.prims:
            self.parts.append(part)
            self.body_parts[part.body].append(part)
        return part

    def add_part(self, part):
        """Add a part after the build (planted-fault tests: a strut, a probe) and refresh the
        body bounding spheres. Not in scorer-3, whose tests did the same by hand."""
        self._add(part)
        self.p_names = [p.name for p in self.parts]
        self._body_spheres()
        return part

    def pad_place(self, fa):
        """(module index, rotor turn deg) where a frame_a sits: its origin within
        LOCATE_TOL_MM of a module's origin and its axes those of the module frame turned about
        its z by one of ROTOR_TURNS_DEG (the four positions the rotor's M3 holes allow; 0
        first, on every module, as scorer-3 placed); (None, None) on no module. A frame_a that
        is no proper rotation sits nowhere."""
        if not fa or frame_problem(fa) is not None:
            return None, None
        R = tuple(tuple(float(v) for v in r) for r in fa['R'])
        tt = tuple(float(v) for v in fa['t'])
        for turn in ROTOR_TURNS_DEG:
            for i, F in enumerate(self.frames):
                Ft = turned_rotation(F[0], turn)
                if norm(sub(tt, F[1])) <= LOCATE_TOL_MM and all(
                        dot(col(R, k), col(Ft, k)) >= math.cos(SAME_DIRECTION_TOL_RAD)
                        for k in range(3)):
                    return i, turn
        return None, None

    def turned_frame(self, i, turn):
        """Module i's frame turned about its z by `turn` deg (the module frame itself at 0)."""
        F = self.frames[i]
        return F if not turn else (turned_rotation(F[0], turn), F[1])

    def locate(self, L):
        """(module index of the pad, module index of the plate), each None when the link's
        geometry does not sit on a module. Measured; the labels a and b are not read. The pad
        sits on a module in any of the rotor's four positions (`pad_place`; EXO-733: an end
        link drawn in another of them was placed nowhere). Source: score_arm.Model.locate."""
        ia, _turn = self.pad_place(L.get('frame_a'))
        ib = None
        P = L.get('plate')
        if P and P.get('R') is not None and P.get('origin') is not None:
            PR = tuple(tuple(float(v) for v in r) for r in P['R'])
            PO = tuple(float(v) for v in P['origin'])
            for j, F in enumerate(self.frames):
                if norm(sub(PO, F[1])) <= LOCATE_TOL_MM and \
                        dot(col(PR, 2), col(F[0], 2)) >= math.cos(PLATE_AXIS_TOL_RAD):
                    ib = j
                    break
        return ia, ib

    def opening_quad(self, FB, PR, PO, z):
        """The actuator opening (XL330 box plus the opening margin) of module b projected along
        its axis onto the plate face z (plate frame). Source: score_arm.Model.opening_quad."""
        box = self.M['actuator_box']
        mo = self.M['opening_margin']
        ox = (box['x'][0] - mo, box['x'][1] + mo)
        oy = (box['y'][0] - mo, box['y'][1] + mo)
        return [face_point(FB, PR, PO, (x, y), z) for x, y in
                ((ox[0], oy[0]), (ox[1], oy[0]), (ox[1], oy[1]), (ox[0], oy[1]))]

    def _build(self):
        M = self.M
        sz0, sz1 = M['stator_z']
        box = M['actuator_box']
        tops = {}
        for i, m in enumerate(self.mods):
            F = self.frames[i]
            lab = self.mod_names[i]
            body = i
            st_part = self._add(Part('%s.stator' % lab, body, [Prim(
                'cyl', (M['stator_r'], sz0, sz1), F[0], F[1])], i, 'stator'))
            st_part.sym_axis = i
            cx = ((box['x'][0] + box['x'][1]) / 2.0, (box['y'][0] + box['y'][1]) / 2.0,
                  (box['z'][0] + box['z'][1]) / 2.0)
            hx = ((box['x'][1] - box['x'][0]) / 2.0, (box['y'][1] - box['y'][0]) / 2.0,
                  (box['z'][1] - box['z'][0]) / 2.0)
            self._add(Part('%s.xl330' % lab, body, [Prim('box', hx, F[0], xf(F, cx))], i,
                           'xl330'))
            js = self.joint_stops[i]          # its own block, or the documented one (EXO-736)
            if js is None:
                self.notes.append('%s: its joint stop cannot be drawn (%s): not modelled'
                                  % (lab, self.joint_stop_problems[i]))
                continue
            self._add(Part('%s.joint_stop' % lab, body, [
                Prim('prism', pc, F[0], F[1]) for pc in
                sector_pieces(js['centre_deg'], js['half_deg'], js['r_in'], js['r_out'],
                              js['z'][0], js['z'][1])],
                i, 'joint_stop'))
            bt = js.get('buttress')
            if bt:                            # EXO-965: the stator material under its overhang
                self._add(Part('%s.buttress' % lab, body, [
                    Prim('prism', pc, F[0], F[1]) for pc in
                    sector_pieces(bt['centre_deg'], bt['half_deg'], bt['r_in'], bt['r_out'],
                                  bt['z'][0], bt['z'][1])], i, 'buttress'))
        for L in self.links:
            if not isinstance(L, dict) or L.get('status') != 'planned':
                continue
            self._guarded(L, lambda: self._link(L, tops))
        self._guarded(self.dump.get('end_link'), lambda: self._end_link(tops))
        # joint-internal pairs that are MEANT to touch, listed explicitly (nothing else is
        # exempt, and nothing is exempted for touching at the home pose):
        #   the rotor's fused top / journal inside its own stator, actuator and stop rim
        #   (the bearing seat; the proxies model the stator as a solid cylinder), and
        #   the link stop against the joint stop of the same joint (the designated stop).
        self.exempt_parts = set()
        for i in range(self.n):
            lab = self.mod_names[i]
            own = dict((p.role, p) for p in self.module_parts(i))
            for top in tops.get(i, []):
                for role in ('stator', 'xl330', 'joint_stop'):
                    self.exempt.add(frozenset((top.name, '%s.%s' % (lab, role))))
                    self._exempt_pair(top, own.get(role))
                self.exempt.add(frozenset((top.name.replace('.top', '.stop'),
                                           '%s.joint_stop' % lab)))
                self._exempt_pair(top.stop_part, own.get('joint_stop'))
        self.exempt_list = sorted(' x '.join(sorted(e)) for e in self.exempt)
        self.p_names = [p.name for p in self.parts]
        self._body_spheres()

    def _guarded(self, record, build):
        """Build one record's parts; a record whose fields are missing or not numbers adds
        nothing (its parts so far are taken back), is placed nowhere (`placement`
        MALFORMED) and is named in `problems` [(record name, what)]: a malformed record is a
        named state, never an exception (EXO-653)."""
        n_parts = len(self.parts)
        try:
            build()
        except (KeyError, TypeError, ValueError, IndexError, ZeroDivisionError,
                AttributeError) as e:
            for part in self.parts[n_parts:]:
                self.body_parts[part.body].remove(part)
            del self.parts[n_parts:]
            if isinstance(record, dict):
                self.attach[id(record)] = (None, None)
                self.placement[id(record)] = MALFORMED
                self.link_parts.pop(id(record), None)
                self.rotor_turn.pop(id(record), None)
                self.record_frames.pop(id(record), None)
                if record is getattr(self, 'end_link', None):
                    self.end_link, self.end_attach = None, None
            name = record.get('name') if isinstance(record, dict) else None
            kind = END_LINK if record is self.dump.get('end_link') else LINK
            self.problems.append(Problem(name, '%s: %s' % (type(e).__name__, e), kind, name,
                                         None, UNREADABLE))
            self.notes.append('%s could not be read (%s: %s): not modelled'
                              % (name, type(e).__name__, e))

    def _unique_name(self, name):
        """A part-name prefix no other record has: the record's name, or 'name#k' (two
        records of one name, the end link included, never share a part name)."""
        name = str(name)
        if name in self.part_names:
            name = '%s#%d' % (name, len(self.part_names))
        self.part_names.add(name)
        return name

    def _link(self, L, tops):
        """Place one planned link (`locate`) and add its parts: the rotor side on module ia's
        rotor, the ribbon, the plate less the actuator opening and the insert heads under
        module ib. Source: the link loop of score_arm.Model._build."""
        M = self.M
        ins = M['inserts']
        ia, ib = self.locate(L)
        turn = self.pad_place(L.get('frame_a'))[1]
        self.placement[id(L)] = placement_state(L, ia)
        if L.get('frame_a') is None:
            # a dump without frame_a: nothing measured places the pad; its label is kept as
            # information only (EXO-651)
            self.label_module[id(L)] = self._unique_label_index(L.get('a'))
            self.notes.append('%s has no frame_a: not placed (its label names module %s)'
                              % (L['name'], L.get('a')))
        self.attach[id(L)] = (ia, ib)
        if ia is None:
            self.notes.append('%s is on no module rotor: not modelled' % L['name'])
            return
        body = ia + 1
        FA = self.turned_frame(ia, turn)          # its rotor side is drawn in its own frame_a
        self.rotor_turn[id(L)], self.record_frames[id(L)] = turn, FA
        FB = self.frames[ib] if ib is not None else None
        name = self._unique_name(L.get('name'))
        first_part = len(self.parts)
        tops.setdefault(ia, []).append(self._rotor_side(name, ia, body, L, FA))
        rib = [Prim('box', h, R, c) for (c, R, h, _si) in
               ribbon_pieces(L, skip_start=bore_skip(L, FA))]
        self._add(Part('%s.ribbon' % name, body, rib, ia, 'ribbon'))
        P = L['plate']
        PR = tuple(tuple(float(v) for v in row) for row in P['R'])
        PO = tuple(float(v) for v in P['origin'])
        raw, _source = outline_polygon(P)
        if raw is None:
            raise ValueError('the plate has no outline (neither outline_xy nor outline)')
        poly = simplified(raw, OUTLINE_TOL_MM)
        pieces = None
        if FB is not None:
            zm = (P['z'][0] + P['z'][1]) / 2.0
            pieces, ok = plate_pieces(poly, self.opening_quad(FB, PR, PO, zm))
            if not ok:
                self.notes.append('%s: the opening could not be cut from the plate '
                                  'outline; plate kept solid' % name)
                pieces = None
        if pieces is None:
            pieces = convex_pieces(polygon(poly))
        self._add(Part('%s.plate' % name, body,
                       [Prim('prism', (pc, P['z'][0], P['z'][1]), PR, PO)
                        for pc in pieces], ib, 'plate'))
        if FB is not None:
            ih = []
            fz = min(P['z'])
            for a in ins['angles_deg']:
                hc = (ins['radius'] * math.cos(math.radians(a)),
                      ins['radius'] * math.sin(math.radians(a)), 0.0)
                ih.append(Prim('cyl', (M3_HEAD_R, fz - M3_HEAD_H, fz), FB[0], xf(FB, hc)))
            self._add(Part('%s.insert_heads' % name, body, ih, ib, 'insert_heads'))
        self.link_parts[id(L)] = self.parts[first_part:]

    def _body_spheres(self):
        """A bounding sphere per body at home (None for a body without parts)."""
        self.body_sphere = []
        for parts in self.body_parts:
            if not parts:
                self.body_sphere.append(None)
                continue
            c = (sum(p.c[0] for p in parts) / len(parts), sum(p.c[1] for p in parts) / len(parts),
                 sum(p.c[2] for p in parts) / len(parts))
            self.body_sphere.append((c, max(norm(sub(p.c, c)) + p.r for p in parts)))

    def _rotor_side(self, name, ia, body, L, FA):
        """The parts a link (or the end link) puts on module ia's rotor: the pad (annular
        pieces round the bore, cut by its chord), the fused top, the link stop, the four
        rotor M3 heads. Returns the top. Source: score_arm.Model._rotor_side."""
        M = self.M
        rh, ft = M['rotor_holes'], M['fused_top']
        pz0, pz1 = L['pad']['z']
        clip_poly = None
        raw, _source = outline_polygon(L['pad'])
        if raw is not None:
            clip_poly = polygon(simplified(raw, OUTLINE_TOL_MM))
            clip_poly = None if clip_poly.is_empty else clip_poly
        pad = []
        for pc, z0, z1 in annulus_pieces(DOC_BORE_R, float(L['pad']['r']) + (
                0.5 if clip_poly is not None else 0.0), pz0, pz1):
            cut = [pc] if clip_poly is None else convex_pieces(
                polygon(pc).intersection(clip_poly))       # the pad's chord cuts its pieces
            pad += [Prim('prism', (piece, z0, z1), FA[0], FA[1]) for piece in cut]
        pp = self._add(Part('%s.pad' % name, body, pad, ia, 'pad'))
        if clip_poly is None:
            pp.sym_axis = ia
        top = [Prim('prism', pc, FA[0], FA[1]) for pc in
               annulus_pieces(DOC_BORE_R, ft['disk_r'], ft['disk_z'][0], ft['disk_z'][1])]
        top += [Prim('prism', pc, FA[0], FA[1]) for pc in
                annulus_pieces(DOC_RECESS_R, ft['journal_r'], ft['journal_z'][0],
                               ft['journal_z'][1])]
        tp = self._add(Part('%s.top' % name, body, top, ia, 'top'))
        tp.sym_axis = ia
        sb = L.get('stop_block')
        stop_part = None
        if sb and has_numbers(sb):
            stop_part = self._add(Part('%s.stop' % name, body, [
                Prim('prism', pc, FA[0], FA[1]) for pc in
                sector_pieces(sb['centre_deg'], sb['half_deg'], sb['r_in'], sb['r_out'],
                              sb['z'][0], sb['z'][1])], ia, 'link_stop'))
            ear = pad_ear(L)[0]
            if ear:                           # EXO-965: the pad grown over the block's arc
                self._add(Part('%s.pad_ear' % name, body, [
                    Prim('prism', pc, FA[0], FA[1]) for pc in
                    sector_pieces(ear['centre_deg'], ear['half_deg'], ear['r_in'],
                                  ear['r_out'], ear['z'][0], ear['z'][1])], ia, 'pad_ear'))
        heads = []
        for a in rh['angles_deg']:
            hc = (rh['radius'] * math.cos(math.radians(a)),
                  rh['radius'] * math.sin(math.radians(a)), 0.0)
            heads.append(Prim('cyl', (M3_HEAD_R, rh['seat_z'], rh['seat_z'] + M3_HEAD_H),
                              FA[0], xf(FA, hc)))
        tp.stop_part = stop_part if stop_part is not None and stop_part.prims else None
        self._add(Part('%s.rotor_heads' % name, body, heads, ia, 'rotor_heads'))
        return tp

    def _end_link(self, tops):
        """The end link (gen-v2 on): on the rotor its frame_a sits on, by measured geometry,
        the rotor side of a link plus its mount block (prism pieces in that module's frame).
        Sets `end_link` (the dumped record) and `end_attach` (its module index), else None.
        Source: score_arm.Model._end_link."""
        E = self.dump.get('end_link')
        self.end_link, self.end_attach = None, None
        if not isinstance(E, dict) or E.get('status') != 'planned':
            return
        ia, turn = self.pad_place(E.get('frame_a'))
        self.placement[id(E)] = placement_state(E, ia)
        if ia is None:
            self.notes.append('%s is on no module rotor: not modelled' % E.get('name'))
            return
        self.end_link, self.end_attach = E, ia
        FA = self.turned_frame(ia, turn)          # its rotor side and mount in its own frame_a
        self.rotor_turn[id(E)], self.record_frames[id(E)] = turn, FA
        name = self._unique_name(E.get('name') or 'end_link')
        first = len(self.parts)
        tops.setdefault(ia, []).append(self._rotor_side(name, ia, ia + 1, E, FA))
        mo = E.get('mount') or {}
        if mo.get('pieces_xy'):
            z0, z1 = min(mo['z']), max(mo['z'])
            role = 'cup' if mount.is_cup(E) else 'mount'     # EXO-965: a second printed body
            self._add(Part('%s.%s' % (name, role), ia + 1, [
                Prim('prism', (pc, z0, z1), FA[0], FA[1]) for pc in mount_pieces(mo)],
                ia, role))
            boss = mount.register_boss(mo, z1)                # EXO-965: printed over the face
            if boss is not None:
                pieces = convex_pieces(mount.boss_shape(boss)) if boss.cuts else \
                    [mount.boss_polygon(boss)]               # EXO-983: less its cut-outs
                bp = self._add(Part('%s.boss' % name, ia + 1, [
                    Prim('prism', (pc, boss.z0, boss.z1), FA[0], FA[1]) for pc in pieces],
                    ia, role))
                bp.register = True        # the interface the tool engages (rule 2c's probe)
        self.link_parts[id(E)] = self.parts[first:]

    def link_module(self, L):
        """The measured (pad module, plate module) of a link, or (None, None).
        Source: score_arm.Model.link_module."""
        return self.attach.get(id(L), (None, None))

    def record_frame(self, L):
        """The frame a placed link's (or the end link's) rotor side is drawn in: its pad
        module's frame turned to the rotor position its frame_a sits in (`pad_place`), which
        is the module frame itself in position 0; None for a record not placed. Its pad, pad
        chord, stop block and mount pieces are coordinates in this frame."""
        return self.record_frames.get(id(L))

    def rotor_turn_deg(self, L):
        """Which of the rotor's four positions a placed record sits in (ROTOR_TURNS_DEG: 0, 90,
        180, 270 deg about its module's z), or None for a record not placed."""
        return self.rotor_turn.get(id(L))

    def _unique_label_index(self, lab):
        """The module of this label when exactly one module has it, else None."""
        hits = [i for i, m in enumerate(self.mods) if m.get('label') == lab]
        return hits[0] if len(hits) == 1 else None

    def _exempt_pair(self, a, b):
        """Exempt the pair of parts a, b (by identity) when both exist."""
        if a is not None and b is not None:
            self.exempt_parts.add(frozenset((id(a), id(b))))

    def is_exempt(self, pa, pb):
        """Are the parts pa and pb a pair meant to touch (by part identity, never by name;
        EXO-651: two records of one name shared their exemptions)?"""
        return frozenset((id(pa), id(pb))) in self.exempt_parts

    def module_parts(self, i, roles=('stator', 'xl330', 'joint_stop', 'buttress')):
        """Module i's own parts (on its stator body i) of the given roles, found by module
        index and part role (never by a display label); the buttress under a joint stop's
        overhang is the stator's (EXO-965)."""
        return [p for p in self.body_parts[i] if p.joint == i and p.role in roles]

    def placement_of(self, L):
        """How the pad of a planned link (or the end link) was placed: PLACED_BY_FRAME,
        NO_FRAME_A, UNPLACED, INVALID_FRAME or MALFORMED; None for a record the model did not
        try to place (refused, not planned)."""
        return self.placement.get(id(L))

    def without_frame_a(self):
        """Names of the planned links the model did not place because the dump gives them no
        frame_a (`label_module` holds, as information only, the module each label names)."""
        return [L.get('name') for L in self.links
                if isinstance(L, dict) and self.placement.get(id(L)) == NO_FRAME_A]

    # -- kinematics of the exo: product of exponentials on its own module axes --
    def body_T(self, q):
        """q: URDF angles (rad), one per module. Returns the transform of every body.
        Source: score_arm.Model.body_T (checker.common.kinematics.body_transforms)."""
        return body_transforms(self.axis, self.points, q)

    def pair_hits(self, bi, bj, Ts, first_only=False):
        """Colliding part pairs [(part a, part b, (prim a, prim b))] between bodies bi and bj
        at body transforms Ts, exempt pairs skipped. Source: score_arm.Model.pair_hits."""
        sa, sb = self.body_sphere[bi], self.body_sphere[bj]
        if sa is None or sb is None:
            return []
        Ti, Tj = Ts[bi], Ts[bj]
        ca, cb = xf(Ti, sa[0]), xf(Tj, sb[0])
        if norm(sub(ca, cb)) > sa[1] + sb[1]:
            return []
        hits = []
        pcs_b = [(p, xf(Tj, p.c)) for p in self.body_parts[bj]]
        for pa in self.body_parts[bi]:
            ca = xf(Ti, pa.c)
            for pb, cb in pcs_b:
                if norm(sub(ca, cb)) > pa.r + pb.r:
                    continue
                if self.is_exempt(pa, pb):
                    continue
                hit = self._part_hit(pa, Ti, pb, Tj)
                if hit is not None:
                    hits.append((pa, pb, hit))
                    if first_only:
                        return hits
        return hits

    @staticmethod
    def _part_hit(pa, Ti, pb, Tj):
        """The first overlapping (prim of pa, prim of pb), or None. Source:
        score_arm.Model._part_hit."""
        cbs = [(q, xf(Tj, q.c)) for q in pb.prims]
        for p in pa.prims:
            cp = xf(Ti, p.c)
            for q, cq in cbs:
                if norm(sub(cp, cq)) > p.r + q.r:
                    continue
                if prims_overlap(p, Ti, q, Tj):
                    return (p, q)
        return None


def placement_state(L, ia):
    """How a record's pad was placed, given the module index `locate` measured (or None)."""
    fa = L.get('frame_a')
    if fa is None:
        return NO_FRAME_A
    if frame_problem(fa) is not None:
        return INVALID_FRAME
    return PLACED_BY_FRAME if ia is not None else UNPLACED


def module_names(mods):
    """The name each module's parts carry: its label when no other module has it, else
    'label#k' (k its 1-based module number), so two modules of one label never share a part
    name (and so an exempt pair, which is by part name)."""
    labels = [m.get('label') for m in mods]
    return [str(lab) if labels.count(lab) == 1 else '%s#%d' % (lab, i + 1)
            for i, lab in enumerate(labels)]


def part_hit(pa, pb, Ta=IDENTITY, Tb=IDENTITY):
    """The first overlapping (prim of pa, prim of pb) of two parts at transforms Ta and Tb
    (both at home by default), or None; overlaps under checker.common.collision
    .COLLISION_TOL_MM are not counted. Nothing is exempt here: a caller that must leave out
    the pairs meant to touch asks `Model.is_exempt`."""
    if norm(sub(xf(Ta, pa.c), xf(Tb, pb.c))) > pa.r + pb.r:
        return None
    return Model._part_hit(pa, Ta, pb, Tb)


def parts_overlap(pa, pb):
    """Do two parts, both at home, overlap (`part_hit`)? The public test rule 1 asked for
    (EXO-761: a link against the module it lands on, the end link against its own)."""
    return part_hit(pa, pb) is not None


def pair_name(pa, pb):
    """The name of a pair of parts, the same whichever order it was found in: 'a x b'."""
    return ' x '.join(sorted((pa.name, pb.name)))


class Collision(collections.namedtuple('Collision', 'part_a part_b bodies')):
    """A collision found: the two parts that meet and their (body, body) pair; `name` is
    `pair_name` of the two parts."""
    __slots__ = ()

    @property
    def name(self):
        return pair_name(self.part_a, self.part_b)


class Scene(object):
    """The device as pinocchio and coal see it (EXO-885): every primitive's eroded copy a coal
    shape on its body (millimetres), the pairs the checker tests active (primitives of two
    parts on two bodies, the pair not exempt; with `skip_adjacent` not on neighbouring bodies),
    and pinocchio's broadphase (coal's DynamicAABBTree) over them. `collides(q)`: does any
    active pair meet at URDF angles q (rad)? The same shapes, pairs and test as the ordered
    search of `collision_at`, which names the pair."""

    def __init__(self, model, skip_adjacent):
        self.device = DeviceModel(model.axis, model.points, unit=1.0)
        gm = pin.GeometryModel()
        body, part = [], []
        for k, pt in enumerate(model.parts):
            for p in pt.prims:
                if p.ero is None:
                    continue
                g, R, t = geometry(p.ero)
                if pt.body:
                    t = t - np.asarray(model.points[pt.body - 1], float)
                gm.addGeometryObject(pin.GeometryObject('%d_%d' % (k, len(body)), pt.body,
                                                        pin.SE3(R, t), g))
                body.append(pt.body)
                part.append(k)
        body, part = np.array(body), np.array(part)
        allowed = np.ones((len(model.parts), len(model.parts)), bool)
        index = dict((id(pt), k) for k, pt in enumerate(model.parts))
        for pair in model.exempt_parts:
            ids = list(pair)
            if len(ids) == 2 and ids[0] in index and ids[1] in index:
                a, b = index[ids[0]], index[ids[1]]
                allowed[a, b] = allowed[b, a] = False
        gap = np.abs(body[:, None] - body[None, :])
        active = (gap >= (2 if skip_adjacent else 1)) & allowed[part[:, None], part[None, :]]
        if len(body):
            gm.setCollisionPairs(active)
        self.gm, self.data = gm, self.device.model.createData()
        self.gdata = pin.GeometryData(gm)
        for req in self.gdata.collisionRequests:
            # coal's test as checker.common.collision asks it: pinocchio's default request
            # (enable_contact off) missed two coincident 0.4 mm cubes (R4-05's planted plates)
            req.enable_contact = True
        self.empty = not len(gm.collisionPairs)
        self.manager = None if self.empty else \
            pin.BroadPhaseManager_DynamicAABBTreeCollisionManager(self.device.model, gm,
                                                                  self.gdata)

    def collides(self, q):
        if self.empty:
            return False
        return pin.computeCollisions(self.device.model, self.data, self.manager,
                                     np.asarray(q, float), True)


def scene_of(model, skip_adjacent=False):
    """The model's Scene, built once for its parts, exemptions and axes (rebuilt when a test
    adds a part or edits them)."""
    key = (bool(skip_adjacent), tuple(id(p) for p in model.parts), len(model.exempt_parts),
           tuple(tuple(a) for a in model.axis), tuple(tuple(p) for p in model.points))
    cache = model.__dict__.setdefault('_scenes', {})
    if key not in cache:
        cache.clear()
        cache[key] = Scene(model, skip_adjacent)
    return cache[key]


def collision_at(model, qd, skip_adjacent=False, hint=None):
    """The first collision of the device with itself at qd (URDF degrees, one per module), a
    `Collision` naming the two parts and their bodies, or None. Every pair of bodies is tested
    (neighbouring bodies left out with `skip_adjacent`), in body order. `hint` is an optional
    caller-owned one-element list holding the body pair that collided last: it is tried first
    and updated, a speed-up only (whether it collides does not depend on it; WHICH pair is
    named first may). Rule 4 asked for the pair (EXO-797): its contacts.at repeated this loop.
    EXO-885: pinocchio's broadphase over the coal shapes (`Scene`) answers first; the ordered
    search runs only where it finds a contact, to name the pair."""
    q = [math.radians(v) for v in qd]
    if not scene_of(model, skip_adjacent).collides(q):
        return None
    Ts = model.body_T(q)
    n = model.n
    pairs = [(i, j) for i in range(n + 1) for j in range(i + 1 + (1 if skip_adjacent else 0),
                                                          n + 1)]
    last = hint[0] if hint else None
    if last in pairs:                       # the pair that collided last, first
        pairs.remove(last)
        pairs.insert(0, last)
    for pr in pairs:
        hits = model.pair_hits(pr[0], pr[1], Ts, first_only=True)
        if hits:
            if hint is not None:
                if hint:
                    hint[0] = pr
                else:
                    hint.append(pr)
            return Collision(hits[0][0], hits[0][1], pr)
    return None


def collides(model, qd, skip_adjacent=False, hint=None):
    """Does the device collide with itself at qd (URDF degrees, one per module)? True when
    `collision_at` finds a pair. Source: score_arm.Workspace.collides (its `_last_pair`
    attribute is the hint)."""
    return collision_at(model, qd, skip_adjacent, hint) is not None


def envelope_parts(model, probe, T_probe, Ts, exclude=(), only=None):
    """The parts a probe primitive, moved by T_probe, meets with the bodies at transforms Ts:
    every part of the model except those in `exclude`, or only those in `only`, both by part
    IDENTITY (never by name: two records of one name, or a renamed part, change nothing;
    Codex EXO-651). Each part's eroded primitives are tested against the probe as it is.
    Returns the Part objects, in model order. Asked by rule 5 (EXO-792), whose screw heads
    used their own copy of this loop."""
    gone = set(id(p) for p in exclude)
    c = xf(T_probe, probe.c)
    out = []
    for part in (model.parts if only is None else only):
        if id(part) in gone:
            continue
        Tp = Ts[part.body]
        if norm(sub(c, xf(Tp, part.c))) > probe.r + part.r:
            continue
        for p in part.prims:
            if norm(sub(c, xf(Tp, p.c))) > probe.r + p.r:
                continue
            q = p.ero if p.ero is not None else p
            if overlap(probe, T_probe, q, Tp):
                out.append(part)
                break
    return out


def envelope_hits(model, env, T_env, skip, Ts):
    """Names of the parts a probe primitive `env`, moved by T_env, meets with the bodies at
    transforms Ts, the parts in `skip` left out BY IDENTITY (`envelope_parts`). Source:
    score_arm.envelope_hits, which skipped by name (EXO-762: a skip by name hid every part of
    that name). A name in `skip` is refused (TypeError), never silently kept."""
    if any(isinstance(p, str) for p in skip):
        raise TypeError('envelope_hits skips parts by identity: pass the Part objects, not '
                        'their names')
    return [p.name for p in envelope_parts(model, env, T_env, Ts, exclude=skip)]
