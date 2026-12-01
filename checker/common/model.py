"""The planned arm as rigid bodies of convex proxies at the home pose (world millimetres).

`Model(dump, urdf, entry)` builds, from the plan dump's GEOMETRY only:
  * per module i (body i, the stator side): its stator (solid cylinder), its actuator (the
    XL330 box) and its joint stop (15 deg sector), all with the checker's own dimensions
    (checker.common.module.DOC_MODULE; the dump's module record is never read here);
  * per planned link, on body ia + 1 (the rotor of the module its pad sits on): the rotor side
    (pad as annular pieces round the bore, cut by the pad chord when it has an outline; the
    fused top; the link stop; the four rotor M3 heads), the swept ribbon (checker.common.ribbon,
    starting where its centre line leaves the bore), the landing plate (outline simplified to
    OUTLINE_TOL_MM less the actuator opening, convex pieces) and the three insert M3 heads under
    the plate;
  * the end link (gen-v2 on), when planned and on a rotor: the rotor side of a link plus its
    mount block (the dumped convex pieces over the mount's z range).
A link is placed by MEASURED geometry, not by its labels a / b (`locate`): its pad on the
module whose frame its frame_a coincides with (a frame_a that is no proper rotation places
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
module). Collision queries: `pair_hits` (parts of two bodies), `collides` (any pair of bodies at
a configuration in degrees), `envelope_hits` (a probe solid against every part).

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): class `Model` (with its methods
locate, opening_quad, _build, _rotor_side, _end_link, link_module, _label_index, body_T,
pair_hits, _part_hit), function `envelope_hits`, and `Workspace.collides` as `collides`.
Added (not in scorer-3): `points`, `add_part` (planted-fault tests add a part, as the scorer's
tests did by hand) and `LOCATE_TOL_MM` / `PLATE_AXIS_TOL_DEG` naming the two placement
tolerances (scorer-3 used its rule 1 constant CONNECT_TOL_MM = 1e-3 and an inline 1 deg).
EXO-653: `axis_sign`, `placement`, `frame_problems`, `mod_names`, `module_parts`,
`placement_of`, `without_frame_a`, `label_module`, `is_exempt` (exempt pairs by part identity;
part names are unique, the end link's included); a frame_a must be a proper rotation to place
a pad; no label fallback; the plate and pad outlines and the mount pieces come from
checker.common.boundary, the one boundary the rules measure.
"""
import math

from .boundary import mount_pieces, outline_polygon
from .collision import Prim, Placed, gjk, prims_overlap
from .geometry2d import clip_halfplane, convex_pieces, ensure_ccw, simplify_ring
from .kinematics import body_transforms
from .module import DOC_BORE_R, DOC_MODULE, DOC_RECESS_R, M3_HEAD_H, M3_HEAD_R
from .proxies import (OUTLINE_TOL_MM, Part, annulus_pieces, face_point, plate_pieces,
                      sector_pieces)
from .ribbon import bore_skip, ribbon_pieces
from .stops import has_numbers
from .transforms import col, dot, frame_of, mul, norm, sub, xf
from .validate import finite, frame_problem, plan_problems

LOCATE_TOL_MM = 1e-3          # a link's frame_a (plate origin) within this of a module's frame
                              # origin places its pad (plate) on that module
PLATE_AXIS_TOL_DEG = 1.0      # ... with the plate normal within this of the module axis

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

    def locate(self, L):
        """(module index of the pad, module index of the plate), each None when the link's
        geometry does not sit on a module. Measured; the labels a and b are not read.
        Source: score_arm.Model.locate."""
        ia = ib = None
        fa = L.get('frame_a')
        if fa and frame_problem(fa) is None:
            R = tuple(tuple(float(v) for v in r) for r in fa['R'])
            tt = tuple(float(v) for v in fa['t'])
            for i, F in enumerate(self.frames):
                if norm(sub(tt, F[1])) <= LOCATE_TOL_MM and all(
                        dot(col(R, k), col(F[0], k)) >= 1.0 - 1e-9 for k in range(3)):
                    ia = i
                    break
        P = L.get('plate')
        if P and P.get('R') is not None and P.get('origin') is not None:
            PR = tuple(tuple(float(v) for v in r) for r in P['R'])
            PO = tuple(float(v) for v in P['origin'])
            for j, F in enumerate(self.frames):
                if norm(sub(PO, F[1])) <= LOCATE_TOL_MM and \
                        dot(col(PR, 2), col(F[0], 2)) >= math.cos(math.radians(
                            PLATE_AXIS_TOL_DEG)):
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
        js = M['joint_stop']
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
            mid = (js['lo_deg'] + js['hi_deg']) / 2.0
            half = (js['hi_deg'] - js['lo_deg']) / 2.0
            self._add(Part('%s.joint_stop' % lab, body, [
                Prim('prism', pc, F[0], F[1]) for pc in
                sector_pieces(mid, half, js['r_in'], js['r_out'], js['z'][0], js['z'][1])],
                i, 'joint_stop'))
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
                if record is getattr(self, 'end_link', None):
                    self.end_link, self.end_attach = None, None
            name = record.get('name') if isinstance(record, dict) else None
            self.problems.append((name, '%s: %s' % (type(e).__name__, e)))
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
        FA = self.frames[ia]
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
        poly = ensure_ccw(simplify_ring(raw, OUTLINE_TOL_MM))
        pieces = None
        if FB is not None:
            zm = (P['z'][0] + P['z'][1]) / 2.0
            pieces, ok = plate_pieces(poly, self.opening_quad(FB, PR, PO, zm))
            if not ok:
                self.notes.append('%s: the opening could not be cut from the plate '
                                  'outline; plate kept solid' % name)
                pieces = None
        if pieces is None:
            pieces = convex_pieces(poly)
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
            clip_poly = ensure_ccw(simplify_ring(raw, OUTLINE_TOL_MM))
        pad = []
        for pc, z0, z1 in annulus_pieces(DOC_BORE_R, float(L['pad']['r']) + (
                0.5 if clip_poly else 0.0), pz0, pz1):
            if clip_poly:
                for k in range(len(clip_poly)):
                    a, b = clip_poly[k], clip_poly[(k + 1) % len(clip_poly)]
                    nx, ny = -(b[1] - a[1]), b[0] - a[0]
                    pc = clip_halfplane(pc, nx, ny, nx * a[0] + ny * a[1]) if pc else []
                if not pc:
                    continue
            pad.append(Prim('prism', (ensure_ccw(pc), z0, z1), FA[0], FA[1]))
        pp = self._add(Part('%s.pad' % name, body, pad, ia, 'pad'))
        if not clip_poly:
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
        ia, _ib = self.locate(dict(E, plate=None))
        self.placement[id(E)] = placement_state(E, ia)
        if ia is None:
            self.notes.append('%s is on no module rotor: not modelled' % E.get('name'))
            return
        self.end_link, self.end_attach = E, ia
        FA = self.frames[ia]
        name = self._unique_name(E.get('name') or 'end_link')
        first = len(self.parts)
        tops.setdefault(ia, []).append(self._rotor_side(name, ia, ia + 1, E, FA))
        mo = E.get('mount') or {}
        if mo.get('pieces_xy'):
            z0, z1 = min(mo['z']), max(mo['z'])
            self._add(Part('%s.mount' % name, ia + 1, [
                Prim('prism', (pc, z0, z1), FA[0], FA[1]) for pc in mount_pieces(mo)],
                ia, 'mount'))
        self.link_parts[id(E)] = self.parts[first:]

    def link_module(self, L):
        """The measured (pad module, plate module) of a link, or (None, None).
        Source: score_arm.Model.link_module."""
        return self.attach.get(id(L), (None, None))

    def _label_index(self, lab):
        """The FIRST module of this label (KeyError when none). Deprecated (EXO-653): a
        duplicated label picks another module; use module indices."""
        for i, m in enumerate(self.mods):
            if m['label'] == lab:
                return i
        raise KeyError(lab)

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

    def module_parts(self, i, roles=('stator', 'xl330', 'joint_stop')):
        """Module i's own parts (on its stator body i) of the given roles, found by module
        index and part role (never by a display label)."""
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


def collides(model, qd, skip_adjacent=False, hint=None):
    """Does the device collide with itself at qd (URDF degrees, one per module)? Every pair of
    bodies is tested (neighbouring bodies left out with `skip_adjacent`). `hint` is an optional
    caller-owned one-element list holding the body pair that collided last: it is tried first
    and updated, a speed-up only (the answer does not depend on it). Source:
    score_arm.Workspace.collides (its `_last_pair` attribute is the hint)."""
    Ts = model.body_T([math.radians(v) for v in qd])
    n = model.n
    pairs = [(i, j) for i in range(n + 1) for j in range(i + 1 + (1 if skip_adjacent else 0),
                                                          n + 1)]
    last = hint[0] if hint else None
    if last in pairs:                       # the pair that collided last, first
        pairs.remove(last)
        pairs.insert(0, last)
    for pr in pairs:
        if model.pair_hits(pr[0], pr[1], Ts, first_only=True):
            if hint is not None:
                if hint:
                    hint[0] = pr
                else:
                    hint.append(pr)
            return True
    return False


def envelope_hits(model, env, T_env, skip, Ts):
    """Names of the parts (not in `skip`) that a probe primitive `env`, moved by T_env, meets
    with the bodies at transforms Ts; each part's eroded primitives are tested against the
    probe as it is. Source: score_arm.envelope_hits."""
    out = []
    for part in model.parts:
        if part.name in skip:
            continue
        Tp = Ts[part.body]
        if norm(sub(xf(T_env, env.c), xf(Tp, part.c))) > env.r + part.r:
            continue
        for p in part.prims:
            if norm(sub(xf(T_env, env.c), xf(Tp, p.c))) > env.r + p.r:
                continue
            q = p.ero if p.ero is not None else p
            if gjk(Placed(env, T_env), Placed(q, Tp)):
                out.append(part.name)
                break
    return out
