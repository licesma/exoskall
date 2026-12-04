"""The operator's cuff on a generated arm (EXO-1036): the existing cuff of the hand-made G1 arm
(parts/hand_candidates, EXO-434, EXO-437) placed on the end link of a plan dump, with the
interface it hangs on (01's ear) drawn on the end link's cylinder next to the gripper.

The cuff stays a mesh (the 3MF the project exported from Fusion, read by trimesh); nothing of
it is remodelled. Every number of the cuff and of
its hanging interface is MEASURED here on the meshes (trimesh rays and sections, shapely for the
opening), never typed in.

Frames
- C, the cuff frame (measured on 07 in the frame of `arm complete` v35, where 01 and 07 were
  exported together): origin the centre of the cuff's opening (largest inscribed circle of the
  opening seen along the cuff's axis) on the cuff's mid-plane; x the forearm axis, pointing to
  the hand side of the G1 arm (01's hand flange); y from the opening centre toward the two
  hanging holes; z = x cross y. C is the 01/07 frame moved, not turned.
- T, the tool frame: the end link's mount face frame of the dump (`end_link.mount.face_frame`,
  in world at q = 0), z out of the tool face; the real gripper's mesh is given in it (EXO-1026:
  identity on that face).
- The cuff is placed on the end link by `Placement`: `side_deg` (the direction from the tool
  axis to the cuff centre, in T, from +x toward +y), `behind_face_mm` (the cuff mid-plane behind
  the tool face; negative is in front), and the hanging holes' distance from the tool axis
  (`hole_r_mm`, default the least the print rules allow). The ear points at the tool axis:
  C's y is the inward radial, C's x is T's z (the hand toward the tool).
"""
import hashlib
import math
import os

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
HAND_DIR = os.path.join(REPO, 'parts', 'hand_candidates')
HANGER_3MF = '01_last_link_cuff_v12.3mf'
CUFF_3MF = {'07': '07_wrist_clamp_v12.3mf'}
# 07's bodies (EXO-437, EXO-438): two shell halves (side0), button, lock, leaf spring, hook
PIECE_NAMES = {'side0 Body1': 'shell half 1', 'side0 Body3': 'shell half 2', 'side0 Body4': 'button',
               'lock': 'lock', 'spring': 'leaf spring', 'Component107': 'hook'}

# the project's print rules (EXO-1036 brief) and the clearances used here
WALL_MM = 3.0                 # least wall
SCREW_RING_MM = 2.0           # material round a screw
CLEAR_MM = 1.0                # radial clearance to the gripper's collar and neck
STATOR_CLEAR_MM = 2.5         # radial clearance to the last module's stator
FUSE_MM = 0.5                 # how far the ear root reaches into the end link (printed as one)
M4_HOLE_D = 4.5               # measured on 01 (checked in measure())
M4_HEAD_CBORE = (8.0, 4.0)    # 01's counterbore, diameter x depth (EXO-438)
M4_NUT_AF = 7.2               # 01 has 6.80 AF, under an M4 nut's 7.0 (EXO-437): drawn 7.2 to take a nut
M4_NUT_DEPTH = 4.0


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for b in iter(lambda: fh.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def _load_3mf(path):
    import trimesh
    sc = trimesh.load(path)
    out = []
    for node in sc.graph.nodes_geometry:
        T, gname = sc.graph[node]
        g = sc.geometry[gname].copy()
        g.apply_transform(T)
        out.append((node, g))
    return out


def _hits(mesh, origin, direction):
    """Sorted distances along a ray where it crosses the mesh surface."""
    loc, _ri, _ti = mesh.ray.intersects_location([origin], [direction])
    if not len(loc):
        return []
    d = np.asarray(direction, float)
    return sorted(set(round(float(np.dot(p - np.asarray(origin, float), d)), 6) for p in loc))


def _circles(mesh, origin, normal, d_lo, d_hi):
    """Centres and diameters of the round loops of a plane section with d in [d_lo, d_hi]."""
    sec = mesh.section(plane_origin=origin, plane_normal=normal)
    out = []
    for lp in (sec.discrete if sec is not None else []):
        c = lp.mean(axis=0)
        r = np.linalg.norm(lp - c, axis=1)
        if r.max() - r.min() < 0.15 and d_lo <= 2.0 * r.mean() <= d_hi:
            out.append((c, 2.0 * r.mean()))
    return out


def _opening(meshes, x0, x1, n=41):
    """The cuff's opening seen along x: the largest hole of the union of every body's sections
    across the width (shapely). Returns (polygon, inscribed centre y, z, numbers)."""
    import shapely
    from shapely.geometry import Polygon, Point
    from shapely.ops import unary_union
    polys = []
    for x in np.linspace(x0 + 0.2, x1 - 0.2, n):
        for g in meshes:
            sec = g.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
            for lp in (sec.discrete if sec is not None else []):
                p = Polygon(lp[:, 1:3]).buffer(0)
                if p.area > 1.0:
                    polys.append(p)
    U = unary_union(polys)
    holes = sorted([Polygon(r) for g in getattr(U, 'geoms', [U]) for r in g.interiors], key=lambda p: -p.area)
    if not holes:
        raise ValueError('the cuff shows no closed opening along x')
    op = holes[0]
    mic = shapely.maximum_inscribed_circle(op, 0.01)
    cy, cz = mic.coords[0]
    r_in = Point(mic.coords[0]).distance(Point(mic.coords[1]))
    b = op.bounds
    return op, cy, cz, {'inscribed_d_mm': 2.0 * r_in, 'area_mm2': op.area, 'perimeter_mm': op.length,
                        'equal_area_d_mm': 2.0 * math.sqrt(op.area / math.pi),
                        'extent_y_mm': b[2] - b[0], 'extent_z_mm': b[3] - b[1]}


class Cuff(object):
    """The cuff and its hanging interface, measured. Lengths mm, in C unless named."""

    def __init__(self, version='07'):
        if version not in CUFF_3MF:
            raise ValueError('cuff version %r: only %s are wired (08 and 09 sit in other frames)'
                             % (version, sorted(CUFF_3MF)))
        self.version = version
        self.files = {'cuff': os.path.join(HAND_DIR, CUFF_3MF[version]), 'hanger': os.path.join(HAND_DIR, HANGER_3MF)}
        self.sha256 = dict((k, sha256(v)) for k, v in self.files.items())
        bodies = _load_3mf(self.files['cuff'])
        hanger = _load_3mf(self.files['hanger'])[0][1]
        self._measure(bodies, hanger)

    # ---- measurement ----
    def _measure(self, bodies, h):
        allv = np.vstack([g.vertices for _n, g in bodies])
        x0, x1 = float(allv[:, 0].min()), float(allv[:, 0].max())
        op, cy, cz, self.opening = _opening([g for _n, g in bodies], x0, x1)
        self.opening['as_drawn'] = 'the hook at the ratchet position the Fusion assembly holds'
        self.origin_src = np.array([0.5 * (x0 + x1), cy, cz])
        o = self.origin_src
        self.width = x1 - x0
        self.pieces = []
        for n, g in bodies:
            g = g.copy()
            g.apply_translation(-o)
            self.pieces.append((n, PIECE_NAMES.get(n, n), g))
        # the hanging holes: 01's ear, two O4.5 along x (measured in a prong)
        hx = _circles(h, [x0 + 5.0, 0, 0], [1, 0, 0], 4.2, 4.8)   # past the 4 mm counterbore
        if len(hx) != 2:
            raise ValueError('01: expected 2 hanging holes in the prong, found %d' % len(hx))
        hy = float(np.mean([c[0][1] for c in hx]))
        hz = sorted(float(c[0][2]) for c in hx)
        self.hole_d = float(np.mean([c[1] for c in hx]))
        zm = 0.5 * (hz[0] + hz[1])
        # prong faces along x, at the prong height between the holes' line and the prong end
        xs = [x0 - 5.0 + t for t in _hits(h, [x0 - 5.0, hy - 3.0, zm], [1, 0, 0])]
        if len(xs) < 4:
            raise ValueError('01: the ear shows %d faces along x (4 expected)' % len(xs))
        xs = xs[:4]
        y_far = hy - 30.0
        y_end = y_far + _hits(h, [xs[0] + 1.0, y_far, zm], [0, 1, 0])[0]
        y_slot = y_far + _hits(h, [0.5 * (xs[1] + xs[2]), y_far, zm], [0, 1, 0])[0]
        zz = [hz[0] - 30.0 + t for t in _hits(h, [xs[0] + 1.0, hy - 3.0, hz[0] - 30.0], [0, 0, 1])]
        self.ear = {'x_faces': [x - o[0] for x in xs], 'prong_t': xs[1] - xs[0], 'slot_w': xs[2] - xs[1],
                    'y_end': y_end - o[1], 'y_slot': y_slot - o[1], 'z_lo': zz[0] - o[2], 'z_hi': zz[-1] - o[2],
                    'holes_yz': [(hy - o[1], z - o[2]) for z in hz], 'hole_d': self.hole_d,
                    'hole_spacing': hz[1] - hz[0]}
        # 01's J7 plate (the other way to carry the cuff: 01 bolted on an adapter)
        zs = sorted(set(round(float(v), 3) for v in h.vertices[:, 2]))
        plate = None
        for z in np.arange(min(zs) + 0.5, max(zs), 0.5):
            pc = _circles(h, [0, 0, z], [0, 0, 1], 3.0, 3.4)
            if len(pc) == 4:
                c = np.mean([p[0] for p in pc], axis=0)
                rr = float(np.mean([np.linalg.norm(p[0][:2] - c[:2]) for p in pc]))
                below = _hits(h, [c[0], c[1], z - 40.0], [0, 0, 1])
                top = _hits(h, [c[0], c[1], z + 40.0], [0, 0, -1])
                plate = {'axis_xy': (c[0] - o[0], c[1] - o[1]), 'bolt_r': rr,
                         'bottom_z': z - 40.0 + below[0] - o[2] if below else None,
                         'top_z': z + 40.0 - top[0] - o[2] if top else None}
                break
        self.plate = plate
        self._check()

    def _check(self):
        e = self.ear
        want = [('slot', e['slot_w'], 28.0, 0.05), ('prong', e['prong_t'], 6.0, 0.05),
                ('hole spacing', e['hole_spacing'], 20.2, 0.1), ('hole d', e['hole_d'], 4.5, 0.1),
                ('width', self.width, 40.0, 0.05)]
        bad = ['%s %.3f (EXO-438 %.2f)' % (n, v, w) for n, v, w, tol in want if abs(v - w) > tol]
        if bad:
            raise ValueError('the measured cuff interface is not the documented one: %s' % '; '.join(bad))

    def screw_holes(self):
        """The cuff's own M4 holes (C y, z), measured in a shell half: every O4.5 along x except
        the two hanging holes and a hole another body fills (the lock's integral pivot pin);
        the head side is the face whose section shows the O8 counterbore."""
        sh = dict((lab, g) for _n, lab, g in self.pieces)
        out, hang = [], self.ear['holes_yz']
        g = sh['shell half 2']
        for c, _dd in _circles(g, [0.25 * self.width, 0, 0], [1, 0, 0], 4.2, 4.8):
            if any(math.hypot(c[1] - y, c[2] - z) < 1.0 for y, z in hang):
                continue
            if any(o.contains([c])[0] for lab, o in sh.items() if lab != 'shell half 2'):
                continue
            out.append((float(c[1]), float(c[2])))
        cb = [c for c, _dd in _circles(g, [0.45 * self.width, 0, 0], [1, 0, 0], 7.5, 8.5)]
        head_plus_x = all(any(math.hypot(c[1] - y, c[2] - z) < 1.0 for c in cb) for y, z in out)
        return sorted(out), head_plus_x

    # ---- opening the cuff the way it opens ----
    def hinge_yz(self):
        """The hook's hinge pin: the cuff's own M4 hole farthest from the hanging holes."""
        return min(self.screw_holes()[0], key=lambda h: h[0])

    def hook_turn(self, open_deg):
        """4x4 in C: the hook turned `open_deg` about its hinge pin (C x through the hinge hole);
        positive opens (measured: the opening grows). The shells carry the hanging holes and stay;
        the lock, button and spring sit in the shells and stay."""
        import trimesh
        y, z = self.hinge_yz()
        return trimesh.transformations.rotation_matrix(math.radians(open_deg), [1, 0, 0], [0, y, z])

    def posed_pieces(self, open_deg=0.0):
        out = []
        for n, lab, g in self.pieces:
            if lab == 'hook' and open_deg:
                g = g.copy()
                g.apply_transform(self.hook_turn(open_deg))
            out.append((n, lab, g))
        return out

    def opening_at(self, open_deg):
        x0, x1 = -0.5 * self.width, 0.5 * self.width
        return _opening([g for _n, _l, g in self.posed_pieces(open_deg)], x0, x1)[3]

    def ratchet_pitch(self, step=0.25, upto=8.0):
        """The hook's ratchet pitch (deg): the first turn past 1 deg where the hook meets the lock
        as it does as drawn (manifold3d overlap within 1 percent), i.e. the pawl in the next tooth."""
        import manifold3d as mf

        def man(g):
            m = mf.Mesh64(vert_properties=np.ascontiguousarray(g.vertices, float),
                          tri_verts=np.asarray(g.faces, np.uint64), tolerance=1e-5)
            m.merge()
            return mf.Manifold(m)
        pc = dict((lab, g) for _n, lab, g in self.pieces)
        lock = man(pc['lock'])
        rest = (man(pc['hook']) ^ lock).volume()
        for a in np.arange(1.0 + step, upto + 1e-9, step):
            g = pc['hook'].copy()
            g.apply_transform(self.hook_turn(a))
            if abs((man(g) ^ lock).volume() - rest) <= 0.01 * rest:
                return float(a), rest
        return None, rest

    # ---- what the cuff needs from the ear ----
    def hole_y(self):
        return float(np.mean([y for y, _z in self.ear['holes_yz']]))

    def inward_reach(self):
        """How far toward the link (C y, beyond the holes' line) any cuff body reaches: the
        button sits past the slot bottom (01 has a recess there)."""
        return max(float(g.vertices[:, 1].max()) for _n, _l, g in self.pieces) - self.hole_y()

    def summary(self):
        e = self.ear
        return {'version': self.version, 'files': dict((k, os.path.relpath(v, REPO)) for k, v in self.files.items()),
                'sha256': self.sha256, 'frame_C_origin_in_source_mm': self.origin_src.tolist(),
                'frame_C_axes': 'the source axes (moved, not turned): x forearm axis toward the G1 hand, y toward '
                                'the hanging holes',
                'width_mm': self.width, 'opening': self.opening,
                'hanging_holes': {'d_mm': e['hole_d'], 'spacing_mm': e['hole_spacing'],
                                  'yz_in_C_mm': [list(p) for p in e['holes_yz']],
                                  'axis': 'along the forearm axis (C x)'},
                'ear_of_01': {'prong_t_mm': e['prong_t'], 'slot_w_mm': e['slot_w'], 'prong_end_y_mm': e['y_end'],
                              'slot_bottom_y_mm': e['y_slot'], 'prong_z_mm': [e['z_lo'], e['z_hi']]},
                'button_reach_past_holes_mm': self.inward_reach(),
                'plate_of_01': self.plate,
                'pieces': [{'body': n, 'name': lab, 'triangles': int(len(g.faces)), 'volume_mm3': float(g.volume),
                            'closed': bool(g.is_watertight)} for n, lab, g in self.pieces]}


# ---------------- placement on the end link ----------------

def frame_T(d):
    """The tool frame T in world at q = 0 (R columns, t mm): the dump's end link mount face frame."""
    ff = d['end_link']['mount']['face_frame']
    return np.array(ff['R'], float), np.array(ff['t'], float)


def frame_a(d):
    fa = d['end_link']['frame_a']
    return np.array(fa['R'], float), np.array(fa['t'], float)


def end_geometry(d):
    """The end link and its neighbours as seen from T (radii about T's z, z in T): what the ear
    must clear. From the dump: the end link's pad and mount block (module a frame, z from the rotor
    face), the last module's stator; from EXO-1026/1028: the gripper's collar and neck."""
    E = d['end_link']
    Ra, ta = frame_a(d)
    RT, tT = frame_T(d)
    za_in_T = float(RT.T.dot(ta - tT)[2])            # module a's z = 0 in T's z
    mod = d['module']
    out_r = max(math.hypot(*p) for p in E['mount']['outline_xy'])
    return {'end_link_r': max(E['pad']['r'], out_r), 'band_T': [za_in_T + E['pad']['z'][0], za_in_T + E['mount']['z'][1]],
            'mount_z_T': [za_in_T + E['mount']['z'][0], za_in_T + E['mount']['z'][1]],
            'stator_r': mod['stator_r'], 'stator_T': [za_in_T + mod['module_profile'][0][0], za_in_T + mod['joint_stop']['z'][1]],
            'za_in_T': za_in_T, 'channels': E['mount'].get('channels') or [], 'outline_xy': E['mount']['outline_xy']}


# the real gripper (EXO-1026, EXO-1028): collar and neck r 28.5 from T z -10.5 to the housing at 45
GRIPPER_NECK_R = 28.5
GRIPPER_COLLAR_Z0 = -10.5


class Placement(object):
    """Where one cuff sits. `side_deg`: direction from the tool axis to the cuff centre in T
    (0 = T +x, across the jaws; 90 = T +y); `behind_face_mm`: the cuff mid-plane behind the tool
    face; `hole_r_mm`: the hanging holes' radial coordinate (None: the least the rules allow)."""

    def __init__(self, side_deg=0.0, behind_face_mm=0.0, hole_r_mm=None, name='cuff'):
        self.side_deg, self.behind_face_mm, self.hole_r_mm, self.name = side_deg, behind_face_mm, hole_r_mm, name

    def as_dict(self):
        return {'name': self.name, 'side_deg': self.side_deg, 'behind_face_mm': self.behind_face_mm,
                'hole_r_mm': self.hole_r_mm}


def least_hole_r(cuff):
    """The least radial coordinate of the hanging holes: where the ear reaches past the end link
    (over the gripper collar and the stator) its base must keep CLEAR_MM off the collar (r 28.5)
    and still be WALL_MM thick under the slot bottom."""
    slot_depth = cuff.ear['y_slot'] - cuff.hole_y()          # slot bottom beyond the holes' line
    return GRIPPER_NECK_R + CLEAR_MM + WALL_MM + slot_depth


def T_from_C(cuff, pl):
    """(R, t) of C in T."""
    hr = pl.hole_r_mm if pl.hole_r_mm is not None else least_hole_r(cuff)
    a = math.radians(pl.side_deg)
    u = np.array([math.cos(a), math.sin(a), 0.0])
    x = np.array([0.0, 0.0, 1.0])
    y = -u
    z = np.cross(x, y)
    R = np.column_stack([x, y, z])
    t = (hr + cuff.hole_y()) * u - pl.behind_face_mm * x
    return R, t


def compose(F, G2):
    return F[0].dot(G2[0]), F[0].dot(G2[1]) + F[1]


def world_from_C(d, cuff, pl):
    return compose(frame_T(d), T_from_C(cuff, pl))


def cuff_centre_distances(cuff, pl):
    R, t = T_from_C(cuff, pl)
    return {'radial_from_tool_axis_mm': float(math.hypot(t[0], t[1])), 'behind_tool_face_mm': float(-t[2]),
            'from_tool_face_centre_mm': float(np.linalg.norm(t))}


def adapter_01_distance(cuff, adapter_t_mm=8.0, end_r=26.0):
    """The other way (not drawn): 01's J7 plate bolted on an adapter on the end link's cylinder.
    The forearm axis is along T z only if the plate's normal is radial; the cuff centre then lies
    `plate offset` across, so its distance from the tool axis is at least
    hypot(adapter face radius - cuff below plate, plate axis to cuff centre)."""
    p = cuff.plate
    lateral = math.hypot(*p['axis_xy'])
    below = p['bottom_z']                        # the cuff centre lies this far past the bolting face, toward the adapter
    face_r = end_r + adapter_t_mm
    return {'adapter_face_r_mm': face_r, 'plate_axis_to_cuff_centre_mm': lateral, 'cuff_centre_below_plate_face_mm': below,
            'radial_from_tool_axis_mm': math.hypot(face_r - below, lateral),
            'rule': 'the adapter carries 4 M3 heat-set inserts (bore 4.0, 5.7 long) under 01\'s r 11 holes: at least '
                    '%.0f mm over the end link radius %.1f; 01\'s hand flange arm (46.5 mm from the plate axis along the '
                    'forearm) must also clear the gripper housing or the last module' % (adapter_t_mm, end_r)}


# ---------------- the drawn ear ----------------

def _along_x(s, y, z):
    """A solid made along local z (axis through the origin) laid along C x through (y, z)."""
    from . import geom as G
    R = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])   # local x->C y, y->C z, z->C x
    return G.place(s, (R, np.array([0.0, y, z])))


def ear_solid(d, cuff, placements):
    """The hanging interface drawn on the end link, in world at q = 0, for one cuff or for a row
    of cuffs on one side (same side_deg and hole_r_mm, different behind_face_mm): per cuff 01's
    ear (two prongs of the measured thickness round the measured slot, the two M4 holes, a head
    counterbore on the elbow-side prong, a nut pocket on the hand-side prong, room for the
    button), joined by a base below the slot bottoms; the base reaches the end link's cylinder
    only where the gripper's collar leaves it free and keeps CLEAR_MM off the collar and neck and
    STATOR_CLEAR_MM off the last stator elsewhere. The end link's screw channels stay open."""
    from build123d import Axis
    from . import geom as G
    e = cuff.ear
    geo = end_geometry(d)
    xa, xb = e['x_faces'][0], e['x_faces'][3]
    s0, s1 = e['x_faces'][1], e['x_faces'][2]
    pls = sorted(placements, key=lambda p: p.behind_face_mm)
    if len(set((p.side_deg, p.hole_r_mm) for p in pls)) != 1:
        raise ValueError('a row of cuffs shares one side and one hole radius')
    blocks, cuts = [], []
    for k, pl in enumerate(pls):
        F = T_from_C(cuff, pl)
        axis_y = float(np.linalg.norm(F[1][:2]))     # the tool axis's C y (on the radial plane)
        blocks.append(G.place(G.box(xa, xb, e['y_end'], axis_y, e['z_lo'], e['z_hi']), F))
        if k + 1 < len(pls):                         # the base on to the next cuff toward the elbow
            gap = pls[k + 1].behind_face_mm - pl.behind_face_mm
            blocks.append(G.place(G.box(xa - gap + (xb - xa), xa + 0.01, e['y_slot'], axis_y, e['z_lo'], e['z_hi']), F))
        c = [G.box(s0, s1, e['y_end'] - 1.0, e['y_slot'], e['z_lo'] - 1.0, e['z_hi'] + 1.0)]
        for (y, z) in e['holes_yz']:
            c.append(_along_x(G.cylinder(0.5 * e['hole_d'], xa - 1.0, xb + 1.0), y, z))
            c.append(_along_x(G.cylinder(0.5 * M4_HEAD_CBORE[0], xa - 1.0, xa + M4_HEAD_CBORE[1]), y, z))
            hexagon = [(M4_NUT_AF / math.sqrt(3.0) * math.cos(math.radians(30 + 60 * i)),
                        M4_NUT_AF / math.sqrt(3.0) * math.sin(math.radians(30 + 60 * i))) for i in range(6)]
            c.append(_along_x(G.polygon_prism(hexagon, xb - M4_NUT_DEPTH, xb + 1.0), y, z))
        for _n, lab, g in cuff.pieces:              # the button passes the slot bottom (01 has a recess)
            lo, hi = g.bounds
            if lab == 'button' and hi[1] > e['y_slot'] - 0.01:
                c.append(G.box(lo[0] - 0.5, hi[0] + 0.5, lo[1] - 0.5, hi[1] + 0.5, lo[2] - 0.5, hi[2] + 0.5))
        cuts += [G.place(x, F) for x in c]
    ear_T = G.cut_all(G.fuse_all(blocks), cuts)
    # T-frame cuts: the end link's own cylinder (the root reaches FUSE_MM into it), the collar and
    # neck in front of the free band, the stator behind it
    b0, b1 = geo['band_T'][0], GRIPPER_COLLAR_Z0 - 0.5
    tcuts = [G.cylinder(geo['end_link_r'] - FUSE_MM, -600.0, 600.0),
             G.cylinder(GRIPPER_NECK_R + CLEAR_MM, b1, 600.0),
             G.cylinder(geo['stator_r'] + STATOR_CLEAR_MM, -600.0, b0)]
    Ra, ta = frame_a(d)
    RT, tT = frame_T(d)
    Ta = (RT.T.dot(Ra), RT.T.dot(ta - tT))
    mz = d['end_link']['mount']['z']
    for ch in geo['channels']:                       # the L-key windows to the rotor screws stay open
        tcuts.append(G.place(G.box(7.0, 600.0, -3.7, 3.7, mz[0], mz[1] + 1.0).rotate(Axis.Z, float(ch['screw_deg'])), Ta))
    ear_T = G.cut_all(ear_T, tcuts)
    return G.place(G.single_solid(ear_T), frame_T(d))


def cuff_pieces_world(d, cuff, pl, open_deg=0.0):
    """[(body name, label, V world mm at q = 0, T)] of the cuff's bodies at this placement, the
    hook turned `open_deg` about its hinge."""
    R, t = world_from_C(d, cuff, pl)
    return [(n, lab, g.vertices.dot(R.T) + t, np.asarray(g.faces)) for n, lab, g in cuff.posed_pieces(open_deg)]
