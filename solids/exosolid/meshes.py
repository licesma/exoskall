"""Closed triangle meshes of the solids, one per part, in its body's frame (EXO-633, EXO-816).
They are the URDF package's meshes (export.py) and what the clash volumes (clash.py) and the
stop brackets are measured on, by manifold3d.

The mesh is build123d's `Shape.tessellate` (OpenCascade BRepMesh), at an ABSOLUTE chord of TOL mm
and an angle of ANG rad on every face (build123d's own `mesh` asks BRepMesh for a chord relative to
each edge's size, so the triangulation is made first with the absolute chord, and build123d reads
it: `tessellate` is called with a tolerance that only asks that every face has triangles), welded by manifold3d (`Mesh64.merge` within MERGE mm); manifold3d's status says whether it is
a closed two-manifold. A part is USABLE when that status is NoError and its mesh volume is within
area x chord of its B-rep volume; otherwise its pairs are NOT CHECKED. EXO-876: the own face walk
(re-meshing a face at 2, 5, 20 times the chord) is retired: it gave the same arrays bit for bit
(70 of 70 parts of gen-v3 YAM), and a face without triangles now makes that part's mesh not usable
(MeshError) instead of being re-meshed coarser: no chord other than TOL is ever used.
"""
import numpy as np

TOL = 0.01
ANG = 0.05
MERGE = 1e-5
REUSE_MM = 1e9              # build123d reuses any triangulation finer than this (all of them)


def tessellate(shape, tol=TOL, ang=ANG):
    """(V, T) of the solid: build123d's tessellation of the BRepMesh triangulation at an absolute
    chord `tol` mm and angle `ang` rad. Raises when a face has no triangles (the part's mesh is
    then not usable)."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepTools import BRepTools
    BRepMesh_IncrementalMesh(shape.wrapped, tol, False, ang, True)
    # build123d re-meshes (with a RELATIVE chord) when its check of the existing triangulation fails;
    # the check at REUSE_MM only asks that every face has triangles, so it reads the one just made
    # (a sphere's absolute triangulation fails the check at 0.01 and would be re-meshed coarser)
    if not BRepTools.Triangulation_s(shape.wrapped, REUSE_MM):
        raise ValueError('a face has no triangles at chord %g mm' % tol)
    v, t = shape.tessellate(REUSE_MM, ang)
    return np.array([tuple(p) for p in v], float).reshape(-1, 3), np.array(t, np.int64).reshape(-1, 3)


def manifold_of(shape, tol=TOL, ang=ANG, frame=None, raw=None):
    """(Manifold, status text, mesh volume) of a solid, its vertices expressed in `frame`
    (R, t mm: a body frame at q = 0; None: world). Status 'NoError' is manifold3d's own
    closed two-manifold; anything else is named. `raw`, a list, receives the unwelded
    (V, T) in that frame (what a viewer can still draw when the mesh is not closed)."""
    import manifold3d as mf
    try:
        V, T = tessellate(shape, tol, ang)
        if frame is not None:
            R, t = np.asarray(frame[0], float), np.asarray(frame[1], float)
            V = (V - t) @ R                       # R^T (v - t), row by row
        if raw is not None:
            raw.append((V, T))
        if not len(T):
            return mf.Manifold(), 'Empty (no triangles)', 0.0
        mesh = mf.Mesh64(vert_properties=np.ascontiguousarray(V), tri_verts=T.astype(np.uint64), tolerance=MERGE)
        mesh.merge()
        m = mf.Manifold(mesh)
    except Exception as e:
        return mf.Manifold(), 'MeshError (%s: %s)' % (type(e).__name__, e), 0.0
    return m, str(m.status()).split('.')[-1], m.volume()


def affine(M):
    R, t = M
    return [[float(R[0][0]), float(R[0][1]), float(R[0][2]), float(t[0])],
            [float(R[1][0]), float(R[1][1]), float(R[1][2]), float(t[1])],
            [float(R[2][0]), float(R[2][1]), float(R[2][2]), float(t[2])]]


class MeshSet(object):
    """One closed mesh per part, in its body's frame (`rest[body]`, the body frames at q = 0).
    `posed(i, P)` places part i's mesh by its body's placement P at a pose."""

    def __init__(self, parts, rest, tol=TOL, ang=ANG):
        self.parts = parts
        self.tol, self.ang = tol, ang
        self.m, self.status, self.vol, self.usable, self.bound, self.brep_vol = [], [], [], [], [], []
        self.raw = []
        for p in parts:
            raw = []
            m, st, v = manifold_of(p.shape, tol, ang, rest[p.body], raw)
            self.raw.append(raw[0] if raw else (np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64)))
            try:
                bv, area = p.shape.volume, p.shape.area
            except Exception:
                bv, area = None, None
            bound = area * tol if area else None
            ok = (st == 'NoError' and v > 0 and bv is not None and bound is not None
                  and abs(v - bv) <= bound)
            if st == 'NoError' and not ok:
                st = 'NoError, but mesh volume %.6g is off the B-rep volume %s by more than area x chord %s' % (
                    v, '%.6g' % bv if bv is not None else '?', '%.4g' % bound if bound else '?')
            self.m.append(m)
            self.status.append(st)
            self.vol.append(v)
            self.usable.append(ok)
            self.bound.append(bound)
            self.brep_vol.append(bv)

    def posed(self, i, P):
        return self.m[i].transform(affine(P))

    def arrays(self, i):
        """(V mm, T) of part i's mesh in its body frame: the welded manifold when usable, else
        the kernel's triangles as they came (a viewer still draws them)."""
        if not self.usable[i]:
            return self.raw[i]
        mesh = self.m[i].to_mesh64()
        return np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts, dtype=np.int64)

    def report(self):
        out = []
        for p, st, v, bv, bd, ok in zip(self.parts, self.status, self.vol, self.brep_vol, self.bound, self.usable):
            out.append({'name': p.name, 'mesh_status': st, 'usable': ok, 'mesh_volume_mm3': v,
                        'brep_volume_mm3': bv, 'abs_diff_mm3': (v - bv) if bv is not None else None,
                        'bound_area_x_chord_mm3': bd,
                        'rel_diff': (v - bv) / bv if bv else None})
        return out

    def summary(self):
        rows = self.report()
        within = [r for r in rows if r['usable']]
        worst = max((abs(r['abs_diff_mm3']) / r['bound_area_x_chord_mm3'] for r in rows
                     if r['abs_diff_mm3'] is not None and r['bound_area_x_chord_mm3']), default=None)
        return {'parts': len(rows), 'usable': len(within),
                'not_usable': [(r['name'], r['mesh_status']) for r in rows if not r['usable']],
                'bound': '|mesh - B-rep volume| <= B-rep surface area x chord (%.3g mm)' % self.tol,
                'worst_diff_over_bound': worst,
                'worst_rel_diff': max((abs(r['rel_diff']) for r in rows if r['rel_diff'] is not None), default=None)}
