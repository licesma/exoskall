"""Closed triangle meshes of the solids, for overlap volumes that do not depend on the B-rep
boolean.

Why: OpenCascade's boolean common returned 0 mm3 for link_23 against link_45 of the gen-v0
YAM at joint4 -25 deg, where a Monte Carlo point count gives 947 mm3 and Fusion measured
941.8 mm3 (EXO-519): two faces that are coplanar at q = 0 become coplanar to ~1e-6 after the
pose, and the B-rep boolean drops the overlap without an error. Manifold (manifold3d) is
robust on coplanar input by construction, so every interference number is taken from it and
the B-rep boolean is reported beside it as a cross-check.

The mesh is the kernel's own tessellation (BRepMesh, chord 0.01 mm, angle 0.05 rad),
vertices merged within 1e-5 mm so it is closed; each part's mesh volume is reported against
its B-rep volume.
"""
import numpy as np

TOL = 0.01
ANG = 0.05
MERGE = 1e-5


def tessellate(shape, tol=TOL, ang=ANG):
    """The kernel's triangulation of every face (BRepMesh), outward oriented. Returns
    (V, T, n_faces_without_triangles)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    w = shape.wrapped
    BRepMesh_IncrementalMesh(w, tol, False, ang, True)
    Vs, Ts, off, bad = [], [], 0, 0
    ex = TopExp_Explorer(w, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current()) if not hasattr(TopoDS, "Face_s") else TopoDS.Face_s(ex.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        ex.Next()
        for k in (2.0, 5.0, 20.0):
            if tri is not None:
                break
            BRepMesh_IncrementalMesh(f, tol * k, False, ang * k, True)
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            bad += 1
            continue
        tr = loc.Transformation()
        n = tri.NbNodes()
        V = np.empty((n, 3))
        for i in range(1, n + 1):
            q = tri.Node(i).Transformed(tr)
            V[i - 1] = (q.X(), q.Y(), q.Z())
        T = np.empty((tri.NbTriangles(), 3), dtype=np.int64)
        rev = f.Orientation() == TopAbs_REVERSED
        for k in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(k).Get()
            T[k - 1] = (a - 1, c - 1, b - 1) if rev else (a - 1, b - 1, c - 1)
        Vs.append(V)
        Ts.append(T + off)
        off += n
    if not Vs:
        return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64), bad
    return np.vstack(Vs), np.vstack(Ts), bad


def merge(V, T, tol=MERGE):
    """Weld vertices closer than tol (union-find over KD-tree pairs); drop degenerate triangles."""
    from scipy.spatial import cKDTree
    parent = np.arange(len(V))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for i, j in cKDTree(V).query_pairs(tol):
        ri, rj = find(i), find(j)
        if ri != rj:
            parent[max(ri, rj)] = min(ri, rj)
    roots = np.array([find(i) for i in range(len(V))])
    uniq, inv = np.unique(roots, return_inverse=True)
    V2 = V[uniq]
    T2 = inv[T]
    keep = (T2[:, 0] != T2[:, 1]) & (T2[:, 1] != T2[:, 2]) & (T2[:, 0] != T2[:, 2])
    return V2, T2[keep]


def manifold_of(shape, tol=TOL, ang=ANG):
    """(Manifold, status text, mesh volume) of a solid. Status 'NoError' is a closed
    two-manifold (manifold3d's own check); anything else is named."""
    import manifold3d as mf
    try:
        V, T, bad = tessellate(shape, tol, ang)
        if not len(T):
            return mf.Manifold(), 'Empty (no triangles)', 0.0
        V, T = merge(V, T)
        m = mf.Manifold(mf.Mesh64(vert_properties=V, tri_verts=T.astype(np.uint64)))
    except Exception as e:
        return mf.Manifold(), 'MeshError (%s: %s)' % (type(e).__name__, e), 0.0
    st = str(m.status()).split('.')[-1]
    if bad:
        st += ' (%d faces not triangulated)' % bad
    return m, st, m.volume()


def affine(M):
    R, t = M
    return [[R[0][0], R[0][1], R[0][2], t[0]], [R[1][0], R[1][1], R[1][2], t[1]],
            [R[2][0], R[2][1], R[2][2], t[2]]]


class MeshSet(object):
    """One closed mesh per part at q = 0, moved per pose. EXO-713: a mesh is USABLE only when
    manifold3d reads it as a closed two-manifold with every face triangulated, and its volume
    is within the bound of its B-rep volume: |mesh - B-rep| <= B-rep surface area x chord
    (every mesh point lies within one chord of the true surface). A part whose mesh is not
    usable makes its pairs NOT CHECKED."""

    def __init__(self, parts, tol=TOL, ang=ANG):
        self.parts = parts
        self.tol = tol
        self.m, self.status, self.vol, self.usable, self.bound, self.brep_vol = [], [], [], [], [], []
        for p in parts:
            m, st, v = manifold_of(p.shape, tol, ang)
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

    def posed(self, i, M):
        return self.m[i].transform(affine(M))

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
