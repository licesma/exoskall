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
    """(Manifold, status text, mesh volume) of a solid."""
    import manifold3d as mf
    V, T, bad = tessellate(shape, tol, ang)
    V, T = merge(V, T)
    m = mf.Manifold(mf.Mesh64(vert_properties=V, tri_verts=T.astype(np.uint64)))
    st = str(m.status()).split('.')[-1]
    if bad:
        st += ' (%d faces not triangulated)' % bad
    return m, st, m.volume()


def affine(M):
    R, t = M
    return [[R[0][0], R[0][1], R[0][2], t[0]], [R[1][0], R[1][1], R[1][2], t[1]],
            [R[2][0], R[2][1], R[2][2], t[2]]]


class MeshSet(object):
    """One closed mesh per part at q = 0, moved per pose."""

    def __init__(self, parts, tol=TOL, ang=ANG):
        self.parts = parts
        self.m, self.status, self.vol = [], [], []
        for p in parts:
            m, st, v = manifold_of(p.shape, tol, ang)
            self.m.append(m)
            self.status.append(st)
            self.vol.append(v)

    def posed(self, i, M):
        return self.m[i].transform(affine(M))

    def report(self):
        out = []
        for p, st, v in zip(self.parts, self.status, self.vol):
            bv = p.shape.volume
            out.append({'name': p.name, 'mesh_status': st, 'mesh_volume_mm3': v,
                        'brep_volume_mm3': bv, 'rel_diff': (v - bv) / bv if bv else None})
        return out
