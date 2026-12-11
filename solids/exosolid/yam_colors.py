"""The real I2RT YAM's colours for the MuJoCo scene (EXO-1099, to-do 121).

Source: MuJoCo Menagerie i2rt_yam (yam.xml, yam_linear_4310.xml; its preview images reproduce the
real robot, matching the photos): every visual is material 'black' (rgba 0.25 0.25 0.25) except the
shells of the upper arm and forearm, material 'white' (0.9 0.9 0.9). The linear 4310 gripper and its
fingers are black too. yam.urdf's own colours are Onshape's per-part random colours, not the robot's.

yam.urdf's link2 and link3 are each one mesh where Menagerie splits the white shell from the black
motor housings, so this module, run once, classifies each triangle of link2.stl and link3.stl by the
nearer Menagerie part (both models at joint zero, URDF base aligned to Menagerie's base by ICP;
residual median about 1 mm, Menagerie's meshes are decimated) and writes the white-face masks to
yam/yam_colors.npz, which mjscene reads (no Menagerie needed at run time):

    solids/.venv/bin/python -m exosolid.yam_colors [menagerie_i2rt_yam_dir]
"""
import os
import sys

import numpy as np

from . import dump as D

BLACK = [0.25, 0.25, 0.25, 1.0]
WHITE = [0.9, 0.9, 0.9, 1.0]
MASKS = os.path.join(D.REPO, 'yam', 'yam_colors.npz')
MENAGERIE = os.path.expanduser('~/rss_paper/figwork/gripper/downloads/menagerie/repo/i2rt_yam')
# URDF link: (Menagerie black meshes, Menagerie white meshes) on the same body
SPLIT = {'link2': (['model2__3', 'model2__4'], ['model2__5']),
         'link3': (['model2__6', 'model2__7', 'model2__9'], ['model2__8'])}


def stl(path):
    """Vertices and faces of an STL in file face order (vertices merged, faces not reordered)."""
    import trimesh
    m = trimesh.load(path, process=False)
    m.merge_vertices()
    return np.asarray(m.vertices, float), np.asarray(m.faces, np.int32)


def load_masks():
    with np.load(MASKS) as z:
        return {k: np.unpackbits(z[k])[:z[k + '_n']].astype(bool) for k in SPLIT}


def _world(m, d, g):
    import trimesh
    mid = m.geom_dataid[g]
    v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
    f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
    return trimesh.Trimesh(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g], f, process=False)


def classify(menagerie=MENAGERIE):
    import mujoco
    import trimesh
    from trimesh.proximity import closest_point
    from . import mjscene as S
    men = mujoco.MjModel.from_xml_path(os.path.join(menagerie, 'yam.xml'))
    dm = mujoco.MjData(men)
    mujoco.mj_kinematics(men, dm)
    mesh = lambda g: mujoco.mj_id2name(men, mujoco.mjtObj.mjOBJ_MESH, men.geom_dataid[g])
    mg = {mesh(g): _world(men, dm, g) for g in range(men.ngeom) if men.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH}
    spec = S.robot_spec()
    rob = spec.compile()
    dr = mujoco.MjData(rob)
    mujoco.mj_kinematics(rob, dr)
    base = [g for g in range(rob.ngeom) if rob.body(rob.geom_bodyid[g]).name == 'base'][0]
    T, _ = trimesh.registration.mesh_other(_world(rob, dr, base), mg['model2'], samples=4000, scale=False)
    out = {}
    for link, (blk, wht) in SPLIT.items():
        v, f = stl(os.path.join(S.ROBOT_MESHES, link + '.stl'))
        g = [g for g in spec.geoms if g.parent.name == link][0]     # URDF visual origin in the link frame
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.asarray(g.quat, float))
        b = rob.body(link).id
        w = (v @ R.reshape(3, 3).T + g.pos) @ dr.xmat[b].reshape(3, 3).T + dr.xpos[b]
        c = trimesh.transform_points(w[f].mean(axis=1), T)
        _, dw, _ = closest_point(trimesh.util.concatenate([mg[s] for s in wht]), c)
        _, db, _ = closest_point(trimesh.util.concatenate([mg[s] for s in blk]), c)
        out[link] = dw < db
        area = np.linalg.norm(np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1)
        print('%s: %d faces, white %.0f%% of the area, distance to Menagerie median %.2f mm, p95 %.2f mm'
              % (link, len(f), 100 * area[out[link]].sum() / area.sum(), 1e3 * np.median(np.minimum(dw, db)),
                 1e3 * np.percentile(np.minimum(dw, db), 95)))
    return out


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    masks = classify(*argv[:1])
    np.savez_compressed(MASKS, **{k: np.packbits(m) for k, m in masks.items()},
                        **{k + '_n': len(m) for k, m in masks.items()})
    print('wrote', MASKS)


if __name__ == '__main__':
    main()
