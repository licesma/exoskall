"""The YAM exoskeleton (gen-v5, c114b62) beside the I2RT YAM in MuJoCo, the robot following the exo's
joint angles (EXO-1097, to-do 119; exo leads since EXO-1101), both carrying the YAM's own gripper (EXO-1098, to-do 120).

    solids/.venv/bin/mjpython -m exosolid.mjscene [--manual] [--exo <urdf>]
    solids/.venv/bin/python -m exosolid.mjscene --record out.mp4 | --check

On macOS the passive viewer needs mjpython (it is in the venv). EXO-1101: as in reality, the exo leads and the
robot follows. By default the exo (kinematic) plays a teleop-like loop (DEMO_KEYS) inside its own windows and the
robot's position actuators target the exo's angles of FOLLOW_DELAY s ago, so the robot follows through its own
dynamics; the arms stand DEMO_GAP apart. --manual: the viewer's Control panel sliders (one per joint, plus
'gripper') stand for the hand on the exo; the exo takes them at once, the robot follows; the arms stand EXO_GAP
apart, safe for any pose. --record renders one loop (1920x1080, 30 fps, H.264) from the 'both' camera; --check
prints the lag, the tracking error and the least gaps of the loop. Exo joint i is robot joint i (same name,
radians, no sign flip: device_fk_vs_robot PASS in the build log); the fingers are the same joint on both.

Robot: yam/yam.urdf with the meshes of checker/common/robot_models/yam and, for the gripper link
and its fingers, yam/assets (gripper.stl, tip_left.stl, tip_right.stl: I2RT's own meshes, the ones
yam.urdf names, byte for byte from github.com/i2rt-robotics/i2rt efd1e43
i2rt/robot_models/arm/yam/v1/assets, MIT, licence in yam/assets/LICENSE). The fingers' prismatic
joint7 and joint8 are coupled by an equality (joint8 = joint7, as I2RT's linear gripper moves both;
0 closed, -0.04695 m fully open) and driven by one position actuator. Exo: the light stand-in URDF
package of the c114b62 build (read only), no cuff. The same gripper (the URDF's gripper, tip_left,
tip_right and joint7, joint8, attached with MjSpec) sits on exo_A6 at the tool face, with
T_EXO_A6_FROM_GRIPPER (EXO-1026: face_from_gripper is identity). Contacts are off for the whole
model; the exo is kinematic (qpos written every step; its masses are MuJoCo's from the meshes, used
for nothing). The robot runs dynamically with gravity compensation.

PLACEHOLDER BASE: a column on a square plate under exo_base, primitives only, sized by eye from the
photos of the printed device (~/Downloads/yam_v3.png, yam_exo.png). It is NOT a designed part
(EXO-1095: none exists). The column top meets the A1 stator underside; the XL330 below the stator
is left inside the solid column (visual overlap accepted, the column is not hollow).

COLOURS (EXO-1099): the robot and both grippers in the real YAM's colours, Menagerie i2rt_yam's black and
white (exosolid.yam_colors, white shells of link2 and link3 from yam/yam_colors.npz); the exo stays green.

STAGE (EXO-1100): both stand on a grey desk 0.75 m high over a dark floor with a light 1 m grid, soft
lighting, a three-quarter free camera and named cameras 'both', 'robot', 'exo' (see stage()).

MuJoCo does the URDF reading, the model merge (MjSpec attach), the kinematics and the viewer; ours
is the layout, the placeholder base and the demo trajectory.
"""
import argparse
import os
import time
import xml.etree.ElementTree as ET

import numpy as np

from . import dump as D

ROBOT_URDF = os.path.join(D.REPO, 'yam', 'yam.urdf')
ROBOT_MESHES = os.path.join(D.REPO, 'checker', 'common', 'robot_models', 'yam')
EXO_URDF = os.path.expanduser('~/rss_paper/figwork/shared/yam_c114b62/standin/gen-v5__yam_urdf/gen-v5__yam.urdf')
JOINTS = ['joint%d' % i for i in range(1, 7)]
EXO_BODIES = ['exo_A%d' % i for i in range(1, 7)]       # exo_Ai rides robot joint i
ROBOT_BODIES = ['link1', 'link2', 'link3', 'link4', 'link5', 'gripper']
GRIPPER_MESHES = os.path.join(D.REPO, 'yam', 'assets')
GRIPPER_LINKS = ['gripper', 'tip_left', 'tip_right']
FINGERS = ['joint7', 'joint8']
EXO_TOOL = 'tool/'      # name prefix of the exo's gripper inside the exo (exo/tool/gripper, exo/tool/joint7)
FINGER_OPEN = -0.04695  # joint7, joint8 lower limit (URDF): fully open; 0 is closed
# exo_A6 frame to the URDF gripper frame (m), the coordinator's measured attachment of the figure work
# (~/rss_paper/figwork/gripper/yam/verification.json, coordinator_built_cad.T_exo_A6_mm_from_gripper_mm,
# mm there): the tool face of the c114b62 end link is the robot's gripper frame at joint zero.
T_EXO_A6_FROM_GRIPPER = np.array([
    [7.3463907121807025e-06, 3.673244091348019e-06, 0.9999999999662689, 0.025200195311650063],
    [-0.9999999999589323, -5.30715267866035e-06, 7.346410206594023e-06, 1.851309720533004e-07],
    [5.307179663639216e-06, -0.9999999999791707, 3.67320510278002e-06, 9.256548602820658e-08],
    [0.0, 0.0, 0.0, 1.0]])

# Placeholder base (m). Stator underside at exo_base z 0.0435 (A1 at 0.068, stator face 24.5 below).
STATOR_UNDERSIDE_Z = 0.0435
PLATE_HALF, PLATE_T = 0.09, 0.012       # 180 x 180 x 12 mm plate
COLUMN_R, COLUMN_H = 0.028, 0.100       # 56 mm column, as wide as the A1 stator, 100 mm tall
EXO_LIFT = PLATE_T + COLUMN_H - STATOR_UNDERSIDE_Z   # exo_base origin above the desk
# Exo beside the robot along +x, both arms reaching -x at zero (seen side on). Largest horizontal reach about
# each base axis over the full joint ranges, gripper fully open counted (mesh vertices, 400 random poses then
# Powell from the best 8, EXO-1098): robot 0.799 m, exo 0.799 m (the gripper is the farthest part of both),
# sum 1.598 m, so at 1.65 m the two can never overlap (EXO-1097 had 1.45 m without the gripper).
EXO_GAP = 1.65         # --manual: any pose of either arm is safe
EXO_OFFSET = np.array([EXO_GAP, 0.0, EXO_LIFT])   # exo_base origin from the robot's base origin
# The demo (EXO-1101) only plays DEMO_KEYS, so the arms may stand closer: least robot to exo gap along the
# whole loop with the robot's real (lagging) motion, convex hulls of every geom, is in the module's --check.
DEMO_GAP = 0.75


def offset(gap=EXO_GAP):
    return np.array([gap, 0.0, EXO_LIFT])


# Tabletop stage (EXO-1100, the owner's reference figure): both stand on a grey desk at desk height, its back
# edge just behind the two bases, over a dark floor with a light 1 m grid. Look only: the desk and floor
# collide with nothing (contacts are off).
TABLE_H = 0.75                          # table top above the floor (m); robot base and exo plate stand on it
TABLE_Y = (-0.62, 0.22)                 # bases 0.22 m from the back edge, the working side towards -y
TABLE_T = 0.04                          # top thickness; its edges are rounded with radius TABLE_T / 2
TABLE_RGBA = [0.60, 0.60, 0.61, 1.0]
FLOOR_RGB = [0.13, 0.13, 0.14]
GRID_RGB = [0.55, 0.55, 0.57]


def table_x(gap=EXO_GAP):
    """Desk extent along the arms' line: room for both reaching out sideways."""
    return (-0.60, gap + 0.40) if gap >= EXO_GAP else (-0.55, gap + 0.45)


def cameras(gap=EXO_GAP):
    """Named cameras (target, distance, azimuth deg, elevation deg, fovy deg), switchable in the viewer's
    Rendering panel. 'both' frames the two arms. At the demo gap it looks from the front right, the leading exo
    nearest, with a narrow field of view from farther off, so both arms are seen from nearly the same direction
    and their poses read as the same; the demo's reach and swing run across the view, not along it."""
    both = ([gap / 2, -0.05, TABLE_H + 0.22], 2.3, 76.0, -34.0, 45.0) if gap >= EXO_GAP else \
        ([gap / 2 - 0.045, -0.15, TABLE_H + 0.28], 2.25, 126.0, -26.0, DEMO_FOVY)
    return {'both': both,
            'robot': ([-0.05, -0.05, TABLE_H + 0.32], 1.65, 58.0, -26.0, 45.0),
            'exo': ([gap - 0.05, -0.05, TABLE_H + 0.36], 1.65, 58.0, -26.0, 45.0)}


DEMO_FOVY = 30.0        # the free camera's field of view at the demo gap (MuJoCo's default 45 elsewhere)
CAMERAS = cameras()


def _urdf_spec(gripper_only=False):
    """MjSpec of yam.urdf, meshes by absolute path, visuals kept; gripper_only keeps the gripper link,
    its fingers and joint7, joint8 (the gripper link the root body)."""
    import mujoco
    root = ET.parse(ROBOT_URDF).getroot()
    if gripper_only:
        for el in list(root):
            if (el.tag == 'link' and el.get('name') not in GRIPPER_LINKS) or \
               (el.tag == 'joint' and el.get('name') not in FINGERS):
                root.remove(el)
    for mesh in root.iter('mesh'):
        name = os.path.basename(mesh.get('filename'))
        folder = GRIPPER_MESHES if os.path.splitext(name)[0] in GRIPPER_LINKS else ROBOT_MESHES
        mesh.set('filename', os.path.join(folder, name))
    ext = ET.Element('mujoco')     # MuJoCo's URDF extension: URDF defaults would drop the visual-only geoms
    ET.SubElement(ext, 'compiler', discardvisual='false', fusestatic='false')
    root.insert(0, ext)
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding='unicode'))
    paint(spec)
    return spec


def paint(spec):
    """The real YAM's colours (EXO-1099, exosolid.yam_colors): everything black but the white shells of
    link2 and link3, whose single URDF mesh is split here into a white and a black mesh by the stored
    per-face masks (yam/yam_colors.npz). Same frame, same geom pose: nothing moves."""
    import mujoco
    from . import yam_colors as C
    for g in spec.geoms:
        g.rgba = C.BLACK
    if not all(n in [b.name for b in spec.bodies] for n in C.SPLIT):
        return
    masks = C.load_masks()
    for link, white in masks.items():
        g = [g for g in spec.geoms if g.parent.name == link][0]
        body, pos, quat, old = g.parent, list(g.pos), list(g.quat), spec.mesh(g.meshname)
        keep = dict(contype=g.contype, conaffinity=g.conaffinity, group=g.group, density=g.density)
        v, f = C.stl(old.file)
        assert len(f) == len(white), '%s.stl does not match yam/yam_colors.npz' % link
        spec.delete(g)
        spec.delete(old)
        for part, sel, rgba in (('white', white, C.WHITE), ('black', ~white, C.BLACK)):
            m = spec.add_mesh(name='%s_%s' % (link, part), uservert=v.ravel().tolist(),
                              userface=f[sel].ravel().tolist())
            m.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
            body.add_geom(name='%s_%s' % (link, part), type=mujoco.mjtGeom.mjGEOM_MESH, meshname=m.name,
                          pos=pos, quat=quat, rgba=rgba, **keep)


def robot_spec():
    return _urdf_spec()


def gripper_spec():
    """The YAM gripper alone, fingers coupled as on the robot; geoms collide with nothing."""
    spec = _urdf_spec(gripper_only=True)
    for g in spec.geoms:
        g.contype = g.conaffinity = 0
    return spec


def exo_spec(urdf=EXO_URDF):
    import mujoco
    spec = mujoco.MjSpec.from_file(urdf)
    for m in spec.meshes:
        m.file = os.path.join(os.path.dirname(urdf), m.file)
    # The builder's diagnostic 'end_A6 tool box (reference)' (no part; it fills the gripper's place): dropped.
    for el in [g for g in spec.geoms if 'tool_box__reference' in g.meshname] + \
              [m for m in spec.meshes if 'tool_box__reference' in m.name]:
        spec.delete(el)
    return spec


def _look(target, distance, azimuth, elevation):
    """Camera position and quaternion of MuJoCo's free camera with these lookat, distance, azimuth, elevation."""
    import mujoco
    a, e = np.radians(azimuth), np.radians(elevation)
    fwd = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    pos = np.asarray(target, float) - distance * fwd
    z = -fwd
    x = np.cross([0.0, 0.0, 1.0], z)
    x /= np.linalg.norm(x)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, np.column_stack([x, np.cross(z, x), z]).flatten())
    return pos.tolist(), quat.tolist()


def stage(spec, gap=EXO_GAP):
    """The tabletop look (EXO-1100) with MuJoCo's standard means: a light grey gradient skybox, a dark floor
    plane whose builtin texture is marked on its edges (one light line per 1 m tile), a matte grey desk (box top,
    edges rounded by cylinders and corner spheres, on an inset box to the floor), soft light from a large
    overhead spot with 8k shadow maps, a directional fill and a dim headlight, and the named cameras."""
    import mujoco
    T, G = mujoco.mjtTexture, mujoco.mjtGeom
    vis = spec.visual
    vis.global_.offwidth, vis.global_.offheight = 1920, 1080
    vis.quality.shadowsize, vis.quality.offsamples = 8192, 8
    vis.headlight.ambient, vis.headlight.diffuse, vis.headlight.specular = [0.32] * 3, [0.22] * 3, [0.0] * 3
    vis.map.shadowclip, vis.map.shadowscale, vis.map.haze = 0.8, 0.7, 0.25
    vis.rgba.haze = [0.62, 0.63, 0.65, 1.0]
    spec.add_texture(name='sky', type=T.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.93, 0.93, 0.94], rgb2=[0.70, 0.71, 0.73], width=512, height=3072)
    spec.add_texture(name='floor', type=T.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                     rgb1=FLOOR_RGB, rgb2=FLOOR_RGB, mark=mujoco.mjtMark.mjMARK_EDGE, markrgb=GRID_RGB,
                     width=400, height=400)
    spec.add_material(name='floor', textures=['', 'floor'], texrepeat=[1, 1], texuniform=True,
                      specular=0.05, shininess=0.05, reflectance=0.0)
    # The desk top: a grey with a faint speckle, the reference's slightly rough matte finish.
    spec.add_texture(name='desk', type=T.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                     rgb1=TABLE_RGBA[:3], rgb2=TABLE_RGBA[:3], mark=mujoco.mjtMark.mjMARK_RANDOM,
                     markrgb=[c - 0.06 for c in TABLE_RGBA[:3]], random=0.25, width=512, height=512)
    spec.add_material(name='desk', textures=['', 'desk'], texrepeat=[4, 4], texuniform=True,
                      specular=0.08, shininess=0.1, reflectance=0.0)
    spec.add_material(name='desk_side', rgba=[c * 0.85 for c in TABLE_RGBA[:3]] + [1.0],
                      specular=0.05, shininess=0.1, reflectance=0.0)
    wb = spec.worldbody
    look = dict(contype=0, conaffinity=0, group=0)
    wb.add_geom(name='floor', type=G.mjGEOM_PLANE, size=[0, 0, 0.05], material='floor', **look)
    tx = table_x(gap)
    cx, cy = sum(tx) / 2, sum(TABLE_Y) / 2
    hx, hy, r = (tx[1] - tx[0]) / 2, (TABLE_Y[1] - TABLE_Y[0]) / 2, TABLE_T / 2
    z = TABLE_H - r
    wb.add_geom(name='desk_top', type=G.mjGEOM_BOX, size=[hx - r, hy - r, r], pos=[cx, cy, z], material='desk', **look)
    along_x, along_y = [0.7071068, 0, 0.7071068, 0], [0.7071068, 0.7071068, 0, 0]
    for s in (-1, 1):
        wb.add_geom(name='desk_edge_y%+d' % s, type=G.mjGEOM_CYLINDER, size=[r, hx - r, 0], quat=along_x,
                    pos=[cx, cy + s * (hy - r), z], material='desk', **look)
        wb.add_geom(name='desk_edge_x%+d' % s, type=G.mjGEOM_CYLINDER, size=[r, hy - r, 0], quat=along_y,
                    pos=[cx + s * (hx - r), cy, z], material='desk', **look)
        for t in (-1, 1):
            wb.add_geom(name='desk_corner_%+d%+d' % (s, t), type=G.mjGEOM_SPHERE, size=[r, 0, 0],
                        pos=[cx + s * (hx - r), cy + t * (hy - r), z], material='desk', **look)
    inset = 0.04
    wb.add_geom(name='desk_body', type=G.mjGEOM_BOX, size=[hx - inset, hy - inset, (TABLE_H - TABLE_T) / 2],
                pos=[cx, cy, (TABLE_H - TABLE_T) / 2], material='desk_side', **look)
    # Key: three wide spots high over the back left, 0.3 m apart, each a third of the light and each casting
    # a shadow: the classic renderer's shadows are hard, three overlapping ones give a stepped penumbra (the
    # nearest it comes to an area light). Fill from the front right, no shadow.
    for i, (dx, dy) in enumerate([(0.0, 0.0), (0.3, 0.0), (0.15, 0.26)]):
        wb.add_light(name='key%d' % i, type=mujoco.mjtLightType.mjLIGHT_SPOT,
                     pos=[cx - 0.6 + dx, cy + 0.9 + dy, TABLE_H + 3.0], dir=[0.6 - dx, -0.9 - dy, -3.0], cutoff=38,
                     exponent=2, diffuse=[0.21] * 3, specular=[0.03] * 3, castshadow=True, bulbradius=0.3)
    wb.add_light(name='fill', type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, pos=[cx + 1.5, cy - 2.0, TABLE_H + 2.0],
                 dir=[-0.5, 0.8, -0.9], diffuse=[0.22] * 3, specular=[0.0] * 3, castshadow=False)
    for name, view in cameras(gap).items():
        pos, quat = _look(*view[:4])
        wb.add_camera(name=name, pos=pos, quat=quat, fovy=view[4])
    if gap < EXO_GAP:
        vis.global_.fovy = DEMO_FOVY


def build(exo_urdf=EXO_URDF, gap=EXO_GAP):
    """The compiled scene (mujoco.MjModel), the exo's base gap m along +x from the robot's."""
    import mujoco
    spec = robot_spec()
    spec.compiler.autolimits = True
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    stage(spec, gap)
    spec.body('base').pos = [0.0, 0.0, TABLE_H]        # the robot's base stands on the table top
    for b in ROBOT_BODIES + GRIPPER_LINKS[1:]:
        spec.body(b).gravcomp = 1.0
    for j in JOINTS:
        spec.joint(j).damping = [0.5, 0.0, 0.0]   # MuJoCo 4: [linear, ...] coefficients
        act = spec.add_actuator(name=j, target=j, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=40.0, kv=2.0)
        act.ctrllimited, act.ctrlrange = True, spec.joint(j).range
    # Fingers: joint8 follows joint7 (same range, mirrored axes), one actuator on joint7.
    spec.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, name1=FINGERS[1], name2=FINGERS[0], objtype=mujoco.mjtObj.mjOBJ_JOINT,
                      data=[0, 1, 0, 0, 0] + [0] * (mujoco.mjNEQDATA - 5))
    for j in FINGERS:
        spec.joint(j).damping = [2.0, 0.0, 0.0]
    act = spec.add_actuator(name='gripper', target=FINGERS[0], trntype=mujoco.mjtTrn.mjTRN_JOINT)
    act.set_to_position(kp=200.0, kv=5.0)
    act.ctrllimited, act.ctrlrange = True, spec.joint(FINGERS[0]).range

    exo = exo_spec(exo_urdf)
    for g in exo.geoms:
        g.contype = g.conaffinity = 0
        g.rgba = [0.42, 0.52, 0.32, 1.0]          # the printed device's green
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, T_EXO_A6_FROM_GRIPPER[:3, :3].flatten())
    tool = exo.body(EXO_BODIES[-1]).add_frame(pos=T_EXO_A6_FROM_GRIPPER[:3, 3].tolist(), quat=quat.tolist())
    grip = gripper_spec()
    tool.attach_body(grip.body('gripper'), prefix=EXO_TOOL, suffix='')
    base = exo.body('exo_base')
    base.add_geom(name='placeholder_column', type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[COLUMN_R, COLUMN_H / 2, 0],
                  pos=[0, 0, STATOR_UNDERSIDE_Z - COLUMN_H / 2], rgba=[0.08, 0.08, 0.09, 1], contype=0, conaffinity=0)
    base.add_geom(name='placeholder_plate', type=mujoco.mjtGeom.mjGEOM_BOX, size=[PLATE_HALF, PLATE_HALF, PLATE_T / 2],
                  pos=[0, 0, -EXO_LIFT + PLATE_T / 2], rgba=[0.08, 0.08, 0.09, 1], contype=0, conaffinity=0)
    frame = spec.worldbody.add_frame(pos=(offset(gap) + [0.0, 0.0, TABLE_H]).tolist())
    spec.attach(exo, frame=frame, prefix='exo/')
    return spec.compile()


def set_camera(cam, gap=EXO_GAP):
    """Free camera, three-quarter from the front left looking down on the desk, both arms in frame, the exo
    right (the mouse still orbits; the named cameras 'both', 'robot', 'exo' are in the Rendering panel)."""
    target, cam.distance, cam.azimuth, cam.elevation = cameras(gap)['both'][:4]
    cam.lookat[:] = target


def ids(model):
    import mujoco
    jid = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
    rob = np.array([model.jnt_qposadr[jid(j)] for j in JOINTS])
    exo = np.array([model.jnt_qposadr[jid('exo/' + j)] for j in JOINTS])
    exo_dof = np.array([model.jnt_dofadr[jid('exo/' + j)] for j in JOINTS])
    lo, hi = model.jnt_range[[jid('exo/' + j) for j in JOINTS]].T
    rob_f = np.array([model.jnt_qposadr[jid(j)] for j in FINGERS])
    exo_f = np.array([model.jnt_qposadr[jid('exo/' + EXO_TOOL + j)] for j in FINGERS])
    exo_f_dof = np.array([model.jnt_dofadr[jid('exo/' + EXO_TOOL + j)] for j in FINGERS])
    return rob, exo, exo_dof, lo, hi, rob_f, exo_f, exo_f_dof


def mirror(model, data, ix=None):
    """Exo qpos = robot qpos (arm clamped to the exo's windows, fingers as they are), then kinematics."""
    import mujoco
    rob, exo, exo_dof, lo, hi, rob_f, exo_f, exo_f_dof = ix or ids(model)
    data.qpos[exo] = np.clip(data.qpos[rob], lo, hi)
    data.qpos[exo_f] = data.qpos[rob_f]
    data.qvel[exo_dof] = data.qvel[exo_f_dof] = 0.0
    mujoco.mj_kinematics(model, data)
    mujoco.mj_camlight(model, data)      # lights and cameras too, for a render without a step


# Demo (EXO-1101): the exo leads, the robot follows. A person teleoperating, played on the exo: minimum-jerk
# moves between hand-picked joint-space keys, short holds, a closed loop of DEMO_PERIOD s with no objects (reach
# out over the desk, lower, close, lift, swing left, lower, open, lift, back). The keys were found once with a
# small least-squares IK for the fingertip over the desk (fingers pointing down), then rounded; all are at least
# 0.15 rad inside the exo's windows. Each key: joints 1..6 (rad), finger joint7 (m), move from the previous key
# (s), hold (s).
GRIP_REST = -0.012
DEMO_KEYS = [
    # name       joint1  joint2 joint3 joint4 joint5 joint6   finger       move  hold
    ('home',    [-1.36, 0.96, 1.46, -1.44, 0.12, 0.00], GRIP_REST, 3.4, 1.0),
    ('above',   [-1.57, 1.64, 1.53, -1.17, 0.00, 0.00], FINGER_OPEN, 3.0, 0.5),
    ('down',    [-1.57, 1.90, 1.34, -0.91, 0.00, 0.00], FINGER_OPEN, 2.0, 0.4),
    ('grasp',   [-1.57, 1.90, 1.34, -0.91, 0.00, 0.00], 0.0, 0.9, 0.5),
    ('lift',    [-1.64, 1.61, 1.70, -1.37, -0.02, 0.00], 0.0, 1.8, 0.3),
    ('side',    [-2.36, 1.76, 1.80, -1.33, 0.00, 0.60], 0.0, 3.2, 0.4),
    ('place',   [-2.36, 2.02, 1.53, -1.01, 0.00, 0.60], 0.0, 2.0, 0.4),
    ('release', [-2.36, 2.02, 1.53, -1.01, 0.00, 0.60], FINGER_OPEN, 0.9, 0.5),
    ('up',      [-2.36, 1.64, 1.57, -1.23, 0.00, 0.50], FINGER_OPEN, 1.7, 0.4),
]
# The robot's position targets are the exo's angles as read FOLLOW_DELAY s ago (a teleop link's latency), on
# top of its own actuator lag, so leader then follower reads clearly.
FOLLOW_DELAY = 0.10


def _plan():
    """[(start s, duration s, from key, to key)], holds and moves in turn, and the loop period."""
    keys = [(np.array(q + [g]), move, hold) for _, q, g, move, hold in DEMO_KEYS]
    segs, t = [], 0.0
    for i, (q, _, hold) in enumerate(keys):
        nxt, move = keys[(i + 1) % len(keys)][0], keys[(i + 1) % len(keys)][1]
        segs += [(t, hold, q, q), (t + hold, move, q, nxt)]
        t += hold + move
    return segs, t


_PLAN, DEMO_PERIOD = _plan()


def min_jerk(s):
    s = np.clip(s, 0.0, 1.0)
    return s ** 3 * (10.0 - 15.0 * s + 6.0 * s * s)


def demo_pose(t):
    """The leader's joints 1..6 and finger joint7 at time t (s), periodic in DEMO_PERIOD."""
    t = t % DEMO_PERIOD
    for t0, dur, a, b in _PLAN:
        if t < t0 + dur:
            return a + (b - a) * min_jerk((t - t0) / dur)
    return _PLAN[0][2].copy()


def demo_q(t):
    return demo_pose(t)[:6]


def demo_grip(t):
    return demo_pose(t)[6]


def lead(model, data, ix, q, finger):
    """The exo (the leader, kinematic) at joints q, clamped to its windows, and fingers at finger; kinematics."""
    import mujoco
    rob, exo, exo_dof, lo, hi, rob_f, exo_f, exo_f_dof = ix
    data.qpos[exo] = np.clip(q, lo, hi)
    data.qpos[exo_f] = finger
    data.qvel[exo_dof] = data.qvel[exo_f_dof] = 0.0
    mujoco.mj_kinematics(model, data)
    mujoco.mj_camlight(model, data)


def demo_start(model, data, ix):
    """Time 0: the exo at the loop's start, the robot at rest on the pose it is then following."""
    import mujoco
    mujoco.mj_resetData(model, data)
    p = demo_pose(-FOLLOW_DELAY)
    data.qpos[ix[0]], data.qpos[ix[5]] = p[:6], p[6]
    data.ctrl[:6], data.ctrl[6] = np.clip(p[:6], ix[3], ix[4]), p[6]
    mujoco.mj_forward(model, data)
    lead(model, data, ix, *np.split(demo_pose(0.0), [6]))


def demo_step(model, data, ix):
    """One physics step: the robot's actuators target the exo's angles of FOLLOW_DELAY s ago and the robot moves
    through its own dynamics; then the exo takes its pose at the new time."""
    import mujoco
    p = demo_pose(data.time - FOLLOW_DELAY)
    data.ctrl[:6], data.ctrl[6] = np.clip(p[:6], ix[3], ix[4]), p[6]
    mujoco.mj_step(model, data)
    lead(model, data, ix, *np.split(demo_pose(data.time), [6]))


def manual_step(model, data, ix):
    """--manual: the Control sliders stand for the person's hand on the exo. The exo takes the slider angles at
    once (joint1 clamped to its window), the robot's actuators get the same targets and follow."""
    import mujoco
    data.ctrl[:6] = np.clip(data.ctrl[:6], ix[3], ix[4])
    mujoco.mj_step(model, data)
    lead(model, data, ix, data.ctrl[:6], data.ctrl[6])


def run_loop(model, data, ix, fps=30.0, frame=None):
    """One loop of the demo after one unrecorded warm-up loop (the robot's state at the start is then its state
    at the end: the loop is seamless); frame(model, data) at each of round(DEMO_PERIOD * fps) frame times."""
    demo_start(model, data, ix)
    while data.time < DEMO_PERIOD - 1e-9:
        demo_step(model, data, ix)
    t0, n = data.time, int(round(DEMO_PERIOD * fps))
    for k in range(n):
        while data.time < t0 + k / fps - 1e-9:
            demo_step(model, data, ix)
        frame(model, data)
    return n


def record(path, exo_urdf=EXO_URDF, gap=DEMO_GAP, fps=30, size=(1920, 1080), camera='both'):
    """One loop of the demo from a named camera to an H.264 mp4 (imageio with its ffmpeg)."""
    import imageio.v2 as iio
    import mujoco
    model = build(exo_urdf, gap)
    data, ix = mujoco.MjData(model), ids(model)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    r = mujoco.Renderer(model, size[1], size[0])
    w = iio.get_writer(path, fps=fps, codec='libx264', quality=None, pixelformat='yuv420p', macro_block_size=8,
                       ffmpeg_params=['-crf', '18', '-preset', 'slow', '-movflags', '+faststart'])

    def frame(model, data):
        r.update_scene(data, camera=camera)
        w.append_data(r.render())
    n = run_loop(model, data, ix, fps, frame)
    w.close()
    r.close()
    print('%s: %d frames, %.2f s, %dx%d at %d fps' % (path, n, n / fps, size[0], size[1], fps))


def _arm_geoms(model, exo):
    """[(geom, level)] of one arm: level 0 the base (with the exo's placeholder), i the link joint i moves
    (the exo's gripper is rigid on exo_A6), 7 the fingers."""
    if exo:
        level = dict([('exo/exo_base', 0)] + [('exo/' + b, i + 1) for i, b in enumerate(EXO_BODIES)] +
                     [('exo/' + EXO_TOOL + b, l) for b, l in zip(GRIPPER_LINKS, (6, 7, 7))])
    else:
        level = dict([('base', 0)] + [(b, i + 1) for i, b in enumerate(ROBOT_BODIES)] +
                     [(b, 7) for b in GRIPPER_LINKS[1:]])
    return [(g, level[model.body(model.geom_bodyid[g]).name]) for g in range(model.ngeom)
            if model.body(model.geom_bodyid[g]).name in level]


def _least(model, data, pairs, fromto):
    """Least distance over geom pairs (mj_geomDistance, convex hulls), pairs taken by bounding-sphere lower
    bound until none can beat the best."""
    import mujoco
    a, b = np.array([p[0] for p in pairs]), np.array([p[1] for p in pairs])
    lb = np.linalg.norm(data.geom_xpos[a] - data.geom_xpos[b], axis=1) - model.geom_rbound[a] - model.geom_rbound[b]
    best = np.inf
    for k in np.argsort(lb):
        if lb[k] >= best:
            break
        best = min(best, mujoco.mj_geomDistance(model, data, int(a[k]), int(b[k]), 1.0, fromto))
    return best


def check(exo_urdf=EXO_URDF, gap=DEMO_GAP, fps=30.0):
    """Numbers for one loop of the demo, the robot as simulated (lag and tracking error in): leader speed and
    acceleration peaks; lag and tracking error; least gaps (m) of each arm to the desk top (mesh vertices), to its
    own base or placeholder and to itself (geoms two or more links apart; three or more apart too, which leaves
    out the wrist's fixed neighbours across joints 5 and 6), and robot to exo. Mesh geoms are
    measured by their convex hulls, which contain the meshes, so the true gaps are at least these."""
    import mujoco
    model = build(exo_urdf, gap)
    data, ix = mujoco.MjData(model), ids(model)
    rob_g, exo_g = _arm_geoms(model, False), _arm_geoms(model, True)
    self_pairs = {'%s %d+' % (k, n): [(g, h) for (g, i) in arm for (h, j) in arm if g < h and abs(i - j) >= n]
                  for k, arm in (('robot', rob_g), ('exo', exo_g)) for n in (2, 3)}
    cross = [(g, h) for g, _ in rob_g for h, _ in exo_g]
    verts = {}
    for g, lvl in rob_g + exo_g:
        if lvl >= 1 and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            m_ = model.geom_dataid[g]
            verts[g] = model.mesh_vert[model.mesh_vertadr[m_]:model.mesh_vertadr[m_] + model.mesh_vertnum[m_]]
    fromto = np.zeros(6)
    out = dict([('desk robot', np.inf), ('desk exo', np.inf)] + [('self ' + k, np.inf) for k in self_pairs] +
               [('robot to exo', np.inf)])
    log = []

    def frame(model, data):
        for g, v in verts.items():
            z = (data.geom_xpos[g] + v @ data.geom_xmat[g].reshape(3, 3).T)[:, 2].min() - TABLE_H
            key = 'desk exo' if model.body(model.geom_bodyid[g]).name.startswith('exo/') else 'desk robot'
            out[key] = min(out[key], z)
        for k, pairs in self_pairs.items():
            out['self ' + k] = min(out['self ' + k], _least(model, data, pairs, fromto))
        out['robot to exo'] = min(out['robot to exo'], _least(model, data, cross, fromto))
        log.append(np.concatenate([[data.time], data.qpos[ix[0]], data.qpos[ix[1]]]))
    run_loop(model, data, ix, fps, frame)
    log = np.array(log)
    t, qr, qe = log[:, 0], log[:, 1:7], log[:, 7:13]
    # Lag: the shift that best lays the robot's path on the exo's (fine grid of the analytic leader).
    shifts = np.arange(0.0, 0.4, 0.005)
    rms = [np.sqrt(np.mean((qr - np.array([demo_q(x - s) for x in t])) ** 2)) for s in shifts]
    lag = shifts[int(np.argmin(rms))]
    dense = np.arange(0.0, DEMO_PERIOD, 0.002)
    qd = np.array([demo_q(x) for x in dense])
    vel, acc = np.gradient(qd, 0.002, axis=0), np.gradient(np.gradient(qd, 0.002, axis=0), 0.002, axis=0)
    target = np.array([demo_q(x - FOLLOW_DELAY) for x in t])
    held = np.array([np.allclose(demo_q(x), demo_q(x - 0.4)) for x in t])     # exo still for 0.4 s
    print('demo gap %.3f m, loop %.2f s, %d frames' % (gap, DEMO_PERIOD, len(t)))
    print('leader peak |joint speed| %.2f rad/s, |acceleration| %.2f rad/s2' % (np.abs(vel).max(), np.abs(acc).max()))
    print('lag of the robot behind the exo %.3f s (FOLLOW_DELAY %.2f s + actuator %.3f s); robot to exo at the same '
          'instant max %.3f rad; robot to its target (exo delayed) max %.4f rad, rms %.4f rad; best-shift rms %.4f rad'
          % (lag, FOLLOW_DELAY, lag - FOLLOW_DELAY, np.abs(qr - qe).max(), np.abs(qr - target).max(),
             np.sqrt(np.mean((qr - target) ** 2)), min(rms)))
    print('steady: robot to exo in the holds (exo still 0.4 s) max %.5f rad' % np.abs(qr - qe)[held].max())
    for k, v in out.items():
        print('least gap %-16s %.4f m' % (k, v))
    return out, lag


def main(argv=None):
    import mujoco
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--manual', action='store_true',
                    help='no demo: the Control sliders move the exo (the leader), the robot follows; arms 1.65 m apart')
    ap.add_argument('--record', metavar='PATH', help='render one loop of the demo to an mp4 (1920x1080, 30 fps) and exit')
    ap.add_argument('--check', action='store_true', help='print lag, tracking error and least gaps of the demo and exit')
    ap.add_argument('--exo', default=EXO_URDF, help='exo URDF (default: the c114b62 stand-in)')
    a = ap.parse_args(argv)
    if a.record:
        return record(a.record, a.exo)
    if a.check:
        return check(a.exo)
    import mujoco.viewer
    gap = EXO_GAP if a.manual else DEMO_GAP
    model = build(a.exo, gap)
    data = mujoco.MjData(model)
    ix = ids(model)
    demo_start(model, data, ix)
    step = manual_step if a.manual else demo_step
    print('bodies %d, joints %d, geoms %d; %s' % (model.nbody, model.njnt, model.ngeom,
          'manual: the Control panel sliders move the exo, the robot follows' if a.manual else
          'demo: the exo leads, the robot follows (%.1f s loop)' % DEMO_PERIOD))
    with mujoco.viewer.launch_passive(model, data) as v:
        set_camera(v.cam, gap)
        while v.is_running():
            t0 = time.time()
            step(model, data, ix)
            v.sync()
            time.sleep(max(0.0, model.opt.timestep - (time.time() - t0)))


if __name__ == '__main__':
    main()
