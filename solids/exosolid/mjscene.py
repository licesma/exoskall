"""The YAM exoskeleton (gen-v5, c114b62) beside the I2RT YAM in MuJoCo, the exo mirroring the robot's
joint angles (EXO-1097, to-do 119), both carrying the YAM's own gripper (EXO-1098, to-do 120).

    solids/.venv/bin/mjpython -m exosolid.mjscene [--manual] [--exo <urdf>]

On macOS the passive viewer needs mjpython (it is in the venv). By default a smooth demo
trajectory sweeps the robot's six joints; --manual leaves the robot to the viewer's Control panel
sliders (one position actuator per joint, plus 'gripper' for the fingers). Either way the exo's
joint i is set to the robot's joint i (same name, radians, no sign flip: device_fk_vs_robot PASS in
the build log), clamped to the exo's stop window, and the exo's fingers to the robot's.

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
EXO_GAP = 1.65
EXO_OFFSET = np.array([EXO_GAP, 0.0, EXO_LIFT])   # exo_base origin from the robot's base origin

# Tabletop stage (EXO-1100, the owner's reference figure): both stand on a grey desk at desk height, its back
# edge just behind the two bases, over a dark floor with a light 1 m grid. Look only: the desk and floor
# collide with nothing (contacts are off).
TABLE_H = 0.75                          # table top above the floor (m); robot base and exo plate stand on it
TABLE_X = (-0.60, EXO_GAP + 0.40)       # along the arms' line, room for both reaching -x
TABLE_Y = (-0.62, 0.22)                 # bases 0.22 m from the back edge, the working side towards -y
TABLE_T = 0.04                          # top thickness; its edges are rounded with radius TABLE_T / 2
TABLE_RGBA = [0.60, 0.60, 0.61, 1.0]
FLOOR_RGB = [0.13, 0.13, 0.14]
GRID_RGB = [0.55, 0.55, 0.57]
# Named cameras (target, distance, azimuth deg, elevation deg), switchable in the viewer's Rendering panel.
CAMERAS = {
    'both': ([EXO_GAP / 2, -0.05, TABLE_H + 0.22], 2.3, 76.0, -34.0),
    'robot': ([-0.05, -0.05, TABLE_H + 0.32], 1.65, 58.0, -26.0),
    'exo': ([EXO_GAP - 0.05, -0.05, TABLE_H + 0.36], 1.65, 58.0, -26.0),
}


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


def stage(spec):
    """The tabletop look (EXO-1100) with MuJoCo's standard means: a light grey gradient skybox, a dark floor
    plane whose builtin texture is marked on its edges (one light line per 1 m tile), a matte grey desk (box top,
    edges rounded by cylinders and corner spheres, on an inset box to the floor), soft light from a large
    overhead spot with 8k shadow maps, a directional fill and a dim headlight, and the named cameras."""
    import mujoco
    T, G = mujoco.mjtTexture, mujoco.mjtGeom
    vis = spec.visual
    vis.global_.offwidth, vis.global_.offheight = 1600, 1000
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
    cx, cy = sum(TABLE_X) / 2, sum(TABLE_Y) / 2
    hx, hy, r = (TABLE_X[1] - TABLE_X[0]) / 2, (TABLE_Y[1] - TABLE_Y[0]) / 2, TABLE_T / 2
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
    for name, view in CAMERAS.items():
        pos, quat = _look(*view)
        wb.add_camera(name=name, pos=pos, quat=quat, fovy=45.0)


def build(exo_urdf=EXO_URDF):
    """The compiled scene (mujoco.MjModel)."""
    import mujoco
    spec = robot_spec()
    spec.compiler.autolimits = True
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    stage(spec)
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
    frame = spec.worldbody.add_frame(pos=(EXO_OFFSET + [0.0, 0.0, TABLE_H]).tolist())
    spec.attach(exo, frame=frame, prefix='exo/')
    return spec.compile()


def set_camera(cam):
    """Free camera, three-quarter from the front left looking down on the desk, both arms in frame, the exo
    right (the mouse still orbits; the named cameras 'both', 'robot', 'exo' are in the Rendering panel)."""
    target, cam.distance, cam.azimuth, cam.elevation = CAMERAS['both']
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


# Demo: (centre, amplitude, period s) per joint, inside both robot and exo windows, kept off the desk.
DEMO = [(0.0, 1.2, 14.0), (1.0, 0.6, 9.0), (1.1, 0.6, 11.0), (0.0, 0.9, 7.0), (0.0, 1.0, 8.0), (0.0, 1.6, 6.0)]


def demo_q(t):
    ramp = min(1.0, t / 2.0)      # start from the centre pose, no jump
    return np.array([c + ramp * a * np.sin(2 * np.pi * t / p) for c, a, p in DEMO])


def demo_grip(t, period=5.0):
    """Finger target (joint7, m): closed at t 0, fully open at half a period, closed again."""
    return FINGER_OPEN * 0.5 * (1.0 - np.cos(2 * np.pi * t / period))


def main(argv=None):
    import mujoco
    import mujoco.viewer
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--manual', action='store_true', help='no demo: drive the robot with the Control sliders')
    ap.add_argument('--exo', default=EXO_URDF, help='exo URDF (default: the c114b62 stand-in)')
    a = ap.parse_args(argv)
    model = build(a.exo)
    data = mujoco.MjData(model)
    rob = ids(model)[0]
    data.qpos[rob] = data.ctrl[:6] = demo_q(0.0)
    ix = ids(model)
    mirror(model, data, ix)
    print('bodies %d, joints %d, geoms %d; %s' % (model.nbody, model.njnt, model.ngeom,
          'manual: Control panel sliders move the robot' if a.manual else 'demo trajectory'))
    with mujoco.viewer.launch_passive(model, data) as v:
        set_camera(v.cam)
        while v.is_running():
            t0 = time.time()
            if not a.manual:
                data.ctrl[:6], data.ctrl[6] = demo_q(data.time), demo_grip(data.time)
            mujoco.mj_step(model, data)
            mirror(model, data, ix)
            v.sync()
            time.sleep(max(0.0, model.opt.timestep - (time.time() - t0)))


if __name__ == '__main__':
    main()
