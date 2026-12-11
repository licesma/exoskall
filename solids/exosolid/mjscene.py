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
EXO_OFFSET = np.array([EXO_GAP, 0.0, EXO_LIFT])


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


def build(exo_urdf=EXO_URDF):
    """The compiled scene (mujoco.MjModel)."""
    import mujoco
    spec = robot_spec()
    spec.compiler.autolimits = True
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 960
    wb = spec.worldbody
    spec.add_texture(name='grid', type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.16, 0.45, 0.5], rgb2=[0.14, 0.40, 0.45], width=512, height=512)
    spec.add_material(name='desk', textures=['', 'grid'], texrepeat=[8, 8])
    wb.add_geom(name='desk', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1.8, 1.5, 0.05], pos=[EXO_GAP / 2, 0, 0],
                material='desk')
    wb.add_light(pos=[EXO_GAP / 2, -0.5, 2.5], dir=[0, 0.2, -1], diffuse=[0.8, 0.8, 0.8], castshadow=True)
    wb.add_light(pos=[EXO_GAP / 2, -1.8, 1.5], dir=[0, 1, -0.6], diffuse=[0.35, 0.35, 0.35], castshadow=False)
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
    frame = wb.add_frame(pos=EXO_OFFSET.tolist())
    spec.attach(exo, frame=frame, prefix='exo/')
    return spec.compile()


def set_camera(cam):
    """Free camera looking along +y at both arms side on, the exo right (the mouse still orbits)."""
    cam.lookat[:] = [EXO_GAP / 2, 0.0, 0.33]
    cam.distance, cam.azimuth, cam.elevation = 2.5, 90.0, -12.0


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
