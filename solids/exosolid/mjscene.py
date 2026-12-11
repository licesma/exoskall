"""The YAM exoskeleton (gen-v5, c114b62) beside the I2RT YAM in MuJoCo, the exo mirroring the robot's
joint angles (EXO-1097, to-do 119).

    solids/.venv/bin/mjpython -m exosolid.mjscene [--manual] [--exo <urdf>]

On macOS the passive viewer needs mjpython (it is in the venv). By default a smooth demo
trajectory sweeps the robot's six joints; --manual leaves the robot to the viewer's Control panel
sliders (one position actuator per joint). Either way the exo's joint i is set to the robot's
joint i (same name, radians, no sign flip: device_fk_vs_robot PASS in the build log), clamped to
the exo's stop window.

Robot: yam/yam.urdf with the meshes of checker/common/robot_models/yam; the gripper link is kept
bare (no mesh there) so joint6 still has a body, the fingers are dropped. Exo: the light stand-in
URDF package of the c114b62 build (read only). No cuff, no gripper. Contacts are off for the whole
model; the exo is kinematic (qpos written every step; its masses are MuJoCo's from the meshes, used
for nothing). The robot runs dynamically with gravity compensation.

PLACEHOLDER BASE: a column on a square plate under exo_base, primitives only, sized by eye from the
photos of the printed device (~/Downloads/yam_v3.png, yam_exo.png). It is NOT a designed part
(EXO-1095: none exists). The column top meets the A1 stator underside; the XL330 below the stator
is left inside the solid column (visual overlap accepted, the column is not hollow).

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

# Placeholder base (m). Stator underside at exo_base z 0.0435 (A1 at 0.068, stator face 24.5 below).
STATOR_UNDERSIDE_Z = 0.0435
PLATE_HALF, PLATE_T = 0.09, 0.012       # 180 x 180 x 12 mm plate
COLUMN_R, COLUMN_H = 0.028, 0.100       # 56 mm column, as wide as the A1 stator, 100 mm tall
EXO_LIFT = PLATE_T + COLUMN_H - STATOR_UNDERSIDE_Z   # exo_base origin above the desk
# Exo beside the robot along +x, both arms reaching -x at zero (seen side on). Largest horizontal reach over the full joint ranges (mesh vertices,
# 300 random poses): robot 0.675 m, exo 0.732 m, sum 1.41 m, so the two can never overlap.
EXO_GAP = 1.45
EXO_OFFSET = np.array([EXO_GAP, 0.0, EXO_LIFT])


def robot_spec():
    """MjSpec of yam.urdf: meshes by absolute path, visuals kept, fingers and gripper mesh dropped."""
    import mujoco
    root = ET.parse(ROBOT_URDF).getroot()
    for el in list(root):
        if (el.tag == 'link' and el.get('name') in ('tip_left', 'tip_right')) or \
           (el.tag == 'joint' and el.get('name') in ('joint7', 'joint8')):
            root.remove(el)
        elif el.tag == 'link' and el.get('name') == 'gripper':
            for v in el.findall('visual'):
                el.remove(v)
    for mesh in root.iter('mesh'):
        mesh.set('filename', os.path.join(ROBOT_MESHES, os.path.basename(mesh.get('filename'))))
    ext = ET.Element('mujoco')     # MuJoCo's URDF extension: URDF defaults would drop the visual-only geoms
    ET.SubElement(ext, 'compiler', discardvisual='false', fusestatic='false')
    root.insert(0, ext)
    return mujoco.MjSpec.from_string(ET.tostring(root, encoding='unicode'))


def exo_spec(urdf=EXO_URDF):
    import mujoco
    spec = mujoco.MjSpec.from_file(urdf)
    for m in spec.meshes:
        m.file = os.path.join(os.path.dirname(urdf), m.file)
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
    for b in ROBOT_BODIES:
        spec.body(b).gravcomp = 1.0
    for j in JOINTS:
        spec.joint(j).damping = [0.5, 0.0, 0.0]   # MuJoCo 4: [linear, ...] coefficients
        act = spec.add_actuator(name=j, target=j, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=40.0, kv=2.0)
        act.ctrllimited, act.ctrlrange = True, spec.joint(j).range

    exo = exo_spec(exo_urdf)
    for g in exo.geoms:
        g.contype = g.conaffinity = 0
        g.rgba = [0.42, 0.52, 0.32, 1.0]          # the printed device's green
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
    cam.lookat[:] = [EXO_GAP / 2 - 0.2, 0.0, 0.33]
    cam.distance, cam.azimuth, cam.elevation = 2.2, 90.0, -12.0


def ids(model):
    import mujoco
    jid = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
    rob = np.array([model.jnt_qposadr[jid(j)] for j in JOINTS])
    exo = np.array([model.jnt_qposadr[jid('exo/' + j)] for j in JOINTS])
    exo_dof = np.array([model.jnt_dofadr[jid('exo/' + j)] for j in JOINTS])
    lo, hi = model.jnt_range[[jid('exo/' + j) for j in JOINTS]].T
    return rob, exo, exo_dof, lo, hi


def mirror(model, data, ix=None):
    """Exo qpos = robot qpos (clamped to the exo's windows), then kinematics."""
    import mujoco
    rob, exo, exo_dof, lo, hi = ix or ids(model)
    data.qpos[exo] = np.clip(data.qpos[rob], lo, hi)
    data.qvel[exo_dof] = 0.0
    mujoco.mj_kinematics(model, data)
    mujoco.mj_camlight(model, data)      # lights and cameras too, for a render without a step


# Demo: (centre, amplitude, period s) per joint, inside both robot and exo windows, kept off the desk.
DEMO = [(0.0, 1.2, 14.0), (1.0, 0.6, 9.0), (1.1, 0.6, 11.0), (0.0, 0.9, 7.0), (0.0, 1.0, 8.0), (0.0, 1.6, 6.0)]


def demo_q(t):
    ramp = min(1.0, t / 2.0)      # start from the centre pose, no jump
    return np.array([c + ramp * a * np.sin(2 * np.pi * t / p) for c, a, p in DEMO])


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
    data.qpos[rob] = data.ctrl[:] = demo_q(0.0)
    ix = ids(model)
    mirror(model, data, ix)
    print('bodies %d, joints %d, geoms %d; %s' % (model.nbody, model.njnt, model.ngeom,
          'manual: Control panel sliders move the robot' if a.manual else 'demo trajectory'))
    with mujoco.viewer.launch_passive(model, data) as v:
        set_camera(v.cam)
        while v.is_running():
            t0 = time.time()
            if not a.manual:
                data.ctrl[:] = demo_q(data.time)
            mujoco.mj_step(model, data)
            mirror(model, data, ix)
            v.sync()
            time.sleep(max(0.0, model.opt.timestep - (time.time() - t0)))


if __name__ == '__main__':
    main()
