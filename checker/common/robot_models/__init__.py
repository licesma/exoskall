"""Robot models vendored into the repository: the robot's own link meshes, for the robot
self-collision model (checker.common.robot_collision.RobotMeshModel) that rule 3's software
half and rule 4's targets use.

One directory per corpus arm key (VENDORED), holding the mesh files under the names the URDF's
<mesh> elements give (only the basename is used), the upstream licence files and a SOURCE.md
(upstream URL, commit, licence, every file with its bytes and sha256, what was left out).
Files are data only. Today: `yam/` (I2RT, MIT, EXO-638) and, from EXO-794, `wx250s/`,
`vx300s/` (Interbotix, BSD-3-Clause), `so101/` (TheRobotStudio, Apache-2.0), `ur5e/`
(Universal Robots, BSD-3-Clause), `franka_panda/` (Franka via example-robot-data, Apache-2.0),
`kuka_iiwa14/` (Drake and iiwa_stack, BSD); from EXO-851, eleven more of the headline
20, one commit each (VENDORED). README.md says what each holds, and why Koch v1.1 and
ARX L5 have none.

Two optional records a directory may add, read by checker.common.robot_collision:
  * `links.json` ({URDF link: [STL file, ...]}, metres, the link's own frame): the files for
    each link when the URDF's own geometry is not STL (KUKA: cylinders, glTF, OBJ;
    Kinova Gen3 and Jaco2: COLLADA; Unitree Z1: cylinders, COLLADA);
  * `disabled_pairs.json` ({"source": text, "pairs": [[link, link], ...]}): pairs of chain
    links the MAKER documents as never checked, its source cited (Panda: panda_link5 x
    panda_link7, Franka's SRDF). No other arm has one.
Either malformed makes the model unavailable, named.

Arm links only: the gripper bodies are left out (YAM's gripper, the Interbotix gripper link and
bar, the Panda hand, SO-101's fixed jaw), so each robot model ends at the flange and is PARTIAL
where the URDF names them. An open choice (the device carries a different tool; EXO-794 owner
question 1): with them in, the self-collision shares rise (WidowX 0.078 to 0.091, Panda 0.079
to 0.096 in 2,000 samples).

`mesh_dir(key)` is the directory of an arm's vendored meshes, or None when none is vendored;
`load_arm` passes it as `robot_meshes` by default (checker.common.arm), or on the command line
(`checker/run.py --robot-meshes yam=checker/common/robot_models/yam`).

New in the checker (EXO-638); scorer-3 read the meshes from a temporary folder.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
VENDORED = ('yam', 'wx250s', 'vx300s', 'so101', 'ur5e', 'franka_panda', 'kuka_iiwa14', 'xarm7',
            'kinova_gen3', 'franka_fr3', 'piper', 'kinova_jaco2', 'flexiv_rizon4', 'ur10e',
            'ur3e', 'xarm6', 'kuka_iiwa7', 'unitree_z1')


def mesh_dir(key):
    """The directory of arm `key`'s vendored robot meshes, or None."""
    d = os.path.join(HERE, key)
    return d if os.path.isfile(os.path.join(d, 'SOURCE.md')) else None
