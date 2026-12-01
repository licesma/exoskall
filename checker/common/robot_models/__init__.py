"""Robot models vendored into the repository: the robot's own link meshes, for the robot
self-collision model (checker.common.robot_collision.RobotMeshModel) that rule 3's software
half and rule 4's targets use.

One directory per corpus arm key, holding the mesh files under the names the URDF's <mesh>
elements give (only the basename is used), the upstream LICENSE and a SOURCE.md (upstream URL,
commit, licence, every file with its sha256). Files are data only. Today: `yam/` (I2RT, MIT).

`mesh_dir(key)` is the directory of an arm's vendored meshes, or None when none is vendored;
pass it as `robot_meshes` (checker.common.arm.load_arm) or on the command line
(`checker/run.py --robot-meshes yam=checker/common/robot_models/yam`).

New in the checker (EXO-638); scorer-3 read the meshes from a temporary folder.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def mesh_dir(key):
    """The directory of arm `key`'s vendored robot meshes, or None."""
    d = os.path.join(HERE, key)
    return d if os.path.isfile(os.path.join(d, 'SOURCE.md')) else None
