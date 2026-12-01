"""Rule 2, Matches the robot: every joint axis, the encoder zero and the gripper mount match
the robot's URDF. See README.md and CHECKLIST.md here."""
from .check import RULE, TITLE, check  # noqa: F401
from . import scorer3  # noqa: F401
