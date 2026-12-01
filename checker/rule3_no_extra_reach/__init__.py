"""Rule 3, Reaches nothing the robot cannot: no joint can pass the robot's limit (verdict);
robot self-collision reported. See README.md and CHECKLIST.md here."""
from .check import RULE, TITLE, check  # noqa: F401
from . import scorer3  # noqa: F401
