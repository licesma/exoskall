"""Rule 4, Covers the robot's reach: at least 95 percent of the robot's flange poses, counting
only device poses free of its own collisions. See README.md and CHECKLIST.md here."""
from .check import RULE, TITLE, check  # noqa: F401
from . import scorer3  # noqa: F401
