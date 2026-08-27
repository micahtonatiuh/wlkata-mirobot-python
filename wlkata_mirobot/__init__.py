"""Python SDK for the WLKATA Mirobot robotic arm.

Quick start::

    from wlkata_mirobot import WlkataMirobot

    with WlkataMirobot() as arm:      # auto-detects the serial port
        arm.home()
        arm.set_joint_angle({1: 90.0})

See :class:`~wlkata_mirobot.wlkata_mirobot.WlkataMirobot` for the full API.
"""

from .wlkata_mirobot import WlkataMirobot, WlkataMirobotTool
from .wlkata_mirobot_status import MirobotAngles, MirobotCartesians, MirobotStatus

__version__ = "0.2.0"

# Keep the resources directory out of the generated documentation.
__pdoc__ = {
    "resources": False,
    "resources.__init__": False,
}

__all__ = [
    "MirobotAngles",
    "MirobotCartesians",
    "MirobotStatus",
    "WlkataMirobot",
    "WlkataMirobotTool",
    "__version__",
]
