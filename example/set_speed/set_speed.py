"""Set the tool's travel speed.

The feed rate applies to every motion command that is not given its own speed.
Valid values run from 1 to 3000 mm/min.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

print("Speed 2000 mm/min, moving to point A")
arm.set_speed(2000)
arm.set_tool_pose(100, 100, 230)
time.sleep(1)

print("Speed 3000 mm/min, moving to point B")
arm.set_speed(3000)
arm.set_tool_pose(100, -100, 230)
time.sleep(1)
