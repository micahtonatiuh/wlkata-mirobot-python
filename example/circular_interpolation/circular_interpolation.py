"""Tool pose control using circular interpolation.

The arc is described relative to the current position: an end point and a
radius. The radius must be at least half the distance to the end point,
otherwise no arc connects the two.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

print("Moving to point A")
arm.set_tool_pose(200, 40, 150)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)

print("Moving to point B along an arc")
ex, ey = (0, -80)   # end point relative to the current position, in mm
radius = 100        # arc radius, in mm
is_cw = False       # True: clockwise, False: counter-clockwise
arm.circular_interpolation(ex, ey, radius, is_cw=is_cw)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)
