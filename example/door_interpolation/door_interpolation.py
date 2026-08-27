"""Tool pose control using door-style interpolation.

A door move lifts the tool, travels, then lowers it again -- the usual choice
for pick-and-place, where the tool has to clear whatever sits between the two
points.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

# How high the tool is lifted before travelling, in mm.
arm.set_door_lift_distance(50)

print("Moving to point A")
arm.set_tool_pose(200, 40, 150)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)

print("Moving to point B with a door-style path")
arm.door_interpolation(200, -40, 150)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)
