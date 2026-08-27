"""Tool pose control, point-to-point.

set_tool_pose() takes a Cartesian target: position in mm, orientation in
degrees. Axes left out keep their current value.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

print("Moving to point A")
arm.set_tool_pose(200, 20, 230)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)

print("Moving to point B")
arm.set_tool_pose(200, 20, 150)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)

print("Moving to point C, with an explicit tool orientation")
arm.set_tool_pose(150, -20, 230, roll=30.0, pitch=0, yaw=45.0)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)

print("Returning to the zero position")
arm.go_to_zero()
