"""Tool pose control using point-to-point interpolation.

Each joint takes its own shortest path, which is the fastest way to get there
but means the tool does not travel in a straight line. Keep the space between
the two points clear.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

print("Moving to point A")
arm.p2p_interpolation(100, 100, 150)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)

print("Moving to point B, with an explicit tool orientation")
x, y, z = 100, -100, 150
roll, pitch, yaw = 30.0, 0, 45.0
arm.p2p_interpolation(x, y, z, roll, pitch, yaw)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)
