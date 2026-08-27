"""Tool pose control using linear interpolation.

A linear move keeps the tool on a straight line between the two points. Use it
whenever the path matters -- p2p is faster but takes an unpredictable route.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

print("Moving to point A")
arm.linear_interpolation(200, 50, 150)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)

print("Moving to point B")
arm.linear_interpolation(200, -50, 150)
print(f"Current tool pose in the arm's frame: {arm.pose}")
time.sleep(2)
