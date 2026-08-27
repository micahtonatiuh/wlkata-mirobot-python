"""Conveyor belt example.

The conveyor is driven as the seventh axis, the same one the linear rail
uses, so only one of the two can be fitted at a time.
"""

import time

from wlkata_mirobot import WlkataMirobot

print("Connecting to the Mirobot")
arm = WlkataMirobot()

# The conveyor itself does not need homing; the arm does.
print("Homing the arm")
arm.home()

# Travel limits, in mm. Both bounds are clamped to +/-30000.
arm.set_conveyor_range(-30000, 30000)
time.sleep(2)

print("Moving the conveyor to 1000mm")
arm.set_conveyor_posi(1000)
time.sleep(2)

print("Moving the conveyor to -3000mm")
arm.set_conveyor_posi(-3000)
time.sleep(2)

print("Moving the conveyor by -1000mm, relative to where it is now")
arm.set_conveyor_posi(-1000, is_relative=True)

arm.get_status()
print(f"Conveyor position: {arm.conveyor} mm")
