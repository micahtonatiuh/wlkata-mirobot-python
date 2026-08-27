"""Gripper API example.

set_gripper_spacing() takes the opening between the fingers in millimetres and
converts it to a servo angle through the gripper's linkage geometry, so you can
work in real units instead of raw PWM values.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

# Open the fingers to a specific distance, in mm (0 to 30).
spacing_mm = 20.0
arm.set_gripper_spacing(spacing_mm)
time.sleep(2)

arm.gripper_open()
time.sleep(2)

arm.gripper_close()
time.sleep(2)
