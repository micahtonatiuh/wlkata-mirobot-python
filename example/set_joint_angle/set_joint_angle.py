"""Set joint angles, in degrees.

Joints are numbered 1 to 6 (plus 7 for the optional rail). Any joint left out
of the mapping keeps its current position.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
print("Homing")
arm.home()

print("Moving a single joint")
arm.set_joint_angle({1: 100.0})
print("Move finished")
print(f"Status: {arm.get_status()}")
# Read a joint by its number. The dataclass fields are named after G-code axis
# letters, which do not line up with the joint numbers, so joint1 is clearer
# than the equivalent .a
print(f"Angle of joint 1: {arm.status.angle.joint1}")
time.sleep(2)

print("Moving several joints at once")
target_angles = {1: 90.0, 2: 30.0, 3: -20.0, 4: 10.0, 5: 0.0, 6: 90.0}
arm.set_joint_angle(target_angles)
print("Move finished")
print(f"Status: {arm.get_status()}")
print(f"Angle of joint 1: {arm.status.angle.joint1}")
time.sleep(2)
