"""Linear rail example.

The rail is the arm's seventh axis. It has its own homing routine, which can
run either together with the arm or on its own.
"""

import time

from wlkata_mirobot import WlkataMirobot

print("Connecting to the Mirobot")
arm = WlkataMirobot()

home_simultaneously = True
if home_simultaneously:
    print("Homing the arm and the rail together")
    arm.home(has_slider=True)
else:
    print("Homing the arm")
    arm.home()
    print("Homing the rail")
    arm.home_slider()

time.sleep(2)

print("Moving the rail to 300mm at 2000 mm/min")
arm.set_slider_posi(300, speed=2000)
time.sleep(2)

print("Moving the rail to 100mm")
arm.set_slider_posi(100)

print("Moving the rail by +50mm, relative to where it is now")
arm.set_slider_posi(50, is_relative=True)

arm.get_status()
print(f"Rail position: {arm.slider} mm")
