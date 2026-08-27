"""Homing and status queries.

Homing establishes the arm's zero position. The controller refuses motion
commands until it has been done, so every session starts here.
"""

from wlkata_mirobot import WlkataMirobot

print("Connecting to the Mirobot")
debug = False  # set to True to see every message sent and received

# With no portname the SDK probes each serial port looking for the arm.
arm = WlkataMirobot(debug=debug)
# On Linux, name the device explicitly:
# arm = WlkataMirobot(debug=debug, portname="/dev/ttyUSB0")
# On Windows:
# arm = WlkataMirobot(debug=debug, portname="COM5")

print("Homing started")
# All six joints home in parallel. If a linear rail (the seventh axis) is
# fitted, pass has_slider=True so it homes along with the arm.
arm.home()
# arm.home(has_slider=True)
print("Homing finished")

print("Refreshing the arm's status")
arm.get_status()
print(f"Status object: {arm.status}")
print(f"Controller state: {arm.status.state}")
