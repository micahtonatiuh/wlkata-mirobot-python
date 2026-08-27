"""Set the tool frame offset by hand, for a custom end effector.

For one of the standard tools prefer set_tool_type(), which applies the
manufacturer's offsets for you. Use this when you built your own.
"""

from wlkata_mirobot import WlkataMirobot

print("Connecting to the Mirobot")
arm = WlkataMirobot()

print("Homing started")
arm.home()
print("Homing finished")

# No tool is configured by default.
arm.get_status()
print(f"Tool pose: {arm.cartesian}")

# Offsets from the wrist flange to the tool centre point, in mm.
offset_x = 0
offset_y = 0
offset_z = -20.0
print(f"Setting the tool frame offset to ({offset_x}, {offset_y}, {offset_z})")
arm.set_tool_offset(offset_x, offset_y, offset_z)

arm.get_status()
# The same physical position now reports different coordinates, because they
# are measured to the tool tip rather than to the flange.
print(f"Tool pose after the offset: {arm.cartesian}")
