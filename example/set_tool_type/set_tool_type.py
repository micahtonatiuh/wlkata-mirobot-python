"""Select the end effector.

Telling the controller which tool is fitted makes it apply that tool's offsets,
so Cartesian coordinates are measured to the tool tip instead of to the wrist
flange.
"""

from wlkata_mirobot import WlkataMirobot, WlkataMirobotTool

print("Connecting to the Mirobot")
arm = WlkataMirobot()

print("Homing started")
arm.home()
print("Homing finished")

# No tool is configured by default.
arm.get_status()
print(f"Tool pose with no tool: {arm.cartesian}")

# Available tools: NO_TOOL, SUCTION_CUP, GRIPPER, FLEXIBLE_CLAW
arm.set_tool_type(WlkataMirobotTool.SUCTION_CUP)

arm.get_status()
# Same physical position, different numbers: they now reach to the suction cup.
print(f"Tool pose with the suction cup: {arm.cartesian}")
