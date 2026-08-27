"""Read the arm's status.

get_status() queries the controller and refreshes arm.status. Every cached
property (arm.pose, arm.angle, arm.state, ...) reads from that snapshot, so
call it whenever you need fresh values.
"""

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

print("Querying the arm's status")
print(arm.get_status())
