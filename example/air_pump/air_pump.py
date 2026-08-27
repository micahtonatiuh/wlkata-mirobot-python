"""Air pump control.

Cycles the vacuum pump through suction and blowing. Mount the suction cup
before running this.
"""

import time

from wlkata_mirobot import WlkataMirobot

arm = WlkataMirobot()
arm.home()

# Suck: picks a part up.
arm.pump_suction()
time.sleep(5)

# Off: also pulses the valve so the part is released rather than held by
# residual vacuum.
arm.pump_off()
time.sleep(2)

# Blow: pushes a part away.
arm.pump_blowing()
time.sleep(5)

arm.pump_off()
time.sleep(2)
