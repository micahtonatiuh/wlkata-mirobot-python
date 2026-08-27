#!/usr/bin/env python3
"""Manual smoke test against a real Mirobot.

The automated suite in ``tests/`` runs against a simulated serial port, which
proves the SDK builds the right G-code but not that the arm accepts it. This
script closes that gap: it drives a real arm through every subsystem and
reports what worked.

    python script/hardware_smoke_test.py                    # auto-detect port
    python script/hardware_smoke_test.py --port COM3
    python script/hardware_smoke_test.py --port /dev/ttyUSB0 --debug

Safety
------
**The arm moves.** Clear the workspace before running, keep the emergency stop
within reach, and stay out of the arm's envelope. Moves are kept small and slow
and stay near the home position, but they are real.

Optional hardware is skipped unless asked for:

    --gripper     exercise the servo gripper
    --pump        exercise the air pump and valve
    --rail        exercise the linear rail (seventh axis)

Each check prints PASS, FAIL or SKIP, and the exit status is non-zero if
anything failed.
"""

import argparse
import sys
import time
import traceback

from wlkata_mirobot import WlkataMirobot, WlkataMirobotTool
from wlkata_mirobot.wlkata_mirobot_exceptions import ExitOnExceptionStreamHandler

# Report failures instead of taking the process down mid-test, so one bad check
# does not hide the rest.
ExitOnExceptionStreamHandler.exit_on_error = False

#: A safe, well inside the envelope pose used as the starting point.
SAFE_POSE = (200, 0, 200)
#: Feed rate for every move here: slow enough to watch and stop.
SAFE_SPEED = 1000

results = []


def check(name):
    """Decorator registering a function as one named check."""

    def wrapper(fn):
        fn._check_name = name
        return fn

    return wrapper


def run_check(fn, arm, enabled=True):
    """Run one check, recording PASS / FAIL / SKIP."""
    name = fn._check_name
    if not enabled:
        print(f"SKIP  {name}")
        results.append((name, "SKIP"))
        return
    try:
        fn(arm)
    except Exception:
        print(f"FAIL  {name}")
        traceback.print_exc()
        results.append((name, "FAIL"))
    else:
        print(f"PASS  {name}")
        results.append((name, "PASS"))


@check("connect and report a version-safe import")
def check_connection(arm):
    assert arm.is_connected, "serial port did not open"


@check("home the arm")
def check_home(arm):
    arm.home()
    status = arm.get_status(timeout=60)
    assert status is not None, "no status frame after homing"
    assert status.state == "Idle", f"expected Idle after homing, got {status.state}"


@check("parse a status frame")
def check_status(arm):
    status = arm.get_status(timeout=10)
    assert status is not None, "no parsable status frame"
    assert status.angle.joint1 is not None, "joint angles missing from the frame"
    assert status.cartesian.x is not None, "Cartesian pose missing from the frame"
    assert isinstance(status.motion_mode, bool)
    print(f"      state={status.state} pose={status.cartesian}")
    print(
        f"      joints 1-6: {[getattr(status.angle, f'joint{i}') for i in range(1, 7)]}"
    )


@check("move one joint and read the angle back")
def check_joint_move(arm):
    target = 20.0
    arm.set_joint_angle({1: target}, speed=SAFE_SPEED)
    status = arm.get_status(timeout=30)
    actual = status.angle.joint1
    assert actual is not None, "joint 1 angle not reported"
    # Regression guard: joint1 used to return joint 4's angle.
    assert abs(actual - target) < 3.0, (
        f"joint 1 reads {actual}, expected about {target}. "
        "If joint1 is reporting another joint, the accessor mapping is wrong."
    )
    arm.set_joint_angle({1: 0.0}, speed=SAFE_SPEED)


@check("point-to-point Cartesian move")
def check_p2p(arm):
    arm.set_tool_pose(*SAFE_POSE, speed=SAFE_SPEED)
    pose = arm.get_status(timeout=30).cartesian
    assert abs(pose.x - SAFE_POSE[0]) < 5.0, f"tool ended at x={pose.x}"


@check("linear interpolation")
def check_linear(arm):
    x, y, z = SAFE_POSE
    arm.set_tool_pose(x, y + 30, z, mode="linear", speed=SAFE_SPEED)
    arm.set_tool_pose(x, y, z, mode="linear", speed=SAFE_SPEED)


@check("door interpolation")
def check_door(arm):
    x, y, z = SAFE_POSE
    arm.set_door_lift_distance(20)
    arm.door_interpolation(x, y - 30, z, speed=SAFE_SPEED)
    arm.set_tool_pose(*SAFE_POSE, speed=SAFE_SPEED)


@check("circular interpolation")
def check_circular(arm):
    arm.set_tool_pose(*SAFE_POSE, speed=SAFE_SPEED)
    arm.circular_interpolation(0, -40, 40, is_cw=False, speed=SAFE_SPEED)
    arm.set_tool_pose(*SAFE_POSE, speed=SAFE_SPEED)


@check("set speed")
def check_speed(arm):
    assert arm.set_speed(SAFE_SPEED) is not False
    assert arm.set_speed(999999) is False, "out-of-range speed was accepted"


@check("select a tool type")
def check_tool_type(arm):
    assert arm.set_tool_type(WlkataMirobotTool.NO_TOOL) is not False
    assert arm.set_tool_type(99) is False, "unknown tool id was accepted"


@check("gripper open and close")
def check_gripper(arm):
    arm.set_tool_type(WlkataMirobotTool.GRIPPER)
    arm.gripper_open()
    time.sleep(1.5)
    arm.gripper_close()
    time.sleep(1.5)
    arm.set_gripper_spacing(15.0)
    time.sleep(1.5)
    arm.gripper_open()


@check("air pump suction, blowing and release")
def check_pump(arm):
    arm.set_tool_type(WlkataMirobotTool.SUCTION_CUP)
    arm.pump_suction()
    time.sleep(2)
    arm.pump_off()
    time.sleep(1)
    arm.pump_blowing()
    time.sleep(2)
    arm.pump_off()


@check("linear rail homing and motion")
def check_rail(arm):
    arm.home_slider()
    arm.set_slider_posi(50, speed=SAFE_SPEED)
    status = arm.get_status(timeout=30)
    assert status.angle.rail is not None, "rail position not reported"
    print(
        f"      rail at {status.slider if hasattr(status, 'slider') else arm.slider} mm"
    )
    arm.set_slider_posi(0, speed=SAFE_SPEED)


@check("return to zero")
def check_go_to_zero(arm):
    arm.go_to_zero()


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--port", default=None, help="serial port; probes if omitted")
    parser.add_argument("--debug", action="store_true", help="log every message")
    parser.add_argument("--gripper", action="store_true", help="test the gripper")
    parser.add_argument("--pump", action="store_true", help="test the air pump")
    parser.add_argument("--rail", action="store_true", help="test the linear rail")
    parser.add_argument(
        "--yes", action="store_true", help="skip the are-you-clear prompt"
    )
    args = parser.parse_args()

    print(__doc__.split("Safety")[0].strip())
    print()
    print("!! THE ARM WILL MOVE. Clear the workspace before continuing. !!")
    if not args.yes:
        try:
            if input("Type 'go' to start: ").strip().lower() != "go":
                print("Aborted.")
                return 1
        except (EOFError, KeyboardInterrupt):
            print("\nAborted.")
            return 1
    print()

    kwargs = {"debug": args.debug}
    if args.port:
        kwargs["portname"] = args.port
        kwargs["autofindport"] = False

    with WlkataMirobot(**kwargs) as arm:
        print(f"Connected on {arm.default_portname}\n")
        run_check(check_connection, arm)
        run_check(check_home, arm)
        run_check(check_status, arm)
        run_check(check_joint_move, arm)
        run_check(check_p2p, arm)
        run_check(check_linear, arm)
        run_check(check_door, arm)
        run_check(check_circular, arm)
        run_check(check_speed, arm)
        run_check(check_tool_type, arm)
        run_check(check_gripper, arm, enabled=args.gripper)
        run_check(check_pump, arm, enabled=args.pump)
        run_check(check_rail, arm, enabled=args.rail)
        run_check(check_go_to_zero, arm)

    passed = sum(1 for _, outcome in results if outcome == "PASS")
    failed = [name for name, outcome in results if outcome == "FAIL"]
    skipped = sum(1 for _, outcome in results if outcome == "SKIP")

    print()
    print(f"{passed} passed, {len(failed)} failed, {skipped} skipped")
    for name in failed:
        print(f"  FAILED: {name}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
