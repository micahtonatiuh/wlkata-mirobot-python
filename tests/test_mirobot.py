"""Tests for the high-level G-code interface."""

import io
import os

import pytest

from wlkata_mirobot import WlkataMirobot, WlkataMirobotTool


class TestConnection:
    def test_reset_file_ships_with_the_package(self, arm):
        # Loaded through importlib.resources.files(); read_text() is deprecated.
        assert "$" in arm.reset_file

    def test_unknown_transport_is_rejected_clearly(self):
        # Used to fail later with a cryptic NameError about default_portname.
        with pytest.raises(ValueError, match="Unsupported connection_type"):
            WlkataMirobot(portname="COM_TEST", connection_type="bluetooth")

    def test_context_manager_releases_the_port(self):
        with WlkataMirobot(portname="COM_TEST", autofindport=False) as robot:
            assert robot.is_connected is True
        assert robot.is_connected is False

    def test_extra_positional_arguments_are_forwarded(self):
        # co_varnames used to include `self`, so any positional argument raised
        # "got multiple values for argument 'self'".
        robot = WlkataMirobot("COM_TEST", autofindport=False)
        assert robot.default_portname == "COM_TEST"
        robot.disconnect()


class TestGcodeGeneration:
    def test_none_values_are_left_out(self, arm):
        assert (
            arm.generate_args_string("M20 G90 G0", {"X": 1.0, "Y": None, "F": 2000})
            == "M20 G90 G0 X1.0 F2000"
        )

    def test_floats_are_rounded_to_two_decimals(self, arm):
        assert arm.generate_args_string("G0", {"X": 1.23456}) == "G0 X1.23"

    def test_joint_move(self, arm, port):
        arm.set_joint_angle({1: 90.0, 2: -30.0})
        assert port.sent()[-1] == "M21 G90 X90.0 Y-30.0 F2000"

    def test_relative_joint_move(self, arm, port):
        arm.set_joint_angle({1: 5.0}, is_relative=True)
        assert port.sent()[-1] == "M21 G91 X5.0 F2000"

    def test_set_joint_angle_does_not_mutate_its_argument(self, arm):
        targets = {1: 10.0}
        arm.set_joint_angle(targets)
        assert targets == {1: 10.0}

    def test_p2p_move(self, arm, port):
        arm.set_tool_pose(200, 20, 230)
        assert port.sent()[-1] == "M20 G90 G0 X200 Y20 Z230 F2000"

    def test_linear_move(self, arm, port):
        arm.set_tool_pose(200, 0, 150, mode="linear", speed=1500)
        assert port.sent()[-1] == "M20 G90 G1 X200 Y0 Z150 F1500"

    def test_relative_move(self, arm, port):
        arm.set_tool_pose(1, 2, 3, is_relative=True)
        assert port.sent()[-1] == "M20 G91 G0 X1 Y2 Z3 F2000"

    def test_orientation_is_passed_through(self, arm, port):
        arm.set_tool_pose(150, -20, 230, roll=30.0, pitch=0, yaw=45.0)
        assert port.sent()[-1] == "M20 G90 G0 X150 Y-20 Z230 A30.0 B0 C45.0 F2000"

    def test_unknown_mode_falls_back_to_p2p(self, arm, port):
        arm.set_tool_pose(1, 2, 3, mode="nonsense")
        assert port.sent()[-1].startswith("M20 G90 G0")

    def test_door_move(self, arm, port):
        arm.door_interpolation(x=5, is_relative=True)
        assert port.sent()[-1] == "M20 G91 G05 X5 F2000"

    def test_clockwise_arc(self, arm, port):
        arm.circular_interpolation(10, 0, 20)
        assert port.sent()[-1] == "M20 G91 G02 X10 Y0 R20"

    def test_counter_clockwise_arc(self, arm, port):
        arm.circular_interpolation(10, 0, 20, is_cw=False)
        assert port.sent()[-1] == "M20 G91 G03 X10 Y0 R20"

    def test_unreachable_arc_is_refused(self, arm):
        # The end point is 100mm away; a 5mm radius cannot span it.
        assert arm.circular_interpolation(100, 0, 5) is False

    @pytest.mark.parametrize(
        ("call", "expected"),
        [
            ("home_6axis", "$h"),
            ("home_6axis_in_turn", "$hh"),
            ("home_7axis", "$h0"),
            ("home_slider", "$h7"),
            ("unlock_all_axis", "M50"),
        ],
    )
    def test_homing_commands(self, arm, port, call, expected):
        getattr(arm, call)()
        assert port.sent()[-1] == expected

    def test_home_selects_the_seven_axis_routine(self, arm, port):
        arm.home(has_slider=True)
        assert port.sent()[-1] == "$h0"


class TestRawMessaging:
    def test_terminator_argument_is_honoured(self, arm, port):
        # Up to 0.1.14 the terminator was hard-coded to os.linesep, so this
        # argument did nothing.
        arm.send_msg("M50", terminator="\n")
        assert port.written[-1] == b"M50\n"

    def test_default_terminator_is_the_platform_one(self, arm, port):
        arm.send_msg("M50")
        assert port.written[-1] == f"M50{os.linesep}".encode()

    def test_bytes_are_accepted(self, arm, port):
        arm.send_msg(b"M50")
        assert port.sent()[-1] == "M50"

    def test_sending_while_disconnected_raises(self, arm):
        arm.disconnect()
        with pytest.raises(Exception, match="not Connected"):
            arm.send_msg("M50")


class TestStatusParsing:
    def test_state_and_pose(self, arm):
        status = arm.get_status(timeout=2)
        assert status is not None
        assert status.state == "Idle"
        assert status.cartesian.x == 10.0
        assert status.cartesian.yaw == 60.0

    def test_joint_angles_map_to_the_right_joints(self, arm):
        status = arm.get_status(timeout=2)
        # Frame carries ABCDXYZ = 1..7, so joint 1 (G-code X) is 5.
        assert status.angle.joint1 == 5.0
        assert status.angle.a1 == 5.0
        assert status.angle.rail == 4.0

    def test_motion_mode_zero_parses_as_false(self, arm):
        # Up to 0.1.14 this was bool("0"), which is True, so Cartesian mode was
        # never reported.
        assert arm.get_status(timeout=2).motion_mode is False

    def test_motion_mode_one_parses_as_true(self, arm, port):
        port.status_frame = (
            b"<Run,Angle(ABCDXYZ):0,0,0,0,0,0,0,"
            b"Cartesian coordinate(XYZ RxRyRz):0,0,0,0,0,0,"
            b"Pump PWM:0,Valve PWM:65,Motion_MODE:1>\r\n"
        )
        assert arm.get_status(timeout=2).motion_mode is True

    def test_pwm_values_are_integers(self, arm):
        status = arm.get_status(timeout=2)
        assert status.pump_pwm == 0
        assert status.valve_pwm == 65

    def test_cached_properties_follow_the_last_query(self, arm):
        arm.get_status(timeout=2)
        assert arm.state == "Idle"
        assert arm.pose.x == 10.0
        assert arm.angle.joint1 == 5.0
        assert arm.slider == arm.conveyor == 4.0
        assert arm.motion_mode is False

    def test_unparsable_frame_is_reported(self, arm):
        assert arm._parse_status("<garbage>") == (False, None)

    def test_get_status_gives_up_after_its_timeout(self, arm, monkeypatch):
        monkeypatch.setattr(arm, "send_cmd_get_status", lambda disable_debug=False: "")
        assert arm.get_status(timeout=0.1) is None


class TestValidation:
    @pytest.mark.parametrize("speed", [0, -100, 3001])
    def test_out_of_range_speed_is_refused(self, arm, speed):
        assert arm.set_speed(speed) is False

    def test_valid_speed_is_sent(self, arm, port):
        arm.set_speed(1000)
        assert port.sent()[-1] == "F1000"

    @pytest.mark.parametrize("axis", [0, 8, -1, True])
    def test_bad_axis_id_is_refused(self, arm, axis):
        # `True` matters: isinstance(True, int) is True in Python.
        assert arm.home_1axis(axis) is False

    def test_variable_command_syntax_is_enforced(self, arm):
        assert arm.send_msg("not a variable", var_command=True) is False

    def test_valid_variable_command_passes(self, arm, port):
        arm.set_hard_limit(True)
        assert port.sent()[-1] == "$21=1"


class TestTools:
    def test_enum_member_selects_the_tool(self, arm, port):
        arm.set_tool_type(WlkataMirobotTool.SUCTION_CUP)
        assert arm.tool is WlkataMirobotTool.SUCTION_CUP
        assert port.sent()[-1] == "$50=1"

    def test_plain_integer_is_accepted(self, arm, port):
        arm.set_tool_type(2)
        assert arm.tool is WlkataMirobotTool.GRIPPER
        assert port.sent()[-1] == "$50=2"

    def test_unknown_tool_is_refused(self, arm):
        assert arm.set_tool_type(99) is False

    def test_tool_offset_sets_all_three_axes(self, arm, port):
        arm.set_tool_offset(0, 0, -20.0)
        assert port.sent()[-3:] == ["$46=0", "$47=0", "$48=-20.0"]


class TestPumpAndValve:
    def test_suction_and_blowing(self, arm, port):
        arm.pump_suction()
        assert port.sent()[-1] == f"M3S{arm.AIR_PUMP_SUCTION_PWM_VALUE}"
        arm.pump_blowing()
        assert port.sent()[-1] == f"M3S{arm.AIR_PUMP_BLOWING_PWM_VALUE}"

    def test_pump_off_pulses_the_valve(self, arm, port):
        arm.pump_off()
        assert port.sent()[-3:] == [
            f"M3S{arm.AIR_PUMP_OFF_PWM_VALUE}",
            f"M4E{arm.VALVE_ON_PWM_VALUE}",
            f"M4E{arm.VALVE_OFF_PWM_VALUE}",
        ]

    def test_invalid_pump_pwm_falls_back_to_off(self, arm, port):
        arm.set_air_pump(12345)
        assert port.sent()[-1] == f"M3S{arm.AIR_PUMP_OFF_PWM_VALUE}"

    def test_invalid_valve_pwm_falls_back_to_closed(self, arm, port):
        arm.set_valve(12345)
        assert port.sent()[-1] == f"M4E{arm.VALVE_OFF_PWM_VALUE}"


class TestGripper:
    def test_spacing_endpoints_map_to_the_pwm_endpoints(self, arm, port):
        arm.set_gripper_spacing(arm.GRIPPER_SPACING_MIN)
        assert port.sent()[-1] == f"M3S{arm.GRIPPER_CLOSE_PWM_VALUE}"
        arm.set_gripper_spacing(arm.GRIPPER_SPACING_MAX)
        assert port.sent()[-1] == f"M3S{arm.GRIPPER_OPEN_PWM_VALUE}"

    def test_spacing_is_clamped_rather_than_raising(self, arm):
        # Out of range would otherwise reach math.asin() with |x| > 1.
        arm.set_gripper_spacing(999)
        arm.set_gripper_spacing(-999)

    def test_inverse_kinematics_is_monotonic(self, arm):
        angles = [arm.gripper_inverse_kinematic(mm) for mm in (0, 10, 20, 30)]
        assert angles == sorted(angles)

    def test_booleans_are_a_shorthand(self, arm, port):
        arm.set_gripper(True)
        assert port.sent()[-1] == f"M3S{arm.GRIPPER_CLOSE_PWM_VALUE}"
        arm.set_gripper(False)
        assert port.sent()[-1] == f"M3S{arm.GRIPPER_OPEN_PWM_VALUE}"

    def test_raw_pwm_is_clamped(self, arm, port):
        arm.set_gripper(9999)
        assert port.sent()[-1] == f"M3S{arm.GRIPPER_CLOSE_PWM_VALUE}"


class TestRailAndConveyor:
    def test_rail_move(self, arm, port):
        arm.set_slider_posi(300, speed=2000)
        assert port.sent()[-1] == "M21 G90 D300 F2000"

    def test_relative_rail_move(self, arm, port):
        arm.set_slider_posi(50, is_relative=True)
        assert port.sent()[-1] == "M21 G91 D50 F2000"

    def test_conveyor_range_clamps_both_bounds(self, arm, port):
        # Up to 0.1.14 the upper bound was clamped into d_min by mistake.
        arm.set_conveyor_range(-99999, 99999)
        assert port.sent()[-2:] == ["$143=-30000", "$133=30000"]

    def test_conveyor_range_keeps_values_in_range(self, arm, port):
        arm.set_conveyor_range(-500, 500)
        assert port.sent()[-2:] == ["$143=-500", "$133=500"]


class TestResetConfiguration:
    def test_accepts_a_multiline_string(self, arm):
        assert set(arm.reset_configuration("$1=1\n$2=2")) == {"$1=1", "$2=2"}

    def test_accepts_a_list_of_commands(self, arm):
        assert "$3=3" in arm.reset_configuration(["$3=3"])

    def test_accepts_an_open_file(self, arm):
        # Used to be checked against typing.TextIO, which no file object is an
        # instance of, so this branch never ran.
        result = arm.reset_configuration(io.StringIO("$1=1\n$2=2\n"))
        assert set(result) == {"$1=1\n", "$2=2\n"}

    def test_missing_path_is_reported_not_crashed(self, arm):
        assert arm.reset_configuration("/definitely/not/here.xml") == {}

    def test_unsupported_type_is_reported(self, arm):
        assert arm.reset_configuration(12345) == {}
