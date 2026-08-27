"""High-level G-code interface to a WLKATA Mirobot arm.

:class:`WlkataMirobot` is the class you use directly. It opens the serial
connection, translates method calls into the controller's G-code dialect, and
keeps a cached :class:`~wlkata_mirobot.wlkata_mirobot_status.MirobotStatus`
refreshed by :meth:`~WlkataMirobot.get_status`.

A minimal session::

    from wlkata_mirobot import WlkataMirobot

    with WlkataMirobot() as arm:      # auto-detects the serial port
        arm.home()                    # homing is required before any move
        arm.set_joint_angle({1: 90.0, 2: 30.0})
        arm.set_tool_pose(200, 0, 150)
        print(arm.pose)

Using the arm as a context manager (or calling
:meth:`~WlkataMirobot.disconnect`) makes sure the serial port is released.

Coordinate conventions
----------------------
* Joint angles are in degrees, joints numbered 1-6, plus joint 7 for the
  optional linear rail or conveyor (in millimetres).
* Cartesian poses are ``(x, y, z)`` in millimetres and ``(roll, pitch, yaw)``
  in degrees.

Error reporting
---------------
Unrecoverable conditions are reported through the module logger at ``ERROR``
level. The SDK's default handler turns such a record into ``SystemExit(-1)``.
To keep the log message but handle the failure yourself::

    from wlkata_mirobot.wlkata_mirobot_exceptions import (
        ExitOnExceptionStreamHandler,
    )

    ExitOnExceptionStreamHandler.exit_on_error = False
"""

from __future__ import annotations

import io
import logging
import math
import os
import re
import time
from collections.abc import Collection
from contextlib import AbstractContextManager
from enum import Enum
from importlib.resources import files as _resource_files
from pathlib import Path
from typing import Any, Dict, Optional, Union

from .wlkata_mirobot_exceptions import (  # noqa: F401  (re-exported for compatibility)
    ExitOnExceptionStreamHandler,
    MirobotAlarm,
    MirobotAmbiguousPort,
    MirobotError,
    MirobotReset,
    MirobotResetFileError,
    MirobotStatusError,
    MirobotVariableCommandError,
)
from .wlkata_mirobot_serial import WlkataMirobotSerial
from .wlkata_mirobot_status import MirobotAngles, MirobotCartesians, MirobotStatus

__all__ = ["WlkataMirobot", "WlkataMirobotTool"]

#: ``True`` on Windows (``os.name == 'nt'``).
os_is_nt = os.name == "nt"
#: ``True`` on Linux, macOS and other POSIX systems.
os_is_posix = os.name == "posix"

#: Regex matching one status frame, e.g.
#: ``<Idle,Angle(ABCDXYZ):0,0,0,0,0,0,0,Cartesian coordinate(XYZ RxRyRz):...>``
_STATUS_REGEX = re.compile(
    r"<([^,]*),"
    r"Angle\(ABCDXYZ\):([-\.\d,]*),"
    r"Cartesian coordinate\(XYZ RxRyRz\):([-.\d,]*),"
    r"Pump PWM:(\d+),"
    r"Valve PWM:(\d+),"
    r"Motion_MODE:(\d)>"
)

#: Regex a message must match to be accepted as a variable assignment (``$50=2``).
_VARIABLE_COMMAND_REGEX = re.compile(r"\$\d+=[\d\.]+")


class WlkataMirobotTool(Enum):
    """End effector mounted on the arm.

    Passed to :meth:`WlkataMirobot.set_tool_type`, which tells the controller
    which tool offset to apply.
    """

    #: No end effector.
    NO_TOOL = 0
    #: Vacuum suction cup driven by the air pump.
    SUCTION_CUP = 1
    #: Servo-driven parallel gripper.
    GRIPPER = 2
    #: Three-finger flexible claw.
    FLEXIBLE_CLAW = 3


class WlkataMirobot(AbstractContextManager):
    """Control a WLKATA Mirobot over a serial connection.

    The constructor opens the port (and, by default, auto-detects it), so the
    object is ready to use as soon as it exists. Remember that the arm must be
    homed with :meth:`home` before it will accept motion commands.
    """

    # -- air pump PWM values ------------------------------------------------
    #: PWM value that switches the air pump off.
    AIR_PUMP_OFF_PWM_VALUE = 0
    #: PWM value that makes the air pump blow.
    AIR_PUMP_BLOWING_PWM_VALUE = 500
    #: PWM value that makes the air pump suck.
    AIR_PUMP_SUCTION_PWM_VALUE = 1000

    # -- valve PWM values ---------------------------------------------------
    #: PWM value that closes the valve.
    VALVE_OFF_PWM_VALUE = 65
    #: PWM value that opens the valve (releases the vacuum).
    VALVE_ON_PWM_VALUE = 40

    # -- gripper PWM values -------------------------------------------------
    #: PWM value that fully opens the gripper.
    GRIPPER_OPEN_PWM_VALUE = 40
    #: PWM value that fully closes the gripper.
    GRIPPER_CLOSE_PWM_VALUE = 60

    # -- gripper geometry, in millimetres -----------------------------------
    #: Minimum opening between the gripper fingers.
    GRIPPER_SPACING_MIN = 0.0
    #: Maximum opening between the gripper fingers.
    GRIPPER_SPACING_MAX = 30.0
    #: Distance from the servo horn to the gripper's centre line.
    GRIPPER_LINK_A = 9.5
    #: Length of the gripper linkage.
    GRIPPER_LINK_B = 18.0
    #: Inward offset of the parallel fingers.
    GRIPPER_LINK_C = 3.0

    #: Highest speed, in mm/min, the controller accepts.
    MAX_SPEED = 3000
    #: Number of joints, not counting the optional rail (joint 7).
    JOINT_COUNT = 6

    def __init__(
        self,
        *device_args,
        portname: Optional[str] = None,
        debug: bool = False,
        connection_type: str = "serial",
        autoconnect: bool = True,
        autofindport: bool = True,
        exclusive: bool = True,
        default_speed: int = 2000,
        reset_file=None,
        wait_ok: bool = False,
        **device_kwargs,
    ) -> None:
        """Connect to a Mirobot.

        Parameters
        ----------
        *device_args, **device_kwargs:
            Extra positional and keyword arguments forwarded to
            :class:`~wlkata_mirobot.wlkata_mirobot_serial.WlkataMirobotSerial`.
        portname:
            Serial port, e.g. ``"COM3"`` or ``"/dev/ttyUSB0"``. When ``None``
            and ``autofindport`` is ``True``, every port is probed.
        debug:
            Log at ``DEBUG`` level, including every message sent and received.
        connection_type:
            Transport to use. Only ``"serial"`` (or ``"ser"``) is implemented.
        autoconnect:
            Whether to open the connection immediately.
        autofindport:
            Whether to probe the serial ports when ``portname`` is ``None``.
        exclusive:
            Forwarded to the serial layer; see
            :class:`~wlkata_mirobot.wlkata_mirobot_serial.DeviceSerial`.
        default_speed:
            Feed rate, in mm/min, used by motion commands that are not given an
            explicit speed.
        reset_file:
            Configuration used by :meth:`reset_configuration`. Accepts a string
            of newline-separated commands, a path, an open file, or any
            iterable of command strings. Defaults to the ``reset.xml`` shipped
            with this package.
        wait_ok:
            Default value for whether commands wait for the controller's ``ok``.

        Raises
        ------
        ValueError
            If ``connection_type`` names a transport that is not implemented.
        """
        self.logger = logging.getLogger(__name__)
        self.logger.setLevel(logging.DEBUG if debug else logging.ERROR)

        self.stream_handler = ExitOnExceptionStreamHandler()
        self.stream_handler.setLevel(logging.DEBUG if debug else logging.INFO)
        self.stream_handler.setFormatter(
            logging.Formatter("[Mirobot Init] [%(levelname)s] %(message)s")
        )
        self.logger.addHandler(self.stream_handler)

        self.device: Optional[WlkataMirobotSerial] = None
        self.default_portname: Optional[str] = portname

        if connection_type.lower() not in ("serial", "ser"):
            raise ValueError(
                f"Unsupported connection_type {connection_type!r}; "
                "only 'serial' is implemented."
            )

        # Map any extra positional arguments onto the serial class's parameter
        # names, skipping `self` and `mirobot` -- this object supplies both. Up
        # to 0.1.14 `self` was not skipped, so passing any positional argument
        # raised "got multiple values for argument 'self'". With it skipped,
        # WlkataMirobot("COM3") reaches the serial layer as its portname.
        init_fn = WlkataMirobotSerial.__init__
        arg_names = init_fn.__code__.co_varnames[2 : init_fn.__code__.co_argcount]
        args_dict: Dict[str, Any] = dict(zip(arg_names, device_args))
        args_dict.update(device_kwargs)
        # Only let the `portname` keyword win when it was actually given, so a
        # port passed positionally is not overwritten with None.
        if portname is not None or "portname" not in args_dict:
            args_dict["portname"] = portname
        args_dict.update(
            mirobot=self,
            exclusive=exclusive,
            debug=debug,
            logger=self.logger,
            autofindport=autofindport,
        )

        self.device = WlkataMirobotSerial(**args_dict)
        self.default_portname = self.device.default_portname

        self.stream_handler.setFormatter(
            logging.Formatter(f"[{self.default_portname}] [%(levelname)s] %(message)s")
        )

        if reset_file is None:
            reset_file = (
                _resource_files("wlkata_mirobot.resources")
                .joinpath("reset.xml")
                .read_text(encoding="utf-8")
            )
        self.reset_file = reset_file

        self._debug = debug
        #: PWM values :meth:`set_air_pump` accepts.
        self.pump_pwm_values = [
            self.AIR_PUMP_SUCTION_PWM_VALUE,
            self.AIR_PUMP_BLOWING_PWM_VALUE,
            self.AIR_PUMP_OFF_PWM_VALUE,
        ]
        #: PWM values :meth:`set_valve` accepts.
        self.valve_pwm_values = [
            self.VALVE_OFF_PWM_VALUE,
            self.VALVE_ON_PWM_VALUE,
        ]
        #: Feed rate, in mm/min, used when a motion command is given no speed.
        self.default_speed = default_speed
        #: Whether commands wait for the controller's ``ok`` by default.
        self.wait_ok = wait_ok
        #: Last known controller state; refreshed by :meth:`get_status`.
        self.status = MirobotStatus()
        #: End effector currently configured, see :meth:`set_tool_type`.
        self.tool = WlkataMirobotTool.NO_TOOL

        if autoconnect:
            self.connect()

    # -- lifecycle ----------------------------------------------------------

    def __enter__(self) -> "WlkataMirobot":
        """Enter a ``with`` block; returns the arm itself."""
        return self

    def __exit__(self, *exc) -> None:
        """Leave a ``with`` block, closing the serial connection."""
        self.disconnect()

    def __del__(self) -> None:
        """Close the serial connection when the object is garbage-collected."""
        try:
            self.disconnect()
        except Exception:  # pragma: no cover - interpreter shutdown is untestable
            pass

    def connect(self) -> None:
        """Open the serial connection to the controller."""
        self.device.connect()

    def disconnect(self) -> None:
        """Close the serial connection, if there is one."""
        if getattr(self, "device", None) is not None:
            self.device.disconnect()

    @property
    def is_connected(self) -> bool:
        """Whether the serial connection is open."""
        return self.device.is_connected

    @property
    def debug(self) -> bool:
        """Whether ``DEBUG``-level messages are logged."""
        return self._debug

    @debug.setter
    def debug(self, enable: bool) -> None:
        """Set the debug flag on the arm and on the serial layer."""
        self._debug = bool(enable)
        self.stream_handler.setLevel(logging.DEBUG if self._debug else logging.INFO)
        # Up to 0.1.14 this called a non-existent `setDebug` method.
        self.device.debug = self._debug

    # -- raw messaging ------------------------------------------------------

    def send_msg(
        self,
        msg: Union[str, bytes],
        var_command: bool = False,
        disable_debug: bool = False,
        terminator: str = os.linesep,
        wait_ok: Optional[bool] = None,
        wait_idle: bool = False,
    ):
        """Send a raw command to the controller.

        Parameters
        ----------
        msg:
            Command text. ``bytes`` are decoded as UTF-8.
        var_command:
            Whether ``msg`` must match the ``$<number>=<number>`` syntax. When
            it does not, a
            :class:`~wlkata_mirobot.wlkata_mirobot_exceptions.MirobotVariableCommandError`
            is reported.
        disable_debug:
            Suppress per-message debug logging for this call.
        terminator:
            Line separator appended to the message.
        wait_ok:
            Block until the controller answers ``ok``. ``None`` means "no".
        wait_idle:
            Block until the arm reports the ``Idle`` state.

        Returns
        -------
        bool or list of str
            The lines received when ``wait_ok`` is set, otherwise whether the
            write succeeded.

        Raises
        ------
        Exception
            If the arm is not connected.
        """
        if not self.is_connected:
            raise Exception("Mirobot is not Connected!")

        if isinstance(msg, bytes):
            msg = str(msg, "utf-8")
        msg = msg.strip()

        if var_command and not _VARIABLE_COMMAND_REGEX.fullmatch(msg):
            self.logger.error(
                MirobotVariableCommandError("Message is not a variable command: " + msg)
            )
            return False

        return self.device.send(
            msg,
            disable_debug=disable_debug,
            # Up to 0.1.14 this hard-coded `os.linesep`, so the `terminator`
            # argument was silently ignored.
            terminator=terminator,
            wait_ok=bool(wait_ok),
            wait_idle=bool(wait_idle),
        )

    # -- status -------------------------------------------------------------

    def send_cmd_get_status(self, disable_debug: bool = False) -> str:
        """Send the ``?`` status query and return the controller's raw reply."""
        self.send_msg("?", disable_debug=disable_debug, wait_ok=False, wait_idle=False)
        recv_str = self.device.serial_device.readline(timeout=0.10)
        self.logger.debug(f"[RECV] {recv_str}")
        return recv_str

    def get_status(
        self, disable_debug: bool = False, timeout: Optional[float] = None
    ) -> Optional[MirobotStatus]:
        """Query the controller and refresh :attr:`status`.

        Status frames are occasionally dropped or truncated on the serial link,
        so this retries until one parses.

        Parameters
        ----------
        disable_debug:
            Suppress per-message debug logging while polling.
        timeout:
            Give up after this many seconds and return ``None``. ``None`` (the
            default) retries forever, which is the historical behaviour.

        Returns
        -------
        MirobotStatus or None
            The parsed status, or ``None`` if ``timeout`` elapsed first.
        """
        t_start = time.monotonic()
        while True:
            msg_seg = self.send_cmd_get_status(disable_debug=disable_debug)
            if "<" in msg_seg and ">" in msg_seg:
                try:
                    parsed, status = self._parse_status(msg_seg)
                    if parsed:
                        self._set_status(status)
                        return status
                except Exception as exc:
                    self.logger.debug(f"Could not parse status frame: {exc}")

            if timeout is not None and (time.monotonic() - t_start) >= timeout:
                self.logger.warning(
                    f"No parsable status frame received within {timeout}s"
                )
                return None
            time.sleep(0.1)

    def _set_status(self, status: MirobotStatus) -> None:
        """Replace the cached status."""
        self.status = status

    def _parse_status(self, msg: str):
        """Parse one status frame into a :class:`MirobotStatus`.

        Parameters
        ----------
        msg:
            Raw text received from the controller. It may contain more than one
            line; the frame is located with a search rather than a full match.

        Returns
        -------
        tuple
            ``(True, status)`` on success, ``(False, None)`` otherwise.
        """
        regex_match = _STATUS_REGEX.search(msg)
        if not regex_match:
            self.logger.error(
                MirobotStatusError(f'Could not parse status message "{msg}"')
            )
            return False, None

        try:
            (
                state,
                angles,
                cartesians,
                pump_pwm,
                valve_pwm,
                motion_mode,
            ) = regex_match.groups()

            # The controller reports angles in ABCDXYZ order while the
            # dataclass fields are named after the G-code axis letters, hence
            # the 'xyzdabc' key order. See wlkata_mirobot_status for the map.
            return_angles = MirobotAngles(
                **dict(zip("xyzdabc", map(float, angles.split(","))))
            )
            return_cartesians = MirobotCartesians(*map(float, cartesians.split(",")))

            return_status = MirobotStatus(
                state,
                return_angles,
                return_cartesians,
                int(pump_pwm),
                int(valve_pwm),
                # Up to 0.1.14 this was `bool(motion_mode)` on the *string*
                # capture, so `bool("0")` made motion_mode always True.
                motion_mode == "1",
            )
            self.logger.info(
                f"state: {state} angle: {return_angles} cartesians: {return_cartesians}"
            )
            self.logger.info(
                f"pump_pwm: {pump_pwm}, valve_pwm: {valve_pwm}, "
                f"motion_mode: {motion_mode}"
            )
            return True, return_status
        except Exception as exception:
            self.logger.exception(
                MirobotStatusError(
                    f'Could not parse status message "{msg}" \n{exception}'
                ),
                exc_info=exception,
            )
            return False, None

    # -- homing -------------------------------------------------------------

    def home(self, has_slider: bool = False):
        """Home the arm. Required before any motion command.

        Parameters
        ----------
        has_slider:
            ``True`` when a linear rail (seventh axis) is fitted, so it is homed
            together with the arm.
        """
        return self.home_7axis() if has_slider else self.home_6axis()

    def home_slider(self):
        """Home only the linear rail (joint 7)."""
        return self.home_1axis(7)

    def home_1axis(self, axis_id: int):
        """Home a single axis.

        Parameters
        ----------
        axis_id:
            Axis to home, 1-6 for the arm's joints or 7 for the rail.

        Returns
        -------
        bool or list of str
            ``False`` if ``axis_id`` is out of range.
        """
        if (
            not isinstance(axis_id, int)
            or isinstance(axis_id, bool)
            or not 1 <= axis_id <= 7
        ):
            self.logger.error(
                ValueError(f"Axis id must be an integer from 1 to 7, got {axis_id!r}")
            )
            return False
        return self.send_msg(f"$h{axis_id}", wait_ok=False, wait_idle=True)

    def home_6axis(self):
        """Home the six arm joints simultaneously."""
        return self.send_msg("$h", wait_ok=False, wait_idle=True)

    def home_6axis_in_turn(self):
        """Home the six arm joints one after another."""
        return self.send_msg("$hh", wait_ok=False, wait_idle=True)

    def home_7axis(self):
        """Home the six arm joints together with the linear rail."""
        return self.send_msg("$h0", wait_ok=False, wait_idle=True)

    def unlock_all_axis(self):
        """Clear the lock the controller applies after an alarm."""
        return self.send_msg("M50", wait_ok=True, wait_idle=True)

    def go_to_zero(self):
        """Move every joint to its nominal zero position."""
        return self.send_msg(
            "M21 G90 G00 X0 Y0 Z0 A0 B0 C0 F2000", wait_ok=True, wait_idle=True
        )

    # -- configuration ------------------------------------------------------

    def set_speed(self, speed: int):
        """Set the feed rate used by subsequent motion commands.

        Parameters
        ----------
        speed:
            Feed rate in mm/min, from 1 to :attr:`MAX_SPEED`.

        Returns
        -------
        bool or list of str
            ``False`` if ``speed`` is out of range.
        """
        speed = int(speed)
        if not 0 < speed <= self.MAX_SPEED:
            self.logger.error(MirobotStatusError(f"Illegal movement speed {speed}"))
            return False
        return self.send_msg(f"F{speed}", wait_ok=None, wait_idle=None)

    def set_hard_limit(self, enable: bool):
        """Enable or disable the hardware limit switches (``$21``)."""
        return self.send_msg(f"$21={int(enable)}", var_command=True, wait_ok=None)

    def set_soft_limit(self, enable: bool):
        """Enable or disable the software joint limits (``$20``).

        .. warning::
            Disabling the soft limits lets the arm be commanded past its safe
            working envelope. Use with care.
        """
        return self.send_msg(f"$20={int(enable)}", var_command=True, wait_ok=None)

    def format_float_value(self, value):
        """Round a float to two decimals; anything else is returned unchanged."""
        if isinstance(value, float):
            return round(value, 2)
        return value

    def generate_args_string(self, instruction: str, pairings: Dict[str, Any]) -> str:
        """Build a G-code line from an instruction and its axis/value pairs.

        Pairs whose value is ``None`` are left out, so a move can address only
        the axes it cares about.

        Examples
        --------
        >>> arm.generate_args_string('M20 G90 G0', {'X': 1.0, 'Y': None, 'F': 2000})
        'M20 G90 G0 X1.0 F2000'
        """
        args = [
            f"{arg_key}{self.format_float_value(value)}"
            for arg_key, value in pairings.items()
            if value is not None
        ]
        return " ".join([instruction] + args)

    def _resolve_speed(self, speed) -> Optional[int]:
        """Fall back to :attr:`default_speed` and coerce to ``int``."""
        if not speed:
            speed = self.default_speed
        return int(speed) if speed else None

    # -- joint space motion -------------------------------------------------

    def set_joint_angle(
        self,
        joint_angles: Dict[int, Optional[float]],
        speed=None,
        is_relative: bool = False,
        wait_ok: Optional[bool] = None,
    ):
        """Move the joints to the given angles.

        Parameters
        ----------
        joint_angles:
            Mapping of joint number (1-6, or 7 for the rail) to angle in
            degrees. Joints left out of the mapping keep their current
            position. The mapping is **not** modified -- up to 0.1.14 this
            method filled the caller's dict with ``None`` entries.
        speed:
            Feed rate in mm/min; :attr:`default_speed` when omitted.
        is_relative:
            Treat the angles as offsets from the current position.
        wait_ok:
            Block until the controller answers ``ok``.

        Examples
        --------
        >>> arm.set_joint_angle({1: 90.0, 2: -30.0})
        """
        angles = {joint: joint_angles.get(joint) for joint in range(1, 8)}
        return self.go_to_axis(
            x=angles[1],
            y=angles[2],
            z=angles[3],
            a=angles[4],
            b=angles[5],
            c=angles[6],
            d=angles[7],
            is_relative=is_relative,
            speed=speed,
            wait_ok=wait_ok,
        )

    def go_to_axis(
        self,
        x=None,
        y=None,
        z=None,
        a=None,
        b=None,
        c=None,
        d=None,
        speed=None,
        is_relative: bool = False,
        wait_ok: Optional[bool] = True,
    ):
        """Move in joint space, addressing axes by their G-code letters.

        ``x``/``y``/``z`` are joints 1-3, ``a``/``b``/``c`` are joints 4-6, and
        ``d`` is the rail. Prefer :meth:`set_joint_angle`, which uses joint
        numbers and is harder to get wrong.
        """
        instruction = "M21 G91" if is_relative else "M21 G90"
        pairings = {
            "X": x,
            "Y": y,
            "Z": z,
            "A": a,
            "B": b,
            "C": c,
            "D": d,
            "F": self._resolve_speed(speed),
        }
        msg = self.generate_args_string(instruction, pairings)
        return self.send_msg(msg, wait_ok=wait_ok, wait_idle=True)

    def set_slider_posi(
        self, d, speed=None, is_relative: bool = False, wait_ok: Optional[bool] = True
    ):
        """Move the linear rail (joint 7).

        Parameters
        ----------
        d:
            Target position in millimetres, or an offset when ``is_relative``.
        """
        return self.go_to_axis(
            d=d, speed=speed, is_relative=is_relative, wait_ok=wait_ok
        )

    def set_conveyor_range(self, d_min: int = -30000, d_max: int = 30000) -> None:
        """Set the conveyor's travel limits, in millimetres.

        Both bounds are clamped to +/-30000. Up to 0.1.14 the upper bound was
        clamped into ``d_min`` by mistake, which silently corrupted the lower
        limit instead.
        """
        d_min = max(d_min, -30000)
        d_max = min(d_max, 30000)
        self.send_msg(f"$143={d_min}", wait_ok=True, wait_idle=True)
        self.send_msg(f"$133={d_max}", wait_ok=True, wait_idle=True)

    def set_conveyor_posi(
        self, d, speed=None, is_relative: bool = False, wait_ok: Optional[bool] = True
    ):
        """Move the conveyor belt, which shares the rail's seventh axis."""
        return self.go_to_axis(
            d=d, speed=speed, is_relative=is_relative, wait_ok=wait_ok
        )

    # -- Cartesian motion ---------------------------------------------------

    def set_tool_pose(
        self,
        x=None,
        y=None,
        z=None,
        roll=None,
        pitch=None,
        yaw=None,
        mode: str = "p2p",
        speed=None,
        is_relative: bool = False,
        wait_ok: Optional[bool] = True,
    ):
        """Move the tool centre point to a Cartesian pose.

        Parameters
        ----------
        x, y, z:
            Target position in millimetres. Axes left as ``None`` are unchanged.
        roll, pitch, yaw:
            Target orientation in degrees.
        mode:
            ``"p2p"`` for a point-to-point move (default) or ``"linear"`` for a
            straight-line move. Unknown values fall back to ``"p2p"``.
        speed:
            Feed rate in mm/min; :attr:`default_speed` when omitted.
        is_relative:
            Treat the pose as an offset from the current one.
        """
        if mode == "linear":
            return self.linear_interpolation(
                x=x,
                y=y,
                z=z,
                a=roll,
                b=pitch,
                c=yaw,
                speed=speed,
                is_relative=is_relative,
                wait_ok=wait_ok,
            )
        if mode != "p2p":
            self.logger.warning(f"Unknown motion mode {mode!r}; falling back to 'p2p'")
        return self.p2p_interpolation(
            x=x,
            y=y,
            z=z,
            a=roll,
            b=pitch,
            c=yaw,
            speed=speed,
            is_relative=is_relative,
            wait_ok=wait_ok,
        )

    def _cartesian_move(
        self, instruction: str, x, y, z, a, b, c, speed, is_relative, wait_ok
    ):
        """Shared body of the Cartesian interpolation commands."""
        if is_relative:
            instruction = instruction.replace("G90", "G91")
        pairings = {
            "X": x,
            "Y": y,
            "Z": z,
            "A": a,
            "B": b,
            "C": c,
            "F": self._resolve_speed(speed),
        }
        msg = self.generate_args_string(instruction, pairings)
        return self.send_msg(msg, wait_ok=wait_ok, wait_idle=True)

    def p2p_interpolation(
        self,
        x=None,
        y=None,
        z=None,
        a=None,
        b=None,
        c=None,
        speed=None,
        is_relative: bool = False,
        wait_ok: Optional[bool] = None,
    ):
        """Point-to-point move (``G0``): each joint takes its own shortest path.

        Fast, but the tool does not follow a predictable path through space.
        Use :meth:`linear_interpolation` when the path matters.
        """
        return self._cartesian_move(
            "M20 G90 G0", x, y, z, a, b, c, speed, is_relative, wait_ok
        )

    def linear_interpolation(
        self,
        x=None,
        y=None,
        z=None,
        a=None,
        b=None,
        c=None,
        speed=None,
        is_relative: bool = False,
        wait_ok: Optional[bool] = None,
    ):
        """Straight-line move (``G1``): the tool travels in a straight line."""
        return self._cartesian_move(
            "M20 G90 G1", x, y, z, a, b, c, speed, is_relative, wait_ok
        )

    def circular_interpolation(
        self,
        ex,
        ey,
        radius,
        is_cw: bool = True,
        speed=None,
        wait_ok: Optional[bool] = None,
    ):
        """Arc move in the XY plane, relative to the current position.

        Parameters
        ----------
        ex, ey:
            End point of the arc, relative to the current position, in mm.
        radius:
            Arc radius in millimetres. Must be at least half the distance to
            the end point, otherwise no arc exists.
        is_cw:
            ``True`` for a clockwise arc (``G02``), ``False`` for
            counter-clockwise (``G03``).
        speed:
            Feed rate in mm/min. Unlike the other motion commands this does
            *not* fall back to :attr:`default_speed`; omitting it leaves the
            controller's current feed rate in place.

        Returns
        -------
        bool or list of str
            ``False`` if the end point is unreachable with that radius.
        """
        distance = math.hypot(ex, ey)
        if distance > (radius * 2):
            self.logger.error(
                ValueError(
                    f"Circular interpolation error: end point is {distance:.2f}mm away, "
                    f"which a radius of {radius}mm cannot reach."
                )
            )
            return False

        instruction = "M20 G91 G02" if is_cw else "M20 G91 G03"
        pairings = {"X": ex, "Y": ey, "R": radius, "F": speed}
        msg = self.generate_args_string(instruction, pairings)
        return self.send_msg(msg, wait_ok=wait_ok, wait_idle=True)

    def set_door_lift_distance(self, lift_distance):
        """Set how high a door-style move lifts the tool (``$49``), in mm."""
        return self.send_msg(f"$49={lift_distance}", wait_ok=True, wait_idle=True)

    def door_interpolation(
        self,
        x=None,
        y=None,
        z=None,
        a=None,
        b=None,
        c=None,
        speed=None,
        is_relative: bool = False,
        wait_ok: Optional[bool] = None,
    ):
        """Door-style move (``G05``): lift, travel, then lower.

        Useful for pick-and-place, where the tool must clear obstacles between
        the two points. The lift height is set by :meth:`set_door_lift_distance`.
        """
        return self._cartesian_move(
            "M20 G90 G05", x, y, z, a, b, c, speed, is_relative, wait_ok
        )

    # -- end effectors ------------------------------------------------------

    def set_tool_type(
        self, tool: Union[WlkataMirobotTool, int], wait_ok: Optional[bool] = True
    ):
        """Tell the controller which end effector is fitted (``$50``).

        Parameters
        ----------
        tool:
            A :class:`WlkataMirobotTool` member, or its integer value.

        Returns
        -------
        bool or list of str
            ``False`` if ``tool`` is not a recognised tool.
        """
        try:
            tool = WlkataMirobotTool(tool)
        except ValueError:
            self.logger.error(ValueError(f"Unknown tool {tool!r}"))
            return False

        self.tool = tool
        self.logger.info(f"set tool {tool.name}")
        return self.send_msg(f"$50={tool.value}", wait_ok=wait_ok, wait_idle=True)

    def set_tool_offset(
        self, offset_x, offset_y, offset_z, wait_ok: Optional[bool] = True
    ):
        """Set the tool coordinate frame offset (``$46``/``$47``/``$48``), in mm."""
        ret_x = self.send_msg(f"$46={offset_x}", wait_ok=wait_ok, wait_idle=True)
        ret_y = self.send_msg(f"$47={offset_y}", wait_ok=wait_ok, wait_idle=True)
        ret_z = self.send_msg(f"$48={offset_z}", wait_ok=wait_ok, wait_idle=True)
        return ret_x and ret_y and ret_z

    def pump_suction(self):
        """Run the air pump in suction mode (pick up)."""
        return self.set_air_pump(self.AIR_PUMP_SUCTION_PWM_VALUE)

    def pump_blowing(self):
        """Run the air pump in blowing mode."""
        return self.set_air_pump(self.AIR_PUMP_BLOWING_PWM_VALUE)

    def pump_on(self, is_suction: bool = True):
        """Turn the air pump on.

        Parameters
        ----------
        is_suction:
            ``True`` to suck (pick up), ``False`` to blow.
        """
        if is_suction:
            return self.pump_suction()
        return self.pump_blowing()

    def pump_off(self) -> None:
        """Turn the pump off and pulse the valve to release the vacuum.

        The valve is held open for one second so the part actually drops before
        the vacuum circuit closes again.
        """
        self.set_air_pump(self.AIR_PUMP_OFF_PWM_VALUE, wait_ok=False)
        self.set_valve(self.VALVE_ON_PWM_VALUE, wait_ok=False)
        time.sleep(1)
        self.set_valve(self.VALVE_OFF_PWM_VALUE, wait_ok=False)

    def set_air_pump(self, pwm, wait_ok: Optional[bool] = None):
        """Drive the air pump with a raw PWM value.

        Parameters
        ----------
        pwm:
            One of :attr:`pump_pwm_values`. Anything else is refused and the
            pump is switched off instead.
        """
        if pwm not in self.pump_pwm_values:
            self.logger.error(
                ValueError(
                    f"pwm must be one of these values: {self.pump_pwm_values}. "
                    f"Was given {pwm}."
                )
            )
            pwm = self.AIR_PUMP_OFF_PWM_VALUE
        return self.send_msg(f"M3S{pwm}", wait_ok=wait_ok, wait_idle=True)

    def set_valve(self, pwm, wait_ok: Optional[bool] = None):
        """Drive the valve with a raw PWM value.

        Parameters
        ----------
        pwm:
            One of :attr:`valve_pwm_values`. Anything else is refused and the
            valve is closed instead.
        """
        if pwm not in self.valve_pwm_values:
            self.logger.error(
                ValueError(
                    f"pwm must be one of these values: {self.valve_pwm_values}. "
                    f"Was given {pwm}."
                )
            )
            pwm = self.VALVE_OFF_PWM_VALUE
        return self.send_msg(f"M4E{pwm}", wait_ok=wait_ok, wait_idle=True)

    def gripper_inverse_kinematic(self, spacing_mm: float) -> float:
        """Return the servo angle, in degrees, that opens the fingers by ``spacing_mm``.

        The gripper is a four-bar linkage: each finger sits half the opening
        away from the centre line, offset by :attr:`GRIPPER_LINK_C` and
        :attr:`GRIPPER_LINK_A`, and driven through a link of length
        :attr:`GRIPPER_LINK_B`.
        """
        d1 = (spacing_mm / 2) + self.GRIPPER_LINK_C - self.GRIPPER_LINK_A
        return math.degrees(math.asin(d1 / self.GRIPPER_LINK_B))

    def set_gripper_spacing(self, spacing_mm: float):
        """Open the gripper fingers to a given distance, in millimetres.

        The value is clamped to :attr:`GRIPPER_SPACING_MIN` ...
        :attr:`GRIPPER_SPACING_MAX`, converted to a servo angle by
        :meth:`gripper_inverse_kinematic`, then mapped onto the servo's PWM
        range.
        """
        spacing_mm = max(
            self.GRIPPER_SPACING_MIN, min(self.GRIPPER_SPACING_MAX, spacing_mm)
        )
        theta = self.gripper_inverse_kinematic(spacing_mm)
        angle_min = self.gripper_inverse_kinematic(self.GRIPPER_SPACING_MIN)
        angle_max = self.gripper_inverse_kinematic(self.GRIPPER_SPACING_MAX)

        ratio = (theta - angle_min) / (angle_max - angle_min)
        pwm = int(
            self.GRIPPER_CLOSE_PWM_VALUE
            + ratio * (self.GRIPPER_OPEN_PWM_VALUE - self.GRIPPER_CLOSE_PWM_VALUE)
        )
        return self.set_gripper(pwm)

    def gripper_open(self):
        """Open the gripper fully."""
        return self.set_gripper(self.GRIPPER_OPEN_PWM_VALUE)

    def gripper_close(self):
        """Close the gripper fully."""
        return self.set_gripper(self.GRIPPER_CLOSE_PWM_VALUE)

    def set_gripper(self, pwm, wait_ok: Optional[bool] = None):
        """Drive the gripper servo with a raw PWM value.

        Parameters
        ----------
        pwm:
            PWM value, clamped between :attr:`GRIPPER_OPEN_PWM_VALUE` and
            :attr:`GRIPPER_CLOSE_PWM_VALUE`. A ``bool`` is accepted as a
            shorthand: ``True`` closes, ``False`` opens.
        """
        if isinstance(pwm, bool):
            pwm = self.GRIPPER_CLOSE_PWM_VALUE if pwm else self.GRIPPER_OPEN_PWM_VALUE
        pwm = int(pwm)

        lower = min(self.GRIPPER_OPEN_PWM_VALUE, self.GRIPPER_CLOSE_PWM_VALUE)
        upper = max(self.GRIPPER_OPEN_PWM_VALUE, self.GRIPPER_CLOSE_PWM_VALUE)
        pwm = max(lower, min(upper, pwm))

        return self.send_msg(f"M3S{pwm}", wait_ok=wait_ok, wait_idle=True)

    # -- calibration and configuration files --------------------------------

    def start_calibration(self, wait_ok: Optional[bool] = None):
        """Put the controller into calibration mode (``M40``)."""
        return self.send_msg("M40", wait_ok=wait_ok)

    def finish_calibration(self, wait_ok: Optional[bool] = None):
        """Leave calibration mode and store the result (``M41``)."""
        return self.send_msg("M41", wait_ok=wait_ok)

    def reset_configuration(self, reset_file=None, wait_ok: Optional[bool] = None):
        """Replay a configuration file, restoring the controller's settings.

        Parameters
        ----------
        reset_file:
            One of: a string or ``bytes`` containing newline-separated
            commands; a path to such a file; an open file object; or any
            iterable of command strings. Defaults to :attr:`reset_file`.
        wait_ok:
            Block until the controller answers ``ok`` for each command.

        Returns
        -------
        dict
            Mapping of each command sent to the controller's response.
        """
        output: Dict[str, Any] = {}

        def send_each_line(file_lines) -> None:
            for line in file_lines:
                output[line] = self.send_msg(line, var_command=True, wait_ok=wait_ok)

        reset_file = reset_file if reset_file else self.reset_file

        if (isinstance(reset_file, str) and "\n" in reset_file) or (
            isinstance(reset_file, bytes) and b"\n" in reset_file
        ):
            send_each_line(reset_file.splitlines())

        elif isinstance(reset_file, (str, Path)):
            if not os.path.exists(reset_file):
                self.logger.error(
                    # Up to 0.1.14 this string was missing its `f` prefix and
                    # printed a literal "{reset_file}".
                    MirobotResetFileError(
                        f"Reset file not found or reachable: {reset_file}"
                    )
                )
                return output
            with open(reset_file, "r") as f:
                send_each_line(f.readlines())

        # `typing.TextIO`/`BinaryIO` were used here up to 0.1.14, but they are
        # typing constructs that no real file object is an instance of, so this
        # branch never ran.
        elif isinstance(reset_file, io.IOBase):
            send_each_line(reset_file.readlines())

        elif isinstance(reset_file, Collection):
            send_each_line(reset_file)

        else:
            self.logger.error(
                MirobotResetFileError(
                    f"Unable to handle reset file of type: {type(reset_file)}"
                )
            )

        return output

    # -- cached state -------------------------------------------------------

    @property
    def state(self) -> str:
        """Controller state string, e.g. ``"Idle"`` or ``"Run"``.

        Reads the cached :attr:`status`; call :meth:`get_status` to refresh it.
        """
        return self.status.state

    @property
    def cartesian(self) -> MirobotCartesians:
        """Cached tool centre point pose."""
        return self.status.cartesian

    @property
    def pose(self) -> MirobotCartesians:
        """Cached tool centre point pose. Alias of :attr:`cartesian`."""
        return self.cartesian

    @property
    def angle(self) -> MirobotAngles:
        """Cached joint angles."""
        return self.status.angle

    @property
    def slider(self) -> Optional[float]:
        """Cached position of the linear rail (joint 7), in millimetres."""
        return self.status.angle.d

    @property
    def conveyor(self) -> Optional[float]:
        """Cached conveyor position, in millimetres. Shares the rail's axis."""
        return self.status.angle.d

    @property
    def valve_pwm(self) -> Optional[int]:
        """Cached PWM value driving the valve."""
        return self.status.valve_pwm

    @property
    def pump_pwm(self) -> Optional[int]:
        """Cached PWM value driving the air pump."""
        return self.status.pump_pwm

    @property
    def gripper_pwm(self) -> Optional[int]:
        """Cached PWM value driving the gripper servo.

        The gripper shares the pump's ``M3S`` PWM channel, so this reports the
        same register as :attr:`pump_pwm`.
        """
        return self.status.pump_pwm

    @property
    def motion_mode(self) -> bool:
        """Cached motion mode: ``False`` for Cartesian, ``True`` for joint."""
        return self.status.motion_mode
