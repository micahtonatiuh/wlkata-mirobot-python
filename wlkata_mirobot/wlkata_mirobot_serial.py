"""Serial transport for the WLKATA Mirobot.

Two layers live here:

* :class:`DeviceSerial` -- a thin wrapper around :class:`serial.Serial` that
  adds logging, a bounded :meth:`~DeviceSerial.readline`, and error handling.
* :class:`WlkataMirobotSerial` -- the protocol layer that
  :class:`~wlkata_mirobot.WlkataMirobot` talks to. It knows how to auto-detect
  a Mirobot on the machine's serial ports, how to wait for the controller's
  ``ok`` acknowledgement, and how to block until the arm goes back to ``Idle``.

Normal user code does not construct these directly -- ``WlkataMirobot()`` does
it for you.
"""

from __future__ import annotations

import logging
import os
import time
from typing import List, Optional

import serial
import serial.tools.list_ports as lp

from .wlkata_mirobot_exceptions import (
    ExitOnExceptionStreamHandler,
    MirobotAlarm,
    MirobotAmbiguousPort,
    MirobotError,
    MirobotReset,
    SerialDeviceCloseError,
    SerialDeviceOpenError,
    SerialDeviceReadError,
    SerialDeviceWriteError,
)

__all__ = ["DeviceSerial", "WlkataMirobotSerial"]

#: ``True`` on Windows (``os.name == 'nt'``).
os_is_nt = os.name == "nt"
#: ``True`` on Linux, macOS and other POSIX systems.
os_is_posix = os.name == "posix"

#: Baud rate the Mirobot controller uses.
DEFAULT_BAUDRATE = 115200
#: Number of stop bits the Mirobot controller uses.
DEFAULT_STOPBITS = 1
#: Read timeout, in seconds, applied to the underlying serial port.
DEFAULT_TIMEOUT = 0.2
#: Strings that identify a Mirobot in the banner it prints after a reset.
MIROBOT_BANNER_MARKERS = ("WLKATA", "Qinnew")
#: How long :meth:`WlkataMirobotSerial.wait_until_idle` waits for the controller
#: to leave ``Idle`` before deciding the command moved nothing. See that method
#: for why waiting for ``Idle`` alone is not enough.
MOTION_START_TIMEOUT = 0.5


class DeviceSerial:
    """A serial port with logging, bounded reads, and friendly error reporting."""

    def __init__(
        self,
        portname: Optional[str] = None,
        baudrate: int = DEFAULT_BAUDRATE,
        stopbits: int = DEFAULT_STOPBITS,
        timeout: float = DEFAULT_TIMEOUT,
        exclusive: bool = False,
        debug: bool = False,
    ) -> None:
        """Configure a serial port. The port is not opened until :meth:`open`.

        Parameters
        ----------
        portname:
            Port to connect to, e.g. ``"COM3"`` on Windows or
            ``"/dev/ttyUSB0"`` on Linux.
        baudrate:
            Connection baud rate. The Mirobot controller uses 115200.
        stopbits:
            Number of stop bits.
        timeout:
            Read timeout in seconds, passed to :class:`serial.Serial`.

            .. note::
                Up to release 0.1.14 this value was coerced with ``int()``, so
                the default of ``0.2`` collapsed to ``0`` and every read became
                non-blocking, which made :meth:`readline` busy-wait. It is now
                kept as a float.
        exclusive:
            Requested exclusive access to the port. Recorded but not enforced:
            Windows always locks serial ports, and enabling POSIX exclusive mode
            here would stop a second :class:`DeviceSerial` from reopening a port
            the same process already holds. Kept for API compatibility.
        debug:
            Whether to log at ``DEBUG`` level instead of ``INFO``.
        """
        self.portname = str(portname)
        self.baudrate = int(baudrate)
        self.stopbits = int(stopbits)
        self.timeout = float(timeout)
        self.exclusive = exclusive
        self._debug = debug

        self.logger = logging.getLogger(__name__)
        # Only open the logger up to DEBUG when asked. Up to 0.1.14 this was
        # always DEBUG, so a host application's own handlers saw every message
        # the SDK logged even with debug off.
        self.logger.setLevel(logging.DEBUG if self._debug else logging.INFO)
        self.stream_handler = ExitOnExceptionStreamHandler()
        self.stream_handler.setLevel(logging.DEBUG if self._debug else logging.INFO)
        self.stream_handler.setFormatter(
            logging.Formatter(f"[{self.portname}] [%(levelname)s] %(message)s")
        )
        self.logger.addHandler(self.stream_handler)

        self.serialport = serial.Serial()
        self._is_open = False

    def __del__(self) -> None:
        """Close the port when the object is garbage-collected."""
        try:
            self.close()
        except Exception:  # pragma: no cover - interpreter shutdown is untestable
            # __del__ must never propagate; during shutdown the modules it needs
            # may already be gone.
            pass

    @property
    def debug(self) -> bool:
        """Whether ``DEBUG``-level messages are logged."""
        return self._debug

    @debug.setter
    def debug(self, value: bool) -> None:
        """Set the debug flag and update the log handler's level accordingly."""
        self._debug = bool(value)
        self.logger.setLevel(logging.DEBUG if self._debug else logging.INFO)
        self.stream_handler.setLevel(logging.DEBUG if self._debug else logging.INFO)

    @property
    def is_open(self) -> bool:
        """Whether the serial port is currently open."""
        self._is_open = self.serialport.is_open
        return self._is_open

    def _set_read_timeout(self, value: float) -> None:
        """Set the port's read timeout, skipping the reconfigure if unchanged."""
        if self.serialport.timeout != value:
            self.serialport.timeout = value

    def readline(self, timeout: float = 0.1) -> str:
        """Read from the port for up to ``timeout`` seconds and return the text.

        Everything that arrives within the window is concatenated, decoded as
        UTF-8 (undecodable bytes are dropped) and stripped. The controller can
        answer with more than one line, so this deliberately keeps reading until
        the budget runs out instead of stopping at the first newline.

        Each underlying read is capped at the remaining budget, so this never
        blocks meaningfully longer than ``timeout``.

        Parameters
        ----------
        timeout:
            How long to keep reading, in seconds.

        Returns
        -------
        str
            Whatever was received, or ``""`` if the port is closed or nothing
            arrived.
        """
        t_start = time.monotonic()
        chunks: List[bytes] = []

        while self.is_open:
            remaining = timeout - (time.monotonic() - t_start)
            if remaining <= 0:
                break
            self._set_read_timeout(min(self.timeout, remaining))
            try:
                chunk = self.serialport.readline()
            except Exception as exc:
                self.logger.exception(SerialDeviceReadError(exc))
                break
            if chunk:
                chunks.append(chunk)

        return b"".join(chunks).decode("utf-8", "ignore").strip()

    def open(self) -> bool:
        """Open the serial port.

        Returns
        -------
        bool
            ``True`` if the port is open when this returns (including when it
            was already open), ``False`` if opening failed.
        """
        if self.is_open:
            return True

        self.serialport.port = self.portname
        self.serialport.baudrate = self.baudrate
        self.serialport.stopbits = self.stopbits
        self.serialport.timeout = self.timeout

        try:
            self.logger.debug("Welcome to the WLKATA Mirobot Python SDK")
            self.logger.debug(f"- opening port {self.portname}")
            self.serialport.open()
            self._is_open = True
            self.logger.debug(f"- port {self.portname} opened successfully")
            # The controller reboots when the port opens; give its bootloader
            # time to finish before anything is written to it.
            self.logger.debug("- waiting 1s for the controller to boot")
            time.sleep(1)
            return True
        except Exception as exc:
            self.logger.exception(SerialDeviceOpenError(exc))
            return False

    def close(self) -> None:
        """Close the serial port. Does nothing if it is already closed."""
        if not self.is_open:
            return
        try:
            self.logger.debug(f"Attempting to close serial port {self.portname}")
            self._is_open = False
            self.serialport.close()
            self.logger.debug(f"Succeeded in closing serial port {self.portname}")
        except Exception as exc:
            self.logger.exception(SerialDeviceCloseError(exc))

    def send(self, message: str, terminator: str = os.linesep) -> bool:
        """Write a message to the serial port.

        Parameters
        ----------
        message:
            Text to send. ``terminator`` is appended if it is not there already.
        terminator:
            Line separator to append. Defaults to :data:`os.linesep`, i.e.
            ``"\\r\\n"`` on Windows and ``"\\n"`` elsewhere.

        Returns
        -------
        bool
            ``True`` if the message was written, ``False`` if the port is closed.
        """
        if not self.is_open:
            return False
        try:
            if not message.endswith(terminator):
                message += terminator
            self.serialport.write(message.encode("utf-8"))
        except Exception as exc:
            self.logger.exception(SerialDeviceWriteError(exc))
        else:
            return True
        return False


class WlkataMirobotSerial:
    """Speaks the Mirobot's serial protocol on top of a :class:`DeviceSerial`.

    Bridges :class:`~wlkata_mirobot.WlkataMirobot` and the raw port: finds the
    robot's port, sends commands, and blocks until the controller acknowledges
    them.
    """

    def __init__(
        self,
        mirobot,
        portname: Optional[str] = None,
        baudrate: Optional[int] = None,
        stopbits: Optional[int] = None,
        exclusive: bool = True,
        debug: bool = False,
        logger: Optional[logging.Logger] = None,
        autofindport: bool = True,
    ) -> None:
        """Open a connection to the Mirobot controller.

        Parameters
        ----------
        mirobot:
            The :class:`~wlkata_mirobot.WlkataMirobot` this transport serves.
            Used by :meth:`wait_until_idle` to poll the arm's state.
        portname:
            Serial port to use. When ``None`` and ``autofindport`` is ``True``,
            every port on the machine is probed for a Mirobot.
        baudrate, stopbits:
            Overrides for the port settings; ``None`` uses the Mirobot defaults.
        exclusive:
            Forwarded to :class:`DeviceSerial`. See its docstring.
        debug:
            Whether to log at ``DEBUG`` level.
        logger:
            Logger to use. A module-level logger is used when omitted.
        autofindport:
            Whether to probe the serial ports when ``portname`` is ``None``.
        """
        self.mirobot = mirobot
        # Up to 0.1.14 this attribute only existed when a logger was passed in,
        # so constructing this class directly raised AttributeError.
        self.logger = logger if logger is not None else logging.getLogger(__name__)
        self._debug = debug
        #: Port used by :meth:`connect` when none is given. ``None`` if unknown.
        self.default_portname: Optional[str] = None

        serial_device_kwargs = {
            "debug": debug,
            "exclusive": exclusive,
            "baudrate": DEFAULT_BAUDRATE if baudrate is None else baudrate,
            "stopbits": DEFAULT_STOPBITS if stopbits is None else stopbits,
        }

        if portname is not None:
            self.default_portname = portname
        elif autofindport:
            self.default_portname = self._find_portname()
            self.logger.info(f'Using serial port "{self.default_portname}"')
        serial_device_kwargs["portname"] = self.default_portname

        self.serial_device = DeviceSerial(**serial_device_kwargs)
        self.serial_device.open()
        # Soft-reset the controller so the session starts from a known state.
        # Written straight to the port because the reset command must be
        # terminated with a bare "\n" regardless of the platform's line ending.
        self.serial_device.serialport.write(b"%\n")

    @property
    def debug(self) -> bool:
        """Whether ``DEBUG``-level messages are logged."""
        return self._debug

    @debug.setter
    def debug(self, value: bool) -> None:
        """Set the debug flag on this object and on the underlying port."""
        self._debug = bool(value)
        # Up to 0.1.14 this called a non-existent `setDebug` method and raised
        # AttributeError.
        self.serial_device.debug = self._debug

    @property
    def is_connected(self) -> bool:
        """Whether the serial port is open."""
        return self.serial_device.is_open

    def send(
        self,
        msg: str,
        disable_debug: bool = False,
        terminator: str = os.linesep,
        wait_ok: bool = False,
        wait_idle: bool = False,
    ):
        """Send one command to the controller.

        Parameters
        ----------
        msg:
            The G-code or configuration command to send.
        disable_debug:
            Suppress the per-message debug logging for this call. Used by the
            status poller, which would otherwise flood the log.
        terminator:
            Line separator appended to ``msg``.
        wait_ok:
            Block until the controller answers ``ok``.
        wait_idle:
            Block until the arm reports the ``Idle`` state.

        Returns
        -------
        bool or list of str
            The lines received when ``wait_ok`` is set, otherwise ``True`` or
            ``False`` for whether the write succeeded.
        """
        cache_msg = self.empty_cache()
        if self._debug and not disable_debug and cache_msg:
            self.logger.debug(f"[RECV CACHE] {cache_msg}")

        output = self.serial_device.send(msg, terminator=terminator)

        if self._debug and not disable_debug:
            self.logger.debug(f"[SENT] {msg}")

        if wait_ok:
            output = self.wait_for_ok(disable_debug=disable_debug)

        if wait_idle:
            self.wait_until_idle()

        return output

    def _is_mirobot_device(self, portname: str) -> bool:
        """Probe one serial port and report whether a Mirobot answered.

        Opens the port, sends a reset, and looks for the controller's banner in
        whatever comes back.
        """
        self.logger.info(f"Probing serial port {portname}")
        try:
            device = serial.Serial(portname, DEFAULT_BAUDRATE, timeout=0.1)
        except Exception as exc:
            self.logger.info(f"Could not open {portname}: {exc}")
            return False

        try:
            if not device.is_open:
                self.logger.info(f"Port {portname} did not open")
                return False
            # Reset the device; also wakes up the multi-function controller.
            device.write(b"%\n")
            time.sleep(1)
            recv_str = device.read_all().decode("utf-8", "ignore")
            self.logger.info(f"[RECV] {recv_str}")
            return any(marker in recv_str for marker in MIROBOT_BANNER_MARKERS)
        finally:
            device.close()

    def _find_portname(self) -> Optional[str]:
        """Return the first serial port that answers like a Mirobot.

        Returns ``None`` when no port matches. Note that the "not found" cases
        are logged at ``ERROR`` level, which the SDK's default handler turns
        into ``SystemExit``.
        """
        port_objects = lp.comports()

        if not port_objects:
            self.logger.error(
                MirobotAmbiguousPort(
                    "No ports found! Make sure your Mirobot is connected and "
                    "recognized by your operating system."
                )
            )
            return None

        for port in port_objects:
            if self._is_mirobot_device(port.device):
                return port.device

        self.logger.error(
            MirobotAmbiguousPort(
                "No open ports found! Make sure your Mirobot is connected and "
                "is not being used by another process."
            )
        )
        return None

    def wait_for_ok(
        self, reset_expected: bool = False, disable_debug: bool = False
    ) -> List[str]:
        """Read from the port until the controller acknowledges the command.

        Parameters
        ----------
        reset_expected:
            Whether a reset banner is an expected part of this exchange. When
            ``False``, seeing one means the controller reset unexpectedly and a
            :class:`~wlkata_mirobot.wlkata_mirobot_exceptions.MirobotReset` is
            reported.
        disable_debug:
            Suppress the per-line debug logging for this call.

        Returns
        -------
        list of str
            Every line received while waiting, in order.
        """
        ok_eols = ["ok"]
        reset_strings = ["Using reset pos!"]
        eols = ok_eols + reset_strings if reset_expected else ok_eols

        def matches_eol_strings(terms, line: str) -> bool:
            # A plain `endswith` is not enough: after a homing move the
            # controller answers "homing moving...ok" rather than a bare "ok",
            # so a substring match is needed to avoid hanging forever.
            return any(line.endswith(term) or term in line for term in terms)

        output: List[str] = []
        while True:
            msg = self.serial_device.readline(timeout=0.1)

            if self._debug and not disable_debug and msg:
                self.logger.debug(f"[RECV] {msg}")

            if "error" in msg:
                self.logger.error(MirobotError(msg.replace("error: ", "")))
            if "ALARM" in msg:
                self.logger.error(MirobotAlarm(msg.split("ALARM: ", 1)[-1]))

            output.append(msg)

            if not reset_expected and matches_eol_strings(reset_strings, msg):
                self.logger.error(MirobotReset("Mirobot was unexpectedly reset!"))

            if matches_eol_strings(eols, msg):
                return output

    def _state(self) -> Optional[str]:
        """Refresh the arm's status and return the controller's state string."""
        self.mirobot.get_status(disable_debug=True)
        status = self.mirobot.status
        return None if status is None else status.state

    def wait_until_idle(
        self,
        refresh_rate: float = 0.1,
        timeout: Optional[float] = None,
        start_timeout: Optional[float] = None,
    ) -> bool:
        """Block until the arm has actually finished moving.

        This runs in two phases. The controller does not switch out of ``Idle``
        the instant a command reaches it, so a status query issued immediately
        after a move still answers ``Idle``. Waiting only for ``Idle`` therefore
        returns before the arm has so much as twitched, and the caller reads a
        stale position -- up to 0.1.14 that is exactly what happened, which made
        ``home()`` return mid-homing and a joint read back its old angle.

        Phase one waits (briefly) for the controller to *leave* ``Idle``, which
        is the acknowledgement that it picked the command up. Phase two waits
        for it to come back. A command that moves nothing never leaves ``Idle``,
        so phase one simply expires after ``start_timeout`` and costs that much
        time; that is the price of not returning early on the ones that do move.

        Parameters
        ----------
        refresh_rate:
            Seconds to wait between status queries.
        timeout:
            Give up after this many seconds. ``None`` (the default) waits
            forever, which is the historical behaviour.
        start_timeout:
            How long to wait for the arm to start moving before assuming the
            command was a no-op. Defaults to :data:`MOTION_START_TIMEOUT`.

        Returns
        -------
        bool
            ``True`` if the arm reached ``Idle``, ``False`` if it gave up --
            either because ``timeout`` elapsed or because the controller went
            into ``Alarm``, which no amount of waiting will clear.
        """
        if start_timeout is None:
            start_timeout = MOTION_START_TIMEOUT
        t_start = time.monotonic()

        # Phase one: wait for the controller to acknowledge the command by
        # leaving Idle.
        while (time.monotonic() - t_start) < start_timeout:
            state = self._state()
            if state is not None and state != "Idle":
                break
            time.sleep(refresh_rate)

        # Phase two: wait for the motion to finish.
        while True:
            state = self._state()
            if state == "Idle":
                return True
            if state == "Alarm":
                # The controller latches this until it is homed or unlocked;
                # waiting for Idle here would block forever.
                self.logger.error(
                    MirobotAlarm(
                        "Arm is in the Alarm state. Home it, or call "
                        "unlock_all_axis(), before commanding further motion."
                    )
                )
                return False
            if timeout is not None and (time.monotonic() - t_start) >= timeout:
                self.logger.warning(
                    f"Arm did not reach the Idle state within {timeout}s "
                    f"(last state: {state})"
                )
                return False
            time.sleep(refresh_rate)

    def empty_cache(self) -> str:
        """Drain and return everything sitting in the receive buffer.

        Called before sending a command so a stale reply is never mistaken for
        the answer to the new one.
        """
        chunks: List[bytes] = []
        port = self.serial_device.serialport
        while port.in_waiting:
            chunks.append(port.read(port.in_waiting))
        return b"".join(chunks).decode("utf-8", "ignore")

    def connect(self, portname: Optional[str] = None) -> bool:
        """Open the serial connection.

        Parameters
        ----------
        portname:
            Port to open. Defaults to the one found or supplied at construction.

        Returns
        -------
        bool
            ``True`` when the port is open.
        """
        if portname is None:
            portname = self.default_portname
        if portname is None:
            self.logger.error(
                ValueError('Portname must be provided! Example: `portname="COM3"`')
            )
            return False

        self.serial_device.portname = portname
        return self.serial_device.open()

    def disconnect(self) -> None:
        """Close the serial connection, if there is one."""
        if getattr(self, "serial_device", None) is not None:
            self.serial_device.close()
