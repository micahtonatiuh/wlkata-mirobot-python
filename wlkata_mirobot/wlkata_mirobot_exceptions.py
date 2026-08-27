"""Exception hierarchy and logging helpers for the WLKATA Mirobot SDK.

Every exception raised by this package derives from :class:`MirobotBaseException`,
so downstream code can catch all SDK errors with a single ``except`` clause::

    from wlkata_mirobot import WlkataMirobot
    from wlkata_mirobot.wlkata_mirobot_exceptions import MirobotBaseException

    try:
        arm = WlkataMirobot()
    except MirobotBaseException as exc:
        print(f"Could not talk to the robot: {exc}")

The exceptions are grouped in three families:

* **Protocol errors** -- the controller answered, but with something unexpected
  (:class:`MirobotError`, :class:`MirobotAlarm`, :class:`MirobotStatusError`, ...).
* **Serial errors** -- the transport itself failed
  (:class:`SerialDeviceOpenError`, :class:`SerialDeviceReadError`, ...).
* **Bluetooth errors** -- reserved for the (currently unused) BLE backend.
"""

from __future__ import annotations

import logging

__all__ = [
    "ExitOnExceptionStreamHandler",
    "MirobotBaseException",
    # Protocol / controller errors
    "MirobotError",
    "MirobotAlarm",
    "MirobotReset",
    "MirobotStatusError",
    "MirobotResetFileError",
    "MirobotVariableCommandError",
    # Serial transport errors
    "MirobotAmbiguousPort",
    "SerialDeviceReadError",
    "SerialDeviceOpenError",
    "SerialDeviceCloseError",
    "SerialDeviceWriteError",
    # Bluetooth errors
    "InvalidBluetoothAddressError",
]


class ExitOnExceptionStreamHandler(logging.StreamHandler):
    """A :class:`logging.StreamHandler` that terminates the process on ERROR.

    The SDK reports unrecoverable conditions by logging them at ``ERROR`` level
    instead of raising. This handler turns such a record into ``SystemExit(-1)``
    so the failure is not silently swallowed.

    .. warning::
        Killing the host process from inside a logging handler is unusual and
        makes the SDK hard to embed in a larger application. Set
        :attr:`exit_on_error` to ``False`` to keep the log record but let your
        own code decide what to do::

            from wlkata_mirobot.wlkata_mirobot_exceptions import (
                ExitOnExceptionStreamHandler,
            )

            ExitOnExceptionStreamHandler.exit_on_error = False

        A future major release will raise the underlying exception instead of
        exiting, which is the behaviour most callers expect.
    """

    #: When ``True`` (the default, kept for backwards compatibility) a record of
    #: level ``ERROR`` or above raises ``SystemExit(-1)`` after being emitted.
    exit_on_error: bool = True

    def emit(self, record: logging.LogRecord) -> None:
        """Write the record, then exit if it signalled an unrecoverable error."""
        super().emit(record)
        if self.exit_on_error and record.levelno >= logging.ERROR:
            raise SystemExit(-1)


class MirobotBaseException(Exception):
    """Base class for every exception raised by the WLKATA Mirobot SDK."""


# ---------------------------------------------------------------------------
# Protocol / controller errors
# ---------------------------------------------------------------------------


class MirobotError(MirobotBaseException):
    """The controller replied with an ``error:`` line.

    Usually caused by malformed G-code or by a command the current firmware
    does not implement.
    """


class MirobotAlarm(MirobotBaseException):
    """The controller raised an ``ALARM``.

    Typical causes are a triggered limit switch, a soft-limit violation, or a
    move requested before homing. The arm must be homed or unlocked
    (:meth:`~wlkata_mirobot.WlkataMirobot.unlock_all_axis`) before it accepts
    motion commands again.
    """


class MirobotReset(MirobotBaseException):
    """The controller reset unexpectedly in the middle of a session.

    Any state cached on the host (pose, tool, speed) is now stale and the arm
    needs to be homed again.
    """


class MirobotStatusError(MirobotBaseException):
    """A status report from the controller could not be parsed.

    Raised when the ``<...>`` frame returned by the ``?`` query does not match
    the expected layout -- typically a truncated frame or a firmware revision
    this SDK does not know about.
    """


class MirobotResetFileError(MirobotBaseException):
    """The reset/configuration file is missing, unreadable, or of an unsupported type.

    See :meth:`~wlkata_mirobot.WlkataMirobot.reset_configuration` for the
    accepted input types.
    """


class MirobotVariableCommandError(MirobotBaseException):
    """A command was sent as a variable assignment but does not match its syntax.

    Variable assignments must look like ``$<number>=<number>``, for example
    ``$50=2``.
    """


# ---------------------------------------------------------------------------
# Serial transport errors
# ---------------------------------------------------------------------------


class MirobotAmbiguousPort(MirobotBaseException):
    """The serial port could not be determined automatically.

    Either no serial ports were found, or none of them answered like a Mirobot.
    Pass the port explicitly to work around it::

        WlkataMirobot(portname="COM3")           # Windows
        WlkataMirobot(portname="/dev/ttyUSB0")   # Linux
    """


class SerialDeviceReadError(MirobotBaseException):
    """Reading from the serial port failed."""


class SerialDeviceOpenError(MirobotBaseException):
    """Opening the serial port failed.

    Common causes: the port does not exist, another process holds it open, or
    the current user lacks permission (on Linux, membership of the ``dialout``
    group).
    """


class SerialDeviceCloseError(MirobotBaseException):
    """Closing the serial port failed."""


class SerialDeviceWriteError(MirobotBaseException):
    """Writing to the serial port failed."""


# ---------------------------------------------------------------------------
# Bluetooth errors
# ---------------------------------------------------------------------------


class InvalidBluetoothAddressError(MirobotBaseException):
    """The given Bluetooth Low Energy address is not valid."""
