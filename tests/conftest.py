"""Shared fixtures: a simulated Mirobot controller on a fake serial port.

Nothing here touches real hardware. :class:`FakeSerialPort` stands in for
:class:`serial.Serial` and answers like a Mirobot controller, so the whole SDK
can be exercised on a machine with no arm attached.
"""

import time as _time

import pytest
import serial

import wlkata_mirobot.wlkata_mirobot as wm
import wlkata_mirobot.wlkata_mirobot_serial as wms
from wlkata_mirobot import WlkataMirobot
from wlkata_mirobot.wlkata_mirobot_exceptions import ExitOnExceptionStreamHandler

#: A well-formed status frame: state Idle, angles 1..7 in ABCDXYZ order,
#: Cartesian pose 10..60, pump off, valve closed, Cartesian motion mode.
STATUS_FRAME = (
    b"<Idle,Angle(ABCDXYZ):1,2,3,4,5,6,7,"
    b"Cartesian coordinate(XYZ RxRyRz):10,20,30,40,50,60,"
    b"Pump PWM:0,Valve PWM:65,Motion_MODE:0>\r\n"
)

_real_sleep = _time.sleep


class FakeSerialPort:
    """Minimal stand-in for :class:`serial.Serial` backed by in-memory buffers.

    Writes are recorded in :attr:`written`. A ``?`` query is answered with
    :data:`STATUS_FRAME`; anything else gets ``ok``. Set :attr:`banner` to make
    the port answer a reset (``%``) with an identification string, which is how
    port auto-detection is tested.
    """

    #: Every instance ever created, so tests can inspect probed ports.
    instances = []

    def __init__(self, port=None, baudrate=115200, timeout=None, **kwargs):
        self.port = port
        self.baudrate = baudrate
        self.stopbits = 1
        self.timeout = timeout
        self.is_open = False
        self.written = []
        self.rx = bytearray()
        self.banner = b""
        #: Reply sent for a `?` status query; tests can swap it out.
        self.status_frame = STATUS_FRAME
        if port is not None:
            # serial.Serial(port, ...) opens immediately, unlike serial.Serial()
            self.is_open = True
        FakeSerialPort.instances.append(self)

    # -- port lifecycle ----------------------------------------------------

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    # -- io ----------------------------------------------------------------

    def write(self, data):
        data = bytes(data)
        self.written.append(data)
        stripped = data.strip()
        if stripped == b"%":
            self.rx += self.banner
        elif stripped == b"?":
            self.rx += self.status_frame
        else:
            self.rx += b"ok\r\n"
        return len(data)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size=1):
        out = bytes(self.rx[:size])
        del self.rx[:size]
        return out

    def read_all(self):
        out = bytes(self.rx)
        self.rx.clear()
        return out

    def readline(self):
        index = self.rx.find(b"\n")
        if index == -1:
            out = bytes(self.rx)
            self.rx.clear()
            return out
        out = bytes(self.rx[: index + 1])
        del self.rx[: index + 1]
        return out

    # -- helpers for tests -------------------------------------------------

    def sent(self):
        """Commands written to the port, decoded and stripped.

        The ``?`` status polls that ``wait_idle`` triggers after every move, and
        the ``%`` resets, are filtered out so assertions can look at the command
        under test.
        """
        return [
            data.decode("utf-8", "ignore").strip()
            for data in self.written
            if data.strip() not in (b"?", b"%")
        ]


@pytest.fixture(autouse=True)
def no_exit_on_error():
    """Stop the SDK's log handler from killing the test run.

    The SDK reports unrecoverable conditions by logging at ERROR level, which
    the default handler turns into ``SystemExit``.
    """
    original = ExitOnExceptionStreamHandler.exit_on_error
    ExitOnExceptionStreamHandler.exit_on_error = False
    yield
    ExitOnExceptionStreamHandler.exit_on_error = original


@pytest.fixture(autouse=True)
def fast_sleep(monkeypatch):
    """Shrink the SDK's internal waits so the suite runs in a moment.

    ``DeviceSerial.open`` waits a second for the controller to boot, and
    ``pump_off`` holds the valve open for another. Real time is still spent, so
    timeout logic keeps working -- just far less of it.
    """

    def quick(seconds):
        _real_sleep(min(seconds, 0.001))

    monkeypatch.setattr(wms.time, "sleep", quick)
    monkeypatch.setattr(wm.time, "sleep", quick)
    # The simulated controller never leaves Idle, so wait_until_idle would burn
    # its full start_timeout after every command. Tests that care about that
    # phase pass an explicit start_timeout.
    monkeypatch.setattr(wms, "MOTION_START_TIMEOUT", 0.0)


@pytest.fixture(autouse=True)
def fake_serial(monkeypatch):
    """Replace :class:`serial.Serial` with :class:`FakeSerialPort` everywhere."""
    FakeSerialPort.instances = []
    monkeypatch.setattr(serial, "Serial", FakeSerialPort)
    monkeypatch.setattr(wms.serial, "Serial", FakeSerialPort)
    return FakeSerialPort


@pytest.fixture
def arm():
    """A connected :class:`WlkataMirobot` talking to a simulated controller."""
    robot = WlkataMirobot(portname="COM_TEST", autofindport=False)
    yield robot
    robot.disconnect()


@pytest.fixture
def port(arm):
    """The :class:`FakeSerialPort` behind the ``arm`` fixture."""
    return arm.device.serial_device.serialport
