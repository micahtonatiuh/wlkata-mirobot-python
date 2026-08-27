"""Tests for the serial transport layer."""

import os
import time
import types

import pytest

import wlkata_mirobot.wlkata_mirobot_serial as wms
from wlkata_mirobot.wlkata_mirobot_serial import DeviceSerial, WlkataMirobotSerial


@pytest.fixture
def device():
    """An open :class:`DeviceSerial` on a simulated port."""
    dev = DeviceSerial(portname="COM_TEST", timeout=0.2)
    dev.open()
    yield dev
    dev.close()


class TestDeviceSerialConfiguration:
    def test_timeout_keeps_its_fractional_part(self):
        # Up to 0.1.14 this was int(timeout), so the 0.2s default became 0 and
        # every read turned non-blocking.
        assert DeviceSerial(portname="COM_TEST", timeout=0.2).timeout == 0.2

    def test_open_is_idempotent_and_reports_success(self, device):
        assert device.is_open is True
        assert device.open() is True

    def test_close_is_idempotent(self, device):
        device.close()
        device.close()
        assert device.is_open is False


class TestDeviceSerialIO:
    def test_send_appends_the_terminator(self, device):
        assert device.send("$h") is True
        assert device.serialport.written[-1] == f"$h{os.linesep}".encode()

    def test_send_does_not_duplicate_an_existing_terminator(self, device):
        device.send("$h\n", terminator="\n")
        assert device.serialport.written[-1] == b"$h\n"

    def test_send_on_a_closed_port_returns_false(self, device):
        device.close()
        assert device.send("$h") is False

    def test_readline_collects_everything_in_the_window(self, device):
        device.serialport.rx += b"first\r\nsecond\r\n"
        assert device.readline(timeout=0.1) == "first\r\nsecond"

    def test_readline_respects_its_budget(self, device):
        start = time.monotonic()
        device.readline(timeout=0.1)
        # The port's own timeout is 0.2s; without clamping, a single read would
        # overshoot the caller's budget.
        assert time.monotonic() - start < 0.3

    def test_readline_on_a_closed_port_returns_empty_string(self, device):
        device.close()
        # Used to fall off the end and return None, which broke every caller
        # doing `'error' in msg`.
        assert device.readline(timeout=0.1) == ""

    def test_readline_ignores_undecodable_bytes(self, device):
        device.serialport.rx += b"ok\xff\r\n"
        assert device.readline(timeout=0.1) == "ok"


class TestDeviceSerialDebug:
    def test_debug_setter_updates_the_handler_level(self, device):
        import logging

        device.debug = True
        assert device.debug is True
        assert device.stream_handler.level == logging.DEBUG
        device.debug = False
        assert device.stream_handler.level == logging.INFO


class FakeMirobot:
    """Just enough of WlkataMirobot for the protocol layer to talk to."""

    def __init__(self, become_idle_after=2, states=None):
        """Report ``Run`` until ``become_idle_after`` polls, then ``Idle``.

        Pass ``states`` instead to script the sequence exactly; the last entry
        is repeated once the list runs out.
        """
        self.polls = 0
        self._become_idle_after = become_idle_after
        self._states = states
        self.status = types.SimpleNamespace(state=states[0] if states else "Run")

    def get_status(self, disable_debug=False):
        state = None
        if self._states is not None:
            state = self._states[min(self.polls, len(self._states) - 1)]
        elif self._become_idle_after is not None and (
            self.polls + 1 >= self._become_idle_after
        ):
            state = "Idle"
        self.polls += 1
        if state is not None:
            self.status = types.SimpleNamespace(state=state)


class TestProtocolConstruction:
    def test_works_without_an_explicit_logger(self):
        # Up to 0.1.14 self.logger was only assigned when a logger was passed,
        # so this raised AttributeError.
        link = WlkataMirobotSerial(FakeMirobot(), portname="COM_TEST")
        assert link.logger is not None
        assert link.is_connected is True

    def test_resets_the_controller_on_connect(self):
        link = WlkataMirobotSerial(FakeMirobot(), portname="COM_TEST")
        assert b"%\n" in link.serial_device.serialport.written

    def test_missing_portname_is_reported_not_crashed(self):
        link = WlkataMirobotSerial(FakeMirobot(), portname=None, autofindport=False)
        assert link.default_portname is None
        assert link.connect() is False

    def test_debug_setter_reaches_the_port(self):
        link = WlkataMirobotSerial(FakeMirobot(), portname="COM_TEST")
        # Used to call a non-existent `setDebug` method.
        link.debug = True
        assert link.serial_device.debug is True


class TestPortDetection:
    def _link(self):
        return WlkataMirobotSerial(FakeMirobot(), portname="COM_TEST")

    @pytest.mark.parametrize("banner", [b"WLKATA v1\r\n", b"Qinnew ready\r\n"])
    def test_recognises_a_mirobot(self, banner, fake_serial, monkeypatch):
        link = self._link()

        class AnsweringPort(fake_serial):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self.banner = banner

        monkeypatch.setattr(wms.serial, "Serial", AnsweringPort)
        assert link._is_mirobot_device("COM_PROBE") is True

    def test_rejects_a_port_that_says_nothing(self):
        assert self._link()._is_mirobot_device("COM_PROBE") is False

    def test_find_portname_returns_none_when_there_are_no_ports(self, monkeypatch):
        link = self._link()
        monkeypatch.setattr(wms.lp, "comports", lambda: [])
        assert link._find_portname() is None

    def test_find_portname_returns_none_when_nothing_answers(self, monkeypatch):
        link = self._link()
        monkeypatch.setattr(
            wms.lp,
            "comports",
            lambda: [types.SimpleNamespace(device="COM_A")],
        )
        assert link._find_portname() is None


class TestWaiting:
    def _link(self, mirobot=None):
        return WlkataMirobotSerial(mirobot or FakeMirobot(), portname="COM_TEST")

    def test_wait_for_ok_returns_the_lines_received(self):
        link = self._link()
        link.serial_device.serialport.rx += b"ok\r\n"
        assert link.wait_for_ok() == ["ok"]

    def test_wait_for_ok_accepts_the_homing_reply(self):
        # The controller answers "homing moving...ok" rather than a bare "ok"
        # after a homing move; matching only on endswith used to hang.
        link = self._link()
        link.serial_device.serialport.rx += b"homing moving...ok\r\n"
        assert link.wait_for_ok() == ["homing moving...ok"]

    def test_wait_until_idle_returns_when_the_arm_settles(self):
        mirobot = FakeMirobot(become_idle_after=3)
        assert self._link(mirobot).wait_until_idle(refresh_rate=0) is True
        assert mirobot.polls >= 3

    def test_wait_until_idle_gives_up_after_its_timeout(self):
        mirobot = FakeMirobot(become_idle_after=None)
        link = self._link(mirobot)
        assert link.wait_until_idle(refresh_rate=0.01, timeout=0.1) is False

    def test_wait_until_idle_does_not_return_before_the_arm_starts(self):
        # The controller stays Idle for a moment after a command arrives. Up to
        # 0.1.14 that made this return immediately, so home() came back while
        # the arm was still homing and joint reads were stale.
        mirobot = FakeMirobot(states=["Idle", "Idle", "Run", "Run", "Idle"])
        link = self._link(mirobot)
        assert link.wait_until_idle(refresh_rate=0, start_timeout=5) is True
        assert mirobot.polls >= 5, (
            f"returned after only {mirobot.polls} polls; it did not wait for "
            "the arm to start moving"
        )

    def test_wait_until_idle_gives_up_on_a_no_op_command(self):
        # A command that moves nothing never leaves Idle; the start phase has
        # to expire rather than hang.
        mirobot = FakeMirobot(states=["Idle"])
        link = self._link(mirobot)
        assert link.wait_until_idle(refresh_rate=0, start_timeout=0.05) is True

    def test_wait_until_idle_bails_out_on_an_alarm(self):
        # Alarm latches until the arm is homed or unlocked, so waiting for Idle
        # would block forever.
        mirobot = FakeMirobot(states=["Alarm"])
        link = self._link(mirobot)
        assert link.wait_until_idle(refresh_rate=0, start_timeout=0.05) is False


class TestCache:
    def test_empty_cache_drains_the_buffer(self):
        link = WlkataMirobotSerial(FakeMirobot(), portname="COM_TEST")
        link.serial_device.serialport.rx += b"stale data"
        assert link.empty_cache() == "stale data"
        assert link.empty_cache() == ""
