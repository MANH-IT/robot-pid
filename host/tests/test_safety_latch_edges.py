"""Regression tests cho các edge-case safety latch Đợt 4A.1."""

import threading
import time
from types import SimpleNamespace

from robot_host.config import RobotConfig
from robot_host.gui import RobotGUI
from robot_host.kinematics import inverse_kinematics
from robot_host.link import RobotLink
from robot_host.protocol import Telemetry, format_manual, format_pid, format_rpm
from robot_host.serial_link import SerialLink
from robot_host.tcp_link import TcpLink


class _Var(object):
    def __init__(self, value):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class _FakeSocket(object):
    def __init__(self):
        self.sent = []
        self.closed = False

    def setsockopt(self, *args):
        return None

    def settimeout(self, value):
        return None

    def fileno(self):
        return 42

    def sendall(self, data):
        self.sent.append(data)

    def recv(self, size):
        raise TimeoutError("no telemetry in test")

    def shutdown(self, how):
        return None

    def close(self):
        self.closed = True


class _FakeSerial(object):
    def __init__(self):
        self.writes = []
        self.write_started = threading.Event()
        self.flushes = 0
        self.input_resets = 0
        self.output_resets = 0
        self.buffers_reset = threading.Event()

    def write(self, data):
        self.writes.append(data)
        self.write_started.set()
        return len(data)

    def flush(self):
        self.flushes += 1
        return None

    def reset_input_buffer(self):
        self.input_resets += 1
        self.buffers_reset.set()

    def reset_output_buffer(self):
        self.output_resets += 1
        self.buffers_reset.set()

    def readline(self):
        time.sleep(0.01)
        return b""

    def close(self):
        return None


def _telemetry(t_ms=1):
    return Telemetry(t_ms, [0, 0, 0, 0], [0, 0, 0, 0])


def _fresh_link(cls=RobotLink):
    link = cls(RobotConfig())
    link._update_telemetry(_telemetry())
    return link


def _age_out(link):
    with link._lock:
        link._telemetry_monotonic = time.monotonic() - 10.0


def _peek_commits(link, count):
    lines = []
    for _ in range(count):
        kind, line = link._peek_command()
        lines.append((kind, line))
        link._commit_command(kind, expected_line=line)
    return lines


def test_startup_velocity_command_is_not_replayed_after_first_telemetry():
    link = RobotLink(RobotConfig())
    stale_line = format_rpm(inverse_kinematics(0.4, 0.0, 0.0, link.config))

    link.set_velocity(0.4, 0.0, 0.0)
    assert link.snapshot()["target_velocity"] == (0.0, 0.0, 0.0)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3

    link._update_telemetry(_telemetry())
    assert _peek_commits(link, 5) == [("stop", "STOP\n")] * 5
    assert stale_line not in [line for _kind, line in _peek_commits(link, 5)]

    link.operator_set_velocity(0.3, 0.0, 0.0)
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.3, 0.0, 0.0, link.config)),
    )


def test_startup_rpm_command_is_not_replayed_after_first_telemetry():
    link = RobotLink(RobotConfig())
    link.set_rpm(120.0, 0.0, 0.0, 0.0)

    assert link.snapshot()["target_rpm"] == (0.0, 0.0, 0.0, 0.0)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3

    link._update_telemetry(_telemetry())
    assert _peek_commits(link, 5) == [("stop", "STOP\n")] * 5
    assert "R,120.00,0.00,0.00,0.00\n" not in [line for _kind, line in _peek_commits(link, 5)]


def test_startup_manual_command_is_not_replayed_after_first_telemetry():
    link = RobotLink(RobotConfig())
    link.set_manual(2, 0.7)

    assert link.snapshot()["manual"] == (1, 0.0)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3

    link._update_telemetry(_telemetry())
    assert _peek_commits(link, 5) == [("stop", "STOP\n")] * 5
    assert format_manual(2, 0.7) not in [line for _kind, line in _peek_commits(link, 5)]

    link.operator_set_manual(3, 0.5)
    assert link._peek_command() == ("periodic", format_manual(3, 0.5))


def test_tcp_connect_and_auth_do_not_replace_first_telemetry():
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    link.set_velocity(0.4, 0.0, 0.0)

    assert link._publish_socket(_FakeSocket(), link._generation()) is True
    assert link.snapshot()["connected"] is True
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3

    link._update_telemetry(_telemetry())
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3


def test_manual_motion_is_blocked_and_cleared_by_stale_latch():
    link = _fresh_link()
    old_m = format_manual(2, 0.7)
    link.operator_set_manual(2, 0.7)

    _age_out(link)
    assert link._peek_command() == ("stop", "STOP\n")
    assert link.snapshot()["manual"] == (1, 0.0)

    link._update_telemetry(_telemetry(2))
    emitted = _peek_commits(link, 5)
    assert emitted == [("stop", "STOP\n")] * 5
    assert old_m not in [line for _kind, line in emitted]


def test_tuning_lines_survive_latch_but_manual_motion_does_not():
    link = _fresh_link()
    link.operator_set_manual(2, 0.7)
    link.set_pid(1, 0.1, 0.2, 0.3)

    _age_out(link)
    assert link._peek_command() == ("stop", "STOP\n")
    link._commit_command("stop", expected_line="STOP\n")
    link._update_telemetry(_telemetry(2))

    assert link._peek_command() == ("line", format_pid(1, 0.1, 0.2, 0.3))
    link._commit_command("line", expected_line=format_pid(1, 0.1, 0.2, 0.3))
    assert link._peek_command() == ("stop", "STOP\n")


def test_manual_motion_does_not_replay_after_tcp_reconnect():
    link = _fresh_link(TcpLink)
    old_m = format_manual(2, 0.7)
    link.operator_set_manual(2, 0.7)

    assert link.reconnect() is True
    assert link._publish_socket(_FakeSocket(), link._generation()) is True
    generation = link._current_control_generation()
    link._update_telemetry_for_generation(_telemetry(2), generation)

    emitted = _peek_commits(link, 5)
    assert emitted == [("stop", "STOP\n")] * 5
    assert old_m not in [line for _kind, line in emitted]


def test_stop_has_priority_over_pending_manual_command():
    link = _fresh_link()
    link.operator_set_manual(2, 0.7)

    _age_out(link)
    link._peek_command()
    link.stop()

    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3
    assert format_manual(2, 0.7) not in [line for _kind, line in _peek_commits(link, 3)]


def test_delayed_link_api_callback_from_before_stale_cannot_resume():
    link = _fresh_link()
    link.operator_set_velocity(0.4, 0.0, 0.0)
    epoch_before_stale = link.operator_epoch()

    _age_out(link)
    link._peek_command()
    link._update_telemetry(_telemetry(2))
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"

    link.set_velocity(0.4, 0.0, 0.0, epoch=epoch_before_stale)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"

    link.set_velocity(0.3, 0.0, 0.0, epoch=link.operator_epoch())
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.3, 0.0, 0.0, link.config)),
    )


def test_delayed_link_api_manual_callback_from_before_stale_cannot_resume():
    link = _fresh_link()
    link.operator_set_manual(2, 0.7)
    epoch_before_stale = link.operator_epoch()

    _age_out(link)
    link._peek_command()
    link._update_telemetry(_telemetry(2))

    link.set_manual(2, 0.7, epoch=epoch_before_stale)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"

    link.set_manual(3, 0.5, epoch=link.operator_epoch())
    assert link._peek_command() == ("periodic", format_manual(3, 0.5))


def test_delayed_gui_pulse_callback_from_before_stale_cannot_resume():
    rpm_calls = []
    link = SimpleNamespace(
        set_rpm=lambda *args, **kwargs: rpm_calls.append((args, kwargs)),
        operator_epoch=lambda: 1,
    )
    gui = SimpleNamespace(
        directions=set(),
        _held_directions={"w"},
        _blocked_directions=set(),
        link=link,
        _pulse_active=True,
        _pulse_after_id=object(),
    )

    def pulse_stop(**kwargs):
        gui._pulse_active = False
        gui._pulse_after_id = None

    gui._pulse_stop = pulse_stop

    release = threading.Event()
    done = threading.Event()

    def delayed_callback():
        release.wait(2.0)
        RobotGUI._pulse_tick(gui)
        done.set()

    thread = threading.Thread(target=delayed_callback, daemon=True)
    thread.start()

    RobotGUI._on_safety_latch(gui)
    release.set()
    thread.join(2.0)

    assert done.is_set()
    assert not thread.is_alive()
    assert rpm_calls == []


def test_gui_manual_apply_uses_operator_api():
    calls = []
    link = SimpleNamespace(
        operator_set_manual=lambda *args, **kwargs: calls.append((args, kwargs)),
    )
    gui = SimpleNamespace(
        manual_index_var=_Var("2"),
        manual_duty_var=_Var("0.6"),
        link=link,
        _pulse_stop=lambda **kwargs: None,
        _log=lambda message, level: None,
    )

    RobotGUI._apply_manual(gui)

    assert calls == [((2, 0.6), {})]


def test_gui_manual_apply_rejects_non_finite_duty():
    calls = []
    logs = []
    link = SimpleNamespace(
        operator_set_manual=lambda *args, **kwargs: calls.append((args, kwargs)),
    )
    gui = SimpleNamespace(
        manual_index_var=_Var("2"),
        manual_duty_var=_Var("nan"),
        link=link,
        _pulse_stop=lambda **kwargs: None,
        _log=lambda message, level: logs.append(level),
    )

    RobotGUI._apply_manual(gui)

    assert calls == []
    assert logs == ["error"]


def test_serial_link_uses_shared_latch_and_fake_serial_writer_sends_stop():
    link = SerialLink(RobotConfig())
    link._update_telemetry(_telemetry())
    link.operator_set_velocity(0.4, 0.0, 0.0)

    _age_out(link)
    assert link._peek_command() == ("stop", "STOP\n")
    assert link.snapshot()["safety_state"] == "STALE_LATCHED"
    assert link.snapshot()["target_velocity"] == (0.0, 0.0, 0.0)

    link._update_telemetry(_telemetry(2))
    assert _peek_commits(link, 5) == [("stop", "STOP\n")] * 5

    serial = _FakeSerial()
    link._serial = serial
    link._set_connected(True, "")
    thread = threading.Thread(target=link._writer_loop, daemon=True)
    thread.start()
    assert serial.write_started.wait(2.0)
    link._stop_event.set()
    thread.join(2.0)

    assert not thread.is_alive()
    assert serial.writes
    assert all(line == b"STOP\n" for line in serial.writes)

    link.operator_set_velocity(0.3, 0.0, 0.0)
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.3, 0.0, 0.0, link.config)),
    )


def test_serial_stop_is_sent_and_flushed_immediately():
    link = SerialLink(RobotConfig())
    link._update_telemetry(_telemetry())
    serial = _FakeSerial()
    link._serial = serial
    link._set_connected(True, "")

    link.stop()

    assert serial.writes == [b"STOP\n"]
    assert serial.flushes == 1
    assert link._pending_stop is False


def test_serial_writer_replaces_command_invalidated_before_send():
    link = SerialLink(RobotConfig())
    link._update_telemetry(_telemetry())
    link.operator_set_velocity(0.4, 0.0, 0.0)
    stale_line = format_rpm(inverse_kinematics(0.4, 0.0, 0.0, link.config))
    serial = _FakeSerial()
    link._serial = serial
    link._set_connected(True, "")

    def peek_then_stop():
        link.stop()
        return "periodic", stale_line

    link._peek_command = peek_then_stop
    thread = threading.Thread(target=link._writer_loop, daemon=True)
    thread.start()
    assert serial.write_started.wait(2.0)
    link._stop_event.set()
    thread.join(2.0)

    assert not thread.is_alive()
    assert stale_line.encode("ascii") not in serial.writes
    assert serial.writes[-1] == b"STOP\n"


def test_serial_clears_buffers_when_connecting(monkeypatch):
    import serial as pyserial

    serial = _FakeSerial()
    monkeypatch.setattr(pyserial, "Serial", lambda *args, **kwargs: serial)
    link = SerialLink(RobotConfig())
    thread = threading.Thread(target=link._reader_loop, daemon=True)
    thread.start()
    assert serial.buffers_reset.wait(2.0)
    link._stop_event.set()
    thread.join(2.0)

    assert not thread.is_alive()
    assert serial.input_resets >= 1
    assert serial.output_resets >= 1


def test_host_default_baud_matches_firmware():
    assert RobotConfig().baudrate == 230400


def test_stop_latches_repeated_stop_until_new_nonzero_motion():
    link = _fresh_link()
    link.operator_set_velocity(0.4, 0.0, 0.0)
    assert link._peek_command()[0] == "periodic"

    link.stop()
    assert link.snapshot()["safety_latched"] is True
    stale_motion = format_rpm(inverse_kinematics(0.4, 0.0, 0.0, link.config))
    lines = [line for _kind, line in _peek_commits(link, 5)]
    assert lines == ["STOP\n"] * 5
    assert stale_motion not in lines

    assert link.operator_set_velocity(0.3, 0.0, 0.0) is True
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.3, 0.0, 0.0, link.config)),
    )


def test_zero_motion_command_does_not_release_stop_latch():
    link = _fresh_link()
    link.operator_set_velocity(0.4, 0.0, 0.0)
    link.stop()
    _peek_commits(link, 1)

    link.operator_set_velocity(0.0, 0.0, 0.0)
    link.operator_set_rpm(0.0, 0.0, 0.0, 0.0)
    link.operator_set_manual(1, 0.0)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3


def test_space_key_uses_the_same_software_stop_as_button():
    stops = []
    gui = SimpleNamespace(
        directions={"forward"},
        _held_directions=set(),
        _blocked_directions=set(),
        link=SimpleNamespace(stop=lambda: stops.append(True)),
        _pulse_stop=lambda **kwargs: None,
        _log=lambda message, level: None,
    )
    gui._direction_for = lambda event: RobotGUI._direction_for(gui, event)
    gui._recompute = lambda: None
    gui._software_stop = RobotGUI._software_stop.__get__(gui, RobotGUI)

    RobotGUI._on_key_press(gui, SimpleNamespace(keysym="space", widget=None))

    assert stops == [True]
    assert gui.directions == set()
