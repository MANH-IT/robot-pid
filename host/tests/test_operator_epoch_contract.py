"""Hợp đồng khóa operator_epoch cho Đợt 4A.2."""

import threading
import time
from types import SimpleNamespace

from robot_host.config import RobotConfig
from robot_host.gui import RobotGUI
from robot_host.kinematics import inverse_kinematics
from robot_host.link import RobotLink
from robot_host.protocol import Telemetry, format_manual, format_rpm
from robot_host.serial_link import SerialLink
from robot_host.sim_link import SimulatedLink
from robot_host.tcp_link import TcpLink


class _Var(object):
    def __init__(self, value):
        self.value = value

    def get(self):
        return self.value


class _FakeSocket(object):
    def __init__(self):
        self.sent = []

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
        return None


class _FakeSerial(object):
    def __init__(self):
        self.writes = []
        self.write_started = threading.Event()

    def write(self, data):
        self.writes.append(data)
        self.write_started.set()
        return len(data)

    def flush(self):
        return None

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


def _latch_and_recover(link):
    _age_out(link)
    link._peek_command()
    link._update_telemetry(_telemetry(2))
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"


def _run_delayed(callback):
    ready = threading.Event()
    release = threading.Event()
    done = threading.Event()
    barrier = threading.Barrier(2)

    def runner():
        ready.set()
        barrier.wait(2.0)
        assert release.wait(2.0)
        callback()
        done.set()

    thread = threading.Thread(target=runner, daemon=True)
    thread.start()
    assert ready.wait(2.0)
    barrier.wait(2.0)
    release.set()
    assert done.wait(2.0)
    thread.join(2.0)
    assert not thread.is_alive()


def test_setters_without_epoch_cannot_open_latch():
    link = _fresh_link()
    _latch_and_recover(link)

    link.set_velocity(0.4, 0.0, 0.0)
    link.set_rpm(120.0, 0.0, 0.0, 0.0)
    link.set_manual(2, 0.7)

    assert _peek_commits(link, 5) == [("stop", "STOP\n")] * 5
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"


def test_callback_captured_before_stale_is_rejected_after_stale():
    link = _fresh_link()
    epoch = link.operator_epoch()

    _age_out(link)
    link._peek_command()

    def callback():
        link.set_velocity(0.4, 0.0, 0.0, epoch=epoch)

    _run_delayed(callback)

    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3
    assert link.snapshot()["safety_state"] == "STALE_LATCHED"


def test_callback_captured_before_stale_is_rejected_after_fresh():
    link = _fresh_link()
    epoch = link.operator_epoch()

    _age_out(link)
    link._peek_command()
    link._update_telemetry(_telemetry(2))

    def callback():
        link.set_rpm(120.0, 0.0, 0.0, 0.0, epoch=epoch)

    _run_delayed(callback)

    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"


def test_operator_input_after_fresh_can_resume():
    link = _fresh_link()
    _latch_and_recover(link)

    assert link.operator_set_velocity(0.3, 0.0, 0.0) is True
    assert link._peek_command() == ("stop", "STOP\n")
    link._commit_command("stop", expected_line="STOP\n")
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.3, 0.0, 0.0, link.config)),
    )


def test_stop_is_allowed_and_invalidates_older_motion_callback():
    link = _fresh_link()
    epoch = link.operator_epoch()

    link.stop()
    link._update_telemetry(_telemetry(2))

    def callback():
        link.set_manual(2, 0.7, epoch=epoch)

    _run_delayed(callback)

    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"


def test_manual_motion_cannot_bypass_epoch_contract():
    link = _fresh_link()
    _latch_and_recover(link)

    link.set_manual(2, 0.7)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3

    assert link.operator_set_manual(3, 0.5) is True
    assert link._peek_command() == ("periodic", format_manual(3, 0.5))


def test_tcp_reconnect_and_publish_do_not_revalidate_old_epoch():
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    link._update_telemetry(_telemetry())
    epoch = link.operator_epoch()

    assert link.reconnect() is True
    sock = _FakeSocket()
    assert link._publish_socket(sock, link._generation()) is True
    link._update_telemetry(_telemetry(2))

    def callback():
        link.set_velocity(0.4, 0.0, 0.0, epoch=epoch)

    _run_delayed(callback)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3

    assert link.operator_set_velocity(0.2, 0.0, 0.0) is True
    assert link._peek_command()[0] == "periodic"


def test_serial_link_holds_epoch_contract():
    link = SerialLink(RobotConfig())
    link._update_telemetry(_telemetry())
    _latch_and_recover(link)

    link.set_velocity(0.4, 0.0, 0.0)
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3

    assert link.operator_set_velocity(0.3, 0.0, 0.0) is True
    assert link._peek_command()[0] == "periodic"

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


def test_simulated_link_holds_epoch_contract():
    link = SimulatedLink(RobotConfig(), noise_rpm=0.0)

    link.set_velocity(0.4, 0.0, 0.0)
    assert link._target_rpms() == [0.0, 0.0, 0.0, 0.0]

    assert link.operator_set_rpm(90.0, 0.0, 0.0, 0.0) is True
    assert link._target_rpms() == [90.0, 0.0, 0.0, 0.0]


def test_writer_never_creates_operator_action_or_resumes():
    link = TcpLink(RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080))
    link._update_telemetry(_telemetry())
    link.set_pid(1, 0.1, 0.2, 0.3)
    _latch_and_recover(link)

    sock = _FakeSocket()
    assert link._publish_socket(sock, link._generation()) is True

    for _ in range(3):
        link._send_command_once()

    assert sock.sent == [
        b"STOP\n",
        b"P,1,0.100000,0.200000,0.300000\n",
        b"STOP\n",
    ]
    assert all(not line.startswith((b"R,", b"M,")) for line in sock.sent)
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"


def test_gui_synchronous_input_uses_operator_api():
    calls = []

    class _Link(object):
        def set_velocity(self, *args, **kwargs):
            calls.append(("setter", args, kwargs))

        def operator_set_velocity(self, *args):
            calls.append(("operator", args))
            return True

    gui = SimpleNamespace(
        directions={"forward"},
        speed_var=_Var(1.0),
        turn_var=_Var(1.0),
        link=_Link(),
    )

    RobotGUI._recompute(gui)

    assert calls == [("operator", (1.0, 0.0, 0.0))]


def test_gui_delayed_pulse_uses_captured_epoch():
    calls = []
    link = SimpleNamespace(
        set_rpm=lambda *args, **kwargs: calls.append((args, kwargs)),
        operator_set_rpm=lambda *args: calls.append(("operator", args)),
        operator_epoch=lambda: 7,
    )
    gui = SimpleNamespace(
        link=link,
        _pulse_epoch=4,
        pulse_wheel_var=_Var("Cả 4 bánh"),
        _pulse_wheels=lambda: [0, 1, 2, 3],
    )

    RobotGUI._pulse_apply(gui, 120.0)

    assert calls == [((120.0, 120.0, 120.0, 120.0), {"epoch": 4})]
