"""Test hàng đợi lệnh và chế độ của RobotLink."""

import math
import socket
import threading
import time

from robot_host.config import RobotConfig
from robot_host.kinematics import inverse_kinematics
from robot_host.link import PENDING_LINE_LIMIT, RobotLink
from robot_host.protocol import Telemetry, format_rpm
from robot_host.serial_link import SerialLink
from robot_host.tcp_link import TcpLink


class _FakeSocket(object):
    def __init__(self, chunks=(), send_errors=()):
        self.sent = []
        self.chunks = list(chunks)
        self.send_errors = list(send_errors)
        self.closed = False
        self.shutdown_calls = 0
        self.close_calls = 0

    def setsockopt(self, *args):
        return None

    def settimeout(self, value):
        return None

    def fileno(self):
        return -1 if self.closed else 42

    def sendall(self, data):
        if self.send_errors:
            error = self.send_errors.pop(0)
            if error is not None:
                raise error
        self.sent.append(data)

    def recv(self, size):
        if self.closed:
            raise ConnectionError("socket closed")
        if not self.chunks:
            raise socket.timeout()
        return self.chunks.pop(0)

    def shutdown(self, how):
        self.shutdown_calls += 1

    def close(self):
        self.closed = True
        self.close_calls += 1


class _BlockingSendSocket(_FakeSocket):
    def __init__(self, chunks=(), send_errors=(), block_first_send=False):
        _FakeSocket.__init__(self, chunks, send_errors)
        self.block_first_send = block_first_send
        self._blocked_once = False
        self.send_started = threading.Event()
        self.release_send = threading.Event()
        self._active_lock = threading.Lock()
        self.active_sends = 0
        self.max_active_sends = 0

    def sendall(self, data):
        with self._active_lock:
            self.active_sends += 1
            self.max_active_sends = max(self.max_active_sends, self.active_sends)
        try:
            if self.block_first_send and not self._blocked_once:
                self._blocked_once = True
                self.send_started.set()
                if not self.release_send.wait(2.0):
                    raise AssertionError("sendall release timeout")
            _FakeSocket.sendall(self, data)
        finally:
            with self._active_lock:
                self.active_sends -= 1


class _BlockingRecvSocket(_FakeSocket):
    def __init__(self, chunks=()):
        _FakeSocket.__init__(self, chunks)
        self.release_recv = threading.Event()

    def recv(self, size):
        if self.chunks or self.closed:
            return _FakeSocket.recv(self, size)
        self.release_recv.wait(2.0)
        raise socket.timeout()


class _CountingRLock(object):
    def __init__(self):
        self._lock = threading.RLock()
        self._condition = threading.Condition()
        self.acquire_started = 0
        self.acquire_granted = 0

    def acquire(self, *args, **kwargs):
        with self._condition:
            self.acquire_started += 1
            self._condition.notify_all()
        result = self._lock.acquire(*args, **kwargs)
        with self._condition:
            self.acquire_granted += 1
            self._condition.notify_all()
        return result

    def release(self):
        return self._lock.release()

    def __enter__(self):
        self.acquire()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.release()
        return False

    def wait_for_started(self, count, timeout=2.0):
        with self._condition:
            return self._condition.wait_for(
                lambda: self.acquire_started >= count, timeout
            )

    def wait_for_granted(self, count, timeout=2.0):
        with self._condition:
            return self._condition.wait_for(
                lambda: self.acquire_granted >= count, timeout
            )


def make_link():
    link = RobotLink(RobotConfig())
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    return link


def test_default_command_is_stop_until_operator_moves():
    link = make_link()
    kind, line = link._peek_command()
    assert kind == "stop"
    assert line == "STOP\n"


def test_set_velocity_sends_host_kinematics_rpm():
    link = make_link()
    link.operator_set_velocity(0.2, -0.1, 0.5)
    expected = format_rpm(inverse_kinematics(0.2, -0.1, 0.5, link.config))
    assert link._peek_command() == ("periodic", expected)


def test_stop_has_priority_and_commit_clears_it():
    link = make_link()
    link.set_pid(2, 0.1, 0.2, 0.3)
    link.stop()

    kind, line = link._peek_command()
    assert (kind, line) == ("stop", "STOP\n")

    link._commit_command(kind, expected_line=line)
    kind, line = link._peek_command()
    assert kind == "line"
    assert line == "P,2,0.100000,0.200000,0.300000\n"


def test_cancel_position_sends_stop_immediately_and_aborts():
    link = make_link()
    stops = []
    link._send_stop_now = lambda: stops.append(True) or True
    link.position.begin_goal(link.odometry.pose.copy(), 1.0, 0.0, 0.0)

    assert link.cancel_position() is True

    assert link.position.active is False
    assert stops == [True]


def test_set_odometry_pose_updates_pose_without_resetting_distance():
    link = make_link()
    link.odometry.total_distance_m = 3.5

    link.set_odometry_pose(1.0, -2.0, 0.5)

    assert link.odometry.pose.x == 1.0
    assert link.odometry.pose.y == -2.0
    assert link.odometry.pose.theta == 0.5
    assert link.odometry.total_distance_m == 3.5


def test_non_finite_commands_and_pose_are_rejected():
    link = make_link()
    nan = float("nan")
    inf = float("inf")
    assert link.operator_set_velocity(nan, 0.0, 0.0) is False
    assert link.operator_set_rpm(0.0, inf, 0.0, 0.0) is False
    assert link.operator_set_manual(1, nan) is False
    assert link.set_pid(1, nan, 0.0, 0.0) is False
    assert link.set_deadzone(1, inf) is False
    assert link.set_odometry_pose(nan, 0.0, 0.0) is False
    assert link.odometry.pose.x == 0.0
    assert link._target_velocity == (0.0, 0.0, 0.0)
    assert link._target_rpm == (0.0, 0.0, 0.0, 0.0)
    link.release_motion_latch()
    assert link.start_position_goal(nan, 0.0, 0.0) is False
    assert not link.position.active


def test_odometry_ignores_non_finite_telemetry():
    link = make_link()
    before = link.odometry.pose.copy()
    link._update_telemetry(
        Telemetry(1000, [float("nan"), 1.0, 2.0, 3.0], [0.0, 0.0, 0.0, 0.0])
    )
    assert link.odometry.pose.x == before.x
    assert link.odometry.pose.y == before.y
    assert math.isfinite(link.odometry.pose.theta)


def test_reset_odometry_cancels_position_and_sends_stop():
    link = make_link()
    stops = []
    link._send_stop_now = lambda: stops.append(True) or True
    link.position.begin_goal(link.odometry.pose.copy(), 1.0, 0.0, 0.0)

    link.reset_odometry()

    assert link.position.active is False
    assert stops == [True]
    assert link.odometry.pose.x == 0.0
    assert link.odometry.pose.y == 0.0
    assert link.odometry.pose.theta == 0.0


def test_reset_fault_sends_stop_before_frst():
    link = make_link()
    link.set_pid(1, 0.1, 0.2, 0.3)
    link.reset_fault()

    kind, line = link._peek_command()
    assert (kind, line) == ("stop", "STOP\n")
    link._commit_command(kind, expected_line=line)

    kind, line = link._peek_command()
    assert (kind, line) == ("reset_fault", "FRST\n")
    link._commit_command(kind, expected_line=line)

    kind, line = link._peek_command()
    assert kind == "line"


def test_reset_fault_clears_targets_and_does_not_replay_old_velocity():
    link = make_link()
    link.operator_set_velocity(0.3, -0.2, 0.4)
    old_rpm = format_rpm(inverse_kinematics(0.3, -0.2, 0.4, link.config))
    assert old_rpm != "R,0.00,0.00,0.00,0.00\n"
    assert link._peek_command() == ("periodic", old_rpm)
    assert link._handle_incoming_line("F,1,5\n") is True

    link.reset_fault()

    snapshot = link.snapshot()
    assert snapshot["mode"] == "velocity"
    assert snapshot["target_velocity"] == (0.0, 0.0, 0.0)
    assert snapshot["target_rpm"] == (0.0, 0.0, 0.0, 0.0)
    assert snapshot["manual"] == (1, 0.0)

    emitted = []
    for _ in range(4):
        kind, line = link._peek_command()
        emitted.append(line)
        link._commit_command(kind, expected_line=line)

    assert emitted[0] == "STOP\n"
    assert emitted[1] == "FRST\n"
    assert old_rpm not in emitted
    assert all(line == "STOP\n" for line in emitted[2:])

    assert link.operator_set_velocity(0.2, 0.0, 0.0) is True
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.2, 0.0, 0.0, link.config)),
    )


def test_tcp_reconnect_after_fault_does_not_replay_old_velocity():
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    link.operator_set_velocity(0.3, 0.0, 0.0)
    old_rpm = format_rpm(inverse_kinematics(0.3, 0.0, 0.0, config))
    assert link._handle_incoming_line("F,1,1\n") is True

    link.reset_fault()
    assert link.reconnect() is True

    emitted = []
    for _ in range(4):
        kind, line = link._peek_command()
        emitted.append(line)
        link._commit_command(kind, expected_line=line)

    assert all(line == "STOP\n" for line in emitted)
    assert old_rpm not in emitted

    link._update_telemetry(Telemetry(2, [0, 0, 0, 0], [0, 0, 0, 0]))
    emitted = []
    for _ in range(4):
        kind, line = link._peek_command()
        emitted.append(line)
        link._commit_command(kind, expected_line=line)

    assert all(line == "STOP\n" for line in emitted)
    assert old_rpm not in emitted

    link.operator_set_velocity(0.2, 0.0, 0.0)
    kind, line = link._peek_command()
    assert kind == "periodic"
    assert line != old_rpm


def test_reset_fault_during_tcp_disconnect_keeps_safe_order():
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    link.operator_set_velocity(0.3, 0.0, 0.0)
    link._handle_incoming_line("F,1,1\n")
    link._set_connected(False, "disconnected")
    link.stop()
    link.reset_fault()

    assert link._peek_command() == ("stop", "STOP\n")
    link._commit_command("stop", expected_line="STOP\n")
    assert link._peek_command() == ("reset_fault", "FRST\n")
    link._commit_command("reset_fault", expected_line="FRST\n")
    assert link._peek_command() == ("stop", "STOP\n")
    link._commit_command("stop", expected_line="STOP\n")
    assert link.operator_set_velocity(0.2, 0.0, 0.0) is True
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.2, 0.0, 0.0, config)),
    )


def test_incoming_fault_lines_update_snapshot():
    link = make_link()
    assert link._handle_incoming_line("F,1,5\n") is True
    snapshot = link.snapshot()
    assert snapshot["fault_code"] == 1
    assert snapshot["fault_mask"] == 5

    assert link._handle_incoming_line("F,0,0\n") is True
    snapshot = link.snapshot()
    assert snapshot["fault_code"] == 0
    assert snapshot["reset_ok"] is True

    assert link._handle_incoming_line("FRST,ERR,UNSAFE\n") is True
    snapshot = link.snapshot()
    assert snapshot["reset_ok"] is False
    assert snapshot["reset_error"] == "UNSAFE"

    assert link._handle_incoming_line("T,1,0,0,0,0,0,0,0,0\n") is False


def test_ping_has_priority_over_tuning_lines():
    link = make_link()
    link.set_deadzone(1, 0.05)
    link.ping()

    kind, line = link._peek_command()
    assert (kind, line) == ("ping", "PING\n")
    link._commit_command(kind, expected_line=line)

    kind, line = link._peek_command()
    assert (kind, line) == ("line", "D,1,0.0500\n")


def test_mismatched_commit_keeps_line_queued():
    link = make_link()
    link.set_pid(1, 0.1, 0.2, 0.3)
    kind, line = link._peek_command()
    link._commit_command(kind, expected_line="P,1,9,9,9\n")
    assert link._peek_command() == (kind, line)


def test_rpm_and_manual_modes_repeat_periodically():
    link = make_link()
    link.operator_set_rpm(1.0, 2.0, 3.5, -4.0)
    assert link._peek_command() == ("periodic", "R,1.00,2.00,3.50,-4.00\n")

    link.operator_set_manual(3, 0.25)
    assert link._peek_command() == ("periodic", "M,3,0.2500\n")


def test_velocity_after_manual_switches_mode():
    link = make_link()
    link.operator_set_manual(1, 0.5)
    link.operator_set_velocity(0.0, 0.0, 0.0)
    assert link._peek_command() == ("periodic", "R,0.00,0.00,0.00,0.00\n")


def test_command_rate_default_is_50_hz():
    config = RobotConfig()
    assert config.command_rate_hz == 50.0
    assert config.command_period_s == 0.02


def test_telemetry_freshness():
    link = RobotLink(RobotConfig())
    assert link.telemetry_fresh() is False
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    assert link.telemetry_fresh() is True


def test_no_motion_command_is_queued_before_or_at_first_telemetry():
    link = RobotLink(RobotConfig())
    link.operator_set_velocity(1.0, 0.0, 0.0)
    assert link.telemetry_fresh() is False
    assert link._peek_command() == ("stop", "STOP\n")

    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    assert link._peek_command() == ("stop", "STOP\n")

    link.operator_set_velocity(0.5, 0.0, 0.0)
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.5, 0.0, 0.0, link.config)),
    )


def test_stale_telemetry_blocks_tuning_lines_until_telemetry_returns():
    link = RobotLink(RobotConfig())
    link.set_pid(1, 0.1, 0.2, 0.3)
    assert link._peek_command() == ("stop", "STOP\n")

    link._update_telemetry(Telemetry(2, [0, 0, 0, 0], [0, 0, 0, 0]))
    assert link._peek_command() == ("line", "P,1,0.100000,0.200000,0.300000\n")


def test_parse_discovery_response():
    from robot_host.discovery import parse_response

    assert parse_response(b"ROBOT!172.20.10.10:8080\n") == ("172.20.10.10", 8080)
    assert parse_response(b"ROBOT!10.0.0.5\n") == ("10.0.0.5", 8080)
    assert parse_response(b"T,1,0,0,0,0,0,0,0,0\n") is None
    assert parse_response(b"ROBOT!") is None
    assert parse_response(b"ROBOT!1.2.3.4:abc\n") is None


def test_tcp_connect_sends_auth_before_commands(monkeypatch):
    sock = _FakeSocket([b"AUTH,OK\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection",
        lambda *args, **kwargs: sock,
    )
    config = RobotConfig(
        transport="tcp", tcp_host="1.2.3.4", tcp_port=8080, tcp_token="lab-token"
    )
    link = TcpLink(config)

    assert link._connect() is sock
    assert sock.sent == [b"AUTH,lab-token\n"]


def test_tcp_connect_waits_for_auth_ok_after_boot_logs(monkeypatch):
    sock = _FakeSocket([b"[TCP] Client connected\n", b"AUTH,OK\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection",
        lambda *args, **kwargs: sock,
    )
    config = RobotConfig(transport="tcp", tcp_token="lab-token")
    link = TcpLink(config)

    assert link._connect() is sock
    assert sock.sent == [b"AUTH,lab-token\n"]
    assert sock.chunks == []


def test_tcp_connect_rejects_auth_error_and_closes_socket(monkeypatch):
    sock = _FakeSocket([b"AUTH,ERR\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection",
        lambda *args, **kwargs: sock,
    )
    config = RobotConfig(transport="tcp", tcp_token="bad-token")
    link = TcpLink(config)

    try:
        link._connect()
    except PermissionError as exc:
        assert "từ chối AUTH" in str(exc)
    else:
        raise AssertionError("expected AUTH rejection")
    assert sock.closed is True


def test_tcp_connect_requires_token(monkeypatch):
    called = []

    def _unexpected_connect(*args, **kwargs):
        called.append(True)
        return _FakeSocket()

    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", _unexpected_connect
    )
    config = RobotConfig(
        transport="tcp", tcp_host="1.2.3.4", tcp_port=8080, tcp_token=""
    )
    link = TcpLink(config)

    try:
        link._connect()
    except ValueError as exc:
        assert "ROBOT_CONTROL_TOKEN" in str(exc)
    else:
        raise AssertionError("expected missing-token error")
    assert called == []


def test_writer_send_timeout_is_not_fatal(capsys):
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    sock = _FakeSocket(send_errors=[socket.timeout("slow")])
    link._socket = sock
    link._set_connected(True, "")

    link._send_command_once()

    assert link.snapshot()["connected"] is True
    assert link._socket is sock
    assert sock.shutdown_calls == 0
    assert sock.closed is False
    assert "send timeout streak=1" in capsys.readouterr().out


def test_writer_repeated_timeouts_drop_socket(capsys):
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    sock = _FakeSocket(
        send_errors=[socket.timeout("a"), socket.timeout("b"), socket.timeout("c")]
    )
    link._socket = sock
    link._set_connected(True, "")

    for _ in range(3):
        link._send_command_once()

    assert link.snapshot()["connected"] is False
    assert link._socket is None
    assert sock.shutdown_calls == 1
    assert sock.closed is True
    assert "too many send timeouts" in capsys.readouterr().out


def test_writer_send_error_closes_and_clears_socket(capsys):
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    sock = _FakeSocket(send_errors=[ConnectionResetError("reset")])
    link._socket = sock
    link._set_connected(True, "")

    link._send_command_once()

    assert link.snapshot()["connected"] is False
    assert link._socket is None
    assert sock.shutdown_calls == 1
    assert sock.closed is True
    assert "send failed ConnectionResetError" in capsys.readouterr().out


def test_reader_cleanup_does_not_clear_newer_socket(capsys):
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    stale = _FakeSocket()
    current = _FakeSocket()
    link._socket = current

    link._close_socket(stale, "reader", "stale socket")

    assert link._socket is current
    assert stale.closed is True
    assert current.closed is False
    assert "stale socket" in capsys.readouterr().out


def test_reconnect_closes_published_socket():
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    sock = _FakeSocket()
    link._socket = sock

    assert link.reconnect() is True

    assert link._socket is None
    assert sock.shutdown_calls == 1
    assert sock.closed is True


def test_tcp_link_set_endpoint_and_reconnect():
    config = RobotConfig(transport="tcp", tcp_host="1.2.3.4", tcp_port=8080)
    link = TcpLink(config)
    generation = link._current_control_generation()
    assert link.set_endpoint("10.0.0.9", 9000) is True
    assert config.tcp_host == "10.0.0.9"
    assert config.tcp_port == 9000
    assert link._current_control_generation() > generation
    assert link.reconnect() is True
    assert link._peek_command()[0] == "stop"


def make_tcp_link():
    config = RobotConfig(
        transport="tcp",
        tcp_host="1.2.3.4",
        tcp_port=8080,
        tcp_token="lab-token",
    )
    link = TcpLink(config)
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    return link


def test_writer_timeout_streak_resets_after_success():
    link = make_tcp_link()
    sock = _FakeSocket(send_errors=[socket.timeout("a"), None, socket.timeout("b")])
    link._socket = sock
    link._set_connected(True, "")

    for _ in range(3):
        link._send_command_once()

    assert link._write_timeout_streak == 1
    assert link.snapshot()["connected"] is True
    assert link._socket is sock


def test_timeout_streak_resets_when_socket_changes():
    link = make_tcp_link()
    old = _FakeSocket(send_errors=[socket.timeout("a"), socket.timeout("b")])
    link._socket = old
    link._set_connected(True, "")

    link._send_command_once()
    link._send_command_once()
    assert link._write_timeout_streak == 2

    link._close_socket(old, "test", "swap")
    assert link._write_timeout_streak == 0

    new = _FakeSocket(send_errors=[socket.timeout("new")])
    assert link._publish_socket(new, link._generation()) is True
    assert link._write_timeout_streak == 0

    link._send_command_once()

    assert link._write_timeout_streak == 1
    assert link._socket is new
    assert link.snapshot()["connected"] is True


def test_new_socket_does_not_inherit_exhausted_timeout_streak(capsys):
    link = make_tcp_link()
    first = _FakeSocket(
        send_errors=[socket.timeout("a"), socket.timeout("b"), socket.timeout("c")]
    )
    link._socket = first
    link._set_connected(True, "")

    for _ in range(3):
        link._send_command_once()

    assert link._socket is None
    assert link._write_timeout_streak == 0

    second = _FakeSocket(send_errors=[socket.timeout("new")])
    assert link._publish_socket(second, link._generation()) is True
    link._send_command_once()

    assert link._write_timeout_streak == 1
    assert link._socket is second
    assert link.snapshot()["connected"] is True
    capsys.readouterr()


def test_stale_writer_error_does_not_overwrite_new_connection(capsys):
    link = make_tcp_link()
    old = _BlockingSendSocket(
        send_errors=[ConnectionResetError("old socket")], block_first_send=True
    )
    new = _FakeSocket()
    link._socket = old
    link._set_connected(True, "")

    thread = threading.Thread(target=link._send_command_once)
    thread.start()
    assert old.send_started.wait(2.0)
    link._socket = new
    link._set_connected(True, "new connection healthy")
    old.release_send.set()
    thread.join(2.0)

    assert not thread.is_alive()
    assert link.snapshot()["connected"] is True
    assert link.snapshot()["error"] == "new connection healthy"
    assert link._socket is new
    assert new.closed is False
    assert old.closed is True
    capsys.readouterr()


def test_reader_failure_does_not_overwrite_newer_connection(capsys):
    link = make_tcp_link()
    stale = _FakeSocket()

    def failing_recv(size):
        raise ConnectionError("reader boom")

    stale.recv = failing_recv
    new = _FakeSocket()
    link._connect = lambda: stale

    original_set_connected = link._set_connected
    set_false_started = threading.Event()
    release_set_false = threading.Event()

    def hooked_set_connected(connected, error=""):
        if not connected and "reader boom" in error:
            set_false_started.set()
            assert release_set_false.wait(2.0)
        return original_set_connected(connected, error)

    link._set_connected = hooked_set_connected
    publish_done = threading.Event()
    published = []

    def publish_new():
        published.append(link._publish_socket(new, link._generation()))
        publish_done.set()

    reader = threading.Thread(target=link._reader_loop)
    reader.start()
    assert set_false_started.wait(2.0)

    publisher = threading.Thread(target=publish_new)
    publisher.start()
    assert not publish_done.wait(0.1)

    release_set_false.set()
    assert publish_done.wait(2.0)
    publisher.join(2.0)

    deadline = time.monotonic() + 2.0
    while link._current_socket() is not new and time.monotonic() < deadline:
        time.sleep(0.01)

    assert published == [True]
    assert link._socket is new
    assert link.snapshot()["connected"] is True
    assert link.snapshot()["error"] == ""
    assert stale.closed is True

    link.close()
    reader.join(2.0)
    assert not reader.is_alive()
    capsys.readouterr()


def test_writer_error_sets_connected_while_holding_socket_lock(capsys):
    link = make_tcp_link()
    old = _FakeSocket(send_errors=[ConnectionResetError("boom")])
    new = _FakeSocket()
    link._socket = old
    link._set_connected(True, "")

    original_set_connected = link._set_connected
    set_false_started = threading.Event()
    release_set_false = threading.Event()

    def hooked_set_connected(connected, error=""):
        if not connected and "ConnectionResetError" in error:
            set_false_started.set()
            assert release_set_false.wait(2.0)
        return original_set_connected(connected, error)

    original_close_socket = link._close_socket
    close_called = threading.Event()
    release_close = threading.Event()

    def hooked_close_socket(sock, role, reason):
        if sock is old and role == "writer":
            close_called.set()
            assert release_close.wait(2.0)
        return original_close_socket(sock, role, reason)

    link._set_connected = hooked_set_connected
    link._close_socket = hooked_close_socket

    publish_done = threading.Event()
    published = []

    def publish_new():
        published.append(link._publish_socket(new, link._generation()))
        publish_done.set()

    writer = threading.Thread(target=link._send_command_once)
    writer.start()
    assert set_false_started.wait(2.0)

    publisher = threading.Thread(target=publish_new)
    publisher.start()
    assert not publish_done.wait(0.1)

    release_set_false.set()
    assert close_called.wait(2.0)
    assert publish_done.wait(2.0)
    release_close.set()
    writer.join(2.0)
    publisher.join(2.0)

    assert not writer.is_alive()
    assert not publisher.is_alive()
    assert published == [True]
    assert link._socket is new
    assert link.snapshot()["connected"] is True
    assert link.snapshot()["error"] == ""
    capsys.readouterr()


def test_close_stop_is_serialized_with_writer_send():
    link = make_tcp_link()
    lock = _CountingRLock()
    link._send_lock = lock
    sock = _BlockingSendSocket(block_first_send=True)
    link._socket = sock
    _, expected_line = link._peek_command()

    thread = threading.Thread(target=link._send_command_once)
    thread.start()
    assert sock.send_started.wait(2.0)
    assert lock.acquire_started == 1
    assert lock.acquire_granted == 1
    assert sock.active_sends == 1

    closer = threading.Thread(target=link.close)
    closer.start()
    assert lock.wait_for_started(2)
    assert lock.acquire_granted == 1
    assert sock.active_sends == 1
    sock.release_send.set()
    assert lock.wait_for_granted(2)
    thread.join(2.0)
    closer.join(2.0)

    assert not thread.is_alive()
    assert not closer.is_alive()
    assert sock.max_active_sends == 1
    assert sock.sent == [expected_line.encode("ascii"), b"STOP\n"]


def test_reconnect_during_connect_discards_stale_socket(capsys):
    link = make_tcp_link()
    stale = _FakeSocket([b"AUTH,OK\n"])
    fresh = _BlockingRecvSocket([b"AUTH,OK\n"])
    started = threading.Event()
    release = threading.Event()
    connect_calls = []

    def fake_connect():
        connect_calls.append(len(connect_calls) + 1)
        if len(connect_calls) == 1:
            started.set()
            assert release.wait(2.0)
            return stale
        return fresh

    link._connect = fake_connect
    thread = threading.Thread(target=link._reader_loop)
    thread.start()
    assert started.wait(2.0)

    link.reconnect()
    release.set()

    deadline = time.monotonic() + 2.0
    while link._current_socket() is not fresh and time.monotonic() < deadline:
        time.sleep(0.01)

    assert stale.closed is True
    assert link._socket is fresh
    assert connect_calls == [1, 2]
    assert "discarding socket from stale endpoint" in capsys.readouterr().out

    link.close()
    fresh.release_recv.set()
    thread.join(2.0)
    assert not thread.is_alive()


def test_set_endpoint_during_connect_bumps_generation():
    link = make_tcp_link()
    generation = link._generation()
    stale = _FakeSocket([b"AUTH,OK\n"])

    assert link.set_endpoint("10.0.0.9", 9000) is True

    assert link._generation() != generation
    assert link._publish_socket(stale, generation) is False
    assert stale.closed is True
    assert link._socket is None


def test_backoff_updates_are_bounded_and_reset_by_reconnect():
    link = make_tcp_link()
    link._set_backoff(3.0)
    assert link._get_backoff() == 3.0

    assert link.reconnect() is True
    assert link._get_backoff() == 0.5

    assert link._bump_backoff() == 1.0
    assert link._bump_backoff() == 2.0
    assert link._bump_backoff() == 4.0
    assert link._bump_backoff() == 4.0


def test_close_socket_is_idempotent(capsys):
    link = make_tcp_link()
    sock = _FakeSocket()
    link._socket = sock

    link._close_socket(sock, "close", "shutdown")
    link._close_socket(sock, "reader", "loop exit")

    assert sock.shutdown_calls == 1
    assert sock.close_calls == 1
    assert capsys.readouterr().out.count("socket closed") == 1


def test_reconnect_with_stale_telemetry_sends_stop_first():
    link = make_tcp_link()
    link.operator_set_velocity(0.3, 0.0, 0.0)
    _, old_line = link._peek_command()
    assert old_line.startswith("R,")

    link.reconnect()
    with link._lock:
        link._telemetry_monotonic = time.monotonic() - 10.0

    sock = _FakeSocket()
    assert link._publish_socket(sock, link._generation()) is True
    link._send_command_once()

    assert sock.sent == [b"STOP\n"]
    assert old_line not in [line.decode("ascii") for line in sock.sent]


def test_fresh_old_telemetry_after_reconnect_only_sends_stop():
    link = make_tcp_link()
    assert link.snapshot()["telemetry"] is not None

    link.reconnect()
    link.operator_set_velocity(0.3, 0.0, 0.0)
    sock = _FakeSocket()
    assert link._publish_socket(sock, link._generation()) is True

    for _ in range(3):
        link._send_command_once()

    assert sock.sent == [b"STOP\n", b"STOP\n", b"STOP\n"]


def test_new_generation_telemetry_requires_new_operator_target():
    link = make_tcp_link()
    link.reconnect()
    link.operator_set_velocity(0.3, 0.0, 0.0)
    sock = _FakeSocket()
    assert link._publish_socket(sock, link._generation()) is True

    link._send_command_once()
    assert sock.sent == [b"STOP\n"]

    generation = link._current_connection_generation()
    assert link._update_telemetry_for_generation(
        Telemetry(2, [0, 0, 0, 0], [0, 0, 0, 0]), generation
    ) is True
    link._send_command_once()
    assert sock.sent == [b"STOP\n", b"STOP\n"]

    link.operator_set_velocity(0.3, 0.0, 0.0)
    link._send_command_once()

    expected = format_rpm(inverse_kinematics(0.3, 0.0, 0.0, link.config))
    assert sock.sent[-1] == expected.encode("ascii")


def test_stale_generation_telemetry_is_rejected():
    link = make_tcp_link()
    link.reconnect()
    first = _FakeSocket()
    assert link._publish_socket(first, link._generation()) is True
    old_generation = link._current_connection_generation()

    link.reconnect()
    second = _FakeSocket()
    assert link._publish_socket(second, link._generation()) is True
    new_generation = link._current_connection_generation()
    assert old_generation != new_generation

    assert link._update_telemetry_for_generation(
        Telemetry(3, [0, 0, 0, 0], [0, 0, 0, 0]), old_generation
    ) is False
    link._send_command_once()

    assert link.snapshot()["telemetry"] is None
    assert second.sent == [b"STOP\n"]


def test_repeated_reconnects_keep_waiting_for_telemetry():
    link = make_tcp_link()
    for _ in range(3):
        assert link.reconnect() is True

    sock = _FakeSocket()
    assert link._publish_socket(sock, link._generation()) is True

    for _ in range(2):
        link._send_command_once()

    assert sock.sent == [b"STOP\n", b"STOP\n"]
    assert link._current_control_generation() >= 3


def test_two_threads_close_socket_concurrently(capsys):
    link = make_tcp_link()
    sock = _FakeSocket()
    link._socket = sock
    barrier = threading.Barrier(2)
    errors = []

    def close_socket(role):
        try:
            barrier.wait(2.0)
            link._close_socket(sock, role, "concurrent close")
        except Exception as exc:
            errors.append(exc)

    threads = [
        threading.Thread(target=close_socket, args=("reader",)),
        threading.Thread(target=close_socket, args=("writer",)),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(2.0)

    assert not any(thread.is_alive() for thread in threads)
    assert errors == []
    assert sock.shutdown_calls == 1
    assert sock.close_calls == 1
    assert capsys.readouterr().out.count("socket closed") == 1


def test_backoff_stress_between_reader_and_reconnect():
    link = make_tcp_link()
    barrier = threading.Barrier(2)
    errors = []

    def reader_updates():
        try:
            barrier.wait(2.0)
            for _ in range(500):
                link._bump_backoff()
        except Exception as exc:
            errors.append(exc)

    def reconnect_updates():
        try:
            barrier.wait(2.0)
            for _ in range(500):
                link.reconnect()
        except Exception as exc:
            errors.append(exc)

    threads = [
        threading.Thread(target=reader_updates),
        threading.Thread(target=reconnect_updates),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(5.0)

    assert not any(thread.is_alive() for thread in threads)
    assert errors == []
    assert 0.5 <= link._get_backoff() <= 4.0


def test_set_endpoint_through_reader_loop_during_blocked_connect(capsys):
    link = make_tcp_link()
    stale = _FakeSocket([b"AUTH,OK\n"])
    fresh = _BlockingRecvSocket([b"AUTH,OK\n"])
    started = threading.Event()
    release = threading.Event()
    connect_calls = []

    def fake_connect():
        connect_calls.append(len(connect_calls) + 1)
        if len(connect_calls) == 1:
            started.set()
            assert release.wait(2.0)
            return stale
        return fresh

    link._connect = fake_connect
    thread = threading.Thread(target=link._reader_loop)
    thread.start()
    assert started.wait(2.0)

    assert link.set_endpoint("10.0.0.9", 9000) is True
    release.set()

    deadline = time.monotonic() + 2.0
    while link._current_socket() is not fresh and time.monotonic() < deadline:
        time.sleep(0.01)

    assert stale.closed is True
    assert link.config.tcp_host == "10.0.0.9"
    assert link.config.tcp_port == 9000
    assert link._socket is fresh
    assert connect_calls == [1, 2]
    assert "discarding socket from stale endpoint" in capsys.readouterr().out

    link.close()
    fresh.release_recv.set()
    thread.join(2.0)
    assert not thread.is_alive()


def test_set_endpoint_same_endpoint_keeps_generation_and_control():
    link = make_tcp_link()
    link.operator_set_velocity(0.2, -0.1, 0.5)
    expected = format_rpm(inverse_kinematics(0.2, -0.1, 0.5, link.config))
    control = link._current_control_generation()
    connection = link._current_connection_generation()

    assert link.set_endpoint("1.2.3.4", 8080) is True

    assert link._current_control_generation() == control
    assert link._current_connection_generation() == connection
    assert link.snapshot()["telemetry"] is not None
    assert link._peek_command() == ("periodic", expected)


def test_set_endpoint_same_endpoint_can_force_reconnect():
    link = make_tcp_link()
    link.operator_set_velocity(0.3, 0.0, 0.0)
    control = link._current_control_generation()
    sock = _FakeSocket()
    link._socket = sock

    assert link.set_endpoint("1.2.3.4", 8080, force_reconnect=True) is True

    assert link._current_control_generation() > control
    assert link._peek_command() == ("stop", "STOP\n")
    assert link._socket is None
    assert sock.shutdown_calls == 1


def test_publish_and_close_race_never_leaves_connected_without_socket():
    link = make_tcp_link()
    sock = _FakeSocket()
    generation = link._generation()
    original_set_connected = link._set_connected
    publish_ready = threading.Event()
    release_publish = threading.Event()
    errors = []

    def hooked_set_connected(connected, error=""):
        if connected:
            publish_ready.set()
            assert release_publish.wait(2.0)
        return original_set_connected(connected, error)

    def publish():
        try:
            link._publish_socket(sock, generation)
        except Exception as exc:
            errors.append(exc)

    def close_after_disconnected():
        try:
            assert publish_ready.wait(2.0)
            link._set_connected(False, "writer failed")
            link._close_socket(sock, "writer", "send failed")
        except Exception as exc:
            errors.append(exc)

    link._set_connected = hooked_set_connected
    publisher = threading.Thread(target=publish)
    closer = threading.Thread(target=close_after_disconnected)
    publisher.start()
    closer.start()
    assert publish_ready.wait(2.0)
    release_publish.set()
    publisher.join(2.0)
    closer.join(2.0)

    assert not publisher.is_alive()
    assert not closer.is_alive()
    assert errors == []
    assert link._socket is None
    assert link.snapshot()["connected"] is False
    assert link.snapshot()["error"] == "send failed"


def test_reader_rejects_late_telemetry_from_old_generation(monkeypatch):
    config = RobotConfig(
        transport="tcp",
        tcp_host="1.2.3.4",
        tcp_port=8080,
        tcp_token="lab-token",
    )
    link = TcpLink(config)
    old_socket = _FakeSocket([b"AUTH,OK\n", b"T,1,0,0,0,0,0,0,0,0\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection",
        lambda *args, **kwargs: old_socket,
    )

    original_update = link._update_telemetry_for_generation
    telemetry_seen = threading.Event()
    release_telemetry = threading.Event()
    telemetry_done = threading.Event()
    generations = []

    def delayed_update(telemetry, generation):
        generations.append(generation)
        telemetry_seen.set()
        assert release_telemetry.wait(2.0)
        result = original_update(telemetry, generation)
        telemetry_done.set()
        return result

    link._update_telemetry_for_generation = delayed_update
    thread = threading.Thread(target=link._reader_loop)
    thread.start()
    assert telemetry_seen.wait(2.0)

    old_generation = link._current_connection_generation()
    assert generations[0] == old_generation
    assert link._current_control_generation() == old_generation

    link.reconnect()
    assert link._current_control_generation() > old_generation
    release_telemetry.set()
    assert telemetry_done.wait(2.0)

    assert link.snapshot()["telemetry"] is None
    assert link._peek_command() == ("stop", "STOP\n")

    link.close()
    thread.join(2.0)
    assert not thread.is_alive()


def test_close_during_reader_telemetry_invalidates_once(monkeypatch):
    config = RobotConfig(
        transport="tcp",
        tcp_host="1.2.3.4",
        tcp_port=8080,
        tcp_token="lab-token",
    )
    link = TcpLink(config)
    sock = _FakeSocket([b"AUTH,OK\n", b"T,1,0,0,0,0,0,0,0,0\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection",
        lambda *args, **kwargs: sock,
    )

    original_update = link._update_telemetry_for_generation
    telemetry_seen = threading.Event()
    release_telemetry = threading.Event()
    telemetry_done = threading.Event()

    def delayed_update(telemetry, generation):
        telemetry_seen.set()
        assert release_telemetry.wait(2.0)
        result = original_update(telemetry, generation)
        telemetry_done.set()
        return result

    link._update_telemetry_for_generation = delayed_update
    thread = threading.Thread(target=link._reader_loop)
    thread.start()
    assert telemetry_seen.wait(2.0)

    before = link._current_control_generation()
    current = link._current_socket()
    assert current is sock
    link._close_socket(current, "test", "mid telemetry")

    assert link._current_control_generation() == before + 1
    assert link._current_socket() is None
    release_telemetry.set()
    assert telemetry_done.wait(2.0)

    assert link._current_control_generation() == before + 1
    assert link.snapshot()["telemetry"] is None
    assert link._peek_command() == ("stop", "STOP\n")

    link.close()
    thread.join(2.0)
    assert not thread.is_alive()


def test_tcp_reconnect_drops_pending_ping_and_tuning():
    link = make_tcp_link()
    link.ping()
    link.set_pid(1, 0.1, 0.2, 0.3)
    link.reconnect()
    sock = _FakeSocket()
    assert link._publish_socket(sock, link._generation()) is True

    for _ in range(3):
        assert link._peek_command() == ("stop", "STOP\n")
        link._commit_command("stop", expected_line="STOP\n")

    generation = link._current_connection_generation()
    assert link._update_telemetry_for_generation(
        Telemetry(2, [0, 0, 0, 0], [0, 0, 0, 0]), generation
    ) is True

    assert link._peek_command() == ("stop", "STOP\n")
    link._commit_command("stop", expected_line="STOP\n")
    assert link._peek_command() == ("stop", "STOP\n")


def test_reconnect_while_connected_clears_connected_state():
    link = make_tcp_link()
    sock = _FakeSocket()
    link._socket = sock
    link._set_connected(True, "")

    assert link.reconnect() is True

    assert link._socket is None
    assert link.snapshot()["connected"] is False
    assert link.snapshot()["error"] == "reconnect requested"


def test_set_endpoint_changed_while_connected_clears_connected_state():
    link = make_tcp_link()
    sock = _FakeSocket()
    link._socket = sock
    link._set_connected(True, "")

    assert link.set_endpoint("10.0.0.9", 9000) is True

    assert link._socket is None
    assert link.snapshot()["connected"] is False
    assert link.snapshot()["error"] == "endpoint changed"


def test_force_reconnect_while_connected_clears_connected_state():
    link = make_tcp_link()
    sock = _FakeSocket()
    link._socket = sock
    link._set_connected(True, "")

    assert link.set_endpoint("1.2.3.4", 8080, force_reconnect=True) is True

    assert link._socket is None
    assert link.snapshot()["connected"] is False
    assert link.snapshot()["error"] == "reconnect requested"


class _BlockingConfig(object):
    def __init__(self, config):
        self._config = config
        self.host_read = threading.Event()
        self.allow_host = threading.Event()

    def __getattr__(self, name):
        return getattr(self._config, name)

    @property
    def tcp_host(self):
        self.host_read.set()
        assert self.allow_host.wait(2.0)
        return self._config.tcp_host

    @tcp_host.setter
    def tcp_host(self, value):
        self._config.tcp_host = value

    @property
    def tcp_port(self):
        return self._config.tcp_port

    @tcp_port.setter
    def tcp_port(self, value):
        self._config.tcp_port = value


def test_connect_reads_endpoint_atomically_during_set_endpoint(monkeypatch):
    link = make_tcp_link()
    blocking_config = _BlockingConfig(link.config)
    link.config = blocking_config
    stale = _FakeSocket([b"AUTH,OK\n"])
    observed = []
    connect_called = threading.Event()

    def fake_create_connection(address, timeout):
        if observed:
            raise RuntimeError("unexpected second connect")
        observed.append(address)
        connect_called.set()
        return stale

    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", fake_create_connection
    )
    thread = threading.Thread(target=link._reader_loop)
    thread.start()
    assert blocking_config.host_read.wait(2.0)

    changed = threading.Event()

    def change_endpoint():
        link.set_endpoint("10.0.0.9", 9000)
        changed.set()

    changer = threading.Thread(target=change_endpoint)
    changer.start()

    assert not changed.wait(0.1)
    assert observed == []
    blocking_config.allow_host.set()
    assert changed.wait(2.0)
    assert connect_called.wait(2.0)

    deadline = time.monotonic() + 2.0
    while not stale.closed and time.monotonic() < deadline:
        time.sleep(0.01)

    link.close()
    thread.join(2.0)
    changer.join(2.0)

    assert not thread.is_alive()
    assert not changer.is_alive()
    assert observed == [("1.2.3.4", 8080)]
    assert link.config.tcp_host == "10.0.0.9"
    assert link.config.tcp_port == 9000
    assert stale.closed is True
    assert link.snapshot()["connected"] is False


def test_reconnect_between_peek_and_send_prevents_old_command():
    link = make_tcp_link()
    link.operator_set_velocity(0.3, 0.0, 0.0)
    old_line = format_rpm(inverse_kinematics(0.3, 0.0, 0.0, link.config))
    old_socket = _FakeSocket()
    link._socket = old_socket
    link._set_connected(True, "")

    original_peek = link._peek_command
    peeked = threading.Event()
    release_peek = threading.Event()

    def delayed_peek():
        kind, line = original_peek()
        peeked.set()
        assert release_peek.wait(2.0)
        return kind, line

    link._peek_command = delayed_peek
    writer = threading.Thread(target=link._send_command_once)
    writer.start()
    assert peeked.wait(2.0)

    link.reconnect()
    release_peek.set()
    writer.join(2.0)

    assert not writer.is_alive()
    assert old_socket.sent == []
    assert old_line.encode("ascii") not in old_socket.sent
    assert link._socket is None
    assert link._peek_command() == ("stop", "STOP\n")

    new_socket = _FakeSocket()
    assert link._publish_socket(new_socket, link._generation()) is True
    link._send_command_once()
    assert new_socket.sent == [b"STOP\n"]


class _WakeableRecvSocket(_FakeSocket):
    def __init__(self, chunks=()):
        _FakeSocket.__init__(self, chunks)
        self.block_started = threading.Event()
        self.release_recv = threading.Event()

    def recv(self, size):
        if self.chunks:
            return _FakeSocket.recv(self, size)
        if self.closed:
            raise ConnectionError("socket closed")
        self.block_started.set()
        if not self.release_recv.wait(2.0):
            raise AssertionError("recv release timeout")
        raise ConnectionError("recv released")

    def shutdown(self, how):
        _FakeSocket.shutdown(self, how)
        self.release_recv.set()


class _BlockingShutdownSocket(_FakeSocket):
    def __init__(self):
        _FakeSocket.__init__(self)
        self.shutdown_started = threading.Event()
        self.release_shutdown = threading.Event()

    def shutdown(self, how):
        self.shutdown_started.set()
        if not self.release_shutdown.wait(2.0):
            raise AssertionError("shutdown release timeout")
        _FakeSocket.shutdown(self, how)


def test_close_wakes_reader_from_backoff(capsys):
    link = make_tcp_link()

    def failing_connect():
        raise ConnectionError("boom")

    link._connect = failing_connect
    link._set_backoff(4.0)
    failure_seen = threading.Event()
    original_set_connected = link._set_connected

    def hooked_set_connected(connected, error=""):
        if not connected and "boom" in error:
            failure_seen.set()
        return original_set_connected(connected, error)

    link._set_connected = hooked_set_connected
    backoff_started = threading.Event()
    original_wait = link._wakeup.wait

    def hooked_wait(timeout=None):
        backoff_started.set()
        return original_wait(timeout)

    link._wakeup.wait = hooked_wait
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert backoff_started.wait(2.0)

    link.close()
    reader.join(1.0)

    assert not reader.is_alive()
    assert link.snapshot()["connected"] is False
    capsys.readouterr()


def test_close_during_blocked_connect_shuts_down_connecting_socket(
    monkeypatch, capsys
):
    link = make_tcp_link()
    sock = _WakeableRecvSocket()
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", lambda *args, **kwargs: sock
    )
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert sock.block_started.wait(2.0)

    link.close()
    reader.join(2.0)

    assert not reader.is_alive()
    assert sock.shutdown_calls == 1
    assert sock.closed is True
    assert link.snapshot()["connected"] is False
    capsys.readouterr()


def test_publish_waits_for_stale_reader_socket_close(capsys):
    link = make_tcp_link()
    stale = _BlockingShutdownSocket()

    def failing_recv(size):
        raise ConnectionError("reader boom")

    stale.recv = failing_recv
    connect_calls = []

    def connect_once():
        if connect_calls:
            raise ConnectionError("test reader stopped")
        connect_calls.append(1)
        return stale

    link._connect = connect_once
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert stale.shutdown_started.wait(2.0)

    new = _FakeSocket()
    published = []
    publish_done = threading.Event()

    def publish_new():
        try:
            published.append(link._publish_socket(new, link._generation()))
        finally:
            publish_done.set()

    publisher = threading.Thread(target=publish_new)
    publisher.start()
    assert not publish_done.wait(0.1)

    stale.release_shutdown.set()
    assert publish_done.wait(2.0)
    publisher.join(2.0)
    stale.release_shutdown.set()
    reader.join(2.0)

    assert published == [True]
    assert stale.closed is True
    assert link._socket is new
    assert link.snapshot()["connected"] is True
    link.close()
    capsys.readouterr()


def test_close_from_reader_thread_does_not_join_self(capsys):
    link = make_tcp_link()
    sock = _FakeSocket([b"AUTH,OK\n", b"X\n"])
    link._connect = lambda: sock
    line_seen = threading.Event()
    release_line = threading.Event()
    original_handle = link._handle_incoming_line

    def handle_line(line):
        if line == "X":
            line_seen.set()
            assert release_line.wait(2.0)
            link.close()
            return None
        return original_handle(line)

    link._handle_incoming_line = handle_line
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert line_seen.wait(2.0)
    release_line.set()
    reader.join(2.0)

    assert not reader.is_alive()
    assert sock.closed is True
    capsys.readouterr()


def test_pending_lines_are_bounded_and_clearable():
    link = RobotLink(RobotConfig(transport="sim"))
    for index in range(PENDING_LINE_LIMIT + 10):
        link._pending_lines.append("X,%d" % index)

    assert len(link._pending_lines) == PENDING_LINE_LIMIT
    assert link._pending_lines[0] == "X,10"

    link.clear_session_commands()

    assert len(link._pending_lines) == 0


def test_link_records_overflow_event():
    link = RobotLink(RobotConfig(transport="sim"))

    assert link._handle_incoming_line("O,12,3\n") is True
    snapshot = link.snapshot()

    assert snapshot["rx_dropped"] == 12
    assert snapshot["line_overflow"] == 3


def test_serial_stop_does_not_wait_for_blocked_write(monkeypatch):
    class _BlockingSerial(object):
        def __init__(self):
            self.write_started = threading.Event()
            self.release_write = threading.Event()

        def write(self, data):
            self.write_started.set()
            assert self.release_write.wait(2.0)

        def flush(self):
            return None

    serial_port = _BlockingSerial()
    link = SerialLink(RobotConfig(serial_port="test"))
    link._serial = serial_port
    started = time.monotonic()

    assert link._send_stop_now() is True
    assert time.monotonic() - started < 0.2
    assert serial_port.write_started.wait(1.0)

    serial_port.release_write.set()
    link._serial = None


def test_close_unblocks_reader_waiting_for_telemetry(monkeypatch, capsys):
    link = make_tcp_link()
    sock = _WakeableRecvSocket([b"AUTH,OK\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", lambda *args, **kwargs: sock
    )
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert link._current_socket() is sock or sock.block_started.wait(2.0)
    assert sock.block_started.wait(2.0)

    link.close()
    reader.join(1.0)

    assert not reader.is_alive()
    assert sock.shutdown_calls == 1
    assert sock.closed is True
    capsys.readouterr()


def test_close_while_reader_processing_incoming_line(monkeypatch, capsys):
    link = make_tcp_link()
    sock = _WakeableRecvSocket([b"AUTH,OK\n", b"X\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", lambda *args, **kwargs: sock
    )
    line_seen = threading.Event()
    release_line = threading.Event()
    original_handle = link._handle_incoming_line

    def handle_line(line):
        if line == "X":
            line_seen.set()
            assert release_line.wait(2.0)
            return None
        return original_handle(line)

    link._handle_incoming_line = handle_line
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert line_seen.wait(2.0)

    closer = threading.Thread(target=link.close)
    closer.start()
    assert link.snapshot()["connected"] is False
    release_line.set()
    closer.join(2.0)
    reader.join(2.0)

    assert not closer.is_alive()
    assert not reader.is_alive()
    assert sock.closed is True
    capsys.readouterr()


def test_repeated_close_is_idempotent(monkeypatch, capsys):
    link = make_tcp_link()
    sock = _WakeableRecvSocket([b"AUTH,OK\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", lambda *args, **kwargs: sock
    )
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert sock.block_started.wait(2.0)

    link.close()
    link.close()
    link.close()
    reader.join(1.0)

    assert not reader.is_alive()
    assert sock.shutdown_calls == 1
    assert sock.close_calls == 1
    assert link.snapshot()["connected"] is False
    capsys.readouterr()


def test_close_after_peer_closed_does_not_reopen_connection(capsys):
    link = make_tcp_link()
    sock = _FakeSocket()

    def peer_closed(size):
        raise ConnectionError("peer closed")

    sock.recv = peer_closed
    link._connect = lambda: sock
    failure_seen = threading.Event()
    original_set_connected = link._set_connected

    def hooked_set_connected(connected, error=""):
        if not connected and "peer closed" in error:
            failure_seen.set()
        return original_set_connected(connected, error)

    link._set_connected = hooked_set_connected
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert failure_seen.wait(2.0)

    link.close()
    reader.join(1.0)

    assert not reader.is_alive()
    assert sock.closed is True
    assert link._current_socket() is None
    assert link.snapshot()["connected"] is False
    capsys.readouterr()


def test_close_concurrent_with_reconnect_leaves_no_reader(monkeypatch, capsys):
    link = make_tcp_link()
    sock = _WakeableRecvSocket([b"AUTH,OK\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", lambda *args, **kwargs: sock
    )
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert sock.block_started.wait(2.0)

    barrier = threading.Barrier(2)
    errors = []

    def reconnect_and_close(action):
        try:
            barrier.wait(2.0)
            if action == "reconnect":
                link.reconnect()
            else:
                link.close()
        except Exception as exc:
            errors.append(exc)

    threads = [
        threading.Thread(target=reconnect_and_close, args=("reconnect",)),
        threading.Thread(target=reconnect_and_close, args=("close",)),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(2.0)
    reader.join(1.0)

    assert not any(thread.is_alive() for thread in threads)
    assert not reader.is_alive()
    assert errors == []
    assert sock.closed is True
    assert link._current_socket() is None
    assert link.snapshot()["connected"] is False
    capsys.readouterr()


def test_repeated_reconnect_discards_sockets_while_reader_starts(
    monkeypatch, capsys
):
    link = make_tcp_link()
    sockets = [_WakeableRecvSocket([b"AUTH,OK\n"]) for _ in range(3)]
    connect_calls = []

    def fake_connect(*args, **kwargs):
        index = len(connect_calls)
        connect_calls.append(index)
        return sockets[min(index, len(sockets) - 1)]

    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", fake_connect
    )
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert sockets[0].block_started.wait(2.0)

    for sock in sockets:
        assert link.reconnect() is True
        if not sock.closed:
            sock.release_recv.set()

    link.close()
    reader.join(1.0)

    assert not reader.is_alive()
    assert all(sock.closed for sock in sockets[: len(connect_calls)])
    assert link._current_socket() is None
    assert link.snapshot()["connected"] is False
    capsys.readouterr()


class _SegmentedSocket(_FakeSocket):
    def __init__(self, send_steps=()):
        _FakeSocket.__init__(self)
        self.send_steps = list(send_steps)
        self.parts = []
        self.send_calls = 0
        self._active_lock = threading.Lock()
        self.active_sends = 0
        self.max_active_sends = 0

    def send(self, data):
        with self._active_lock:
            self.active_sends += 1
            self.max_active_sends = max(self.max_active_sends, self.active_sends)
        try:
            self.send_calls += 1
            step = self.send_steps.pop(0) if self.send_steps else len(data)
            if callable(step):
                step = step(data)
            if isinstance(step, BaseException):
                raise step
            if step == 0:
                return 0
            part = bytes(data[:step])
            self.parts.append(part)
            return step
        finally:
            with self._active_lock:
                self.active_sends -= 1

    def sendall(self, data):
        offset = 0
        while offset < len(data):
            count = self.send(data[offset:])
            if count == 0:
                raise ConnectionError("send returned zero")
            offset += count


def test_partial_send_then_success_completes_command(capsys):
    link = make_tcp_link()
    sock = _SegmentedSocket([4])
    link._socket = sock
    link._set_connected(True, "")
    _, expected = link._peek_command()

    link._send_command_once()

    assert b"".join(sock.parts) == expected.encode("ascii")
    assert sock.closed is False
    assert link._socket is sock
    capsys.readouterr()


def test_timeout_after_partial_send_drops_socket_without_retry(capsys):
    link = make_tcp_link()
    sock = _SegmentedSocket([4, socket.timeout("late")])
    link._socket = sock
    link._set_connected(True, "")

    link._send_command_once()

    assert len(sock.parts) == 1
    assert link._socket is None
    assert sock.closed is True

    new = _SegmentedSocket()
    assert link._publish_socket(new, link._generation()) is True
    link._send_command_once()

    assert b"".join(new.parts) == b"STOP\n"
    capsys.readouterr()


def test_timeout_before_any_send_keeps_socket(capsys):
    link = make_tcp_link()
    sock = _SegmentedSocket([socket.timeout("early")])
    link._socket = sock
    link._set_connected(True, "")

    link._send_command_once()

    assert sock.parts == []
    assert link._socket is sock
    assert sock.closed is False
    assert "send timeout streak=1" in capsys.readouterr().out


def test_zero_byte_send_drops_socket_immediately(capsys):
    link = make_tcp_link()
    sock = _SegmentedSocket([0])
    link._socket = sock
    link._set_connected(True, "")

    link._send_command_once()

    assert link._socket is None
    assert sock.closed is True
    assert "send failed ConnectionError: send returned zero" in capsys.readouterr().out


def test_connection_changed_mid_send_does_not_send_remainder(capsys):
    link = make_tcp_link()
    link.operator_set_velocity(0.3, 0.0, 0.0)
    sock = _SegmentedSocket()
    _, expected = link._peek_command()

    def change_connection(data):
        assert link.reconnect() is True
        return 2

    sock.send_steps.append(4)
    sock.send_steps.append(change_connection)
    sock.send_steps.append(len(expected))
    link._socket = sock
    link._set_connected(True, "")

    link._send_command_once()

    assert len(sock.parts) == 2
    assert b"".join(sock.parts) != expected.encode("ascii")
    assert link._current_socket() is None
    capsys.readouterr()


class _BlockingSegmentedSocket(_SegmentedSocket):
    def __init__(self):
        _SegmentedSocket.__init__(self)
        self.send_started = threading.Event()
        self.release_send = threading.Event()

    def send(self, data):
        self.send_started.set()
        if not self.release_send.wait(2.0):
            raise AssertionError("segmented send release timeout")
        return _SegmentedSocket.send(self, data)


class _LifecycleSocket(_SegmentedSocket):
    def __init__(self, chunks=()):
        _SegmentedSocket.__init__(self)
        self.chunks = list(chunks)
        self.block_started = threading.Event()
        self.release_recv = threading.Event()

    def recv(self, size):
        if self.chunks:
            return self.chunks.pop(0)
        if self.closed:
            raise ConnectionError("socket closed")
        self.block_started.set()
        if not self.release_recv.wait(2.0):
            raise AssertionError("lifecycle recv release timeout")
        raise ConnectionError("recv released")

    def shutdown(self, how):
        _FakeSocket.shutdown(self, how)
        self.release_recv.set()


def test_peer_close_mid_send_drops_socket_without_replay(capsys):
    link = make_tcp_link()
    sock = _SegmentedSocket([4, ConnectionResetError("peer closed")])
    link._socket = sock
    link._set_connected(True, "")

    link._send_command_once()

    assert len(sock.parts) == 1
    assert link._socket is None
    assert sock.closed is True

    new = _SegmentedSocket()
    assert link._publish_socket(new, link._generation()) is True
    link._send_command_once()
    assert b"".join(new.parts) == b"STOP\n"
    capsys.readouterr()


def test_close_concurrent_with_segmented_send(capsys):
    link = make_tcp_link()
    sock = _BlockingSegmentedSocket()
    link._socket = sock
    link._set_connected(True, "")

    sender = threading.Thread(target=link._send_command_once, daemon=True)
    sender.start()
    assert sock.send_started.wait(2.0)

    closer = threading.Thread(target=link.close, daemon=True)
    closer.start()
    sock.release_send.set()
    sender.join(2.0)
    closer.join(2.0)

    assert not sender.is_alive()
    assert not closer.is_alive()
    assert sock.max_active_sends == 1
    assert sock.closed is True
    assert link.snapshot()["connected"] is False
    capsys.readouterr()


def test_two_threads_do_not_interleave_command_bytes(capsys):
    link = make_tcp_link()
    barrier = threading.Barrier(2)
    sock = _SegmentedSocket()
    link._socket = sock
    link._set_connected(True, "")
    generation = link._current_control_generation()

    def send_line(line):
        try:
            barrier.wait(2.0)
            link._send_bytes(sock, "line", line, generation)
        except Exception as exc:
            raise AssertionError(str(exc))

    threads = [
        threading.Thread(target=send_line, args=("A\n",), daemon=True),
        threading.Thread(target=send_line, args=("B\n",), daemon=True),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(2.0)

    assert not any(thread.is_alive() for thread in threads)
    assert sock.max_active_sends == 1
    assert sorted(sock.parts) == [b"A\n", b"B\n"]
    capsys.readouterr()


def test_partial_send_does_not_replay_queued_line(capsys):
    link = make_tcp_link()
    link.set_pid(1, 0.1, 0.2, 0.3)
    queued = link._peek_command()[1]
    sock = _SegmentedSocket([4, socket.timeout("late")])
    link._socket = sock
    link._set_connected(True, "")

    link._send_command_once()

    new = _SegmentedSocket()
    assert link._publish_socket(new, link._generation()) is True
    link._send_command_once()

    assert b"".join(new.parts) == b"STOP\n"
    assert queued.encode("ascii") not in new.parts
    assert b"".join(new.parts) != queued.encode("ascii")
    capsys.readouterr()


def test_send_failure_does_not_leave_reader_thread(monkeypatch, capsys):
    link = make_tcp_link()
    sock = _LifecycleSocket([b"AUTH,OK\n"])
    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", lambda *args, **kwargs: sock
    )
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()
    assert sock.block_started.wait(2.0)

    sock.send_steps.append(4)
    sock.send_steps.append(ConnectionResetError("peer closed"))
    link._send_command_once()

    assert link._current_socket() is None
    assert reader.is_alive()

    link.close()
    reader.join(1.0)

    assert not reader.is_alive()
    assert sock.closed is True
    capsys.readouterr()
