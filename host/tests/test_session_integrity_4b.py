import socket
import threading
import time

from robot_host.config import RobotConfig
from robot_host.link import RobotLink
from robot_host.protocol import Telemetry
from robot_host.tcp_link import TcpLink


def _telemetry(tick):
    return Telemetry(tick, [0, 0, 0, 0], [0, 0, 0, 0])


def _tcp_link():
    config = RobotConfig(
        transport="tcp",
        tcp_host="1.2.3.4",
        tcp_port=8080,
        tcp_token="lab-token",
    )
    link = TcpLink(config)
    link._update_telemetry(_telemetry(1))
    return link


class _FakeSocket(object):
    def __init__(self, chunks=()):
        self.chunks = list(chunks)
        self.sent = []
        self.closed = False

    def setsockopt(self, *args):
        return None

    def settimeout(self, value):
        return None

    def fileno(self):
        return -1 if self.closed else 42

    def sendall(self, data):
        self.sent.append(data)

    def recv(self, size):
        if self.closed:
            raise ConnectionError("socket closed")
        if not self.chunks:
            raise socket.timeout()
        return self.chunks.pop(0)

    def shutdown(self, how):
        return None

    def close(self):
        self.closed = True


class _GatedRecvSocket(_FakeSocket):
    def __init__(self):
        _FakeSocket.__init__(
            self, [b"AUTH,OK\n", b"FRST,ERR,UNSAFE\n"]
        )
        self.second_recv_started = threading.Event()
        self.release_second_recv = threading.Event()
        self.second_recv_done = threading.Event()

    def recv(self, size):
        if len(self.chunks) == 1 and not self.second_recv_started.is_set():
            self.second_recv_started.set()
            if not self.release_second_recv.wait(2.0):
                raise AssertionError("recv release timeout")
            result = _FakeSocket.recv(self, size)
            self.second_recv_done.set()
            return result
        return _FakeSocket.recv(self, size)

    def close(self):
        return None


def test_disconnect_clears_pending_session_commands_but_rearms_stop():
    link = _tcp_link()
    link.ping()
    link.set_pid(1, 0.1, 0.2, 0.3)
    link.set_deadzone(2, 0.04)
    link.reset_fault()

    assert link._peek_command() == ("stop", "STOP\n")
    link._commit_command("stop", expected_line="STOP\n")
    assert link._peek_command() == ("reset_fault", "FRST\n")

    link.reconnect()

    assert link._peek_command() == ("stop", "STOP\n")
    link._commit_command("stop", expected_line="STOP\n")
    generation = link._current_control_generation()
    assert link._update_telemetry_for_generation(_telemetry(2), generation) is True
    kind, _ = link._peek_command()
    assert kind not in ("reset_fault", "ping", "line")


def test_auth_failure_invalidates_pending_session_commands(monkeypatch):
    link = _tcp_link()
    link.ping()
    link.set_pid(1, 0.1, 0.2, 0.3)
    link.reset_fault()
    reject = _FakeSocket([b"AUTH,ERR\n"])
    connects = []

    def fake_create_connection(address, timeout):
        connects.append(address)
        return reject

    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", fake_create_connection
    )
    link._get_backoff = lambda: 0.05
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()

    deadline = time.monotonic() + 2.0
    while not reject.closed and time.monotonic() < deadline:
        time.sleep(0.01)
    assert reject.closed is True

    generation = link._current_control_generation()
    assert link._update_telemetry_for_generation(_telemetry(2), generation) is True
    kind, _ = link._peek_command()
    assert kind not in ("reset_fault", "ping", "line")

    link.close()
    reader.join(2.0)
    assert not reader.is_alive()
    assert connects


def test_reader_drops_non_telemetry_response_from_old_generation(monkeypatch):
    link = _tcp_link()
    sock = _GatedRecvSocket()
    connects = []

    def fake_create_connection(address, timeout):
        connects.append(address)
        if len(connects) > 1:
            raise ConnectionError("no more sockets")
        return sock

    monkeypatch.setattr(
        "robot_host.tcp_link.socket.create_connection", fake_create_connection
    )
    link._get_backoff = lambda: 0.05
    reader = threading.Thread(target=link._reader_loop, daemon=True)
    reader.start()

    assert sock.second_recv_started.wait(2.0)
    link.reconnect()
    sock.release_second_recv.set()
    assert sock.second_recv_done.wait(2.0)
    time.sleep(0.05)

    assert link.snapshot()["reset_error"] == ""

    link.close()
    reader.join(2.0)
    assert not reader.is_alive()


def test_stale_send_does_not_clear_new_session_stop():
    link = _tcp_link()
    link.operator_set_velocity(0.3, 0.0, 0.0)
    old_socket = _FakeSocket()
    link._socket = old_socket
    link._set_connected(True, "")

    original_peek = link._peek_command
    peeked = threading.Event()
    release_peek = threading.Event()

    def delayed_peek():
        result = original_peek()
        peeked.set()
        if not release_peek.wait(2.0):
            raise AssertionError("peek release timeout")
        return result

    link._peek_command = delayed_peek
    writer = threading.Thread(target=link._send_command_once, daemon=True)
    writer.start()
    assert peeked.wait(2.0)

    link._invalidate_telemetry()
    release_peek.set()
    writer.join(2.0)

    assert not writer.is_alive()
    assert link._pending_stop is True


def test_stop_wins_even_with_many_pending_tuning_lines():
    link = RobotLink(RobotConfig())
    link._update_telemetry(_telemetry(1))
    for index in range(20):
        link.set_pid(index % 4 + 1, 0.1, 0.2, 0.3)
    link.stop()

    emitted = []
    for _ in range(25):
        kind, line = link._peek_command()
        emitted.append(line)
        link._commit_command(kind, expected_line=line)

    assert emitted[0] == "STOP\n"
