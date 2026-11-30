import socket

import pytest

from tools import tcp_telemetry_probe as probe
from tools.tcp_telemetry_probe import parse_args, run_probe


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class _FakeSocket:
    def __init__(self, clock, steps):
        self.clock = clock
        self.steps = list(steps)
        self.sent = []
        self.settimeout_calls = []
        self.shutdown_calls = []
        self.close_calls = []

    def sendall(self, data):
        self.sent.append(data)

    def settimeout(self, value):
        self.settimeout_calls.append(value)

    def recv(self, size):
        if self.steps:
            value, advance = self.steps.pop(0)
        else:
            value, advance = socket.timeout("idle"), 1.0
        self.clock.advance(advance)
        if isinstance(value, BaseException):
            raise value
        return value

    def shutdown(self, how):
        self.shutdown_calls.append(how)

    def close(self):
        self.close_calls.append(True)


def _factory(sock, calls):
    def factory(address, timeout):
        calls.append((address, timeout))
        return sock

    return factory


def test_parse_args_defaults_and_custom_values():
    args = parse_args([])
    assert (args.host, args.port, args.duration) == ("172.20.10.10", 8080, 60.0)

    args = parse_args(["--host", "10.0.0.9", "--port", "9000", "--duration", "2.5"])
    assert (args.host, args.port, args.duration) == ("10.0.0.9", 9000, 2.5)


@pytest.mark.parametrize(
    "argv",
    [["--port", "0"], ["--port", "70000"], ["--duration", "0"], ["--duration", "-1"]],
)
def test_parse_args_rejects_invalid_values(argv):
    with pytest.raises(SystemExit):
        parse_args(argv)


def test_run_probe_authenticates_then_only_receives_telemetry():
    clock = _Clock()
    steps = [
        (b"[TCP] Client connected\n", 0.0),
        (b"AUTH,OK\n", 0.0),
        (b"T,1,10,0,0,0,0,0,0,0\n", 0.0),
        (b"T,2,20,0,0,0,0,0,0,0\n", 1.0),
        (socket.timeout("idle"), 1.0),
        (socket.timeout("idle"), 1.0),
    ]
    sock = _FakeSocket(clock, steps)
    calls = []
    messages = []

    result = run_probe(
        "1.2.3.4",
        8080,
        "lab-token",
        3.0,
        socket_factory=_factory(sock, calls),
        clock=clock,
        output=messages.append,
    )

    assert calls == [(("1.2.3.4", 8080), 1.0)]
    assert sock.sent == [b"AUTH,lab-token\n"]
    assert result["auth_ok"] is True
    assert result["frames"] == 2
    assert result["first_frame_at"] == pytest.approx(0.0)
    assert result["last_frame_at"] == pytest.approx(1.0)
    assert len(result["gaps"]) == 1
    assert result["gaps"][0] == pytest.approx(1.0)
    assert result["timeouts"] == 2
    assert result["errors"] == []
    assert result["interrupted"] is False
    assert sock.shutdown_calls == [socket.SHUT_RDWR]
    assert sock.close_calls == [True]
    assert not any("lab-token" in line for line in messages)
    assert not any("AUTH," in line for line in messages)


class _SendFailSocket(_FakeSocket):
    def sendall(self, data):
        self.sent.append(data)
        raise BrokenPipeError("broken")


def test_run_probe_rejects_auth_error_without_reading_telemetry():
    clock = _Clock()
    sock = _FakeSocket(clock, [(b"AUTH,ERR\n", 0.0)])
    messages = []

    result = run_probe(
        "1.2.3.4",
        8080,
        "lab-token",
        5.0,
        socket_factory=_factory(sock, []),
        clock=clock,
        output=messages.append,
    )

    assert result["auth_ok"] is False
    assert result["errors"] == ["auth_rejected"]
    assert result["frames"] == 0
    assert sock.sent == [b"AUTH,lab-token\n"]
    assert sock.shutdown_calls == [socket.SHUT_RDWR]
    assert sock.close_calls == [True]
    assert not any("lab-token" in line for line in messages)
    assert not any("AUTH," in line for line in messages)


def test_run_probe_handles_auth_send_failure():
    clock = _Clock()
    sock = _SendFailSocket(clock, [])

    result = run_probe(
        "1.2.3.4",
        8080,
        "lab-token",
        5.0,
        socket_factory=_factory(sock, []),
        clock=clock,
        output=lambda line: None,
    )

    assert result["auth_ok"] is False
    assert result["errors"] == ["send_failed"]
    assert sock.sent == [b"AUTH,lab-token\n"]
    assert sock.shutdown_calls == [socket.SHUT_RDWR]
    assert sock.close_calls == [True]


@pytest.mark.parametrize(
    "steps, expected_errors",
    [
        ([(b"", 0.0)], ["eof_during_auth"]),
        ([(b"AUTH,OK\n", 0.0), (b"", 0.0)], ["eof"]),
    ],
)
def test_run_probe_handles_eof(steps, expected_errors):
    clock = _Clock()
    sock = _FakeSocket(clock, steps)

    result = run_probe(
        "1.2.3.4",
        8080,
        "lab-token",
        5.0,
        socket_factory=_factory(sock, []),
        clock=clock,
        output=lambda line: None,
    )

    assert result["errors"] == expected_errors
    assert sock.sent == [b"AUTH,lab-token\n"]
    assert sock.close_calls == [True]


def test_run_probe_counts_auth_and_receive_timeouts():
    clock = _Clock()
    steps = [
        (socket.timeout("auth"), 0.4),
        (b"AUTH,OK\n", 0.0),
        (socket.timeout("recv"), 1.0),
        (socket.timeout("recv"), 1.0),
    ]
    sock = _FakeSocket(clock, steps)

    result = run_probe(
        "1.2.3.4",
        8080,
        "lab-token",
        3.0,
        socket_factory=_factory(sock, []),
        clock=clock,
        output=lambda line: None,
    )

    assert result["auth_ok"] is True
    assert result["timeouts"] == 4
    assert result["errors"] == []


def test_run_probe_reports_auth_timeout():
    clock = _Clock()
    steps = [
        (socket.timeout("auth"), 0.6),
        (socket.timeout("auth"), 0.6),
    ]
    sock = _FakeSocket(clock, steps)

    result = run_probe(
        "1.2.3.4",
        8080,
        "lab-token",
        1.5,
        socket_factory=_factory(sock, []),
        clock=clock,
        output=lambda line: None,
    )

    assert result["auth_ok"] is False
    assert result["timeouts"] == 2
    assert result["errors"] == ["auth_timeout"]
    assert sock.sent == [b"AUTH,lab-token\n"]


def test_run_probe_handles_ctrl_c_and_closes_socket():
    clock = _Clock()
    sock = _FakeSocket(
        clock,
        [
            (b"AUTH,OK\n", 0.0),
            (KeyboardInterrupt(), 0.0),
        ],
    )

    result = run_probe(
        "1.2.3.4",
        8080,
        "lab-token",
        5.0,
        socket_factory=_factory(sock, []),
        clock=clock,
        output=lambda line: None,
    )

    assert result["interrupted"] is True
    assert result["errors"] == []
    assert result["auth_ok"] is True
    assert sock.sent == [b"AUTH,lab-token\n"]
    assert sock.shutdown_calls == [socket.SHUT_RDWR]
    assert sock.close_calls == [True]


def test_run_probe_rejects_invalid_token_without_connecting():
    calls = []
    sock = _FakeSocket(_Clock(), [])

    result = run_probe(
        "1.2.3.4",
        8080,
        "bad\ntoken",
        5.0,
        socket_factory=_factory(sock, calls),
        clock=_Clock(),
        output=lambda line: None,
    )

    assert result["errors"] == ["invalid_token"]
    assert calls == []
    assert sock.sent == []


def test_main_reads_token_from_environment_without_printing_it(monkeypatch):
    monkeypatch.setenv("ROBOT_CONTROL_TOKEN", "env-token-123")
    captured = {}
    messages = []

    def fake_run(host, port, token, duration, output=None):
        captured.update(host=host, port=port, token=token, duration=duration)
        return {
            "auth_ok": True,
            "errors": [],
            "interrupted": False,
            "frames": 0,
            "first_frame_at": None,
            "last_frame_at": None,
            "gaps": [],
            "timeouts": 0,
            "ignored_lines": 0,
            "elapsed": 0.0,
        }

    monkeypatch.setattr(probe, "run_probe", fake_run)

    code = probe.main(
        ["--host", "10.0.0.9", "--port", "9000", "--duration", "2"],
        output=messages.append,
    )

    assert code == 0
    assert captured == {
        "host": "10.0.0.9",
        "port": 9000,
        "token": "env-token-123",
        "duration": 2.0,
    }
    assert not any("env-token-123" in line for line in messages)
