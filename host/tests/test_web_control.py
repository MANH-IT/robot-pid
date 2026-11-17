"""Test validate lệnh, token và rate limiter của web_control."""

import web_control as wc


def test_validate_accepts_documented_commands():
    for cmd in (
        "STOP",
        "PING",
        "V,0.50,0,0",
        "V,-0.5,0.25,-1.0",
        "R,10,-20,0,333",
        "P,1,0.0035,0.015,0.00015",
        "D,2,0.08",
        "M,4,0.5",
    ):
        assert wc.validate_command(cmd), cmd


def test_validate_rejects_malformed_or_unsafe_commands():
    for cmd in (
        "",
        "STOP\n",
        "V,1,2",
        "V,1,2,3,4",
        "V,a,b,c",
        "V,nan,0,0",
        "V,inf,0,0",
        "V,9,0,0",
        "R,3000,0,0,0",
        "P,5,1,2,3",
        "P,1,1,2",
        "D,1,2",
        "M,0,0.5",
        "M,1,-0.1",
        "X,1",
        "S" * 200,
    ):
        assert not wc.validate_command(cmd), repr(cmd)


def test_token_matches_uses_configured_token(monkeypatch):
    monkeypatch.setattr(wc, "WEB_TOKEN", "")
    assert wc.token_matches("")
    assert wc.token_matches("anything")

    monkeypatch.setattr(wc, "WEB_TOKEN", "secret")
    assert wc.token_matches("secret")
    assert not wc.token_matches("")
    assert not wc.token_matches("secre")


def test_origin_matches():
    assert wc.origin_matches(None, "127.0.0.1:8000")
    assert wc.origin_matches("http://127.0.0.1:8000", "127.0.0.1:8000")
    assert not wc.origin_matches("http://evil.example", "127.0.0.1:8000")
    assert not wc.origin_matches("null", "127.0.0.1:8000")
    assert not wc.origin_matches("not a url", "127.0.0.1:8000")


def test_rate_limiter_burst_and_refill():
    now = [0.0]
    limiter = wc.RateLimiter(rate=10.0, burst=3, clock=lambda: now[0])

    assert [limiter.allow("ip") for _ in range(3)] == [True, True, True]
    assert not limiter.allow("ip")
    assert limiter.allow("other-ip")

    now[0] = 0.1
    assert limiter.allow("ip")
    assert not limiter.allow("ip")


def _fake_esp():
    import socket

    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    server.settimeout(2.0)
    return server


def _wait_for(predicate, timeout=2.0):
    import time

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.02)
    return predicate()


def test_robot_bridge_reads_telemetry_and_sends_commands():
    server = _fake_esp()
    bridge = wc.RobotBridge("127.0.0.1", server.getsockname()[1], retry_delay=0.05)
    connection = None
    try:
        bridge.start()
        connection, _ = server.accept()
        connection.sendall(b"T,123,10,-20,0,333,-1,2,-3,4\n")

        snapshot = _wait_for(
            lambda: bridge.snapshot()["telemetry"] and bridge.snapshot()
        )
        assert snapshot["connected"] is True
        assert snapshot["telemetry"]["t_ms"] == 123
        assert snapshot["telemetry"]["rpm_actual"] == [1.0, -2.0, 0.0, 33.3]
        assert snapshot["telemetry"]["rpm_setpoint"] == [-0.1, 0.2, -0.3, 0.4]

        ok, error = bridge.send("STOP")
        assert ok, error
        connection.settimeout(2.0)
        assert connection.recv(64) == b"STOP\n"
    finally:
        if connection is not None:
            connection.close()
        bridge.stop()
        server.close()


def test_events_endpoint_streams_telemetry(monkeypatch):
    import socket
    import threading
    from http.server import ThreadingHTTPServer

    esp = _fake_esp()
    bridge = wc.RobotBridge("127.0.0.1", esp.getsockname()[1], retry_delay=0.05)
    monkeypatch.setattr(wc, "_BRIDGE", bridge)
    connection = None
    client = None
    server = ThreadingHTTPServer(("127.0.0.1", 0), wc.RobotWebHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        bridge.start()
        connection, _ = esp.accept()
        connection.sendall(b"T,1,10,20,30,40,1,2,3,4\n")

        client = socket.create_connection(server.server_address, timeout=2.0)
        client.sendall(b"GET /events HTTP/1.0\r\nHost: 127.0.0.1\r\n\r\n")
        data = b""
        while b"\ndata: " not in data:
            chunk = client.recv(4096)
            assert chunk
            data += chunk

        assert b"Content-Type: text/event-stream" in data
        assert b'"rpm_actual":[1.0,2.0,3.0,4.0]' in data
        assert b'"connected":true' in data
    finally:
        if client is not None:
            client.close()
        server.shutdown()
        server.server_close()
        if connection is not None:
            connection.close()
        bridge.stop()
        esp.close()


def test_html_contains_realtime_telemetry_ui():
    assert 'id="miniChart"' in wc.HTML_PAGE
    assert "new EventSource('/events')" in wc.HTML_PAGE
    assert 'id="rpm0"' in wc.HTML_PAGE
