"""Liên kết TCP tới ESP8266 làm cầu nối trong suốt UART-WiFi."""

import socket
import threading
import time

from .link import RobotLink
from .protocol import format_stop, parse_telemetry


class _StaleSocketError(Exception):
    pass


class _PartialSendError(Exception):
    def __init__(self, error, sent):
        Exception.__init__(self, str(error))
        self.error = error
        self.sent = sent


class TcpLink(RobotLink):
    """Liên kết TCP tới ESP8266 làm cầu nối trong suốt UART-WiFi.
    - Reader thread: đọc telemetry từ TCP
    - Writer thread: gửi lệnh 50 Hz
    - Auto-reconnect khi mất kết nối"""
    def __init__(self, config):
        RobotLink.__init__(self, config)
        self._socket = None
        self._connecting_socket = None
        self._socket_lock = threading.RLock()
        self._send_lock = threading.RLock()
        self._socket_generation = 0
        self._threads = []
        self._wakeup = threading.Event()
        self._backoff = 0.5
        self._write_timeouts = 0
        self._write_timeout_streak = 0
        self._control_generation = 0
        self._connection_generation = 0
        self._telemetry_ready = False

    def _log(self, role, message):
        print("[TCP][%s] %s" % (role, message), flush=True)

    @staticmethod
    def _error_text(exc):
        if isinstance(exc, OSError) and getattr(exc, "errno", None) is not None:
            return "%s(errno=%s): %s" % (type(exc).__name__, exc.errno, exc)
        return "%s: %s" % (type(exc).__name__, exc)

    @staticmethod
    def _socket_fd(sock):
        try:
            return sock.fileno()
        except Exception:
            return "?"

    def _current_control_generation(self):
        with self._lock:
            return self._control_generation

    def _current_connection_generation(self):
        with self._lock:
            return self._connection_generation

    def _invalidate_telemetry(self):
        with self._lock:
            self._control_generation += 1
            self._telemetry = None
            self._telemetry_monotonic = 0.0
            self._telemetry_ready = False
        self.clear_session_commands()
        self.stop()

    def _response_generation_current(self, generation):
        with self._lock:
            return generation == self._control_generation

    def _apply_telemetry(self, telemetry, generation):
        if generation != self._control_generation:
            return False
        self._telemetry = telemetry
        self._telemetry_monotonic = time.monotonic()
        self._telemetry_seen = True
        self._telemetry_ready = True
        self.odometry.update(telemetry.rpm_actual, telemetry.t_ms)
        self._refresh_safety_locked()
        self._step_position_locked(telemetry)
        return True

    def _update_telemetry(self, telemetry):
        with self._lock:
            applied = self._apply_telemetry(telemetry, self._control_generation)
        self.position.flush_csv_async()
        return applied

    def _update_telemetry_for_generation(self, telemetry, generation):
        with self._lock:
            applied = self._apply_telemetry(telemetry, generation)
        self.position.flush_csv_async()
        return applied

    def _peek_command(self):
        with self._lock:
            self._refresh_safety_locked()
            waiting = not self._telemetry_ready
        if waiting:
            return "stop", format_stop()
        return RobotLink._peek_command(self)

    def _generation(self):
        with self._socket_lock:
            return self._socket_generation

    def _current_socket(self):
        with self._socket_lock:
            return self._socket

    def _set_backoff(self, value):
        with self._socket_lock:
            self._backoff = float(value)

    def _get_backoff(self):
        with self._socket_lock:
            return self._backoff

    def _bump_backoff(self):
        with self._socket_lock:
            self._backoff = min(self._backoff * 2.0, 4.0)
            return self._backoff

    def _close_socket_locked(self, sock, role, reason):
        if sock is None:
            return
        fd = self._socket_fd(sock)
        if fd == -1 or getattr(sock, "_tcp_closed", False):
            return
        try:
            sock._tcp_closed = True
        except Exception as exc:
            self._log(
                role,
                "cannot mark socket closed fd=%s %s" % (fd, self._error_text(exc)),
            )
        is_current = self._socket is sock
        if self._connecting_socket is sock:
            self._connecting_socket = None
        if is_current:
            self._socket = None
            self._socket_generation += 1
            self._write_timeout_streak = 0
            with self._lock:
                was_connected = self._connected
            if was_connected:
                self._set_connected(False, reason)
            self._invalidate_telemetry()
        shutdown_error = None
        close_error = None
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError as exc:
            shutdown_error = exc
        try:
            sock.close()
        except OSError as exc:
            close_error = exc
        detail = "socket closed fd=%s reason=%s" % (fd, reason)
        if shutdown_error is not None:
            detail += " shutdown=%s" % self._error_text(shutdown_error)
        if close_error is not None:
            detail += " close=%s" % self._error_text(close_error)
        self._log(role, detail)

    def _close_socket(self, sock, role, reason):
        if sock is None:
            return
        with self._send_lock:
            with self._socket_lock:
                self._close_socket_locked(sock, role, reason)

    def _publish_socket(self, sock, generation):
        with self._socket_lock:
            if self._socket_generation != generation:
                stale = True
            else:
                self._socket = sock
                self._socket_generation += 1
                self._write_timeout_streak = 0
                self._backoff = 0.5
                with self._lock:
                    self._connection_generation = self._control_generation
                self._set_connected(True, "")
                stale = False
        if stale:
            self._log("reader", "discarding socket from stale endpoint")
            self._close_socket(sock, "reader", "stale endpoint")
            return False
        return True

    def _request_reconnect(self, reason):
        with self._socket_lock:
            sock = self._socket
            self._socket = None
            self._socket_generation += 1
            self._write_timeout_streak = 0
            self._backoff = 0.5
            status = "reconnect requested" if reason == "requested" else reason
            self._set_connected(False, status)
            self._invalidate_telemetry()
        if sock is not None:
            self._close_socket(sock, "reconnect", reason)
        self._wakeup.set()

    def set_endpoint(self, host, port, force_reconnect=False):
        host = str(host)
        port = int(port)
        with self._socket_lock:
            changed = self.config.tcp_host != host or self.config.tcp_port != port
            self.config.tcp_host = host
            self.config.tcp_port = port
        if changed or force_reconnect:
            reason = "endpoint changed" if changed else "reconnect requested"
            self._request_reconnect(reason)
        return True

    def reconnect(self):
        """Đóng socket hiện tại và đánh thức reader để nối lại ngay."""
        self._request_reconnect("requested")
        return True

    def start(self):
        reader = threading.Thread(target=self._reader_loop, name="tcp-reader")
        writer = threading.Thread(target=self._writer_loop, name="tcp-writer")
        reader.daemon = True
        writer.daemon = True
        self._threads = [reader, writer]
        reader.start()
        writer.start()

    def _connect(self):
        with self._socket_lock:
            host = self.config.tcp_host
            port = self.config.tcp_port
        token = self.config.tcp_token
        if not token or "\r" in token or "\n" in token:
            raise ValueError("Thiếu ROBOT_CONTROL_TOKEN hợp lệ cho ESP8266")
        self._log(
            "connect",
            "connecting %s:%d" % (host, port),
        )
        sock = socket.create_connection(
            (host, port),
            timeout=1.0,
        )
        try:
            with self._socket_lock:
                if self._stop_event.is_set():
                    raise ConnectionError("Link closed during connect")
                self._connecting_socket = sock
            fd = self._socket_fd(sock)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            sock.settimeout(1.0)
            sock.sendall(("AUTH," + token + "\n").encode("ascii"))
            self._log("connect", "AUTH sent fd=%s" % fd)

            buffer = b""
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                try:
                    chunk = sock.recv(256)
                except socket.timeout:
                    continue
                if not chunk:
                    raise ConnectionError("ESP8266 đóng kết nối trước AUTH,OK")
                buffer += chunk
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    line = raw.decode("ascii", "ignore")
                    if line == "AUTH,OK":
                        sock.settimeout(0.05)
                        self._log("connect", "AUTH OK fd=%s" % fd)
                        return sock
                    if line == "AUTH,ERR":
                        raise PermissionError("ESP8266 từ chối AUTH")
                if len(buffer) > 4096:
                    buffer = buffer[-4096:]
            raise TimeoutError("Không nhận AUTH,OK từ ESP8266")
        except Exception as exc:
            self._log("connect", "failed %s" % self._error_text(exc))
            try:
                sock.close()
            except OSError as close_error:
                self._log(
                    "connect",
                    "close failed %s" % self._error_text(close_error),
                )
            raise
        finally:
            with self._socket_lock:
                if self._connecting_socket is sock:
                    self._connecting_socket = None

    def _reader_loop(self):
        buffer = b""
        while not self._stop_event.is_set():
            sock = None
            failure = None
            telemetry_generation = None
            generation = self._generation()
            try:
                sock = self._connect()
                if not self._publish_socket(sock, generation):
                    sock = None
                    raise ConnectionError("Endpoint changed during connect")
                telemetry_generation = self._current_connection_generation()
                buffer = b""
                while not self._stop_event.is_set():
                    try:
                        chunk = sock.recv(256)
                    except socket.timeout:
                        continue
                    if not chunk:
                        raise ConnectionError("ESP8266 đóng kết nối")
                    buffer += chunk
                    while b"\n" in buffer:
                        raw, buffer = buffer.split(b"\n", 1)
                        line = raw.decode("ascii", "ignore")
                        telemetry = parse_telemetry(line)
                        if telemetry is not None:
                            self._update_telemetry_for_generation(
                                telemetry, telemetry_generation
                            )
                        elif self._response_generation_current(telemetry_generation):
                            self._handle_incoming_line(line)
                    if len(buffer) > 4096:
                        buffer = buffer[-4096:]
            except Exception as exc:
                failure = exc
                with self._send_lock:
                    with self._socket_lock:
                        still_current = self._socket is sock
                        if still_current:
                            self._set_connected(False, self._error_text(exc))
                            self._log("reader", "failed %s" % self._error_text(exc))
                        else:
                            self._log(
                                "reader",
                                "ignored stale failure %s" % self._error_text(exc),
                            )
                        self._close_socket_locked(sock, "reader", self._error_text(exc))
                sock = None
            finally:
                if sock is not None:
                    self._close_socket(
                        sock,
                        "reader",
                        self._error_text(failure)
                        if failure is not None
                        else "loop exit",
                    )
            if not self._stop_event.is_set():
                backoff = self._get_backoff()
                self._log("reader", "retry in %.1fs" % backoff)
                self._wakeup.wait(backoff)
                self._wakeup.clear()
                self._bump_backoff()

    def _send_bytes(self, sock, kind, line, generation):
        data = line.encode("ascii")
        with self._send_lock:
            with self._socket_lock:
                if self._socket is not sock:
                    raise _StaleSocketError("socket no longer current")
                with self._lock:
                    current = self._control_generation
                if current != generation:
                    line = format_stop()
                    data = line.encode("ascii")
                    kind = "stop"
            sent = 0
            sender = getattr(sock, "send", None)
            while sent < len(data):
                with self._socket_lock:
                    if self._socket is not sock:
                        raise _StaleSocketError("socket no longer current")
                if sender is None:
                    sock.sendall(data[sent:])
                    sent = len(data)
                    continue
                try:
                    count = sender(data[sent:])
                except (OSError, socket.timeout) as exc:
                    if sent == 0:
                        raise
                    raise _PartialSendError(exc, sent)
                if not count or count < 0:
                    raise ConnectionError("send returned zero")
                sent += count
        return kind, line

    def _send_command_once(self):
        generation = self._current_control_generation()
        kind, line = self._peek_command()
        sock = self._current_socket()
        if sock is None:
            return
        try:
            kind, line = self._send_bytes(sock, kind, line, generation)
        except _StaleSocketError:
            return
        except _PartialSendError as exc:
            with self._socket_lock:
                still_current = self._socket is sock
                self._write_timeout_streak = 0
                if still_current:
                    self._set_connected(False, self._error_text(exc.error))
                    if kind == "line":
                        self._commit_command(
                            kind, expected_line=line, generation=generation
                        )
            if not still_current:
                self._close_socket(sock, "writer", "stale partial send")
                return
            self._log(
                "writer",
                "partial send after %d bytes, dropping socket: %s"
                % (exc.sent, self._error_text(exc.error)),
            )
            self._close_socket(sock, "writer", "partial send")
            return
        except socket.timeout as exc:
            with self._socket_lock:
                self._write_timeouts += 1
                self._write_timeout_streak += 1
                streak = self._write_timeout_streak
                total = self._write_timeouts
            if streak == 1 or streak % 50 == 0:
                self._log(
                    "writer",
                    "send timeout streak=%d total=%d %s"
                    % (streak, total, self._error_text(exc)),
                )
            if streak >= 3:
                with self._socket_lock:
                    still_current = self._socket is sock
                    if not still_current:
                        self._write_timeout_streak = 0
                    else:
                        self._set_connected(False, self._error_text(exc))
                if not still_current:
                    self._close_socket(sock, "writer", "stale timeout socket")
                    return
                self._log("writer", "too many send timeouts, dropping socket")
                self._close_socket(sock, "writer", "send timeout streak")
            return
        except Exception as exc:
            with self._socket_lock:
                still_current = self._socket is sock
                self._write_timeout_streak = 0
                if still_current:
                    self._set_connected(False, self._error_text(exc))
            if not still_current:
                self._log("writer", "ignored stale send error %s" % self._error_text(exc))
                self._close_socket(sock, "writer", "stale send error")
                return
            self._log("writer", "send failed %s" % self._error_text(exc))
            self._close_socket(sock, "writer", "send failed")
            return
        else:
            with self._socket_lock:
                self._write_timeout_streak = 0
                still_current = self._socket is sock
            if still_current:
                self._commit_command(
                    kind, expected_line=line, generation=generation
                )

    def _writer_loop(self):
        command_period = self.config.command_period_s
        while not self._stop_event.is_set():
            started = time.monotonic()
            self._send_command_once()
            elapsed = time.monotonic() - started
            remaining = command_period - elapsed
            if remaining > 0.0:
                self._stop_event.wait(remaining)

    def _on_close(self):
        with self._send_lock:
            with self._socket_lock:
                self._socket_generation += 1
                connecting = self._connecting_socket
                self._connecting_socket = None
                if connecting is not None:
                    self._close_socket_locked(
                        connecting, "close", "shutdown during connect"
                    )
                sock = self._socket
                if sock is not None:
                    try:
                        sock.sendall(format_stop().encode("ascii"))
                    except Exception as exc:
                        self._log(
                            "close",
                            "best-effort STOP failed %s" % self._error_text(exc),
                        )
                    self._close_socket_locked(sock, "close", "shutdown")

    def close(self):
        self._stop_event.set()
        self._wakeup.set()
        self._on_close()
        current = threading.current_thread()
        for thread in self._threads:
            if thread is not current:
                thread.join(timeout=1.0)
