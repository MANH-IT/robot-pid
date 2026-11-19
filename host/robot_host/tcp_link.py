"""Liên kết TCP tới ESP8266 làm cầu nối trong suốt UART-WiFi."""

import socket
import threading
import time

from .link import RobotLink
from .protocol import format_stop, parse_telemetry


class TcpLink(RobotLink):
    """Liên kết TCP tới ESP8266 làm cầu nối trong suốt UART-WiFi.
    - Reader thread: đọc telemetry từ TCP
    - Writer thread: gửi lệnh 50 Hz
    - Auto-reconnect khi mất kết nối"""
    def __init__(self, config):
        RobotLink.__init__(self, config)
        self._socket = None
        self._socket_lock = threading.Lock()
        self._threads = []
        self._wakeup = threading.Event()
        self._backoff = 0.5

    def set_endpoint(self, host, port):
        self.config.tcp_host = str(host)
        self.config.tcp_port = int(port)
        return True

    def reconnect(self):
        """Đóng socket hiện tại và đánh thức reader để nối lại ngay."""
        with self._socket_lock:
            sock = self._socket
            self._socket = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
            try:
                sock.close()
            except Exception:
                pass
        self._backoff = 0.5
        self.stop()
        self._wakeup.set()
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
        sock = socket.create_connection(
            (self.config.tcp_host, self.config.tcp_port),
            timeout=1.0,
        )
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        sock.settimeout(0.05)
        return sock

    def _reader_loop(self):
        buffer = b""
        while not self._stop_event.is_set():
            sock = None
            try:
                sock = self._connect()
                with self._socket_lock:
                    self._socket = sock
                self._set_connected(True, "")
                self._backoff = 0.5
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
                            self._update_telemetry(telemetry)
                        else:
                            self._handle_incoming_line(line)
                    if len(buffer) > 4096:
                        buffer = buffer[-4096:]
            except Exception as exc:
                self._set_connected(False, str(exc))
                # Mất kết nối: xóa target + xếp STOP để lần nối lại không
                # phát lại lệnh vận tốc cũ (robot không chạy tiếp ngoài ý muốn).
                self.stop()
            finally:
                with self._socket_lock:
                    self._socket = None
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass
            if not self._stop_event.is_set():
                self._wakeup.wait(self._backoff)
                self._wakeup.clear()
                self._backoff = min(self._backoff * 2.0, 4.0)

    def _writer_loop(self):
        command_period = self.config.command_period_s
        while not self._stop_event.is_set():
            started = time.monotonic()
            kind, line = self._peek_command()
            with self._socket_lock:
                sock = self._socket
                if sock is not None:
                    try:
                        sock.sendall(line.encode("ascii"))
                    except Exception as exc:
                        self._set_connected(False, str(exc))
                        self.stop()
                        try:
                            sock.shutdown(socket.SHUT_RDWR)
                        except Exception:
                            pass
                    else:
                        self._commit_command(kind, expected_line=line)
            elapsed = time.monotonic() - started
            remaining = command_period - elapsed
            if remaining > 0.0:
                self._stop_event.wait(remaining)

    def _on_close(self):
        with self._socket_lock:
            sock = self._socket
            self._socket = None
            if sock is not None:
                try:
                    sock.sendall(format_stop().encode("ascii"))
                except Exception:
                    pass
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except Exception:
                    pass
                try:
                    sock.close()
                except Exception:
                    pass

    def close(self):
        RobotLink.close(self)
        for thread in self._threads:
            thread.join(timeout=1.0)
