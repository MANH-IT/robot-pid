"""Liên kết UART thật tới STM32, tự động kết nối lại."""

import threading
import time

from .link import RobotLink
from .protocol import format_stop, parse_telemetry


class SerialLink(RobotLink):
    """Liên kết UART thật tới STM32, tự động kết nối lại.
    - Reader thread: đọc telemetry từ serial
    - Writer thread: gửi lệnh 50 Hz
    - Auto-reconnect khi mất kết nối"""
    def __init__(self, config):
        RobotLink.__init__(self, config)
        self._serial = None
        self._serial_lock = threading.Lock()
        self._threads = []
        self._stop_now_event = threading.Event()
        self._stop_flush_thread = None

    def start(self):
        reader = threading.Thread(target=self._reader_loop, name="serial-reader")
        writer = threading.Thread(target=self._writer_loop, name="serial-writer")
        reader.daemon = True
        writer.daemon = True
        self._threads = [reader, writer]
        reader.start()
        writer.start()

    def _send_stop_now(self):
        self._stop_now_event.set()
        self._ensure_stop_flush_thread()
        return True

    def _request_stop_now(self):
        self._stop_now_event.set()
        self._ensure_stop_flush_thread()
        return True

    def _ensure_stop_flush_thread(self):
        thread = self._stop_flush_thread
        if thread is not None and thread.is_alive():
            return
        worker = threading.Thread(target=self._stop_flush_loop, name="serial-stop", daemon=True)
        self._stop_flush_thread = worker
        worker.start()

    def _stop_flush_loop(self):
        while not self._stop_event.is_set():
            if not self._stop_now_event.wait(0.05):
                continue
            self._stop_now_event.clear()
            if not self._flush_stop_now():
                # Nếu chưa có serial, thử lại sau (không block UI).
                if not self._stop_event.is_set():
                    self._stop_now_event.set()
                    self._stop_event.wait(0.05)

    def _flush_stop_now(self):
        with self._serial_lock:
            ser = self._serial
            if ser is None:
                return False
            try:
                ser.write(format_stop().encode("ascii"))
                ser.flush()
            except Exception:
                return False
        return True

    def _reader_loop(self):
        try:
            import serial
        except ImportError:
            self._set_connected(False, "Thiếu pyserial: pip install pyserial")
            return

        while not self._stop_event.is_set():
            ser = None
            try:
                ser = serial.Serial(
                    self.config.serial_port,
                    self.config.baudrate,
                    timeout=0.05,
                    write_timeout=0.2,
                )
                ser.reset_input_buffer()
                ser.reset_output_buffer()
                with self._serial_lock:
                    self._serial = ser
                self._set_connected(True, "")
                while not self._stop_event.is_set():
                    raw = ser.readline()
                    if not raw:
                        continue
                    try:
                        line = raw.decode("ascii", "ignore")
                    except Exception:
                        continue
                    telemetry = parse_telemetry(line)
                    if telemetry is not None:
                        self._update_telemetry(telemetry)
                    else:
                        self._handle_incoming_line(line)
            except Exception as exc:
                self._set_connected(False, str(exc))
                # Mất kết nối: xóa target + xếp STOP để lần nối lại không
                # phát lại lệnh cũ, tránh robot chạy tiếp.
                self.stop()
            finally:
                with self._serial_lock:
                    self._serial = None
                if ser is not None:
                    try:
                        ser.close()
                    except Exception:
                        pass
            if not self._stop_event.is_set():
                self._stop_event.wait(1.0)

    def _writer_loop(self):
        command_period = self.config.command_period_s
        while not self._stop_event.is_set():
            started = time.monotonic()
            if self._stop_now_event.is_set():
                self._stop_now_event.clear()
                if self._flush_stop_now():
                    with self._lock:
                        self._pending_stop = False
                else:
                    self._stop_now_event.set()
            with self._lock:
                generation = self._operator_epoch
                kind, line = self._peek_command()
            error = None
            wrote = False
            with self._serial_lock:
                ser = self._serial
                if ser is not None:
                    with self._lock:
                        if generation != self._operator_epoch:
                            kind, line = "stop", format_stop()
                    try:
                        ser.write(line.encode("ascii"))
                        if kind == "stop":
                            ser.flush()
                    except Exception as exc:
                        error = exc
                    else:
                        wrote = True
            if error is not None:
                self._set_connected(False, str(error))
                self.stop()
            elif wrote:
                with self._lock:
                    if generation == self._operator_epoch:
                        self._commit_command(kind, expected_line=line)
            elapsed = time.monotonic() - started
            remaining = command_period - elapsed
            if remaining > 0.0:
                self._stop_event.wait(remaining)

    def _on_close(self):
        with self._serial_lock:
            ser = self._serial
            self._serial = None
            if ser is not None:
                try:
                    ser.write(format_stop().encode("ascii"))
                    ser.flush()
                except Exception:
                    pass
                try:
                    ser.close()
                except Exception:
                    pass

    def close(self):
        RobotLink.close(self)
        for thread in self._threads:
            thread.join(timeout=1.0)
