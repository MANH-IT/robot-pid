"""Lớp liên kết chung giữa GUI và robot (serial thật hoặc mô phỏng)."""

import math
import threading
import time
from collections import deque

from .kinematics import inverse_kinematics
from .odometry import Odometry
from .position import PositionController
from .protocol import (
    format_deadzone,
    format_manual,
    format_pid,
    format_ping,
    format_reset_fault,
    format_rpm,
    format_stop,
    parse_fault_event,
    parse_overflow_event,
    parse_reset_response,
)

SAFETY_NORMAL = "NORMAL"
SAFETY_STALE_LATCHED = "STALE_LATCHED"
SAFETY_WAITING_FOR_OPERATOR = "WAITING_FOR_OPERATOR"
SAFETY_RESUMED = "RESUMED"
PENDING_LINE_LIMIT = 64


def _finite_values(values):
    try:
        return all(math.isfinite(float(value)) for value in values)
    except (TypeError, ValueError):
        return False


class RobotLink(object):
    """Lớp liên kết chung giữa GUI và robot:
    - Serial thật hoặc mô phỏng
    - Quản lý telemetry, mode, target, odometry
    - Thread-safe với lock"""
    def __init__(self, config):
        self.config = config
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._telemetry = None
        self._telemetry_monotonic = 0.0
        self._telemetry_seen = False
        self._safety_state = SAFETY_WAITING_FOR_OPERATOR
        self._motion_latch_active = True
        self._operator_epoch = 0
        self._connected = False
        self._error = ""
        self._mode = "velocity"
        self._target_velocity = (0.0, 0.0, 0.0)
        self._target_rpm = (0.0, 0.0, 0.0, 0.0)
        self._manual = (1, 0.0)
        self._pending_stop = False
        self._pending_reset_fault = False
        self._pending_ping = False
        self._pending_lines = deque(maxlen=PENDING_LINE_LIMIT)
        self._fault_code = 0
        self._fault_mask = 0
        self._rx_dropped = 0
        self._line_overflow = 0
        self._reset_ok = None
        self._reset_error = ""
        self.odometry = Odometry(config)
        self.position = PositionController(config)
        self.position.defer_csv = True
        self._position_last_t_ms = None

    def start(self):
        raise NotImplementedError

    def close(self):
        self._stop_event.set()
        self._on_close()

    def _on_close(self):
        pass

    def _send_stop_now(self):
        return False

    def _request_stop_now(self):
        """Yêu cầu gửi STOP ưu tiên nhưng không tạo thread mới mỗi lần."""
        return False

    def set_endpoint(self, host, port):
        """Đổi đích kết nối; transport serial/sim không hỗ trợ."""
        return False

    def reconnect(self):
        """Buộc kết nối lại; transport serial/sim không hỗ trợ."""
        return False

    def operator_epoch(self):
        with self._lock:
            return self._operator_epoch

    def set_velocity(self, vx, vy, omega, epoch=None):
        if not _finite_values((vx, vy, omega)):
            return False
        values = (float(vx), float(vy), float(omega))
        with self._lock:
            self._refresh_safety_locked()
            self.position.abort()
            return self._set_velocity_locked(values, epoch)

    def set_rpm(self, rpm1, rpm2, rpm3, rpm4, epoch=None):
        if not _finite_values((rpm1, rpm2, rpm3, rpm4)):
            return False
        values = (float(rpm1), float(rpm2), float(rpm3), float(rpm4))
        with self._lock:
            self._refresh_safety_locked()
            self.position.abort()
            return self._set_rpm_locked(values, epoch)

    def set_manual(self, index, duty, epoch=None):
        if not _finite_values((duty,)):
            return False
        duty_value = float(duty)
        with self._lock:
            self._refresh_safety_locked()
            self.position.abort()
            return self._set_manual_locked(int(index), duty_value, epoch)

    def operator_set_velocity(self, vx, vy, omega):
        if not _finite_values((vx, vy, omega)):
            return False
        values = (float(vx), float(vy), float(omega))
        with self._lock:
            if not self._refresh_safety_locked():
                return False
            self.position.abort()
            return self._set_velocity_locked(values, self._operator_epoch)

    def operator_set_rpm(self, rpm1, rpm2, rpm3, rpm4):
        if not _finite_values((rpm1, rpm2, rpm3, rpm4)):
            return False
        values = (float(rpm1), float(rpm2), float(rpm3), float(rpm4))
        with self._lock:
            if not self._refresh_safety_locked():
                return False
            self.position.abort()
            return self._set_rpm_locked(values, self._operator_epoch)

    def operator_set_manual(self, index, duty):
        if not _finite_values((duty,)):
            return False
        duty_value = float(duty)
        with self._lock:
            if not self._refresh_safety_locked():
                return False
            self.position.abort()
            return self._set_manual_locked(int(index), duty_value, self._operator_epoch)

    def stop(self, immediate=True):
        with self._lock:
            self._refresh_safety_locked()
            self.position.abort()
            self._operator_epoch += 1
            self._mode = "velocity"
            self._target_velocity = (0.0, 0.0, 0.0)
            self._target_rpm = (0.0, 0.0, 0.0, 0.0)
            self._manual = (1, 0.0)
            self._motion_latch_active = True
            if self._telemetry_fresh_locked():
                self._safety_state = SAFETY_WAITING_FOR_OPERATOR
            self._pending_stop = True
        if immediate:
            self._request_stop_now()
        return True

    def release_motion_latch(self):
        """Bỏ latch STOP để chế độ monitor có thể phát lệnh chuyển động.

        Chỉ bỏ khi telemetry còn tươi; trả về True nếu đã sẵn sàng nhận lệnh."""
        with self._lock:
            if not self._refresh_safety_locked():
                return False
            if self._motion_latch_active:
                self._motion_latch_active = False
                self._safety_state = SAFETY_RESUMED
            return True

    def clear_session_commands(self):
        with self._lock:
            self._pending_reset_fault = False
            self._pending_ping = False
            self._pending_lines.clear()

    def reset_fault(self):
        with self._lock:
            self._refresh_safety_locked()
            self.position.abort()
            self._operator_epoch += 1
            self._mode = "velocity"
            self._target_velocity = (0.0, 0.0, 0.0)
            self._target_rpm = (0.0, 0.0, 0.0, 0.0)
            self._manual = (1, 0.0)
            self._motion_latch_active = True
            if self._telemetry_fresh_locked():
                self._safety_state = SAFETY_WAITING_FOR_OPERATOR
            self._pending_stop = True
            self._pending_reset_fault = True

    def ping(self):
        with self._lock:
            self._pending_ping = True

    def start_position_goal(self, x, y, theta=0.0, relative=False):
        """Bắt đầu đi tới điểm đích bằng vòng vị trí host."""
        with self._lock:
            if not self._telemetry_fresh_locked() or self._motion_latch_active:
                self._abort_position_and_stop_locked()
                return False
            if not self.position.begin_goal(self.odometry.pose.copy(), x, y, theta, relative):
                return False
            self._position_last_t_ms = None
            self._mode = "velocity"
            self._target_velocity = (0.0, 0.0, 0.0)
            return True

    def start_position_line(self, x, y, theta=0.0, relative=False):
        with self._lock:
            if not self._telemetry_fresh_locked() or self._motion_latch_active:
                self._abort_position_and_stop_locked()
                return False
            if not self.position.begin_line(self.odometry.pose.copy(), x, y, theta, relative):
                return False
            self._position_last_t_ms = None
            self._mode = "velocity"
            self._target_velocity = (0.0, 0.0, 0.0)
            return True

    def start_position_square(self, size=1.0):
        with self._lock:
            if not self._telemetry_fresh_locked() or self._motion_latch_active:
                self._abort_position_and_stop_locked()
                return False
            if not self.position.begin_square(self.odometry.pose.copy(), size):
                return False
            self._position_last_t_ms = None
            self._mode = "velocity"
            self._target_velocity = (0.0, 0.0, 0.0)
            return True

    def start_position_circle(self, radius=None, speed=None):
        with self._lock:
            if not self._telemetry_fresh_locked() or self._motion_latch_active:
                self._abort_position_and_stop_locked()
                return False
            if not self.position.begin_circle(self.odometry.pose.copy(), radius=radius, speed=speed):
                return False
            self._position_last_t_ms = None
            self._mode = "velocity"
            self._target_velocity = (0.0, 0.0, 0.0)
            return True

    def cancel_position(self):
        """Hủy mục tiêu vị trí và gửi STOP."""
        with self._lock:
            changed = self.position.abort()
            self._operator_epoch += 1
            self._clear_motion_targets_locked()
            self._pending_stop = True
        self._send_stop_now()
        return changed

    def position_snapshot(self):
        with self._lock:
            return self.position.snapshot()

    def _position_motion_command_locked(self, vx, vy, omega):
        """Chuyển lệnh vòng vị trí sang hệ lệnh của transport."""
        return float(vx), float(vy), float(omega)

    def _step_position_locked(self, telemetry):
        if not self.position.active:
            return
        if self._motion_latch_active or not self._telemetry_fresh_locked():
            self._abort_position_and_stop_locked()
            return
        dt = 0.02
        if self._position_last_t_ms is not None:
            delta = (int(telemetry.t_ms) - int(self._position_last_t_ms)) / 1000.0
            if 0.0 < delta <= 1.0:
                dt = delta
        self._position_last_t_ms = int(telemetry.t_ms)
        result = self.position.update(
            self.odometry.pose.copy(),
            telemetry.t_ms,
            telemetry.rpm_actual,
            dt,
        )
        if result["finished"]:
            self._set_velocity_locked((0.0, 0.0, 0.0), self._operator_epoch)
            return
        command = self._position_motion_command_locked(result["vx"], result["vy"], result["omega"])
        self._set_velocity_locked(command, self._operator_epoch)

    def set_pid(self, index, kp, ki, kd):
        if not _finite_values((kp, ki, kd)):
            return False
        with self._lock:
            self._pending_lines.append(format_pid(index, kp, ki, kd))
        return True

    def set_deadzone(self, index, deadzone):
        if not _finite_values((deadzone,)):
            return False
        with self._lock:
            self._pending_lines.append(format_deadzone(index, deadzone))
        return True

    def set_odometry_pose(self, x, y, theta=0.0):
        """Đặt pose odometry hiện tại (m, m, rad) để thiết lập HOME/gốc tọa độ."""
        if not _finite_values((x, y, theta)):
            return False
        with self._lock:
            return self.odometry.set_pose(float(x), float(y), float(theta))

    def reset_odometry(self):
        with self._lock:
            changed = self.position.abort()
            if changed:
                self._operator_epoch += 1
                self._clear_motion_targets_locked()
                self._pending_stop = True
            self.odometry.reset()
        if changed:
            self._send_stop_now()

    def _telemetry_fresh_locked(self):
        if self._telemetry is None:
            return False
        return (time.monotonic() - self._telemetry_monotonic) <= self.config.telemetry_timeout_s

    def _clear_motion_targets_locked(self):
        self._mode = "velocity"
        self._target_velocity = (0.0, 0.0, 0.0)
        self._target_rpm = (0.0, 0.0, 0.0, 0.0)
        self._manual = (1, 0.0)

    def _abort_position_and_stop_locked(self):
        changed = self.position.abort()
        if changed:
            self._operator_epoch += 1
            self._clear_motion_targets_locked()
            self._pending_stop = True
        return changed

    def _enter_stale_latch_locked(self):
        if self._motion_latch_active and self._safety_state == SAFETY_STALE_LATCHED:
            return
        self.position.abort()
        self._motion_latch_active = True
        self._safety_state = SAFETY_STALE_LATCHED
        self._operator_epoch += 1
        self._clear_motion_targets_locked()
        self._pending_stop = True

    def _operator_epoch_matches_locked(self, epoch):
        return epoch is not None and epoch == self._operator_epoch

    def _set_velocity_locked(self, values, epoch):
        if not _finite_values(values):
            return False
        if not self._operator_epoch_matches_locked(epoch):
            return False
        if not self._operator_command_allowed_locked(any(value != 0.0 for value in values)):
            return False
        self._mode = "velocity"
        self._target_velocity = values
        return True

    def _set_rpm_locked(self, values, epoch):
        if not _finite_values(values):
            return False
        if not self._operator_epoch_matches_locked(epoch):
            return False
        if not self._operator_command_allowed_locked(any(value != 0.0 for value in values)):
            return False
        self._mode = "rpm"
        self._target_rpm = values
        return True

    def _set_manual_locked(self, index, duty_value, epoch):
        if not _finite_values((duty_value,)):
            return False
        if not self._operator_epoch_matches_locked(epoch):
            return False
        if not self._operator_command_allowed_locked(duty_value != 0.0):
            return False
        self._mode = "manual"
        self._manual = (int(index), duty_value)
        return True

    def _refresh_safety_locked(self):
        fresh = self._telemetry_fresh_locked()
        if not fresh:
            if self._telemetry_seen:
                self._enter_stale_latch_locked()
            return False
        if self._motion_latch_active and self._safety_state == SAFETY_STALE_LATCHED:
            self._safety_state = SAFETY_WAITING_FOR_OPERATOR
        return True

    def _operator_command_allowed_locked(self, moving):
        if not self._motion_latch_active:
            return True
        if not self._telemetry_fresh_locked():
            return False
        if moving:
            self._motion_latch_active = False
            self._safety_state = SAFETY_RESUMED
        return True

    def _set_connected(self, connected, error=""):
        with self._lock:
            self._connected = bool(connected)
            self._error = str(error)

    def _update_telemetry(self, telemetry):
        with self._lock:
            self._telemetry = telemetry
            self._telemetry_monotonic = time.monotonic()
            self._telemetry_seen = True
            self.odometry.update(telemetry.rpm_actual, telemetry.t_ms)
            self._refresh_safety_locked()
            self._step_position_locked(telemetry)
        self.position.flush_csv_async()

    def _handle_incoming_line(self, line):
        event = parse_fault_event(line)
        if event is not None:
            with self._lock:
                self._fault_code = event.code
                self._fault_mask = event.mask
                if event.code == 0:
                    self._reset_ok = True
                    self._reset_error = ""
            return True
        overflow = parse_overflow_event(line)
        if overflow is not None:
            with self._lock:
                self._rx_dropped = overflow.rx_dropped
                self._line_overflow = overflow.line_overflow
            return True
        response = parse_reset_response(line)
        if response is not None:
            with self._lock:
                self._reset_ok = response.ok
                self._reset_error = response.reason
            return True
        return False

    def _peek_command(self):
        """Trả về (kind, line) của lệnh kế tiếp mà KHÔNG dequeue.

        Writer gọi _commit_command(kind) sau khi gửi thành công;
        lệnh stop/ping được ưu tiên hơn các dòng tuning đang xếp hàng."""
        with self._lock:
            self._refresh_safety_locked()
            if not self._telemetry_fresh_locked():
                return "stop", format_stop()
            if self._pending_stop:
                return "stop", format_stop()
            if self._pending_reset_fault:
                return "reset_fault", format_reset_fault()
            if self._pending_ping:
                return "ping", format_ping()
            if self._pending_lines:
                return "line", self._pending_lines[0]
            if self._motion_latch_active:
                return "stop", format_stop()
            if self._mode == "rpm":
                return "periodic", format_rpm(self._target_rpm)
            if self._mode == "manual":
                return "periodic", format_manual(self._manual[0], self._manual[1])
            # Chế độ vận tốc: host tự tính động học nghịch (theo hình học và
            # --invert-vy/--invert-omega) rồi gửi RPM, để các cờ CLI có hiệu lực
            # trên robot thật thay vì phụ thuộc hằng số trong firmware.
            rpms = inverse_kinematics(
                self._target_velocity[0],
                self._target_velocity[1],
                self._target_velocity[2],
                self.config,
            )
            return "periodic", format_rpm(rpms)

    def _command_line(self):
        """Giữ tương thích: peek + commit ngay (dùng khi chắc chắn gửi được)."""
        kind, line = self._peek_command()
        self._commit_command(kind, expected_line=line)
        return line

    def _commit_command(self, kind, expected_line=None, generation=None):
        with self._lock:
            if generation is not None:
                current_generation = getattr(self, "_control_generation", generation)
                if current_generation != generation:
                    return
            if kind == "stop":
                if self._pending_stop:
                    self._pending_stop = False
            elif kind == "reset_fault":
                if self._pending_reset_fault:
                    self._pending_reset_fault = False
            elif kind == "ping":
                if self._pending_ping:
                    self._pending_ping = False
            elif kind == "line":
                if self._pending_lines and (
                    expected_line is None or self._pending_lines[0] == expected_line
                ):
                    self._pending_lines.popleft()

    def snapshot(self):
        with self._lock:
            self._refresh_safety_locked()
            telemetry = self._telemetry
            age_s = None
            if telemetry is not None:
                age_s = time.monotonic() - self._telemetry_monotonic
            pose = self.odometry.pose.copy()
            distance = self.odometry.total_distance_m
            velocity = (
                self.odometry.last_vx,
                self.odometry.last_vy,
                self.odometry.last_omega,
            )
            return {
                "connected": self._connected,
                "error": self._error,
                "telemetry": telemetry,
                "age_s": age_s,
                "pose": pose,
                "velocity": velocity,
                "distance_m": distance,
                "mode": self._mode,
                "target_velocity": self._target_velocity,
                "target_rpm": self._target_rpm,
                "manual": self._manual,
                "operator_epoch": self._operator_epoch,
                "safety_state": self._safety_state,
                "safety_latched": self._motion_latch_active,
                "fault_code": self._fault_code,
                "fault_mask": self._fault_mask,
                "rx_dropped": self._rx_dropped,
                "line_overflow": self._line_overflow,
                "reset_ok": self._reset_ok,
                "reset_error": self._reset_error,
                "position": self.position.snapshot(),
            }

    def telemetry_fresh(self):
        with self._lock:
            return self._refresh_safety_locked()

