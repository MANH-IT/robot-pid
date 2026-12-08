"""Mô phỏng robot để thử GUI/động học khi chưa có phần cứng."""

import math
import random
import threading
import time

from .kinematics import inverse_kinematics
from .link import SAFETY_NORMAL, RobotLink
from .protocol import Telemetry


class SimulatedLink(RobotLink):
    """Mô phỏng robot để thử GUI/động học khi chưa có phần cứng.
    - Mô phỏng PID với time constant
    - Thêm nhiễu Gaussian
    - Emit telemetry 25 Hz"""
    def __init__(self, config, time_constant_s=0.08, noise_rpm=0.8, seed=1):
        RobotLink.__init__(self, config)
        self._telemetry = Telemetry(0, [0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0])
        self._telemetry_monotonic = time.monotonic()
        self._telemetry_seen = True
        self._motion_latch_active = False
        self._safety_state = SAFETY_NORMAL
        self.time_constant_s = float(time_constant_s)
        self.noise_rpm = float(noise_rpm)
        self.random = random.Random(seed)
        self._rpm = [0.0, 0.0, 0.0, 0.0]
        self._ramp_rpm = [0.0, 0.0, 0.0, 0.0]
        self._t_ms = 0.0
        self._thread = None

    def start(self):
        self._set_connected(True, "")
        self._thread = threading.Thread(target=self._loop, name="sim-link")
        self._thread.daemon = True
        self._thread.start()

    def _target_rpms(self):
        with self._lock:
            mode = self._mode
            velocity = self._target_velocity
            rpm = self._target_rpm
            manual = self._manual
        if mode == "rpm":
            return list(rpm)
        if mode == "manual":
            index = max(1, min(4, int(manual[0]))) - 1
            result = [0.0, 0.0, 0.0, 0.0]
            result[index] = float(manual[1]) * self.config.max_wheel_rpm
            return result
        # Giữ nguyên dấu: +vx là tiến, +vy là sang trái, +omega là CCW, khớp
        # với kinematics/odometry và quy ước dấu mới của robot thật.
        return inverse_kinematics(velocity[0], velocity[1], velocity[2], self.config)

    def _ramp_targets(self, targets, dt):
        """Ramp đồng bộ giống firmware: giữ tỉ lệ 4 bánh, cùng tới đích."""
        if self._mode == "manual":
            return list(targets)
        max_delta = max(
            (abs(targets[i] - self._ramp_rpm[i]) for i in range(4)),
            default=0.0,
        )
        step = self.config.sync_ramp_rpm_per_s * dt
        if step >= max_delta:
            return list(targets)
        return [
            self._ramp_rpm[i] + (targets[i] - self._ramp_rpm[i]) / max_delta * step
            for i in range(4)
        ]

    def _loop(self):
        dt = 0.01
        emit_period = 0.04
        next_emit = 0.0
        next_tick = time.monotonic()
        alpha = 1.0 - math.exp(-dt / max(self.time_constant_s, 1e-6))
        deadzone_rpm = 4.0

        while not self._stop_event.is_set():
            targets = self._target_rpms()
            self._ramp_rpm = self._ramp_targets(targets, dt)
            for index in range(4):
                target = self._ramp_rpm[index]
                if abs(target) < deadzone_rpm and abs(self._rpm[index]) < deadzone_rpm:
                    target = 0.0
                self._rpm[index] += (target - self._rpm[index]) * alpha
                self._rpm[index] += self.random.gauss(0.0, self.noise_rpm) * dt
                limit = self.config.max_wheel_rpm
                if self._rpm[index] > limit:
                    self._rpm[index] = limit
                if self._rpm[index] < -limit:
                    self._rpm[index] = -limit
                if abs(self._rpm[index]) < 0.05 and target == 0.0:
                    self._rpm[index] = 0.0

            self._t_ms += dt * 1000.0
            next_emit -= dt
            if next_emit <= 0.0:
                next_emit = emit_period
                telemetry = Telemetry(int(self._t_ms), list(self._rpm), list(self._ramp_rpm))
                self._update_telemetry(telemetry)

            next_tick += dt
            delay = next_tick - time.monotonic()
            if delay > 0.0:
                self._stop_event.wait(delay)
            else:
                next_tick = time.monotonic()

    def close(self):
        RobotLink.close(self)
        if self._thread is not None:
            self._thread.join(timeout=1.0)
