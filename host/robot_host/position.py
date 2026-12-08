"""Vòng điều khiển vị trí cascade chạy trên host.

Vòng trong vẫn là 4 PID tốc độ trên STM32. Module này chỉ tạo lệnh vận tốc
thân (vx, vy, omega) từ pose odometry, rồi RobotLink đưa vào chế độ velocity
sẵn có (host tự tính động học nghịch và gửi R,...).
"""

import csv
import math
import os
import threading
import time
from collections import deque, namedtuple
from datetime import datetime

POSITION_SAMPLE_LIMIT = 20000

STATE_IDLE = "IDLE"
STATE_RUNNING = "RUNNING"
STATE_REACHED = "REACHED"
STATE_TIMEOUT = "TIMEOUT"
STATE_ABORTED = "ABORTED"

CSV_HEADER = [
    "t_ms",
    "x",
    "y",
    "theta_deg",
    "xd",
    "yd",
    "thetad_deg",
    "ex_r",
    "ey_r",
    "etheta_deg",
    "vx_cmd",
    "vy_cmd",
    "w_cmd",
    "rpm1_actual",
    "rpm2_actual",
    "rpm3_actual",
    "rpm4_actual",
    "state",
    "t_x_plan",
    "t_y_plan",
    "t_theta_plan",
    "dt_sync_plan",
    "t95_x",
    "t95_y",
    "t95_theta",
    "dt95_sync",
    "tset_x",
    "tset_y",
    "tset_theta",
    "dtset_sync",
]

# Ngưỡng coi một trục là "có chuyển động" khi đo thời gian đồng bộ.
SYNC_MEASURE_MIN_DIST_M = 0.02
SYNC_MEASURE_MIN_ANGLE_RAD = math.radians(2.0)
MEASURED_SYNC_KEYS = (
    "t95_x", "t95_y", "t95_theta", "dt95_sync",
    "tset_x", "tset_y", "tset_theta", "dtset_sync",
)

SYNC_ACCEL_FRACTION = 0.25

ReferencePose = namedtuple("ReferencePose", "x y theta vx vy omega")


def _finite_values(values):
    try:
        return all(math.isfinite(float(value)) for value in values)
    except (TypeError, ValueError):
        return False


def wrap_angle(angle):
    """Chuẩn hóa góc về (-pi, pi]."""
    two_pi = 2.0 * math.pi
    value = ((float(angle) + math.pi) % two_pi) - math.pi
    if value <= -math.pi:
        value += two_pi
    return value


def rotate_error(ex, ey, theta):
    """Quay sai số toàn cục về hệ tọa độ của robot."""
    cosine = math.cos(float(theta))
    sine = math.sin(float(theta))
    return cosine * ex + sine * ey, -sine * ex + cosine * ey


def limit_velocity(vx, vy, omega, v_max, omega_max):
    """Bão hòa vận tốc; co cả vector để giữ hướng, kẹp riêng omega."""
    vx = float(vx)
    vy = float(vy)
    omega = float(omega)
    v_max = max(0.0, float(v_max))
    omega_max = max(0.0, float(omega_max))
    speed = math.hypot(vx, vy)
    if speed > v_max:
        scale = v_max / speed if speed > 0.0 else 0.0
        vx *= scale
        vy *= scale
    omega = max(-omega_max, min(omega_max, omega))
    return vx, vy, omega


def apply_minimum_speed(vx, vy, v_min):
    """Nâng vận tốc nhỏ khác 0 lên v_min mà không đổi hướng."""
    vx = float(vx)
    vy = float(vy)
    speed = math.hypot(vx, vy)
    if 0.0 < speed < v_min:
        scale = float(v_min) / speed
        return vx * scale, vy * scale
    return vx, vy


def apply_minimum_omega(omega, omega_min):
    """Nâng tốc độ xoay nhỏ khác 0 lên omega_min mà không đổi dấu."""
    omega = float(omega)
    if 0.0 < abs(omega) < omega_min:
        return math.copysign(float(omega_min), omega)
    return omega


def _profile_shape(profile):
    """Trả (accel_fraction, peak_factor) cho biên dạng chuẩn hóa s(t).

    linear   : tăng đều, đỉnh = 1.
    trapezoid: 25% tăng tốc, 50% đều, 25% giảm tốc; đỉnh = 1/(1-0.25).
    """
    if str(profile) == "linear":
        return 0.0, 1.0
    fraction = SYNC_ACCEL_FRACTION
    return fraction, 1.0 / (1.0 - fraction)


def _axis_duration(distance, v_max, a_max, accel_fraction, peak_factor):
    """Thời gian tối thiểu để một trục đi hết distance với v/a cho trước."""
    distance = abs(float(distance))
    if distance <= 0.0:
        return 0.0
    v_max = max(0.0, float(v_max))
    a_max = max(0.0, float(a_max))
    peak_factor = max(1.0, float(peak_factor))
    duration = (peak_factor * distance / v_max) if v_max > 0.0 else 0.0
    if accel_fraction > 0.0 and a_max > 0.0:
        duration = max(
            duration,
            math.sqrt(peak_factor * distance / (accel_fraction * a_max)),
        )
    return duration


def _profile_state(elapsed, duration, accel_fraction, peak_factor):
    """Trả (s, ds/dt) của biên dạng chuẩn hóa, s đi từ 0 tới 1."""
    duration = float(duration)
    if duration <= 0.0:
        return 1.0, 0.0
    if elapsed <= 0.0:
        return 0.0, 0.0
    if elapsed >= duration:
        return 1.0, 0.0
    fraction = float(accel_fraction)
    peak = float(peak_factor)
    if fraction <= 0.0:
        return elapsed / duration, 1.0 / duration
    progress = elapsed / duration
    if progress < fraction:
        return 0.5 * (peak / fraction) * progress * progress, (peak / fraction) * progress / duration
    if progress <= 1.0 - fraction:
        return 0.5 * peak * fraction + peak * (progress - fraction), peak / duration
    remaining = 1.0 - progress
    return (
        1.0 - 0.5 * (peak / fraction) * remaining * remaining,
        (peak / fraction) * remaining / duration,
    )


SyncPlan = namedtuple(
    "SyncPlan", "dx dy dtheta t_x t_y t_theta dt_sync duration accel_fraction peak_factor"
)


def _make_sync_plan(start, goal, config, sync):
    """Lập kế hoạch thời gian cho từng trục và thời gian đồng bộ chung."""
    dx = float(goal[0]) - float(start.x)
    dy = float(goal[1]) - float(start.y)
    dtheta = wrap_angle(float(goal[2]) - float(start.theta))
    accel_fraction, peak_factor = _profile_shape(config.pos_sync_profile)
    t_x = _axis_duration(dx, config.pos_v_max, config.pos_a_max, accel_fraction, peak_factor)
    t_y = _axis_duration(dy, config.pos_v_max, config.pos_a_max, accel_fraction, peak_factor)
    t_theta = _axis_duration(
        dtheta, config.pos_omega_max, config.pos_alpha_max, accel_fraction, peak_factor
    )
    moving = [value for value in (t_x, t_y, t_theta) if value > 0.0]
    duration = max(moving) if moving else 0.0
    if sync:
        # x và y đi chung một đoạn thẳng: giới hạn v_max/a_max áp cho độ lớn vector
        # (quãng đường d = hypot(dx, dy)), không áp riêng từng trục – nếu không, vận
        # tốc tổng vượt v_max, bị limit_velocity cắt và trục dài hơn về đích muộn.
        t_xy = _axis_duration(
            math.hypot(dx, dy), config.pos_v_max, config.pos_a_max, accel_fraction, peak_factor
        )
        duration = max(duration, t_xy, t_theta)
    if sync or len(moving) < 2:
        dt_sync = 0.0
    else:
        dt_sync = max(moving) - min(moving)
    return SyncPlan(
        dx, dy, dtheta, t_x, t_y, t_theta, dt_sync, duration, accel_fraction, peak_factor
    )


class _SyncTrajectory(object):
    """Mục tiêu có thời gian: x/y/theta cùng chạy theo một s(t) chung."""

    def __init__(self, start, goal, plan, sync):
        self.kind = "goal"
        self.start = (float(start.x), float(start.y), float(start.theta))
        self.goal = (float(goal[0]), float(goal[1]), float(goal[2]))
        self.plan = plan
        self.sync = bool(sync)
        self.total_duration = plan.duration

    def sample(self, elapsed):
        plan = self.plan
        if plan.duration <= 0.0:
            return ReferencePose(self.goal[0], self.goal[1], self.goal[2], 0.0, 0.0, 0.0)
        if self.sync:
            s, ds = _profile_state(
                elapsed, plan.duration, plan.accel_fraction, plan.peak_factor
            )
            sx = sy = sth = s
            dsx = dsy = dsth = ds
        else:
            sx, dsx = _profile_state(
                elapsed, plan.t_x, plan.accel_fraction, plan.peak_factor
            )
            sy, dsy = _profile_state(
                elapsed, plan.t_y, plan.accel_fraction, plan.peak_factor
            )
            sth, dsth = _profile_state(
                elapsed, plan.t_theta, plan.accel_fraction, plan.peak_factor
            )
        x = self.start[0] + plan.dx * sx
        y = self.start[1] + plan.dy * sy
        theta = wrap_angle(self.start[2] + plan.dtheta * sth)
        return ReferencePose(
            x,
            y,
            theta,
            plan.dx * dsx,
            plan.dy * dsy,
            plan.dtheta * dsth,
        )

    def is_finished(self, elapsed):
        return elapsed >= self.total_duration

    def final_pose(self):
        return self.goal[0], self.goal[1]

    def reference_points(self):
        return [(self.start[0], self.start[1], self.start[2]), self.goal]


class SlewLimiter(object):
    """Giới hạn gia tốc của lệnh vận tốc."""

    def __init__(self):
        self.values = (0.0, 0.0, 0.0)

    def reset(self, values=(0.0, 0.0, 0.0)):
        self.values = tuple(float(value) for value in values)

    def limit(self, vx, vy, omega, dt, a_max, alpha_max):
        dt = min(0.1, max(0.0, float(dt)))
        if dt <= 0.0:
            return self.values
        current_vx, current_vy, current_omega = self.values
        delta_x = float(vx) - current_vx
        delta_y = float(vy) - current_vy
        max_delta = max(0.0, float(a_max)) * dt
        magnitude = math.hypot(delta_x, delta_y)
        if magnitude > max_delta:
            scale = max_delta / magnitude
            delta_x *= scale
            delta_y *= scale
        max_delta_omega = max(0.0, float(alpha_max)) * dt
        delta_omega = max(-max_delta_omega, min(max_delta_omega, float(omega) - current_omega))
        self.values = (
            current_vx + delta_x,
            current_vy + delta_y,
            current_omega + delta_omega,
        )
        return self.values


class _PathTrajectory(object):
    """Quỹ đạo gồm các đoạn thẳng nối tiếp, chạy với tốc độ dài không đổi."""

    def __init__(self, start, waypoints, speed, theta_mode="hold"):
        self.kind = "path"
        self.speed = max(0.0, float(speed))
        self.theta_mode = theta_mode
        self.segments = []
        self.total_duration = 0.0
        current = (float(start.x), float(start.y))
        current_theta = float(start.theta)
        for waypoint in waypoints:
            target = (float(waypoint[0]), float(waypoint[1]))
            distance = math.hypot(target[0] - current[0], target[1] - current[1])
            heading = math.atan2(target[1] - current[1], target[0] - current[0]) if distance > 0.0 else 0.0
            duration = distance / self.speed if self.speed > 0.0 else 0.0
            theta = heading if theta_mode == "heading" else float(waypoint[2]) if len(waypoint) > 2 else current_theta
            self.segments.append(
                {
                    "start": current,
                    "end": target,
                    "duration": duration,
                    "heading": heading,
                    "theta_start": current_theta,
                    "theta": theta,
                    "begin": self.total_duration,
                }
            )
            self.total_duration += duration
            current = target
            current_theta = theta

    def sample(self, elapsed):
        if not self.segments:
            return ReferencePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        if elapsed >= self.total_duration:
            last = self.segments[-1]
            return ReferencePose(last["end"][0], last["end"][1], last["theta"], 0.0, 0.0, 0.0)
        for segment in self.segments:
            if elapsed <= segment["begin"] + segment["duration"]:
                ratio = 0.0 if segment["duration"] <= 0.0 else (elapsed - segment["begin"]) / segment["duration"]
                ratio = max(0.0, min(1.0, ratio))
                x = segment["start"][0] + (segment["end"][0] - segment["start"][0]) * ratio
                y = segment["start"][1] + (segment["end"][1] - segment["start"][1]) * ratio
                vx = self.speed * math.cos(segment["heading"])
                vy = self.speed * math.sin(segment["heading"])
                delta_theta = wrap_angle(segment["theta"] - segment["theta_start"])
                theta = wrap_angle(segment["theta_start"] + delta_theta * ratio)
                return ReferencePose(x, y, theta, vx, vy, 0.0)
        last = self.segments[-1]
        return ReferencePose(last["end"][0], last["end"][1], last["theta"], 0.0, 0.0, 0.0)

    def is_finished(self, elapsed):
        return elapsed >= self.total_duration

    def final_pose(self):
        if not self.segments:
            return 0.0, 0.0
        return self.segments[-1]["end"]

    def reference_points(self):
        points = []
        for segment in self.segments:
            if not points:
                points.append((segment["start"][0], segment["start"][1], segment["theta"]))
            points.append((segment["end"][0], segment["end"][1], segment["theta"]))
        return points


class _CircleTrajectory(object):
    """Đường tròn CCW quanh tâm nằm bên trái điểm bắt đầu."""

    def __init__(self, start, radius, speed, follow_heading=True):
        self.kind = "circle"
        self.radius = max(0.0, float(radius))
        self.speed = max(0.0, float(speed))
        self.follow_heading = bool(follow_heading)
        self.center_x = float(start.x) - self.radius
        self.center_y = float(start.y)
        self.start_theta = float(start.theta)
        self.duration = (2.0 * math.pi * self.radius / self.speed) if self.speed > 0.0 else 0.0

    def sample(self, elapsed):
        if self.radius <= 0.0 or self.speed <= 0.0:
            return ReferencePose(self.center_x, self.center_y, self.start_theta, 0.0, 0.0, 0.0)
        if elapsed >= self.duration:
            return ReferencePose(
                self.center_x + self.radius,
                self.center_y,
                wrap_angle(self.start_theta),
                0.0,
                0.0,
                0.0,
            )
        phase = (self.speed / self.radius) * elapsed
        x = self.center_x + self.radius * math.cos(phase)
        y = self.center_y + self.radius * math.sin(phase)
        vx = -self.speed * math.sin(phase)
        vy = self.speed * math.cos(phase)
        theta = wrap_angle(phase + 0.5 * math.pi) if self.follow_heading else self.start_theta
        return ReferencePose(x, y, theta, vx, vy, self.speed / self.radius)

    def is_finished(self, elapsed):
        return elapsed >= self.duration

    def final_pose(self):
        return self.center_x + self.radius, self.center_y

    def reference_points(self):
        points = []
        for index in range(65):
            phase = 2.0 * math.pi * index / 64.0
            x = self.center_x + self.radius * math.cos(phase)
            y = self.center_y + self.radius * math.sin(phase)
            theta = wrap_angle(phase + 0.5 * math.pi) if self.follow_heading else self.start_theta
            points.append((x, y, theta))
        return points



def measure_axis_timing(samples, start, goal, eps_m, eps_theta_rad):
    """Đo thời gian thực từng trục từ chuỗi mẫu pose (không dùng thời gian kế hoạch).

    samples: dãy dict có t_ms, x, y, theta_deg. start/goal: (x, y, theta_rad).
    Trả về dict MEASURED_SYNC_KEYS (giây, tính từ mẫu đầu); trục có quãng đường
    nhỏ hơn ngưỡng được bỏ qua (None). t95 = lần đầu đạt 95 % quãng đường của trục;
    tset = thời điểm sau lần cuối trục nằm ngoài dải ±eps quanh đích.
    """
    result = {key: None for key in MEASURED_SYNC_KEYS}
    rows = [row for row in samples if isinstance(row, dict) and "t_ms" in row]
    if len(rows) < 2 or start is None or goal is None:
        return result
    t0 = float(rows[0]["t_ms"])
    times = [(float(row["t_ms"]) - t0) / 1000.0 for row in rows]
    axes = {
        "x": (float(goal[0]) - float(start[0]), [float(row["x"]) - float(start[0]) for row in rows],
              SYNC_MEASURE_MIN_DIST_M, eps_m),
        "y": (float(goal[1]) - float(start[1]), [float(row["y"]) - float(start[1]) for row in rows],
              SYNC_MEASURE_MIN_DIST_M, eps_m),
    }
    dtheta = wrap_angle(float(goal[2]) - float(start[2]))
    theta_progress = [wrap_angle(math.radians(float(row["theta_deg"])) - float(start[2])) for row in rows]
    axes["theta"] = (dtheta, theta_progress, SYNC_MEASURE_MIN_ANGLE_RAD, eps_theta_rad)
    t95_values = []
    tset_values = []
    for name, (delta, progress, min_delta, eps) in axes.items():
        if abs(delta) < min_delta:
            continue
        t95 = next((t for t, value in zip(times, progress) if value / delta >= 0.95), None)
        last_out = None
        for index, value in enumerate(progress):
            if abs(delta - value) > eps:
                last_out = index
        if last_out is None:
            tset = 0.0
        elif last_out + 1 < len(times):
            tset = times[last_out + 1]
        else:
            tset = None
        result["t95_" + name] = t95
        result["tset_" + name] = tset
        if t95 is not None:
            t95_values.append(t95)
        if tset is not None:
            tset_values.append(tset)
    if len(t95_values) >= 2:
        result["dt95_sync"] = max(t95_values) - min(t95_values)
    if len(tset_values) >= 2:
        result["dtset_sync"] = max(tset_values) - min(tset_values)
    return result


class PositionController(object):
    """Bộ điều khiển vị trí P + feed-forward, chạy theo mẫu telemetry."""

    def __init__(self, config):
        self.config = config
        self.state = STATE_IDLE
        self.active = False
        self.kind = "none"
        self.goal = None
        self.trajectory = None
        self.start_pose = None
        self.start_mono = None
        self.last_mono = None
        self.hold_since = None
        self.slew = SlewLimiter()
        self.sync_info = {}
        self.samples = deque(maxlen=POSITION_SAMPLE_LIMIT)
        self.last_error = (0.0, 0.0, 0.0)
        self.metrics = {}
        self.csv_path = None
        self.defer_csv = False
        self._csv_pending = False
        self._csv_payload = None
        self._csv_thread = None
        self._csv_lock = threading.Lock()
        self.run_seq = 0
        self.finished_seq = 0
        self._sum_sq_error = 0.0
        self._error_count = 0

    def _begin(self, kind, pose):
        self.state = STATE_RUNNING
        self.active = True
        self.kind = kind
        self.goal = None
        self.trajectory = None
        self.start_pose = (float(pose.x), float(pose.y), float(pose.theta))
        self.start_mono = time.monotonic()
        self.last_mono = self.start_mono
        self.hold_since = None
        self.slew.reset()
        self.sync_info = {}
        self.samples = deque(maxlen=POSITION_SAMPLE_LIMIT)
        self.last_error = (0.0, 0.0, 0.0)
        self.metrics = {}
        self.csv_path = None
        self._sum_sq_error = 0.0
        self._error_count = 0
        self.run_seq += 1

    def begin_goal(self, pose, x, y, theta=0.0, relative=False):
        if not _finite_values((pose.x, pose.y, pose.theta, x, y, theta)):
            return False
        x = float(x)
        y = float(y)
        theta = float(theta)
        if relative:
            x += float(pose.x)
            y += float(pose.y)
            theta += float(pose.theta)
        if not _finite_values((x, y, theta)):
            return False
        self._begin("goal", pose)
        self.goal = (x, y, wrap_angle(theta))
        plan = _make_sync_plan(pose, self.goal, self.config, self.config.pos_sync)
        self.sync_info = plan._asdict()
        if self.config.pos_sync:
            self.trajectory = _SyncTrajectory(pose, self.goal, plan, sync=True)
        return True

    def begin_line(self, pose, x, y, theta=0.0, relative=False, speed=None):
        if not _finite_values((pose.x, pose.y, pose.theta, x, y, theta)):
            return False
        x = float(x)
        y = float(y)
        theta = float(theta)
        if relative:
            x += float(pose.x)
            y += float(pose.y)
            theta += float(pose.theta)
        line_speed = self.config.pos_v_max if speed is None else float(speed)
        if not _finite_values((x, y, theta, line_speed)):
            return False
        self._begin("line", pose)
        self.goal = (x, y, wrap_angle(theta))
        self.trajectory = _PathTrajectory(pose, [(x, y, self.goal[2])], line_speed)
        return True

    def begin_square(self, pose, size=1.0):
        if not _finite_values((pose.x, pose.y, pose.theta, size)):
            return False
        size = float(size)
        self._begin("square", pose)
        x0 = float(pose.x)
        y0 = float(pose.y)
        theta = wrap_angle(float(pose.theta))
        waypoints = [
            (x0 + size, y0, theta),
            (x0 + size, y0 + size, theta),
            (x0, y0 + size, theta),
            (x0, y0, theta),
        ]
        self.trajectory = _PathTrajectory(pose, waypoints, self.config.pos_v_max)
        return True

    def begin_circle(self, pose, radius=None, speed=None, follow_heading=True):
        radius = self.config.pos_circle_radius if radius is None else float(radius)
        speed = self.config.pos_circle_speed if speed is None else float(speed)
        if not _finite_values((pose.x, pose.y, pose.theta, radius, speed)):
            return False
        self._begin("circle", pose)
        self.trajectory = _CircleTrajectory(pose, radius, speed, follow_heading)
        return True

    def begin_trajectory(self, pose, kind, radius=None, speed=None):
        kind = str(kind).lower()
        if kind == "line":
            return self.begin_line(pose, float(pose.x) + 1.0, float(pose.y), float(pose.theta))
        if kind == "square":
            return self.begin_square(pose)
        if kind == "circle":
            return self.begin_circle(pose, radius=radius, speed=speed)
        raise ValueError("Quỹ đạo không hỗ trợ: %s" % kind)

    def abort(self):
        if not self.active:
            return False
        self._finish(STATE_ABORTED, self.last_error)
        return True

    def _finish(self, state, errors):
        elapsed = 0.0 if self.start_mono is None else time.monotonic() - self.start_mono
        ex_r, ey_r, etheta = errors
        self.state = state
        self.active = False
        self.hold_since = None
        self.last_error = errors
        self.metrics = {
            "state": state,
            "kind": self.kind,
            "final_error_m": self._final_xy_error(),
            "final_error_deg": abs(math.degrees(etheta)),
            "elapsed_s": elapsed,
            "overshoot_pct": self._overshoot_pct(),
            "rms_circle_error_m": (
                math.sqrt(self._sum_sq_error / self._error_count) if self._error_count else 0.0
            ),
            "csv_path": "",
        }
        measured = {key: None for key in MEASURED_SYNC_KEYS}
        if self.kind == "goal" and self.goal is not None:
            measured = measure_axis_timing(
                list(self.samples),
                self.start_pose,
                self.goal,
                max(0.0, float(self.config.pos_eps)),
                math.radians(max(0.0, float(self.config.pos_eps_theta_deg))),
            )
            for row in self.samples:
                for key, value in measured.items():
                    row[key] = "" if value is None else value
        self.metrics.update(measured)
        self.metrics["sync_mode"] = bool(self.config.pos_sync)
        if self.defer_csv:
            self.csv_path = None
            self._csv_pending = True
            self._csv_payload = (list(self.samples), self.kind, self.run_seq)
        else:
            self.csv_path = self._write_csv()
            self.metrics["csv_path"] = self.csv_path or ""
        self.finished_seq += 1

    def _take_csv_payload(self):
        if not self._csv_pending:
            return None
        self._csv_pending = False
        payload = self._csv_payload
        self._csv_payload = None
        return payload

    def _apply_csv_result(self, path, run_seq):
        if run_seq != self.run_seq or self.active:
            return
        self.csv_path = path
        if self.metrics:
            self.metrics["csv_path"] = path or ""

    def flush_csv(self):
        payload = self._take_csv_payload()
        if payload is None:
            return self.csv_path
        samples, kind, run_seq = payload
        path = self._write_csv_snapshot(samples, kind)
        self._apply_csv_result(path, run_seq)
        return path

    def flush_csv_async(self):
        payload = self._take_csv_payload()
        if payload is None:
            return None
        samples, kind, run_seq = payload
        worker = threading.Thread(
            target=self._flush_csv_worker,
            args=(samples, kind, run_seq),
            name="position-csv",
            daemon=True,
        )
        self._csv_thread = worker
        worker.start()
        return worker

    def _flush_csv_worker(self, samples, kind, run_seq):
        path = self._write_csv_snapshot(samples, kind)
        self._apply_csv_result(path, run_seq)

    def wait_csv(self, timeout=None):
        worker = self._csv_thread
        if worker is not None and worker.is_alive():
            worker.join(timeout)
        return self.csv_path

    def _final_xy_error(self):
        if not self.samples:
            return 0.0
        sample = self.samples[-1]
        return math.hypot(
            sample["xd"] - sample["x"],
            sample["yd"] - sample["y"],
        )

    def _overshoot_pct(self):
        if self.start_pose is None or not self.samples:
            return 0.0
        sample = self.samples[-1]
        dx = sample["xd"] - self.start_pose[0]
        dy = sample["yd"] - self.start_pose[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            return 0.0
        ux = dx / distance
        uy = dy / distance
        projection = (sample["x"] - self.start_pose[0]) * ux + (sample["y"] - self.start_pose[1]) * uy
        return max(0.0, (projection / distance - 1.0) * 100.0)

    def _reference(self, elapsed):
        if self.trajectory is not None:
            return self.trajectory.sample(elapsed)
        if self.goal is not None:
            return ReferencePose(self.goal[0], self.goal[1], self.goal[2], 0.0, 0.0, 0.0)
        current = self.start_pose or (0.0, 0.0, 0.0)
        return ReferencePose(current[0], current[1], current[2], 0.0, 0.0, 0.0)

    def _limits(self):
        return (
            min(float(self.config.pos_v_max), float(self.config.max_linear_speed)),
            min(float(self.config.pos_omega_max), float(self.config.max_angular_speed)),
        )

    def _zero_result(self):
        return {
            "vx": 0.0,
            "vy": 0.0,
            "omega": 0.0,
            "state": self.state,
            "finished": False,
            "sample": None,
        }

    def _sample(self, t_ms, pose, reference, ex_r, ey_r, etheta, vx, vy, omega, rpm_actual, state):
        actual = []
        for value in rpm_actual or []:
            try:
                value = float(value)
            except (TypeError, ValueError):
                value = 0.0
            actual.append(value if math.isfinite(value) else 0.0)
        while len(actual) < 4:
            actual.append(0.0)
        return {
            "t_ms": int(t_ms),
            "x": float(pose.x),
            "y": float(pose.y),
            "theta_deg": math.degrees(float(pose.theta)),
            "xd": float(reference.x),
            "yd": float(reference.y),
            "thetad_deg": math.degrees(float(reference.theta)),
            "ex_r": float(ex_r),
            "ey_r": float(ey_r),
            "etheta_deg": math.degrees(float(etheta)),
            "vx_cmd": float(vx),
            "vy_cmd": float(vy),
            "w_cmd": float(omega),
            "rpm1_actual": actual[0],
            "rpm2_actual": actual[1],
            "rpm3_actual": actual[2],
            "rpm4_actual": actual[3],
            "state": state,
            "t_x_plan": float(self.sync_info.get("t_x", 0.0)),
            "t_y_plan": float(self.sync_info.get("t_y", 0.0)),
            "t_theta_plan": float(self.sync_info.get("t_theta", 0.0)),
            "dt_sync_plan": float(self.sync_info.get("dt_sync", 0.0)),
            "t95_x": "",
            "t95_y": "",
            "t95_theta": "",
            "dt95_sync": "",
            "tset_x": "",
            "tset_y": "",
            "tset_theta": "",
            "dtset_sync": "",
        }

    def update(self, pose, t_ms, rpm_actual, dt):
        if not self.active:
            return self._zero_result()

        try:
            px = float(pose.x)
            py = float(pose.y)
            ptheta = float(pose.theta)
            stamp = float(t_ms)
            dt_value = float(dt) if dt is not None else None
        except (TypeError, ValueError):
            return self._zero_result()
        if not all(math.isfinite(value) for value in (px, py, ptheta, stamp)):
            return self._zero_result()
        if dt_value is not None and not math.isfinite(dt_value):
            dt_value = None
        pose = ReferencePose(px, py, ptheta, 0.0, 0.0, 0.0)
        t_ms = int(stamp)

        now = time.monotonic()
        elapsed = now - self.start_mono
        step_dt = dt_value if dt_value is not None and dt_value > 0.0 else max(0.0, now - self.last_mono)
        self.last_mono = now

        reference = self._reference(elapsed)
        ex = reference.x - px
        ey = reference.y - py
        etheta = wrap_angle(reference.theta - ptheta)
        ex_r, ey_r = rotate_error(ex, ey, ptheta)
        self.last_error = (ex_r, ey_r, etheta)
        if self.kind == "circle":
            self._sum_sq_error += ex * ex + ey * ey
            self._error_count += 1

        eps = max(0.0, float(self.config.pos_eps))
        eps_theta = math.radians(max(0.0, float(self.config.pos_eps_theta_deg)))
        at_target = math.hypot(ex, ey) < eps and abs(etheta) < eps_theta
        v_max, omega_max = self._limits()
        hold_time = max(0.0, float(self.config.pos_hold_time))

        if at_target:
            if self.hold_since is None:
                self.hold_since = now
            if now - self.hold_since >= hold_time:
                sample = self._sample(
                    t_ms, pose, reference, ex_r, ey_r, etheta, 0.0, 0.0, 0.0, rpm_actual, STATE_REACHED
                )
                self.samples.append(sample)
                self._finish(STATE_REACHED, (ex_r, ey_r, etheta))
                return {
                    "vx": 0.0,
                    "vy": 0.0,
                    "omega": 0.0,
                    "state": self.state,
                    "finished": True,
                    "sample": sample,
                }
            vx = vy = omega = 0.0
        else:
            self.hold_since = None
            # Bù trước của quỹ đạo tính trong hệ tọa độ sàn: phải quay về hệ thân
            # robot (cùng phép quay với sai số) trước khi cộng với khâu P.
            ff_x, ff_y = rotate_error(reference.vx, reference.vy, ptheta)
            vx = ff_x + float(self.config.pos_kpx) * ex_r
            vy = ff_y + float(self.config.pos_kpy) * ey_r
            omega = reference.omega + float(self.config.pos_kp_theta) * etheta
            vx, vy, omega = limit_velocity(vx, vy, omega, v_max, omega_max)
            vx, vy = apply_minimum_speed(vx, vy, float(self.config.pos_v_min))
            omega = apply_minimum_omega(omega, float(self.config.pos_omega_min))
            vx, vy, omega = self.slew.limit(
                vx,
                vy,
                omega,
                step_dt,
                float(self.config.pos_a_max),
                float(self.config.pos_alpha_max),
            )

        sample = self._sample(t_ms, pose, reference, ex_r, ey_r, etheta, vx, vy, omega, rpm_actual, STATE_RUNNING)
        self.samples.append(sample)

        if elapsed >= float(self.config.pos_timeout):
            self._finish(STATE_TIMEOUT, (ex_r, ey_r, etheta))
            return {
                "vx": 0.0,
                "vy": 0.0,
                "omega": 0.0,
                "state": self.state,
                "finished": True,
                "sample": sample,
            }

        return {
            "vx": vx,
            "vy": vy,
            "omega": omega,
            "state": self.state,
            "finished": False,
            "sample": sample,
        }

    def reference_points(self):
        if self.goal is not None and self.start_pose is not None:
            return [
                (self.start_pose[0], self.start_pose[1], self.start_pose[2]),
                self.goal,
            ]
        if self.trajectory is not None:
            return self.trajectory.reference_points()
        return []

    def _auto_csv_path(self, kind=None):
        directory = self.config.pos_csv_dir or os.getcwd()
        try:
            os.makedirs(directory, exist_ok=True)
        except OSError:
            return None
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        base = os.path.join(directory, "pos_%s_%s.csv" % (kind or self.kind, stamp))
        if not os.path.exists(base):
            return base
        for index in range(1, 1000):
            candidate = base[: -len(".csv")] + "_%d.csv" % index
            if not os.path.exists(candidate):
                return candidate
        return None

    def _write_csv_snapshot(self, samples, kind, path=None):
        if not samples:
            return None
        target = path or self._auto_csv_path(kind)
        if not target:
            return None
        try:
            with self._csv_lock:
                with open(target, "w", newline="", encoding="utf-8") as handle:
                    writer = csv.writer(handle)
                    writer.writerow(CSV_HEADER)
                    for sample in samples:
                        writer.writerow([sample[name] for name in CSV_HEADER])
        except OSError:
            return None
        return target

    def _write_csv(self, path=None):
        return self._write_csv_snapshot(list(self.samples), self.kind, path)

    def export_csv(self, path):
        return self._write_csv(path)

    def snapshot(self):
        elapsed = 0.0
        if self.active and self.start_mono is not None:
            elapsed = time.monotonic() - self.start_mono
        elif self.metrics:
            elapsed = float(self.metrics.get("elapsed_s", 0.0))
        ex_r, ey_r, etheta = self.last_error
        return {
            "state": self.state,
            "active": self.active,
            "kind": self.kind,
            "run_seq": self.run_seq,
            "finished_seq": self.finished_seq,
            "elapsed_s": elapsed,
            "ex_r": ex_r,
            "ey_r": ey_r,
            "etheta_deg": math.degrees(etheta),
            "goal": self.goal,
            "metrics": dict(self.metrics),
            "csv_path": self.csv_path,
            "reference": self.reference_points(),
            "sync": dict(self.sync_info),
            "sync_mode": bool(self.config.pos_sync),
            "sync_profile": str(self.config.pos_sync_profile),
        }
