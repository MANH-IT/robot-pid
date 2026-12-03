"""Cấu hình dùng chung cho host. Giữ đồng bộ với firmware/include/robot_config.h."""

import math
import os


class RobotConfig(object):
    """Cấu hình robot:
    - wheel_radius_m: bán kính bánh (m)
    - wheelbase_m: khoảng cách trục trước-sau (m)
    - track_width_m: khoảng cách bánh trái-phải (m)
    - counts_per_rev: số xung mỗi vòng (1320)
    - max_wheel_rpm: RPM tối đa (333)
    - vy_inverted: đảo chiều đi ngang
    - omega_inverted: đảo chiều xoay
    - scale_to_limit: co lại nếu vượt max_rpm
    - command_rate_hz: tần số gửi lệnh (50 Hz)
    - telemetry_timeout_s: timeout telemetry (0.5 s)
    - tcp_token: token AUTH gửi cho ESP8266 (mặc định lấy env ROBOT_CONTROL_TOKEN)
    - max_linear_speed: tốc độ tiến tối đa (m/s)
    - max_angular_speed: tốc độ xoay tối đa (rad/s)
    - pos_*: tham số vòng vị trí trên host (xem docs/architecture.md)"""
    def __init__(
        self,
        wheel_radius_m=0.04,
        wheelbase_m=0.25,
        track_width_m=0.20,
        counts_per_rev=1320,
        max_wheel_rpm=333.0,
        vy_inverted=False,
        omega_inverted=False,
        scale_to_limit=True,
        serial_port="/dev/ttyUSB0",
        baudrate=230400,
        transport="serial",
        tcp_host="172.20.10.10",
        tcp_port=8080,
        tcp_token=None,
        command_rate_hz=50.0,
        telemetry_timeout_s=0.5,
        max_linear_speed=1.2,
        max_angular_speed=2.5,
        pos_kpx=2.0,
        pos_kpy=2.0,
        pos_kp_theta=3.0,
        pos_v_max=0.6,
        pos_omega_max=2.0,
        pos_v_min=0.03,
        pos_omega_min=0.15,
        pos_a_max=0.8,
        pos_alpha_max=3.0,
        pos_eps=0.010,
        pos_eps_theta_deg=2.0,
        pos_hold_time=0.3,
        pos_timeout=20.0,
        pos_circle_radius=0.5,
        pos_circle_speed=0.2,
        pos_csv_dir="",
    ):
        self.wheel_radius_m = float(wheel_radius_m)
        self.wheelbase_m = float(wheelbase_m)
        self.track_width_m = float(track_width_m)
        self.counts_per_rev = int(counts_per_rev)
        self.max_wheel_rpm = float(max_wheel_rpm)
        self.vy_inverted = bool(vy_inverted)
        self.omega_inverted = bool(omega_inverted)
        self.scale_to_limit = bool(scale_to_limit)
        self.serial_port = str(serial_port)
        self.baudrate = int(baudrate)
        self.transport = str(transport)
        self.tcp_host = str(tcp_host)
        self.tcp_port = int(tcp_port)
        token = os.environ.get("ROBOT_CONTROL_TOKEN", "") if tcp_token is None else tcp_token
        self.tcp_token = "" if token is None else str(token)
        self.command_rate_hz = float(command_rate_hz)
        self.telemetry_timeout_s = float(telemetry_timeout_s)
        self.max_linear_speed = float(max_linear_speed)
        self.max_angular_speed = float(max_angular_speed)
        self.pos_kpx = float(pos_kpx)
        self.pos_kpy = float(pos_kpy)
        self.pos_kp_theta = float(pos_kp_theta)
        self.pos_v_max = float(pos_v_max)
        self.pos_omega_max = float(pos_omega_max)
        self.pos_v_min = float(pos_v_min)
        self.pos_omega_min = float(pos_omega_min)
        self.pos_a_max = float(pos_a_max)
        self.pos_alpha_max = float(pos_alpha_max)
        self.pos_eps = float(pos_eps)
        self.pos_eps_theta_deg = float(pos_eps_theta_deg)
        self.pos_hold_time = float(pos_hold_time)
        self.pos_timeout = float(pos_timeout)
        self.pos_circle_radius = float(pos_circle_radius)
        self.pos_circle_speed = float(pos_circle_speed)
        self.pos_csv_dir = str(pos_csv_dir)
        self._validate()

    def _validate(self):
        positive = (
            "wheel_radius_m",
            "wheelbase_m",
            "track_width_m",
            "max_wheel_rpm",
            "command_rate_hz",
            "telemetry_timeout_s",
            "max_linear_speed",
            "max_angular_speed",
        )
        for name in positive:
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError("%s phải là số dương hữu hạn" % name)
        if self.counts_per_rev <= 0:
            raise ValueError("counts_per_rev phải là số nguyên dương")
        finite = (
            "pos_kpx",
            "pos_kpy",
            "pos_kp_theta",
            "pos_v_max",
            "pos_omega_max",
            "pos_v_min",
            "pos_omega_min",
            "pos_a_max",
            "pos_alpha_max",
            "pos_eps",
            "pos_eps_theta_deg",
            "pos_hold_time",
            "pos_timeout",
            "pos_circle_radius",
            "pos_circle_speed",
        )
        for name in finite:
            if not math.isfinite(float(getattr(self, name))):
                raise ValueError("%s phải là số hữu hạn" % name)

    @property
    def yaw_arm_m(self):
        return 0.5 * (self.wheelbase_m + self.track_width_m)

    @property
    def wheel_circumference_m(self):
        return 2.0 * math.pi * self.wheel_radius_m

    @property
    def counts_per_meter(self):
        return self.counts_per_rev / self.wheel_circumference_m

    @property
    def command_period_s(self):
        return 1.0 / max(self.command_rate_hz, 1.0)

    @property
    def connection_label(self):
        if self.transport == "tcp":
            return "%s:%d" % (self.tcp_host, self.tcp_port)
        if self.transport == "sim":
            return "Mô phỏng"
        return self.serial_port

    @property
    def connection_detail(self):
        if self.transport == "tcp":
            return "WiFi TCP"
        if self.transport == "sim":
            return "Simulated"
        return "%d baud" % self.baudrate

    @property
    def transport_label(self):
        return {
            "tcp": "WIFI",
            "sim": "MÔ PHỎNG",
        }.get(self.transport, "SERIAL")

    def copy(self):
        return RobotConfig(
            wheel_radius_m=self.wheel_radius_m,
            wheelbase_m=self.wheelbase_m,
            track_width_m=self.track_width_m,
            counts_per_rev=self.counts_per_rev,
            max_wheel_rpm=self.max_wheel_rpm,
            vy_inverted=self.vy_inverted,
            omega_inverted=self.omega_inverted,
            scale_to_limit=self.scale_to_limit,
            serial_port=self.serial_port,
            baudrate=self.baudrate,
            transport=self.transport,
            tcp_host=self.tcp_host,
            tcp_port=self.tcp_port,
            tcp_token=self.tcp_token,
            command_rate_hz=self.command_rate_hz,
            telemetry_timeout_s=self.telemetry_timeout_s,
            max_linear_speed=self.max_linear_speed,
            max_angular_speed=self.max_angular_speed,
            pos_kpx=self.pos_kpx,
            pos_kpy=self.pos_kpy,
            pos_kp_theta=self.pos_kp_theta,
            pos_v_max=self.pos_v_max,
            pos_omega_max=self.pos_omega_max,
            pos_v_min=self.pos_v_min,
            pos_omega_min=self.pos_omega_min,
            pos_a_max=self.pos_a_max,
            pos_alpha_max=self.pos_alpha_max,
            pos_eps=self.pos_eps,
            pos_eps_theta_deg=self.pos_eps_theta_deg,
            pos_hold_time=self.pos_hold_time,
            pos_timeout=self.pos_timeout,
            pos_circle_radius=self.pos_circle_radius,
            pos_circle_speed=self.pos_circle_speed,
            pos_csv_dir=self.pos_csv_dir,
        )

    def __repr__(self):
        return (
            "<%s transport=%r serial_port=%r tcp_host=%r tcp_port=%r "
            "wheel_radius_m=%r wheelbase_m=%r track_width_m=%r>"
            % (
                self.__class__.__name__,
                self.transport,
                self.serial_port,
                self.tcp_host,
                self.tcp_port,
                self.wheel_radius_m,
                self.wheelbase_m,
                self.track_width_m,
            )
        )
