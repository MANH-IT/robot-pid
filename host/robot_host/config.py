"""Cấu hình dùng chung cho host. Giữ đồng bộ với firmware/include/robot_config.h."""

import math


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
        pos_sync=True,
        pos_sync_profile="trapezoid",
        sync_ramp_rpm_per_s=600.0,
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
        self.pos_sync = bool(pos_sync)
        self.pos_sync_profile = str(pos_sync_profile)
        self.sync_ramp_rpm_per_s = float(sync_ramp_rpm_per_s)
        self._validate()

    def _validate(self):
        positive = (
            "sync_ramp_rpm_per_s",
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
        if self.transport not in ("serial", "sim"):
            raise ValueError("transport phải là 'serial' hoặc 'sim'")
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
            value = float(getattr(self, name))
            if not math.isfinite(value):
                raise ValueError("%s phải là số hữu hạn" % name)

        positive_pos = (
            "pos_kpx",
            "pos_kpy",
            "pos_kp_theta",
            "pos_v_max",
            "pos_omega_max",
            "pos_a_max",
            "pos_alpha_max",
            "pos_eps",
            "pos_eps_theta_deg",
            "pos_timeout",
            "pos_circle_radius",
            "pos_circle_speed",
        )
        for name in positive_pos:
            if float(getattr(self, name)) <= 0.0:
                raise ValueError("%s phải là số dương" % name)

        non_negative_pos = (
            "pos_v_min",
            "pos_omega_min",
            "pos_hold_time",
        )
        for name in non_negative_pos:
            if float(getattr(self, name)) < 0.0:
                raise ValueError("%s không được âm" % name)

        if float(self.pos_v_min) > float(self.pos_v_max):
            raise ValueError("pos_v_min phải <= pos_v_max")
        if float(self.pos_omega_min) > float(self.pos_omega_max):
            raise ValueError("pos_omega_min phải <= pos_omega_max")
        if self.pos_sync_profile not in ("linear", "trapezoid"):
            raise ValueError("pos_sync_profile phải là 'linear' hoặc 'trapezoid'")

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
        if self.transport == "sim":
            return "Mô phỏng"
        return self.serial_port

    @property
    def connection_detail(self):
        if self.transport == "sim":
            return "Simulated"
        return "%d baud" % self.baudrate

    @property
    def transport_label(self):
        return {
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
            pos_sync=self.pos_sync,
            pos_sync_profile=self.pos_sync_profile,
            sync_ramp_rpm_per_s=self.sync_ramp_rpm_per_s,
        )

    def __repr__(self):
        return (
            "<%s transport=%r serial_port=%r wheel_radius_m=%r wheelbase_m=%r track_width_m=%r>"
            % (
                self.__class__.__name__,
                self.transport,
                self.serial_port,
                self.wheel_radius_m,
                self.wheelbase_m,
                self.track_width_m,
            )
        )
