#!/usr/bin/env python3
"""Entry point cho chương trình host:
- parse_args: parse command line arguments
- main: khởi động link (serial/sim) và GUI hoặc monitor"""
import argparse
import csv
import math
import os
import time
from datetime import datetime

from robot_host.config import RobotConfig
from robot_host.gui import RobotGUI
from robot_host.serial_link import SerialLink
from robot_host.sign_check import (
    SIGN_CHECK_DUTY,
    SIGN_CHECK_DURATION_S,
    classify as classify_sign_check,
    describe_classified as describe_classified_sign_check,
    describe_proposal as describe_proposal_sign_check,
    propose_masks as propose_sign_check_masks,
    read_masks as read_sign_check_masks,
    summarize as summarize_sign_check,
)
from robot_host.sim_link import SimulatedLink


def positive_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise SystemExit("Giá trị số không hợp lệ: %r" % value)
    if not math.isfinite(number) or number <= 0.0:
        raise SystemExit("Giá trị phải là số dương hữu hạn: %r" % value)
    return number


def parse_args():
    parser = argparse.ArgumentParser(description="Điều khiển robot Mecanum qua USB-UART")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="cổng serial (mặc định /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=230400)
    parser.add_argument("--sim", action="store_true", help="chạy mô phỏng, không cần phần cứng")
    parser.add_argument(
        "--theme",
        choices=("light", "dark"),
        default="light",
        help="giao diện sáng/tối (mặc định light; có thể đổi trong app)",
    )
    parser.add_argument(
        "--no-onboarding",
        action="store_true",
        help="không hiện hướng dẫn lần chạy đầu",
    )
    parser.add_argument("--monitor", action="store_true", help="chỉ in telemetry, không mở GUI")
    parser.add_argument("--wheel-radius", type=positive_float, default=0.04, help="bán kính bánh hiệu dụng (m)")
    parser.add_argument("--wheelbase", type=positive_float, default=0.25, help="khoảng cách trục trước-sau (m)")
    parser.add_argument("--track", type=positive_float, default=0.20, help="khoảng cách hai bánh trái-phải (m)")
    parser.add_argument("--max-rpm", type=positive_float, default=333.0)
    parser.add_argument("--invert-vy", action="store_true", help="đảo chiều đi ngang nếu lắp bánh ngược")
    parser.add_argument("--invert-omega", action="store_true", help="đảo chiều xoay nếu lắp bánh ngược")

    parser.add_argument("--pos-goal", nargs=3, type=float, metavar=("X", "Y", "THETA_DEG"),
                        help="đi tới điểm đích (m, m, độ)")
    parser.add_argument("--pos-shape", choices=("square", "circle"),
                        help="chạy quỹ đạo hình vuông 1 m hoặc đường tròn")
    parser.add_argument("--pos-relative", action="store_true",
                        help="mục tiêu --pos-goal tính tương đối theo pose hiện tại")
    parser.add_argument("--init-pose", nargs=3, type=float, metavar=("X", "Y", "THETA_DEG"),
                        help="đặt pose odometry ban đầu/HOME (m, m, độ)")
    parser.add_argument("--pos-suite", action="store_true",
                        help="chạy lần lượt 3 điểm đích, hình vuông và đường tròn (in metrics)")
    parser.add_argument("--sign-check", type=int, choices=(1, 2, 3, 4), metavar="WHEEL",
                        help="kiểm tra dấu encoder một bánh bằng PWM thủ công")
    parser.add_argument("--sign-check-all", action="store_true",
                        help="kiểm tra dấu lần lượt cả 4 bánh và đề xuất mask tổng hợp")
    parser.add_argument("--pos-kpx", type=positive_float)
    parser.add_argument("--pos-kpy", type=positive_float)
    parser.add_argument("--pos-kp-theta", type=positive_float)
    parser.add_argument("--pos-v-max", type=positive_float)
    parser.add_argument("--pos-omega-max", type=positive_float)
    parser.add_argument("--pos-v-min", type=positive_float)
    parser.add_argument("--pos-omega-min", type=positive_float)
    parser.add_argument("--pos-a-max", type=positive_float)
    parser.add_argument("--pos-alpha-max", type=positive_float)
    parser.add_argument("--pos-eps", type=positive_float)
    parser.add_argument("--pos-eps-theta-deg", type=positive_float)
    parser.add_argument("--pos-hold-time", type=positive_float)
    parser.add_argument("--pos-timeout", type=positive_float)
    parser.add_argument("--pos-circle-radius", type=positive_float)
    parser.add_argument("--pos-circle-speed", type=positive_float)
    parser.add_argument("--pos-csv-dir", help="thư mục lưu CSV vị trí (mặc định thư mục hiện tại)")
    parser.add_argument("--pos-unsync", action="store_true",
                        help="tắt đồng bộ thời gian x/y/theta khi đi tới mục tiêu (so sánh CŨ)")
    parser.add_argument("--pos-sync-profile", choices=("linear", "trapezoid"),
                        help="biên dạng đồng bộ thời gian (mặc định trapezoid)")
    return parser.parse_args()


def apply_position_args(config, args):
    """Áp các cờ --pos-* vào RobotConfig (chỉ ghi giá trị được cung cấp)."""
    names = (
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
        "pos_csv_dir",
        "pos_sync_profile",
    )
    for name in names:
        value = getattr(args, name, None)
        if value is not None:
            setattr(config, name, value)
    if getattr(args, "pos_unsync", False):
        config.pos_sync = False
    config._validate()


def format_position_metrics(metrics):
    if not metrics:
        return "state=IDLE"
    return (
        "state=%(state)s kind=%(kind)s final_error=%(final_error_m).3f m "
        "final_angle=%(final_error_deg).1f deg time=%(elapsed_s).2f s "
        "overshoot=%(overshoot_pct).1f%% rms_circle=%(rms_circle_error_m).3f m csv=%(csv_path)s"
    ) % metrics + _format_measured_sync(metrics)


def _format_measured_sync(metrics):
    """Thời gian ĐO thực tế từng trục (t95, tset) và độ lệch đồng bộ."""
    keys = ("t95_x", "t95_y", "t95_theta", "dt95_sync", "tset_x", "tset_y", "tset_theta", "dtset_sync")
    if not any(metrics.get(key) is not None for key in keys):
        return ""

    def fmt(key):
        value = metrics.get(key)
        return "-" if value is None else "%.2f" % float(value)

    return " | đo: t95 x=%s y=%s th=%s dt95=%s; tset x=%s y=%s th=%s dtset=%s" % tuple(fmt(k) for k in keys)


def _sync_trial(sync):
    def start(link):
        link.config.pos_sync = bool(sync)
        link.set_odometry_pose(0.0, 0.0, 0.0)
        return link.start_position_goal(0.5, 0.3, math.radians(90.0))

    return start


def _position_suite(sim=False):
    suite = [
        ("đi tới (1, 0, 0°)", lambda link: link.start_position_goal(1.0, 0.0, 0.0)),
        ("đi tới (1, 1, 0°)", lambda link: link.start_position_goal(1.0, 1.0, 0.0)),
        ("đi tới (0, 0, 90°)", lambda link: link.start_position_goal(0.0, 0.0, math.radians(90.0))),
        ("hình vuông 1 m", lambda link: link.start_position_square(1.0)),
        ("đường tròn r=0.5 m", lambda link: link.start_position_circle()),
        ("về HOME (0, 0, 0°)", lambda link: link.start_position_goal(0.0, 0.0, 0.0)),
    ]
    if sim:
        suite.extend(
            [
                (
                    "đồng bộ CŨ: (0,0,0) -> (0.5, 0.3, 90°)",
                    _sync_trial(False),
                ),
                (
                    "đồng bộ THỜI GIAN: (0,0,0) -> (0.5, 0.3, 90°)",
                    _sync_trial(True),
                ),
            ]
        )
    return suite


def _wait_until_stopped(link, timeout=3.0, threshold=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        telemetry = link.snapshot().get("telemetry")
        if telemetry is not None and max(abs(value) for value in telemetry.rpm_actual) < threshold:
            return True
        time.sleep(0.05)
    return False


def _write_drive_csv(csv_dir, slug, samples):
    if not csv_dir:
        return None
    os.makedirs(csv_dir, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = os.path.join(csv_dir, "drive_%s_%s.csv" % (slug, stamp))
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "t_s",
                "rpm1_actual",
                "rpm2_actual",
                "rpm3_actual",
                "rpm4_actual",
                "rpm1_setpoint",
                "rpm2_setpoint",
                "rpm3_setpoint",
                "rpm4_setpoint",
            ]
        )
        for stamp_s, actual, setpoint in samples:
            writer.writerow(
                ["%.3f" % stamp_s]
                + ["%.2f" % value for value in actual]
                + ["%.2f" % value for value in setpoint]
            )
    return path


def _drive_trial(link, targets, label, duration=2.0, csv_dir=None, slug=None):
    link.stop()
    _wait_until_stopped(link)
    link.release_motion_latch()
    link.operator_set_rpm(*targets)
    started = time.monotonic()
    samples = []
    while time.monotonic() - started < duration:
        telemetry = link.snapshot().get("telemetry")
        if telemetry is not None:
            samples.append(
                (
                    time.monotonic() - started,
                    list(telemetry.rpm_actual),
                    list(telemetry.rpm_setpoint),
                )
            )
        time.sleep(0.02)
    link.stop()
    path = _write_drive_csv(csv_dir, slug or "trial", samples) if samples else None
    if not samples:
        print("[SIM] %s: không có telemetry" % label)
        return
    lines = []
    for wheel, target in enumerate(targets):
        magnitude = abs(float(target))
        values = [(t, actual[wheel]) for t, actual, _setpoint in samples]
        rise = None
        if magnitude > 0.0:
            threshold = 0.9 * magnitude
            for stamp, value in values:
                if abs(value) >= threshold:
                    rise = stamp
                    break
        final = [value for stamp, value in values if stamp >= duration - 0.4]
        final_rpm = sum(final) / len(final) if final else 0.0
        peak = max((abs(value) for _stamp, value in values), default=0.0)
        overshoot = 0.0 if magnitude <= 0.0 else max(0.0, (peak - magnitude) / magnitude * 100.0)
        lines.append(
            "B%d đặt %+.0f, rise90 %s, xác lập %+.1f, vọt lố %.1f%%"
            % (
                wheel + 1,
                magnitude,
                ("%.2f s" % rise) if rise is not None else "--",
                final_rpm,
                overshoot,
            )
        )
    print("[SIM] %s" % label)
    for line in lines:
        print("[SIM]   " + line)
    if path:
        print("[SIM]   csv=%s" % path)


def _run_simulation_trials(link, csv_dir=None):
    print("[SIM] Bài bậc tốc độ 0 -> 100/200/300 RPM (tắt ramp mô phỏng)")
    saved_ramp = link.config.sync_ramp_rpm_per_s
    link.config.sync_ramp_rpm_per_s = 1.0e9
    try:
        for target in (100.0, 200.0, 300.0):
            _drive_trial(
                link,
                (target, target, target, target),
                "bậc %.0f RPM" % target,
                csv_dir=csv_dir,
                slug="step_%d" % int(target),
            )
    finally:
        link.config.sync_ramp_rpm_per_s = saved_ramp
    print("[SIM] Bài ramp đồng bộ 0 -> (100, 300, 100, 300) RPM")
    _drive_trial(
        link,
        (100.0, 300.0, 100.0, 300.0),
        "ramp 100/300/100/300",
        csv_dir=csv_dir,
        slug="ramp_sync",
    )


def run_monitor(link, args=None):
    link.stop()
    print("Monitor telemetry. Ctrl+C để thoát.")
    suite = _position_suite(args.sim) if args is not None and args.pos_suite else None
    suite_index = 0
    suite_started = False
    single_started = False
    last_finished = link.position_snapshot()["finished_seq"]
    try:
        while True:
            snapshot = link.snapshot()
            telemetry = snapshot["telemetry"]
            pose = snapshot["pose"]
            position = snapshot.get("position") or link.position_snapshot()
            if position["finished_seq"] != last_finished:
                last_finished = position["finished_seq"]
                link.position.wait_csv(1.0)
                position = link.position_snapshot()
                print("[VỊ TRÍ] " + format_position_metrics(position["metrics"]))
                if suite is not None:
                    suite_started = False

            if suite is not None:
                if not suite_started and suite_index < len(suite):
                    name, start = suite[suite_index]
                    if link.release_motion_latch() and start(link):
                        print("[VỊ TRÍ] Bắt đầu: %s" % name)
                        suite_started = True
                        suite_index += 1
                elif suite_index >= len(suite) and not suite_started:
                    print("[VỊ TRÍ] Đã chạy xong tất cả kịch bản.")
                    if args is not None and args.sim:
                        _run_simulation_trials(
                            link,
                            args.pos_csv_dir if args is not None else None,
                        )
                    return
            elif args is not None and not single_started:
                started = False
                link.release_motion_latch()
                if args.pos_goal is not None:
                    started = link.start_position_goal(
                        args.pos_goal[0],
                        args.pos_goal[1],
                        math.radians(args.pos_goal[2]),
                        args.pos_relative,
                    )
                elif args.pos_shape == "square":
                    started = link.start_position_square()
                elif args.pos_shape == "circle":
                    started = link.start_position_circle()
                if started:
                    single_started = True

            if telemetry is None:
                print("chưa có telemetry, connected=%s error=%s" % (snapshot["connected"], snapshot["error"]))
            else:
                age_ms = (snapshot["age_s"] or 0.0) * 1000.0
                print(
                    "t=%dms rpm=%s pose=(%.3f, %.3f, %.1fdeg) pos=%s age=%.0fms"
                    % (
                        telemetry.t_ms,
                        ["%.1f" % value for value in telemetry.rpm_actual],
                        pose.x,
                        pose.y,
                        math.degrees(pose.theta),
                        position["state"],
                        age_ms,
                    )
                )
            time.sleep(0.1 if suite is not None or single_started else 0.2)
    except KeyboardInterrupt:
        pass


def _perform_sign_check(link, wheel, duration, duty):
    link.stop()
    deadline = time.monotonic() + 5.0
    while not link.telemetry_fresh() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not link.telemetry_fresh():
        print("Kiểm tra dấu: chưa có telemetry")
        return None
    link.release_motion_latch()
    if not link.operator_set_manual(wheel, duty):
        link.stop()
        print("Kiểm tra dấu: không gửi được lệnh PWM")
        return None
    print("Kiểm tra dấu B%d: duty %.3f trong %.1f s..." % (wheel, duty, duration))
    samples = []
    started = time.monotonic()
    while time.monotonic() - started < duration:
        telemetry = link.snapshot().get("telemetry")
        if telemetry is not None:
            samples.append(telemetry.rpm_actual[wheel - 1])
        time.sleep(0.05)
    link.stop()
    return samples


def _ask_same_direction(wheel, result):
    prompt = (
        "B%d: RPM trung bình %.2f. Bánh quay CÙNG chiều lệnh? (c/k): "
        % (wheel, result["mean_rpm"])
    )
    while True:
        try:
            answer = input(prompt).strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return None
        if answer in ("c", "co", "có", "y", "yes"):
            return True
        if answer in ("k", "khong", "không", "n", "no"):
            return False
        print("Nhập 'c' (có) hoặc 'k' (không).")


def run_sign_check(link, wheel, duration=SIGN_CHECK_DURATION_S, duty=SIGN_CHECK_DUTY):
    samples = _perform_sign_check(link, wheel, duration, duty)
    if samples is None:
        return 2
    result = classify_sign_check(
        wheel,
        duty,
        samples,
        _ask_same_direction(wheel, summarize_sign_check(wheel, duty, samples)),
    )
    print(describe_classified_sign_check(result))
    motor_mask, encoder_mask = read_sign_check_masks()
    proposal = propose_sign_check_masks([result], motor_mask, encoder_mask)
    print("ĐỀ XUẤT MASK:")
    print(describe_proposal_sign_check(proposal))
    return 0 if result["ok"] else 1


def run_sign_check_all(link, duration=SIGN_CHECK_DURATION_S, duty=SIGN_CHECK_DUTY):
    results = []
    for wheel in (1, 2, 3, 4):
        samples = _perform_sign_check(link, wheel, duration, duty)
        if samples is None:
            return 2
        result = classify_sign_check(
            wheel,
            duty,
            samples,
            _ask_same_direction(wheel, summarize_sign_check(wheel, duty, samples)),
        )
        print(describe_classified_sign_check(result))
        results.append(result)
    motor_mask, encoder_mask = read_sign_check_masks()
    proposal = propose_sign_check_masks(results, motor_mask, encoder_mask)
    print("ĐỀ XUẤT MASK:")
    print(describe_proposal_sign_check(proposal))
    return 0 if all(result["ok"] for result in results) else 1


def main():
    args = parse_args()
    transport = "sim" if args.sim else "serial"

    config = RobotConfig(
        wheel_radius_m=args.wheel_radius,
        wheelbase_m=args.wheelbase,
        track_width_m=args.track,
        max_wheel_rpm=args.max_rpm,
        vy_inverted=args.invert_vy,
        omega_inverted=args.invert_omega,
        serial_port=args.port,
        baudrate=args.baud,
        transport=transport,
    )
    apply_position_args(config, args)
    if args.pos_suite or args.pos_goal is not None or args.pos_shape is not None:
        args.monitor = True
    if args.sign_check is not None or args.sign_check_all:
        args.monitor = True

    if args.sim:
        config.telemetry_timeout_s = max(config.telemetry_timeout_s, 2.0)
        link = SimulatedLink(config)
    else:
        link = SerialLink(config)

    link.start()
    try:
        if args.init_pose is not None:
            link.set_odometry_pose(
                args.init_pose[0],
                args.init_pose[1],
                math.radians(args.init_pose[2]),
            )
        if args.sign_check_all:
            raise SystemExit(run_sign_check_all(link))
        if args.sign_check is not None:
            raise SystemExit(run_sign_check(link, args.sign_check))
        if args.monitor:
            run_monitor(link, args)
        else:
            RobotGUI(
                link,
                config,
                simulated=args.sim,
                theme=args.theme,
                onboarding=not args.no_onboarding,
            ).run()
    finally:
        link.stop()
        link.close()


if __name__ == "__main__":
    main()
