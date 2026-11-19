#!/usr/bin/env python3
"""Entry point cho chương trình host:
- parse_args: parse command line arguments
- main: khởi động link (serial/tcp/sim) và GUI hoặc monitor"""
import argparse
import math
import time

from robot_host.config import RobotConfig
from robot_host.discovery import discover
from robot_host.gui import RobotGUI
from robot_host.serial_link import SerialLink
from robot_host.sim_link import SimulatedLink
from robot_host.tcp_link import TcpLink


def positive_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise SystemExit("Giá trị số không hợp lệ: %r" % value)
    if not math.isfinite(number) or number <= 0.0:
        raise SystemExit("Giá trị phải là số dương hữu hạn: %r" % value)
    return number


def parse_args():
    parser = argparse.ArgumentParser(description="Điều khiển robot Mecanum qua USB-UART hoặc WiFi")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="cổng serial (mặc định /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--tcp",
        nargs="?",
        const="172.20.10.10:8080",
        metavar="HOST[:PORT]",
        help="kết nối TCP tới ESP8266 cầu nối UART-WiFi (mặc định 172.20.10.10:8080)",
    )
    parser.add_argument(
        "--discover",
        action="store_true",
        help="dò ESP8266 qua UDP broadcast thay vì dùng IP cố định",
    )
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
    return parser.parse_args()


def run_monitor(link):
    link.set_velocity(0.0, 0.0, 0.0)
    print("Monitor telemetry. Ctrl+C để thoát.")
    try:
        while True:
            snapshot = link.snapshot()
            telemetry = snapshot["telemetry"]
            pose = snapshot["pose"]
            if telemetry is None:
                print("chưa có telemetry, connected=%s error=%s" % (snapshot["connected"], snapshot["error"]))
            else:
                age_ms = (snapshot["age_s"] or 0.0) * 1000.0
                print(
                    "t=%dms rpm=%s pose=(%.3f, %.3f, %.1fdeg) age=%.0fms"
                    % (
                        telemetry.t_ms,
                        ["%.1f" % value for value in telemetry.rpm_actual],
                        pose.x,
                        pose.y,
                        math.degrees(pose.theta),
                        age_ms,
                    )
                )
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass


def parse_tcp_endpoint(value):
    host = value
    port = 8080
    if ":" in value:
        host, raw_port = value.rsplit(":", 1)
        try:
            port = int(raw_port)
        except (TypeError, ValueError):
            raise SystemExit("Cổng TCP không hợp lệ: %r" % raw_port)
        if port < 1 or port > 65535:
            raise SystemExit("Cổng TCP phải nằm trong [1, 65535]: %d" % port)
    if not host:
        raise SystemExit("Địa chỉ host TCP không được để trống")
    return host, port


def main():
    args = parse_args()
    tcp_host = "172.20.10.10"
    tcp_port = 8080
    transport = "serial"

    if args.tcp:
        tcp_host, tcp_port = parse_tcp_endpoint(args.tcp)
        transport = "tcp"
    if args.discover or tcp_host.lower() == "discover":
        endpoint = discover()
        if endpoint is None:
            raise SystemExit(
                "Không tìm thấy ESP8266. Kiểm tra laptop đã nối đúng hotspot "
                "và ESP đã cấp nguồn (hoặc dùng --tcp IP:PORT)."
            )
        tcp_host, tcp_port = endpoint
        transport = "tcp"
        print("Tìm thấy ESP8266 tại %s:%d" % (tcp_host, tcp_port))
    if args.sim:
        transport = "sim"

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
        tcp_host=tcp_host,
        tcp_port=tcp_port,
    )

    if args.sim:
        link = SimulatedLink(config)
    elif transport == "tcp":
        link = TcpLink(config)
    else:
        link = SerialLink(config)

    link.start()
    try:
        if args.monitor:
            run_monitor(link)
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
