"""Test hàng đợi lệnh và chế độ của RobotLink."""

import math
import socket
import threading
import time

from robot_host.config import RobotConfig
from robot_host.kinematics import inverse_kinematics
from robot_host.link import PENDING_LINE_LIMIT, RobotLink
from robot_host.protocol import Telemetry, format_rpm
from robot_host.serial_link import SerialLink



def make_link():
    link = RobotLink(RobotConfig())
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    return link


def test_default_command_is_stop_until_operator_moves():
    link = make_link()
    kind, line = link._peek_command()
    assert kind == "stop"
    assert line == "STOP\n"


def test_set_velocity_sends_host_kinematics_rpm():
    link = make_link()
    link.operator_set_velocity(0.2, -0.1, 0.5)
    expected = format_rpm(inverse_kinematics(0.2, -0.1, 0.5, link.config))
    assert link._peek_command() == ("periodic", expected)


def test_stop_has_priority_and_commit_clears_it():
    link = make_link()
    link.set_pid(2, 0.1, 0.2, 0.3)
    link.stop()

    kind, line = link._peek_command()
    assert (kind, line) == ("stop", "STOP\n")

    link._commit_command(kind, expected_line=line)
    kind, line = link._peek_command()
    assert kind == "line"
    assert line == "P,2,0.100000,0.200000,0.300000\n"


def test_cancel_position_sends_stop_immediately_and_aborts():
    link = make_link()
    stops = []
    link._send_stop_now = lambda: stops.append(True) or True
    link.position.begin_goal(link.odometry.pose.copy(), 1.0, 0.0, 0.0)

    assert link.cancel_position() is True

    assert link.position.active is False
    assert stops == [True]


def test_set_odometry_pose_updates_pose_without_resetting_distance():
    link = make_link()
    link.odometry.total_distance_m = 3.5

    link.set_odometry_pose(1.0, -2.0, 0.5)

    assert link.odometry.pose.x == 1.0
    assert link.odometry.pose.y == -2.0
    assert link.odometry.pose.theta == 0.5
    assert link.odometry.total_distance_m == 3.5


def test_non_finite_commands_and_pose_are_rejected():
    link = make_link()
    nan = float("nan")
    inf = float("inf")
    assert link.operator_set_velocity(nan, 0.0, 0.0) is False
    assert link.operator_set_rpm(0.0, inf, 0.0, 0.0) is False
    assert link.operator_set_manual(1, nan) is False
    assert link.set_pid(1, nan, 0.0, 0.0) is False
    assert link.set_deadzone(1, inf) is False
    assert link.set_odometry_pose(nan, 0.0, 0.0) is False
    assert link.odometry.pose.x == 0.0
    assert link._target_velocity == (0.0, 0.0, 0.0)
    assert link._target_rpm == (0.0, 0.0, 0.0, 0.0)
    link.release_motion_latch()
    assert link.start_position_goal(nan, 0.0, 0.0) is False
    assert not link.position.active


def test_odometry_ignores_non_finite_telemetry():
    link = make_link()
    before = link.odometry.pose.copy()
    link._update_telemetry(
        Telemetry(1000, [float("nan"), 1.0, 2.0, 3.0], [0.0, 0.0, 0.0, 0.0])
    )
    assert link.odometry.pose.x == before.x
    assert link.odometry.pose.y == before.y
    assert math.isfinite(link.odometry.pose.theta)


def test_reset_odometry_cancels_position_and_sends_stop():
    link = make_link()
    stops = []
    link._send_stop_now = lambda: stops.append(True) or True
    link.position.begin_goal(link.odometry.pose.copy(), 1.0, 0.0, 0.0)

    link.reset_odometry()

    assert link.position.active is False
    assert stops == [True]
    assert link.odometry.pose.x == 0.0
    assert link.odometry.pose.y == 0.0
    assert link.odometry.pose.theta == 0.0


def test_reset_fault_sends_stop_before_frst():
    link = make_link()
    link.set_pid(1, 0.1, 0.2, 0.3)
    link.reset_fault()

    kind, line = link._peek_command()
    assert (kind, line) == ("stop", "STOP\n")
    link._commit_command(kind, expected_line=line)

    kind, line = link._peek_command()
    assert (kind, line) == ("reset_fault", "FRST\n")
    link._commit_command(kind, expected_line=line)

    kind, line = link._peek_command()
    assert kind == "line"


def test_reset_fault_clears_targets_and_does_not_replay_old_velocity():
    link = make_link()
    link.operator_set_velocity(0.3, -0.2, 0.4)
    old_rpm = format_rpm(inverse_kinematics(0.3, -0.2, 0.4, link.config))
    assert old_rpm != "R,0.00,0.00,0.00,0.00\n"
    assert link._peek_command() == ("periodic", old_rpm)
    assert link._handle_incoming_line("F,1,5\n") is True

    link.reset_fault()

    snapshot = link.snapshot()
    assert snapshot["mode"] == "velocity"
    assert snapshot["target_velocity"] == (0.0, 0.0, 0.0)
    assert snapshot["target_rpm"] == (0.0, 0.0, 0.0, 0.0)
    assert snapshot["manual"] == (1, 0.0)

    emitted = []
    for _ in range(4):
        kind, line = link._peek_command()
        emitted.append(line)
        link._commit_command(kind, expected_line=line)

    assert emitted[0] == "STOP\n"
    assert emitted[1] == "FRST\n"
    assert old_rpm not in emitted
    assert all(line == "STOP\n" for line in emitted[2:])

    assert link.operator_set_velocity(0.2, 0.0, 0.0) is True
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.2, 0.0, 0.0, link.config)),
    )




def test_incoming_fault_lines_update_snapshot():
    link = make_link()
    assert link._handle_incoming_line("F,1,5\n") is True
    snapshot = link.snapshot()
    assert snapshot["fault_code"] == 1
    assert snapshot["fault_mask"] == 5

    assert link._handle_incoming_line("F,0,0\n") is True
    snapshot = link.snapshot()
    assert snapshot["fault_code"] == 0
    assert snapshot["reset_ok"] is True

    assert link._handle_incoming_line("FRST,ERR,UNSAFE\n") is True
    snapshot = link.snapshot()
    assert snapshot["reset_ok"] is False
    assert snapshot["reset_error"] == "UNSAFE"

    assert link._handle_incoming_line("T,1,0,0,0,0,0,0,0,0\n") is False


def test_ping_has_priority_over_tuning_lines():
    link = make_link()
    link.set_deadzone(1, 0.05)
    link.ping()

    kind, line = link._peek_command()
    assert (kind, line) == ("ping", "PING\n")
    link._commit_command(kind, expected_line=line)

    kind, line = link._peek_command()
    assert (kind, line) == ("line", "D,1,0.0500\n")


def test_mismatched_commit_keeps_line_queued():
    link = make_link()
    link.set_pid(1, 0.1, 0.2, 0.3)
    kind, line = link._peek_command()
    link._commit_command(kind, expected_line="P,1,9,9,9\n")
    assert link._peek_command() == (kind, line)


def test_rpm_and_manual_modes_repeat_periodically():
    link = make_link()
    link.operator_set_rpm(1.0, 2.0, 3.5, -4.0)
    assert link._peek_command() == ("periodic", "R,1.00,2.00,3.50,-4.00\n")

    link.operator_set_manual(3, 0.25)
    assert link._peek_command() == ("periodic", "M,3,0.2500\n")


def test_velocity_after_manual_switches_mode():
    link = make_link()
    link.operator_set_manual(1, 0.5)
    link.operator_set_velocity(0.0, 0.0, 0.0)
    assert link._peek_command() == ("periodic", "R,0.00,0.00,0.00,0.00\n")


def test_command_rate_default_is_50_hz():
    config = RobotConfig()
    assert config.command_rate_hz == 50.0
    assert config.command_period_s == 0.02


def test_telemetry_freshness():
    link = RobotLink(RobotConfig())
    assert link.telemetry_fresh() is False
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    assert link.telemetry_fresh() is True


def test_no_motion_command_is_queued_before_or_at_first_telemetry():
    link = RobotLink(RobotConfig())
    link.operator_set_velocity(1.0, 0.0, 0.0)
    assert link.telemetry_fresh() is False
    assert link._peek_command() == ("stop", "STOP\n")

    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    assert link._peek_command() == ("stop", "STOP\n")

    link.operator_set_velocity(0.5, 0.0, 0.0)
    assert link._peek_command() == (
        "periodic",
        format_rpm(inverse_kinematics(0.5, 0.0, 0.0, link.config)),
    )


def test_stale_telemetry_blocks_tuning_lines_until_telemetry_returns():
    link = RobotLink(RobotConfig())
    link.set_pid(1, 0.1, 0.2, 0.3)
    assert link._peek_command() == ("stop", "STOP\n")

    link._update_telemetry(Telemetry(2, [0, 0, 0, 0], [0, 0, 0, 0]))
    assert link._peek_command() == ("line", "P,1,0.100000,0.200000,0.300000\n")








def test_pending_lines_are_bounded_and_clearable():
    link = RobotLink(RobotConfig(transport="sim"))
    for index in range(PENDING_LINE_LIMIT + 10):
        link._pending_lines.append("X,%d" % index)

    assert len(link._pending_lines) == PENDING_LINE_LIMIT
    assert link._pending_lines[0] == "X,10"

    link.clear_session_commands()

    assert len(link._pending_lines) == 0


def test_link_records_overflow_event():
    link = RobotLink(RobotConfig(transport="sim"))

    assert link._handle_incoming_line("O,12,3\n") is True
    snapshot = link.snapshot()

    assert snapshot["rx_dropped"] == 12
    assert snapshot["line_overflow"] == 3


def test_serial_stop_does_not_wait_for_blocked_write(monkeypatch):
    class _BlockingSerial(object):
        def __init__(self):
            self.write_started = threading.Event()
            self.release_write = threading.Event()

        def write(self, data):
            self.write_started.set()
            assert self.release_write.wait(2.0)
            return len(data)

        def flush(self):
            return None

    serial_port = _BlockingSerial()
    link = SerialLink(RobotConfig(serial_port="test"))
    link._serial = serial_port
    started = time.monotonic()

    assert link._send_stop_now() is True
    assert time.monotonic() - started < 0.2
    assert link._stop_now_event.is_set() or link._stop_flush_thread is not None
    assert serial_port.write_started.wait(1.0)

    serial_port.release_write.set()
    deadline = time.monotonic() + 1.0
    while link._stop_flush_thread is not None and link._stop_flush_thread.is_alive() and time.monotonic() < deadline:
        time.sleep(0.01)
    link._stop_event.set()
    link._serial = None

