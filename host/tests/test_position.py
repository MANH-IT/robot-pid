"""Unit tests cho vòng điều khiển vị trí trên host."""

import math
from types import SimpleNamespace

import pytest

from robot_host.config import RobotConfig
from robot_host.gui import RobotGUI
from robot_host.kinematics import forward_kinematics, inverse_kinematics
from robot_host.link import SAFETY_NORMAL, RobotLink
from robot_host.odometry import Pose
from robot_host.position import (
    POSITION_SAMPLE_LIMIT,
    SlewLimiter,
    _SyncTrajectory,
    _make_sync_plan,
    apply_minimum_speed,
    limit_velocity,
    rotate_error,
    wrap_angle,
    PositionController,
)
from robot_host.protocol import Telemetry
from robot_host.sim_link import SimulatedLink


def _config(tmp_path=None, **overrides):
    config = RobotConfig()
    config.pos_sync = False
    config.pos_csv_dir = str(tmp_path) if tmp_path is not None else ""
    for name, value in overrides.items():
        setattr(config, name, value)
    return config


def test_wrap_angle_maps_to_open_negative_closed_positive_pi():
    assert wrap_angle(0.0) == pytest.approx(0.0)
    assert wrap_angle(math.pi) == pytest.approx(math.pi)
    assert wrap_angle(-math.pi) == pytest.approx(math.pi)
    assert wrap_angle(3.0 * math.pi) == pytest.approx(math.pi)
    assert wrap_angle(1.5 * math.pi) == pytest.approx(-0.5 * math.pi)


def test_rotate_error_into_robot_frame():
    ex_r, ey_r = rotate_error(1.0, 0.0, math.pi / 2.0)
    assert ex_r == pytest.approx(0.0)
    assert ey_r == pytest.approx(-1.0)

    ex_r, ey_r = rotate_error(0.0, 1.0, math.pi / 2.0)
    assert ex_r == pytest.approx(1.0)
    assert ey_r == pytest.approx(0.0)


def test_limit_velocity_keeps_direction_and_respects_limits():
    vx, vy, omega = limit_velocity(3.0, 4.0, 2.0, 1.0, 0.5)
    assert math.hypot(vx, vy) == pytest.approx(1.0)
    assert vx / vy == pytest.approx(3.0 / 4.0)
    assert omega == pytest.approx(0.5)


def test_minimum_speed_keeps_direction_and_only_lifts_small_nonzero_values():
    vx, vy = apply_minimum_speed(0.006, 0.008, 0.05)
    assert math.hypot(vx, vy) == pytest.approx(0.05)
    assert vx / vy == pytest.approx(0.006 / 0.008)
    assert apply_minimum_speed(0.0, 0.0, 0.05) == (0.0, 0.0)
    assert apply_minimum_speed(0.2, 0.0, 0.05) == (0.2, 0.0)


def test_slew_limiter_limits_linear_and_angular_delta():
    limiter = SlewLimiter()
    vx, vy, omega = limiter.limit(1.0, 0.0, 1.0, 0.1, 0.5, 1.0)
    assert vx == pytest.approx(0.05)
    assert vy == pytest.approx(0.0)
    assert omega == pytest.approx(0.1)

    vx, _vy, _omega = limiter.limit(1.0, 0.0, 1.0, 0.1, 0.5, 1.0)
    assert vx == pytest.approx(0.1)


def test_position_goal_reached_after_hold_time(tmp_path):
    config = _config(
        tmp_path,
        pos_eps=0.01,
        pos_eps_theta_deg=2.0,
        pos_hold_time=0.03,
        pos_timeout=5.0,
    )
    controller = PositionController(config)
    controller.begin_goal(Pose(), 0.5, 0.0, 0.0)

    first = controller.update(Pose(0.45, 0.0, 0.0), 100, [0, 0, 0, 0], 0.02)
    assert first["state"] == "RUNNING"
    assert first["vx"] > 0.0

    import time

    controller.update(Pose(0.5, 0.0, 0.0), 110, [0, 0, 0, 0], 0.02)
    time.sleep(0.05)
    final = controller.update(Pose(0.5, 0.0, 0.0), 120, [0, 0, 0, 0], 0.02)
    assert final["state"] == "REACHED"
    assert final["vx"] == 0.0
    assert final["vy"] == 0.0
    assert final["omega"] == 0.0
    assert controller.metrics["final_error_m"] == pytest.approx(0.0)
    assert controller.metrics["elapsed_s"] > 0.0


def test_position_goal_timeout_stops_robot(tmp_path):
    config = _config(tmp_path, pos_timeout=0.01, pos_hold_time=0.0)
    controller = PositionController(config)
    controller.begin_goal(Pose(), 1.0, 0.0, 0.0)

    import time

    time.sleep(0.03)
    final = controller.update(Pose(), 100, [0, 0, 0, 0], 0.02)
    assert final["state"] == "TIMEOUT"
    assert (final["vx"], final["vy"], final["omega"]) == (0.0, 0.0, 0.0)


def test_position_csv_has_required_columns(tmp_path):
    config = _config(tmp_path, pos_hold_time=0.0, pos_timeout=5.0)
    controller = PositionController(config)
    controller.begin_goal(Pose(), 0.2, 0.0, 0.0)
    controller.update(Pose(0.2, 0.0, 0.0), 250, [1, 2, 3, 4], 0.02)

    path = controller.csv_path
    assert path is not None
    with open(path, "r", encoding="utf-8") as handle:
        header = handle.readline().strip().split(",")
    assert header == [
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


def _fresh_link(tmp_path):
    config = _config(tmp_path, pos_hold_time=0.3)
    link = RobotLink(config)
    link._update_telemetry(Telemetry(1, [0, 0, 0, 0], [0, 0, 0, 0]))
    link._motion_latch_active = False
    link._safety_state = SAFETY_NORMAL
    return link


def test_link_position_command_uses_existing_velocity_mode(tmp_path):
    link = _fresh_link(tmp_path)
    link.odometry.pose = Pose(0.0, 0.0, 0.0)

    assert link.start_position_goal(1.0, 0.0, 0.0) is True
    link._update_telemetry(Telemetry(2, [0, 0, 0, 0], [0, 0, 0, 0]))

    snapshot = link.snapshot()
    assert snapshot["mode"] == "velocity"
    assert snapshot["target_velocity"][0] > 0.0
    assert snapshot["position"]["state"] == "RUNNING"


def test_manual_command_aborts_position(tmp_path):
    link = _fresh_link(tmp_path)
    assert link.start_position_goal(1.0, 0.0, 0.0) is True
    assert link.operator_set_rpm(10.0, 0.0, 0.0, 0.0) is True
    assert link.snapshot()["position"]["state"] == "ABORTED"
    assert link.snapshot()["mode"] == "rpm"


def test_stop_aborts_position(tmp_path):
    link = _fresh_link(tmp_path)
    assert link.start_position_goal(1.0, 0.0, 0.0) is True
    link.stop()
    assert link.snapshot()["position"]["state"] == "ABORTED"


def test_stale_telemetry_aborts_position(tmp_path):
    import time

    link = _fresh_link(tmp_path)
    assert link.start_position_goal(1.0, 0.0, 0.0) is True
    with link._lock:
        link._telemetry_monotonic = time.monotonic() - 10.0
    link._peek_command()
    assert link.snapshot()["position"]["state"] == "ABORTED"


def test_simulated_link_reaches_world_goal(tmp_path):
    config = _config(tmp_path, pos_hold_time=0.0, pos_timeout=20.0)
    link = SimulatedLink(config, noise_rpm=0.0)
    link._update_telemetry(Telemetry(0, [0, 0, 0, 0], [0, 0, 0, 0]))
    link._motion_latch_active = False
    link._safety_state = SAFETY_NORMAL

    assert link.start_position_goal(1.0, 0.0, 0.0) is True
    for index in range(1, 600):
        targets = link._target_rpms()
        link._update_telemetry(Telemetry(index * 20, targets, targets))
        if link.position_snapshot()["state"] != "RUNNING":
            break

    state = link.position_snapshot()
    assert state["state"] == "REACHED"
    assert math.hypot(link.odometry.pose.x - 1.0, link.odometry.pose.y) < 0.02
    link.close()


class _Var(object):
    def __init__(self, value):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


def _gui_for_position(tmp_path):
    config = _config(tmp_path)
    calls = []
    logs = []
    link = SimpleNamespace(
        start_position_goal=lambda *args: calls.append(("goal", args)) or True,
        cancel_position=lambda: calls.append(("cancel", ())),
        start_position_square=lambda: calls.append(("square", ())) or True,
        start_position_circle=lambda: calls.append(("circle", ())) or True,
        position_snapshot=lambda: {"position": {}},
    )
    gui = SimpleNamespace(
        config=config,
        link=link,
        calls=calls,
        logs=logs,
        pos_x_var=_Var(1.0),
        pos_y_var=_Var(2.0),
        pos_theta_var=_Var(30.0),
        pos_relative_var=_Var(True),
        pos_kpx_var=_Var(3.0),
        pos_kpy_var=_Var(3.5),
        pos_kp_theta_var=_Var(4.0),
        pos_v_max_var=_Var(0.5),
        pos_omega_max_var=_Var(1.2),
        pos_eps_var=_Var(0.02),
        pos_eps_theta_var=_Var(3.0),
        pos_status_var=_Var(""),
        pos_error_var=_Var(""),
        pos_time_var=_Var(""),
        pos_metrics_var=_Var(""),
        _log=lambda message, level="info": logs.append((message, level)),
    )
    for name in (
        "_position_number",
        "_position_go",
        "_position_cancel",
        "_position_square",
        "_position_circle",
        "_apply_position_params",
        "_update_position_panel",
        "_log_position_metrics",
    ):
        setattr(gui, name, RobotGUI.__dict__[name].__get__(gui, RobotGUI))
    return gui, config, calls, logs


def test_gui_position_actions_and_parameters(tmp_path):
    gui, config, calls, logs = _gui_for_position(tmp_path)

    RobotGUI._position_go(gui)
    RobotGUI._position_square(gui)
    RobotGUI._position_circle(gui)
    RobotGUI._position_cancel(gui)
    RobotGUI._apply_position_params(gui)

    assert calls == [
        ("goal", (1.0, 2.0, math.radians(30.0), True)),
        ("square", ()),
        ("circle", ()),
        ("cancel", ()),
    ]
    assert config.pos_kpx == 3.0
    assert config.pos_kpy == 3.5
    assert config.pos_kp_theta == 4.0
    assert config.pos_v_max == 0.5
    assert config.pos_eps == 0.02
    assert config.pos_eps_theta_deg == 3.0
    assert any("đã áp dụng" in message for message, _ in logs)


def test_gui_position_theta_degrees_is_converted_to_radians(tmp_path):
    gui, _, calls, _ = _gui_for_position(tmp_path)
    gui.pos_theta_var.set(90.0)

    RobotGUI._position_go(gui)

    assert calls[0][0] == "goal"
    assert calls[0][1][2] == pytest.approx(math.pi / 2.0)


def test_gui_position_buttons_release_motion_latch_first(tmp_path):
    events = []
    link = SimpleNamespace(
        release_motion_latch=lambda: events.append("release") or True,
        start_position_goal=lambda *args: events.append(("goal", args)) or True,
        start_position_square=lambda: events.append("square") or True,
        start_position_circle=lambda: events.append("circle") or True,
        position_snapshot=lambda: {"position": {}},
    )
    gui = SimpleNamespace(
        config=SimpleNamespace(pos_circle_radius=0.5),
        link=link,
        pos_x_var=_Var(1.0),
        pos_y_var=_Var(0.0),
        pos_theta_var=_Var(90.0),
        pos_relative_var=_Var(False),
        _log=lambda *args, **kwargs: None,
    )
    for name in ("_position_number", "_position_go", "_position_square", "_position_circle", "_update_position_panel"):
        setattr(gui, name, RobotGUI.__dict__[name].__get__(gui, RobotGUI))

    RobotGUI._position_go(gui)
    RobotGUI._position_square(gui)
    RobotGUI._position_circle(gui)

    assert events[0] == "release"
    assert events[1][0] == "goal"
    assert events[2:] == ["release", "square", "release", "circle"]


def test_gui_logs_position_metrics(tmp_path):
    gui, _, _, logs = _gui_for_position(tmp_path)
    metrics = {
        "state": "REACHED",
        "final_error_m": 0.012,
        "final_error_deg": 1.5,
        "elapsed_s": 2.25,
        "overshoot_pct": 4.0,
        "rms_circle_error_m": 0.0,
        "csv_path": "/tmp/pos.csv",
    }

    RobotGUI._log_position_metrics(gui, metrics)

    assert logs[0][1] == "success"
    assert "CSV /tmp/pos.csv" in logs[0][0]
    assert "/tmp/pos.csv" in gui.pos_metrics_var.get()


def test_slew_limiter_caps_non_positive_and_huge_dt():
    limiter = SlewLimiter()
    limiter.reset((0.25, 0.0, 0.1))

    assert limiter.limit(1.0, 0.0, 1.0, 0.0, 0.5, 1.0) == (0.25, 0.0, 0.1)
    assert limiter.limit(1.0, 0.0, 1.0, -1.0, 0.5, 1.0) == (0.25, 0.0, 0.1)

    vx, _vy, omega = limiter.limit(1.0, 0.0, 1.0, 10.0, 0.5, 1.0)
    assert vx == pytest.approx(0.25 + 0.5 * 0.1)
    assert omega == pytest.approx(0.1 + 1.0 * 0.1)


def test_inverted_axis_flags_keep_closed_loop_consistent(tmp_path):
    config = _config(
        tmp_path,
        vy_inverted=True,
        omega_inverted=True,
        pos_a_max=100.0,
        pos_alpha_max=100.0,
    )
    controller = PositionController(config)
    pose = Pose(0.0, 0.0, 0.0)
    controller.begin_goal(pose, 0.2, 0.1, math.radians(10.0))
    result = controller.update(pose, 0, [0, 0, 0, 0], 0.02)

    rpms = inverse_kinematics(result["vx"], result["vy"], result["omega"], config)
    feedback = forward_kinematics(rpms, config)
    assert feedback == pytest.approx((result["vx"], result["vy"], result["omega"]))


def test_failed_start_after_abort_sends_stop(tmp_path):
    link = _fresh_link(tmp_path)
    assert link.start_position_goal(1.0, 0.0, 0.0) is True

    with link._lock:
        link._motion_latch_active = True

    assert link.start_position_goal(2.0, 0.0, 0.0) is False
    snapshot = link.snapshot()
    assert snapshot["position"]["state"] == "ABORTED"
    assert snapshot["target_velocity"] == (0.0, 0.0, 0.0)
    assert link._pending_stop is True


def test_release_motion_latch_allows_position_suite_after_stop(tmp_path):
    link = _fresh_link(tmp_path)
    link.stop()
    assert link._motion_latch_active is True
    assert link.start_position_goal(1.0, 0.0, 0.0) is False

    assert link.release_motion_latch() is True
    assert link._motion_latch_active is False
    assert link.start_position_goal(1.0, 0.0, 0.0) is True


def test_manual_velocity_aborts_position(tmp_path):
    link = _fresh_link(tmp_path)
    assert link.start_position_goal(1.0, 0.0, 0.0) is True

    assert link.operator_set_velocity(0.2, 0.0, 0.0) is True
    snapshot = link.snapshot()
    assert snapshot["position"]["state"] == "ABORTED"
    assert snapshot["mode"] == "velocity"
    assert snapshot["target_velocity"] == (0.2, 0.0, 0.0)


def test_disconnect_then_stale_aborts_position(tmp_path):
    import time

    link = _fresh_link(tmp_path)
    assert link.start_position_goal(1.0, 0.0, 0.0) is True
    link._set_connected(False, "socket closed")
    with link._lock:
        link._telemetry_monotonic = time.monotonic() - 10.0

    link._peek_command()
    snapshot = link.snapshot()
    assert snapshot["position"]["state"] == "ABORTED"
    assert snapshot["connected"] is False
    assert snapshot["target_velocity"] == (0.0, 0.0, 0.0)


def test_focus_out_aborts_position_hold(tmp_path):
    stops = []
    logs = []
    link = SimpleNamespace(
        snapshot=lambda: {
            "mode": "velocity",
            "target_velocity": (0.0, 0.0, 0.0),
            "position": {"active": True},
        },
        stop=lambda: stops.append(True),
    )
    gui = SimpleNamespace(
        directions=set(),
        _pulse_stop=lambda **kwargs: None,
        _log=lambda message, level: logs.append((message, level)),
        link=link,
    )
    for name in ("_block_held_directions", "_software_stop"):
        setattr(gui, name, RobotGUI.__dict__[name].__get__(gui, RobotGUI))

    RobotGUI._on_focus_out(gui, object())

    assert stops == [True]


def test_position_rejects_non_finite_goals():
    controller = PositionController(_config())
    assert controller.begin_goal(Pose(), float("nan"), 0.0) is False
    assert controller.begin_line(Pose(), 1.0, float("inf"), 0.0) is False
    assert controller.begin_square(Pose(), float("nan")) is False
    assert controller.begin_circle(Pose(), radius=float("inf")) is False
    assert not controller.active


def test_position_update_rejects_non_finite_pose_and_samples():
    controller = PositionController(_config())
    controller.begin_goal(Pose(), 1.0, 0.0, 0.0)

    invalid = controller.update(
        Pose(float("nan"), 0.0, 0.0), 100, [0.0, 0.0, 0.0, 0.0], 0.02
    )
    assert invalid["vx"] == 0.0
    assert invalid["sample"] is None
    assert len(controller.samples) == 0

    result = controller.update(
        Pose(0.5, 0.0, 0.0),
        110,
        [float("nan"), float("inf"), float("-inf"), float("nan")],
        0.02,
    )
    assert result["state"] == "RUNNING"
    assert math.isfinite(result["vx"])
    sample = result["sample"]
    for name in ("rpm1_actual", "rpm2_actual", "rpm3_actual", "rpm4_actual"):
        assert sample[name] == 0.0


def test_position_samples_are_bounded():
    controller = PositionController(_config())
    for index in range(POSITION_SAMPLE_LIMIT + 5):
        controller.samples.append({"index": index})

    assert len(controller.samples) == POSITION_SAMPLE_LIMIT
    assert controller.samples[0]["index"] == 5


def test_position_csv_write_is_deferred_until_flush(monkeypatch):
    controller = PositionController(_config())
    writes = []
    monkeypatch.setattr(
        controller,
        "_write_csv_snapshot",
        lambda samples, kind: writes.append((samples, kind)) or "out.csv",
    )
    controller.defer_csv = True
    controller.begin_goal(Pose(0.0, 0.0, 0.0), 1.0, 0.0)
    controller.abort()

    assert writes == []
    assert controller._csv_pending is True
    assert controller.metrics["csv_path"] == ""
    assert controller.flush_csv() == "out.csv"
    assert len(writes) == 1
    assert writes[0][0] == []
    assert writes[0][1] == "goal"
    assert controller._csv_pending is False
    assert controller.metrics["csv_path"] == "out.csv"


def test_position_async_csv_uses_finished_snapshot(monkeypatch):
    controller = PositionController(_config())
    payloads = []
    monkeypatch.setattr(
        controller,
        "_write_csv_snapshot",
        lambda samples, kind: payloads.append((len(samples), kind)) or "async.csv",
    )
    controller.defer_csv = True
    controller.begin_goal(Pose(0.0, 0.0, 0.0), 1.0, 0.0)
    controller.samples.append({"x": 0.0, "y": 0.0, "xd": 1.0, "yd": 0.0})
    controller.abort()

    worker = controller.flush_csv_async()
    controller.begin_goal(Pose(0.0, 0.0, 0.0), 2.0, 0.0)
    worker.join(1.0)

    assert payloads == [(1, "goal")]
    assert controller.csv_path is None


def test_sync_plan_shares_progress_across_axes(tmp_path):
    config = _config(tmp_path, pos_sync=True, pos_sync_profile="trapezoid")
    start = Pose(0.0, 0.0, 0.0)
    goal = (0.6, 0.4, math.pi / 2.0)

    plan = _make_sync_plan(start, goal, config, sync=True)
    trajectory = _SyncTrajectory(start, goal, plan, sync=True)

    assert plan.t_x > 0.0
    assert plan.t_y > 0.0
    assert plan.t_theta > 0.0
    assert plan.dt_sync == pytest.approx(0.0)
    assert plan.duration >= max(plan.t_x, plan.t_y, plan.t_theta)

    mid = trajectory.sample(0.5 * plan.duration)
    assert mid.x / plan.dx == pytest.approx(mid.y / plan.dy)
    assert mid.y / plan.dy == pytest.approx(mid.theta / plan.dtheta)
    assert math.hypot(mid.vx, mid.vy) > 0.0

    end = trajectory.sample(plan.duration)
    assert end.x == pytest.approx(goal[0])
    assert end.y == pytest.approx(goal[1])
    assert end.theta == pytest.approx(goal[2])
    assert (end.vx, end.vy, end.omega) == (0.0, 0.0, 0.0)


def test_unsynced_plan_reports_axis_skew(tmp_path):
    config = _config(tmp_path, pos_sync=False, pos_sync_profile="trapezoid")
    plan = _make_sync_plan(Pose(), (1.0, 0.0, math.pi / 2.0), config, sync=False)

    moving = [value for value in (plan.t_x, plan.t_y, plan.t_theta) if value > 0.0]
    assert plan.dt_sync == pytest.approx(max(moving) - min(moving))
    assert plan.dt_sync > 0.0


def test_line_trajectory_interpolates_theta_with_progress(tmp_path):
    config = _config(tmp_path, pos_sync=False, pos_v_max=0.5)
    controller = PositionController(config)

    assert controller.begin_line(Pose(0.0, 0.0, 0.0), 1.0, 0.0, math.pi / 2.0) is True
    sample = controller.trajectory.sample(0.5 * controller.trajectory.total_duration)

    assert sample.theta == pytest.approx(math.pi / 4.0)


def test_position_snapshot_exposes_sync_metadata(tmp_path):
    config = _config(tmp_path, pos_sync=True)
    controller = PositionController(config)
    controller.begin_goal(Pose(), 0.5, 0.2, math.radians(30.0))

    snapshot = controller.snapshot()

    assert snapshot["sync_mode"] is True
    assert snapshot["sync_profile"] == "trapezoid"
    assert snapshot["sync"]["dt_sync"] == pytest.approx(0.0)
    assert snapshot["sync"]["t_x"] > 0.0


def test_config_rejects_unknown_sync_profile(tmp_path):
    with pytest.raises(ValueError):
        RobotConfig(pos_sync_profile="smooth")



def _timing_rows(points):
    return [{"t_ms": int(t * 1000), "x": x, "y": y, "theta_deg": th} for t, x, y, th in points]


def test_measure_axis_timing_uses_actual_pose_not_plan():
    from robot_host.position import measure_axis_timing
    # x đạt 95 % ở 1.0 s, y ở 0.5 s, theta ở 1.5 s
    rows = _timing_rows([
        (0.0, 0.0, 0.0, 0.0),
        (0.5, 0.30, 0.295, 30.0),
        (1.0, 0.48, 0.30, 70.0),
        (1.5, 0.50, 0.30, 88.0),
        (2.0, 0.50, 0.30, 90.0),
    ])
    m = measure_axis_timing(rows, (0.0, 0.0, 0.0), (0.5, 0.3, math.radians(90.0)), 0.01, math.radians(2.0))
    assert m["t95_x"] == pytest.approx(1.0)
    assert m["t95_y"] == pytest.approx(0.5)
    assert m["t95_theta"] == pytest.approx(1.5)
    assert m["dt95_sync"] == pytest.approx(1.0)
    # vào dải ±1 cm / ±2°: x tại 1.5 s (0.48 còn ngoài ở 1.0 s), y tại 0.5 s, theta tại 1.5 s
    assert m["tset_x"] == pytest.approx(1.5)
    assert m["tset_y"] == pytest.approx(0.5)
    assert m["tset_theta"] == pytest.approx(1.5)
    assert m["dtset_sync"] == pytest.approx(1.0)


def test_measure_axis_timing_skips_axes_without_motion_and_handles_overshoot():
    from robot_host.position import measure_axis_timing
    rows = _timing_rows([
        (0.0, 0.0, 0.0, 0.0),
        (0.5, 1.10, 0.0, 0.0),   # vọt lố
        (1.0, 1.0, 0.0, 0.0),
    ])
    m = measure_axis_timing(rows, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 0.01, math.radians(2.0))
    assert m["t95_x"] == pytest.approx(0.5)
    assert m["tset_x"] == pytest.approx(1.0)
    assert m["t95_y"] is None and m["t95_theta"] is None
    assert m["dt95_sync"] is None  # chỉ một trục chuyển động


def test_measure_axis_timing_needs_samples():
    from robot_host.position import measure_axis_timing
    m = measure_axis_timing([], (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 0.01, 0.03)
    assert all(value is None for value in m.values())



def test_feedforward_is_rotated_into_robot_frame():
    """Tham chiếu chạy theo +y sàn khi robot đã quay 90°: bù trước phải thành +x thân xe."""
    from robot_host.config import RobotConfig
    from robot_host.position import PositionController, ReferencePose

    config = RobotConfig()
    config.pos_kpx = config.pos_kpy = config.pos_kp_theta = 0.0
    config.pos_v_min = 0.0
    config.pos_omega_min = 0.0
    config.pos_a_max = 1000.0
    config.pos_alpha_max = 1000.0
    controller = PositionController(config)
    pose = ReferencePose(0.0, 0.0, math.pi / 2.0, 0.0, 0.0, 0.0)
    assert controller.begin_goal(pose, 0.0, 1.0, math.pi / 2.0)
    controller.trajectory = type("T", (), {
        "kind": "goal",
        "sample": lambda self, elapsed: ReferencePose(0.0, 0.5, math.pi / 2.0, 0.0, 0.3, 0.0),
        "is_finished": lambda self, elapsed: False,
        "final_pose": lambda self: (0.0, 1.0),
        "reference_points": lambda self: [],
    })()
    result = controller.update(pose, 1000, [0, 0, 0, 0], 0.02)
    assert result["vx"] == pytest.approx(0.3, abs=1e-6)
    assert result["vy"] == pytest.approx(0.0, abs=1e-6)



def test_sync_plan_limits_vector_speed_not_each_axis():
    from robot_host.config import RobotConfig
    from robot_host.position import ReferencePose, _make_sync_plan

    config = RobotConfig()
    start = ReferencePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    plan = _make_sync_plan(start, (0.6, 0.6, 0.0), config, True)
    # đỉnh vận tốc tổng = peak_factor * d / T không vượt v_max
    d = math.hypot(0.6, 0.6)
    assert plan.peak_factor * d / plan.duration <= config.pos_v_max + 1e-9
    assert plan.duration > max(plan.t_x, plan.t_y)
