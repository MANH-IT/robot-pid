import math
import sys
from types import SimpleNamespace

import pytest

import main
from robot_host.config import RobotConfig
from robot_host.kinematics import inverse_kinematics


@pytest.mark.parametrize("value", ["0", "-1", "inf", "-inf", "nan"])
def test_positive_float_rejects_non_positive_or_non_finite(value):
    with pytest.raises(SystemExit):
        main.positive_float(value)


def test_parse_args_keeps_valid_geometry():
    saved = sys.argv
    sys.argv = ["main.py", "--wheel-radius", "0.05", "--max-rpm", "300"]
    try:
        args = main.parse_args()
    finally:
        sys.argv = saved
    assert args.wheel_radius > 0.0
    assert args.max_rpm > 0.0


def test_inverse_kinematics_with_configured_geometry_does_not_divide_by_zero():
    config = RobotConfig(wheel_radius_m=0.05, wheelbase_m=0.25, track_width_m=0.20)
    rpms = inverse_kinematics(0.2, 0.0, 0.0, config)
    assert rpms[0] > 0.0


def test_parse_args_accepts_position_flags():
    saved = sys.argv
    sys.argv = [
        "main.py",
        "--pos-goal", "1", "0", "90",
        "--pos-kp-theta", "4.5",
        "--pos-eps", "0.02",
        "--pos-suite",
    ]
    try:
        args = main.parse_args()
    finally:
        sys.argv = saved
    assert args.pos_goal == [1.0, 0.0, 90.0]
    assert args.pos_kp_theta == 4.5
    assert args.pos_eps == 0.02
    assert args.pos_suite is True


def test_parse_args_accepts_sign_check_wheel():
    saved = sys.argv
    sys.argv = ["main.py", "--sign-check", "3"]
    try:
        args = main.parse_args()
    finally:
        sys.argv = saved
    assert args.sign_check == 3


def test_parse_args_rejects_invalid_sign_check_wheel():
    saved = sys.argv
    sys.argv = ["main.py", "--sign-check", "5"]
    try:
        with pytest.raises(SystemExit):
            main.parse_args()
    finally:
        sys.argv = saved


def test_parse_args_accepts_init_pose():
    saved = sys.argv
    sys.argv = ["main.py", "--init-pose", "1", "2", "90"]
    try:
        args = main.parse_args()
    finally:
        sys.argv = saved
    assert args.init_pose == [1.0, 2.0, 90.0]


def test_position_suite_converts_heading_degrees_to_radians():
    calls = []

    class _Link(object):
        def start_position_goal(self, *args):
            calls.append(args)
            return True

    suite = main._position_suite()
    suite[2][1](_Link())
    assert calls == [(0.0, 0.0, math.radians(90.0))]


def test_apply_position_args_updates_config():
    saved = sys.argv
    sys.argv = ["main.py", "--pos-kpx", "3.0", "--pos-v-max", "0.4", "--pos-csv-dir", "/tmp/pos"]
    try:
        args = main.parse_args()
    finally:
        sys.argv = saved
    config = RobotConfig()
    main.apply_position_args(config, args)
    assert config.pos_kpx == 3.0
    assert config.pos_v_max == 0.4
    assert config.pos_csv_dir == "/tmp/pos"


def test_sim_uses_relaxed_telemetry_timeout(monkeypatch):
    captured = {}

    class _SimLink(object):
        def __init__(self, config):
            captured["config"] = config

        def start(self):
            pass

        def stop(self):
            pass

        def close(self):
            pass

    class _Gui(object):
        def __init__(self, *args, **kwargs):
            pass

        def run(self):
            pass

    monkeypatch.setattr(main, "SimulatedLink", _SimLink)
    monkeypatch.setattr(main, "RobotGUI", _Gui)
    monkeypatch.setattr(sys, "argv", ["main.py", "--sim"])
    main.main()
    assert captured["config"].telemetry_timeout_s >= 2.0


def test_sign_check_cli_exits_with_result(monkeypatch):
    class _SimLink(object):
        def __init__(self, config):
            pass

        def start(self):
            pass

        def stop(self):
            pass

        def close(self):
            pass

    monkeypatch.setattr(main, "SimulatedLink", _SimLink)
    monkeypatch.setattr(main, "run_sign_check", lambda link, wheel: 2)
    monkeypatch.setattr(sys, "argv", ["main.py", "--sim", "--sign-check", "1"])
    with pytest.raises(SystemExit) as error:
        main.main()
    assert error.value.code == 2


def test_parse_args_accepts_sign_check_all():
    saved = sys.argv
    sys.argv = ["main.py", "--sign-check-all"]
    try:
        args = main.parse_args()
    finally:
        sys.argv = saved
    assert args.sign_check_all is True


def _fake_sign_link(rpms):
    from types import SimpleNamespace

    class _Link(object):
        def __init__(self):
            self.manual = []
            self.stops = 0

        def stop(self):
            self.stops += 1

        def telemetry_fresh(self):
            return True

        def release_motion_latch(self):
            pass

        def operator_set_manual(self, wheel, duty):
            self.manual.append((wheel, duty))
            return True

        def snapshot(self):
            return {"telemetry": SimpleNamespace(rpm_actual=list(rpms))}

    return _Link()


def test_run_sign_check_ok_keeps_masks(monkeypatch, capsys):
    link = _fake_sign_link([5.0, 5.0, 5.0, 5.0])
    monkeypatch.setattr("builtins.input", lambda prompt: "c")

    code = main.run_sign_check(link, 1, duration=0.01, duty=0.15)

    assert code == 0
    assert link.manual == [(1, 0.15)]
    assert link.stops >= 1
    output = capsys.readouterr().out
    assert "ĐỀ XUẤT MASK" in output
    assert "ENCODER_INVERT_MASK 0x03u -> 0x03u" in output


def test_run_sign_check_motor_mismatch_proposes_toggle(monkeypatch, capsys):
    link = _fake_sign_link([-5.0, -5.0, -5.0, -5.0])
    monkeypatch.setattr("builtins.input", lambda prompt: "k")

    code = main.run_sign_check(link, 2, duration=0.01, duty=0.15)

    assert code == 1
    output = capsys.readouterr().out
    assert "MOTOR_INVERT_MASK" in output and "0x0Cu" in output


def test_run_sign_check_all_reports_each_wheel(monkeypatch, capsys):
    link = _fake_sign_link([5.0, 5.0, 5.0, 5.0])
    monkeypatch.setattr("builtins.input", lambda prompt: "c")

    code = main.run_sign_check_all(link, duration=0.01, duty=0.15)

    assert code == 0
    assert [wheel for wheel, _ in link.manual] == [1, 2, 3, 4]
    output = capsys.readouterr().out
    assert "Đã thử: B1, B2, B3, B4" in output


def test_parse_args_accepts_position_sync_options():
    saved = sys.argv
    sys.argv = ["main.py", "--pos-unsync", "--pos-sync-profile", "linear"]
    try:
        args = main.parse_args()
    finally:
        sys.argv = saved

    config = RobotConfig()
    main.apply_position_args(config, args)
    assert args.pos_unsync is True
    assert config.pos_sync is False
    assert config.pos_sync_profile == "linear"


def test_position_suite_sim_adds_old_and_sync_trials():
    base = main._position_suite(False)
    sim = main._position_suite(True)

    assert len(sim) == len(base) + 2
    assert "CŨ" in sim[-2][0]
    assert "THỜI GIAN" in sim[-1][0]


def test_sync_trial_sets_mode_and_starts_from_origin():
    calls = []

    class _Link(object):
        def __init__(self):
            self.config = SimpleNamespace(pos_sync=True)

        def set_odometry_pose(self, *args):
            calls.append(("pose", args))
            return True

        def start_position_goal(self, *args):
            calls.append(("goal", args))
            return True

    link = _Link()
    assert main._sync_trial(False)(link) is True
    assert link.config.pos_sync is False
    assert calls[0] == ("pose", (0.0, 0.0, 0.0))
    assert calls[1][0] == "goal"
    assert calls[1][1] == (0.5, 0.3, math.radians(90.0))


def test_write_drive_csv(tmp_path):
    path = main._write_drive_csv(
        str(tmp_path),
        "step_100",
        [(0.0, [1.0, 2.0, 3.0, 4.0], [5.0, 6.0, 7.0, 8.0])],
    )
    assert path is not None
    lines = open(path, encoding="utf-8").read().splitlines()
    assert lines[0].startswith("t_s,rpm1_actual")
    assert lines[1] == "0.000,1.00,2.00,3.00,4.00,5.00,6.00,7.00,8.00"
