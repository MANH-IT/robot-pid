import math
import sys

import pytest

import main
from robot_host.config import RobotConfig
from robot_host.kinematics import inverse_kinematics


def test_parse_tcp_endpoint_defaults_to_port_8080():
    assert main.parse_tcp_endpoint("192.168.1.5") == ("192.168.1.5", 8080)
    assert main.parse_tcp_endpoint("192.168.1.5:9000") == ("192.168.1.5", 9000)


@pytest.mark.parametrize("value", ["host:", "host:abc", "host:0", "host:70000", ":8080"])
def test_parse_tcp_endpoint_rejects_invalid_port(value):
    with pytest.raises(SystemExit):
        main.parse_tcp_endpoint(value)


@pytest.mark.parametrize("value", ["0", "-1", "nan", "inf"])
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
