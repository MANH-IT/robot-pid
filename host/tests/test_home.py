"""Test tính năng HOME / vị trí ban đầu trên GUI."""

import math
from types import SimpleNamespace

import pytest

from robot_host.gui import RobotGUI
from robot_host.odometry import Pose


class _Var(object):
    def __init__(self, value):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


def _bind(gui, *names):
    for name in names:
        setattr(gui, name, RobotGUI.__dict__[name].__get__(gui, RobotGUI))


def test_home_go_releases_latch_and_converts_degrees():
    calls = []
    link = SimpleNamespace(
        release_motion_latch=lambda: calls.append(("release", ())) or True,
        start_position_goal=lambda *args: calls.append(("goal", args)) or True,
        position_snapshot=lambda: {"position": {}},
    )
    gui = SimpleNamespace(
        link=link,
        home_x_var=_Var(1.0),
        home_y_var=_Var(2.0),
        home_theta_var=_Var(90.0),
        _log=lambda *args, **kwargs: None,
        _update_position_panel=lambda *args: None,
    )
    _bind(gui, "_home_values", "_home_go")

    RobotGUI._home_go(gui)

    assert calls[0] == ("release", ())
    assert calls[1][0] == "goal"
    assert calls[1][1] == (1.0, 2.0, pytest.approx(math.pi / 2.0), False)


def test_home_use_current_sets_deg_pose():
    gui = SimpleNamespace(
        link=SimpleNamespace(snapshot=lambda: {"pose": Pose(0.5, -0.25, math.pi / 2)}),
        home_x_var=_Var(0.0),
        home_y_var=_Var(0.0),
        home_theta_var=_Var(0.0),
        _log=lambda *args, **kwargs: None,
    )
    _bind(gui, "_home_use_current")

    RobotGUI._home_use_current(gui)

    assert gui.home_x_var.get() == pytest.approx(0.5)
    assert gui.home_y_var.get() == pytest.approx(-0.25)
    assert gui.home_theta_var.get() == pytest.approx(90.0)


def test_home_set_initial_updates_odometry_and_trail():
    pose = Pose()
    calls = []

    def set_pose(x, y, theta):
        calls.append(("pose", (x, y, theta)))
        pose.x = x
        pose.y = y
        pose.theta = theta

    link = SimpleNamespace(
        set_odometry_pose=set_pose,
        snapshot=lambda: {"pose": pose, "velocity": (0.0, 0.0, 0.0), "distance_m": 0.0},
    )
    gui = SimpleNamespace(
        link=link,
        home_x_var=_Var(1.0),
        home_y_var=_Var(2.0),
        home_theta_var=_Var(45.0),
        _trajectory=SimpleNamespace(
            reset_trail=lambda *args, **kwargs: calls.append(("trail", args))
        ),
        _map_draw_full=lambda: calls.append(("draw", ())),
        _log=lambda *args, **kwargs: None,
    )
    _bind(gui, "_home_values", "_home_set_initial")

    RobotGUI._home_set_initial(gui)

    assert calls[0][0] == "pose"
    assert calls[0][1][2] == pytest.approx(math.radians(45.0))
    assert calls[1][0] == "trail"
    assert calls[-1] == ("draw", ())


def test_maybe_auto_home_only_finishes_square_or_circle():
    calls = []
    gui = SimpleNamespace(
        home_on_finish_var=_Var(True),
        _home_go=lambda: calls.append("home"),
        _log=lambda *args, **kwargs: None,
    )
    _bind(gui, "_maybe_auto_home")

    RobotGUI._maybe_auto_home(gui, {"state": "REACHED", "kind": "square"})
    RobotGUI._maybe_auto_home(gui, {"state": "REACHED", "kind": "circle"})
    RobotGUI._maybe_auto_home(gui, {"state": "REACHED", "kind": "goal"})
    RobotGUI._maybe_auto_home(gui, {"state": "FAILED", "kind": "circle"})

    assert calls == ["home", "home"]


def test_reset_odometry_resets_home_defaults():
    calls = []
    gui = SimpleNamespace(
        link=SimpleNamespace(reset_odometry=lambda: calls.append("reset")),
        home_x_var=_Var(5.0),
        home_y_var=_Var(6.0),
        home_theta_var=_Var(7.0),
        _map_draw_full=lambda: calls.append("draw"),
        _log=lambda *args, **kwargs: None,
    )
    _bind(gui, "_reset_odometry")

    RobotGUI._reset_odometry(gui)

    assert calls[0] == "reset"
    assert gui.home_x_var.get() == 0.0
    assert gui.home_y_var.get() == 0.0
    assert gui.home_theta_var.get() == 0.0
