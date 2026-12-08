import math
from types import SimpleNamespace

import pytest

from robot_host.config import RobotConfig
from robot_host.gui import RobotGUI
from robot_host.kinematics import inverse_kinematics
from robot_host.odometry_map import (
    MapViewport,
    TrajectoryPoint,
    body_to_world_velocity,
)
from robot_host.sim_link import SimulatedLink


class _RecordingLink(object):
    def __init__(self):
        self.velocity = None

    def operator_set_velocity(self, vx, vy, omega):
        self.velocity = (float(vx), float(vy), float(omega))


class _FakeCanvas(object):
    def __init__(self):
        self.lines = []

    def create_line(self, *args, **kwargs):
        self.lines.append(args)

    def create_text(self, *args, **kwargs):
        return None


def _key_velocity(*directions):
    link = _RecordingLink()
    dummy = SimpleNamespace(
        directions=set(directions),
        speed_var=SimpleNamespace(get=lambda: 1.0),
        turn_var=SimpleNamespace(get=lambda: 1.0),
        link=link,
    )
    RobotGUI._recompute(dummy)
    return link.velocity


def _advance(link, velocity, steps=10, dt=0.02):
    link.operator_set_velocity(*velocity)
    rpms = link._target_rpms()
    link.odometry.reset()
    link.odometry.update(rpms, 0)
    for index in range(1, steps + 1):
        link.odometry.update(rpms, int(index * dt * 1000.0))
    return link.odometry.pose.copy()


def _view(rotation_deg=-90.0):
    return MapViewport(400, 300, center_x=0.0, center_y=0.0,
                       pixels_per_m=100.0, rotation_deg=rotation_deg)


def _screen_point(pose, view):
    return view.world_to_screen(pose.x, pose.y)


def _heading(pose, view):
    dummy = SimpleNamespace(_map_view=view, config=RobotConfig())
    point = TrajectoryPoint(0.0, pose.x, pose.y, pose.theta, 0.0, 0.0, 0.0, 0.0)
    geometry = RobotGUI._map_robot_geometry(dummy, point)
    start_x, start_y = geometry["heading"][0]
    end_x, end_y = geometry["heading"][1]
    return end_x - start_x, end_y - start_y


def _normalized(vector):
    length = math.hypot(vector[0], vector[1])
    return vector[0] / length, vector[1] / length


def test_key_mapping_keeps_body_forward_strafe_and_yaw():
    assert _key_velocity("forward") == (1.0, 0.0, 0.0)
    assert _key_velocity("back") == (-1.0, 0.0, 0.0)
    assert _key_velocity("left") == (0.0, 1.0, 0.0)
    assert _key_velocity("right") == (0.0, -1.0, 0.0)
    assert _key_velocity("ccw") == (0.0, 0.0, 1.0)
    assert _key_velocity("cw") == (0.0, 0.0, -1.0)


def test_simulated_link_keeps_body_velocity_sign():
    config = RobotConfig()
    link = SimulatedLink(config, noise_rpm=0.0)
    link.operator_set_velocity(1.0, 0.0, 0.0)
    assert link._target_rpms() == pytest.approx(
        inverse_kinematics(1.0, 0.0, 0.0, config)
    )
    link.close()


def test_simulated_forward_command_gives_positive_rpms():
    link = SimulatedLink(RobotConfig(), noise_rpm=0.0)
    link.operator_set_velocity(1.0, 0.0, 0.0)
    rpms = link._target_rpms()
    assert rpms
    assert all(value > 0.0 for value in rpms), rpms
    link.close()


@pytest.mark.parametrize("direction,expected", [
    ("forward", (0.0, -1.0)),
    ("back", (0.0, 1.0)),
    ("left", (-1.0, 0.0)),
    ("right", (1.0, 0.0)),
])
def test_simulation_moves_on_canvas_cardinal_directions(direction, expected):
    link = SimulatedLink(RobotConfig(), noise_rpm=0.0)
    view = _view()
    start = _screen_point(link.odometry.pose, view)
    pose = _advance(link, _key_velocity(direction))
    end = _screen_point(pose, view)
    delta = (end[0] - start[0], end[1] - start[1])
    if expected[0] == 0.0:
        assert delta[0] == pytest.approx(0.0, abs=1e-6)
        assert delta[1] * expected[1] > 0.0
    else:
        assert delta[1] == pytest.approx(0.0, abs=1e-6)
        assert delta[0] * expected[0] > 0.0
    link.close()


def test_simulation_turns_ccw_for_q_and_cw_for_e():
    for direction, expected_sign in (("ccw", 1.0), ("cw", -1.0)):
        link = SimulatedLink(RobotConfig(), noise_rpm=0.0)
        view = _view()
        pose = _advance(link, _key_velocity(direction))
        assert pose.theta * expected_sign > 0.0
        heading = _heading(pose, view)
        assert heading[0] * expected_sign < 0.0
        link.close()


def test_real_robot_velocity_uses_heading_offset():
    view = _view(rotation_deg=0.0)
    dummy = SimpleNamespace(_map_view=view, config=RobotConfig(), simulated=False)
    point = TrajectoryPoint(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    geometry = RobotGUI._map_robot_geometry(dummy, point)
    heading = _normalized(_vector(geometry["heading"]))
    velocity = _normalized(_vector(geometry["velocity"][:2]))
    assert velocity == pytest.approx(heading, abs=1e-6)


def test_simulation_velocity_matches_heading():
    view = _view(rotation_deg=0.0)
    dummy = SimpleNamespace(_map_view=view, config=RobotConfig(), simulated=True)
    point = TrajectoryPoint(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    geometry = RobotGUI._map_robot_geometry(dummy, point)
    heading = _normalized(_vector(geometry["heading"]))
    velocity = _normalized(_vector(geometry["velocity"][:2]))
    assert velocity == pytest.approx(heading, abs=1e-6)


def _vector(segment):
    return (segment[1][0] - segment[0][0], segment[1][1] - segment[0][1])


def test_simulation_forward_plus_turn_has_aligned_heading_and_path():
    link = SimulatedLink(RobotConfig(), noise_rpm=0.0)
    view = _view()
    start = _screen_point(link.odometry.pose, view)
    pose = _advance(link, _key_velocity("forward", "ccw"))
    end = _screen_point(pose, view)
    motion = (end[0] - start[0], end[1] - start[1])
    heading = _normalized(_heading(pose, view))
    world_v = body_to_world_velocity(
        link.odometry.last_vx, link.odometry.last_vy, pose.theta
    )
    velocity = _normalized(view.rotate_delta(*world_v))
    assert motion[0] < 0.0 and motion[1] < 0.0
    assert velocity[0] == pytest.approx(heading[0], abs=1e-6)
    assert velocity[1] == pytest.approx(heading[1], abs=1e-6)
    link.close()


def test_simulation_forward_plus_right_is_diagonal_up_right():
    link = SimulatedLink(RobotConfig(), noise_rpm=0.0)
    view = _view()
    start = _screen_point(link.odometry.pose, view)
    pose = _advance(link, _key_velocity("forward", "right"))
    end = _screen_point(pose, view)
    assert end[0] - start[0] > 0.0
    assert end[1] - start[1] < 0.0
    link.close()


def test_rotated_viewport_round_trips_and_keeps_zoom_anchor():
    view = _view(90.0)
    assert view.world_to_screen(0.0, 0.0) == (200.0, 150.0)
    assert view.world_to_screen(1.0, 0.0) == pytest.approx((200.0, 250.0))
    assert view.world_to_screen(0.0, 1.0) == pytest.approx((300.0, 150.0))
    world = (1.25, -0.75)
    screen = view.world_to_screen(*world)
    assert view.screen_to_world(*screen) == pytest.approx(world)
    anchor = (120.0, 80.0)
    before = view.screen_to_world(*anchor)
    view.zoom(1.5, anchor)
    assert view.screen_to_world(*anchor) == pytest.approx(before)


def test_rotated_map_grid_draws_both_screen_axes():
    canvas = _FakeCanvas()
    dummy = SimpleNamespace(
        _map_show_grid=True,
        _map_canvas=canvas,
        _map_view=_view(90.0),
        _map_grid_step=lambda ppm, target_px=72.0: 1.0,
        _map_tick_text=lambda value: "%g" % value,
        font_family="TkDefaultFont",
    )
    RobotGUI._map_draw_grid(dummy)
    horizontals = [
        line for line in canvas.lines
        if abs(line[1] - line[3]) < 1e-6 and abs(line[0] - line[2]) > 1e-6
    ]
    verticals = [
        line for line in canvas.lines
        if abs(line[0] - line[2]) < 1e-6 and abs(line[1] - line[3]) > 1e-6
    ]
    assert horizontals
    assert verticals


def test_simulated_sync_ramp_keeps_ratio_and_reaches_target():
    from robot_host.config import RobotConfig
    from robot_host.sim_link import SimulatedLink

    config = RobotConfig(sync_ramp_rpm_per_s=600.0)
    link = SimulatedLink(config)

    first = link._ramp_targets([100.0, 300.0, 100.0, 300.0], 0.01)
    assert first == pytest.approx([2.0, 6.0, 2.0, 6.0], abs=1e-6)

    link._ramp_rpm = list(first)
    for _ in range(50):
        link._ramp_rpm = link._ramp_targets([100.0, 300.0, 100.0, 300.0], 0.01)
    assert link._ramp_rpm == pytest.approx([100.0, 300.0, 100.0, 300.0], abs=1e-3)
    link.close()
