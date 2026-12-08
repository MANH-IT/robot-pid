import math
from types import SimpleNamespace

import pytest

from robot_host.gui import RobotGUI, WHEEL_COLORS
from robot_host.odometry_map import (
    MAP_HEADING_OFFSET_DEG,
    MapViewport,
    TrajectoryHistory,
    TrajectoryPoint,
    body_to_world_velocity,
)


def test_stationary_robot_does_not_spam_trail():
    trail = TrajectoryHistory()
    assert trail.update(0.0, 0.0, 0.0, 0.0, distance_m=0.0) is True
    for index in range(1, 50):
        assert trail.update(index * 0.05, 0.0, 0.0, 0.0, distance_m=0.0) is False
    assert len(trail) == 1
    stats = trail.statistics()
    assert stats["displacement_m"] == pytest.approx(0.0)
    assert stats["trail_distance_m"] == pytest.approx(0.0)


def test_straight_line_tracks_displacement_and_total_distance():
    trail = TrajectoryHistory()
    for index in range(11):
        trail.update(index * 0.1, index * 0.1, 0.0, 0.0, distance_m=index * 0.1)
    stats = trail.statistics()
    assert len(trail) == 11
    assert stats["x"] == pytest.approx(1.0)
    assert stats["displacement_m"] == pytest.approx(1.0, abs=1e-6)
    assert stats["trail_distance_m"] == pytest.approx(1.0, abs=1e-6)
    assert stats["total_distance_m"] == pytest.approx(1.0, abs=1e-6)


def test_square_loop_has_zero_displacement_but_full_distance():
    trail = TrajectoryHistory()
    corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)]
    for index, (x, y) in enumerate(corners):
        trail.update(index * 0.5, x, y, 0.0, distance_m=index * 1.0)
    stats = trail.statistics()
    assert stats["displacement_m"] == pytest.approx(0.0, abs=1e-6)
    assert stats["trail_distance_m"] == pytest.approx(4.0, abs=1e-6)
    assert stats["total_distance_m"] == pytest.approx(4.0, abs=1e-6)


def test_heading_only_turn_is_sampled():
    trail = TrajectoryHistory()
    trail.update(0.0, 0.0, 0.0, 0.0)
    assert trail.update(0.1, 0.0, 0.0, math.radians(0.1)) is False
    assert trail.update(0.2, 0.0, 0.0, math.radians(1.0)) is True
    assert len(trail) == 2


def test_history_is_bounded_and_requests_full_redraw():
    trail = TrajectoryHistory(max_points=3)
    trail.update(0.0, 0.0, 0.0, 0.0)
    trail.consume_redraw()
    for index in range(1, 6):
        trail.update(index * 0.1, index * 0.1, 0.0, 0.0)
    assert len(trail) == 3
    assert trail.redraw_required is True
    assert trail.consume_redraw() is True
    assert trail.consume_redraw() is False


def test_reset_trail_keeps_total_distance_and_resets_start():
    trail = TrajectoryHistory()
    trail.update(0.0, 0.0, 0.0, 0.0, distance_m=0.0)
    trail.update(1.0, 1.0, 0.0, 0.0, distance_m=1.0)
    trail.consume_redraw()
    trail.reset_trail(2.0, 1.0, 0.0, 0.0, distance_m=1.0)
    stats = trail.statistics()
    assert len(trail) == 1
    assert stats["displacement_m"] == pytest.approx(0.0)
    assert stats["trail_distance_m"] == pytest.approx(0.0)
    assert stats["total_distance_m"] == pytest.approx(1.0)
    assert trail.consume_redraw() is True


def test_body_velocity_rotates_to_world_frame():
    vx, vy = body_to_world_velocity(1.0, 0.0, math.pi / 2.0)
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy == pytest.approx(1.0)
    vx, vy = body_to_world_velocity(0.0, 1.0, math.pi / 2.0)
    assert vx == pytest.approx(-1.0)
    assert vy == pytest.approx(0.0, abs=1e-9)


def test_viewport_has_equal_axis_scale_and_round_trips():
    view = MapViewport(400, 300, center_x=2.0, center_y=-1.0, pixels_per_m=50.0)
    screen_x, screen_y = view.world_to_screen(2.0, -1.0)
    assert screen_x == pytest.approx(200.0)
    assert screen_y == pytest.approx(150.0)
    assert view.screen_to_world(screen_x, screen_y) == pytest.approx((2.0, -1.0))
    ax, ay = view.world_to_screen(3.0, -1.0)
    bx, by = view.world_to_screen(2.0, 0.0)
    assert math.hypot(ax - screen_x, ay - screen_y) == pytest.approx(50.0)
    assert math.hypot(bx - screen_x, by - screen_y) == pytest.approx(50.0)


def test_viewport_zoom_keeps_anchor_world_point_fixed():
    view = MapViewport(400, 300, center_x=1.0, center_y=2.0, pixels_per_m=40.0)
    anchor = (120.0, 80.0)
    before = view.screen_to_world(*anchor)
    view.zoom(1.5, anchor)
    after = view.screen_to_world(*anchor)
    assert after == pytest.approx(before)
    assert view.pixels_per_m == pytest.approx(60.0)


def test_viewport_fit_centers_bounds_and_preserves_aspect():
    view = MapViewport(400, 300)
    trail = TrajectoryHistory()
    trail.update(0.0, -1.0, 0.0, 0.0)
    trail.update(1.0, 1.0, 2.0, 0.0)
    view.fit(trail.points, padding=50.0)
    assert view.center_x == pytest.approx(0.0)
    assert view.center_y == pytest.approx(1.0)
    assert view.pixels_per_m == pytest.approx(100.0)
    assert view.world_to_screen(-1.0, 1.0)[0] == pytest.approx(100.0)
    assert view.world_to_screen(0.0, 0.0)[1] == pytest.approx(250.0)


def test_square_with_90_degree_turns():
    trail = TrajectoryHistory()
    poses = [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 0.0, math.pi / 2.0),
        (1.0, 1.0, math.pi / 2.0),
        (1.0, 1.0, math.pi),
        (0.0, 1.0, math.pi),
        (0.0, 1.0, -math.pi / 2.0),
        (0.0, 0.0, -math.pi / 2.0),
    ]
    for index, (x, y, theta) in enumerate(poses):
        trail.update(index * 0.5, x, y, theta, distance_m=index * 0.5)
    stats = trail.statistics()
    assert stats["displacement_m"] == pytest.approx(0.0, abs=1e-6)
    assert stats["trail_distance_m"] == pytest.approx(4.0, abs=1e-6)
    headings = [point.theta for point in trail]
    assert math.degrees(headings[2]) == pytest.approx(90.0)
    assert math.degrees(headings[4]) == pytest.approx(180.0)


def test_displacement_keeps_original_start_after_history_trim():
    trail = TrajectoryHistory(max_points=3)
    for index in range(6):
        trail.update(index * 0.1, index * 0.1, 0.0, 0.0)
    stats = trail.statistics()
    assert trail.start.x == pytest.approx(0.0)
    assert stats["x"] == pytest.approx(0.5)
    assert stats["displacement_m"] == pytest.approx(0.5)
    assert len(trail) == 3


def _point(theta_deg, x=0.0, y=0.0, vx=0.0, vy=0.0):
    return TrajectoryPoint(0.0, x, y, math.radians(theta_deg), vx, vy, 0.0, 0.0)


def _robot_geometry(point, simulated=False):
    view = MapViewport(400, 300, center_x=0.0, center_y=0.0, pixels_per_m=100.0)
    dummy = SimpleNamespace(
        _map_view=view,
        config=SimpleNamespace(wheelbase_m=0.20, track_width_m=0.16),
        simulated=simulated,
    )
    return RobotGUI._map_robot_geometry(dummy, point), view


def _corner(center, forward, left, forward_offset, left_offset):
    return (
        center[0] + forward[0] * forward_offset + left[0] * left_offset,
        center[1] + forward[1] * forward_offset + left[1] * left_offset,
    )


def test_map_heading_offset_is_zero_after_sign_fix():
    assert MAP_HEADING_OFFSET_DEG == pytest.approx(0.0)


@pytest.mark.parametrize("theta_deg", [0.0, 90.0, 180.0, -90.0])
def test_map_robot_heading_uses_display_offset(theta_deg):
    geometry, _ = _robot_geometry(_point(theta_deg))
    start_x, start_y = geometry["heading"][0]
    end_x, end_y = geometry["heading"][1]
    delta_x, delta_y = end_x - start_x, end_y - start_y
    length = math.hypot(delta_x, delta_y)
    expected = math.radians(theta_deg + MAP_HEADING_OFFSET_DEG)
    assert delta_x / length == pytest.approx(math.cos(expected), abs=1e-9)
    assert delta_y / length == pytest.approx(-math.sin(expected), abs=1e-9)


def test_map_robot_body_and_wheels_follow_display_heading():
    geometry, view = _robot_geometry(_point(0.0))
    center = view.world_to_screen(0.0, 0.0)
    display = math.radians(MAP_HEADING_OFFSET_DEG)
    forward = (math.cos(display), -math.sin(display))
    left = (-math.sin(display), -math.cos(display))
    body_length = max(20.0, (0.20 + 0.10) * 100.0)
    body_width = max(14.0, (0.16 + 0.08) * 100.0)
    expected_body = [
        _corner(center, forward, left, body_length / 2.0, body_width / 2.0),
        _corner(center, forward, left, body_length / 2.0, -body_width / 2.0),
        _corner(center, forward, left, -body_length / 2.0, -body_width / 2.0),
        _corner(center, forward, left, -body_length / 2.0, body_width / 2.0),
    ]
    assert geometry["body"] == pytest.approx(expected_body)

    offset_forward = body_length * 0.28
    offset_left = body_width * 0.36
    corners = ((1, 1), (1, -1), (-1, 1), (-1, -1))
    for index, ((polygon, color), (front, side)) in enumerate(
        zip(geometry["wheels"], corners)
    ):
        polygon_center = (
            sum(px for px, py in polygon) / 4.0,
            sum(py for px, py in polygon) / 4.0,
        )
        expected_center = _corner(
            center, forward, left, offset_forward * front, offset_left * side
        )
        assert polygon_center == pytest.approx(expected_center)
        assert color == WHEEL_COLORS[index]


def test_map_robot_display_is_continuous_across_angle_wrap():
    before, _ = _robot_geometry(_point(180.0))
    after, _ = _robot_geometry(_point(-180.0))
    assert before["body"] == pytest.approx(after["body"])
    for before_point, after_point in zip(before["heading"], after["heading"]):
        assert before_point == pytest.approx(after_point)
    for (before_polygon, _), (after_polygon, _) in zip(
        before["wheels"], after["wheels"]
    ):
        for before_point, after_point in zip(before_polygon, after_polygon):
            assert before_point == pytest.approx(after_point)


def test_map_robot_display_rotates_continuously_through_full_circle():
    angles = [-180.0 + index * 10.0 for index in range(37)]
    for sequence in (angles, list(reversed(angles))):
        headings = []
        for theta_deg in sequence:
            geometry, _ = _robot_geometry(_point(theta_deg))
            start_x, start_y = geometry["heading"][0]
            end_x, end_y = geometry["heading"][1]
            headings.append(math.atan2(-(end_y - start_y), end_x - start_x))
        steps = [
            abs(math.atan2(math.sin(current - previous), math.cos(current - previous)))
            for previous, current in zip(headings, headings[1:])
        ]
        assert max(steps) == pytest.approx(math.radians(10.0), abs=1e-9)


def test_map_velocity_arrow_keeps_raw_odometry_frame():
    geometry, view = _robot_geometry(_point(0.0, vx=1.0), simulated=True)
    start, end, speed = geometry["velocity"]
    assert start == pytest.approx(view.world_to_screen(0.0, 0.0))
    assert end[0] > start[0]
    assert end[1] == pytest.approx(start[1])
    assert speed == pytest.approx(1.0)


def test_display_offset_does_not_mutate_trajectory_point():
    point = _point(90.0, x=1.0, y=2.0, vx=0.5, vy=-0.25)
    geometry, view = _robot_geometry(point)
    assert point.x == pytest.approx(1.0)
    assert point.y == pytest.approx(2.0)
    assert point.theta == pytest.approx(math.radians(90.0))
    assert geometry["center"] == pytest.approx(view.world_to_screen(1.0, 2.0))
