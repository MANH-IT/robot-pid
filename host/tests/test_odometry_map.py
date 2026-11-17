import math

import pytest

from robot_host.odometry_map import (
    MapViewport,
    TrajectoryHistory,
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
