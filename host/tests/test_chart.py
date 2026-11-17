"""Test logic cửa sổ thời gian và render ảnh biểu đồ."""

import math
from collections import deque

from robot_host.config import RobotConfig
from robot_host.gui import RobotGUI


def make_gui(times, actual=None, setpoints=None):
    app = RobotGUI.__new__(RobotGUI)
    app.config = RobotConfig()
    app.history = deque(actual or [(10.0, 20.0, 30.0, 40.0)] * len(times), maxlen=600)
    app.history_times = deque(times, maxlen=600)
    app.history_setpoints = deque(
        setpoints or [(8.0, 18.0, 28.0, 38.0)] * len(times), maxlen=600
    )
    app._chart_window_s = 5.0
    app._chart_offset_s = 0.0
    app._chart_limit = 120.0
    return app


def test_bounds_follow_latest_samples():
    app = make_gui([float(value) for value in range(13)])
    start, end, window, max_offset = app._chart_bounds()
    assert (start, end, window, max_offset) == (7.0, 12.0, 5.0, 7.0)


def test_bounds_clamp_old_offset():
    app = make_gui([float(value) for value in range(13)])
    app._chart_offset_s = 100.0
    start, end, _window, max_offset = app._chart_bounds()
    assert app._chart_offset_s == max_offset == 7.0
    assert (start, end) == (0.0, 5.0)


def test_chart_indices_are_inclusive():
    app = make_gui([float(value) for value in range(13)])
    start, end, _window, _max_offset = app._chart_bounds()
    assert app._chart_indices(start, end) == [7, 8, 9, 10, 11, 12]


def test_render_chart_image_has_content():
    times = [index * 0.05 for index in range(40)]
    actual = [
        (
            math.sin(index * 0.2) * 100.0,
            math.cos(index * 0.2) * 90.0,
            index * 2.0,
            -index * 2.0,
        )
        for index in range(40)
    ]
    app = make_gui(times, actual)
    image = app._render_chart_image(800, 320)
    assert image.size == (800, 320)
    assert image.getbbox() is not None
    assert len(image.getcolors(maxcolors=100000)) > 2


def test_render_chart_image_handles_empty_history():
    app = make_gui([], actual=[], setpoints=[])
    image = app._render_chart_image(640, 240)
    assert image.size == (640, 240)
    assert image.getbbox() is not None
