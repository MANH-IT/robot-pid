from pathlib import Path
from types import SimpleNamespace

from robot_host.gui import RobotGUI
from robot_host.odometry_map import MapViewport


class _Draw(object):
    def __init__(self):
        self.lines = []
        self.texts = []

    def line(self, coords, fill=None, width=1):
        self.lines.append(tuple(coords))

    def text(self, xy, text, fill=None):
        self.texts.append(tuple(xy))


def _event(keysym, char, widget_class="Button"):
    return SimpleNamespace(
        keysym=keysym,
        char=char,
        widget=SimpleNamespace(winfo_class=lambda: widget_class),
    )


def test_key_shortcuts_do_not_drive_robot_from_text_entries():
    stops = []
    gui = SimpleNamespace(directions=set(), _pulse_stop=lambda **kwargs: None,
                          _software_stop=lambda: stops.append(True))
    gui._direction_for = lambda event: RobotGUI._direction_for(gui, event)

    for handler in (RobotGUI._on_key_press, RobotGUI._on_key_release):
        handler(gui, _event("w", "w", "TEntry"))
        handler(gui, _event("Space", " ", "Entry"))
        handler(gui, _event("q", "q", "Text"))

    assert gui.directions == set()
    assert stops == []


def test_key_shortcuts_still_work_on_regular_widgets():
    gui = SimpleNamespace(directions=set(), _pulse_stop=lambda **kwargs: None,
                          _recompute=lambda: None)
    gui._direction_for = lambda event: RobotGUI._direction_for(gui, event)
    RobotGUI._on_key_press(gui, _event("w", "w"))
    assert gui.directions == {"forward"}
    RobotGUI._on_key_release(gui, _event("w", "w"))
    assert gui.directions == set()


def test_png_export_grid_uses_rotated_viewport():
    view = MapViewport(400, 300, pixels_per_m=20.0, rotation_deg=90.0)
    draw = _Draw()
    gui = SimpleNamespace(
        _map_show_grid=True,
        _map_grid_step=RobotGUI._map_grid_step,
        _map_tick_text=RobotGUI._map_tick_text,
    )
    RobotGUI._map_pil_grid(gui, draw, view, view.width, view.height)

    horizontal = [line for line in draw.lines if abs(line[1] - line[3]) < 1e-6]
    vertical = [line for line in draw.lines if abs(line[0] - line[2]) < 1e-6]
    assert len(horizontal) > 1
    assert len(vertical) > 1
    assert len({line[1] for line in horizontal}) > 1
    assert len({line[0] for line in vertical}) > 1


def test_stop_button_blink_is_wired_to_widgets():
    source = (Path(__file__).resolve().parents[1] / "robot_host" / "gui.py").read_text()
    assert "self._stop_buttons = []" in source
    assert "self._stop_buttons.append(stop_button)" in source
    assert "button.configure(bg=self._stop_button_color)" in source
