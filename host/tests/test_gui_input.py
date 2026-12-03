import tkinter as tk
from pathlib import Path
from types import SimpleNamespace

import pytest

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
                          _recompute=lambda: None,
                          link=SimpleNamespace(stop=lambda: None))
    gui._direction_for = lambda event: RobotGUI._direction_for(gui, event)
    RobotGUI._on_key_press(gui, _event("w", "w"))
    assert gui.directions == {"forward"}
    RobotGUI._on_key_release(gui, _event("w", "w"))
    assert gui.directions == set()


def test_key_release_sends_immediate_stop_when_no_direction_held():
    velocities = []
    stops = []
    link = SimpleNamespace(
        operator_set_velocity=lambda vx, vy, omega: velocities.append((vx, vy, omega)),
        stop=lambda: stops.append(True),
    )
    gui = SimpleNamespace(
        directions=set(),
        _held_directions=set(),
        _blocked_directions=set(),
        speed_var=SimpleNamespace(get=lambda: 1.4),
        turn_var=SimpleNamespace(get=lambda: 0.0),
        link=link,
        _pulse_stop=lambda **kwargs: None,
    )
    gui._direction_for = lambda event: RobotGUI._direction_for(gui, event)
    gui._recompute = RobotGUI._recompute.__get__(gui, RobotGUI)

    RobotGUI._on_key_press(gui, _event("w", "w"))
    assert velocities[-1] == (1.4, 0.0, 0.0)
    RobotGUI._on_key_release(gui, _event("w", "w"))

    assert velocities[-1] == (0.0, 0.0, 0.0)
    assert stops == [True]


def test_map_click_and_drag_do_not_command_motion():
    calls = []
    link = SimpleNamespace(
        operator_set_velocity=lambda *args: calls.append(("velocity", args)),
        set_velocity=lambda *args, **kwargs: calls.append(("velocity", args)),
        stop=lambda: calls.append(("stop", ())),
        start_position_goal=lambda *args, **kwargs: calls.append(("goal", args)),
    )
    gui = SimpleNamespace(
        link=link,
        _map_drag=None,
        _map_drag_moved=False,
        _map_set_follow=lambda value: None,
        _map_view=SimpleNamespace(pan_pixels=lambda dx, dy: None),
        _map_draw_full=lambda: None,
    )

    RobotGUI._on_map_press(gui, SimpleNamespace(x=10, y=20))
    RobotGUI._on_map_drag(gui, SimpleNamespace(x=30, y=20))
    RobotGUI._on_map_release(gui, SimpleNamespace(x=30, y=20))

    assert calls == []


def _focus_gui(mode="velocity", target_velocity=(0.0, 0.0, 0.0), directions=None):
    stops = []
    logs = []
    link = SimpleNamespace(
        snapshot=lambda: {"mode": mode, "target_velocity": target_velocity},
        stop=lambda: stops.append(True),
    )
    gui = SimpleNamespace(
        directions=set() if directions is None else set(directions),
        _pulse_stop=lambda **kwargs: None,
        _log=lambda message, level: logs.append((message, level)),
        link=link,
    )
    gui._software_stop = RobotGUI._software_stop.__get__(gui, RobotGUI)
    return gui, stops, logs


def test_focus_out_stops_active_rpm_and_manual_modes():
    for mode in ("rpm", "manual"):
        gui, stops, _ = _focus_gui(mode=mode)
        RobotGUI._on_focus_out(gui, object())
        assert stops == [True]


def test_focus_out_stops_velocity_target_without_key_directions():
    gui, stops, _ = _focus_gui(target_velocity=(0.2, 0.0, 0.0))
    RobotGUI._on_focus_out(gui, object())
    assert stops == [True]


def test_focus_out_does_not_stop_idle_robot():
    gui, stops, _ = _focus_gui()
    RobotGUI._on_focus_out(gui, object())
    assert stops == []


def test_unmap_uses_software_stop():
    gui, stops, logs = _focus_gui(mode="rpm")
    RobotGUI._on_unmap(gui, object())
    assert stops == [True]
    assert logs == [("Tạm dừng (cửa sổ ẩn)", "warn")]


def test_reset_rejection_is_reported_once_until_cleared():
    toasts = []
    logs = []
    gui = SimpleNamespace(
        _last_reset_error="",
        _toast=lambda message, kind: toasts.append((message, kind)),
        _log=lambda message, level: logs.append((message, level)),
    )

    RobotGUI._handle_reset_feedback(gui, {"reset_error": "UNSAFE"})
    RobotGUI._handle_reset_feedback(gui, {"reset_error": "UNSAFE"})
    assert toasts == [("RESET FAULT bị từ chối: UNSAFE", "error")]
    assert logs == [("RESET FAULT bị từ chối: UNSAFE", "error")]

    RobotGUI._handle_reset_feedback(gui, {"reset_error": ""})
    assert gui._last_reset_error == ""
    RobotGUI._handle_reset_feedback(gui, {"reset_error": "NOFAULT"})
    assert len(toasts) == 2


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


class _Var(object):
    def __init__(self, value=""):
        self.value = value

    def set(self, value):
        self.value = value

    def get(self):
        return self.value


class _Widget(object):
    def __init__(self, alive=True):
        self._alive = alive
        self.configured = []

    def winfo_exists(self):
        return self._alive

    def configure(self, **kwargs):
        if not self._alive:
            raise RuntimeError("dead widget")
        self.configured.append(kwargs)

    def itemconfig(self, *args, **kwargs):
        self.configured.append((args, kwargs))

    def destroy(self):
        self._alive = False


class _Root(_Widget):
    def __init__(self, alive=True):
        _Widget.__init__(self, alive=alive)
        self.after_calls = []
        self.after_cancel_calls = []
        self._after_counter = 0
        self._children = []

    def after(self, delay, callback):
        self._after_counter += 1
        handle = "after-%d" % self._after_counter
        self.after_calls.append((delay, callback, handle))
        return handle

    def after_cancel(self, handle):
        self.after_cancel_calls.append(handle)

    def winfo_children(self):
        return list(self._children)


def _tick_gui(connected=False, fresh=False, telemetry=None):
    root = _Root()
    gui = SimpleNamespace(
        _tick_after="pending",
        _closed=False,
        root=root,
        link=SimpleNamespace(
            snapshot=lambda: {
                "connected": connected,
                "error": "",
                "telemetry": telemetry,
                "age_s": 0.05 if telemetry is not None else None,
                "pose": SimpleNamespace(x=0.0, y=0.0, theta=0.0),
                "distance_m": 0.0,
                "mode": "velocity",
                "target_velocity": (0.0, 0.0, 0.0),
                "target_rpm": (0.0, 0.0, 0.0, 0.0),
                "manual": (1, 0.0),
                "fault_code": 0,
                "fault_mask": 0,
                "reset_error": "",
            },
            telemetry_fresh=lambda: fresh,
        ),
        simulated=False,
        _discover_result=None,
        _stop_blink=True,
        _stop_button_color="GREEN",
        _stop_buttons=[],
        status_var=_Var(),
        status_label=_Widget(),
        status_dot=_Widget(),
        _status_dot_id=1,
        _last_connected=None,
        _last_fresh=False,
        _last_error="",
        age_var=_Var(),
        age_label=_Widget(),
        conn_state_var=_Var(),
        conn_age_var=_Var(),
        conn_error_var=_Var(),
        mode_var=_Var(),
        mode_badge=_Widget(),
        target_var=_Var(),
        rpm_labels=[_Widget() for _ in range(4)],
        sp_labels=[_Widget() for _ in range(4)],
        history=[],
        history_times=[],
        history_setpoints=[],
        _telemetry_log=[],
        _last_telemetry_t=None,
        _chart_paused=False,
        _pulse_active=False,
        _pulse_on_start=0.0,
        _pulse_on_duration=0.0,
        _pulse_index=0,
        _pulse_plan=[],
        _pulse_samples=[],
        _pulse_plot=[],
        pose_var=_Var(),
        distance_var=_Var(),
        footer_var=_Var(),
        config=SimpleNamespace(command_period_s=0.02, connection_label="1.2.3.4:8080", connection_detail="WiFi TCP"),
    )
    gui._handle_reset_feedback = lambda snapshot: None
    gui._on_discover_done = lambda endpoint: None
    gui._set_banner = lambda message: None
    gui._toast = lambda message, kind="info": None
    gui._log = lambda message, level="info": None
    gui._draw_wheel_bar = lambda index, actual, setpoint: None
    gui._pulse_wheels = lambda: [0]
    gui._draw_pulse_chart = lambda: None
    gui._update_pulse_live = lambda telemetry: None
    gui._draw_chart = lambda: None
    gui._update_motion_labels = lambda: None
    gui._update_map = lambda snapshot: None
    return gui, root


def test_tick_skips_destroyed_stop_buttons_and_reschedules_once():
    gui, root = _tick_gui()
    alive = _Widget(alive=True)
    dead = _Widget(alive=False)
    gui._stop_buttons = [dead, alive]
    gui._widget_alive = RobotGUI._widget_alive
    gui._tick = RobotGUI._tick.__get__(gui, RobotGUI)

    RobotGUI._tick(gui)

    assert gui._stop_buttons == [alive]
    assert alive.configured != []
    assert dead.configured == []
    assert len(root.after_calls) == 1
    assert root.after_calls[0][0] == 50
    assert root.after_calls[0][1] == gui._tick
    assert gui._tick_after == root.after_calls[0][2]
    assert gui._closed is False


def test_tick_shows_stopped_state_when_stop_is_latched():
    telemetry = SimpleNamespace(t_ms=1, rpm_actual=[0.0] * 4, rpm_setpoint=[0.0] * 4)
    gui, _root = _tick_gui(connected=True, fresh=True, telemetry=telemetry)
    base_snapshot = gui.link.snapshot()

    def snapshot():
        data = dict(base_snapshot)
        data["safety_latched"] = True
        return data

    gui.link.snapshot = snapshot
    banners = []
    gui._set_banner = lambda message: banners.append(message)
    gui._widget_alive = RobotGUI._widget_alive
    gui._tick = RobotGUI._tick.__get__(gui, RobotGUI)

    RobotGUI._tick(gui)

    assert gui.status_var.value == "ĐÃ DỪNG"
    assert "ĐÃ DỪNG" in banners[-1]


def test_tick_does_not_reschedule_when_closed_or_root_destroyed():
    gui, root = _tick_gui()
    gui._widget_alive = RobotGUI._widget_alive
    gui._closed = True
    RobotGUI._tick(gui)
    assert root.after_calls == []
    assert gui._tick_after is None

    gui, root = _tick_gui()
    gui._widget_alive = RobotGUI._widget_alive
    root._alive = False
    RobotGUI._tick(gui)
    assert root.after_calls == []
    assert gui._tick_after is None
    assert gui._closed is True


def test_on_close_cancels_scheduled_callbacks_and_marks_closed():
    gui, root = _tick_gui()
    gui._tick_after = "tick-id"
    gui._pulse_after_id = "pulse-id"
    gui._toast_after = "toast-id"
    gui._onboarding_after = "onboard-id"
    pulse_stops = []
    gui._pulse_stop = lambda send_stop=True: pulse_stops.append(send_stop)

    RobotGUI._on_close(gui)

    assert gui._closed is True
    assert gui._tick_after is None
    assert gui._pulse_after_id is None
    assert gui._toast_after is None
    assert gui._onboarding_after is None
    assert set(root.after_cancel_calls) == {"tick-id", "pulse-id", "toast-id", "onboard-id"}
    assert pulse_stops == [True]


def _endpoint_gui(host="1.2.3.4", port=8080, connected=True):
    calls = {"set_endpoint": [], "reconnect": 0}
    logs = []

    class _Link(object):
        def set_endpoint(self, new_host, new_port):
            calls["set_endpoint"].append((new_host, new_port))
            return True

        def reconnect(self):
            calls["reconnect"] += 1
            return True

        def snapshot(self):
            return {"connected": connected}

    gui = SimpleNamespace(
        config=SimpleNamespace(transport="tcp", tcp_host=host, tcp_port=port),
        tcp_host_var=_Var(host),
        tcp_port_var=_Var(str(port)),
        link=_Link(),
        _log=lambda message, level="info": logs.append((message, level)),
    )
    return gui, calls, logs


def test_auto_discovery_same_endpoint_connected_keeps_session():
    gui, calls, logs = _endpoint_gui(connected=True)
    gui._apply_endpoint = RobotGUI._apply_endpoint.__get__(gui, RobotGUI)
    RobotGUI._on_discover_done(gui, ("1.2.3.4", 8080))
    assert calls["set_endpoint"] == [("1.2.3.4", 8080)]
    assert calls["reconnect"] == 0
    assert any("giữ nguyên phiên" in message for message, _ in logs)


def test_auto_discovery_same_endpoint_disconnected_retries():
    gui, calls, logs = _endpoint_gui(connected=False)
    gui._apply_endpoint = RobotGUI._apply_endpoint.__get__(gui, RobotGUI)
    RobotGUI._on_discover_done(gui, ("1.2.3.4", 8080))
    assert calls["set_endpoint"] == [("1.2.3.4", 8080)]
    assert calls["reconnect"] == 1


def test_auto_discovery_changed_endpoint_reconnects_once_via_set_endpoint():
    gui, calls, logs = _endpoint_gui(host="1.2.3.4", port=8080, connected=True)
    gui._apply_endpoint = RobotGUI._apply_endpoint.__get__(gui, RobotGUI)
    RobotGUI._on_discover_done(gui, ("1.2.3.5", 8080))
    assert calls["set_endpoint"] == [("1.2.3.5", 8080)]
    assert calls["reconnect"] == 0
    assert any("Đổi endpoint" in message for message, _ in logs)


def test_manual_reconnect_same_endpoint_still_reconnects():
    gui, calls, logs = _endpoint_gui(connected=True)
    RobotGUI._apply_endpoint(gui)
    assert calls["set_endpoint"] == [("1.2.3.4", 8080)]
    assert calls["reconnect"] == 1


def test_unmap_is_edge_triggered_and_map_clears_hidden_state():
    gui, stops, logs = _focus_gui(mode="rpm")
    root = object()
    gui.root = root

    RobotGUI._on_unmap(gui, SimpleNamespace(widget=root))
    RobotGUI._on_unmap(gui, SimpleNamespace(widget=root))
    assert stops == [True]
    assert logs == [("Tạm dừng (cửa sổ ẩn)", "warn")]
    assert gui._window_hidden is True

    RobotGUI._on_map(gui, SimpleNamespace(widget=root))
    assert gui._window_hidden is False
    RobotGUI._on_unmap(gui, SimpleNamespace(widget=root))
    assert stops == [True, True]
    assert logs == [
        ("Tạm dừng (cửa sổ ẩn)", "warn"),
        ("Tạm dừng (cửa sổ ẩn)", "warn"),
    ]


class _PulseWidget(object):
    def __init__(self):
        self.values = []

    def set(self, value):
        self.values.append(value)


def test_tick_reraises_unexpected_tclerror_when_gui_alive():
    gui, root = _tick_gui()
    gui._widget_alive = RobotGUI._widget_alive
    gui._tick = RobotGUI._tick.__get__(gui, RobotGUI)
    gui.status_var.set = lambda value: (_ for _ in ()).throw(tk.TclError("bad option"))

    with pytest.raises(tk.TclError, match="bad option"):
        RobotGUI._tick(gui)

    assert gui._closed is False
    assert gui._tick_after is None
    assert root.after_calls == []


def test_tick_ends_cleanly_on_tclerror_during_teardown():
    gui, root = _tick_gui()
    gui._widget_alive = RobotGUI._widget_alive
    gui._tick = RobotGUI._tick.__get__(gui, RobotGUI)

    def set_status(value):
        root._alive = False
        raise tk.TclError("application has been destroyed")

    gui.status_var.set = set_status
    RobotGUI._tick(gui)

    assert gui._closed is True
    assert gui._tick_after is None
    assert root.after_calls == []


def _theme_gui(pulse_active=False):
    root = _Root()
    logs = []
    stops = []
    pulse_status = _PulseWidget()
    gui = SimpleNamespace(
        theme_name="light",
        notebook=SimpleNamespace(index=lambda which="current": 1, select=lambda idx: None),
        root=root,
        _tick_after="tick-old",
        _pulse_after_id="pulse-old" if pulse_active else None,
        _toast_after=None,
        _onboarding_after=None,
        _onboarding_window=None,
        _profiles_window=None,
        _profile_list=None,
        _profile_name_var=None,
        _profile_status_var=None,
        _banner_visible=True,
        _chart_cursor_x=1,
        rpm_vars=[1],
        rpm_labels=[1],
        sp_labels=[1],
        wheel_bars=[1],
        _stop_buttons=[object()],
        _pulse_active=pulse_active,
        _pulse_samples=[],
        _pulse_amplitude=0.0,
        _pulse_on_duration=0.0,
        _pulse_metrics=None,
        _pulse_plan=[(1.0, 0.1)] if pulse_active else [],
        pulse_status_var=pulse_status,
        link=SimpleNamespace(stop=lambda: stops.append(True)),
    )
    gui._snapshot_variables = lambda: {}
    gui._restore_variables = lambda variables: None
    gui._build_style = lambda: None
    gui._build_header = lambda: None
    gui._build_banner = lambda: None
    gui._build_body = lambda: None
    gui._build_footer = lambda: None
    gui._build_toast = lambda: None
    gui._render_log = lambda: None
    gui._draw_chart = lambda: None
    gui._draw_pulse_chart = lambda: None
    gui._update_motion_labels = lambda: None
    gui._map_draw_full = lambda: None
    gui._pulse_update_metrics = lambda: None
    gui._log = lambda message, level="info": logs.append((message, level))
    gui._tick = lambda: None
    gui._pulse_stop = RobotGUI._pulse_stop.__get__(gui, RobotGUI)
    return gui, root, logs, stops, pulse_status


def test_apply_theme_stops_active_pulse_safely(monkeypatch):
    import robot_host.gui as gui_mod

    monkeypatch.setattr(gui_mod, "PALETTES", {"light": {}, "dark": {}}, raising=False)
    monkeypatch.setattr(gui_mod, "set_theme", lambda name: None, raising=False)
    monkeypatch.setattr(gui_mod, "current_theme", lambda: "dark", raising=False)
    monkeypatch.setattr(gui_mod, "BG", "bg", raising=False)

    gui, root, logs, stops, pulse_status = _theme_gui(pulse_active=True)
    RobotGUI._apply_theme(gui, "dark")

    assert gui._pulse_active is False
    assert gui._pulse_after_id is None
    assert "pulse-old" in root.after_cancel_calls
    assert stops == [True]
    assert ("Dừng xung", "warn") in logs
    assert "Đã dừng (đổi giao diện)" in pulse_status.values
    assert len([c for c in root.after_calls if c[0] == 50]) == 1
    assert gui._tick_after == [c for c in root.after_calls if c[0] == 50][0][2]
