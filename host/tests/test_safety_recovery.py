"""Regression tests cho safety latch sau telemetry stale (Đợt 4A)."""

import time
from types import SimpleNamespace

from robot_host.config import RobotConfig
from robot_host.gui import RobotGUI
from robot_host.kinematics import inverse_kinematics
from robot_host.link import RobotLink
from robot_host.protocol import Telemetry, format_rpm
from robot_host.sim_link import SimulatedLink
from robot_host.tcp_link import TcpLink


class _Event(object):
    def __init__(self, keysym, char=None, widget_class="Button"):
        self.keysym = keysym
        self.char = char if char is not None else keysym
        self.widget = SimpleNamespace(winfo_class=lambda: widget_class)


class _FakeSocket(object):
    def setsockopt(self, *args):
        return None

    def settimeout(self, value):
        return None

    def fileno(self):
        return 42

    def sendall(self, data):
        return None

    def recv(self, size):
        raise TimeoutError("no telemetry in test")

    def shutdown(self, how):
        return None

    def close(self):
        return None


def _telemetry(t_ms=1):
    return Telemetry(t_ms, [0, 0, 0, 0], [0, 0, 0, 0])


def _make_link(cls=RobotLink):
    link = cls(RobotConfig())
    link._update_telemetry(_telemetry())
    return link


def _age_out(link):
    with link._lock:
        link._telemetry_monotonic = time.monotonic() - 10.0


def _velocity_line(link, vx, vy, omega):
    return format_rpm(inverse_kinematics(vx, vy, omega, link.config))


def _peek_commits(link, count):
    lines = []
    for _ in range(count):
        kind, line = link._peek_command()
        lines.append((kind, line))
        link._commit_command(kind, expected_line=line)
    return lines


def test_stale_telemetry_clears_target_and_enters_latch():
    link = _make_link()
    link.operator_set_velocity(0.4, 0.0, 0.0)

    _age_out(link)
    assert link._peek_command() == ("stop", "STOP\n")

    snapshot = link.snapshot()
    assert snapshot["safety_state"] == "STALE_LATCHED"
    assert snapshot["target_velocity"] == (0.0, 0.0, 0.0)
    assert snapshot["target_rpm"] == (0.0, 0.0, 0.0, 0.0)


def test_fresh_telemetry_does_not_resume_old_velocity_target():
    link = _make_link()
    link.operator_set_velocity(0.4, 0.0, 0.0)
    old_line = _velocity_line(link, 0.4, 0.0, 0.0)

    _age_out(link)
    link._peek_command()
    link._update_telemetry(_telemetry(2))

    assert _peek_commits(link, 5) == [("stop", "STOP\n")] * 5
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"
    assert old_line not in [line for _kind, line in _peek_commits(link, 5)]


def test_writer_rate_cannot_resume_latched_robot():
    link = _make_link()
    link.operator_set_rpm(120.0, 0.0, 0.0, 0.0)

    _age_out(link)
    assert link._peek_command() == ("stop", "STOP\n")
    link._update_telemetry(_telemetry(2))

    for kind, line in _peek_commits(link, 20):
        assert kind == "stop"
        assert line == "STOP\n"


def test_zero_command_does_not_resume_but_new_motion_command_does():
    link = _make_link()
    link.operator_set_velocity(0.4, 0.0, 0.0)

    _age_out(link)
    link._peek_command()
    link._update_telemetry(_telemetry(2))
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"

    link.operator_set_velocity(0.0, 0.0, 0.0)
    assert _peek_commits(link, 1) == [("stop", "STOP\n")]
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"

    link.operator_set_velocity(0.3, 0.0, 0.0)
    assert link._peek_command() == ("periodic", _velocity_line(link, 0.3, 0.0, 0.0))
    assert link.snapshot()["safety_state"] == "RESUMED"


def test_pending_rpm_and_manual_targets_are_cleared_by_latch():
    for setter in (
        lambda link: link.operator_set_rpm(90.0, 0.0, 0.0, 0.0),
        lambda link: link.operator_set_manual(1, 0.4),
    ):
        link = _make_link()
        setter(link)

        _age_out(link)
        link._peek_command()
        link._update_telemetry(_telemetry(2))

        snapshot = link.snapshot()
        assert snapshot["target_rpm"] == (0.0, 0.0, 0.0, 0.0)
        assert snapshot["manual"] == (1, 0.0)
        assert link._peek_command() == ("stop", "STOP\n")


def test_stop_during_latch_keeps_latch_and_sends_stop():
    link = _make_link()
    link.operator_set_velocity(0.4, 0.0, 0.0)

    _age_out(link)
    link._peek_command()
    link._update_telemetry(_telemetry(2))

    link.stop()
    assert _peek_commits(link, 3) == [("stop", "STOP\n")] * 3
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"


def test_tcp_reconnect_and_fresh_telemetry_do_not_clear_latch():
    link = _make_link(TcpLink)
    link.operator_set_velocity(0.4, 0.0, 0.0)

    assert link.reconnect() is True
    assert link.snapshot()["safety_state"] == "STALE_LATCHED"

    assert link._publish_socket(_FakeSocket(), link._generation()) is True
    assert link.snapshot()["connected"] is True
    assert link.snapshot()["safety_state"] == "STALE_LATCHED"

    generation = link._current_control_generation()
    link._update_telemetry_for_generation(_telemetry(2), generation)

    assert _peek_commits(link, 5) == [("stop", "STOP\n")] * 5
    assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"


def test_repeated_stale_and_fresh_flapping_keeps_latch():
    link = _make_link()
    link.operator_set_velocity(0.4, 0.0, 0.0)

    for index in (2, 3, 4):
        _age_out(link)
        link._peek_command()
        link._update_telemetry(_telemetry(index))
        assert link.snapshot()["safety_state"] == "WAITING_FOR_OPERATOR"
        assert link._peek_command() == ("stop", "STOP\n")

    link.operator_set_velocity(0.2, 0.0, 0.0)
    assert link.snapshot()["safety_state"] == "RESUMED"


def test_simulated_link_also_clears_motion_target_on_stale():
    link = _make_link(SimulatedLink)
    link.operator_set_velocity(0.4, 0.0, 0.0)

    _age_out(link)
    assert link.telemetry_fresh() is False
    assert link._target_rpms() == [0.0, 0.0, 0.0, 0.0]

    link._update_telemetry(_telemetry(2))
    assert link._target_rpms() == [0.0, 0.0, 0.0, 0.0]

    link.operator_set_velocity(0.3, 0.0, 0.0)
    assert any(abs(value) > 0.0 for value in link._target_rpms())


def _input_gui(directions=None, held=None, blocked=None):
    stops = []
    recomputes = []
    logs = []
    velocities = []
    link = SimpleNamespace(
        operator_set_velocity=lambda *values: velocities.append(values),
        stop=lambda: None,
    )
    gui = SimpleNamespace(
        directions=set() if directions is None else set(directions),
        _held_directions=set() if held is None else set(held),
        _blocked_directions=set() if blocked is None else set(blocked),
        _log=lambda message, level: logs.append((message, level)),
        link=link,
    )

    def recompute():
        recomputes.append(True)
        vx = 1.0 if "forward" in gui.directions else 0.0
        link.operator_set_velocity(vx, 0.0, 0.0)

    gui._recompute = recompute

    def pulse_stop(**kwargs):
        stops.append(kwargs)
        gui._pulse_active = False
        gui._pulse_after_id = None

    gui._pulse_stop = pulse_stop
    gui._direction_for = lambda event: RobotGUI._direction_for(gui, event)
    gui._software_stop = RobotGUI._software_stop.__get__(gui, RobotGUI)
    gui._velocities = velocities
    return gui, recomputes


def test_reset_fault_blocks_held_directions():
    resets = []
    gui = SimpleNamespace(
        directions={"forward"},
        _held_directions={"forward"},
        _blocked_directions=set(),
        _pulse_stop=lambda **kwargs: None,
        link=SimpleNamespace(reset_fault=lambda: resets.append(True)),
        _log=lambda message, level: None,
    )

    RobotGUI._reset_fault(gui)

    assert resets == [True]
    assert gui.directions == set()
    assert gui._blocked_directions == {"forward"}


def test_gui_held_key_auto_repeat_does_not_resume_latch():
    gui, recomputes = _input_gui(directions={"forward"}, held={"forward"})

    RobotGUI._on_safety_latch(gui)
    assert gui.directions == set()
    assert gui._blocked_directions == {"forward"}

    RobotGUI._on_key_press(gui, _Event("w", "w"))
    assert gui.directions == set()
    assert recomputes == []

    RobotGUI._on_key_release(gui, _Event("w", "w"))
    assert gui._held_directions == set()
    assert gui._blocked_directions == set()
    assert gui.directions == set()

    RobotGUI._on_key_press(gui, _Event("w", "w"))
    assert gui.directions == {"forward"}
    assert gui._velocities[-1] == (1.0, 0.0, 0.0)


def test_gui_multiple_held_inputs_cannot_bypass_latch():
    gui, recomputes = _input_gui(
        directions={"forward", "left"},
        held={"forward", "left"},
    )

    RobotGUI._on_safety_latch(gui)
    RobotGUI._on_key_press(gui, _Event("w", "w"))
    RobotGUI._on_key_press(gui, _Event("a", "a"))
    assert gui.directions == set()
    assert recomputes == []

    RobotGUI._on_key_release(gui, _Event("w", "w"))
    RobotGUI._on_key_press(gui, _Event("w", "w"))
    assert gui.directions == {"forward"}
    assert "left" in gui._blocked_directions


def test_gui_latch_stops_active_pulse_without_clearing_latch():
    gui, _ = _input_gui(held={"forward"})
    gui._pulse_active = True
    gui._pulse_after_id = object()

    RobotGUI._on_safety_latch(gui)

    assert gui._pulse_active is False
    assert gui._pulse_after_id is None
    assert gui._blocked_directions == {"forward"}


def test_gui_hide_focus_and_close_do_not_clear_latch():
    states = []
    stops = []
    logs = []
    link = SimpleNamespace(
        snapshot=lambda: {
            "mode": "velocity",
            "target_velocity": (0.0, 0.0, 0.0),
            "safety_state": "WAITING_FOR_OPERATOR",
        },
        stop=lambda: stops.append(True),
    )
    gui = SimpleNamespace(
        directions=set(),
        _pulse_stop=lambda **kwargs: None,
        _log=lambda message, level: logs.append((message, level)),
        link=link,
        _window_hidden=False,
    )
    gui._software_stop = RobotGUI._software_stop.__get__(gui, RobotGUI)

    RobotGUI._on_focus_out(gui, object())
    RobotGUI._on_unmap(gui, object())
    RobotGUI._on_map(gui, object())

    states.append(link.snapshot()["safety_state"])
    assert states == ["WAITING_FOR_OPERATOR"]
    assert stops == [True]
