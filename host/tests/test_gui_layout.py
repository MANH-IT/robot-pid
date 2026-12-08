"""Bố cục 3 cột phải giữ nguyên chiều rộng khi đổi tab, đổi theme và khi số liệu thay đổi.

Lỗi gốc (robot thật, Windows): cột tự co theo nội dung, mỗi khi chuỗi số dài ra
toàn bộ bố cục bị xếp lại và đôi khi bị vẽ chồng 2 lớp.
"""
import time

import pytest

tk = pytest.importorskip("tkinter")


def _make_app():
    from robot_host import gui as G
    from robot_host.config import RobotConfig
    from robot_host.sim_link import SimulatedLink

    try:
        root_probe = tk.Tk()
        root_probe.destroy()
    except tk.TclError:
        pytest.skip("không có màn hình (DISPLAY) để dựng Tk")
    config = RobotConfig()
    link = SimulatedLink(config)
    link.start()
    app = G.RobotGUI(link, config, simulated=True, onboarding=False)
    app.root.geometry("1600x900+0+0")
    return app, link


def _pump(app, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.root.update()
        time.sleep(0.01)


def _column_widths(app):
    body = app.notebook.master.master
    return tuple(widget.winfo_width() for widget in sorted(
        body.grid_slaves(row=0), key=lambda w: int(w.grid_info()["column"])
    ))


def _count_widgets(widget):
    return 1 + sum(_count_widgets(child) for child in widget.winfo_children())


def test_side_columns_keep_fixed_width_and_no_widget_leak():
    app, link = _make_app()
    try:
        _pump(app, 0.8)
        baseline = _column_widths(app)
        widgets = _count_widgets(app.root)
        widths = set()
        for _ in range(3):
            for index in range(5):
                app.notebook.select(index)
                _pump(app, 0.15)
                widths.add(_column_widths(app))
            # chuỗi số dài hơn (odometry, bản đồ) không được làm cột giãn ra
            link.operator_set_velocity(0.6, 0.0, 1.5)
            _pump(app, 0.6)
            link.stop()
            widths.add(_column_widths(app))
        assert all(abs(w[0] - baseline[0]) <= 2 and abs(w[2] - baseline[2]) <= 2 for w in widths), widths
        app._toggle_theme()
        _pump(app, 0.5)
        app._toggle_theme()
        _pump(app, 0.5)
        after = _column_widths(app)
        assert abs(after[0] - baseline[0]) <= 2 and abs(after[2] - baseline[2]) <= 2
        assert _count_widgets(app.root) <= widgets + 5  # đổi theme không làm phình widget
    finally:
        app.root.destroy()
        link.close()
