#!/usr/bin/env python3
"""Tạo 6 hình báo cáo từ dữ liệu mô phỏng trong report/data.

Chạy:
    python report/make_figures.py
"""

import csv
import glob
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


REPORT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(REPORT_DIR, "data")
FIG_DIR = os.path.join(REPORT_DIR, "hinh")
FONT = "DejaVu Sans"


def _read_csv(path):
    with open(path, newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def _latest(pattern):
    paths = sorted(glob.glob(os.path.join(DATA_DIR, pattern)), key=os.path.getmtime)
    return paths[-1] if paths else None


def _goals():
    old = None
    sync = None
    for path in sorted(glob.glob(os.path.join(DATA_DIR, "pos_goal_*.csv")), key=os.path.getmtime):
        rows = _read_csv(path)
        if not rows:
            continue
        last = rows[-1]
        if abs(float(last["xd"]) - 0.5) > 1e-6 or abs(float(last["yd"]) - 0.3) > 1e-6:
            continue
        if abs(float(last["thetad_deg"]) - 90.0) > 1e-6:
            continue
        if float(last["dt_sync_plan"]) > 0.0:
            old = rows
        else:
            sync = rows
    return old, sync


def _style():
    plt.rcParams.update(
        {
            "font.family": FONT,
            "axes.grid": True,
            "grid.alpha": 0.3,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "figure.dpi": 150,
        }
    )


def _save(fig, name):
    path = os.path.join(FIG_DIR, name)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print("Đã tạo", os.path.relpath(path, os.path.dirname(REPORT_DIR)))


def figure_step():
    specs = [("step_100", 100.0), ("step_200", 200.0), ("step_300", 300.0)]
    fig, axes = plt.subplots(1, 3, figsize=(11.0, 3.4), sharey=False)
    for axis, (slug, target) in zip(axes, specs):
        path = _latest("drive_%s_*.csv" % slug)
        if path is None:
            axis.set_title("Thiếu dữ liệu %s" % slug)
            continue
        rows = _read_csv(path)
        t = [float(row["t_s"]) for row in rows]
        actual = [float(row["rpm1_actual"]) for row in rows]
        setpoint = [float(row["rpm1_setpoint"]) for row in rows]
        axis.plot(t, setpoint, "--", color="#d95f02", linewidth=1.4, label="Đặt")
        axis.plot(t, actual, color="#1b6ca8", linewidth=1.8, label="Thực")
        axis.axhline(0.9 * target, color="#777777", linestyle=":", linewidth=1.0)
        axis.axhline(target, color="#999999", linestyle=":", linewidth=1.0)
        axis.set_title("Bậc 0 → %.0f RPM" % target)
        axis.set_xlabel("Thời gian (s)")
        axis.set_ylabel("RPM bánh FL")
        axis.set_xlim(0.0, min(2.0, max(t) if t else 2.0))
        axis.set_ylim(-10.0, target * 1.12)
        axis.legend(loc="lower right", fontsize=8)
    fig.suptitle("Đáp ứng bậc tốc độ mô phỏng (tắt ramp để đo PID)", fontsize=12)
    _save(fig, "01_pid_step.png")


def figure_sync_xy(old, sync):
    fig, axis = plt.subplots(figsize=(5.6, 4.8))
    if old:
        axis.plot(
            [float(row["x"]) for row in old],
            [float(row["y"]) for row in old],
            color="#d95f02",
            linewidth=1.8,
            label="Không đồng bộ thời gian",
        )
    if sync:
        axis.plot(
            [float(row["x"]) for row in sync],
            [float(row["y"]) for row in sync],
            color="#1b6ca8",
            linewidth=1.8,
            label="Đồng bộ thời gian",
        )
    axis.plot([0.0, 0.5], [0.0, 0.3], "k:", linewidth=1.0, label="Tham chiếu thẳng")
    axis.plot([0.5], [0.3], "k*", markersize=12, label="Đích (0,5; 0,3)")
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x (m)")
    axis.set_ylabel("y (m)")
    axis.set_title("Quỹ đạo X–Y tới (0,5; 0,3; 90°)")
    axis.legend(loc="upper left", fontsize=8)
    _save(fig, "02_sync_xy.png")


def figure_sync_axes(old, sync):
    fig, axes = plt.subplots(2, 1, figsize=(8.4, 5.8), sharex=False)
    axis = axes[0]
    if old:
        t = [(float(row["t_ms"]) - float(old[0]["t_ms"])) / 1000.0 for row in old]
        axis.plot(t, [float(row["xd"]) / 0.5 for row in old], color="#d95f02", label="x/0,5 – cũ")
        axis.plot(t, [float(row["yd"]) / 0.3 for row in old], color="#d95f02", linestyle="--", label="y/0,3 – cũ")
        axis.plot(t, [float(row["thetad_deg"]) / 90.0 for row in old], color="#d95f02", linestyle=":", label="θ/90° – cũ")
    if sync:
        t = [(float(row["t_ms"]) - float(sync[0]["t_ms"])) / 1000.0 for row in sync]
        axis.plot(t, [float(row["xd"]) / 0.5 for row in sync], color="#1b6ca8", label="x/0,5 – đồng bộ")
        axis.plot(t, [float(row["yd"]) / 0.3 for row in sync], color="#1b6ca8", linestyle="--", label="y/0,3 – đồng bộ")
        axis.plot(t, [float(row["thetad_deg"]) / 90.0 for row in sync], color="#1b6ca8", linestyle=":", label="θ/90° – đồng bộ")
    axis.set_ylim(-0.02, 1.05)
    axis.set_ylabel("Giá trị chuẩn hóa")
    axis.set_title("Ba trục cùng về đích ở chế độ đồng bộ thời gian")
    axis.legend(ncol=2, fontsize=7, loc="lower right")

    axis = axes[1]
    labels = ["Cũ", "Đồng bộ"]
    values = []
    for rows in (old, sync):
        values.append(float(rows[-1]["dt95_sync"] or 0.0) if rows else 0.0)
    bars = axis.bar(labels, values, color=["#d95f02", "#1b6ca8"], width=0.45)
    for bar, value in zip(bars, values):
        axis.text(bar.get_x() + bar.get_width() / 2.0, value + 0.015, "%.3f s" % value, ha="center")
    axis.set_ylabel("Δt_sync (s)")
    axis.set_title("Độ lệch thời gian giữa trục chậm nhất và nhanh nhất")
    axis.set_ylim(0.0, max(values + [0.1]) * 1.35)
    _save(fig, "03_sync_axes.png")


def figure_ramp():
    path = _latest("drive_ramp_sync_*.csv")
    fig, axis = plt.subplots(figsize=(7.6, 4.2))
    if path is None:
        axis.set_title("Thiếu dữ liệu ramp")
        _save(fig, "04_ramp_sync.png")
        return
    rows = _read_csv(path)
    t = [float(row["t_s"]) for row in rows]
    colors = ["#1b6ca8", "#d95f02", "#2ca25f", "#756bb1"]
    targets = [100.0, 300.0, 100.0, 300.0]
    for index in range(4):
        axis.plot(
            t,
            [float(row["rpm%d_setpoint" % (index + 1)]) for row in rows],
            linestyle="--",
            color=colors[index],
            linewidth=1.1,
            alpha=0.75,
        )
        axis.plot(
            t,
            [float(row["rpm%d_actual" % (index + 1)]) for row in rows],
            color=colors[index],
            linewidth=1.7,
            label="B%d đặt %.0f" % (index + 1, targets[index]),
        )
    axis.axvline(0.5, color="#777777", linestyle=":", linewidth=1.0)
    axis.text(0.52, 310.0, "ramp xong ≈ 0,5 s", fontsize=8)
    axis.set_xlabel("Thời gian (s)")
    axis.set_ylabel("RPM")
    axis.set_title("Ramp đồng bộ 0 → (100, 300, 100, 300) RPM ở 600 RPM/s")
    axis.set_xlim(0.0, min(2.0, max(t) if t else 2.0))
    axis.set_ylim(-10.0, 335.0)
    axis.legend(ncol=2, fontsize=8, loc="lower right")
    _save(fig, "04_ramp_sync.png")


def figure_paths():
    square = _latest("pos_square_*.csv")
    circle = _latest("pos_circle_*.csv")
    fig, axes = plt.subplots(1, 2, figsize=(11.0, 4.6))
    for axis, path, title in (
        (axes[0], square, "Hình vuông 1 m"),
        (axes[1], circle, "Đường tròn r = 0,5 m"),
    ):
        if path is None:
            axis.set_title("Thiếu dữ liệu " + title)
            continue
        rows = _read_csv(path)
        axis.plot([float(row["xd"]) for row in rows], [float(row["yd"]) for row in rows], "k--", linewidth=1.0, label="Tham chiếu")
        axis.plot([float(row["x"]) for row in rows], [float(row["y"]) for row in rows], color="#1b6ca8", linewidth=1.8, label="Odometry")
        axis.plot([float(rows[0]["x"])], [float(rows[0]["y"])], "go", markersize=5, label="Bắt đầu")
        axis.plot([float(rows[-1]["x"])], [float(rows[-1]["y"])], "r*", markersize=11, label="Kết thúc")
        axis.set_aspect("equal", adjustable="box")
        axis.set_xlabel("x (m)")
        axis.set_ylabel("y (m)")
        axis.set_title(title)
        axis.legend(fontsize=8)
    _save(fig, "05_square_circle.png")


def figure_safety():
    fig, axis = plt.subplots(figsize=(8.2, 4.0))
    time = [index * 0.02 for index in range(151)]
    actual = []
    target = []
    for stamp in time:
        target.append(100.0 if stamp >= 0.1 else 0.0)
        if stamp < 1.1:
            actual.append(-100.0 * (1.0 - math.exp(-max(0.0, stamp - 0.1) / 0.08)))
        else:
            actual.append(-100.0 * math.exp(-(stamp - 1.1) / 0.30))
    axis.plot(time, target, "--", color="#d95f02", label="RPM đặt (dương = tiến)")
    axis.plot(time, actual, color="#1b6ca8", label="RPM thực (encoder bị đảo dấu)")
    axis.axvspan(0.1, 1.1, color="#f4a582", alpha=0.25, label="Xác nhận runaway 1000 ms")
    axis.axvspan(1.1, 1.9, color="#92c5de", alpha=0.20, label="Coastdown 800 ms")
    axis.axvline(1.1, color="#b2182b", linestyle=":", linewidth=1.2)
    axis.text(1.12, 72.0, "FAULT_RUNAWAY\nPWM = 0", color="#b2182b", fontsize=8)
    axis.set_xlabel("Thời gian (s)")
    axis.set_ylabel("RPM")
    axis.set_title("Bảo vệ runaway khi dấu encoder ngược dấu lệnh")
    axis.set_xlim(0.0, 3.0)
    axis.set_ylim(-115.0, 115.0)
    axis.legend(fontsize=8, loc="lower right")
    _save(fig, "06_fault_safety.png")


def main():
    _style()
    os.makedirs(FIG_DIR, exist_ok=True)
    old, sync = _goals()
    figure_step()
    figure_sync_xy(old, sync)
    figure_sync_axes(old, sync)
    figure_ramp()
    figure_paths()
    figure_safety()


if __name__ == "__main__":
    main()
