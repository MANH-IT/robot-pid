"""Giao diện Tkinter điều khiển robot Mecanum."""

import csv
import math
import time
import tkinter as tk
import tkinter.font as tkfont
from collections import deque
from tkinter import filedialog, messagebox, ttk

from .profiles import (
    ProfileError,
    default_path,
    list_profiles,
    load_profile,
    make_profile,
    profiles_dir,
    save_profile,
)
from .odometry_map import (
    MAP_HEADING_OFFSET_DEG,
    MapViewport,
    TrajectoryHistory,
    body_to_world_velocity,
)
from .pulse import analyze_step, build_plan
from .sign_check import (
    SIGN_CHECK_DURATION_S,
    classify as classify_sign_check,
    describe_classified as describe_classified_sign_check,
    describe_proposal as describe_proposal_sign_check,
    propose_masks as propose_sign_check_masks,
    read_masks as read_sign_check_masks,
    summarize as summarize_sign_check,
)
from .theme import PALETTES, contrast_fg
from .ui_prefs import load_prefs, save_prefs

_PALETTE_NAME = "light"

BG = HEADER_BG = PANEL = CARD = CARD_ALT = BORDER = ""
TEXT = MUTED = DIM = ACCENT = ACCENT_HOVER = ACCENT_TEXT = ""
GREEN = GREEN_HOVER = YELLOW = WARN = RED = RED_HOVER = PURPLE = CYAN = ""
INPUT = TROUGH = CHART_BG = NEUTRAL_HOVER = BANNER_BG = ""
WHEEL_COLORS = ()


def set_theme(name):
    """Nạp palette vào biến module; widget mới sẽ dùng màu mới."""
    global _PALETTE_NAME
    _PALETTE_NAME = name if name in PALETTES else "light"
    globals().update(PALETTES[_PALETTE_NAME])


def current_theme():
    return _PALETTE_NAME


set_theme("light")

DIRECTION_KEYS = {
    "w": "forward",
    "s": "back",
    "a": "left",
    "d": "right",
    "q": "ccw",
    "e": "cw",
    "W": "forward",
    "S": "back",
    "A": "left",
    "D": "right",
    "Q": "ccw",
    "E": "cw",
}

# Mã phím ảo Windows (VK_*) của W/S/A/D/Q/E: không đổi theo bộ gõ (Unikey/EVKey
# kiểu Telex biến W thành "ư" nên keysym/char có thể không còn là "w").
WINDOWS_VK_DIRECTIONS = {87: "forward", 83: "back", 65: "left", 68: "right", 81: "ccw", 69: "cw"}
# Ký tự bộ gõ tiếng Việt (Telex) sinh ra khi GIỮ phím lái: w -> ư, aa -> â,
# dd -> đ, ee -> ê. Coi như chính phím đó để không bị dừng giữa chừng.
IME_DIRECTION_CHARS = {
    "ư": "forward", "Ư": "forward",
    "â": "left", "Â": "left",
    "đ": "right", "Đ": "right",
    "ê": "cw", "Ê": "cw",
}


# Chờ (ms) trước khi coi một lần thả phím lái là thật (lọc thả/nhấn giả khi giữ phím).
KEY_RELEASE_DEBOUNCE_MS = 80

# Chiều rộng cố định (px) của cột trái và cột tab bên phải (màn hình >= 1600 px;
# màn hình nhỏ hơn dùng bộ giá trị gọn hơn, xem _side_column_widths()).
LEFT_COLUMN_WIDTH = 300
RIGHT_COLUMN_WIDTH = 500
LEFT_COLUMN_WIDTH_SMALL = 270
RIGHT_COLUMN_WIDTH_SMALL = 450

class RobotGUI(object):
    """Giao diện Tkinter điều khiển robot Mecanum:
    - Hiển thị telemetry, odometry, biểu đồ
    - Điều khiển chuyển động, PWM thủ công, PID online
    - STOP phần mềm gửi lệnh dừng điều khiển, log"""
    def __init__(self, link, config, simulated=False, theme="light", onboarding=True):
        set_theme(theme)
        self.theme_name = current_theme()
        self._prefs = load_prefs()
        self._onboarding_window = None
        self._onboarding_after = None
        self._onboarding_hide_var = None
        self._onboarding = onboarding
        self._profiles_window = None
        self._profile_items = []
        self.link = link
        self.config = config
        self.simulated = simulated
        self.directions = set()
        self._held_directions = set()
        self._blocked_directions = set()
        self._last_safety_state = "NORMAL"
        self.rpm_vars = []
        self.rpm_labels = []
        self.sp_labels = []
        self.wheel_bars = []
        self.history = deque(maxlen=600)
        self.history_times = deque(maxlen=600)
        self.history_setpoints = deque(maxlen=600)
        self._last_telemetry_t = None
        self._last_error = ""
        self._chart_limit = 120.0
        self._chart_windows = (2.0, 5.0, 10.0, 20.0, 30.0)
        self._chart_window_s = 10.0
        self._chart_offset_s = 0.0
        self._chart_paused = False
        self._chart_cursor_x = None
        self._stop_blink = True
        self._stop_button_color = GREEN
        self._stop_buttons = []
        self._pulse_active = False
        self._pulse_after_id = None
        self._pulse_plan = []
        self._pulse_index = 0
        self._pulse_phase_started = 0.0
        self._pulse_samples = []
        self._pulse_on_start = 0.0
        self._pulse_on_duration = 0.0
        self._pulse_amplitude = 0.0
        self._pulse_metrics = None
        self._pulse_plot = []
        self._pulse_total = 0.0
        self._position_last_finished_seq = 0
        self._position_run_seq = -1
        self._position_reference = []
        self._position_goal = None
        self._sign_check_active = False
        self._sign_check_after_id = None
        self._sign_check_results = {}
        self._sign_check_masks = None
        self._telemetry_log = deque(maxlen=60000)
        self._log_entries = deque(maxlen=3000)
        self._banner_visible = False
        self._last_connected = None
        self._last_fresh = False
        self._last_reset_error = ""
        self._toast_after = None
        self._tick_after = None
        self._closed = False
        self._window_hidden = False
        self._trajectory = TrajectoryHistory()
        # Sim xoay -90° để chiều tiến (+x) hiển thị hướng lên; robot thật dùng 0°.
        self._map_view = MapViewport(rotation_deg=-90.0 if self.simulated else 0.0)
        self._map_canvas = None
        self._map_drawn_count = 0
        self._map_fit_pending = False
        self._map_follow = True
        self._map_show_grid = True
        self._map_drag = None
        self._map_drag_moved = False
        self._chart_dirty = True
        self._last_rendered_chart_key = None
        self._last_status_key = None
        self._last_banner_key = None
        self._last_footer_text = None
        self._last_mode_value = None
        self._last_target_text = None
        self._last_pose_key = None
        self._last_distance_m = None
        self._last_odometry_reliable = None
        self._last_map_stats = None
        self._map_needs_draw = True
        self._map_dirty = True

        self.root = tk.Tk()
        self.root.title("Mecanum Control Center")
        self.root.geometry("1260x820")
        self.root.minsize(1120, 720)
        self.root.configure(bg=BG)
        self.root.grid_rowconfigure(2, weight=1)
        self.root.grid_columnconfigure(0, weight=1)
        self._log_filter_var = tk.StringVar(value="Tất cả")
        self._log_follow_var = tk.BooleanVar(value=True)
        self._log_filter_var.trace_add("write", lambda *_: self._render_log())

        families = set(tkfont.families(self.root))
        default_family = tkfont.nametofont("TkDefaultFont").actual("family")
        self.font_family = self._pick_font(
            families,
            (
                "Arial",
                "Segoe UI",
                "Ubuntu",
                "DejaVu Sans",
                "Noto Sans",
                "Liberation Sans",
                "Times New Roman",
            ),
            default_family,
        )
        self.mono_family = self._pick_font(
            families,
            (
                "Consolas",
                "DejaVu Sans Mono",
                "Ubuntu Mono",
                "Noto Sans Mono",
                "Liberation Mono",
                "Courier New",
            ),
            default_family,
        )

        self._build_style()
        self._build_header()
        self._build_banner()
        self._build_body()
        self._build_footer()
        self._build_toast()
        self._bind_keys()
        self._log("Giao diện sẵn sàng")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        if onboarding and not self._prefs.get("onboarding_done"):
            self._onboarding_after = self.root.after(150, self._show_onboarding)
        self._tick_after = self.root.after(50, self._tick)

    @staticmethod
    def _pick_font(families, candidates, fallback):
        """Chọn font đầu tiên có sẵn và hỗ trợ tiếng Việt."""
        return next((name for name in candidates if name in families), fallback)

    def _build_style(self):
        """Thiết lập style Tkinter (theme, màu sắc, font)"""
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        # Popdown của Combobox không theo ttk style, phải set qua option database.
        self.root.option_add("*TCombobox*Listbox.background", INPUT)
        self.root.option_add("*TCombobox*Listbox.foreground", TEXT)
        self.root.option_add("*TCombobox*Listbox.selectBackground", ACCENT)
        self.root.option_add("*TCombobox*Listbox.selectForeground", contrast_fg(ACCENT))
        style.configure(".", font=(self.font_family, 10), background=BG, foreground=TEXT)
        style.configure("TEntry", font=(self.font_family, 10))
        style.configure("TSpinbox", font=(self.font_family, 10))
        style.configure("TScale", font=(self.font_family, 10))
        style.configure("TNotebook", background=BG, borderwidth=0, tabmargins=(0, 0, 0, 0))
        style.configure(
            "TNotebook.Tab",
            background=PANEL,
            foreground=MUTED,
            padding=(16, 9),
            borderwidth=0,
            font=(self.font_family, 9, "bold"),
        )
        style.map(
            "TNotebook.Tab",
            background=[("selected", CARD)],
            foreground=[("selected", TEXT)],
        )
        style.configure(
            "Dark.TEntry",
            fieldbackground=INPUT,
            foreground=TEXT,
            insertcolor=TEXT,
            bordercolor=BORDER,
            lightcolor=BORDER,
            darkcolor=BORDER,
            padding=6,
        )
        style.configure(
            "Dark.TSpinbox",
            fieldbackground=INPUT,
            foreground=TEXT,
            arrowcolor=TEXT,
            bordercolor=BORDER,
            lightcolor=BORDER,
            darkcolor=BORDER,
            padding=6,
        )
        style.configure(
            "Dark.TCombobox",
            fieldbackground=INPUT,
            background=CARD_ALT,
            foreground=TEXT,
            arrowcolor=TEXT,
            bordercolor=BORDER,
            lightcolor=BORDER,
            darkcolor=BORDER,
            padding=4,
        )
        style.configure(
            "Vertical.TScrollbar",
            background=CARD_ALT,
            troughcolor=PANEL,
            bordercolor=BORDER,
            arrowcolor=MUTED,
        )

    def _label(self, parent, text, size=10, color=TEXT, bold=False, mono=False, bg=None, **kwargs):
        """Tạo label Tkinter với font và màu sắc.

        Cỡ chữ tối thiểu là 9 pt để đảm bảo khả năng đọc (WCAG)."""
        family = self.mono_family if mono else self.font_family
        weight = "bold" if bold else "normal"
        size = max(int(size), 9)
        if bg is None:
            try:
                bg = parent.cget("bg")
            except tk.TclError:
                bg = BG
        return tk.Label(
            parent,
            text=text,
            bg=bg,
            fg=color,
            font=(family, size, weight),
            **kwargs
        )

    def _button(self, parent, text, command=None, kind="neutral", size=10, width=None, height=None,
                bold=True, padx=12, pady=7, **kwargs):
        """Tạo button Tkinter với palette màu"""
        palettes = {
            "neutral": (CARD_ALT, NEUTRAL_HOVER),
            "accent": (ACCENT, ACCENT_HOVER),
            "danger": (RED, RED_HOVER),
            "success": (GREEN, GREEN_HOVER),
        }
        normal, hover = palettes.get(kind, palettes["neutral"])
        # Chọn chữ trắng/đậm theo nền để luôn đạt tương phản, kể cả dark mode.
        foreground = contrast_fg(normal)
        size = max(int(size), 9)
        options = dict(
            text=text,
            command=command,
            bg=normal,
            fg=foreground,
            activebackground=hover,
            activeforeground=foreground,
            relief="flat",
            bd=0,
            highlightthickness=0,
            cursor="hand2",
            font=(self.font_family, size, "bold" if bold else "normal"),
            padx=padx,
            pady=pady,
        )
        if width is not None:
            options["width"] = width
        if height is not None:
            options["height"] = height
        options.update(kwargs)
        button = tk.Button(parent, **options)
        button.bind("<Enter>", lambda event: button.configure(bg=hover), add="+")
        button.bind("<Leave>", lambda event: button.configure(bg=normal), add="+")
        return button

    def _hold_button(self, parent, text, name, kind="neutral", **kwargs):
        """Tạo button giữ nút (hold) cho điều khiển chuyển động"""
        button = self._button(parent, text, command=None, kind=kind, **kwargs)
        button.bind("<ButtonPress-1>", lambda event, n=name: self._press(n), add="+")
        button.bind("<ButtonRelease-1>", lambda event, n=name: self._release(n), add="+")
        button.bind("<Leave>", lambda event, n=name: self._release(n), add="+")
        return button

    def _card(self, parent, title, subtitle=None, accent=None):
        """Tạo khung card với tiêu đề và subtitle"""
        outer = tk.Frame(parent, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
        head = tk.Frame(outer, bg=CARD)
        head.pack(fill="x", padx=14, pady=(10, 0))
        bar_color = accent if accent else ACCENT
        tk.Frame(head, bg=bar_color, width=3, height=14).pack(side="left", padx=(0, 8))
        self._label(head, title, size=10, bold=True).pack(side="left")
        if subtitle:
            self._label(head, subtitle, size=8, color=MUTED).pack(side="right")
        body = tk.Frame(outer, bg=CARD)
        body.pack(fill="both", expand=True, padx=14, pady=(10, 10))
        return outer, body

    def _build_header(self):
        """Xây dựng header: logo, status, nút STOP phần mềm"""
        header = tk.Frame(self.root, bg=HEADER_BG, height=76)
        header.grid(row=0, column=0, sticky="ew")
        header.grid_propagate(False)
        tk.Frame(header, bg=ACCENT, height=2).pack(fill="x", side="bottom")

        inner = tk.Frame(header, bg=HEADER_BG)
        inner.pack(fill="both", expand=True, padx=18, pady=10)

        brand = tk.Frame(inner, bg=HEADER_BG)
        brand.pack(side="left")
        self._label(brand, "MECANUM // PID", size=18, bold=True, bg=HEADER_BG).pack(anchor="w")
        self._label(
            brand,
            "STM32F103  ·  4× JGB37-520  ·  4× BTS7960",
            size=8,
            color=MUTED,
            bg=HEADER_BG,
        ).pack(anchor="w")

        status = tk.Frame(inner, bg=HEADER_BG)
        status.pack(side="left", padx=(36, 0))
        line = tk.Frame(status, bg=HEADER_BG)
        line.pack(anchor="w")
        self.status_dot = tk.Canvas(line, width=12, height=12, bg=HEADER_BG, highlightthickness=0)
        self.status_dot.pack(side="left", padx=(0, 7))
        self._status_dot_id = self.status_dot.create_oval(2, 2, 10, 10, fill=MUTED, outline="")
        self.status_var = tk.StringVar(value="Đang khởi tạo...")
        self.pin_var = tk.StringVar(value="Pin: --V")
        self.status_label = tk.Label(
            line,
            textvariable=self.status_var,
            bg=HEADER_BG,
            fg=MUTED,
            font=(self.font_family, 10, "bold"),
        )
        self.status_label.pack(side="left")
        self.pin_label = tk.Label(
            line,
            textvariable=self.pin_var,
            bg=HEADER_BG,
            fg=MUTED,
            font=(self.font_family, 9),
        )
        self.pin_label.pack(side="left", padx=(8, 0))
        self.age_var = tk.StringVar(value="telemetry --")
        self.age_label = self._label(
            line, "", size=9, color=DIM, bg=HEADER_BG, textvariable=self.age_var
        )
        self.age_label.pack(side="left", padx=(12, 0))

        badges = tk.Frame(status, bg=HEADER_BG)
        badges.pack(anchor="w", pady=(5, 0))
        self.mode_var = tk.StringVar(value="VẬN TỐC")
        self.mode_badge = tk.Label(
            badges,
            textvariable=self.mode_var,
            bg=CARD_ALT,
            fg=ACCENT_TEXT,
            padx=10,
            pady=3,
            font=(self.font_family, 9, "bold"),
        )
        self.mode_badge.pack(side="left")
        transport_bg = YELLOW if self.simulated else GREEN
        self.transport_badge = tk.Label(
            badges,
            text=self.config.transport_label,
            bg=transport_bg,
            fg=contrast_fg(transport_bg),
            padx=10,
            pady=3,
            font=(self.font_family, 9, "bold"),
        )
        self.transport_badge.pack(side="left", padx=(8, 0))

        self._button(
            inner,
            "RESET FAULT",
            self._reset_fault,
            kind="neutral",
            size=10,
            width=12,
            pady=11,
        ).pack(side="right", padx=(0, 8))
        stop_button = self._button(
            inner,
            "STOP",
            self._software_stop,
            kind="danger",
            size=12,
            width=12,
            pady=11,
        )
        stop_button.pack(side="right")
        self._stop_buttons.append(stop_button)
        self.theme_button = self._button(
            inner,
            self._theme_button_text(),
            self._toggle_theme,
            size=9,
            padx=10,
            pady=9,
        )
        self.theme_button.pack(side="right", padx=(0, 8))
        self._button(
            inner, "HỒ SƠ", self._open_profiles, size=9, padx=10, pady=9
        ).pack(side="right", padx=(0, 8))

    def _build_banner(self):
        """Banner cảnh báo mất kết nối / telemetry cũ."""
        self._banner_bg = BANNER_BG
        self._banner_visible = False
        self.banner = tk.Frame(
            self.root, bg=self._banner_bg, highlightbackground=WARN, highlightthickness=1
        )
        self.banner.grid(row=1, column=0, sticky="ew", padx=16, pady=(8, 0))
        self.banner.grid_remove()

        inner = tk.Frame(self.banner, bg=self._banner_bg)
        inner.pack(fill="x", padx=12, pady=8)
        dot = tk.Canvas(
            inner, width=12, height=12, bg=self._banner_bg, highlightthickness=0
        )
        dot.pack(side="left")
        dot.create_oval(2, 2, 10, 10, fill=WARN, outline="")
        self.banner_var = tk.StringVar(value="")
        tk.Label(
            inner,
            textvariable=self.banner_var,
            bg=self._banner_bg,
            fg=TEXT,
            font=(self.font_family, 9, "bold"),
            anchor="w",
            justify="left",
        ).pack(side="left", padx=(8, 12), fill="x", expand=True)

    def _set_banner(self, text):
        """Hiện/ẩn banner; chỉ cập nhật widget khi trạng thái đổi để tránh nhấp nháy."""
        if text:
            if not self._banner_visible:
                self.banner.grid()
                self._banner_visible = True
            self.banner_var.set(text)
        elif self._banner_visible:
            self.banner.grid_remove()
            self._banner_visible = False

    def _build_toast(self):
        """Toast nổi ở góc dưới-phải cho các sự kiện kết nối."""
        self.toast = tk.Label(
            self.root,
            text="",
            bg=TEXT,
            fg=contrast_fg(TEXT),
            font=(self.font_family, 9, "bold"),
            padx=14,
            pady=8,
        )

    def _toast(self, message, kind="info", duration_ms=3000):
        """Hiện thông báo tạm thời (info/success/warn/error)."""
        backgrounds = {
            "info": TEXT,
            "success": GREEN,
            "warn": WARN,
            "error": RED,
        }
        bg = backgrounds.get(kind, backgrounds["info"])
        self.toast.configure(text=message, bg=bg, fg=contrast_fg(bg))
        self.toast.place(relx=1.0, rely=1.0, anchor="se", x=-18, y=-18)
        self.toast.lift()
        if self._toast_after is not None:
            self.root.after_cancel(self._toast_after)
        self._toast_after = self.root.after(duration_ms, self._hide_toast)

    def _hide_toast(self):
        self._toast_after = None
        self.toast.place_forget()


    def _theme_button_text(self):
        return "NỀN TỐI" if self.theme_name == "light" else "NỀN SÁNG"

    def _toggle_theme(self):
        """Chuyển light/dark và dựng lại widget, giữ nguyên giá trị UI."""
        name = "dark" if self.theme_name == "light" else "light"
        self._apply_theme(name)
        label = "Tối" if name == "dark" else "Sáng"
        self._log("Đã chuyển giao diện: %s" % label)
        self._toast("Giao diện: %s" % label, "info")

    def _show_onboarding(self):
        """Hiện hướng dẫn 3 bước trong cửa sổ modal (lần chạy đầu)."""
        self._onboarding_after = None
        if self._onboarding_window is not None:
            try:
                if self._onboarding_window.winfo_exists():
                    self._onboarding_window.lift()
                    return
            except tk.TclError:
                pass

        window = tk.Toplevel(self.root)
        self._onboarding_window = window
        window.title("Bắt đầu nhanh")
        window.configure(bg=BG)
        window.resizable(False, False)
        window.transient(self.root)
        window.protocol("WM_DELETE_WINDOW", self._close_onboarding)
        window.bind("<Escape>", lambda event: self._close_onboarding())

        shell = tk.Frame(window, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
        shell.pack(fill="both", expand=True, padx=1, pady=1)
        head = tk.Frame(shell, bg=CARD)
        head.pack(fill="x", padx=22, pady=(18, 4))
        tk.Frame(head, bg=ACCENT, width=3, height=18).pack(side="left", padx=(0, 10))
        self._label(
            head, "Chào mừng tới Mecanum Control Center", size=14, bold=True
        ).pack(side="left")
        self._label(
            shell,
            "Ba bước để chạy robot an toàn.",
            size=9,
            color=MUTED,
        ).pack(anchor="w", padx=22, pady=(0, 14))

        steps = (
            (
                "Kết nối robot",
                "Chọn USB-UART hoặc chạy mô phỏng ở thẻ KẾT NỐI; "
                "banner trên cùng báo trạng thái và telemetry cũ.",
            ),
            (
                "Lái bằng bàn phím",
                "W/S tiến-lùi, A/D đi ngang, Q/E xoay. Thả phím để dừng; "
                "slider Tịnh tiến/Xoay đổi tốc độ.",
            ),
            (
                "Dừng điều khiển (STOP)",
                "Nhấn Space hoặc nút STOP đỏ để gửi lệnh dừng điều khiển. "
                "Robot cũng tự dừng khi mất telemetry quá 500 ms. "
                "Robot chưa có E-STOP vật lý cắt nguồn động cơ.",
            ),
        )
        for number, (title, description) in enumerate(steps, 1):
            row = tk.Frame(shell, bg=CARD)
            row.pack(fill="x", padx=22, pady=5)
            tk.Label(
                row,
                text=str(number),
                bg=CARD_ALT,
                fg=ACCENT_TEXT,
                width=2,
                font=(self.font_family, 10, "bold"),
            ).pack(side="left", anchor="n", pady=1)
            text = tk.Frame(row, bg=CARD)
            text.pack(side="left", padx=(10, 0), fill="x", expand=True)
            self._label(text, title, size=10, bold=True).pack(anchor="w")
            self._label(
                text,
                description,
                size=9,
                color=MUTED,
                wraplength=380,
                justify="left",
            ).pack(anchor="w", pady=(2, 0))

        self._onboarding_hide_var = tk.BooleanVar(value=True)
        tk.Checkbutton(
            shell,
            text="Không hiện lại lần sau",
            variable=self._onboarding_hide_var,
            bg=CARD,
            fg=TEXT,
            activebackground=CARD,
            activeforeground=TEXT,
            selectcolor=INPUT,
            font=(self.font_family, 9),
            anchor="w",
        ).pack(fill="x", padx=18, pady=(14, 0))

        actions = tk.Frame(shell, bg=CARD)
        actions.pack(fill="x", padx=22, pady=(12, 18))
        self._button(
            actions, "Bỏ qua", self._close_onboarding, size=9, padx=14, pady=7
        ).pack(side="right")
        self._button(
            actions,
            "Bắt đầu",
            self._close_onboarding,
            kind="accent",
            size=10,
            padx=16,
            pady=7,
        ).pack(side="right", padx=(0, 8))

        window.update_idletasks()
        width = window.winfo_reqwidth()
        height = window.winfo_reqheight()
        x = self.root.winfo_rootx() + max((self.root.winfo_width() - width) // 2, 0)
        y = self.root.winfo_rooty() + max((self.root.winfo_height() - height) // 2, 0)
        window.geometry("+%d+%d" % (x, y))
        window.after(50, self._grab_onboarding)

    def _grab_onboarding(self):
        window = self._onboarding_window
        if window is None:
            return
        try:
            window.grab_set()
            window.focus_set()
        except tk.TclError:
            pass

    def _close_onboarding(self):
        if self._onboarding_after is not None:
            try:
                self.root.after_cancel(self._onboarding_after)
            except tk.TclError:
                pass
            self._onboarding_after = None
        hide = False
        if self._onboarding_hide_var is not None:
            try:
                hide = bool(self._onboarding_hide_var.get())
            except tk.TclError:
                pass
        window, self._onboarding_window = self._onboarding_window, None
        if window is not None:
            try:
                window.grab_release()
            except tk.TclError:
                pass
            window.destroy()
        if hide and not self._prefs.get("onboarding_done"):
            self._prefs["onboarding_done"] = True
            if not save_prefs(self._prefs):
                self._log("Không lưu được tuỳ chọn giao diện", "warn")

    def _open_profiles(self):
        """Mở cửa sổ quản lý hồ sơ cấu hình."""
        if self._profiles_window is not None:
            try:
                self._profiles_window.lift()
                return
            except tk.TclError:
                self._profiles_window = None

        directory = profiles_dir()
        try:
            directory.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self._log("Không tạo được thư mục hồ sơ: %s" % exc, "error")
            self._toast("Không tạo được thư mục hồ sơ", "error")
            return

        window = tk.Toplevel(self.root)
        self._profiles_window = window
        window.title("Hồ sơ cấu hình")
        window.configure(bg=BG)
        window.resizable(False, False)
        window.transient(self.root)
        window.protocol("WM_DELETE_WINDOW", self._close_profiles)
        window.bind("<Escape>", lambda event: self._close_profiles())

        shell = tk.Frame(window, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
        shell.pack(fill="both", expand=True, padx=1, pady=1)
        head = tk.Frame(shell, bg=CARD)
        head.pack(fill="x", padx=22, pady=(18, 4))
        tk.Frame(head, bg=ACCENT, width=3, height=18).pack(side="left", padx=(0, 10))
        self._label(head, "Hồ sơ cấu hình", size=14, bold=True).pack(side="left")
        self._label(
            shell,
            "Lưu và khôi phục PID, dead-zone, tốc độ và giao diện.",
            size=9,
            color=MUTED,
        ).pack(anchor="w", padx=22, pady=(0, 12))

        self._label(
            shell, "Hồ sơ đã lưu", size=9, color=MUTED
        ).pack(anchor="w", padx=22)
        list_frame = tk.Frame(shell, bg=CARD)
        list_frame.pack(fill="x", padx=22, pady=(4, 10))
        self._profile_list = tk.Listbox(
            list_frame,
            height=8,
            bg=INPUT,
            fg=TEXT,
            relief="flat",
            bd=0,
            highlightbackground=BORDER,
            highlightthickness=1,
            selectbackground=ACCENT,
            selectforeground=contrast_fg(ACCENT),
            activestyle="none",
            exportselection=False,
            font=(self.font_family, 10),
        )
        scroll = ttk.Scrollbar(
            list_frame, orient="vertical", command=self._profile_list.yview
        )
        self._profile_list.configure(yscrollcommand=scroll.set)
        self._profile_list.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        self._profile_list.bind("<<ListboxSelect>>", self._profile_selected)
        self._profile_list.bind("<Double-Button-1>", lambda event: self._profile_load())

        name_row = tk.Frame(shell, bg=CARD)
        name_row.pack(fill="x", padx=22, pady=(0, 8))
        self._label(name_row, "Tên hồ sơ", size=9, color=MUTED).pack(side="left")
        self._profile_name_var = tk.StringVar(
            value="Hồ sơ " + time.strftime("%d-%m %H:%M")
        )
        ttk.Entry(
            name_row,
            textvariable=self._profile_name_var,
            style="Dark.TEntry",
        ).pack(side="left", fill="x", expand=True, padx=(10, 0))

        self._profile_status_var = tk.StringVar(value="")
        self._label(
            shell,
            "",
            size=9,
            color=MUTED,
            textvariable=self._profile_status_var,
            wraplength=430,
            justify="left",
        ).pack(anchor="w", padx=22, pady=(2, 0))

        actions = tk.Frame(shell, bg=CARD)
        actions.pack(fill="x", padx=22, pady=(12, 18))
        self._button(
            actions, "Lưu", self._profile_save, kind="accent", size=9, padx=14, pady=6
        ).pack(side="left")
        self._button(
            actions, "Nạp", self._profile_load, size=9, padx=14, pady=6
        ).pack(side="left", padx=(6, 0))
        self._button(
            actions,
            "Xóa",
            self._profile_delete,
            kind="danger",
            size=9,
            padx=14,
            pady=6,
        ).pack(side="left", padx=(6, 0))
        self._button(
            actions, "Đóng", self._close_profiles, size=9, padx=14, pady=6
        ).pack(side="right")

        self._refresh_profiles()
        window.update_idletasks()
        width = window.winfo_reqwidth()
        height = window.winfo_reqheight()
        x = self.root.winfo_rootx() + max((self.root.winfo_width() - width) // 2, 0)
        y = self.root.winfo_rooty() + max((self.root.winfo_height() - height) // 2, 0)
        window.geometry("+%d+%d" % (x, y))
        window.after(50, lambda: self._grab_window(window))

    def _grab_window(self, window):
        try:
            if window.winfo_exists():
                window.grab_set()
                window.focus_set()
        except tk.TclError:
            pass

    def _close_profiles(self):
        window, self._profiles_window = self._profiles_window, None
        self._profile_list = None
        self._profile_name_var = None
        self._profile_status_var = None
        if window is None:
            return
        try:
            window.grab_release()
        except tk.TclError:
            pass
        window.destroy()

    def _refresh_profiles(self, select_path=None):
        if self._profile_list is None:
            return
        self._profile_list.delete(0, "end")
        self._profile_items = list_profiles(
            speed_max=self.config.max_linear_speed,
            turn_max=self.config.max_angular_speed,
        )
        for item in self._profile_items:
            self._profile_list.insert("end", item["profile"]["name"])
        if select_path is not None:
            for index, item in enumerate(self._profile_items):
                if str(item["path"]) == str(select_path):
                    self._profile_list.selection_set(index)
                    self._profile_list.see(index)
                    self._profile_selected()
                    break
        if self._profile_items:
            self._profile_status_var.set(
                "%d hồ sơ trong thư mục cấu hình" % len(self._profile_items)
            )
        else:
            self._profile_status_var.set(
                "Chưa có hồ sơ. Nhập tên rồi bấm Lưu."
            )

    def _profile_selected(self):
        selection = self._profile_list.curselection()
        if not selection or selection[0] >= len(self._profile_items):
            return
        profile = self._profile_items[selection[0]]["profile"]
        self._profile_name_var.set(profile["name"])
        saved_at = profile.get("saved_at", "").replace("T", " ")
        self._profile_status_var.set(
            "Đã chọn '%s'%s" % (profile["name"], (" · " + saved_at) if saved_at else "")
        )

    def _selected_profile(self):
        if self._profile_list is None:
            return None
        selection = self._profile_list.curselection()
        if not selection or selection[0] >= len(self._profile_items):
            return None
        return self._profile_items[selection[0]]

    def _profile_save(self):
        if self._profiles_window is None:
            return
        name = " ".join(self._profile_name_var.get().split())
        if not name:
            self._profile_status_var.set("Tên hồ sơ không được để trống")
            return
        home_values = self._home_values()
        if home_values is None:
            self._profile_status_var.set("HOME không hợp lệ")
            return
        try:
            profile = make_profile(
                name=name,
                speed=self.speed_var.get(),
                turn=self.turn_var.get(),
                pid_wheel=self.pid_index_var.get(),
                kp=self.kp_var.get(),
                ki=self.ki_var.get(),
                kd=self.kd_var.get(),
                deadzone_wheel=self.dz_index_var.get(),
                deadzone=self.dz_value_var.get(),
                theme=self.theme_name,
                speed_max=self.config.max_linear_speed,
                turn_max=self.config.max_angular_speed,
                home={
                    "x": home_values[0],
                    "y": home_values[1],
                    "theta_deg": home_values[2],
                },
            )
        except (tk.TclError, ValueError) as exc:
            self._profile_status_var.set(str(exc) or "Giá trị hiện tại không hợp lệ")
            return
        path = default_path(name)
        if path.exists() and not messagebox.askyesno(
            "Ghi đè hồ sơ",
            "Hồ sơ '%s' đã tồn tại. Ghi đè?" % profile["name"],
            parent=self._profiles_window,
        ):
            return
        try:
            save_profile(
                path,
                profile,
                speed_max=self.config.max_linear_speed,
                turn_max=self.config.max_angular_speed,
            )
        except ProfileError as exc:
            self._profile_status_var.set(str(exc))
            self._log(str(exc), "error")
            return
        self._refresh_profiles(select_path=path)
        self._profile_status_var.set("Đã lưu '%s'" % profile["name"])
        self._log("Đã lưu hồ sơ '%s'" % profile["name"])

    def _profile_load(self):
        if self._profiles_window is None:
            return
        item = self._selected_profile()
        if item is None:
            self._profile_status_var.set("Chọn một hồ sơ để nạp")
            return
        try:
            profile = load_profile(
                item["path"],
                speed_max=self.config.max_linear_speed,
                turn_max=self.config.max_angular_speed,
            )
        except ProfileError as exc:
            self._profile_status_var.set(str(exc))
            self._log(str(exc), "error")
            return
        self._close_profiles()
        self._apply_profile(profile)

    def _profile_delete(self):
        if self._profiles_window is None:
            return
        item = self._selected_profile()
        if item is None:
            self._profile_status_var.set("Chọn một hồ sơ để xóa")
            return
        name = item["profile"]["name"]
        if not messagebox.askyesno(
            "Xóa hồ sơ", "Xóa vĩnh viễn hồ sơ '%s'?" % name, parent=self._profiles_window
        ):
            return
        try:
            item["path"].unlink()
        except OSError as exc:
            self._profile_status_var.set("Không xóa được hồ sơ: %s" % exc)
            self._log("Không xóa được hồ sơ: %s" % exc, "error")
            return
        self._refresh_profiles()
        self._profile_status_var.set("Đã xóa '%s'" % name)
        self._log("Đã xóa hồ sơ '%s'" % name)

    def _apply_profile(self, profile):
        motion = profile["motion"]
        pid = profile["pid"]
        deadzone = profile["deadzone"]
        self.speed_var.set(motion["speed"])
        self.turn_var.set(motion["turn"])
        self.pid_index_var.set(pid["wheel"])
        self.kp_var.set(pid["kp"])
        self.ki_var.set(pid["ki"])
        self.kd_var.set(pid["kd"])
        self.dz_index_var.set(deadzone["wheel"])
        self.dz_value_var.set(deadzone["value"])
        home = profile.get("home")
        if home is not None and hasattr(self, "home_x_var"):
            self.home_x_var.set(home["x"])
            self.home_y_var.set(home["y"])
            self.home_theta_var.set(home["theta_deg"])
            self._map_draw_full()
        self._update_motion_labels()
        if self.directions:
            self._recompute()
        self.link.set_pid(pid["wheel"], pid["kp"], pid["ki"], pid["kd"])
        self.link.set_deadzone(deadzone["wheel"], deadzone["value"])
        if profile["theme"] != self.theme_name:
            self._apply_theme(profile["theme"])
        self._log(
            "Đã nạp hồ sơ '%s' · PID B%d · dead-zone B%d = %.3f · %.2f m/s · %.2f rad/s"
            % (
                profile["name"],
                pid["wheel"],
                deadzone["wheel"],
                deadzone["value"],
                motion["speed"],
                motion["turn"],
            )
        )
        self._toast("Đã nạp hồ sơ: %s" % profile["name"], "success")

    def _snapshot_variables(self):
        state = {}
        for name, value in list(self.__dict__.items()):
            if isinstance(value, tk.Variable):
                try:
                    state[name] = value.get()
                except tk.TclError:
                    pass
            elif isinstance(value, (list, tuple)) and any(
                isinstance(item, tk.Variable) for item in value
            ):
                try:
                    state[name] = [
                        item.get() if isinstance(item, tk.Variable) else None
                        for item in value
                    ]
                except tk.TclError:
                    pass
        return state

    def _restore_variables(self, state):
        for name, value in state.items():
            current = getattr(self, name, None)
            if isinstance(current, tk.Variable):
                try:
                    current.set(value)
                except (tk.TclError, ValueError):
                    pass
            elif isinstance(current, (list, tuple)) and isinstance(value, list):
                for variable, saved in zip(current, value):
                    if isinstance(variable, tk.Variable) and saved is not None:
                        try:
                            variable.set(saved)
                        except (tk.TclError, ValueError):
                            pass

    def _apply_theme(self, name):
        """Đổi palette: hủy widget cũ, dựng lại, khôi phục biến/UI state."""
        if name not in PALETTES or name == self.theme_name:
            return
        variables = self._snapshot_variables()
        try:
            tab_index = self.notebook.index("current")
        except (AttributeError, tk.TclError):
            tab_index = 0
        pulse_was_active = bool(getattr(self, "_pulse_active", False))
        for after_attr in ("_tick_after", "_pulse_after_id", "_toast_after", "_onboarding_after"):
            after_id = getattr(self, after_attr, None)
            if after_id is not None:
                try:
                    self.root.after_cancel(after_id)
                except tk.TclError:
                    pass
                setattr(self, after_attr, None)
        if self._onboarding_window is not None:
            try:
                self._onboarding_window.destroy()
            except tk.TclError:
                pass
            self._onboarding_window = None
        if self._profiles_window is not None:
            try:
                self._profiles_window.destroy()
            except tk.TclError:
                pass
            self._profiles_window = None
            self._profile_list = None
            self._profile_name_var = None
            self._profile_status_var = None

        for child in self.root.winfo_children():
            child.destroy()

        set_theme(name)
        self.theme_name = current_theme()
        self._banner_visible = False
        self._chart_cursor_x = None
        # Các list này chứa widget cũ; build lại sẽ append thêm nếu không xóa.
        self.rpm_vars = []
        self.rpm_labels = []
        self.sp_labels = []
        self.wheel_bars = []
        self._stop_buttons = []
        self.root.configure(bg=BG)
        self._build_style()
        self._build_header()
        self._build_banner()
        self._build_body()
        self._build_footer()
        self._build_toast()

        self._restore_variables(variables)
        try:
            self.notebook.select(tab_index)
        except tk.TclError:
            pass
        self._render_log()
        self._draw_chart()
        if self._pulse_plan:
            self._draw_pulse_chart()
        self._update_motion_labels()
        self._map_draw_full()
        self._tick_after = self.root.after(50, self._tick)
        if pulse_was_active:
            self._pulse_stop(status="Đã dừng (đổi giao diện)", send_stop=True)

    def _side_column_widths(self):
        """Độ rộng cột trái/phải: chọn một lần theo màn hình, không đổi khi chạy."""
        try:
            screen = int(self.root.winfo_screenwidth())
        except tk.TclError:
            screen = 1920
        if screen >= 1600:
            return LEFT_COLUMN_WIDTH, RIGHT_COLUMN_WIDTH
        return LEFT_COLUMN_WIDTH_SMALL, RIGHT_COLUMN_WIDTH_SMALL

    def _build_body(self):
        """Xây dựng body: left (connection, motion, odometry), center (drive, telemetry), right (tabs)"""
        body = tk.Frame(self.root, bg=BG)
        body.grid(row=2, column=0, sticky="nsew", padx=16, pady=14)
        body.grid_rowconfigure(0, weight=1)
        # Cột trái/phải có chiều rộng CỐ ĐỊNH, chỉ cột giữa co giãn theo cửa sổ.
        # Nếu để cột tự co theo nội dung, mỗi khi chuỗi số (odometry, bản đồ…)
        # dài ra toàn bộ bố cục bị xếp lại; trên Windows phần cũ đôi khi không
        # được vẽ lại kịp nên thấy giao diện bị "chồng 2 lớp".
        left_width, right_width = self._side_column_widths()
        body.grid_columnconfigure(0, minsize=left_width + 12, weight=0)
        body.grid_columnconfigure(1, weight=1)
        body.grid_columnconfigure(2, minsize=right_width + 12, weight=0)

        left = tk.Frame(body, bg=BG, width=left_width)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        left.pack_propagate(False)
        center = tk.Frame(body, bg=BG)
        center.grid(row=0, column=1, sticky="nsew")
        right = tk.Frame(body, bg=BG, width=right_width)
        right.grid(row=0, column=2, sticky="nsew", padx=(12, 0))
        right.pack_propagate(False)

        self._build_connection_card(left)
        self._build_motion_card(left)
        self._build_odometry_card(left)
        self._build_drive_card(center)
        self._build_telemetry_card(center)

        self.notebook = ttk.Notebook(right)
        self.notebook.pack(fill="both", expand=True)
        calibration_tab = tk.Frame(self.notebook, bg=BG)
        map_tab = tk.Frame(self.notebook, bg=BG)
        position_tab = tk.Frame(self.notebook, bg=BG)
        pulse_tab = tk.Frame(self.notebook, bg=BG)
        log_tab = tk.Frame(self.notebook, bg=BG)
        self.notebook.add(calibration_tab, text="HIỆU CHUẨN")
        self.notebook.add(map_tab, text="BẢN ĐỒ")
        self.notebook.add(position_tab, text="VỊ TRÍ")
        self.notebook.add(pulse_tab, text="XUNG")
        self.notebook.add(log_tab, text="NHẬT KÝ")
        self._build_calibration_tab(calibration_tab)
        self._build_map_tab(map_tab)
        self._build_position_tab(position_tab)
        self._build_pulse_tab(pulse_tab)
        self._build_log_tab(log_tab)

    def _build_connection_card(self, parent):
        """Card kết nối: trạng thái endpoint serial/sim."""
        card, body = self._card(parent, "KẾT NỐI", "robot", accent=CYAN)
        card.pack(fill="x", pady=(0, 12))

        body.columnconfigure(1, weight=1)
        self._label(body, "Địa chỉ", size=8, color=MUTED).grid(
            row=0, column=0, sticky="w", pady=3
        )
        self._label(body, self.config.connection_label, size=9, mono=True).grid(
            row=0, column=1, sticky="e", pady=3
        )

        self._label(body, "Trạng thái", size=8, color=MUTED).grid(
            row=1, column=0, sticky="w", pady=3
        )
        self.conn_state_var = tk.StringVar(value="Đang khởi tạo...")
        self._label(body, "", size=9, mono=True, textvariable=self.conn_state_var).grid(
            row=1, column=1, sticky="e", pady=3
        )
        self._label(body, "Telemetry", size=8, color=MUTED).grid(
            row=2, column=0, sticky="w", pady=3
        )
        self.conn_age_var = tk.StringVar(value="--")
        self._label(body, "", size=9, mono=True, textvariable=self.conn_age_var).grid(
            row=2, column=1, sticky="e", pady=3
        )
        self.conn_error_var = tk.StringVar(value="")
        self._label(
            body,
            "",
            size=8,
            color=RED,
            textvariable=self.conn_error_var,
            wraplength=210,
            justify="left",
        ).grid(row=3, column=0, columnspan=2, sticky="w", pady=(4, 0))

    def _build_motion_card(self, parent):
        """Xây dựng card chuyển động (tốc độ, xoay, phím tắt)"""
        card, body = self._card(parent, "CHUYỂN ĐỘNG", "m/s · rad/s")
        card.pack(fill="x", pady=(0, 10))

        head = tk.Frame(body, bg=CARD)
        head.pack(fill="x")
        self._label(head, "Tịnh tiến", size=9, color=MUTED).pack(side="left")
        self.speed_value_label = self._label(head, "0.40", size=9, mono=True, color=ACCENT_TEXT)
        self.speed_value_label.pack(side="right")
        self.speed_var = tk.DoubleVar(value=0.4)
        speed_scale = tk.Scale(
            body,
            from_=0.05,
            to=self.config.max_linear_speed,
            resolution=0.05,
            orient="horizontal",
            variable=self.speed_var,
            showvalue=False,
            bg=CARD,
            fg=TEXT,
            troughcolor=TROUGH,
            activebackground=ACCENT,
            sliderrelief="flat",
            highlightthickness=0,
            bd=0,
            sliderlength=18,
            width=12,
            command=self._on_scale_changed,
        )
        speed_scale.pack(fill="x", pady=(2, 10))
        speed_scale.bind("<ButtonRelease-1>", self._on_scale_release)

        head = tk.Frame(body, bg=CARD)
        head.pack(fill="x")
        self._label(head, "Xoay", size=9, color=MUTED).pack(side="left")
        self.turn_value_label = self._label(head, "1.00", size=9, mono=True, color=PURPLE)
        self.turn_value_label.pack(side="right")
        self.turn_var = tk.DoubleVar(value=1.0)
        turn_scale = tk.Scale(
            body,
            from_=0.1,
            to=self.config.max_angular_speed,
            resolution=0.1,
            orient="horizontal",
            variable=self.turn_var,
            showvalue=False,
            bg=CARD,
            fg=TEXT,
            troughcolor=TROUGH,
            activebackground=PURPLE,
            sliderrelief="flat",
            highlightthickness=0,
            bd=0,
            sliderlength=18,
            width=12,
            command=self._on_scale_changed,
        )
        turn_scale.pack(fill="x", pady=(2, 10))
        turn_scale.bind("<ButtonRelease-1>", self._on_scale_release)

        presets = tk.Frame(body, bg=CARD)
        presets.pack(fill="x")
        self._label(presets, "Tốc độ", size=8, color=MUTED).pack(side="left")
        for value in (0.2, 0.4, 0.6):
            self._button(
                presets,
                "%.1f" % value,
                command=lambda v=value: self._set_speed_preset(v),
                size=8,
                padx=8,
                pady=3,
            ).pack(side="right", padx=(4, 0))

        self.help_var = tk.StringVar(
            value="W/S tiến lùi · A/D ngang · Q/E xoay · Space dừng"
        )
        self._label(body, "", size=8, color=DIM, textvariable=self.help_var, wraplength=245, justify="left").pack(
            anchor="w", pady=(10, 0)
        )

    def _build_odometry_card(self, parent):
        """Xây dựng card odometry (vị trí, quãng đường, reset)"""
        card, body = self._card(parent, "ODOMETRY", "vị trí")
        card.pack(fill="x")
        self.pose_var = tk.StringVar(value="x 0.000 m   y 0.000 m   θ 0.0°")
        self.distance_var = tk.StringVar(value="quãng đường 0.000 m")
        self._label(body, "", size=9, mono=True, textvariable=self.pose_var).pack(anchor="w")
        self._label(body, "", size=9, mono=True, color=MUTED, textvariable=self.distance_var).pack(
            anchor="w", pady=(4, 0)
        )
        # Thêm dòng hiển thị đơn vị rõ ràng
        self._label(body, "(m cho x,y; deg cho θ)", size=7, color=DIM, bg=CARD_ALT).pack(anchor="w", pady=(4, 0))
        self._button(
            body,
            "Reset odometry",
            command=self._reset_odometry,
            size=8,
            padx=10,
            pady=4,
        ).pack(anchor="w", pady=(10, 0))

    def _build_drive_card(self, parent):
        """Xây dựng card lái xe (nút bấm điều khiển)"""
        card, body = self._card(parent, "LÁI XE", "giữ nút để chạy")
        card.pack(fill="x", pady=(0, 12))

        pad = tk.Frame(body, bg=CARD)
        pad.pack(side="left", padx=(0, 20))
        layout = (
            ("↖", "fwd_left", 0, 0),
            ("↑", "forward", 0, 1),
            ("↗", "fwd_right", 0, 2),
            ("←", "left", 1, 0),
            ("■", "stop", 1, 1),
            ("→", "right", 1, 2),
            ("↙", "back_left", 2, 0),
            ("↓", "back", 2, 1),
            ("↘", "back_right", 2, 2),
        )
        for text, name, row, column in layout:
            if name == "stop":
                button = self._button(
                    pad,
                    "STOP",
                    self._software_stop,
                    kind="danger",
                    size=10,
                    width=5,
                    height=2,
                    pady=4,
                )
            else:
                button = self._hold_button(
                    pad,
                    text,
                    name,
                    size=16,
                    width=4,
                    height=2,
                    pady=2,
                )
            button.grid(row=row, column=column, padx=3, pady=3)
            if name == "stop":
                self._stop_buttons.append(button)

        turns = tk.Frame(body, bg=CARD)
        turns.pack(side="left", fill="x", expand=True)
        self._hold_button(
            turns,
            "↺  Xoay trái",
            "ccw",
            size=10,
            pady=8,
        ).pack(fill="x", pady=(0, 6))
        self._hold_button(
            turns,
            "↻  Xoay phải",
            "cw",
            size=10,
            pady=8,
        ).pack(fill="x")

        info = tk.Frame(turns, bg=CARD_ALT, highlightbackground=BORDER, highlightthickness=1)
        info.pack(fill="x", pady=(12, 0))
        inner = tk.Frame(info, bg=CARD_ALT)
        inner.pack(fill="x", padx=10, pady=8)
        self._label(inner, "LỆNH HIỆN TẠI", size=7, color=MUTED, bg=CARD_ALT).pack(anchor="w")
        self.target_var = tk.StringVar(value="vx 0.00   vy 0.00   ω 0.00")
        self._label(
            inner,
            "",
            size=9,
            mono=True,
            bg=CARD_ALT,
            textvariable=self.target_var,
            wraplength=210,
            justify="left",
        ).pack(anchor="w", pady=(3, 0))

    def _build_telemetry_card(self, parent):
        """Xây dựng card telemetry (RPM, setpoint, biểu đồ)"""
        card, body = self._card(parent, "TELEMETRY", "RPM thực tế / đặt")
        card.pack(fill="both", expand=True)

        tiles = tk.Frame(body, bg=CARD)
        tiles.pack(fill="x")
        names = ("FL", "FR", "RL", "RR")
        for index in range(4):
            tiles.grid_columnconfigure(index, weight=1)
            tile = tk.Frame(tiles, bg=CARD_ALT, highlightbackground=BORDER, highlightthickness=1)
            tile.grid(row=0, column=index, sticky="nsew", padx=(0 if index == 0 else 6, 0))
            inner = tk.Frame(tile, bg=CARD_ALT)
            inner.pack(fill="x", padx=10, pady=(8, 7))
            self._label(inner, names[index], size=8, color=MUTED, bg=CARD_ALT).pack(anchor="w")
            actual = self._label(
                inner,
                "--",
                size=18,
                bold=True,
                mono=True,
                color=WHEEL_COLORS[index],
                bg=CARD_ALT,
            )
            actual.pack(anchor="w", pady=(1, 0))
            setpoint = self._label(inner, "SP --", size=8, mono=True, color=DIM, bg=CARD_ALT)
            setpoint.pack(anchor="w")
            bar = tk.Canvas(inner, height=8, bg=CARD_ALT, highlightthickness=0)
            bar.pack(fill="x", pady=(7, 0))
            self.rpm_labels.append(actual)
            self.sp_labels.append(setpoint)
            self.wheel_bars.append(bar)

        chart_head = tk.Frame(body, bg=CARD)
        chart_head.pack(fill="x", pady=(14, 6))
        self._label(chart_head, "LỊCH SỬ RPM", size=8, color=MUTED).pack(side="left")
        legend = tk.Frame(chart_head, bg=CARD)
        legend.pack(side="right")
        for index, name in enumerate(names):
            item = tk.Frame(legend, bg=CARD)
            item.pack(side="left", padx=(8, 0))
            tk.Frame(item, bg=WHEEL_COLORS[index], width=7, height=7).pack(side="left", padx=(0, 4))
            self._label(item, name, size=7, color=MUTED).pack(side="left")
        self._label(legend, "nét đứt = đặt", size=7, color=DIM).pack(
            side="left", padx=(10, 0)
        )

        tools = tk.Frame(body, bg=CARD)
        tools.pack(fill="x", pady=(0, 4))
        self.chart_pause_button = self._button(
            tools,
            "Tiếp tục" if self._chart_paused else "Tạm dừng",
            self._toggle_chart_pause,
            size=9,
            padx=8,
            pady=3,
        )
        self.chart_pause_button.pack(side="left")
        self._button(
            tools,
            "−",
            lambda: self._chart_zoom(-1),
            size=9,
            width=2,
            padx=2,
            pady=3,
        ).pack(side="left", padx=(6, 0))
        self.chart_window_var = tk.StringVar(value="%gs" % self._chart_window_s)
        self._label(
            tools,
            "",
            size=8,
            color=MUTED,
            textvariable=self.chart_window_var,
            width=4,
        ).pack(side="left")
        self._button(
            tools,
            "+",
            lambda: self._chart_zoom(1),
            size=9,
            width=2,
            padx=2,
            pady=3,
        ).pack(side="left")
        self._button(
            tools,
            "◀",
            lambda: self._chart_pan(False),
            size=9,
            width=2,
            padx=2,
            pady=3,
        ).pack(side="left", padx=(6, 0))
        self._button(
            tools,
            "▶",
            lambda: self._chart_pan(True),
            size=9,
            width=2,
            padx=2,
            pady=3,
        ).pack(side="left", padx=(4, 0))
        self._button(
            tools, "Mới nhất", self._chart_latest, size=9, padx=8, pady=3
        ).pack(side="left", padx=(6, 0))
        self._button(tools, "PNG", self._export_chart_png, size=9, padx=8, pady=3).pack(
            side="right"
        )
        self._button(tools, "CSV", self._export_chart_csv, size=9, padx=8, pady=3).pack(
            side="right", padx=(0, 6)
        )

        self.chart = tk.Canvas(
            body,
            height=170,
            bg=CHART_BG,
            highlightbackground=BORDER,
            highlightthickness=1,
        )
        self.chart.pack(fill="both", expand=True)
        self.chart.bind("<Motion>", self._on_chart_motion)
        self.chart.bind("<Leave>", self._on_chart_leave)
        self.chart_cursor_var = tk.StringVar(
            value="Rê chuột lên đồ thị để đọc RPM"
        )
        self._label(
            body,
            "",
            size=8,
            color=MUTED,
            textvariable=self.chart_cursor_var,
        ).pack(anchor="w", pady=(4, 0))

    def _build_calibration_tab(self, parent):
        """Xây dựng tab hiệu chuẩn (PID, dead-zone, PWM thủ công)"""
        rpm_card, rpm_body = self._card(parent, "RPM TRỰC TIẾP", "4 bánh")
        rpm_card.pack(fill="x", pady=(0, 10))
        for index in range(4):
            row = index // 2
            column = index % 2
            cell = tk.Frame(rpm_body, bg=CARD)
            cell.grid(row=row, column=column, sticky="we", padx=(0, 8), pady=3)
            self._label(cell, "B%d" % (index + 1), size=8, color=MUTED).pack(side="left")
            variable = tk.DoubleVar(value=0.0)
            spin = ttk.Spinbox(
                cell,
                from_=-self.config.max_wheel_rpm,
                to=self.config.max_wheel_rpm,
                increment=5.0,
                textvariable=variable,
                width=9,
                style="Dark.TSpinbox",
            )
            spin.pack(side="right")
            self.rpm_vars.append(variable)
        rpm_body.grid_columnconfigure(0, weight=1)
        rpm_body.grid_columnconfigure(1, weight=1)
        actions = tk.Frame(rpm_body, bg=CARD)
        actions.grid(row=2, column=0, columnspan=2, sticky="w", pady=(8, 0))
        self._button(actions, "Áp dụng", self._apply_rpm, kind="accent", size=9, padx=10, pady=5).pack(
            side="left"
        )
        self._button(actions, "Về 0", self._zero_rpm, size=9, padx=10, pady=5).pack(
            side="left", padx=(6, 0)
        )

        pwm_card, pwm_body = self._card(parent, "PWM THỦ CÔNG", "vòng hở")
        pwm_card.pack(fill="x", pady=(0, 10))
        self.manual_index_var = tk.IntVar(value=1)
        self.manual_duty_var = tk.DoubleVar(value=0.1)
        self._label(pwm_body, "Bánh", size=8, color=MUTED).grid(row=0, column=0, sticky="w")
        ttk.Spinbox(
            pwm_body,
            from_=1,
            to=4,
            textvariable=self.manual_index_var,
            width=5,
            style="Dark.TSpinbox",
        ).grid(row=0, column=1, sticky="w", padx=(6, 14))
        self._label(pwm_body, "Duty", size=8, color=MUTED).grid(row=0, column=2, sticky="w")
        ttk.Spinbox(
            pwm_body,
            from_=-1.0,
            to=1.0,
            increment=0.01,
            textvariable=self.manual_duty_var,
            width=8,
            style="Dark.TSpinbox",
        ).grid(row=0, column=3, sticky="w", padx=(6, 0))
        pwm_actions = tk.Frame(pwm_body, bg=CARD)
        pwm_actions.grid(row=1, column=0, columnspan=4, sticky="w", pady=(8, 0))
        self._button(pwm_actions, "Gửi PWM", self._apply_manual, kind="accent", size=9, padx=10, pady=5).pack(
            side="left"
        )
        self._button(pwm_actions, "Thoát PWM", self._exit_manual, size=9, padx=10, pady=5).pack(
            side="left", padx=(6, 0)
        )

        sign_card, sign_body = self._card(parent, "KIỂM TRA DẤU", "PWM nhỏ + RPM telemetry")
        sign_card.pack(fill="x", pady=(0, 10))
        self.sign_wheel_var = tk.IntVar(value=1)
        self.sign_duty_var = tk.DoubleVar(value=0.15)
        self.sign_status_var = tk.StringVar(value="Sẵn sàng")
        self._label(sign_body, "Bánh", size=8, color=MUTED).grid(row=0, column=0, sticky="w")
        ttk.Spinbox(
            sign_body,
            from_=1,
            to=4,
            textvariable=self.sign_wheel_var,
            width=5,
            style="Dark.TSpinbox",
        ).grid(row=0, column=1, sticky="w", padx=(6, 14))
        self._label(sign_body, "Duty", size=8, color=MUTED).grid(row=0, column=2, sticky="w")
        ttk.Spinbox(
            sign_body,
            from_=-1.0,
            to=1.0,
            increment=0.01,
            textvariable=self.sign_duty_var,
            width=8,
            style="Dark.TSpinbox",
        ).grid(row=0, column=3, sticky="w", padx=(6, 0))
        self._button(
            sign_body,
            "Kiểm tra dấu",
            self._sign_check_start,
            kind="accent",
            size=9,
            padx=10,
            pady=5,
        ).grid(row=1, column=0, columnspan=2, sticky="w", pady=(8, 0))
        self._label(
            sign_body, "", size=8, color=MUTED, textvariable=self.sign_status_var
        ).grid(row=1, column=2, columnspan=2, sticky="w", padx=(8, 0), pady=(8, 0))

        pid_card, pid_body = self._card(parent, "PID ONLINE", "tinh chỉnh")
        pid_card.pack(fill="x", pady=(0, 10))
        self.pid_index_var = tk.IntVar(value=1)
        self.kp_var = tk.DoubleVar(value=0.0035)
        self.ki_var = tk.DoubleVar(value=0.015)
        self.kd_var = tk.DoubleVar(value=0.00015)
        fields = (
            ("Bánh", self.pid_index_var, 1, 4, 1, 0),
            ("Kp", self.kp_var, 0.0, 1.0, 0.0001, 1),
            ("Ki", self.ki_var, 0.0, 1.0, 0.0001, 2),
            ("Kd", self.kd_var, 0.0, 0.1, 0.00001, 3),
        )
        for name, variable, from_value, to_value, increment, column in fields:
            self._label(pid_body, name, size=8, color=MUTED).grid(
                row=0 if column < 2 else 1,
                column=(column % 2) * 2,
                sticky="w",
                pady=3,
            )
            ttk.Spinbox(
                pid_body,
                from_=from_value,
                to=to_value,
                increment=increment,
                textvariable=variable,
                width=10,
                style="Dark.TSpinbox",
            ).grid(
                row=0 if column < 2 else 1,
                column=(column % 2) * 2 + 1,
                sticky="w",
                padx=(6, 10),
                pady=3,
            )
        self._button(
            pid_body,
            "Gửi PID",
            self._apply_pid,
            kind="accent",
            size=9,
            padx=10,
            pady=5,
        ).grid(row=2, column=0, columnspan=2, sticky="w", pady=(8, 0))

        dz_card, dz_body = self._card(parent, "DEAD-ZONE", "bù ma sát")
        dz_card.pack(fill="x")
        self.dz_index_var = tk.IntVar(value=1)
        self.dz_value_var = tk.DoubleVar(value=0.08)
        self._label(dz_body, "Bánh", size=8, color=MUTED).grid(row=0, column=0, sticky="w")
        ttk.Spinbox(
            dz_body,
            from_=1,
            to=4,
            textvariable=self.dz_index_var,
            width=5,
            style="Dark.TSpinbox",
        ).grid(row=0, column=1, sticky="w", padx=(6, 14))
        self._label(dz_body, "Giá trị", size=8, color=MUTED).grid(row=0, column=2, sticky="w")
        ttk.Spinbox(
            dz_body,
            from_=0.0,
            to=0.5,
            increment=0.01,
            textvariable=self.dz_value_var,
            width=8,
            style="Dark.TSpinbox",
        ).grid(row=0, column=3, sticky="w", padx=(6, 0))
        self._button(
            dz_body,
            "Gửi dead-zone",
            self._apply_deadzone,
            kind="accent",
            size=9,
            padx=10,
            pady=5,
        ).grid(row=1, column=0, columnspan=4, sticky="w", pady=(8, 0))

    def _build_position_tab(self, parent):
        """Tab điều khiển vị trí: HOME, đi tới điểm đích và bám quỹ đạo."""
        home_card, home_body = self._card(parent, "HOME / VỊ TRÍ BAN ĐẦU", "x0, y0, θ0")
        home_card.pack(fill="x", pady=(0, 10))
        home_body.grid_columnconfigure(1, weight=1)
        home_body.grid_columnconfigure(3, weight=1)
        self.home_x_var = tk.DoubleVar(value=0.0)
        self.home_y_var = tk.DoubleVar(value=0.0)
        self.home_theta_var = tk.DoubleVar(value=0.0)
        self._label(home_body, "x0 (m)", size=8, color=MUTED).grid(row=0, column=0, sticky="w")
        ttk.Spinbox(
            home_body, from_=-100.0, to=100.0, increment=0.1,
            textvariable=self.home_x_var, width=9, style="Dark.TSpinbox",
        ).grid(row=0, column=1, sticky="w", padx=(6, 12))
        self._label(home_body, "y0 (m)", size=8, color=MUTED).grid(row=0, column=2, sticky="w")
        ttk.Spinbox(
            home_body, from_=-100.0, to=100.0, increment=0.1,
            textvariable=self.home_y_var, width=9, style="Dark.TSpinbox",
        ).grid(row=0, column=3, sticky="w", padx=(6, 0))
        self._label(home_body, "θ0 (°)", size=8, color=MUTED).grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Spinbox(
            home_body, from_=-3600.0, to=3600.0, increment=5.0,
            textvariable=self.home_theta_var, width=9, style="Dark.TSpinbox",
        ).grid(row=1, column=1, sticky="w", padx=(6, 12), pady=(6, 0))

        home_actions = tk.Frame(home_body, bg=CARD)
        home_actions.grid(row=2, column=0, columnspan=4, sticky="w", pady=(10, 0))
        self._button(
            home_actions, "Đặt vị trí ban đầu", self._home_set_initial,
            kind="accent", size=9, padx=9, pady=5,
        ).pack(side="left")
        self._button(
            home_actions, "Đặt HOME tại đây", self._home_use_current,
            size=9, padx=9, pady=5,
        ).pack(side="left", padx=(5, 0))
        self._button(
            home_actions, "Về HOME", self._home_go,
            kind="accent", size=9, padx=9, pady=5,
        ).pack(side="left", padx=(5, 0))
        self.home_on_finish_var = tk.BooleanVar(value=False)
        tk.Checkbutton(
            home_body,
            text="Về HOME khi kết thúc hình vuông/đường tròn",
            variable=self.home_on_finish_var,
            bg=CARD,
            fg=TEXT,
            activebackground=CARD,
            activeforeground=TEXT,
            selectcolor=INPUT,
            font=(self.font_family, 9),
            bd=0,
            highlightthickness=0,
            cursor="hand2",
        ).grid(row=3, column=0, columnspan=4, sticky="w", pady=(6, 0))

        goal_card, goal_body = self._card(parent, "MỤC TIÊU VỊ TRÍ", "cascade host")
        goal_card.pack(fill="x", pady=(0, 10))
        goal_body.grid_columnconfigure(1, weight=1)
        goal_body.grid_columnconfigure(3, weight=1)

        self.pos_x_var = tk.DoubleVar(value=1.0)
        self.pos_y_var = tk.DoubleVar(value=0.0)
        self.pos_theta_var = tk.DoubleVar(value=0.0)
        self.pos_relative_var = tk.BooleanVar(value=False)
        self._label(goal_body, "x_d (m)", size=8, color=MUTED).grid(row=0, column=0, sticky="w")
        ttk.Spinbox(
            goal_body, from_=-100.0, to=100.0, increment=0.1,
            textvariable=self.pos_x_var, width=9, style="Dark.TSpinbox",
        ).grid(row=0, column=1, sticky="w", padx=(6, 12))
        self._label(goal_body, "y_d (m)", size=8, color=MUTED).grid(row=0, column=2, sticky="w")
        ttk.Spinbox(
            goal_body, from_=-100.0, to=100.0, increment=0.1,
            textvariable=self.pos_y_var, width=9, style="Dark.TSpinbox",
        ).grid(row=0, column=3, sticky="w", padx=(6, 0))
        self._label(goal_body, "θ_d (°)", size=8, color=MUTED).grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Spinbox(
            goal_body, from_=-3600.0, to=3600.0, increment=5.0,
            textvariable=self.pos_theta_var, width=9, style="Dark.TSpinbox",
        ).grid(row=1, column=1, sticky="w", padx=(6, 12), pady=(6, 0))
        tk.Checkbutton(
            goal_body,
            text="tương đối",
            variable=self.pos_relative_var,
            bg=CARD,
            fg=TEXT,
            activebackground=CARD,
            activeforeground=TEXT,
            selectcolor=INPUT,
            font=(self.font_family, 9),
            bd=0,
            highlightthickness=0,
            cursor="hand2",
        ).grid(row=1, column=2, columnspan=2, sticky="w", padx=(6, 0), pady=(6, 0))

        actions = tk.Frame(goal_body, bg=CARD)
        actions.grid(row=2, column=0, columnspan=4, sticky="w", pady=(10, 0))
        self._button(actions, "Đi tới", self._position_go, kind="accent", size=9, padx=9, pady=5).pack(side="left")
        self._button(actions, "Hủy", self._position_cancel, kind="danger", size=9, padx=9, pady=5).pack(
            side="left", padx=(5, 0)
        )
        self._button(actions, "Hình vuông 1 m", self._position_square, size=9, padx=9, pady=5).pack(
            side="left", padx=(5, 0)
        )
        self._button(actions, "Đường tròn r=0,5 m", self._position_circle, size=9, padx=9, pady=5).pack(
            side="left", padx=(5, 0)
        )

        tune_card, tune_body = self._card(parent, "THÔNG SỐ VÒNG VỊ TRÍ", "P + feed-forward")
        tune_card.pack(fill="x", pady=(0, 10))
        fields = (
            ("Kpx", "pos_kpx_var", self.config.pos_kpx, 0.0, 20.0, 0.1),
            ("Kpy", "pos_kpy_var", self.config.pos_kpy, 0.0, 20.0, 0.1),
            ("Kpθ", "pos_kp_theta_var", self.config.pos_kp_theta, 0.0, 20.0, 0.1),
            ("v_max", "pos_v_max_var", self.config.pos_v_max, 0.0, self.config.max_linear_speed, 0.05),
            ("ω_max", "pos_omega_max_var", self.config.pos_omega_max, 0.0, self.config.max_angular_speed, 0.1),
            ("eps_pos", "pos_eps_var", self.config.pos_eps, 0.001, 1.0, 0.001),
            ("eps_θ(°)", "pos_eps_theta_var", self.config.pos_eps_theta_deg, 0.1, 90.0, 0.5),
        )
        for index, (title, attr, value, low, high, step) in enumerate(fields):
            row = index // 2
            column = (index % 2) * 2
            self._label(tune_body, title, size=8, color=MUTED).grid(row=row, column=column, sticky="w")
            variable = tk.DoubleVar(value=float(value))
            setattr(self, attr, variable)
            ttk.Spinbox(
                tune_body, from_=low, to=high, increment=step,
                textvariable=variable, width=8, style="Dark.TSpinbox",
            ).grid(row=row, column=column + 1, sticky="w", padx=(6, 12), pady=2)
        self._button(
            tune_body, "Áp dụng", self._apply_position_params, kind="accent", size=9, padx=10, pady=5,
        ).grid(row=(len(fields) + 1) // 2, column=0, columnspan=4, sticky="w", pady=(6, 0))

        status_card, status_body = self._card(parent, "TRẠNG THÁI", "telemetry 25 Hz")
        status_card.pack(fill="both", expand=True)
        self.pos_status_var = tk.StringVar(value="IDLE")
        self.pos_error_var = tk.StringVar(value="ex_r -- · ey_r -- · eθ --")
        self.pos_time_var = tk.StringVar(value="thời gian --")
        self.pos_metrics_var = tk.StringVar(value="Chưa có lần chạy")
        for variable in (self.pos_status_var, self.pos_error_var, self.pos_time_var):
            self._label(status_body, "", size=10, mono=True, textvariable=variable).pack(anchor="w", pady=2)
        self._label(
            status_body, "", size=8, mono=True, color=MUTED, textvariable=self.pos_metrics_var,
        ).pack(anchor="w", pady=(6, 0))

    def _position_number(self, variable, name):
        try:
            value = float(variable.get())
        except (TypeError, ValueError, tk.TclError):
            self._log("VỊ TRÍ: giá trị %s không hợp lệ" % name, level="error")
            return None
        if not math.isfinite(value):
            self._log("VỊ TRÍ: giá trị %s không hợp lệ" % name, level="error")
            return None
        return value

    def _home_values(self, log_errors=False):
        variables = (
            getattr(self, "home_x_var", None),
            getattr(self, "home_y_var", None),
            getattr(self, "home_theta_var", None),
        )
        if any(variable is None for variable in variables):
            return None
        try:
            x, y, theta_deg = (float(variable.get()) for variable in variables)
        except (TypeError, ValueError, tk.TclError):
            if log_errors:
                self._log("HOME: giá trị không hợp lệ", level="error")
            return None
        if not all(math.isfinite(value) for value in (x, y, theta_deg)):
            if log_errors:
                self._log("HOME: giá trị không hợp lệ", level="error")
            return None
        return x, y, theta_deg

    def _home_use_current(self):
        snapshot = self.link.snapshot()
        pose = snapshot["pose"]
        self.home_x_var.set(pose.x)
        self.home_y_var.set(pose.y)
        self.home_theta_var.set(
            math.degrees(math.atan2(math.sin(pose.theta), math.cos(pose.theta)))
        )
        self._log(
            "HOME: đã đặt (%.3f, %.3f) θ=%.1f° theo vị trí hiện tại"
            % (pose.x, pose.y, self.home_theta_var.get()),
            level="success",
        )
        draw_full = getattr(self, "_map_draw_full", None)
        if callable(draw_full) and hasattr(self, "_map_canvas"):
            draw_full()

    def _home_set_initial(self):
        values = self._home_values(log_errors=True)
        if values is None:
            return
        x, y, theta_deg = values
        setter = getattr(self.link, "set_odometry_pose", None)
        if callable(setter):
            setter(x, y, math.radians(theta_deg))
        snapshot = self.link.snapshot()
        pose = snapshot["pose"]
        velocity = snapshot.get("velocity", (0.0, 0.0, 0.0))
        self._trajectory.reset_trail(
            time.monotonic(),
            pose.x,
            pose.y,
            pose.theta,
            velocity[0],
            velocity[1],
            velocity[2],
            distance_m=snapshot.get("distance_m"),
        )
        self._map_draw_full()
        self._log(
            "VỊ TRÍ BAN ĐẦU: (%.3f, %.3f) θ=%.1f°" % (x, y, theta_deg),
            level="success",
        )

    def _home_go(self):
        values = self._home_values(log_errors=True)
        if values is None:
            return
        x, y, theta_deg = values
        release = getattr(self.link, "release_motion_latch", None)
        if callable(release):
            release()
        started = self.link.start_position_goal(
            x, y, math.radians(theta_deg), False
        )
        self._log(
            "HOME: về (%.3f, %.3f) θ=%.1f° %s"
            % (x, y, theta_deg, "đã bắt đầu" if started else "bị từ chối"),
            level="success" if started else "error",
        )
        self._update_position_panel(self.link.position_snapshot().get("position", {}))

    def _reset_odometry(self):
        self.link.reset_odometry()
        if hasattr(self, "home_x_var"):
            self.home_x_var.set(0.0)
            self.home_y_var.set(0.0)
            self.home_theta_var.set(0.0)
        draw_full = getattr(self, "_map_draw_full", None)
        if callable(draw_full) and hasattr(self, "_map_canvas"):
            draw_full()
        self._log("Đã reset odometry và HOME về (0, 0, 0°)", level="warn")

    def _maybe_auto_home(self, metrics):
        variable = getattr(self, "home_on_finish_var", None)
        if variable is None:
            return
        try:
            enabled = bool(variable.get())
        except tk.TclError:
            return
        if not enabled:
            return
        if metrics.get("state") != "REACHED" or metrics.get("kind") not in ("square", "circle"):
            return
        go_home = getattr(self, "_home_go", None)
        if callable(go_home):
            self._log("HOME: tự động về sau quỹ đạo %s" % metrics.get("kind"), level="warn")
            go_home()

    def _position_go(self):
        x = self._position_number(self.pos_x_var, "x_d")
        y = self._position_number(self.pos_y_var, "y_d")
        theta_deg = self._position_number(self.pos_theta_var, "θ_d")
        if None in (x, y, theta_deg):
            return
        release = getattr(self.link, "release_motion_latch", None)
        if callable(release):
            release()
        started = self.link.start_position_goal(
            x, y, math.radians(theta_deg), bool(self.pos_relative_var.get())
        )
        if started:
            self._log("VỊ TRÍ: đi tới (%.3f, %.3f) θ=%.1f°" % (x, y, theta_deg), level="success")
        else:
            self._log("VỊ TRÍ: không bắt được mục tiêu (mất kết nối hoặc safety latch)", level="error")
        self._update_position_panel(self.link.position_snapshot().get("position", {}))

    def _position_cancel(self):
        self.link.cancel_position()
        self._log("VỊ TRÍ: đã hủy mục tiêu", level="warn")
        self._update_position_panel(self.link.position_snapshot().get("position", {}))

    def _position_square(self):
        release = getattr(self.link, "release_motion_latch", None)
        if callable(release):
            release()
        started = self.link.start_position_square()
        self._log(
            "VỊ TRÍ: hình vuông 1 m %s" % ("đã bắt đầu" if started else "bị từ chối"),
            level="success" if started else "error",
        )
        self._update_position_panel(self.link.position_snapshot().get("position", {}))

    def _position_circle(self):
        release = getattr(self.link, "release_motion_latch", None)
        if callable(release):
            release()
        started = self.link.start_position_circle()
        self._log(
            "VỊ TRÍ: đường tròn r=%.2f m %s" % (self.config.pos_circle_radius, "đã bắt đầu" if started else "bị từ chối"),
            level="success" if started else "error",
        )
        self._update_position_panel(self.link.position_snapshot().get("position", {}))

    def _apply_position_params(self):
        names = (
            ("pos_kpx_var", "pos_kpx"),
            ("pos_kpy_var", "pos_kpy"),
            ("pos_kp_theta_var", "pos_kp_theta"),
            ("pos_v_max_var", "pos_v_max"),
            ("pos_omega_max_var", "pos_omega_max"),
            ("pos_eps_var", "pos_eps"),
            ("pos_eps_theta_var", "pos_eps_theta_deg"),
        )
        values = []
        for var_name, config_name in names:
            value = self._position_number(getattr(self, var_name), config_name)
            if value is None:
                return
            values.append((config_name, value))
        for config_name, value in values:
            setattr(self.config, config_name, value)
        self._log("VỊ TRÍ: đã áp dụng thông số vòng ngoài", level="success")

    def _update_position_panel(self, position):
        if not hasattr(self, "pos_status_var"):
            return
        self.pos_status_var.set(str(position.get("state", "IDLE")))
        self.pos_error_var.set(
            "ex_r %+.3f m · ey_r %+.3f m · eθ %+.1f°"
            % (
                float(position.get("ex_r", 0.0)),
                float(position.get("ey_r", 0.0)),
                float(position.get("etheta_deg", 0.0)),
            )
        )
        sync_text = "đồng bộ %s" % ("ON" if position.get("sync_mode") else "OFF")
        metrics = position.get("metrics") or {}
        measured = [metrics.get(key) for key in ("t95_x", "t95_y", "t95_theta")]
        if any(value is not None for value in measured):
            parts = []
            for label, value in zip(("x", "y", "θ"), measured):
                parts.append("%s %s" % (label, "–" if value is None else "%.2f" % float(value)))
            dt95 = metrics.get("dt95_sync")
            sync_text += " · t95 đo: %s · Δt95 %s" % (
                " ".join(parts), "–" if dt95 is None else "%.2f s" % float(dt95)
            )
        self.pos_time_var.set("thời gian %.2f s · %d Hz · %s" % (
            float(position.get("elapsed_s", 0.0)),
            int(1.0 / max(self.config.command_period_s, 1e-6)),
            sync_text,
        ))
        self._position_reference = list(position.get("reference") or [])
        self._position_goal = position.get("goal")

    def _log_position_metrics(self, metrics):
        state = metrics.get("state", "")
        line = (
            "VỊ TRÍ %s: lỗi cuối %.3f m / %.1f°, thời gian %.2f s, vọt lố %.1f%%, RMS tròn %.3f m"
            % (
                state,
                float(metrics.get("final_error_m", 0.0)),
                float(metrics.get("final_error_deg", 0.0)),
                float(metrics.get("elapsed_s", 0.0)),
                float(metrics.get("overshoot_pct", 0.0)),
                float(metrics.get("rms_circle_error_m", 0.0)),
            )
        )
        csv_path = metrics.get("csv_path")
        if csv_path:
            line += " · CSV %s" % csv_path
        self._log(line, level="success" if state == "REACHED" else "warn")
        if hasattr(self, "pos_metrics_var"):
            self.pos_metrics_var.set(line)

    def _build_pulse_tab(self, parent):
        """Tab phát xung bậc thang/xung vuông để đo đáp ứng PID."""
        self.pulse_wheel_var = tk.StringVar(value="Cả 4")
        self.pulse_shape_var = tk.StringVar(value="Bậc thang")
        self.pulse_amp_var = tk.DoubleVar(value=100.0)
        self.pulse_width_var = tk.DoubleVar(value=800.0)
        self.pulse_period_var = tk.DoubleVar(value=1600.0)
        self.pulse_count_var = tk.IntVar(value=1)
        self.pulse_status_var = tk.StringVar(value="Sẵn sàng")
        self.pulse_live_var = tk.StringVar(value="Thực (RPM): --")
        self.pulse_metrics_var = tk.StringVar(value="Chưa có dữ liệu")

        card, body = self._card(parent, "XUNG ĐẦU VÀO", "kích đáp ứng PID")
        card.pack(fill="x", pady=(0, 10))

        self._label(body, "Bánh", size=8, color=MUTED).grid(row=0, column=0, sticky="w", pady=3)
        ttk.Combobox(
            body,
            values=("Cả 4", "Bánh 1", "Bánh 2", "Bánh 3", "Bánh 4"),
            textvariable=self.pulse_wheel_var,
            state="readonly",
            width=9,
            style="Dark.TCombobox",
        ).grid(row=0, column=1, sticky="w", padx=(6, 14), pady=3)
        self._label(body, "Dạng", size=8, color=MUTED).grid(row=0, column=2, sticky="w", pady=3)
        ttk.Combobox(
            body,
            values=("Bậc thang", "Xung vuông"),
            textvariable=self.pulse_shape_var,
            state="readonly",
            width=11,
            style="Dark.TCombobox",
        ).grid(row=0, column=3, sticky="w", padx=(6, 0), pady=3)

        fields = (
            ("Biên độ (RPM)", self.pulse_amp_var, -self.config.max_wheel_rpm, self.config.max_wheel_rpm, 10.0, 0, 0),
            ("Độ rộng ON (ms)", self.pulse_width_var, 10.0, 60000.0, 50.0, 0, 2),
            ("Chu kỳ (ms)", self.pulse_period_var, 20.0, 60000.0, 100.0, 1, 0),
            ("Số xung", self.pulse_count_var, 1, 1000, 1, 1, 2),
        )
        for name, variable, low, high, step, row, column in fields:
            self._label(body, name, size=8, color=MUTED).grid(
                row=row + 1, column=column, sticky="w", pady=3
            )
            ttk.Spinbox(
                body,
                from_=low,
                to=high,
                increment=step,
                textvariable=variable,
                width=9,
                style="Dark.TSpinbox",
            ).grid(row=row + 1, column=column + 1, sticky="w", padx=(6, 8), pady=3)

        actions = tk.Frame(body, bg=CARD)
        actions.grid(row=3, column=0, columnspan=4, sticky="w", pady=(8, 0))
        self._button(
            actions, "Bắt đầu", self._pulse_start, kind="accent", size=9, padx=12, pady=5
        ).pack(side="left")
        self._button(
            actions, "Dừng", self._pulse_stop, kind="danger", size=9, padx=12, pady=5
        ).pack(side="left", padx=(6, 0))

        self._label(
            body,
            "Bậc thang: ON = độ rộng, OFF = độ rộng. Vuông: OFF = chu kỳ - độ rộng.\n"
            "WASD / RPM trực tiếp / PWM / STOP / ẩn cửa sổ đều dừng xung.",
            size=8,
            color=DIM,
            justify="left",
            wraplength=320,
        ).grid(row=4, column=0, columnspan=4, sticky="w", pady=(8, 0))

        chart_card, chart_body = self._card(parent, "ĐÁP ỨNG XUNG", "đích vs thực")
        chart_card.pack(fill="x", pady=(0, 10))
        self.pulse_canvas = tk.Canvas(
            chart_body,
            bg=CHART_BG,
            highlightbackground=BORDER,
            highlightthickness=1,
            width=1,
            height=160,
            bd=0,
        )
        self.pulse_canvas.pack(fill="both", expand=True)
        self.pulse_canvas.bind("<Configure>", lambda _event: self._draw_pulse_chart())

        status_card, status_body = self._card(parent, "TRẠNG THÁI XUNG", "10 ms")
        status_card.pack(fill="x")
        self._label(
            status_body, "", size=9, mono=True, textvariable=self.pulse_status_var
        ).pack(anchor="w")
        self._label(
            status_body,
            "",
            size=8,
            mono=True,
            color=MUTED,
            textvariable=self.pulse_live_var,
            wraplength=320,
            justify="left",
        ).pack(anchor="w", pady=(6, 0))
        self._label(
            status_body,
            "",
            size=8,
            mono=True,
            color=TEXT,
            textvariable=self.pulse_metrics_var,
            wraplength=320,
            justify="left",
        ).pack(anchor="w", pady=(6, 0))
        self._label(
            status_body,
            "Biên độ dương = tiến, âm = lùi. Xem đáp ứng trên biểu đồ RPM.",
            size=8,
            color=DIM,
            wraplength=320,
            justify="left",
        ).pack(anchor="w", pady=(8, 0))

    def _build_log_tab(self, parent):
        """Tab nhật ký: lọc mức, tự cuộn, copy, xuất CSV telemetry."""
        toolbar = tk.Frame(parent, bg=BG)
        toolbar.pack(fill="x", pady=(0, 6))
        self._label(toolbar, "SỰ KIỆN", size=9, bold=True, bg=BG).pack(side="left")
        self._button(toolbar, "Xóa", self._clear_log, size=8, padx=10, pady=3).pack(side="right")
        self._button(toolbar, "Copy", self._copy_log, size=8, padx=10, pady=3).pack(
            side="right", padx=(0, 6)
        )

        toolbar2 = tk.Frame(parent, bg=BG)
        toolbar2.pack(fill="x", pady=(0, 8))
        self._label(toolbar2, "Mức", size=8, color=MUTED).pack(side="left")
        ttk.Combobox(
            toolbar2,
            values=("Tất cả", "Info", "Cảnh báo", "Lỗi"),
            textvariable=self._log_filter_var,
            state="readonly",
            width=9,
            style="Dark.TCombobox",
        ).pack(side="left", padx=(6, 10))
        tk.Checkbutton(
            toolbar2,
            text="Tự cuộn",
            variable=self._log_follow_var,
            bg=BG,
            fg=TEXT,
            activebackground=BG,
            selectcolor=INPUT,
            font=(self.font_family, 9),
        ).pack(side="left")
        self._button(
            toolbar2, "CSV telemetry", self._export_telemetry_csv, size=8, padx=10, pady=3
        ).pack(side="right")

        frame = tk.Frame(parent, bg=BG)
        frame.pack(fill="both", expand=True)
        self.log_text = tk.Text(
            frame,
            bg=INPUT,
            fg=TEXT,
            insertbackground=TEXT,
            relief="flat",
            bd=0,
            highlightbackground=BORDER,
            highlightthickness=1,
            wrap="word",
            font=(self.mono_family, 9),
            width=1,
            height=1,
            padx=8,
            pady=8,
            state="disabled",
            takefocus=0,
        )
        scroll = ttk.Scrollbar(frame, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scroll.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        self.log_text.tag_configure("time", foreground=DIM)
        self.log_text.tag_configure("info", foreground=TEXT)
        self.log_text.tag_configure("warn", foreground=WARN)
        self.log_text.tag_configure("error", foreground=RED)

    def _build_footer(self):
        """Xây dựng footer (tần số lệnh, kết nối)"""
        footer = tk.Frame(self.root, bg=BG)
        footer.grid(row=3, column=0, sticky="ew", padx=18, pady=(0, 10))
        self._label(
            footer,
            "Lệnh 50 Hz  ·  Telemetry 25 Hz  ·  Timeout 500 ms",
            size=8,
            color=DIM,
            bg=BG,
        ).pack(side="left")
        self.footer_var = tk.StringVar(value=self.config.connection_label)
        self._label(footer, "", size=8, color=MUTED, bg=BG, textvariable=self.footer_var).pack(side="right")

    def _on_scale_changed(self, _value):
        """Kéo slider tốc độ/xoay: cập nhật nhãn và áp vận tốc mới ngay."""
        self._update_motion_labels()
        if self.directions:
            self._recompute()

    def _on_scale_release(self, _event):
        """Trả focus về cửa sổ chính sau khi kéo slider để phím WASD hoạt động lại."""
        self.root.focus_set()

    def _set_speed_preset(self, value):
        """Đặt tốc độ từ nút preset và cập nhật nhãn hiển thị."""
        self.speed_var.set(value)
        self._update_motion_labels()
        if self.directions:
            self._recompute()

    def _bind_keys(self):
        """Bind phím tắt (W/A/S/D/Q/E/Space).

        bind_all để phím luôn hoạt động dù focus ở widget con (nút, slider,
        log, Spinbox...), riêng Entry/Text được bỏ qua để không điều khiển robot
        khi đang gõ."""
        self.root.bind_all("<KeyPress>", self._on_key_press)
        self.root.bind_all("<KeyRelease>", self._on_key_release)
        self.root.bind("<FocusOut>", self._on_focus_out)
        self.root.bind("<Unmap>", self._on_unmap)
        self.root.bind("<Map>", self._on_map)

    def _operator_epoch(self):
        link = getattr(self, "link", None)
        getter = getattr(link, "operator_epoch", None)
        return getter() if getter is not None else None

    def _block_held_directions(self):
        blocked = getattr(self, "_blocked_directions", None)
        if blocked is None:
            blocked = set()
            self._blocked_directions = blocked
        held = getattr(self, "_held_directions", None)
        if held is None:
            held = set()
            self._held_directions = held
        blocked.update(held)

    def _on_safety_latch(self):
        RobotGUI._block_held_directions(self)
        self.directions.clear()
        self._pulse_stop(send_stop=False)

    def _on_focus_out(self, _event):
        """Cửa sổ mất focus: dừng mọi chế độ đang điều khiển robot."""
        if getattr(self, "_sign_check_active", False):
            RobotGUI._sign_check_cancel(self, "mất focus")
        RobotGUI._block_held_directions(self)
        if self.directions:
            self._software_stop()
            return
        snapshot = self.link.snapshot()
        position = snapshot.get("position") or {}
        active = bool(position.get("active")) or snapshot["mode"] in ("rpm", "manual") or any(
            abs(value) > 0.0 for value in snapshot["target_velocity"]
        )
        if active:
            self._software_stop()

    def _on_unmap(self, event=None):
        """Cửa sổ bị ẩn/thu nhỏ: dừng cả chuyển động và xung."""
        if getattr(self, "_sign_check_active", False):
            RobotGUI._sign_check_cancel(self, "cửa sổ ẩn")
        if event is not None:
            widget = getattr(event, "widget", None)
            if widget is not None and widget is not getattr(self, "root", None):
                return
        if getattr(self, "_window_hidden", False):
            return
        self._window_hidden = True
        RobotGUI._block_held_directions(self)
        self.directions.clear()
        self._pulse_stop(send_stop=False)
        self.link.stop()
        self._log("Tạm dừng (cửa sổ ẩn)", "warn")

    def _on_map(self, event=None):
        """Cửa sổ hiển thị lại: xóa trạng thái ẩn, không tự chạy lại robot."""
        if event is not None:
            widget = getattr(event, "widget", None)
            if widget is not None and widget is not getattr(self, "root", None):
                return
        self._window_hidden = False

    def _direction_for(self, event):
        """Lấy hướng từ sự kiện phím.

        Dùng keysym (không phụ thuộc Caps Lock/IME/bố cục bàn phím) và chỉ
        fallback sang event.char khi keysym không khớp."""
        direction = DIRECTION_KEYS.get(str(getattr(event, "keysym", "")).lower())
        char = getattr(event, "char", "") or ""
        if direction is None and char:
            direction = DIRECTION_KEYS.get(char.lower()) or IME_DIRECTION_CHARS.get(char)
        is_windows = getattr(self, "_is_windows_keyboard", None)
        if direction is None and callable(is_windows) and is_windows():
            direction = WINDOWS_VK_DIRECTIONS.get(getattr(event, "keycode", None))
        return direction

    def _is_windows_keyboard(self):
        """keycode chỉ là mã VK ổn định trên Windows; X11/macOS dùng mã khác."""
        cached = getattr(self, "_windowing_system", None)
        if cached is None:
            try:
                cached = self.root.tk.call("tk", "windowingsystem")
            except (AttributeError, tk.TclError):
                cached = ""
            try:
                self._windowing_system = cached
            except AttributeError:
                pass
        return cached == "win32"

    @staticmethod
    def _is_text_input_event(event):
        widget = getattr(event, "widget", None)
        if widget is None or not hasattr(widget, "winfo_class"):
            return False
        return widget.winfo_class() in ("Entry", "TEntry", "Text")

    def _on_key_press(self, event):
        """Xử lý phím nhấn: space = STOP phần mềm, W/A/S/D/Q/E = chuyển động"""
        if RobotGUI._is_text_input_event(event):
            return
        if event.keysym.lower() == "space":
            self._software_stop()
            return
        direction = self._direction_for(event)
        if direction:
            # Lần "thả" giả (do tự lặp phím / bộ gõ tiếng Việt) đi kèm lần nhấn lại
            # ngay sau: hủy lệnh thả đang chờ, robot chạy liên tục.
            pending = getattr(self, "_key_release_pending", {})
            after_id = pending.pop(direction, None)
            if after_id is not None:
                try:
                    self.root.after_cancel(after_id)
                except (AttributeError, tk.TclError):
                    pass
                return
            RobotGUI._press(self, direction)

    def _on_key_release(self, event):
        """Xử lý phím thả: chờ KEY_RELEASE_DEBOUNCE_MS rồi mới dừng hướng đó.

        Trên Windows, khi giữ phím đôi khi nhận được cặp KeyRelease/KeyPress giả
        ở giữa (tự lặp phím, Unikey/EVKey). Nếu dừng ngay, setpoint rơi về 0 rồi
        lên lại (robot giật). Nhấn lại trong thời gian chờ thì lệnh thả bị hủy.
        STOP / Space / mất focus vẫn dừng tức thì (không qua đây).
        """
        if RobotGUI._is_text_input_event(event):
            return
        direction = self._direction_for(event)
        if not direction:
            return
        pending = getattr(self, "_key_release_pending", None)
        if pending is None:
            pending = {}
            self._key_release_pending = pending
        if direction in pending:
            return
        root = getattr(self, "root", None)
        if root is None:
            RobotGUI._release(self, direction)
            return

        def _do_release(name=direction):
            pending.pop(name, None)
            RobotGUI._release(self, name)

        try:
            pending[direction] = root.after(KEY_RELEASE_DEBOUNCE_MS, _do_release)
        except tk.TclError:
            RobotGUI._release(self, direction)

    def _press(self, name):
        """Thêm direction vào set và recompute velocity"""
        held = getattr(self, "_held_directions", None)
        if held is None:
            held = set()
            self._held_directions = held
        blocked = getattr(self, "_blocked_directions", None)
        if blocked is None:
            blocked = set()
            self._blocked_directions = blocked
        if name in held:
            return
        held.add(name)
        if name in blocked:
            return
        self._pulse_stop(status="Đã dừng (điều khiển tay)")
        self.directions.add(name)
        self._recompute()

    def _release(self, name):
        """Xóa direction khỏi set và recompute velocity"""
        held = getattr(self, "_held_directions", None)
        was_held = held is not None and name in held
        if held is not None:
            held.discard(name)
        blocked = getattr(self, "_blocked_directions", None)
        if blocked is not None:
            blocked.discard(name)
        if not was_held or name not in self.directions:
            return
        self.directions.discard(name)
        self._recompute()
        if not self.directions:
            self.link.stop(immediate=True)

    def _update_motion_labels(self):
        """Cập nhật label tốc độ và xoay"""
        self.speed_value_label.configure(text="%.2f m/s" % float(self.speed_var.get()))
        self.turn_value_label.configure(text="%.2f rad/s" % float(self.turn_var.get()))

    def _recompute(self, epoch=None):
        """Tính toán velocity từ directions và scale"""
        if "stop" in self.directions:
            self.directions.clear()
        speed = float(self.speed_var.get())
        turn = float(self.turn_var.get())
        vx = 0.0
        vy = 0.0
        omega = 0.0
        if "forward" in self.directions or "fwd_left" in self.directions or "fwd_right" in self.directions:
            vx += speed
        if "back" in self.directions or "back_left" in self.directions or "back_right" in self.directions:
            vx -= speed
        if "left" in self.directions or "fwd_left" in self.directions or "back_left" in self.directions:
            vy += speed
        if "right" in self.directions or "fwd_right" in self.directions or "back_right" in self.directions:
            vy -= speed
        if "ccw" in self.directions:
            omega += turn
        if "cw" in self.directions:
            omega -= turn
        scale = 1.0
        if abs(vx) > 0.0 and abs(vy) > 0.0:
            scale = 1.0 / math.sqrt(2.0)
        if epoch is None:
            self.link.operator_set_velocity(vx * scale, vy * scale, omega)
        else:
            self.link.set_velocity(vx * scale, vy * scale, omega, epoch=epoch)

    def _software_stop(self):
        """Chốt STOP: xóa hướng, dừng xung, gửi STOP lặp tới lệnh chuyển động mới."""
        if getattr(self, "_sign_check_active", False):
            RobotGUI._sign_check_cancel(self, "STOP")
        RobotGUI._block_held_directions(self)
        self.directions.clear()
        self._pulse_stop(send_stop=False)
        self.link.stop()
        self._log("ĐÃ DỪNG — STOP được gửi lặp (không cắt nguồn động cơ)", "warn")

    def _reset_fault(self):
        """Gửi STOP rồi FRST: xóa latch, không tự khởi động lại động cơ."""
        RobotGUI._block_held_directions(self)
        self.directions.clear()
        self._pulse_stop(send_stop=False)
        self.link.reset_fault()
        self._log("RESET FAULT đã gửi (STOP trước FRST)", "warn")

    def _pulse_wheels(self):
        """Danh sách chỉ số bánh (0..3) đang chọn cho xung."""
        selection = self.pulse_wheel_var.get()
        if selection.startswith("Cả"):
            return [0, 1, 2, 3]
        try:
            return [int(selection.rsplit(" ", 1)[-1]) - 1]
        except (ValueError, IndexError):
            return [0]

    def _pulse_build_plan(self):
        """Tạo danh sách (rpm, thời lượng_s) cho các pha ON/OFF."""
        return build_plan(
            self.pulse_amp_var.get(),
            self.pulse_width_var.get(),
            self.pulse_period_var.get(),
            self.pulse_count_var.get(),
            self.pulse_shape_var.get().startswith("Vuông"),
            self.config.max_wheel_rpm,
        )

    def _pulse_apply(self, amplitude):
        """Đặt RPM cho các bánh đã chọn, các bánh khác = 0."""
        rpms = [0.0, 0.0, 0.0, 0.0]
        for index in self._pulse_wheels():
            rpms[index] = amplitude
        self.link.set_rpm(*rpms, epoch=getattr(self, "_pulse_epoch", None))

    def _pulse_start(self):
        """Bắt đầu phát chuỗi xung theo cấu hình."""
        if self._pulse_active:
            return
        if not self.simulated and not self.link.snapshot()["connected"]:
            self.pulse_status_var.set("Chưa kết nối")
            self._log("Chưa kết nối, không phát xung", "error")
            return
        try:
            plan = self._pulse_build_plan()
        except (ValueError, tk.TclError) as exc:
            self.pulse_status_var.set("Lỗi: %s" % exc)
            self._log("Xung: %s" % exc, "error")
            return
        self._pulse_plan = plan
        self._pulse_index = 0
        self._pulse_epoch = RobotGUI._operator_epoch(self)
        self._pulse_active = True
        self._pulse_phase_started = time.monotonic()
        self._pulse_samples = []
        self._pulse_plot = []
        self._pulse_total = sum(duration for _amplitude, duration in plan)
        self._pulse_on_start = self._pulse_phase_started
        self._pulse_on_duration = plan[0][1]
        self._pulse_amplitude = plan[0][0]
        self._pulse_metrics = None
        self.pulse_metrics_var.set("Đang đo đáp ứng...")
        self._draw_pulse_chart()
        self._pulse_apply(plan[0][0])
        total = len(plan) // 2
        self.pulse_status_var.set("Đang chạy xung 1/%d · ON" % total)
        self._log(
            "Bắt đầu %d xung %s, biên độ %.1f RPM"
            % (total, self.pulse_shape_var.get().lower(), float(self.pulse_amp_var.get()))
        )
        if self._pulse_after_id is not None:
            try:
                self.root.after_cancel(self._pulse_after_id)
            except tk.TclError:
                pass
        self._pulse_after_id = self.root.after(10, self._pulse_tick)

    def _pulse_tick(self):
        """Chuyển pha ON/OFF theo đồng hồ monotonic."""
        self._pulse_after_id = None
        if not self._pulse_active:
            return
        now = time.monotonic()
        duration = self._pulse_plan[self._pulse_index][1]
        if now - self._pulse_phase_started >= duration:
            self._pulse_index += 1
            if self._pulse_index >= len(self._pulse_plan):
                self._pulse_finish()
                return
            self._pulse_phase_started = now
            amplitude = self._pulse_plan[self._pulse_index][0]
            self._pulse_apply(amplitude)
            total = len(self._pulse_plan) // 2
            phase = "ON" if amplitude != 0.0 else "OFF"
            self.pulse_status_var.set(
                "Đang chạy xung %d/%d · %s" % (self._pulse_index // 2 + 1, total, phase)
            )
        self._pulse_after_id = self.root.after(10, self._pulse_tick)

    def _pulse_finish(self):
        """Kết thúc chuỗi xung: đưa RPM về 0 và gửi STOP."""
        total = len(self._pulse_plan) // 2
        self._pulse_update_metrics()
        self._pulse_active = False
        self._pulse_after_id = None
        self._pulse_apply(0.0)
        self.link.stop()
        self.pulse_status_var.set("Hoàn tất %d xung" % total)
        self._draw_pulse_chart()
        self._log("Xung hoàn tất (%d xung)" % total)

    def _pulse_stop(self, status="Đã dừng", send_stop=True):
        """Dừng xung hiện tại (nếu có) và tùy chọn gửi STOP."""
        was_active = self._pulse_active
        self._pulse_active = False
        if self._pulse_after_id is not None:
            try:
                self.root.after_cancel(self._pulse_after_id)
            except tk.TclError:
                pass
            self._pulse_after_id = None
        if send_stop and was_active:
            self.link.stop()
        if was_active:
            self._pulse_update_metrics()
            self._draw_pulse_chart()
            self.pulse_status_var.set(status)
            self._log("Dừng xung", "warn")

    def _pulse_update_metrics(self):
        """Tính rise/overshoot/settle/SSE từ các mẫu của pha ON đầu tiên."""
        metrics = analyze_step(self._pulse_samples, self._pulse_amplitude, self._pulse_on_duration)
        self._pulse_metrics = metrics
        if not self._pulse_samples:
            self.pulse_metrics_var.set("Chưa có dữ liệu")
            return
        if metrics is None:
            self.pulse_metrics_var.set("Không đủ mẫu để phân tích")
            return
        rise = (
            "--"
            if metrics["rise_time_ms"] is None
            else "%.0f ms" % metrics["rise_time_ms"]
        )
        self.pulse_metrics_var.set(
            "Rise %s · Overshoot %.1f%% · Settle %.0f ms\nSSE %+.1f RPM · Peak %+.1f RPM"
            % (
                rise,
                metrics["overshoot_pct"],
                metrics["settling_time_ms"],
                metrics["steady_error_rpm"],
                metrics["peak_rpm"],
            )
        )

    def _update_pulse_live(self, telemetry):
        """Cập nhật RPM thực của các bánh đang chọn trên tab XUNG."""
        if telemetry is None:
            self.pulse_live_var.set("Thực (RPM): --")
            return
        parts = [
            "B%d %+.1f" % (index + 1, telemetry.rpm_actual[index])
            for index in self._pulse_wheels()
        ]
        self.pulse_live_var.set("Thực (RPM): " + " · ".join(parts))

    def _apply_rpm(self):
        """Áp dụng RPM từ input fields"""
        try:
            rpms = [float(v.get()) for v in self.rpm_vars]
        except (tk.TclError, ValueError):
            self._log("Giá trị RPM không hợp lệ", "error")
            return
        self._pulse_stop(status="Đã dừng (RPM trực tiếp)")
        self.link.operator_set_rpm(*rpms)
        self._log("RPM đặt: %.1f, %.1f, %.1f, %.1f" % tuple(rpms))

    def _zero_rpm(self):
        """Đặt tất cả RPM về 0"""
        for variable in self.rpm_vars:
            variable.set(0.0)
        self._apply_rpm()

    def _sign_check_start(self):
        if getattr(self, "_sign_check_active", False):
            return
        try:
            wheel = int(self.sign_wheel_var.get())
            duty = float(self.sign_duty_var.get())
        except (tk.TclError, ValueError):
            self._log("Kiểm tra dấu: giá trị không hợp lệ", "error")
            return
        if wheel < 1 or wheel > 4 or not math.isfinite(duty) or duty == 0.0:
            self._log("Kiểm tra dấu: cần bánh 1..4 và duty hữu hạn khác 0", "error")
            return
        if not self.simulated and not self.link.snapshot()["connected"]:
            self._log("Kiểm tra dấu: chưa kết nối", "error")
            return
        release = getattr(self.link, "release_motion_latch", None)
        if callable(release):
            release()
        self._pulse_stop(status="Đã dừng (kiểm tra dấu)", send_stop=False)
        if getattr(self, "_sign_check_masks", None) is None:
            self._sign_check_masks = read_sign_check_masks()
        self._sign_check_active = True
        self._sign_check_wheel = wheel
        self._sign_check_duty = duty
        self._sign_check_samples = []
        self._sign_check_deadline = time.monotonic() + SIGN_CHECK_DURATION_S
        self.sign_status_var.set(
            "Đang chạy B%d duty %.3f trong %.1f s..." % (wheel, duty, SIGN_CHECK_DURATION_S)
        )
        self.link.operator_set_manual(wheel, duty)
        self._log("KIỂM TRA DẤU: B%d duty %.3f" % (wheel, duty), "warn")
        self._sign_check_after_id = self.root.after(50, self._sign_check_poll)

    def _sign_check_poll(self):
        self._sign_check_after_id = None
        if not getattr(self, "_sign_check_active", False):
            return
        telemetry = self.link.snapshot().get("telemetry")
        if telemetry is not None:
            self._sign_check_samples.append(telemetry.rpm_actual[self._sign_check_wheel - 1])
        if time.monotonic() < self._sign_check_deadline:
            self._sign_check_after_id = self.root.after(50, self._sign_check_poll)
            return
        self._sign_check_finish()

    def _sign_check_cancel(self, reason="hủy"):
        """Hủy phép thử đang chạy (STOP, mất focus, đóng cửa sổ)."""
        if not getattr(self, "_sign_check_active", False):
            return False
        self._sign_check_active = False
        if self._sign_check_after_id is not None:
            try:
                self.root.after_cancel(self._sign_check_after_id)
            except tk.TclError:
                pass
            self._sign_check_after_id = None
        self.link.stop()
        self.sign_status_var.set("Đã hủy kiểm tra dấu")
        self._log("KIỂM TRA DẤU: hủy (%s)" % reason, "warn")
        return True

    def _sign_check_finish(self):
        self._sign_check_active = False
        self._sign_check_after_id = None
        self.link.stop()
        wheel = self._sign_check_wheel
        duty = self._sign_check_duty
        samples = self._sign_check_samples
        base = summarize_sign_check(wheel, duty, samples)
        answer = messagebox.askyesnocancel(
            "Kiểm tra dấu B%d" % wheel,
            "B%d: duty %.3f, RPM trung bình %.2f.\n\n"
            "Bánh có quay CÙNG chiều với lệnh không?\n"
            "Có = cùng chiều, Không = ngược chiều, Hủy = bỏ kết quả."
            % (wheel, duty, base["mean_rpm"]),
        )
        if answer is None:
            self.sign_status_var.set("Đã hủy kiểm tra dấu B%d" % wheel)
            self._log("KIỂM TRA DẤU B%d: đã hủy" % wheel, "warn")
            return
        result = classify_sign_check(wheel, duty, samples, answer)
        self._sign_check_results[wheel] = result
        text = describe_classified_sign_check(result)
        self.sign_status_var.set(text)
        self._log("KIỂM TRA DẤU: " + text, "success" if result["ok"] else "error")
        if self._sign_check_masks is None:
            self._sign_check_masks = read_sign_check_masks()
        motor_mask, encoder_mask = self._sign_check_masks
        proposal = propose_sign_check_masks(
            list(self._sign_check_results.values()), motor_mask, encoder_mask
        )
        self._log("ĐỀ XUẤT MASK:\n" + describe_proposal_sign_check(proposal), "warn")
        self._update_position_panel(self.link.position_snapshot().get("position", {}))

    def _apply_manual(self):
        """Áp dụng PWM thủ công cho một bánh"""
        try:
            index = int(self.manual_index_var.get())
            duty = float(self.manual_duty_var.get())
        except (tk.TclError, ValueError):
            self._log("PWM thủ công không hợp lệ", "error")
            return
        if index < 1 or index > 4:
            self._log("Kênh PWM phải nằm trong 1..4", "error")
            return
        if not math.isfinite(duty):
            self._log("PWM thủ công không hợp lệ", "error")
            return
        self._pulse_stop(status="Đã dừng (PWM thủ công)")
        self.link.operator_set_manual(index, duty)
        self._log("PWM bánh %d, duty %.3f" % (index, duty), "warn")

    def _exit_manual(self):
        """Thoát PWM thủ công, đặt velocity về 0"""
        self.directions.clear()
        self.link.operator_set_velocity(0.0, 0.0, 0.0)
        self._log("Đã thoát PWM thủ công")

    def _apply_pid(self):
        """Áp dụng PID gains online"""
        try:
            index = int(self.pid_index_var.get())
            kp = float(self.kp_var.get())
            ki = float(self.ki_var.get())
            kd = float(self.kd_var.get())
        except (tk.TclError, ValueError):
            self._log("PID không hợp lệ", "error")
            return
        if index < 1 or index > 4:
            self._log("Chỉ số PID phải nằm trong 1..4", "error")
            return
        if not all(math.isfinite(value) for value in (kp, ki, kd)):
            self._log("PID không hợp lệ", "error")
            return
        self.link.set_pid(index, kp, ki, kd)
        self._log("PID bánh %d: Kp=%.6f Ki=%.6f Kd=%.6f" % (index, kp, ki, kd))

    def _apply_deadzone(self):
        """Áp dụng dead-zone online"""
        try:
            index = int(self.dz_index_var.get())
            value = float(self.dz_value_var.get())
        except (tk.TclError, ValueError):
            self._log("Giá trị dead-zone không hợp lệ", "error")
            return
        if index < 1 or index > 4:
            self._log("Chỉ số dead-zone phải nằm trong 1..4", "error")
            return
        if not math.isfinite(value):
            self._log("Giá trị dead-zone không hợp lệ", "error")
            return
        self.link.set_deadzone(index, value)
        self._log("Dead-zone bánh %d = %.3f" % (index, value))

    _LOG_LEVELS = {"Info": "info", "Cảnh báo": "warn", "Lỗi": "error"}

    def _log_matches(self, level):
        selected = self._log_filter_var.get()
        if selected == "Tất cả":
            return True
        return self._LOG_LEVELS.get(selected) == level

    def _append_log_text(self, stamp, message, level):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", "[%s] " % stamp, "time")
        self.log_text.insert("end", message + "\n", level)
        if self._log_follow_var.get():
            self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _log(self, message, level="info"):
        """Ghi log và lưu lịch sử để lọc/copy/xuất."""
        entry = (time.strftime("%H:%M:%S"), message, level)
        self._log_entries.append(entry)
        if self._log_matches(level):
            self._append_log_text(*entry)

    def _render_log(self):
        """Vẽ lại log theo bộ lọc mức hiện tại."""
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")
        for entry in self._log_entries:
            if self._log_matches(entry[2]):
                self._append_log_text(*entry)

    def _clear_log(self):
        """Xóa toàn bộ log."""
        self._log_entries.clear()
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")

    def _copy_log(self):
        """Copy nội dung log đang hiển thị vào clipboard."""
        text = self.log_text.get("1.0", "end-1c")
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self._log("Đã copy %d dòng log" % len(self._log_entries))

    def _export_telemetry_csv(self):
        """Xuất toàn bộ telemetry đã nhận ra file CSV."""
        if not self._telemetry_log:
            self._log("Chưa có telemetry để xuất", "warn")
            return
        path = filedialog.asksaveasfilename(
            title="Lưu telemetry",
            defaultextension=".csv",
            filetypes=[("CSV", "*.csv")],
            initialfile="telemetry.csv",
        )
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8") as handle:
                writer = csv.writer(handle)
                writer.writerow(
                    ["t_ms"]
                    + ["rpm%d_actual" % (index + 1) for index in range(4)]
                    + ["rpm%d_setpoint" % (index + 1) for index in range(4)]
                )
                for t_ms, actual, setpoint in list(self._telemetry_log):
                    writer.writerow(
                        [t_ms]
                        + ["%.3f" % value for value in actual]
                        + ["%.3f" % value for value in setpoint]
                    )
        except OSError as exc:
            self._log("Không ghi được CSV: %s" % exc, "error")
            return
        self._log("Đã lưu %s (%d mẫu)" % (path, len(self._telemetry_log)))

    def _draw_pulse_chart(self):
        """Vẽ dạng xung đích (bậc thang/vuông) và RPM thực của bánh đang chọn."""
        canvas = self.pulse_canvas
        canvas.delete("all")
        width = canvas.winfo_width()
        height = canvas.winfo_height()
        if width < 40 or height < 40:
            return
        left, right, top, bottom = 42, 10, 14, 22
        plot_w = max(width - left - right, 10)
        plot_h = max(height - top - bottom, 10)

        if not self._pulse_plan:
            canvas.create_text(
                width / 2.0,
                height / 2.0,
                text="Bắt đầu xung để xem đáp ứng",
                fill=DIM,
                font=(self.font_family, 9),
            )
            return

        total = max(self._pulse_total, 0.1)
        limit = max(abs(self._pulse_amplitude), 10.0)
        for _, _, value in self._pulse_plot:
            limit = max(limit, abs(value))
        limit *= 1.15

        def x_of(t_value):
            return left + min(max(t_value, 0.0), total) / total * plot_w

        def y_of(rpm):
            clipped = max(-limit, min(limit, rpm))
            return top + (limit - clipped) / (2.0 * limit) * plot_h

        for index in range(5):
            x = left + index / 4.0 * plot_w
            canvas.create_line(x, top, x, top + plot_h, fill=TROUGH)
            canvas.create_text(
                x,
                top + plot_h + 4,
                text="%.2fs" % (total * index / 4.0),
                anchor="n",
                fill=DIM,
                font=(self.mono_family, 9),
            )
        for fraction in (0.0, 0.5, 1.0):
            y = top + fraction * plot_h
            canvas.create_line(left, y, left + plot_w, y, fill=BORDER)
            canvas.create_text(
                left - 4,
                y,
                text="%+.0f" % (limit * (1.0 - 2.0 * fraction)),
                anchor="e",
                fill=DIM,
                font=(self.mono_family, 9),
            )

        target_points = []
        cursor = 0.0
        for amplitude, duration in self._pulse_plan:
            target_points.extend((x_of(cursor), y_of(amplitude)))
            cursor += duration
            target_points.extend((x_of(cursor), y_of(amplitude)))
        if len(target_points) >= 4:
            canvas.create_line(*target_points, fill=WARN, width=2)

        if len(self._pulse_plot) >= 2:
            actual_points = []
            for t_value, _target, actual in self._pulse_plot:
                actual_points.extend((x_of(t_value), y_of(actual)))
            canvas.create_line(*actual_points, fill=ACCENT, width=2)

        canvas.create_rectangle(width - 100, 6, width - 8, 24, fill=CHART_BG, outline=BORDER)
        canvas.create_line(width - 96, 15, width - 80, 15, fill=WARN, width=2)
        canvas.create_text(
            width - 76, 15, text="Đích", anchor="w", fill=MUTED, font=(self.font_family, 9)
        )
        canvas.create_line(width - 50, 15, width - 34, 15, fill=ACCENT, width=2)
        canvas.create_text(
            width - 30, 15, text="Thực", anchor="w", fill=MUTED, font=(self.font_family, 9)
        )

    def _draw_wheel_bar(self, index, actual, setpoint):
        """Vẽ thanh RPM cho bánh index"""
        canvas = self.wheel_bars[index]
        canvas.delete("all")
        width = max(canvas.winfo_width(), 40)
        height = max(canvas.winfo_height(), 8)
        middle = width / 2.0
        limit = max(self.config.max_wheel_rpm, 1.0)
        canvas.create_line(0, height / 2.0, width, height / 2.0, fill=BORDER, width=2)
        if actual is None:
            return
        actual = max(-limit, min(limit, actual))
        setpoint = max(-limit, min(limit, setpoint))
        x_actual = middle + actual / limit * (width / 2.0 - 2)
        x_setpoint = middle + setpoint / limit * (width / 2.0 - 2)
        canvas.create_line(
            middle,
            height / 2.0,
            x_actual,
            height / 2.0,
            fill=WHEEL_COLORS[index],
            width=6,
            capstyle="round",
        )
        canvas.create_line(x_setpoint, 0, x_setpoint, height, fill=WARN, width=2)

    def _chart_bounds(self):
        if not self.history_times:
            return None
        latest = self.history_times[-1]
        span = max(latest - self.history_times[0], 0.0)
        window = self._chart_window_s
        if span > 0.0:
            window = min(window, span)
        window = max(window, 0.5)
        max_offset = max(span - window, 0.0)
        self._chart_offset_s = min(max(self._chart_offset_s, 0.0), max_offset)
        end = latest - self._chart_offset_s
        return end - window, end, window, max_offset

    def _chart_indices(self, start, end):
        return [
            index
            for index, sample_t in enumerate(self.history_times)
            if start - 1e-9 <= sample_t <= end + 1e-9
        ]

    def _draw_chart(self):
        """Vẽ biểu đồ RPM: zoom/pan theo thời gian, setpoint nét đứt, cursor."""
        canvas = self.chart
        canvas.delete("all")
        width = max(canvas.winfo_width(), 220)
        height = max(canvas.winfo_height(), 110)
        left = 38
        right = 10
        top = 12
        bottom = 22
        plot_width = max(width - left - right, 10)
        plot_height = max(height - top - bottom, 10)

        if not self.history_times:
            canvas.create_text(
                width / 2.0,
                top + plot_height / 2.0 - 8,
                text="Chưa có telemetry",
                fill=MUTED,
                font=(self.font_family, 11, "bold"),
            )
            canvas.create_text(
                width / 2.0,
                top + plot_height / 2.0 + 14,
                text="Kết nối robot hoặc chạy mô phỏng (--sim) để xem RPM",
                fill=DIM,
                font=(self.font_family, 9),
            )
            return

        bounds = self._chart_bounds()
        start, end, window, _max_offset = bounds
        indices = self._chart_indices(start, end)
        if not indices:
            canvas.create_text(
                width / 2.0,
                top + plot_height / 2.0 - 6,
                text="Không có mẫu trong cửa sổ này",
                fill=MUTED,
                font=(self.font_family, 10, "bold"),
            )
            canvas.create_text(
                width / 2.0,
                top + plot_height / 2.0 + 14,
                text="Bấm Mới nhất để quay về dữ liệu hiện tại",
                fill=DIM,
                font=(self.font_family, 9),
            )
            self.chart_cursor_var.set("Không có mẫu trong cửa sổ này")
            return

        peak = 0.0
        for index in indices:
            for value in self.history[index]:
                peak = max(peak, abs(value))
            if index < len(self.history_setpoints):
                for value in self.history_setpoints[index]:
                    peak = max(peak, abs(value))
        target = max(
            60.0,
            min(self.config.max_wheel_rpm, peak * 1.25 if peak > 0.0 else 100.0),
        )
        self._chart_limit += (target - self._chart_limit) * 0.15
        limit = max(self._chart_limit, 60.0)

        for step in range(5):
            x = left + plot_width * step / 4.0
            canvas.create_line(x, top, x, top + plot_height, fill=TROUGH)
            canvas.create_text(
                x,
                top + plot_height + 4,
                text="%.1fs" % (window * step / 4.0),
                anchor="n",
                fill=DIM,
                font=(self.mono_family, 8),
            )
        for step in range(5):
            y = top + plot_height * step / 4.0
            value = limit * (1.0 - step / 2.0)
            canvas.create_line(left, y, width - right, y, fill=BORDER)
            canvas.create_text(
                left - 6,
                y,
                text="%+.0f" % value,
                anchor="e",
                fill=DIM,
                font=(self.mono_family, 8),
            )

        def x_of(index):
            ratio = (self.history_times[index] - start) / max(end - start, 1e-9)
            return left + plot_width * ratio

        def y_of(rpm):
            value = max(-limit, min(limit, rpm))
            return top + plot_height * (1.0 - (value + limit) / (2.0 * limit))

        if len(self.history_setpoints) == len(self.history_times):
            for wheel in range(4):
                points = []
                for index in indices:
                    points.extend(
                        (x_of(index), y_of(self.history_setpoints[index][wheel]))
                    )
                if len(points) >= 4:
                    canvas.create_line(
                        *points,
                        fill=WHEEL_COLORS[wheel],
                        width=1,
                        dash=(3, 3),
                    )

        if len(indices) >= 2:
            for wheel in range(4):
                points = []
                for index in indices:
                    points.extend((x_of(index), y_of(self.history[index][wheel])))
                canvas.create_line(
                    *points,
                    fill=WHEEL_COLORS[wheel],
                    width=2,
                    smooth=True,
                )
        else:
            index = indices[0]
            for wheel in range(4):
                canvas.create_oval(
                    x_of(index) - 2,
                    y_of(self.history[index][wheel]) - 2,
                    x_of(index) + 2,
                    y_of(self.history[index][wheel]) + 2,
                    fill=WHEEL_COLORS[wheel],
                    outline="",
                )

        readout = "Rê chuột lên đồ thị để đọc RPM"
        if self._chart_cursor_x is not None and left <= self._chart_cursor_x <= left + plot_width:
            ratio = (self._chart_cursor_x - left) / float(plot_width)
            cursor_time = start + ratio * (end - start)
            nearest = min(
                indices, key=lambda index: abs(self.history_times[index] - cursor_time)
            )
            nearest_t = self.history_times[nearest]
            cursor_x = x_of(nearest)
            canvas.create_line(
                cursor_x,
                top,
                cursor_x,
                top + plot_height,
                fill=MUTED,
                dash=(2, 4),
            )
            sample = self.history[nearest]
            for wheel in range(4):
                y = y_of(sample[wheel])
                canvas.create_oval(
                    cursor_x - 2,
                    y - 2,
                    cursor_x + 2,
                    y + 2,
                    fill=WHEEL_COLORS[wheel],
                    outline=CHART_BG,
                )
            prefix = "DỪNG · " if self._chart_paused else ""
            readout = (
                "%st=%.2fs  FL %+.1f  FR %+.1f  RL %+.1f  RR %+.1f"
                % (
                    prefix,
                    nearest_t - start,
                    sample[0],
                    sample[1],
                    sample[2],
                    sample[3],
                )
            )
        self.chart_cursor_var.set(readout)

    def _on_chart_motion(self, event):
        self._chart_cursor_x = event.x
        self._chart_dirty = True

    def _on_chart_leave(self, _event):
        self._chart_cursor_x = None
        self._chart_dirty = True

    def _toggle_chart_pause(self):
        self._chart_paused = not self._chart_paused
        self.chart_pause_button.configure(
            text="Tiếp tục" if self._chart_paused else "Tạm dừng"
        )
        self._log(
            "Đã tạm dừng biểu đồ RPM"
            if self._chart_paused
            else "Tiếp tục cập nhật biểu đồ RPM"
        )
        self._chart_dirty = True

    def _chart_zoom(self, direction):
        try:
            index = self._chart_windows.index(self._chart_window_s)
        except ValueError:
            index = 2
        index = min(max(index - (1 if direction > 0 else -1), 0), len(self._chart_windows) - 1)
        self._chart_window_s = self._chart_windows[index]
        self.chart_window_var.set("%gs" % self._chart_window_s)
        self._chart_dirty = True

    def _chart_pan(self, newer):
        bounds = self._chart_bounds()
        if bounds is None:
            return
        _start, _end, window, max_offset = bounds
        step = window * 0.5
        if newer:
            self._chart_offset_s = max(0.0, self._chart_offset_s - step)
        else:
            self._chart_offset_s = min(max_offset, self._chart_offset_s + step)
        self._chart_dirty = True

    def _chart_latest(self):
        self._chart_offset_s = 0.0
        self._chart_dirty = True

    def _export_chart_csv(self):
        if not self.history_times:
            self._log("Chưa có dữ liệu biểu đồ để xuất", "warn")
            self._toast("Chưa có dữ liệu biểu đồ", "warn")
            return
        path = filedialog.asksaveasfilename(
            parent=self.root,
            title="Xuất dữ liệu biểu đồ",
            defaultextension=".csv",
            filetypes=(("CSV", "*.csv"), ("Tất cả", "*.*")),
            initialfile="rpm-history.csv",
        )
        if not path:
            return
        bounds = self._chart_bounds()
        start, end, _window, _max_offset = bounds
        indices = self._chart_indices(start, end)
        base = self.history_times[0]
        try:
            with open(path, "w", newline="", encoding="utf-8") as handle:
                writer = csv.writer(handle)
                writer.writerow(
                    ["time_s"]
                    + ["rpm%d_actual" % (index + 1) for index in range(4)]
                    + ["rpm%d_setpoint" % (index + 1) for index in range(4)]
                )
                for index in indices:
                    actual = self.history[index]
                    setpoint = (
                        self.history_setpoints[index]
                        if index < len(self.history_setpoints)
                        else (0.0, 0.0, 0.0, 0.0)
                    )
                    writer.writerow(
                        ["%.3f" % (self.history_times[index] - base)]
                        + ["%.3f" % value for value in actual]
                        + ["%.3f" % value for value in setpoint]
                    )
        except OSError as exc:
            self._log("Không ghi được CSV biểu đồ: %s" % exc, "error")
            self._toast("Không ghi được CSV biểu đồ", "error")
            return
        self._log("Đã xuất biểu đồ %s (%d mẫu)" % (path, len(indices)))

    def _pil_font(self, size, bold=False):
        from PIL import ImageFont

        names = (
            "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf",
            "arialbd.ttf" if bold else "arial.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
            if bold
            else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/mnt/c/Windows/Fonts/arialbd.ttf"
            if bold
            else "/mnt/c/Windows/Fonts/arial.ttf",
        )
        for name in names:
            try:
                return ImageFont.truetype(name, size)
            except OSError:
                continue
        return ImageFont.load_default()

    def _render_chart_image(self, width=1000, height=400):
        """Vẽ lại biểu đồ hiện tại sang ảnh Pillow (không phụ thuộc màn hình)."""
        from PIL import Image, ImageDraw

        image = Image.new("RGB", (width, height), CHART_BG)
        draw = ImageDraw.Draw(image)
        font = self._pil_font(12)
        small = self._pil_font(11)
        title_font = self._pil_font(13, bold=True)
        left, right, top, bottom = 48, 14, 30, 30
        plot_w = max(width - left - right, 10)
        plot_h = max(height - top - bottom, 10)
        draw.rectangle(
            (0, 0, width - 1, height - 1), outline=BORDER
        )
        draw.text((12, 5), "LỊCH SỬ RPM", fill=MUTED, font=title_font)

        names = ("FL", "FR", "RL", "RR")
        lx = width - 180
        for index, name in enumerate(names):
            draw.line((lx, 11, lx + 14, 11), fill=WHEEL_COLORS[index], width=3)
            draw.text((lx + 18, 4), name, fill=MUTED, font=small)
            lx += 36
        draw.text((width - 12, 4), "SP = nét đứt", fill=DIM, font=small, anchor="ra")

        if not self.history_times:
            draw.text(
                (width / 2.0, height / 2.0 - 8),
                "Chưa có telemetry",
                fill=MUTED,
                font=self._pil_font(16, bold=True),
                anchor="mm",
            )
            draw.text(
                (width / 2.0, height / 2.0 + 16),
                "Kết nối robot hoặc chạy mô phỏng để xem RPM",
                fill=DIM,
                font=font,
                anchor="mm",
            )
            return image

        bounds = self._chart_bounds()
        start, end, window, _max_offset = bounds
        indices = self._chart_indices(start, end)
        if not indices:
            draw.text(
                (width / 2.0, height / 2.0),
                "Không có mẫu trong cửa sổ này",
                fill=MUTED,
                font=font,
                anchor="mm",
            )
            return image

        peak = 0.0
        for index in indices:
            for value in self.history[index]:
                peak = max(peak, abs(value))
            if index < len(self.history_setpoints):
                for value in self.history_setpoints[index]:
                    peak = max(peak, abs(value))
        limit = max(self._chart_limit, 60.0, min(peak * 1.15, self.config.max_wheel_rpm))

        for step in range(5):
            x = left + plot_w * step / 4.0
            draw.line((x, top, x, top + plot_h), fill=TROUGH)
            draw.text(
                (x, top + plot_h + 4),
                "%.1fs" % (window * step / 4.0),
                fill=DIM,
                font=small,
                anchor="ma",
            )
        for step in range(5):
            y = top + plot_h * step / 4.0
            draw.line((left, y, left + plot_w, y), fill=BORDER)
            draw.text(
                (left - 6, y),
                "%+.0f" % (limit * (1.0 - step / 2.0)),
                fill=DIM,
                font=small,
                anchor="rm",
            )

        def x_of(index):
            ratio = (self.history_times[index] - start) / max(end - start, 1e-9)
            return left + plot_w * ratio

        def y_of(rpm):
            value = max(-limit, min(limit, rpm))
            return top + plot_h * (1.0 - (value + limit) / (2.0 * limit))

        def dashed(points, color, dash=5.0, gap=3.0):
            for (x1, y1), (x2, y2) in zip(points, points[1:]):
                length = math.hypot(x2 - x1, y2 - y1)
                if length <= 0.0:
                    continue
                position = 0.0
                while position < length:
                    finish = min(position + dash, length)
                    ratio1 = position / length
                    ratio2 = finish / length
                    draw.line(
                        (
                            (x1 + (x2 - x1) * ratio1, y1 + (y2 - y1) * ratio1),
                            (x1 + (x2 - x1) * ratio2, y1 + (y2 - y1) * ratio2),
                        ),
                        fill=color,
                        width=1,
                    )
                    position += dash + gap

        if len(self.history_setpoints) == len(self.history_times):
            for wheel in range(4):
                points = [
                    (x_of(index), y_of(self.history_setpoints[index][wheel]))
                    for index in indices
                ]
                if len(points) >= 2:
                    dashed(points, WHEEL_COLORS[wheel])
        for wheel in range(4):
            points = [
                (x_of(index), y_of(self.history[index][wheel]))
                for index in indices
            ]
            if len(points) >= 2:
                draw.line(points, fill=WHEEL_COLORS[wheel], width=2, joint="curve")
            elif points:
                x, y = points[0]
                draw.ellipse((x - 2, y - 2, x + 2, y + 2), fill=WHEEL_COLORS[wheel])

        draw.text(
            (width - 12, height - 14),
            "thời gian (s)",
            fill=DIM,
            font=small,
            anchor="ra",
        )
        return image

    def _export_chart_png(self):
        try:
            from PIL import Image  # noqa: F401
        except ImportError:
            self._log("Cần Pillow để xuất PNG: pip install Pillow", "warn")
            self._toast("Cần cài Pillow để xuất PNG", "warn")
            return
        path = filedialog.asksaveasfilename(
            parent=self.root,
            title="Xuất ảnh biểu đồ",
            defaultextension=".png",
            filetypes=(("PNG", "*.png"), ("Tất cả", "*.*")),
            initialfile="rpm-chart.png",
        )
        if not path:
            return
        try:
            image = self._render_chart_image()
            image.save(path, "PNG")
        except Exception as exc:
            self._log("Không xuất được PNG: %s" % exc, "error")
            self._toast("Không xuất được PNG", "error")
            return
        self._log("Đã xuất ảnh biểu đồ %s" % path)

    def _build_map_tab(self, parent):
        """Tab bản đồ odometry: công cụ, thống kê và canvas X-Y."""
        card, body = self._card(parent, "BẢN ĐỒ ODOMETRY", "quỹ đạo X-Y")
        card.pack(fill="both", expand=True)

        tools = tk.Frame(body, bg=CARD)
        tools.pack(fill="x")
        self._button(
            tools, "−", lambda: self._map_zoom(1.0 / 1.25), size=9,
            width=2, padx=2, pady=3,
        ).pack(side="left")
        self._button(
            tools, "+", lambda: self._map_zoom(1.25), size=9,
            width=2, padx=2, pady=3,
        ).pack(side="left", padx=(4, 0))
        self._button(
            tools, "Fit", self._map_fit, size=9, padx=7, pady=3,
        ).pack(side="left", padx=(6, 0))
        self.map_follow_var = tk.BooleanVar(value=self._map_follow)
        tk.Checkbutton(
            tools,
            text="Bám robot",
            variable=self.map_follow_var,
            command=self._map_follow_changed,
            bg=CARD,
            fg=TEXT,
            activebackground=CARD,
            activeforeground=TEXT,
            selectcolor=INPUT,
            font=(self.font_family, 9),
            bd=0,
            highlightthickness=0,
            cursor="hand2",
        ).pack(side="left", padx=(8, 0))
        self.map_grid_var = tk.BooleanVar(value=self._map_show_grid)
        tk.Checkbutton(
            tools,
            text="Lưới",
            variable=self.map_grid_var,
            command=self._map_grid_changed,
            bg=CARD,
            fg=TEXT,
            activebackground=CARD,
            activeforeground=TEXT,
            selectcolor=INPUT,
            font=(self.font_family, 9),
            bd=0,
            highlightthickness=0,
            cursor="hand2",
        ).pack(side="left", padx=(6, 0))

        actions = tk.Frame(body, bg=CARD)
        actions.pack(fill="x", pady=(6, 0))
        self._button(
            actions, "Xóa trail", self._map_reset_trail, size=9, padx=8, pady=3,
        ).pack(side="left")
        self._button(
            actions, "CSV", self._map_export_csv, size=9, padx=8, pady=3,
        ).pack(side="left", padx=(5, 0))
        self._button(
            actions, "PNG", self._map_export_png, size=9, padx=8, pady=3,
        ).pack(side="left", padx=(5, 0))

        stats = tk.Frame(body, bg=CARD_ALT, highlightbackground=BORDER, highlightthickness=1)
        stats.pack(fill="x", pady=(8, 0))
        inner = tk.Frame(stats, bg=CARD_ALT)
        inner.pack(fill="x", padx=8, pady=6)
        self.map_pose_var = tk.StringVar(value="x +0.000 m   y +0.000 m   θ +0.0°")
        self.map_motion_var = tk.StringVar(value="dời điểm đầu 0.000 m · tổng 0.000 m")
        self.map_velocity_var = tk.StringVar(value="vx +0.00  vy +0.00 m/s  ω +0.0°/s")
        self.map_trail_var = tk.StringVar(value="trail 0.000 m · 0 mẫu")
        self._label(
            inner, "", size=9, mono=True, textvariable=self.map_pose_var, bg=CARD_ALT,
        ).pack(anchor="w")
        self._label(
            inner, "", size=9, mono=True, color=MUTED,
            textvariable=self.map_motion_var, bg=CARD_ALT,
        ).pack(anchor="w", pady=(2, 0))
        self._label(
            inner, "", size=9, mono=True, color=PURPLE,
            textvariable=self.map_velocity_var, bg=CARD_ALT,
        ).pack(anchor="w", pady=(2, 0))
        self._label(
            inner, "", size=8, mono=True, color=DIM,
            textvariable=self.map_trail_var, bg=CARD_ALT,
        ).pack(anchor="w", pady=(2, 0))

        self._map_canvas = tk.Canvas(
            body,
            bg=CHART_BG,
            highlightthickness=1,
            highlightbackground=BORDER,
            bd=0,
            cursor="fleur",
        )
        self._map_canvas.pack(fill="both", expand=True, pady=(8, 0))
        self._map_canvas.bind("<Configure>", self._on_map_configure)
        self._map_canvas.bind("<ButtonPress-1>", self._on_map_press)
        self._map_canvas.bind("<B1-Motion>", self._on_map_drag)
        self._map_canvas.bind("<ButtonRelease-1>", self._on_map_release)
        self._map_canvas.bind("<MouseWheel>", self._on_map_wheel)
        self._map_canvas.bind("<Button-4>", self._on_map_wheel)
        self._map_canvas.bind("<Button-5>", self._on_map_wheel)
        self._map_canvas.bind("<Double-Button-1>", lambda _event: self._map_fit())
        self._label(
            body,
            "Kéo để pan · lăn chuột để zoom · nhấp đúp để fit",
            size=8,
            color=DIM,
        ).pack(anchor="w", pady=(4, 0))

    def _map_canvas_size(self):
        canvas = self._map_canvas
        if canvas is None:
            return 0, 0
        try:
            if not canvas.winfo_exists():
                return 0, 0
            return canvas.winfo_width(), canvas.winfo_height()
        except tk.TclError:
            return 0, 0

    def _on_map_configure(self, event):
        if event.width < 20 or event.height < 20:
            return
        self._map_view.set_size(event.width, event.height)
        self._map_draw_full()

    def _update_map(self, snapshot):
        """Cập nhật trail từ snapshot; chỉ redraw khi có thay đổi."""
        pose = snapshot["pose"]
        velocity = snapshot.get("velocity", (0.0, 0.0, 0.0))
        previous_distance = self._trajectory.statistics()["total_distance_m"]
        added = False
        if snapshot["distance_m"] + 1e-6 < previous_distance:
            self._trajectory.reset_trail(
                time.monotonic(),
                pose.x,
                pose.y,
                pose.theta,
                velocity[0],
                velocity[1],
                velocity[2],
                distance_m=snapshot["distance_m"],
            )
            self._log("Odometry được reset — đã đặt lại trail bản đồ")
            self._map_dirty = True
        else:
            added = bool(
                self._trajectory.update(
                    time.monotonic(),
                    pose.x,
                    pose.y,
                    pose.theta,
                    velocity[0],
                    velocity[1],
                    velocity[2],
                    distance_m=snapshot["distance_m"],
                )
            )

        stats = self._trajectory.statistics()
        stats_key = (
            round(stats["x"], 3),
            round(stats["y"], 3),
            round(stats["theta"], 2),
            round(stats["displacement_m"], 3),
            round(stats["total_distance_m"], 3),
            round(stats["trail_distance_m"], 3),
            stats["samples"],
            round(stats["vx"], 2),
            round(stats["vy"], 2),
            round(stats["omega"], 2),
        )
        if stats_key != getattr(self, "_last_map_stats", None):
            self._last_map_stats = stats_key
            self._map_update_stats()

        width, height = self._map_canvas_size()
        if width < 20 or height < 20:
            return
        self._map_view.set_size(width, height)

        if self._trajectory.redraw_required or getattr(self, "_map_needs_draw", False):
            self._map_needs_draw = False
            self._map_dirty = False
            self._map_draw_full()
            return
        if self._map_follow and self._map_follow_needs_recenter(pose):
            self._map_view.center_on(pose.x, pose.y)
            self._map_draw_full()
            self._map_dirty = False
            return
        if added or getattr(self, "_map_dirty", False):
            self._map_draw_incremental()
            self._map_dirty = False

    def _map_update_stats(self):
        if not hasattr(self, "map_pose_var"):
            return
        stats = self._trajectory.statistics()
        self.map_pose_var.set(
            "x %+.3f m   y %+.3f m   θ %+.1f°"
            % (stats["x"], stats["y"], math.degrees(stats["theta"]))
        )
        self.map_motion_var.set(
            "dời điểm đầu %.3f m · tổng %.3f m"
            % (stats["displacement_m"], stats["total_distance_m"])
        )
        self.map_velocity_var.set(
            "vx %+.2f  vy %+.2f m/s  ω %+.1f°/s"
            % (stats["vx"], stats["vy"], math.degrees(stats["omega"]))
        )
        self.map_trail_var.set(
            "trail %.3f m · %d mẫu"
            % (stats["trail_distance_m"], stats["samples"])
        )

    def _map_follow_needs_recenter(self, pose):
        view = self._map_view
        if view.width < 20 or view.height < 20:
            return False
        screen_x, screen_y = view.world_to_screen(pose.x, pose.y)
        return not (
            view.width * 0.22 <= screen_x <= view.width * 0.78
            and view.height * 0.22 <= screen_y <= view.height * 0.78
        )

    def _map_set_follow(self, value):
        self._map_follow = bool(value)
        if hasattr(self, "map_follow_var"):
            self.map_follow_var.set(self._map_follow)

    def _map_follow_changed(self):
        self._map_follow = bool(self.map_follow_var.get())
        current = self._trajectory.current
        if self._map_follow and current is not None:
            self._map_view.center_on(current.x, current.y)
        self._map_draw_full()

    def _map_grid_changed(self):
        self._map_show_grid = bool(self.map_grid_var.get())
        self._map_draw_full()

    def _map_zoom(self, factor):
        self._map_view.zoom(factor)
        self._map_draw_full()

    def _map_fit(self):
        self._map_set_follow(False)
        self._map_fit_pending = True
        self._map_draw_full()
        self._log("Đã fit bản đồ vào toàn bộ quỹ đạo")

    def _map_reset_trail(self):
        snapshot = self.link.snapshot()
        current = self._trajectory.current
        if current is not None:
            self._trajectory.reset_trail(
                time.monotonic(),
                current.x,
                current.y,
                current.theta,
                current.vx,
                current.vy,
                current.omega,
                distance_m=current.distance_m,
            )
            self._map_view.center_on(current.x, current.y)
        else:
            pose = snapshot["pose"]
            velocity = snapshot.get("velocity", (0.0, 0.0, 0.0))
            self._trajectory.reset_trail(
                time.monotonic(),
                pose.x,
                pose.y,
                pose.theta,
                velocity[0],
                velocity[1],
                velocity[2],
                distance_m=snapshot["distance_m"],
            )
            self._map_view.center_on(pose.x, pose.y)
        self._map_fit_pending = False
        self._map_set_follow(True)
        self._map_draw_full()
        self._log("Đã xóa trail bản đồ (không reset odometry)")
        self._toast("Đã xóa trail bản đồ", "success")

    def _on_map_press(self, event):
        self._map_drag = (event.x, event.y)
        self._map_drag_moved = False

    def _on_map_drag(self, event):
        if self._map_drag is None:
            return
        last_x, last_y = self._map_drag
        dx = event.x - last_x
        dy = event.y - last_y
        if abs(dx) + abs(dy) < 1:
            return
        if not self._map_drag_moved:
            self._map_drag_moved = True
            self._map_set_follow(False)
        self._map_view.pan_pixels(dx, dy)
        self._map_drag = (event.x, event.y)
        self._map_draw_full()

    def _on_map_release(self, _event):
        self._map_drag = None

    def _on_map_wheel(self, event):
        if getattr(event, "num", None) == 4:
            factor = 1.2
        elif getattr(event, "num", None) == 5:
            factor = 1.0 / 1.2
        elif getattr(event, "delta", 0) > 0:
            factor = 1.2
        else:
            factor = 1.0 / 1.2
        self._map_view.zoom(factor, (event.x, event.y))
        self._map_draw_full()

    def _map_draw_full(self):
        width, height = self._map_canvas_size()
        if width < 20 or height < 20:
            return
        view = self._map_view
        view.set_size(width, height)
        if self._map_fit_pending:
            fit_points = self._trajectory.points
            origin = self._trajectory.start
            if origin is not None and origin not in fit_points:
                fit_points.append(origin)
            view.fit(fit_points, padding=32.0)
            self._map_fit_pending = False

        canvas = self._map_canvas
        canvas.delete("all")
        canvas.configure(bg=CHART_BG)
        self._map_draw_grid()
        self._map_draw_position_overlay()
        points = list(self._trajectory)
        if len(points) >= 2:
            coords = []
            for point in points:
                coords.extend(view.world_to_screen(point.x, point.y))
            canvas.create_line(*coords, fill=ACCENT, width=2, tags=("trail",))
        elif not points:
            canvas.create_text(
                width / 2.0,
                height / 2.0,
                text="Chưa có dữ liệu odometry",
                fill=DIM,
                font=(self.font_family, 9),
            )
        self._map_draw_start()
        self._map_draw_robot()
        self._map_draw_scale_bar()
        self._map_drawn_count = len(points)
        self._trajectory.consume_redraw()

    def _map_draw_position_overlay(self):
        canvas = self._map_canvas
        view = self._map_view
        reference = getattr(self, "_position_reference", None) or []
        goal = getattr(self, "_position_goal", None)
        if len(reference) >= 2:
            coords = []
            for point in reference:
                coords.extend(view.world_to_screen(point[0], point[1]))
            canvas.create_line(
                *coords,
                fill=PURPLE,
                width=1,
                dash=(4, 3),
                tags=("position",),
            )
        home = self._home_values()
        if home is not None:
            home_x, home_y, home_theta = home
            center_x, center_y = view.world_to_screen(home_x, home_y)
            tip_x, tip_y = view.world_to_screen(
                home_x + 0.18 * math.cos(math.radians(home_theta)),
                home_y + 0.18 * math.sin(math.radians(home_theta)),
            )
            canvas.create_oval(
                center_x - 6, center_y - 6, center_x + 6, center_y + 6,
                outline=PURPLE, width=2, tags=("home",),
            )
            canvas.create_line(
                center_x, center_y, tip_x, tip_y,
                fill=PURPLE, width=2, arrow=tk.LAST, tags=("home",),
            )
            canvas.create_text(
                center_x + 9, center_y - 9,
                text="H", fill=PURPLE,
                font=(self.font_family, 9, "bold"), tags=("home",),
            )
        if goal is not None and len(goal) >= 2:
            center_x, center_y = view.world_to_screen(goal[0], goal[1])
            canvas.create_oval(
                center_x - 6, center_y - 6, center_x + 6, center_y + 6,
                outline=YELLOW, width=2, tags=("position",),
            )
            canvas.create_line(
                center_x - 9, center_y, center_x + 9, center_y,
                fill=YELLOW, width=1, tags=("position",),
            )
            canvas.create_line(
                center_x, center_y - 9, center_x, center_y + 9,
                fill=YELLOW, width=1, tags=("position",),
            )
            canvas.create_text(
                center_x + 10, center_y - 10,
                text="D", fill=YELLOW,
                font=(self.font_family, 9), tags=("position",),
            )

    def _map_draw_incremental(self):
        points = list(self._trajectory)
        if len(points) < self._map_drawn_count:
            self._map_draw_full()
            return
        if len(points) > self._map_drawn_count:
            start = max(0, self._map_drawn_count - 1)
            coords = []
            for point in points[start:]:
                coords.extend(self._map_view.world_to_screen(point.x, point.y))
            if len(coords) >= 4:
                self._map_canvas.create_line(
                    *coords, fill=ACCENT, width=2, tags=("trail",)
                )
            self._map_drawn_count = len(points)
        self._map_draw_robot()

    def _map_draw_grid(self):
        canvas = self._map_canvas
        view = self._map_view
        if not self._map_show_grid:
            return
        step = self._map_grid_step(view.pixels_per_m)
        if step <= 0.0:
            return
        corners = [
            view.screen_to_world(0, 0),
            view.screen_to_world(view.width, 0),
            view.screen_to_world(view.width, view.height),
            view.screen_to_world(0, view.height),
        ]
        min_x = min(point[0] for point in corners)
        max_x = max(point[0] for point in corners)
        min_y = min(point[1] for point in corners)
        max_y = max(point[1] for point in corners)
        start_x = math.ceil(min_x / step) * step
        start_y = math.ceil(min_y / step) * step
        count_x = int((max_x - start_x) / step) + 1
        count_y = int((max_y - start_y) / step) + 1
        if count_x > 200 or count_y > 200:
            return
        for index in range(count_x):
            value = start_x + index * step
            first = view.world_to_screen(value, min_y - step)
            second = view.world_to_screen(value, max_y + step)
            label = first if first[1] > second[1] else second
            is_axis = abs(value) < step * 0.01
            canvas.create_line(
                first[0], first[1], second[0], second[1],
                fill=MUTED if is_axis else TROUGH,
                width=1,
                tags=("grid",),
            )
            canvas.create_text(
                label[0] + 2,
                label[1] - 3,
                text=self._map_tick_text(value),
                fill=DIM,
                font=(self.font_family, 7),
                anchor="sw",
                tags=("grid",),
            )
        for index in range(count_y):
            value = start_y + index * step
            first = view.world_to_screen(min_x - step, value)
            second = view.world_to_screen(max_x + step, value)
            label = first if first[0] < second[0] else second
            is_axis = abs(value) < step * 0.01
            canvas.create_line(
                first[0], first[1], second[0], second[1],
                fill=MUTED if is_axis else TROUGH,
                width=1,
                tags=("grid",),
            )
            canvas.create_text(
                label[0] + 5,
                label[1] - 1,
                text=self._map_tick_text(value),
                fill=DIM,
                font=(self.font_family, 7),
                anchor="w",
                tags=("grid",),
            )

    def _map_draw_start(self):
        start = self._trajectory.start
        if start is None:
            return
        screen_x, screen_y = self._map_view.world_to_screen(start.x, start.y)
        self._map_canvas.create_oval(
            screen_x - 4, screen_y - 4, screen_x + 4, screen_y + 4,
            fill=GREEN, outline=CHART_BG, width=1, tags=("start",),
        )
        self._map_canvas.create_text(
            screen_x + 7, screen_y, text="S",
            fill=GREEN, font=(self.font_family, 8, "bold"), anchor="w",
            tags=("start",),
        )

    def _map_draw_robot(self):
        canvas = self._map_canvas
        if canvas is None:
            return
        canvas.delete("robot")
        canvas.delete("displacement")
        point = self._trajectory.current
        if point is None:
            return
        geometry = self._map_robot_geometry(point)
        if geometry is None:
            return

        start = self._trajectory.start
        if start is not None:
            start_x, start_y = self._map_view.world_to_screen(start.x, start.y)
            if math.hypot(start_x - geometry["center"][0], start_y - geometry["center"][1]) > 2:
                canvas.create_line(
                    start_x, start_y, geometry["center"][0], geometry["center"][1],
                    fill=MUTED, width=1, dash=(4, 3), tags=("displacement",),
                )

        canvas.create_polygon(
            geometry["body"], fill=CARD_ALT, outline=ACCENT, width=2,
            tags=("robot",),
        )
        for polygon, color in geometry["wheels"]:
            canvas.create_polygon(
                polygon, fill=color, outline=CHART_BG, width=1, tags=("robot",),
            )
        canvas.create_line(
            geometry["heading"][0], geometry["heading"][1],
            fill=GREEN, width=2, arrow=tk.LAST, tags=("robot",),
        )
        velocity = geometry["velocity"]
        if velocity is not None:
            start_point, end_point, speed = velocity
            canvas.create_line(
                start_point[0], start_point[1], end_point[0], end_point[1],
                fill=PURPLE, width=2, arrow=tk.LAST, tags=("robot",),
            )
            canvas.create_text(
                end_point[0] + 5,
                end_point[1] - 5,
                text="v %.2f" % speed,
                fill=PURPLE,
                font=(self.font_family, 8),
                anchor="sw",
                tags=("robot",),
            )
        center_x, center_y = geometry["center"]
        canvas.create_oval(
            center_x - 2, center_y - 2, center_x + 2, center_y + 2,
            fill=ACCENT, outline="", tags=("robot",),
        )

    def _map_robot_geometry(self, point, view=None):
        view = self._map_view if view is None else view
        scale = view.pixels_per_m
        center_x, center_y = view.world_to_screen(point.x, point.y)
        display_theta = point.theta + math.radians(MAP_HEADING_OFFSET_DEG)
        forward_x, forward_y = view.rotate_delta(
            math.cos(display_theta), math.sin(display_theta)
        )
        left_x, left_y = view.rotate_delta(
            -math.sin(display_theta), math.cos(display_theta)
        )

        body_length = max(20.0, (self.config.wheelbase_m + 0.10) * scale)
        body_width = max(14.0, (self.config.track_width_m + 0.08) * scale)

        def corner(forward, left):
            return (
                center_x + forward_x * forward + left_x * left,
                center_y + forward_y * forward + left_y * left,
            )

        body = [
            corner(body_length / 2.0, body_width / 2.0),
            corner(body_length / 2.0, -body_width / 2.0),
            corner(-body_length / 2.0, -body_width / 2.0),
            corner(-body_length / 2.0, body_width / 2.0),
        ]
        wheel_length = max(5.0, 0.07 * scale)
        wheel_width = max(3.0, 0.025 * scale)
        offset_forward = body_length * 0.28
        offset_left = body_width * 0.36
        wheels = []
        for front, side in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            wheel_center = corner(offset_forward * front, offset_left * side)
            wheel = [
                (
                    wheel_center[0] + forward_x * wheel_length / 2.0 + left_x * wheel_width / 2.0,
                    wheel_center[1] + forward_y * wheel_length / 2.0 + left_y * wheel_width / 2.0,
                ),
                (
                    wheel_center[0] + forward_x * wheel_length / 2.0 - left_x * wheel_width / 2.0,
                    wheel_center[1] + forward_y * wheel_length / 2.0 - left_y * wheel_width / 2.0,
                ),
                (
                    wheel_center[0] - forward_x * wheel_length / 2.0 - left_x * wheel_width / 2.0,
                    wheel_center[1] - forward_y * wheel_length / 2.0 - left_y * wheel_width / 2.0,
                ),
                (
                    wheel_center[0] - forward_x * wheel_length / 2.0 + left_x * wheel_width / 2.0,
                    wheel_center[1] - forward_y * wheel_length / 2.0 + left_y * wheel_width / 2.0,
                ),
            ]
            index = (0 if front > 0 else 2) + (0 if side > 0 else 1)
            wheels.append((wheel, WHEEL_COLORS[index]))

        heading_length = max(body_length * 0.95, body_length / 2.0 + 9.0)
        heading = (
            (
                center_x + forward_x * body_length * 0.05,
                center_y + forward_y * body_length * 0.05,
            ),
            (
                center_x + forward_x * heading_length,
                center_y + forward_y * heading_length,
            ),
        )

        velocity = None
        speed = math.hypot(point.vx, point.vy)
        if speed > 0.01:
            velocity_theta = point.theta
            if not getattr(self, "simulated", False):
                velocity_theta = display_theta
            world_vx, world_vy = body_to_world_velocity(point.vx, point.vy, velocity_theta)
            screen_vx, screen_vy = view.rotate_delta(world_vx, world_vy)
            delta_x = screen_vx * scale
            delta_y = screen_vy * scale
            raw_length = math.hypot(delta_x, delta_y)
            if raw_length > 1e-9:
                length = min(100.0, max(12.0, raw_length))
                unit_x = delta_x / raw_length
                unit_y = delta_y / raw_length
                velocity = (
                    (center_x, center_y),
                    (center_x + unit_x * length, center_y + unit_y * length),
                    speed,
                )
        return {
            "center": (center_x, center_y),
            "body": body,
            "wheels": wheels,
            "heading": heading,
            "velocity": velocity,
        }

    def _map_draw_scale_bar(self):
        geometry = self._map_scale_bar_geometry(self._map_view)
        if geometry is None:
            return
        x0, y0, x1, y1, text = geometry
        self._map_canvas.create_line(
            x0, y0, x1, y1, fill=MUTED, width=2, tags=("grid",)
        )
        self._map_canvas.create_text(
            (x0 + x1) / 2.0, y0 - 4, text=text,
            fill=MUTED, font=(self.font_family, 8), anchor="s", tags=("grid",),
        )

    def _map_scale_bar_geometry(self, view=None):
        view = self._map_view if view is None else view
        if view.width < 40 or view.height < 40:
            return None
        step = self._map_grid_step(view.pixels_per_m, target_px=72.0)
        length = step * view.pixels_per_m
        if length > view.width * 0.5:
            return None
        x1 = view.width - 16.0
        y1 = view.height - 20.0
        return (x1 - length, y1, x1, y1, "%g m" % step)

    @staticmethod
    def _map_grid_step(pixels_per_m, target_px=64.0):
        if not math.isfinite(pixels_per_m) or pixels_per_m <= 0.0:
            return 1.0
        raw = target_px / pixels_per_m
        power = 10.0 ** math.floor(math.log10(raw))
        for factor in (1.0, 2.0, 5.0, 10.0):
            if raw <= factor * power + 1e-12:
                return factor * power
        return 10.0 * power

    @staticmethod
    def _map_tick_text(value):
        return "%g" % round(float(value), 6)

    def _map_export_csv(self):
        if len(self._trajectory) == 0:
            self._log("Chưa có dữ liệu bản đồ để xuất CSV", "warn")
            self._toast("Chưa có dữ liệu bản đồ", "warn")
            return
        path = filedialog.asksaveasfilename(
            parent=self.root,
            title="Xuất quỹ đạo CSV",
            defaultextension=".csv",
            filetypes=(("CSV", "*.csv"), ("Tất cả", "*.*")),
            initialfile="odometry-map.csv",
        )
        if not path:
            return
        try:
            points = self._trajectory.points
            start_s = points[0].t_s
            with open(path, "w", newline="", encoding="utf-8") as handle:
                writer = csv.writer(handle)
                writer.writerow(
                    (
                        "elapsed_s",
                        "x_m",
                        "y_m",
                        "heading_deg",
                        "vx_m_s",
                        "vy_m_s",
                        "omega_rad_s",
                        "total_distance_m",
                    )
                )
                for point in points:
                    writer.writerow(
                        (
                            "%.3f" % (point.t_s - start_s),
                            "%.6f" % point.x,
                            "%.6f" % point.y,
                            "%.3f" % math.degrees(point.theta),
                            "%.6f" % point.vx,
                            "%.6f" % point.vy,
                            "%.6f" % point.omega,
                            "%.6f" % point.distance_m,
                        )
                    )
        except OSError as exc:
            self._log("Không xuất được CSV: %s" % exc, "error")
            self._toast("Không xuất được CSV", "error")
            return
        self._log("Đã xuất quỹ đạo CSV %s" % path)
        self._toast("Đã xuất CSV", "success")

    def _map_export_png(self):
        try:
            from PIL import Image  # noqa: F401
        except ImportError:
            self._log("Cần Pillow để xuất PNG: pip install Pillow", "warn")
            self._toast("Cần cài Pillow để xuất PNG", "warn")
            return
        path = filedialog.asksaveasfilename(
            parent=self.root,
            title="Xuất ảnh bản đồ",
            defaultextension=".png",
            filetypes=(("PNG", "*.png"), ("Tất cả", "*.*")),
            initialfile="odometry-map.png",
        )
        if not path:
            return
        try:
            image = self._map_render_image(1200, 800)
            image.save(path, "PNG")
        except Exception as exc:
            self._log("Không xuất được ảnh bản đồ: %s" % exc, "error")
            self._toast("Không xuất được PNG", "error")
            return
        self._log("Đã xuất ảnh bản đồ %s" % path)
        self._toast("Đã xuất PNG", "success")

    def _map_render_image(self, width, height):
        from PIL import Image, ImageDraw

        view = self._map_view.copy()
        old_width = view.width
        old_height = view.height
        if old_width < 20 or old_height < 20:
            old_width = width
            old_height = height
            view.pixels_per_m = 100.0
        factor = min(float(width) / old_width, float(height) / old_height)
        view.set_size(width, height)
        view.pixels_per_m = min(
            MapViewport.MAX_SCALE,
            max(MapViewport.MIN_SCALE, view.pixels_per_m * factor),
        )

        image = Image.new("RGB", (width, height), CHART_BG)
        draw = ImageDraw.Draw(image)
        self._map_pil_grid(draw, view, width, height)

        points = list(self._trajectory)
        if len(points) >= 2:
            draw.line(
                [view.world_to_screen(point.x, point.y) for point in points],
                fill=ACCENT,
                width=3,
                joint="curve",
            )
        elif not points:
            draw.text((width / 2.0 - 60, height / 2.0), "No odometry data", fill=DIM)

        home = self._home_values()
        if home is not None:
            home_x, home_y, home_theta = home
            center_x, center_y = view.world_to_screen(home_x, home_y)
            tip_x, tip_y = view.world_to_screen(
                home_x + 0.18 * math.cos(math.radians(home_theta)),
                home_y + 0.18 * math.sin(math.radians(home_theta)),
            )
            draw.ellipse(
                (center_x - 6, center_y - 6, center_x + 6, center_y + 6),
                outline=PURPLE,
                width=2,
            )
            draw.line((center_x, center_y, tip_x, tip_y), fill=PURPLE, width=2)
            self._map_pil_arrow_head(draw, (center_x, center_y), (tip_x, tip_y), PURPLE, 7)
            draw.text((center_x + 9, center_y - 12), "H", fill=PURPLE)

        start = self._trajectory.start
        if start is not None:
            start_x, start_y = view.world_to_screen(start.x, start.y)
            draw.ellipse(
                (start_x - 5, start_y - 5, start_x + 5, start_y + 5),
                fill=GREEN,
                outline=CHART_BG,
            )
            draw.text((start_x + 7, start_y - 6), "S", fill=GREEN)

        point = self._trajectory.current
        if point is not None:
            geometry = self._map_robot_geometry(point, view)
            if geometry is not None:
                draw.polygon(geometry["body"], fill=CARD_ALT, outline=ACCENT)
                for polygon, color in geometry["wheels"]:
                    draw.polygon(polygon, fill=color, outline=CHART_BG)
                heading_start, heading_end = geometry["heading"]
                draw.line((heading_start, heading_end), fill=GREEN, width=3)
                self._map_pil_arrow_head(draw, heading_start, heading_end, GREEN, 9)
                velocity = geometry["velocity"]
                if velocity is not None:
                    start_point, end_point, speed = velocity
                    draw.line((start_point, end_point), fill=PURPLE, width=3)
                    self._map_pil_arrow_head(draw, start_point, end_point, PURPLE, 9)
                    draw.text(
                        (end_point[0] + 5, end_point[1] - 14),
                        "v %.2f" % speed,
                        fill=PURPLE,
                    )
                center_x, center_y = geometry["center"]
                draw.ellipse(
                    (center_x - 2, center_y - 2, center_x + 2, center_y + 2),
                    fill=ACCENT,
                )

        geometry = self._map_scale_bar_geometry(view)
        if geometry is not None:
            x0, y0, x1, y1, text = geometry
            draw.line((x0, y0, x1, y1), fill=MUTED, width=2)
            draw.text(((x0 + x1) / 2.0 - 10, y0 - 14), text, fill=MUTED)
        draw.text(
            (14, 10),
            "ODOMETRY MAP - total %.3f m - displacement %.3f m"
            % (
                self._trajectory.statistics()["total_distance_m"],
                self._trajectory.statistics()["displacement_m"],
            ),
            fill=TEXT,
        )
        return image

    def _map_pil_grid(self, draw, view, width, height):
        if not self._map_show_grid:
            return
        step = self._map_grid_step(view.pixels_per_m)
        if step <= 0.0:
            return
        corners = [
            view.screen_to_world(0, 0),
            view.screen_to_world(width, 0),
            view.screen_to_world(width, height),
            view.screen_to_world(0, height),
        ]
        min_x = min(point[0] for point in corners)
        max_x = max(point[0] for point in corners)
        min_y = min(point[1] for point in corners)
        max_y = max(point[1] for point in corners)
        start_x = math.ceil(min_x / step) * step
        start_y = math.ceil(min_y / step) * step
        count_x = int((max_x - start_x) / step) + 1
        count_y = int((max_y - start_y) / step) + 1
        if count_x > 200 or count_y > 200:
            return
        for index in range(count_x):
            value = start_x + index * step
            first = view.world_to_screen(value, min_y - step)
            second = view.world_to_screen(value, max_y + step)
            label = first if first[1] > second[1] else second
            color = MUTED if abs(value) < step * 0.01 else TROUGH
            draw.line((first[0], first[1], second[0], second[1]), fill=color, width=1)
            draw.text((label[0] + 2, label[1] - 16), self._map_tick_text(value), fill=DIM)
        for index in range(count_y):
            value = start_y + index * step
            first = view.world_to_screen(min_x - step, value)
            second = view.world_to_screen(max_x + step, value)
            label = first if first[0] < second[0] else second
            color = MUTED if abs(value) < step * 0.01 else TROUGH
            draw.line((first[0], first[1], second[0], second[1]), fill=color, width=1)
            draw.text((label[0] + 5, label[1] - 12), self._map_tick_text(value), fill=DIM)

    @staticmethod
    def _map_pil_arrow_head(draw, start, end, color, size):
        delta_x = end[0] - start[0]
        delta_y = end[1] - start[1]
        length = math.hypot(delta_x, delta_y)
        if length < 1e-6:
            return
        unit_x = delta_x / length
        unit_y = delta_y / length
        base_x = end[0] - unit_x * size
        base_y = end[1] - unit_y * size
        perp_x = -unit_y * size * 0.55
        perp_y = unit_x * size * 0.55
        draw.polygon(
            (end, (base_x + perp_x, base_y + perp_y), (base_x - perp_x, base_y - perp_y)),
            fill=color,
        )

    def _handle_reset_feedback(self, snapshot):
        error = snapshot.get("reset_error", "")
        if error and error != self._last_reset_error:
            message = "RESET FAULT bị từ chối: %s" % error
            self._toast(message, "error")
            self._log(message, "error")
        self._last_reset_error = error

    @staticmethod
    def _widget_alive(widget):
        exists = getattr(widget, "winfo_exists", None)
        if not callable(exists):
            return True
        try:
            return bool(exists())
        except tk.TclError:
            return False

    def _tick(self):
        """Cập nhật GUI mỗi 50 ms: status, telemetry, odometry, chart"""
        self._tick_after = None
        if getattr(self, "_closed", False):
            return
        if not self._widget_alive(self.root):
            self._closed = True
            return
        try:
            fresh = self.link.telemetry_fresh()
            snapshot = self.link.snapshot()
            self._handle_reset_feedback(snapshot)
            position = snapshot.get("position") or {}
            update_position = getattr(self, "_update_position_panel", None)
            if callable(update_position):
                update_position(position)
            finished_seq = position.get("finished_seq")
            if finished_seq != getattr(self, "_position_last_finished_seq", 0):
                self._position_last_finished_seq = finished_seq
                log_metrics = getattr(self, "_log_position_metrics", None)
                if position.get("metrics") and callable(log_metrics):
                    log_metrics(position["metrics"])
                    auto_home = getattr(self, "_maybe_auto_home", None)
                    if callable(auto_home):
                        auto_home(position["metrics"])
            run_seq = position.get("run_seq")
            if run_seq != getattr(self, "_position_run_seq", -1):
                self._position_run_seq = run_seq
                draw_full = getattr(self, "_map_draw_full", None)
                if hasattr(self, "_map_canvas") and callable(draw_full):
                    self._map_needs_draw = True

            telemetry = snapshot["telemetry"]
            safety_state = snapshot.get("safety_state")
            if (
                safety_state == "STALE_LATCHED"
                and getattr(self, "_last_safety_state", None) != "STALE_LATCHED"
            ):
                RobotGUI._on_safety_latch(self)
            self._last_safety_state = safety_state

            stopped = bool(snapshot.get("safety_latched"))
            connected = bool(snapshot["connected"])
            if connected and fresh and stopped:
                status = "ĐÃ DỪNG"
                color = YELLOW
                stop_button_color = YELLOW
            elif connected and fresh:
                status = "MÔ PHỎNG" if self.simulated else "ĐÃ KẾT NỐI"
                color = YELLOW if self.simulated else GREEN
                stop_button_color = GREEN
            elif connected:
                status = "CHỜ TELEMETRY"
                color = YELLOW
                stop_button_color = YELLOW
            else:
                status = "MẤT KẾT NỐI"
                color = RED
                self._stop_blink = not getattr(self, "_stop_blink", False)
                stop_button_color = RED if self._stop_blink else BG

            if getattr(self, "_stop_button_color", None) != stop_button_color:
                self._stop_button_color = stop_button_color
                live_buttons = []
                for button in self._stop_buttons:
                    if not self._widget_alive(button):
                        continue
                    live_buttons.append(button)
                    try:
                        button.configure(bg=stop_button_color)
                    except tk.TclError:
                        continue
                self._stop_buttons = live_buttons

            status_key = (status, color)
            if status_key != getattr(self, "_last_status_key", None):
                self._last_status_key = status_key
                self.status_var.set(status)
                self.status_label.configure(fg=WARN if color == YELLOW else color)
                self.status_dot.itemconfig(self._status_dot_id, fill=color)

            if not connected:
                detail = " — %s" % snapshot["error"][:70] if snapshot["error"] else ""
                self._set_banner("MẤT KẾT NỐI — đang tự động kết nối lại%s" % detail)
            elif not fresh:
                self._set_banner("CHỜ TELEMETRY — kiểm tra nguồn STM32 hoặc cáp UART")
            elif snapshot.get("fault_code", 0):
                code = snapshot["fault_code"]
                mask = snapshot.get("fault_mask", 0)
                name = "FAULT_RUNAWAY" if code == 2 else "FAULT_ENCODER_FEEDBACK"
                self._set_banner(
                    "%s — code=%d mask=0x%02X. Kiểm tra dây/chạy lồng rồi RESET FAULT."
                    % (name, code, mask)
                )
            else:
                # Trạng thái "đã dừng" là bình thường: chỉ hiện ở tiêu đề (ĐÃ DỪNG),
                # không bật banner cảnh báo (banner chỉ dành cho sự cố thật).
                self._set_banner(None)

            if self._last_connected is not None:
                if connected and not self._last_connected:
                    self._toast("Đã kết nối lại", "success")
                elif not connected and self._last_connected:
                    self._toast("Mất kết nối — đang thử lại", "error")
            if connected and self._last_fresh and not fresh:
                self._toast("Telemetry bị gián đoạn", "warn")
            self._last_connected = connected
            self._last_fresh = fresh

            if snapshot["age_s"] is not None:
                age_ms = snapshot["age_s"] * 1000.0
                age_text = "telemetry %.0f ms" % age_ms
                age_color = GREEN if age_ms < 120.0 else (TEXT if age_ms < 500.0 else RED)
            else:
                age_text = "telemetry --"
                age_color = DIM
            if getattr(self, "_last_age_text", None) != age_text:
                self._last_age_text = age_text
                self.age_var.set(age_text)
            if getattr(self, "_last_age_color", None) != age_color:
                self._last_age_color = age_color
                self.age_label.configure(fg=age_color)

            if getattr(self, "_last_conn_state", None) != status:
                self._last_conn_state = status
                self.conn_state_var.set(status)
            conn_age = "%.0f ms" % (snapshot["age_s"] * 1000.0) if snapshot["age_s"] is not None else "--"
            if getattr(self, "_last_conn_age", None) != conn_age:
                self._last_conn_age = conn_age
                self.conn_age_var.set(conn_age)

            error = snapshot.get("error") or ""
            if error != getattr(self, "_last_error", ""):
                self.conn_error_var.set(error[:120])
                if error:
                    self._log(error, "error")
                self._last_error = error

            mode = snapshot["mode"]
            labels = {
                "velocity": ("VẬN TỐC", ACCENT),
                "rpm": ("RPM", YELLOW),
                "manual": ("PWM", PURPLE),
            }
            mode_text, mode_color = labels.get(mode, (mode.upper(), ACCENT))
            mode_key = (mode_text, mode_color)
            if mode_key != getattr(self, "_last_mode_key", None):
                self._last_mode_key = mode_key
                self.mode_var.set(mode_text)
                self.mode_badge.configure(bg=mode_color, fg=contrast_fg(mode_color))

            if mode == "rpm":
                target = "B1 %.1f · B2 %.1f\nB3 %.1f · B4 %.1f" % tuple(snapshot["target_rpm"])
            elif mode == "manual":
                target = "Bánh %d · duty %.3f" % snapshot["manual"]
            else:
                target = "vx %.2f   vy %.2f   ω %.2f" % tuple(snapshot["target_velocity"])
            if target != getattr(self, "_last_target_text", None):
                self._last_target_text = target
                self.target_var.set(target)

            if telemetry is not None:
                telemetry_signature = (
                    telemetry.t_ms,
                    tuple(telemetry.rpm_actual),
                    tuple(telemetry.rpm_setpoint),
                )
                if telemetry_signature != getattr(self, "_last_telemetry_signature", None):
                    actual = telemetry.rpm_actual
                    setpoint = telemetry.rpm_setpoint
                    for index in range(4):
                        self.rpm_labels[index].configure(text="%+.1f" % actual[index])
                        self.sp_labels[index].configure(text="SP %+.1f" % setpoint[index])
                        self._draw_wheel_bar(index, actual[index], setpoint[index])
                    if telemetry.t_ms != getattr(self, "_last_telemetry_t", None):
                        if not self._chart_paused:
                            self.history.append(tuple(actual))
                            self.history_times.append(time.monotonic())
                            self.history_setpoints.append(tuple(setpoint))
                            self._chart_dirty = True
                        self._telemetry_log.append((telemetry.t_ms, tuple(actual), tuple(setpoint)))
                        self._last_telemetry_t = telemetry.t_ms
                    self._last_telemetry_signature = telemetry_signature

                if self._pulse_active:
                    elapsed = time.monotonic() - self._pulse_on_start
                    index = self._pulse_wheels()[0]
                    phase_target = self._pulse_plan[self._pulse_index][0] if self._pulse_plan else 0.0
                    if elapsed <= self._pulse_on_duration + 0.05:
                        self._pulse_samples.append((elapsed, telemetry.rpm_actual[index]))
                    self._pulse_plot.append((elapsed, phase_target, telemetry.rpm_actual[index]))
                    self._pulse_chart_dirty = True
            else:
                if getattr(self, "_last_telemetry_signature", None) != ("none",):
                    for index in range(4):
                        self.rpm_labels[index].configure(text="--")
                        self.sp_labels[index].configure(text="SP --")
                        self._draw_wheel_bar(index, None, None)
                    self._last_telemetry_signature = ("none",)

            self._update_pulse_live(telemetry)

            if self._pulse_active or getattr(self, "_pulse_chart_dirty", False):
                self._draw_pulse_chart()
                self._pulse_chart_dirty = False

            if getattr(self, "_chart_dirty", False):
                self._draw_chart()
                self._chart_dirty = False

            if getattr(self, "_motion_labels_dirty", True):
                self._update_motion_labels()
                self._motion_labels_dirty = False

            pose = snapshot["pose"]
            pose_text = "x %.3f m   y %.3f m   θ %.1f°" % (pose.x, pose.y, math.degrees(pose.theta))
            if pose_text != getattr(self, "_last_pose_text", None):
                self._last_pose_text = pose_text
                self.pose_var.set(pose_text)
            distance_text = "quãng đường %.3f m" % snapshot["distance_m"]
            if distance_text != getattr(self, "_last_distance_text", None):
                self._last_distance_text = distance_text
                self.distance_var.set(distance_text)

            self._update_map(snapshot)

            footer_text = (
                "Mô phỏng · lệnh %d Hz" % int(1.0 / max(self.config.command_period_s, 1e-6))
                if self.simulated
                else "%s · %s" % (self.config.connection_label, self.config.connection_detail)
            )
            if footer_text != getattr(self, "_last_footer_text", None):
                self._last_footer_text = footer_text
                self.footer_var.set(footer_text)
        except tk.TclError:
            if getattr(self, "_closed", False) or not self._widget_alive(self.root):
                self._closed = True
                return
            raise

        if not getattr(self, "_closed", False) and self._widget_alive(self.root):
            self._tick_after = self.root.after(50, self._tick)

    def _on_close(self):
        """Đóng cửa sổ GUI: dừng xung và gửi STOP trước khi thoát."""
        if getattr(self, "_closed", False):
            return
        if getattr(self, "_sign_check_active", False):
            RobotGUI._sign_check_cancel(self, "đóng cửa sổ")
        self._closed = True
        for after_attr in ("_tick_after", "_pulse_after_id", "_toast_after", "_onboarding_after"):
            after_id = getattr(self, after_attr, None)
            if after_id is not None:
                try:
                    self.root.after_cancel(after_id)
                except tk.TclError:
                    pass
                setattr(self, after_attr, None)
        self._pulse_stop(send_stop=True)
        try:
            destroy = getattr(self.root, "destroy", None)
            if callable(destroy):
                destroy()
        except tk.TclError:
            pass

    def run(self):
        """Chạy mainloop Tkinter"""
        self.root.mainloop()
