"""Palette màu và tiện ích tương phản cho GUI.

Mỗi palette có cùng bộ khoá để `gui.set_theme()` có thể hoán đổi toàn bộ
màu chỉ bằng cách cập nhật biến module, không cần sửa từng widget.
"""

LIGHT = {
    "BG": "#ffffff",
    "HEADER_BG": "#ffffff",
    "PANEL": "#f6f8fa",
    "CARD": "#ffffff",
    "CARD_ALT": "#f3f6f9",
    "BORDER": "#d0d7de",
    "TEXT": "#1f2328",
    "MUTED": "#57606a",
    "DIM": "#67717b",
    "ACCENT": "#0969da",
    "ACCENT_HOVER": "#0550ae",
    "ACCENT_TEXT": "#0969da",
    "GREEN": "#1a7f37",
    "GREEN_HOVER": "#116329",
    "YELLOW": "#f57c00",
    "WARN": "#9a4d00",
    "RED": "#cf222e",
    "RED_HOVER": "#a40e26",
    "PURPLE": "#8250df",
    "CYAN": "#0e7490",
    "INPUT": "#ffffff",
    "TROUGH": "#eaeef2",
    "CHART_BG": "#ffffff",
    "NEUTRAL_HOVER": "#e7edf3",
    "BANNER_BG": "#fff4e5",
    "WHEEL_COLORS": ("#d32f2f", "#1565c0", "#9a6700", "#00695c"),
}

DARK = {
    "BG": "#0d1117",
    "HEADER_BG": "#010409",
    "PANEL": "#161b22",
    "CARD": "#161b22",
    "CARD_ALT": "#21262d",
    "BORDER": "#30363d",
    "TEXT": "#e6edf3",
    "MUTED": "#9da7b3",
    "DIM": "#8b949e",
    "ACCENT": "#1f6feb",
    "ACCENT_HOVER": "#1158c7",
    "ACCENT_TEXT": "#58a6ff",
    "GREEN": "#3fb950",
    "GREEN_HOVER": "#56d364",
    "YELLOW": "#d29922",
    "WARN": "#e3b341",
    "RED": "#f85149",
    "RED_HOVER": "#ff7b72",
    "PURPLE": "#bc8cff",
    "CYAN": "#22d3ee",
    "INPUT": "#0d1117",
    "TROUGH": "#30363d",
    "CHART_BG": "#0d1117",
    "NEUTRAL_HOVER": "#30363d",
    "BANNER_BG": "#3d2a12",
    "WHEEL_COLORS": ("#ff7b72", "#79c0ff", "#e3b341", "#56d4dd"),
}

PALETTES = {"light": LIGHT, "dark": DARK}
THEME_NAMES = tuple(PALETTES.keys())
DARK_TEXT = "#0d1117"
WHITE_TEXT = "#ffffff"


def _linear(channel):
    channel = channel / 255.0
    if channel <= 0.04045:
        return channel / 12.92
    return ((channel + 0.055) / 1.055) ** 2.4


def relative_luminance(hex_color):
    """Độ sáng tương đối theo WCAG 2.x."""
    value = hex_color.lstrip("#")
    if len(value) != 6:
        raise ValueError("màu phải có dạng #rrggbb: %r" % hex_color)
    red, green, blue = (int(value[i : i + 2], 16) for i in (0, 2, 4))
    return 0.2126 * _linear(red) + 0.7152 * _linear(green) + 0.0722 * _linear(blue)


def contrast_ratio(color_a, color_b):
    """Tỉ lệ tương phản giữa hai màu (>= 4.5 là WCAG AA cho chữ thường)."""
    light = max(relative_luminance(color_a), relative_luminance(color_b))
    dark = min(relative_luminance(color_a), relative_luminance(color_b))
    return (light + 0.05) / (dark + 0.05)


def contrast_fg(background):
    """Chọn chữ trắng hoặc đậm sao cho tương phản cao hơn trên nền cho trước."""
    white = contrast_ratio(WHITE_TEXT, background)
    dark = contrast_ratio(DARK_TEXT, background)
    return WHITE_TEXT if white >= dark else DARK_TEXT
