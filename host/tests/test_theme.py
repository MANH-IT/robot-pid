"""Test palette light/dark và tỉ lệ tương phản WCAG."""

from robot_host import gui
from robot_host.theme import PALETTES, contrast_fg, contrast_ratio

TEXT_PAIRS = (
    ("TEXT", "BG"),
    ("TEXT", "CARD"),
    ("TEXT", "CARD_ALT"),
    ("TEXT", "INPUT"),
    ("TEXT", "PANEL"),
    ("TEXT", "BANNER_BG"),
    ("MUTED", "BG"),
    ("MUTED", "CARD"),
    ("DIM", "BG"),
    ("DIM", "CARD"),
    ("ACCENT_TEXT", "CARD"),
    ("ACCENT_TEXT", "CARD_ALT"),
    ("WARN", "BG"),
    ("WARN", "CARD"),
    ("RED", "BG"),
    ("RED", "CARD"),
    ("PURPLE", "CARD"),
    ("GREEN", "BG"),
)

FILLED = (
    "ACCENT",
    "ACCENT_HOVER",
    "GREEN",
    "GREEN_HOVER",
    "RED",
    "RED_HOVER",
    "PURPLE",
    "YELLOW",
    "WARN",
    "TEXT",
    "CARD_ALT",
    "NEUTRAL_HOVER",
)


def test_palettes_have_same_keys():
    assert set(PALETTES["light"]) == set(PALETTES["dark"])
    for name in ("light", "dark"):
        assert len(PALETTES[name]["WHEEL_COLORS"]) == 4


def test_text_contrast_meets_wcag_aa():
    for name, palette in PALETTES.items():
        for fg_key, bg_key in TEXT_PAIRS:
            ratio = contrast_ratio(palette[fg_key], palette[bg_key])
            assert ratio >= 4.5, "%s: %s/%s = %.2f" % (name, fg_key, bg_key, ratio)


def test_button_and_badge_foreground_is_readable():
    for name, palette in PALETTES.items():
        for key in FILLED:
            background = palette[key]
            foreground = contrast_fg(background)
            ratio = contrast_ratio(foreground, background)
            assert ratio >= 4.5, "%s: fg on %s = %.2f" % (name, key, ratio)


def test_chart_colors_have_graphic_contrast():
    for name, palette in PALETTES.items():
        for color in palette["WHEEL_COLORS"]:
            ratio = contrast_ratio(color, palette["CHART_BG"])
            assert ratio >= 3.0, "%s: %s = %.2f" % (name, color, ratio)


def test_set_theme_updates_module_globals():
    try:
        gui.set_theme("dark")
        assert gui.current_theme() == "dark"
        assert gui.BG == PALETTES["dark"]["BG"]
        assert gui.TEXT == PALETTES["dark"]["TEXT"]
    finally:
        gui.set_theme("light")
    assert gui.current_theme() == "light"
    assert gui.BG == PALETTES["light"]["BG"]
