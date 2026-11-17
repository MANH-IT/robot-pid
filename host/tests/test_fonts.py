from robot_host.gui import RobotGUI


def test_pick_font_prefers_first_available_candidate():
    families = {"DejaVu Sans", "Ubuntu"}
    candidates = ("Arial", "Ubuntu", "DejaVu Sans")
    assert RobotGUI._pick_font(families, candidates, "fixed") == "Ubuntu"


def test_pick_font_uses_default_when_no_candidate_is_available():
    assert RobotGUI._pick_font({"fixed"}, ("Arial", "DejaVu Sans"), "fixed") == "fixed"


def test_pick_font_keeps_windows_font_preference():
    families = {"Arial", "Segoe UI", "Ubuntu"}
    candidates = ("Arial", "Segoe UI", "Ubuntu")
    assert RobotGUI._pick_font(families, candidates, "fixed") == "Arial"
