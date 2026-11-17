"""Test lưu/đọc tuỳ chọn giao diện."""

from robot_host import ui_prefs


def test_missing_file_returns_empty(tmp_path):
    assert ui_prefs.load_prefs(tmp_path / "missing.json") == {}


def test_roundtrip_preserves_vietnamese(tmp_path):
    target = tmp_path / "config" / "ui.json"
    data = {"onboarding_done": True, "ghi_chu": "Nền tối"}
    assert ui_prefs.save_prefs(data, target)
    assert ui_prefs.load_prefs(target) == data
    assert "Nền tối" in target.read_text(encoding="utf-8")


def test_corrupt_or_non_dict_file_returns_empty(tmp_path):
    target = tmp_path / "ui.json"
    target.write_text("{broken", encoding="utf-8")
    assert ui_prefs.load_prefs(target) == {}
    target.write_text("[1, 2, 3]", encoding="utf-8")
    assert ui_prefs.load_prefs(target) == {}


def test_save_failure_is_reported(tmp_path):
    blocker = tmp_path / "blocker"
    blocker.write_text("not a directory", encoding="utf-8")
    assert not ui_prefs.save_prefs({}, blocker / "ui.json")


def test_prefs_path_honours_env(monkeypatch, tmp_path):
    monkeypatch.delenv("ROBOT_PID_UI_PREFS", raising=False)
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    assert ui_prefs.prefs_path() == tmp_path / "robot-pid" / "ui.json"
    override = tmp_path / "custom.json"
    monkeypatch.setenv("ROBOT_PID_UI_PREFS", str(override))
    assert ui_prefs.prefs_path() == override
