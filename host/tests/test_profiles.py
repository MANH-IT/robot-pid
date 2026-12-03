"""Test hồ sơ cấu hình GUI."""

import json
import os

import pytest

from robot_host import profiles


def sample():
    return {
        "version": profiles.PROFILE_VERSION,
        "name": "Hồ sơ PID 1",
        "saved_at": "2026-01-01T00:00:00+00:00",
        "motion": {"speed": 0.4, "turn": 1.0},
        "pid": {"wheel": 1, "kp": 0.0035, "ki": 0.015, "kd": 0.00015},
        "deadzone": {"wheel": 2, "value": 0.08},
        "theme": "dark",
    }


def test_make_profile_normalizes_name_and_timestamp():
    profile = profiles.make_profile(
        "  Hồ sơ   mới ",
        0.5,
        1.2,
        3,
        0.01,
        0.02,
        0.001,
        4,
        0.1,
        "light",
    )
    assert profile["name"] == "Hồ sơ mới"
    assert profile["saved_at"]
    assert profile["pid"]["wheel"] == 3
    assert profile["deadzone"]["value"] == 0.1


def test_save_load_roundtrip(tmp_path):
    target = tmp_path / "ho-so.json"
    profiles.save_profile(target, sample())
    loaded = profiles.load_profile(target)
    assert loaded["name"] == "Hồ sơ PID 1"
    assert loaded["theme"] == "dark"
    assert loaded["motion"]["speed"] == 0.4


def test_validation_rejects_bad_values():
    for mutate in (
        lambda data: data.update({"version": 99}),
        lambda data: data.update({"theme": "blue"}),
        lambda data: data["motion"].update({"speed": 0}),
        lambda data: data["motion"].update({"turn": 99}),
        lambda data: data["pid"].update({"wheel": 5}),
        lambda data: data["pid"].update({"kp": -1}),
        lambda data: data["deadzone"].update({"value": 0.9}),
        lambda data: data.pop("deadzone"),
    ):
        data = sample()
        mutate(data)
        with pytest.raises(profiles.ProfileError):
            profiles.validate_profile(data)


def test_home_is_optional_and_roundtrips():
    data = sample()
    data["home"] = {"x": 1.5, "y": -2.0, "theta_deg": 45.0}
    validated = profiles.validate_profile(data)
    assert validated["home"] == {"x": 1.5, "y": -2.0, "theta_deg": 45.0}
    assert "home" not in profiles.validate_profile(sample())


def test_validation_rejects_bad_home():
    data = sample()
    data["home"] = {"x": "bad", "y": 0.0, "theta_deg": 0.0}
    with pytest.raises(profiles.ProfileError):
        profiles.validate_profile(data)


def test_limits_follow_robot_configuration():
    data = sample()
    data["motion"]["speed"] = 1.5
    data["motion"]["turn"] = 2.0
    with pytest.raises(profiles.ProfileError):
        profiles.validate_profile(data, speed_max=1.2)
    assert profiles.validate_profile(data, speed_max=2.0)["motion"]["speed"] == 1.5


def test_load_rejects_missing_and_corrupt(tmp_path):
    with pytest.raises(profiles.ProfileError):
        profiles.load_profile(tmp_path / "missing.json")
    broken = tmp_path / "broken.json"
    broken.write_text("{not json", encoding="utf-8")
    with pytest.raises(profiles.ProfileError):
        profiles.load_profile(broken)


def test_save_failure_raises(tmp_path):
    blocker = tmp_path / "blocker"
    blocker.write_text("x", encoding="utf-8")
    with pytest.raises(profiles.ProfileError):
        profiles.save_profile(blocker / "profile.json", sample())


def test_default_path_slugifies_vietnamese(tmp_path):
    path = profiles.default_path("Hồ sơ PID 1", tmp_path)
    assert path.name == "ho-so-pid-1.json"


def test_list_profiles_skips_invalid_and_sorts(tmp_path):
    older = tmp_path / "older.json"
    newer = tmp_path / "newer.json"
    profiles.save_profile(older, sample())
    data = sample()
    data["name"] = "Mới hơn"
    profiles.save_profile(newer, data)
    (tmp_path / "bad.json").write_text("[]", encoding="utf-8")
    os.utime(older, (1000, 1000))
    os.utime(newer, (2000, 2000))
    items = profiles.list_profiles(tmp_path)
    assert [item["profile"]["name"] for item in items] == ["Mới hơn", "Hồ sơ PID 1"]


def test_saved_file_is_utf8_json(tmp_path):
    target = tmp_path / "profile.json"
    profiles.save_profile(target, sample())
    raw = target.read_text(encoding="utf-8")
    assert "Hồ sơ PID 1" in raw
    assert json.loads(raw)["version"] == profiles.PROFILE_VERSION
