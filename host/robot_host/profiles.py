"""Hồ sơ cấu hình GUI: PID, dead-zone, tốc độ và giao diện."""

import json
import math
import os
import re
import unicodedata
from datetime import datetime, timezone
from pathlib import Path

PROFILE_VERSION = 1
THEMES = ("light", "dark")
PID_WHEELS = range(1, 5)


class ProfileError(ValueError):
    """Hồ sơ không hợp lệ hoặc không đọc/ghi được."""


def profiles_dir():
    override = os.environ.get("ROBOT_PID_PROFILE_DIR")
    if override:
        return Path(override)
    base = os.environ.get("XDG_CONFIG_HOME")
    if not base:
        base = os.path.join(os.path.expanduser("~"), ".config")
    return Path(base) / "robot-pid" / "profiles"


def slugify(name):
    normalized = (
        unicodedata.normalize("NFKD", str(name)).encode("ascii", "ignore").decode("ascii")
    )
    slug = re.sub(r"[^A-Za-z0-9]+", "-", normalized).strip("-").lower()
    return slug[:60] or "profile"


def default_path(name, directory=None):
    root = Path(directory) if directory else profiles_dir()
    return root / ("%s.json" % slugify(name))


def make_profile(
    name,
    speed,
    turn,
    pid_wheel,
    kp,
    ki,
    kd,
    deadzone_wheel,
    deadzone,
    theme,
    speed_max=1.2,
    turn_max=2.5,
    home=None,
):
    data = {
        "version": PROFILE_VERSION,
        "name": name,
        "saved_at": datetime.now(timezone.utc).replace(microsecond=0).isoformat(),
        "motion": {"speed": speed, "turn": turn},
        "pid": {
            "wheel": pid_wheel,
            "kp": kp,
            "ki": ki,
            "kd": kd,
        },
        "deadzone": {"wheel": deadzone_wheel, "value": deadzone},
        "theme": theme,
    }
    if home is not None:
        data["home"] = home
    return validate_profile(data, speed_max=speed_max, turn_max=turn_max)


def _number(value, label):
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise ProfileError("%s phải là số" % label)
    if not math.isfinite(result):
        raise ProfileError("%s phải là số hữu hạn" % label)
    return result


def _wheel(value, label):
    try:
        result = int(value)
    except (TypeError, ValueError):
        raise ProfileError("%s phải là số nguyên" % label)
    if result not in PID_WHEELS:
        raise ProfileError("%s phải nằm trong 1..4" % label)
    return result


def _bounded(value, label, low, high):
    if not low <= value <= high:
        raise ProfileError("%s phải nằm trong %g..%g" % (label, low, high))
    return value


def _home(value):
    if not isinstance(value, dict):
        raise ProfileError("HOME phải là một JSON object")
    return {
        "x": _number(value.get("x"), "HOME x"),
        "y": _number(value.get("y"), "HOME y"),
        "theta_deg": _number(value.get("theta_deg"), "HOME theta"),
    }


def validate_profile(data, speed_max=1.2, turn_max=2.5):
    if not isinstance(data, dict):
        raise ProfileError("Hồ sơ phải là một JSON object")
    if data.get("version") != PROFILE_VERSION:
        raise ProfileError("Phiên bản hồ sơ không được hỗ trợ")

    motion = data.get("motion")
    pid = data.get("pid")
    deadzone = data.get("deadzone")
    if not all(isinstance(item, dict) for item in (motion, pid, deadzone)):
        raise ProfileError("Hồ sơ thiếu mục motion/pid/deadzone")

    speed = _bounded(_number(motion.get("speed"), "Tốc độ"), "Tốc độ", 0.01, speed_max)
    turn = _bounded(_number(motion.get("turn"), "Tốc độ xoay"), "Tốc độ xoay", 0.01, turn_max)
    pid_wheel = _wheel(pid.get("wheel"), "Bánh PID")
    kp = _bounded(_number(pid.get("kp"), "Kp"), "Kp", 0.0, 1.0)
    ki = _bounded(_number(pid.get("ki"), "Ki"), "Ki", 0.0, 1.0)
    kd = _bounded(_number(pid.get("kd"), "Kd"), "Kd", 0.0, 0.1)
    deadzone_wheel = _wheel(deadzone.get("wheel"), "Bánh dead-zone")
    deadzone_value = _bounded(
        _number(deadzone.get("value"), "Dead-zone"), "Dead-zone", 0.0, 0.5
    )
    theme = data.get("theme")
    if theme not in THEMES:
        raise ProfileError("Giao diện phải là light hoặc dark")

    name = " ".join(str(data.get("name") or "Hồ sơ").split())[:80] or "Hồ sơ"
    saved_at = str(data.get("saved_at") or "")
    result = {
        "version": PROFILE_VERSION,
        "name": name,
        "saved_at": saved_at,
        "motion": {"speed": speed, "turn": turn},
        "pid": {"wheel": pid_wheel, "kp": kp, "ki": ki, "kd": kd},
        "deadzone": {"wheel": deadzone_wheel, "value": deadzone_value},
        "theme": theme,
    }
    if "home" in data:
        result["home"] = _home(data.get("home"))
    return result


def save_profile(path, profile, speed_max=1.2, turn_max=2.5):
    validated = validate_profile(profile, speed_max=speed_max, turn_max=turn_max)
    target = Path(path)
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(target.name + ".tmp")
        temporary.write_text(
            json.dumps(validated, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary, target)
    except OSError as exc:
        raise ProfileError("Không ghi được hồ sơ: %s" % exc)
    return target


def load_profile(path, speed_max=1.2, turn_max=2.5):
    target = Path(path)
    try:
        text = target.read_text(encoding="utf-8")
    except OSError as exc:
        raise ProfileError("Không đọc được hồ sơ: %s" % exc)
    try:
        data = json.loads(text)
    except ValueError:
        raise ProfileError("File hồ sơ không phải JSON hợp lệ")
    return validate_profile(data, speed_max=speed_max, turn_max=turn_max)


def list_profiles(directory=None, speed_max=1.2, turn_max=2.5):
    root = Path(directory) if directory else profiles_dir()
    try:
        candidates = list(root.glob("*.json"))
    except OSError:
        return []
    found = []
    for path in candidates:
        try:
            profile = load_profile(
                path, speed_max=speed_max, turn_max=turn_max
            )
        except ProfileError:
            continue
        try:
            modified = path.stat().st_mtime
        except OSError:
            continue
        found.append({"path": path, "profile": profile, "mtime": modified})
    found.sort(key=lambda item: item["mtime"], reverse=True)
    return found
