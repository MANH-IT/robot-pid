"""Lưu/đọc tuỳ chọn giao diện bền vững (onboarding, ...)."""

import json
import os
from pathlib import Path


def prefs_path():
    override = os.environ.get("ROBOT_PID_UI_PREFS")
    if override:
        return Path(override)
    base = os.environ.get("XDG_CONFIG_HOME")
    if not base:
        base = os.path.join(os.path.expanduser("~"), ".config")
    return Path(base) / "robot-pid" / "ui.json"


def load_prefs(path=None):
    target = Path(path) if path else prefs_path()
    try:
        data = json.loads(target.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def save_prefs(data, path=None):
    target = Path(path) if path else prefs_path()
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(target.name + ".tmp")
        temporary.write_text(
            json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        os.replace(temporary, target)
    except OSError:
        return False
    return True
