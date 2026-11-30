import os
import sys

allowed = frozenset(
    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._~-"
)
max_length = 122
token = os.environ.get("ROBOT_CONTROL_TOKEN", "")

if not token or len(token) > max_length or any(character not in allowed for character in token):
    sys.stderr.write(
        "ERROR: ROBOT_CONTROL_TOKEN is required to build esp8266 firmware. "
        "Use 1-122 characters from [A-Za-z0-9._~-].\n"
    )
    sys.exit(1)
