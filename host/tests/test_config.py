import math

import pytest

from robot_host.config import RobotConfig


def test_copy_preserves_serial_fields():
    config = RobotConfig(transport="serial", serial_port="/dev/ttyUSB1", baudrate=115200)

    copied = config.copy()

    assert copied is not config
    assert copied.transport == "serial"
    assert copied.serial_port == "/dev/ttyUSB1"
    assert copied.baudrate == 115200


@pytest.mark.parametrize(
    "kwargs",
    [
        {"wheel_radius_m": 0.0},
        {"wheelbase_m": -0.1},
        {"track_width_m": math.inf},
        {"max_wheel_rpm": math.nan},
        {"command_rate_hz": 0.0},
        {"telemetry_timeout_s": -1.0},
        {"max_linear_speed": math.inf},
        {"max_angular_speed": 0.0},
        {"counts_per_rev": 0},
        {"pos_kpx": math.nan},
        {"pos_timeout": math.inf},
        {"transport": "tcp"},
    ],
)
def test_config_rejects_invalid_numbers(kwargs):
    with pytest.raises(ValueError):
        RobotConfig(**kwargs)
