"""Tổng hợp kết quả kiểm tra dấu encoder khi chạy một bánh bằng PWM thủ công."""

import re
from pathlib import Path

MIN_FEEDBACK_RPM = 1.0
SIGN_CHECK_DURATION_S = 3.0
SIGN_CHECK_DUTY = 0.15
WHEEL_BITS = {1: 0x01, 2: 0x02, 3: 0x04, 4: 0x08}
BOARD_H_PATH = Path(__file__).resolve().parents[2] / "firmware" / "include" / "board.h"


def summarize(wheel, duty, rpms):
    samples = [float(value) for value in rpms]
    tail = samples[len(samples) // 2:] if samples else []
    mean_rpm = sum(tail) / len(tail) if tail else 0.0
    feedback = abs(mean_rpm) >= MIN_FEEDBACK_RPM
    matches = feedback and (mean_rpm > 0.0) == (float(duty) > 0.0)
    return {
        "wheel": int(wheel),
        "duty": float(duty),
        "mean_rpm": mean_rpm,
        "feedback": feedback,
        "matches": matches,
    }


def describe(result):
    wheel = result["wheel"]
    duty = result["duty"]
    mean_rpm = result["mean_rpm"]
    direction = "dương" if duty > 0.0 else "âm"
    if not result["feedback"]:
        return (
            "B%d: duty %.3f (%s) nhưng RPM trung bình %.2f — KHÔNG CÓ PHẢN HỒI ENCODER"
            % (wheel, duty, direction, mean_rpm)
        )
    if result["matches"]:
        return (
            "B%d: duty %.3f (%s) và RPM %.2f — CÙNG DẤU (OK)"
            % (wheel, duty, direction, mean_rpm)
        )
    return (
        "B%d: duty %.3f (%s) nhưng RPM %.2f — NGƯỢC DẤU, cần xem lại "
        "MOTOR_INVERT_MASK/ENCODER_INVERT_MASK cho bánh này"
        % (wheel, duty, direction, mean_rpm)
    )


def classify(wheel, duty, rpms, same_direction):
    """Kết luận đảo dấu cho một bánh.

    ``same_direction`` là câu trả lời của người vận hành: bánh có quay CÙNG
    chiều với lệnh không. Kết hợp với dấu RPM (đã qua ENCODER_INVERT hiện tại)
    để quyết định bit cần đảo thêm cho motor và/hoặc encoder.
    """
    result = summarize(wheel, duty, rpms)
    result["same_direction"] = None if same_direction is None else bool(same_direction)
    result["motor_toggle"] = False
    result["encoder_toggle"] = False
    result["ok"] = False
    if not result["feedback"]:
        result["action"] = "NO_FEEDBACK"
        return result
    if same_direction is None:
        result["action"] = "CANCELLED"
        return result
    same = bool(same_direction)
    rpm_consistent = bool(result["matches"])
    result["ok"] = same and rpm_consistent
    result["motor_toggle"] = not same
    result["encoder_toggle"] = same != rpm_consistent
    if result["ok"]:
        result["action"] = "OK"
    elif same:
        result["action"] = "ENCODER"
    elif rpm_consistent:
        result["action"] = "BOTH"
    else:
        result["action"] = "MOTOR"
    return result


ACTION_TEXT = {
    "OK": "OK — không cần đảo",
    "ENCODER": "ĐẢO ENCODER bánh này",
    "MOTOR": "ĐẢO MOTOR bánh này",
    "BOTH": "ĐẢO CẢ MOTOR + ENCODER bánh này",
    "NO_FEEDBACK": "KHÔNG CÓ PHẢN HỒI ENCODER",
    "CANCELLED": "ĐÃ HỦY",
}


def describe_classified(result):
    return "%s -> %s" % (describe(result), ACTION_TEXT.get(result["action"], result["action"]))


def _mask(value):
    return int(value) & 0x0F


def propose_masks(results, motor_mask=0x00, encoder_mask=0x00):
    """Gộp kết quả các bánh đã thử và XOR với mask hiện tại trong board.h.

    Bánh không có phản hồi hoặc chưa thử được giữ nguyên trong danh sách
    ``untested``; không tự sửa board.h.
    """
    motor = _mask(motor_mask)
    encoder = _mask(encoder_mask)
    by_wheel = {int(result["wheel"]): result for result in results}
    tested = []
    untested = []
    for wheel in (1, 2, 3, 4):
        result = by_wheel.get(wheel)
        if (
            result is None
            or not result.get("feedback")
            or result.get("same_direction") is None
        ):
            untested.append(wheel)
            continue
        tested.append(wheel)
        bit = WHEEL_BITS[wheel]
        if result.get("motor_toggle"):
            motor ^= bit
        if result.get("encoder_toggle"):
            encoder ^= bit
    return {
        "motor_mask": motor,
        "encoder_mask": encoder,
        "motor_mask_before": _mask(motor_mask),
        "encoder_mask_before": _mask(encoder_mask),
        "tested": tested,
        "untested": untested,
    }


def format_mask(value):
    return "0x%02Xu" % _mask(value)


def describe_proposal(proposal):
    lines = [
        "MOTOR_INVERT_MASK   %s -> %s"
        % (
            format_mask(proposal["motor_mask_before"]),
            format_mask(proposal["motor_mask"]),
        ),
        "ENCODER_INVERT_MASK %s -> %s"
        % (
            format_mask(proposal["encoder_mask_before"]),
            format_mask(proposal["encoder_mask"]),
        ),
    ]
    if proposal["tested"]:
        lines.append("Đã thử: " + ", ".join("B%d" % wheel for wheel in proposal["tested"]))
    if proposal["untested"]:
        lines.append(
            "CHƯA THỬ: " + ", ".join("B%d" % wheel for wheel in proposal["untested"])
        )
    return "\n".join(lines)


def read_masks(path=None):
    """Đọc MOTOR_INVERT_MASK/ENCODER_INVERT_MASK hiện tại từ board.h."""
    board = Path(path) if path is not None else BOARD_H_PATH
    try:
        text = board.read_text(encoding="utf-8")
    except OSError:
        return 0x00, 0x00

    def find(name):
        match = re.search(
            r"#define\s+" + re.escape(name) + r"\s+(0[xX][0-9A-Fa-f]+|\d+)", text
        )
        if match is None:
            return 0x00
        return int(match.group(1), 0)

    return find("MOTOR_INVERT_MASK"), find("ENCODER_INVERT_MASK")
