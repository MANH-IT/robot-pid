"""Tổng hợp kết quả kiểm tra dấu encoder khi chạy một bánh bằng PWM thủ công."""

MIN_FEEDBACK_RPM = 1.0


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
