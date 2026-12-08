# ĐOẠN MÃ MINH HỌA

Tài liệu trích các đoạn mã cốt lõi, giữ nguyên nội dung đang chạy trong repo. Số dòng lấy từ working tree ngày 2026-12-08.

---

## 1. Cấu hình đồng bộ mặc định trên host

`host/robot_host/config.py:41-56`

```python
pos_v_max=0.6,
pos_omega_max=2.0,
pos_v_min=0.03,
pos_omega_min=0.15,
pos_a_max=0.8,
pos_alpha_max=3.0,
pos_eps=0.010,
pos_eps_theta_deg=2.0,
pos_hold_time=0.3,
pos_timeout=20.0,
pos_circle_radius=0.5,
pos_circle_speed=0.2,
pos_sync=True,
pos_sync_profile="trapezoid",
sync_ramp_rpm_per_s=600.0,
```

Ý nghĩa: mặc định bật đồng bộ thời gian, biên dạng trapezoid, ramp 600 RPM/s. Muốn tắt: `--pos-unsync`.

---

## 2. Lập kế hoạch thời gian cho từng trục

`host/robot_host/position.py:112-190`

```python
def _profile_shape(profile):
    if str(profile) == "linear":
        return 0.0, 1.0
    fraction = SYNC_ACCEL_FRACTION
    return fraction, 1.0 / (1.0 - fraction)


def _axis_duration(distance, v_max, a_max, accel_fraction, peak_factor):
    distance = abs(float(distance))
    if distance <= 0.0:
        return 0.0
    v_max = max(0.0, float(v_max))
    a_max = max(0.0, float(a_max))
    peak_factor = max(1.0, float(peak_factor))
    duration = (peak_factor * distance / v_max) if v_max > 0.0 else 0.0
    if accel_fraction > 0.0 and a_max > 0.0:
        duration = max(
            duration,
            math.sqrt(peak_factor * distance / (accel_fraction * a_max)),
        )
    return duration


def _make_sync_plan(start, goal, config, sync):
    dx = float(goal[0]) - float(start.x)
    dy = float(goal[1]) - float(start.y)
    dtheta = wrap_angle(float(goal[2]) - float(start.theta))
    accel_fraction, peak_factor = _profile_shape(config.pos_sync_profile)
    t_x = _axis_duration(dx, config.pos_v_max, config.pos_a_max, accel_fraction, peak_factor)
    t_y = _axis_duration(dy, config.pos_v_max, config.pos_a_max, accel_fraction, peak_factor)
    t_theta = _axis_duration(
        dtheta, config.pos_omega_max, config.pos_alpha_max, accel_fraction, peak_factor
    )
    moving = [value for value in (t_x, t_y, t_theta) if value > 0.0]
    duration = max(moving) if moving else 0.0
    if sync or len(moving) < 2:
        dt_sync = 0.0
    else:
        dt_sync = max(moving) - min(moving)
    return SyncPlan(
        dx, dy, dtheta, t_x, t_y, t_theta, dt_sync, duration, accel_fraction, peak_factor
    )
```

Ý nghĩa: `t_x/t_y/t_theta` là thời gian tối thiểu của từng trục theo `v_max` và `a_max`. Chế độ đồng bộ dùng `duration = max(t_x,t_y,t_theta)`; chế độ cũ giữ từng trục riêng và báo `dt_sync = max - min`.

---

## 3. Chạy ba trục theo cùng một `s(t)`

`host/robot_host/position.py:193-235`

```python
class _SyncTrajectory(object):
    """Mục tiêu có thời gian: x/y/theta cùng chạy theo một s(t) chung."""

    def sample(self, elapsed):
        plan = self.plan
        if plan.duration <= 0.0:
            return ReferencePose(self.goal[0], self.goal[1], self.goal[2], 0.0, 0.0, 0.0)
        if self.sync:
            s, ds = _profile_state(
                elapsed, plan.duration, plan.accel_fraction, plan.peak_factor
            )
            sx = sy = sth = s
            dsx = dsy = dsth = ds
        else:
            sx, dsx = _profile_state(elapsed, plan.t_x, plan.accel_fraction, plan.peak_factor)
            sy, dsy = _profile_state(elapsed, plan.t_y, plan.accel_fraction, plan.peak_factor)
            sth, dsth = _profile_state(elapsed, plan.t_theta, plan.accel_fraction, plan.peak_factor)
        x = self.start[0] + plan.dx * sx
        y = self.start[1] + plan.dy * sy
        theta = wrap_angle(self.start[2] + plan.dtheta * sth)
        return ReferencePose(
            x,
            y,
            theta,
            plan.dx * dsx,
            plan.dy * dsy,
            plan.dtheta * dsth,
        )
```

Ý nghĩa: khi `sync=True`, `sx = sy = sth = s`, nên tỉ lệ `x:y:θ` giữ nguyên suốt quỹ đạo. Khi `sync=False`, mỗi trục có `s` riêng và về đích ở thời điểm khác nhau.

---

## 4. Ramp đồng bộ trong firmware

`firmware/src/control.c:349-379`

```c
static void update_ramp_targets(float dt)
{
    uint8_t index;
    float max_delta = 0.0f;
    float step;

    for (index = 0u; index < MOTOR_COUNT; index++) {
        float delta = command_rpm[index] - target_rpm[index];
        float magnitude = delta < 0.0f ? -delta : delta;
        if (magnitude > max_delta) {
            max_delta = magnitude;
        }
    }
    if (max_delta <= 0.0f) {
        return;
    }

    step = SYNC_RAMP_RPM_PER_S * dt;
    if (step >= max_delta) {
        for (index = 0u; index < MOTOR_COUNT; index++) {
            target_rpm[index] = command_rpm[index];
        }
        return;
    }

    /* Tỉ lệ theo bánh thay đổi nhiều nhất: 4 bánh cùng tới đích một lúc,
     * giữ nguyên hướng vector trong suốt quá trình ramp. */
    for (index = 0u; index < MOTOR_COUNT; index++) {
        float delta = command_rpm[index] - target_rpm[index];
        target_rpm[index] += (delta / max_delta) * step;
    }
}
```

Ý nghĩa: bánh có delta lớn nhất quyết định tốc độ ramp; các bánh còn lại scale theo cùng tỉ lệ. Nhờ vậy 4 bánh cùng tới đích, không bánh nào “về trước”.

---

## 5. Bảo vệ runaway có coastdown

`firmware/src/control.c:209-233`

```c
opposite = (target_rpm[index] != 0.0f &&
            fabsf(rpm) > RUNAWAY_RPM_THRESHOLD &&
            fabsf(duty) > RUNAWAY_DUTY_THRESHOLD &&
            (rpm * target_rpm[index]) < 0.0f) ? 1u : 0u;

/* Đếm thời gian target = 0 liên tục; không tính free-spin trong
 * khoảng coast-down để bánh đang giảm tốc không bị báo lỗi oan. */
if (target_rpm[index] == 0.0f) {
    uint32_t cap = (uint32_t)RUNAWAY_COASTDOWN_MS + (uint32_t)RUNAWAY_CONFIRM_MS;
    if (zero_target_ms[index] < cap) {
        zero_target_ms[index] += step_ms;
        if (zero_target_ms[index] > cap) {
            zero_target_ms[index] = cap;
        }
    }
} else {
    zero_target_ms[index] = 0u;
}
free_spin = (target_rpm[index] == 0.0f &&
             zero_target_ms[index] >= (uint32_t)RUNAWAY_COASTDOWN_MS &&
             fabsf(duty) < 0.05f &&
             fabsf(rpm) > RUNAWAY_ZERO_TARGET_RPM) ? 1u : 0u;
```

Ý nghĩa: khi target = 0, bánh còn quay do quán tính không bị báo runaway ngay. Firmware chờ hết `RUNAWAY_COASTDOWN_MS = 800 ms`, sau đó mới xét RPM > 80 trong `RUNAWAY_CONFIRM_MS = 1000 ms`. Lỗi ngược dấu có target khác 0 vẫn xác nhận sau 1000 ms.

---

## 6. PID tốc độ

`firmware/src/pid.c:79-117`

```c
error = setpoint - measurement;
p_term = pid->kp * error;

d_raw = (measurement - pid->prev_meas) / dt;
pid->d_filtered += PID_D_FILTER_ALPHA * (d_raw - pid->d_filtered);
d_term = -pid->kd * pid->d_filtered;
pid->prev_meas = measurement;

i_candidate = clampf(pid->i_term + pid->ki * error * dt, pid->i_min, pid->i_max);
out_candidate = p_term + i_candidate + d_term;

if (!((out_candidate >= pid->out_max && error > 0.0f) ||
      (out_candidate <= pid->out_min && error < 0.0f))) {
    pid->i_term = i_candidate;
}

out_candidate = p_term + pid->i_term + d_term;

if (setpoint > 0.0f && out_candidate > 0.0f) {
    out_candidate += pid->deadzone;
} else if (setpoint < 0.0f && out_candidate < 0.0f) {
    out_candidate -= pid->deadzone;
}
```

Ý nghĩa: P theo sai lệch; D theo tốc độ đo (derivative-on-measurement) có lọc alpha 0,30; I có anti-windup; đầu ra cộng bù dead-zone cùng dấu setpoint.

---

## 7. Giải mã quadrature x4 và tính RPM

`firmware/src/encoder.c:5-13`, `230-246`

```c
static const int8_t quadrature_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};
```

```c
if (enc->cpr > 0.0f && dt_sec > 0.0f) {
    float rpm_new = ((float)delta * 60.0f) / (enc->cpr * dt_sec);
    if (fabsf(rpm_new) < 2.0f) {
        rpm_new = 0.0f;
    }
    /* IIR nhẹ để giảm nhiễu đếm giả (đặc biệt khi đứng yên). */
    enc->rpm = (enc->rpm * 0.5f) + (rpm_new * 0.5f);
} else {
    enc->rpm = 0.0f;
}
```

Ý nghĩa: bảng 16 trạng thái bỏ qua chuyển tiếp không hợp lệ; `delta` âm/dương quyết định chiều; `enc->invert` đảo dấu theo `ENCODER_INVERT_MASK`; RPM lọc IIR nhẹ 50/50.

---

## 8. Telemetry gửi RPM thực và RPM ramp

`firmware/src/protocol.c:419-438`

```c
void protocol_send_telemetry(uint32_t now_ms)
{
    float actual[4];
    float target[4];
    char text[TX_BUFFER_SIZE];
    int length;

    control_get_actual_rpm(actual);
    control_get_target_rpm(target);

    length = snprintf(text, sizeof(text),
                      "T,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
                      (unsigned long)now_ms,
                      rpm_x10(actual[0]), rpm_x10(actual[1]),
                      rpm_x10(actual[2]), rpm_x10(actual[3]),
                      rpm_x10(target[0]), rpm_x10(target[1]),
                      rpm_x10(target[2]), rpm_x10(target[3]));
```

Ý nghĩa: `rpm_setpoint` trong telemetry là `target_rpm` (đã ramp), không phải `command_rpm` (lệnh thô). Nhờ vậy GUI/CSV thấy đúng giá trị firmware đang bám.

---

## 9. Phân loại sign-check

`host/robot_host/sign_check.py:50-100`

```python
def classify(wheel, duty, rpms, same_direction):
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
```

Ý nghĩa: duty dương được quy ước là lệnh tiến. Người vận hành chỉ trả lời bánh quay cùng chiều hay ngược chiều lệnh; phần mềm so dấu RPM để chọn đảo encoder, motor, cả hai, hoặc không đổi.

---

## 10. Bảng mã lỗi

`firmware/src/control.h:13-15`

```c
#define FAULT_NONE              0x00u
#define FAULT_ENCODER_FEEDBACK  0x01u
#define FAULT_RUNAWAY           0x02u
```

Mask bit 0..3 tương ứng FL, FR, RL, RR. Ví dụ `F,1,9` là mất hồi tiếp encoder ở FL và RR; `F,2,4` là runaway ở RL.
