#include "control.h"

#include <math.h>

#include "board.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "robot_config.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;

#define ENCODER_HEALTH_EVIDENCE_MS 2000u
#define ENCODER_RECOVERY_SAMPLES 10u
#define POST_RESET_ARM_WINDOW_MS 2000u

static Encoder encoders[MOTOR_COUNT];
static PidController pids[MOTOR_COUNT];
static float command_rpm[MOTOR_COUNT];
static float target_rpm[MOTOR_COUNT];
static float actual_rpm[MOTOR_COUNT];
static uint32_t no_feedback_ms[MOTOR_COUNT];
static uint32_t signal_fault_ms[MOTOR_COUNT];
static uint32_t runaway_ms[MOTOR_COUNT];
static uint32_t zero_target_ms[MOTOR_COUNT];
static uint32_t encoder_activity_ms[MOTOR_COUNT];
static uint32_t post_reset_activity_ms[MOTOR_COUNT];
static uint8_t encoder_recovery_samples[MOTOR_COUNT];
static uint8_t post_reset_arming;
static uint32_t post_reset_arm_ms;
static uint8_t feedback_fault;
static uint8_t feedback_fault_mask;
static uint8_t fault_code;
static uint8_t stop_latched;
static uint8_t manual_active;
static uint8_t manual_index;
static float manual_duty;


static void clear_encoder_health(void)
{
    uint8_t index;
    for (index = 0u; index < MOTOR_COUNT; index++) {
        encoder_activity_ms[index] = 0u;
        post_reset_activity_ms[index] = 0u;
        encoder_recovery_samples[index] = 0u;
    }
    post_reset_arming = 0u;
    post_reset_arm_ms = 0u;
}

static void arm_post_reset(uint32_t now)
{
    post_reset_arming = 1u;
    post_reset_arm_ms = now;
}


static uint8_t encoder_health_ready(uint32_t now)
{
    uint8_t index;
    for (index = 0u; index < MOTOR_COUNT; index++) {
        if (encoder_get_signal_fault((MotorId)index) != 0u) {
            return 0u;
        }
    }
    /* Đủ điều kiện khi không có signal fault. Không yêu cầu evidence quay gần đây
     * vì robot đứng yên sau fault là trạng thái hợp lệ để reset. */
    (void)now;
    return 1u;
}

/* post_reset_arming chỉ dùng để theo dõi cửa sổ hoạt động encoder sau reset.
 * Không dùng để khóa lệnh chuyển động/FRST vì có thể tự khóa khi chưa quay. */
static void update_encoder_health(uint32_t now)
{
    uint8_t index;
    int32_t delta;
    for (index = 0u; index < MOTOR_COUNT; index++) {
        delta = encoder_get_delta((MotorId)index);
        if (encoder_get_signal_fault((MotorId)index) != 0u) {
            encoder_activity_ms[index] = 0u;
            post_reset_activity_ms[index] = 0u;
            if (delta != 0) {
                if (encoder_recovery_samples[index] < ENCODER_RECOVERY_SAMPLES) {
                    encoder_recovery_samples[index]++;
                }
                if (encoder_recovery_samples[index] >= ENCODER_RECOVERY_SAMPLES) {
                    encoder_clear_signal_fault((MotorId)index);
                    encoder_recovery_samples[index] = 0u;
                    encoder_activity_ms[index] = now;
                    if (post_reset_arming) {
                        post_reset_activity_ms[index] = now;
                    }
                }
            } else {
                encoder_recovery_samples[index] = 0u;
            }
            continue;
        }
        encoder_recovery_samples[index] = 0u;
        if (delta != 0) {
            encoder_activity_ms[index] = now;
            if (post_reset_arming) {
                post_reset_activity_ms[index] = now;
            }
        }
    }
}

static float clampf(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

/* Dừng toàn bộ nhưng KHÔNG xóa cờ fault (dùng cho STOP, timeout và feedback fault). */
static void halt_all(void)
{
    uint8_t index;

    manual_active = 0u;
    stop_latched = 1u;
    motor_stop_all();
    motor_driver_enable(0u);
    for (index = 0u; index < MOTOR_COUNT; index++) {
        command_rpm[index] = 0.0f;
        target_rpm[index] = 0.0f;
        zero_target_ms[index] = 0u;
        pid_reset(&pids[index], actual_rpm[index]);
    }
}

static void clear_feedback_state(void)
{
    uint8_t index;

    feedback_fault = 0u;
    feedback_fault_mask = 0u;
    fault_code = FAULT_NONE;
    for (index = 0u; index < MOTOR_COUNT; index++) {
        no_feedback_ms[index] = 0u;
        signal_fault_ms[index] = 0u;
        runaway_ms[index] = 0u;
        zero_target_ms[index] = 0u;
        encoder_clear_signal_fault((MotorId)index);
    }
}

void control_init(void)
{
    uint8_t index;

    encoder_init(&encoders[MOTOR_M1], MOTOR_M1, &htim2,
                 ENC1_A_PORT, ENC1_A_PIN, ENC1_B_PORT, ENC1_B_PIN,
                 ENCODER_CPR, ENC1_INVERT);
    encoder_init(&encoders[MOTOR_M2], MOTOR_M2, NULL,
                 ENC2_A_PORT, ENC2_A_PIN, ENC2_B_PORT, ENC2_B_PIN,
                 ENCODER_CPR, ENC2_INVERT);
    encoder_init(&encoders[MOTOR_M3], MOTOR_M3, NULL,
                 ENC3_A_PORT, ENC3_A_PIN, ENC3_B_PORT, ENC3_B_PIN,
                 ENCODER_CPR, ENC3_INVERT);
    encoder_init(&encoders[MOTOR_M4], MOTOR_M4, &htim4,
                 ENC4_A_PORT, ENC4_A_PIN, ENC4_B_PORT, ENC4_B_PIN,
                 ENCODER_CPR, ENC4_INVERT);

    for (index = 0u; index < MOTOR_COUNT; index++) {
        pid_init(&pids[index], PID_KP_DEFAULT, PID_KI_DEFAULT, PID_KD_DEFAULT, DEADZONE_DEFAULT);
        command_rpm[index] = 0.0f;
        target_rpm[index] = 0.0f;
        actual_rpm[index] = 0.0f;
    }

    manual_index = MOTOR_M1;
    manual_duty = 0.0f;
    stop_latched = 1u;
    clear_feedback_state();
    clear_encoder_health();
    arm_post_reset(HAL_GetTick());

    motor_init();
}

static void monitor_feedback(float dt)
{
    uint8_t index;
    uint8_t wheel_mask = 0u;
    uint8_t runaway_mask = 0u;
    uint32_t step_ms = (uint32_t)(dt * 1000.0f + 0.5f);

    if (step_ms > 50u) {
        step_ms = 50u;
    }

    for (index = 0u; index < MOTOR_COUNT; index++) {
        float duty = motor_get_applied_duty(index);
        float rpm = actual_rpm[index];
        uint8_t opposite = 0u;
        uint8_t free_spin = 0u;

        if (manual_active) {
            opposite = (index == manual_index &&
                        fabsf(manual_duty) >= MANUAL_ENCODER_DUTY_THRESHOLD &&
                        fabsf(rpm) > RUNAWAY_RPM_THRESHOLD &&
                        fabsf(duty) > RUNAWAY_DUTY_THRESHOLD &&
                        (rpm * duty) < 0.0f) ? 1u : 0u;
        } else {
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
        }

        if (opposite || free_spin) {
            runaway_ms[index] += step_ms;
        } else {
            runaway_ms[index] = 0u;
        }
        if (runaway_ms[index] >= RUNAWAY_CONFIRM_MS) {
            runaway_mask |= (uint8_t)(1u << index);
        }
    }

    if (runaway_mask != 0u && !feedback_fault) {
        feedback_fault = 1u;
        feedback_fault_mask = runaway_mask;
        fault_code = FAULT_RUNAWAY;
        halt_all();
        clear_encoder_health();
        arm_post_reset(HAL_GetTick());
        return;
    }

    for (index = 0u; index < MOTOR_COUNT; index++) {
        uint8_t commanded;

        if (manual_active) {
            commanded = (index == manual_index &&
                         fabsf(manual_duty) >= MANUAL_ENCODER_DUTY_THRESHOLD) ? 1u : 0u;
        } else {
            commanded = fabsf(target_rpm[index]) > ENCODER_FAULT_TARGET_RPM ? 1u : 0u;
        }

        if (!commanded) {
            no_feedback_ms[index] = 0u;
            signal_fault_ms[index] = 0u;
            encoder_reset_signal_window((MotorId)index);
            continue;
        }

        if (fabsf(actual_rpm[index]) < ENCODER_FAULT_RPM_EPS) {
            no_feedback_ms[index] += step_ms;
        } else {
            no_feedback_ms[index] = 0u;
        }

        if (encoder_get_signal_fault((MotorId)index)) {
            signal_fault_ms[index] += step_ms;
        } else {
            signal_fault_ms[index] = 0u;
        }

        if (no_feedback_ms[index] >= ENCODER_NO_FEEDBACK_MS ||
            signal_fault_ms[index] >= ENCODER_NO_FEEDBACK_MS) {
            wheel_mask |= (uint8_t)(1u << index);
        }
    }

    if (wheel_mask != 0u && !feedback_fault) {
        feedback_fault = 1u;
        feedback_fault_mask = wheel_mask;
        fault_code = FAULT_ENCODER_FEEDBACK;
        halt_all();
        clear_encoder_health();
        arm_post_reset(HAL_GetTick());
    }
}

void control_set_velocity(float vx, float vy, float omega)
{
    float radius = WHEEL_RADIUS_M;
    float arm = YAW_ARM_M;
    float rpm_scale = 60.0f / (2.0f * 3.14159265358979f);
    float w1, w2, w3, w4;
    float peak, scale;
    float rpm[MOTOR_COUNT];
    uint8_t i;

    if (manual_active) {
        manual_active = 0u;
        for (i = 0u; i < MOTOR_COUNT; i++) {
            pid_reset(&pids[i], actual_rpm[i]);
        }
    }

#if VY_INVERTED
    vy = -vy;
#endif
#if OMEGA_INVERTED
    omega = -omega;
#endif

    w1 = (vx - vy - arm * omega) / radius;
    w2 = (vx + vy + arm * omega) / radius;
    w3 = (vx + vy - arm * omega) / radius;
    w4 = (vx - vy + arm * omega) / radius;

    rpm[MOTOR_M1] = w1 * rpm_scale;
    rpm[MOTOR_M2] = w2 * rpm_scale;
    rpm[MOTOR_M3] = w3 * rpm_scale;
    rpm[MOTOR_M4] = w4 * rpm_scale;

    peak = 0.0f;
    for (i = 0u; i < MOTOR_COUNT; i++) {
        float mag = rpm[i] < 0.0f ? -rpm[i] : rpm[i];
        if (mag > peak) peak = mag;
    }
    if (peak > MAX_WHEEL_RPM && peak > 0.0f) {
        scale = MAX_WHEEL_RPM / peak;
        for (i = 0u; i < MOTOR_COUNT; i++) {
            rpm[i] *= scale;
        }
    }

    control_set_wheel_rpm(rpm);
}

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

void control_set_wheel_rpm(const float rpm[MOTOR_COUNT])
{
    uint8_t index;

    if (feedback_fault) {
        return;
    }

    if (manual_active) {
        manual_active = 0u;
        for (index = 0u; index < MOTOR_COUNT; index++) {
            pid_reset(&pids[index], actual_rpm[index]);
        }
    }
    for (index = 0u; index < MOTOR_COUNT; index++) {
        float value = clampf(rpm[index], -MAX_WHEEL_RPM, MAX_WHEEL_RPM);
        command_rpm[index] = value;
        if (value != 0.0f) {
            stop_latched = 0u;
        }
    }
}

void control_step(float dt, uint8_t enabled)
{
    uint8_t index;
    float pid_dt;
    uint32_t now;

    if (dt <= 0.0f) {
        return;
    }

    now = HAL_GetTick();
    encoder_sample_all(dt);
    update_encoder_health(now);
    if (post_reset_arming &&
        (uint32_t)(now - post_reset_arm_ms) > POST_RESET_ARM_WINDOW_MS) {
        post_reset_arming = 0u;
    }
    for (index = 0u; index < MOTOR_COUNT; index++) {
        actual_rpm[index] = encoder_get_rpm((MotorId)index);
    }

    if (!enabled || feedback_fault || stop_latched) {
        halt_all();
        return;
    }

    monitor_feedback(dt);
    if (feedback_fault) {
        return;
    }

    pid_dt = dt > 0.05f ? 0.05f : dt;
    update_ramp_targets(dt);

    if (manual_active) {
        if (fabsf(manual_duty) <= 0.0f) {
            motor_stop_all();
            motor_driver_enable(0u);
            return;
        }
        motor_driver_enable(1u);
        for (index = 0u; index < MOTOR_COUNT; index++) {
            if (index != manual_index) {
                motor_set(index, 0.0f);
            }
        }
        motor_set(manual_index, manual_duty);
        return;
    }

    {
        float outputs[MOTOR_COUNT];
        uint8_t any_target = 0u;

        for (index = 0u; index < MOTOR_COUNT; index++) {
            if (target_rpm[index] != 0.0f || command_rpm[index] != 0.0f) {
                any_target = 1u;
            }
        }
        if (!any_target) {
            motor_stop_all();
            motor_driver_enable(0u);
            for (index = 0u; index < MOTOR_COUNT; index++) {
                pid_reset(&pids[index], actual_rpm[index]);
            }
            return;
        }

        motor_driver_enable(1u);

        for (index = 0u; index < MOTOR_COUNT; index++) {
            if (target_rpm[index] == 0.0f) {
                outputs[index] = 0.0f;
                pid_reset(&pids[index], actual_rpm[index]);
            } else {
                outputs[index] = pid_update(&pids[index], target_rpm[index], actual_rpm[index], pid_dt);
            }
        }

        /* Chốt ngắn từng lần ghi PWM để ISR encoder không bị chặn lâu.
         * Thời gian (now) lấy trước vùng critical để slew/hold không phụ thuộc IRQ. */
        {
            uint32_t now_ms = HAL_GetTick();
            for (index = 0u; index < MOTOR_COUNT; index++) {
                uint32_t primask = __get_PRIMASK();
                __disable_irq();
                motor_set_at(index, outputs[index], now_ms);
                if (primask == 0u) {
                    __enable_irq();
                }
            }
        }
    }
}

void control_stop(void)
{
    halt_all();
}

uint8_t control_fault_reset_is_safe(void)
{
    uint8_t index;

    if (manual_active) {
        return 0u;
    }
    for (index = 0u; index < MOTOR_COUNT; index++) {
        if (target_rpm[index] != 0.0f || command_rpm[index] != 0.0f) {
            return 0u;
        }
        if (fabsf(actual_rpm[index]) > FAULT_RESET_STOPPED_RPM) {
            return 0u;
        }
    }
    /* Chỉ chặn reset khi encoder đang báo lỗi tín hiệu; không khóa theo cửa sổ
     * arming sau reset để có thể phục hồi khi bánh đã đứng yên. */
    if (!encoder_health_ready(HAL_GetTick())) {
        return 0u;
    }
    return 1u;
}

void control_reset_fault(void)
{
    halt_all();
    clear_feedback_state();
    clear_encoder_health();
    arm_post_reset(HAL_GetTick());
}

uint8_t control_get_fault_code(void)
{
    return fault_code;
}

uint8_t control_get_fault_wheel_mask(void)
{
    return feedback_fault_mask;
}

uint8_t control_is_stop_latched(void)
{
    return stop_latched;
}

void control_set_manual(uint8_t index, float duty)
{
    if (index >= MOTOR_COUNT || feedback_fault) {
        return;
    }

    duty = clampf(duty, -MOTOR_DUTY_LIMIT, MOTOR_DUTY_LIMIT);
    if (duty == 0.0f) {
        halt_all();
        return;
    }

    if (!manual_active || manual_index != index) {
        manual_index = index;
        for (uint8_t i = 0u; i < MOTOR_COUNT; i++) {
            command_rpm[i] = 0.0f;
            target_rpm[i] = 0.0f;
            pid_reset(&pids[i], actual_rpm[i]);
        }
        motor_stop_all();
    }
    manual_active = 1u;
    manual_duty = duty;
    stop_latched = 0u;
}

void control_encoder_isr(uint8_t index)
{
    if (index < MOTOR_COUNT) {
        encoder_handle_edge((MotorId)index);
    }
}

void control_get_actual_rpm(float out[MOTOR_COUNT])
{
    uint8_t index;
    for (index = 0u; index < MOTOR_COUNT; index++) {
        out[index] = actual_rpm[index];
    }
}

void control_get_target_rpm(float out[MOTOR_COUNT])
{
    uint8_t index;
    for (index = 0u; index < MOTOR_COUNT; index++) {
        out[index] = target_rpm[index];
    }
}

void control_get_command_rpm(float out[MOTOR_COUNT])
{
    uint8_t index;
    for (index = 0u; index < MOTOR_COUNT; index++) {
        out[index] = command_rpm[index];
    }
}

void control_set_pid(uint8_t index, float kp, float ki, float kd)
{
    if (index < MOTOR_COUNT) {
        pid_set_gains(&pids[index], kp, ki, kd);
        pid_reset(&pids[index], actual_rpm[index]);
    }
}

void control_set_deadzone(uint8_t index, float deadzone)
{
    if (index < MOTOR_COUNT) {
        pid_set_deadzone(&pids[index], deadzone);
    }
}
