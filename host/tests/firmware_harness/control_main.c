#include <math.h>
#include <stdio.h>
#include <string.h>

#include "control.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "robot_config.h"
#include "stm32f1xx_hal.h"

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

static float stub_rpm[MOTOR_COUNT];
static float stub_applied_duty[MOTOR_COUNT];
static int32_t stub_delta[MOTOR_COUNT];
static uint8_t stub_signal[MOTOR_COUNT];
static uint32_t stop_calls;
static uint32_t brake_calls;
static uint32_t motor_set_calls;
static uint8_t cleared_mask;
static uint8_t driver_enabled;
static uint32_t driver_enable_calls;
static uint32_t driver_disable_calls;

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #condition); \
        return 1; \
    } \
} while (0)

void encoder_init(Encoder *enc, MotorId id, TIM_HandleTypeDef *timer,
                  GPIO_TypeDef *port_a, uint16_t pin_a,
                  GPIO_TypeDef *port_b, uint16_t pin_b,
                  float cpr, uint8_t invert)
{
    (void)enc; (void)id; (void)timer; (void)port_a; (void)pin_a;
    (void)port_b; (void)pin_b; (void)cpr; (void)invert;
}

void encoder_handle_edge(MotorId id)
{
    (void)id;
}

void encoder_sample_all(float dt_sec)
{
    (void)dt_sec;
}

int32_t encoder_get_count(MotorId id) { (void)id; return 0; }
int32_t encoder_get_delta(MotorId id) { return stub_delta[(uint8_t)id]; }
float encoder_get_rpm(MotorId id) { return stub_rpm[(uint8_t)id]; }
uint8_t encoder_get_signal_fault(MotorId id) { return stub_signal[(uint8_t)id]; }
void encoder_clear_signal_fault(MotorId id) { stub_signal[(uint8_t)id] = 0u; cleared_mask |= (uint8_t)(1u << (uint8_t)id); }
void encoder_reset_signal_window(MotorId id) { (void)id; }
void encoder_reset(MotorId id) { (void)id; }

void motor_init(void) { }
void motor_set(uint8_t index, float command)
{
    stub_applied_duty[index] = command;
    motor_set_calls++;
}
void motor_set_at(uint8_t index, float command, uint32_t now_ms)
{
    (void)now_ms;
    stub_applied_duty[index] = command;
    motor_set_calls++;
}
float motor_get_applied_duty(uint8_t index) { return stub_applied_duty[index]; }
void motor_stop_all(void)
{
    uint8_t i;
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_applied_duty[i] = 0.0f;
    }
    stop_calls++;
}
void motor_brake_all(void) { brake_calls++; }
void motor_driver_enable(uint8_t enabled)
{
    driver_enabled = enabled;
    if (enabled) {
        driver_enable_calls++;
    } else {
        driver_disable_calls++;
    }
}

void pid_init(PidController *pid, float kp, float ki, float kd, float deadzone)
{
    (void)pid; (void)kp; (void)ki; (void)kd; (void)deadzone;
}
void pid_set_gains(PidController *pid, float kp, float ki, float kd)
{
    (void)pid; (void)kp; (void)ki; (void)kd;
}
void pid_set_deadzone(PidController *pid, float deadzone) { (void)pid; (void)deadzone; }
void pid_reset(PidController *pid, float measurement) { (void)pid; (void)measurement; }
float pid_update(PidController *pid, float setpoint, float measurement, float dt)
{
    (void)pid; (void)setpoint; (void)measurement; (void)dt;
    return 0.5f;
}

static void clear_stubs(void)
{
    uint8_t i;
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_rpm[i] = 0.0f;
        stub_applied_duty[i] = 0.0f;
        stub_delta[i] = 0;
        stub_signal[i] = 0u;
    }
    stop_calls = 0u;
    brake_calls = 0u;
    motor_set_calls = 0u;
    cleared_mask = 0u;
    driver_enabled = 0u;
    driver_enable_calls = 0u;
    driver_disable_calls = 0u;
}

static void run_steps(uint32_t count, uint8_t enabled)
{
    uint32_t i;
    for (i = 0u; i < count; i++) {
        harness_tick_ms += 10u;
        control_step(0.01f, enabled);
    }
}

static void arm_encoder_evidence(void)
{
    uint8_t i;
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_delta[i] = 1;
    }
    harness_tick_ms += 10u;
    control_step(0.01f, 0u);
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_delta[i] = 0;
    }
}

static uint8_t assert_targets_zero(void)
{
    float actual[MOTOR_COUNT];
    uint8_t i;
    control_get_target_rpm(actual);
    for (i = 0u; i < MOTOR_COUNT; i++) {
        CHECK(actual[i] == 0.0f);
    }
    control_get_command_rpm(actual);
    for (i = 0u; i < MOTOR_COUNT; i++) {
        CHECK(actual[i] == 0.0f);
    }
    return 0u;
}

int main(void)
{
    float target[MOTOR_COUNT];
    float actual[MOTOR_COUNT];
    uint8_t i;

    htim2.Instance = TIM2;
    htim4.Instance = TIM4;
    harness_reset();
    control_init();
    clear_stubs();
    /* Hợp đồng mới: lệnh khác 0 mở STOP latch ngay, không cần evidence encoder. */
    target[0] = 50.0f; target[1] = 0.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    control_get_command_rpm(actual);
    CHECK(actual[0] == 50.0f);
    CHECK(motor_set_calls == 0u);
    arm_encoder_evidence();

    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_delta[i] = 1;
    }
    target[0] = 0.0f; target[1] = 100.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    /* Ramp 100 RPM mất ~167 ms nên cần thêm thời gian mới đủ cửa sổ 1000 ms. */
    run_steps(120u, 1u);
    CHECK(control_get_fault_code() == FAULT_ENCODER_FEEDBACK);
    CHECK(control_get_fault_wheel_mask() == 0x02u);
    CHECK(stop_calls > 0u);
    CHECK(assert_targets_zero() == 0u);

    stub_signal[MOTOR_M2] = 1u;
    stub_delta[MOTOR_M2] = 0;
    CHECK(control_fault_reset_is_safe() == 0u);
    CHECK(control_get_fault_code() == FAULT_ENCODER_FEEDBACK);
    CHECK(control_get_fault_wheel_mask() == 0x02u);

    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_delta[i] = 1;
    }
    run_steps(10u, 1u);
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_delta[i] = 0;
    }
    CHECK(stub_signal[MOTOR_M2] == 0u);
    CHECK((cleared_mask & 0x02u) != 0u);
    CHECK(control_fault_reset_is_safe() == 1u);
    stop_calls = 0u;
    cleared_mask = 0u;
    control_reset_fault();
    CHECK(control_get_fault_code() == FAULT_NONE);
    CHECK(control_get_fault_wheel_mask() == 0u);
    CHECK(stop_calls > 0u);
    CHECK(cleared_mask == 0x0Fu);
    CHECK(assert_targets_zero() == 0u);

    clear_stubs();
    /* Hợp đồng mới: lệnh khác 0 mở STOP latch ngay, không cần evidence encoder. */
    target[0] = 50.0f; target[1] = 0.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    control_get_command_rpm(actual);
    CHECK(actual[0] == 50.0f);
    CHECK(control_is_stop_latched() == 0u);
    CHECK(motor_set_calls == 0u);

    /* Signal fault không chặn nhận setpoint, nhưng FRST phải bị từ chối. */
    stub_signal[MOTOR_M2] = 1u;
    control_set_wheel_rpm(target);
    control_get_command_rpm(actual);
    CHECK(actual[0] == 50.0f);
    CHECK(control_fault_reset_is_safe() == 0u);
    stub_signal[MOTOR_M2] = 0u;

    CHECK(control_fault_reset_is_safe() == 0u);
    control_stop();
    CHECK(control_fault_reset_is_safe() == 1u);

    control_init();
    clear_stubs();
    arm_encoder_evidence();
    stop_calls = 0u;

    target[0] = 50.0f; target[1] = 0.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    CHECK(control_fault_reset_is_safe() == 0u);
    control_stop();
    CHECK(control_fault_reset_is_safe() == 1u);
    control_reset_fault();
    CHECK(stop_calls > 0u);
    CHECK(assert_targets_zero() == 0u);

    clear_stubs();
    control_set_manual(MOTOR_M3, 0.2f);
    CHECK(assert_targets_zero() == 0u);
    CHECK(motor_set_calls == 0u);

    arm_encoder_evidence();
    control_set_manual(MOTOR_M3, 0.2f);
    run_steps(1u, 1u);
    CHECK(motor_set_calls > 0u);
    CHECK(control_fault_reset_is_safe() == 0u);
    control_stop();
    CHECK(control_fault_reset_is_safe() == 1u);
    CHECK(brake_calls == 0u);

    control_reset_fault();
    clear_stubs();
    run_steps(201u, 0u);
    target[0] = 50.0f; target[1] = 0.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    control_get_command_rpm(actual);
    CHECK(actual[0] == 50.0f);
    control_stop();

    /* STOP chốt: PWM giữ 0. Hợp đồng mới không chạy monitor_feedback khi đang
     * latch nên không chốt RUNAWAY trong trạng thái này; vẫn phải giữ an toàn. */
    CHECK(control_is_stop_latched() == 1u);
    stop_calls = 0u;
    motor_set_calls = 0u;
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_rpm[i] = -336.0f;
    }
    run_steps(120u, 1u);
    CHECK(motor_set_calls == 0u);
    CHECK(stop_calls > 0u);
    CHECK(assert_targets_zero() == 0u);
    CHECK(control_fault_reset_is_safe() == 0u);

    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_rpm[i] = 0.0f;
    }
    arm_encoder_evidence();
    CHECK(control_fault_reset_is_safe() == 1u);
    control_reset_fault();

    /* Lệnh mới khác 0 mở chốt; RPM ngược dấu duty > 0,3 quá 1000 ms cũng chốt lỗi. */
    clear_stubs();
    arm_encoder_evidence();
    target[0] = 100.0f; target[1] = 0.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    CHECK(control_is_stop_latched() == 0u);
    stub_rpm[0] = -200.0f;
    run_steps(1u, 1u);
    CHECK(stub_applied_duty[0] > RUNAWAY_DUTY_THRESHOLD);
    CHECK(stub_applied_duty[1] == 0.0f);
    run_steps(110u, 1u);
    CHECK(control_get_fault_code() == FAULT_RUNAWAY);
    CHECK(control_get_fault_wheel_mask() == 0x01u);
    CHECK(assert_targets_zero() == 0u);

    /* (a) Coast-down sau lệnh 0: 333 RPM giảm dần trong 600 ms không báo RUNAWAY. */
    control_init();
    clear_stubs();
    arm_encoder_evidence();
    for (i = 0u; i < MOTOR_COUNT; i++) {
        target[i] = 100.0f;
    }
    control_set_wheel_rpm(target);
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_rpm[i] = 333.0f;
        stub_delta[i] = 1;
    }
    run_steps(1u, 1u);
    for (i = 0u; i < MOTOR_COUNT; i++) {
        target[i] = 0.0f;
    }
    control_set_wheel_rpm(target);
    for (i = 0u; i < 60u; i++) {
        uint8_t wheel;
        float scale = 1.0f - ((float)(i + 1u) / 60.0f);
        for (wheel = 0u; wheel < MOTOR_COUNT; wheel++) {
            stub_rpm[wheel] = 333.0f * scale;
        }
        run_steps(1u, 1u);
    }
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_rpm[i] = 0.0f;
    }
    run_steps(120u, 1u);
    CHECK(control_get_fault_code() == FAULT_NONE);

    /* (b) Target 0 nhưng bánh vẫn quay -330 RPM: chốt sau coast-down + confirm. */
    control_init();
    clear_stubs();
    arm_encoder_evidence();
    for (i = 0u; i < MOTOR_COUNT; i++) {
        target[i] = 100.0f;
    }
    control_set_wheel_rpm(target);
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_rpm[i] = -330.0f;
        target[i] = 0.0f;
    }
    control_set_wheel_rpm(target);
    run_steps(185u, 1u);
    CHECK(control_get_fault_code() == FAULT_RUNAWAY);
    CHECK(control_get_fault_wheel_mask() == 0x0Fu);
    CHECK(assert_targets_zero() == 0u);

    control_init();
    clear_stubs();
    arm_encoder_evidence();
    control_set_manual(MOTOR_M3, 0.2f);
    run_steps(100u, 1u);
    CHECK(control_get_fault_code() == FAULT_ENCODER_FEEDBACK);
    CHECK(control_get_fault_wheel_mask() == 0x04u);
    CHECK(assert_targets_zero() == 0u);

    /* Ramp đồng bộ: 0 -> (100, 300, 100, 300) giữ nguyên tỉ lệ và cùng tới đích. */
    control_init();
    clear_stubs();
    arm_encoder_evidence();
    target[0] = 100.0f; target[1] = 300.0f; target[2] = 100.0f; target[3] = 300.0f;
    control_set_wheel_rpm(target);
    control_get_command_rpm(actual);
    CHECK(actual[0] == 100.0f);
    CHECK(actual[1] == 300.0f);
    control_get_target_rpm(actual);
    CHECK(actual[0] == 0.0f);
    CHECK(actual[1] == 0.0f);
    run_steps(10u, 1u);
    control_get_target_rpm(actual);
    CHECK(fabsf(actual[0] - 20.0f) < 0.01f);
    CHECK(fabsf(actual[1] - 60.0f) < 0.01f);
    CHECK(fabsf(actual[2] - 20.0f) < 0.01f);
    CHECK(fabsf(actual[3] - 60.0f) < 0.01f);
    run_steps(40u, 1u);
    control_get_target_rpm(actual);
    CHECK(fabsf(actual[0] - 100.0f) < 0.01f);
    CHECK(fabsf(actual[1] - 300.0f) < 0.01f);
    CHECK(fabsf(actual[2] - 100.0f) < 0.01f);
    CHECK(fabsf(actual[3] - 300.0f) < 0.01f);
    control_stop();
    CHECK(assert_targets_zero() == 0u);

    clear_stubs();
    control_init();
    clear_stubs();
    arm_encoder_evidence();
    target[0] = 50.0f; target[1] = 0.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    run_steps(1u, 1u);
    CHECK(driver_enabled == 1u);
    CHECK(driver_enable_calls > 0u);
    control_stop();
    CHECK(driver_enabled == 0u);
    CHECK(driver_disable_calls > 0u);
    run_steps(1u, 1u);
    CHECK(driver_enabled == 0u);

    printf("CONTROL_HARNESS_OK\n");
    return 0;
}
