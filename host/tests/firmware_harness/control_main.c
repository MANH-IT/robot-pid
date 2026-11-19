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
static uint8_t stub_signal[MOTOR_COUNT];
static uint32_t stop_calls;
static uint32_t brake_calls;
static uint32_t motor_set_calls;
static uint8_t cleared_mask;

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
int32_t encoder_get_delta(MotorId id) { (void)id; return 0; }
float encoder_get_rpm(MotorId id) { return stub_rpm[(uint8_t)id]; }
uint8_t encoder_get_signal_fault(MotorId id) { return stub_signal[(uint8_t)id]; }
void encoder_clear_signal_fault(MotorId id) { cleared_mask |= (uint8_t)(1u << (uint8_t)id); }
void encoder_reset(MotorId id) { (void)id; }

void motor_init(void) { }
void motor_set(uint8_t index, float command) { (void)index; (void)command; motor_set_calls++; }
void motor_stop_all(void) { stop_calls++; }
void motor_brake_all(void) { brake_calls++; }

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
    return 0.1f;
}

static void clear_stubs(void)
{
    uint8_t i;
    for (i = 0u; i < MOTOR_COUNT; i++) {
        stub_rpm[i] = 0.0f;
        stub_signal[i] = 0u;
    }
    stop_calls = 0u;
    brake_calls = 0u;
    motor_set_calls = 0u;
    cleared_mask = 0u;
}

static void run_steps(uint32_t count, uint8_t enabled)
{
    uint32_t i;
    for (i = 0u; i < count; i++) {
        harness_tick_ms += 10u;
        control_step(0.01f, enabled);
    }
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

    target[0] = 0.0f; target[1] = 100.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    run_steps(100u, 1u);
    CHECK(control_get_fault_code() == FAULT_ENCODER_FEEDBACK);
    CHECK(control_get_fault_wheel_mask() == 0x02u);
    CHECK(stop_calls > 0u);
    control_get_target_rpm(actual);
    for (i = 0u; i < MOTOR_COUNT; i++) CHECK(actual[i] == 0.0f);

    stub_rpm[MOTOR_M2] = 100.0f;
    control_stop();
    target[1] = 100.0f;
    control_set_wheel_rpm(target);
    control_set_manual(MOTOR_M1, 0.5f);
    run_steps(20u, 0u);
    CHECK(control_get_fault_code() == FAULT_ENCODER_FEEDBACK);
    CHECK(control_get_fault_wheel_mask() == 0x02u);

    stop_calls = 0u;
    control_reset_fault();
    CHECK(control_get_fault_code() == FAULT_NONE);
    CHECK(control_get_fault_wheel_mask() == 0u);
    CHECK(stop_calls > 0u);
    CHECK(cleared_mask == 0x0Fu);

    clear_stubs();
    target[0] = 100.0f; target[1] = 0.0f; target[2] = 0.0f; target[3] = 100.0f;
    control_set_wheel_rpm(target);
    run_steps(100u, 1u);
    CHECK(control_get_fault_wheel_mask() == 0x09u);

    control_reset_fault();
    clear_stubs();
    CHECK(control_fault_reset_is_safe() == 1u);
    target[0] = 50.0f; target[1] = 0.0f; target[2] = 0.0f; target[3] = 0.0f;
    control_set_wheel_rpm(target);
    CHECK(control_fault_reset_is_safe() == 0u);
    stop_calls = 0u;
    control_reset_fault();
    CHECK(stop_calls > 0u);
    CHECK(control_fault_reset_is_safe() == 1u);
    control_get_target_rpm(actual);
    for (i = 0u; i < MOTOR_COUNT; i++) CHECK(actual[i] == 0.0f);

    control_set_manual(MOTOR_M3, 0.2f);
    CHECK(control_fault_reset_is_safe() == 0u);
    control_stop();
    CHECK(control_fault_reset_is_safe() == 1u);
    CHECK(brake_calls == 0u);

    printf("CONTROL_HARNESS_OK\n");
    return 0;
}
