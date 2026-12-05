#include "motor.h"

#include <math.h>

#include "stm32f1xx_hal.h"

#include "board.h"
#include "robot_config.h"

extern TIM_HandleTypeDef htim1;   /* PWM cho M2 và M4 */
extern TIM_HandleTypeDef htim3;   /* PWM cho M1 và M3 */

/* Mỗi BTS7960 dùng cặp timer/channel riêng theo sơ đồ chân phần cứng. */
typedef struct {
    TIM_HandleTypeDef *rpwm_timer;
    uint32_t rpwm_channel;
    TIM_HandleTypeDef *lpwm_timer;
    uint32_t lpwm_channel;
} MotorChannel;

static const MotorChannel channels[MOTOR_COUNT] = {
    { &htim3, TIM_CHANNEL_1, &htim3, TIM_CHANNEL_2 },
    { &htim1, TIM_CHANNEL_1, &htim1, TIM_CHANNEL_2 },
    { &htim3, TIM_CHANNEL_3, &htim3, TIM_CHANNEL_4 },
    { &htim1, TIM_CHANNEL_3, &htim1, TIM_CHANNEL_4 }
};

typedef struct {
    float applied;
    float target;
    uint32_t last_ms;
    uint32_t hold_until_ms;
    uint8_t reversing;
} MotorState;

static MotorState motor_state[MOTOR_COUNT];

static float clampf(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static void write_duty(uint8_t index, float duty)
{
    float magnitude;
    uint32_t compare;

    duty = clampf(duty, -MOTOR_DUTY_LIMIT, MOTOR_DUTY_LIMIT);
    magnitude = (duty < 0.0f) ? -duty : duty;
    compare = (uint32_t)(magnitude * (float)PWM_TIM_ARR + 0.5f);
    if (compare > PWM_TIM_ARR) {
        compare = PWM_TIM_ARR;
    }

    if (duty >= 0.0f) {
        __HAL_TIM_SET_COMPARE(channels[index].rpwm_timer, channels[index].rpwm_channel, compare);
        __HAL_TIM_SET_COMPARE(channels[index].lpwm_timer, channels[index].lpwm_channel, 0u);
    } else {
        __HAL_TIM_SET_COMPARE(channels[index].rpwm_timer, channels[index].rpwm_channel, 0u);
        __HAL_TIM_SET_COMPARE(channels[index].lpwm_timer, channels[index].lpwm_channel, compare);
    }
}

static void reset_state(MotorState *state, float applied, uint32_t now)
{
    state->applied = applied;
    state->target = applied;
    state->last_ms = now;
    state->hold_until_ms = 0u;
    state->reversing = 0u;
}

void motor_driver_enable(uint8_t enabled)
{
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void motor_init(void)
{
    uint8_t i;

    motor_driver_enable(0u);

    for (i = 0u; i < MOTOR_COUNT; i++) {
        HAL_TIM_PWM_Start(channels[i].rpwm_timer, channels[i].rpwm_channel);
        HAL_TIM_PWM_Start(channels[i].lpwm_timer, channels[i].lpwm_channel);
        __HAL_TIM_SET_COMPARE(channels[i].rpwm_timer, channels[i].rpwm_channel, 0u);
        __HAL_TIM_SET_COMPARE(channels[i].lpwm_timer, channels[i].lpwm_channel, 0u);
        reset_state(&motor_state[i], 0.0f, HAL_GetTick());
    }

    /* HAL_TIM_PWM_Start() đã bật MOE cho TIM1; bật lại ở đây để bảo đảm
     * main output luôn mở sau khi cấu hình 4 kênh. */
    __HAL_TIM_MOE_ENABLE(&htim1);
}

/* command > 0: RPWM = duty, LPWM = 0 (tiến)
 * command < 0: RPWM = 0, LPWM = |duty| (lùi)
 * command = 0: coast. Đổi chiều luôn đi qua duty = 0 và ramp có kiểm soát.
 * now_ms được truyền vào để không phụ thuộc HAL_GetTick() trong vùng critical. */
void motor_set_at(uint8_t index, float command, uint32_t now_ms)
{
    MotorState *state;
    uint32_t dt_ms;
    float max_step;
    float diff;

    if (index >= MOTOR_COUNT) {
        return;
    }

    if (((MOTOR_INVERT_MASK) >> index) & 1u) {
        command = -command;
    }
    command = clampf(command, -MOTOR_DUTY_LIMIT, MOTOR_DUTY_LIMIT);

    state = &motor_state[index];

    if (state->reversing) {
        if ((int32_t)(now_ms - state->hold_until_ms) < 0) {
            state->target = command;
            return;
        }
        state->reversing = 0u;
        state->applied = 0.0f;
        state->last_ms = state->hold_until_ms;
    }

    if (state->applied != 0.0f && command * state->applied < 0.0f) {
        state->target = command;
        state->reversing = 1u;
        state->hold_until_ms = now_ms + MOTOR_REVERSE_HOLD_MS;
        state->applied = 0.0f;
        write_duty(index, 0.0f);
        return;
    }

    state->target = command;
    dt_ms = (uint32_t)(now_ms - state->last_ms);
    state->last_ms = now_ms;
    if (dt_ms == 0u) {
        dt_ms = 1u;
    }

    max_step = MOTOR_SLEW_RATE_PER_SEC * (float)dt_ms / 1000.0f;
    diff = command - state->applied;
    if (diff > max_step) {
        state->applied += max_step;
    } else if (diff < -max_step) {
        state->applied -= max_step;
    } else {
        state->applied = command;
    }

    write_duty(index, state->applied);
}

void motor_set(uint8_t index, float command)
{
    motor_set_at(index, command, HAL_GetTick());
}

float motor_get_applied_duty(uint8_t index)
{
    if (index >= MOTOR_COUNT) {
        return 0.0f;
    }
    return motor_state[index].applied;
}

/* Dừng chủ động: RPWM = LPWM = 0. Reset state để không ramp lại duty cũ. */
void motor_stop_all(void)
{
    uint8_t i;
    uint32_t now;

    if (htim1.Instance == NULL || htim3.Instance == NULL) {
        return;
    }

    now = HAL_GetTick();
    for (i = 0u; i < MOTOR_COUNT; i++) {
        write_duty(i, 0.0f);
        reset_state(&motor_state[i], 0.0f, now);
    }
}

/* Phanh tích cực BTS7960: RPWM = LPWM = 100%. */
void motor_brake_all(void)
{
    uint8_t i;
    uint32_t now = HAL_GetTick();

    for (i = 0u; i < MOTOR_COUNT; i++) {
        __HAL_TIM_SET_COMPARE(channels[i].rpwm_timer, channels[i].rpwm_channel, PWM_TIM_ARR);
        __HAL_TIM_SET_COMPARE(channels[i].lpwm_timer, channels[i].lpwm_channel, PWM_TIM_ARR);
        reset_state(&motor_state[i], 0.0f, now);
    }
}
