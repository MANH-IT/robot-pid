#include <stdio.h>

#include "motor.h"
#include "robot_config.h"
#include "stm32f1xx_hal.h"

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #condition); \
        return 1; \
    } \
} while (0)

int main(void)
{
    uint32_t i;

    htim1.Instance = TIM1;
    htim3.Instance = TIM3;
    harness_reset();
    motor_init();
    CHECK(harness_gpio_level[0][5] == GPIO_PIN_RESET);
    CHECK(harness_moe_count > 0u);
    CHECK(harness_compare_count == 8u);
    for (i = 0u; i < harness_compare_count; i++) {
        CHECK(harness_compare_value(i) == 0u);
    }

    harness_reset();
    harness_tick_ms = 10u;
    motor_set(0u, 0.5f);
    CHECK(harness_compare_count == 2u);
    CHECK(harness_compare_channel(0u) == TIM_CHANNEL_1);
    CHECK(harness_compare_channel(1u) == TIM_CHANNEL_2);
    CHECK(harness_compare_value(0u) > 0u);
    CHECK(harness_compare_value(1u) == 0u);

    harness_reset();
    motor_driver_enable(1u);
    CHECK(harness_gpio_level[0][5] == GPIO_PIN_SET);
    motor_driver_enable(0u);
    CHECK(harness_gpio_level[0][5] == GPIO_PIN_RESET);

    harness_reset();
    motor_stop_all();
    CHECK(harness_compare_count == 8u);
    for (i = 0u; i < harness_compare_count; i++) {
        CHECK(harness_compare_value(i) == 0u);
    }

    harness_reset();
    motor_brake_all();
    CHECK(harness_compare_count == 8u);
    for (i = 0u; i < harness_compare_count; i++) {
        CHECK(harness_compare_value(i) == PWM_TIM_ARR);
    }

    harness_reset();
    harness_tick_ms = 10u;
    motor_set(0u, 0.5f);
    CHECK(harness_compare_count == 2u);
    harness_tick_ms = 20u;
    motor_set(0u, -1.0f);
    CHECK(harness_compare_count == 4u);
    CHECK(harness_compare_value(3u) == 0u);
    harness_tick_ms = 30u;
    motor_set(0u, -1.0f);
    CHECK(harness_compare_count == 6u);
    CHECK(harness_compare_channel(5u) == TIM_CHANNEL_2);
    CHECK(harness_compare_value(5u) == (uint32_t)(0.2f * (float)PWM_TIM_ARR + 0.5f));

    printf("MOTOR_HARNESS_OK\n");
    return 0;
}
