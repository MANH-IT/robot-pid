#include <math.h>
#include <stdio.h>

#include "encoder.h"
#include "robot_config.h"
#include "stm32f1xx_hal.h"

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #condition); \
        return 1; \
    } \
} while (0)

static void set_m2_levels(uint8_t a, uint8_t b)
{
    harness_gpio_level[1][8] = a;
    harness_gpio_level[1][9] = b;
}

static void isr_during_sample(void)
{
    set_m2_levels(0u, 0u);
    encoder_handle_edge(MOTOR_M2);
    harness_gpio_hook = NULL;
    harness_gpio_hook_on_read = 0u;
}

int main(void)
{
    Encoder m2;
    Encoder m1;

    harness_reset();
    set_m2_levels(0u, 0u);
    encoder_init(&m2, MOTOR_M2, NULL, GPIOB, GPIO_PIN_8, GPIOB, GPIO_PIN_9, ENCODER_CPR, 0u);

    set_m2_levels(1u, 0u);
    encoder_handle_edge(MOTOR_M2);
    set_m2_levels(1u, 1u);
    encoder_handle_edge(MOTOR_M2);
    set_m2_levels(0u, 1u);
    encoder_handle_edge(MOTOR_M2);
    set_m2_levels(0u, 0u);
    encoder_handle_edge(MOTOR_M2);
    CHECK(encoder_get_count(MOTOR_M2) == 4);

    set_m2_levels(0u, 1u);
    encoder_handle_edge(MOTOR_M2);
    set_m2_levels(1u, 1u);
    encoder_handle_edge(MOTOR_M2);
    set_m2_levels(1u, 0u);
    encoder_handle_edge(MOTOR_M2);
    set_m2_levels(0u, 0u);
    encoder_handle_edge(MOTOR_M2);
    CHECK(encoder_get_count(MOTOR_M2) == 0);

    set_m2_levels(1u, 1u);
    encoder_handle_edge(MOTOR_M2);
    CHECK(encoder_get_count(MOTOR_M2) == 0);
    set_m2_levels(1u, 0u);
    encoder_handle_edge(MOTOR_M2);
    CHECK(encoder_get_count(MOTOR_M2) == 1);

    set_m2_levels(0u, 0u);
    encoder_reset(MOTOR_M2);
    set_m2_levels(1u, 0u);
    encoder_handle_edge(MOTOR_M2);
    CHECK(encoder_get_count(MOTOR_M2) == 1);
    harness_gpio_hook = isr_during_sample;
    harness_gpio_hook_on_read = harness_gpio_read_count + 2u;
    encoder_sample_all(0.01f);
    CHECK(encoder_get_count(MOTOR_M2) == 0);

    harness_reset();
    set_m2_levels(0u, 0u);
    encoder_init(&m2, MOTOR_M2, NULL, GPIOB, GPIO_PIN_8, GPIOB, GPIO_PIN_9, ENCODER_CPR, 0u);
    {
        uint8_t i;
        uint8_t states[4] = { 2u, 3u, 1u, 0u };
        for (i = 0u; i < 100u; i++) {
            uint8_t state = states[i % 4u];
            set_m2_levels((uint8_t)((state >> 1) & 1u), (uint8_t)(state & 1u));
            encoder_handle_edge(MOTOR_M2);
            encoder_sample_all(0.01f);
        }
    }
    CHECK(encoder_get_signal_fault(MOTOR_M2) == 0u);

    harness_reset();
    set_m2_levels(1u, 0u);
    encoder_init(&m2, MOTOR_M2, NULL, GPIOB, GPIO_PIN_8, GPIOB, GPIO_PIN_9, ENCODER_CPR, 0u);
    {
        uint8_t i;
        /* Cần >= 2 cửa sổ xấu liên tiếp (mỗi cửa sổ 1000 ms) mới chốt fault. */
        for (i = 0u; i < 250u; i++) {
            set_m2_levels(1u, (uint8_t)(i % 2u));
            encoder_handle_edge(MOTOR_M2);
            encoder_sample_all(0.01f);
        }
    }
    CHECK(encoder_get_signal_fault(MOTOR_M2) == 1u);
    encoder_clear_signal_fault(MOTOR_M2);
    encoder_sample_all(1.0f);
    CHECK(encoder_get_signal_fault(MOTOR_M2) == 0u);

    harness_reset();
    {
        TIM_HandleTypeDef htim2;
        htim2.Instance = TIM2;
        encoder_init(&m1, MOTOR_M1, &htim2, GPIOA, GPIO_PIN_0, GPIOA, GPIO_PIN_1, ENCODER_CPR, 0u);
        harness_tim_counter[1] = 65530u;
        encoder_sample_all(0.01f);
        harness_tim_counter[1] = 10u;
        encoder_sample_all(0.01f);
        CHECK(encoder_get_delta(MOTOR_M1) == 16);
        /* RPM qua bộ lọc IIR 0.5: mẫu trước -27.27, mẫu này 72.73 -> 29.55. */
        CHECK(fabsf(encoder_get_rpm(MOTOR_M1) - 29.54545f) < 0.01f);
    }

    harness_reset();
    {
        TIM_HandleTypeDef htim2;
        htim2.Instance = TIM2;
        encoder_init(&m1, MOTOR_M1, &htim2, GPIOA, GPIO_PIN_0, GPIOA, GPIO_PIN_1, ENCODER_CPR, 1u);
        harness_tim_counter[1] = 65530u;
        encoder_sample_all(0.01f);
        harness_tim_counter[1] = 10u;
        encoder_sample_all(0.01f);
        CHECK(encoder_get_delta(MOTOR_M1) == -16);
        CHECK(fabsf(encoder_get_rpm(MOTOR_M1) + 29.54545f) < 0.01f);
    }

    printf("ENCODER_HARNESS_OK\n");
    return 0;
}
