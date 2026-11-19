#include <stdio.h>
#include <string.h>

#include "control.h"
#include "protocol.h"
#include "robot_config.h"
#include "stm32f1xx_hal.h"

UART_HandleTypeDef huart2;
static USART_TypeDef uart;

static uint32_t stop_calls;

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #condition); \
        return 1; \
    } \
} while (0)

void control_init(void) { }
void control_set_velocity(float vx, float vy, float omega) { (void)vx; (void)vy; (void)omega; }
void control_set_wheel_rpm(const float rpm[MOTOR_COUNT]) { (void)rpm; }
void control_step(float dt, uint8_t enabled) { (void)dt; (void)enabled; }
void control_stop(void) { stop_calls++; }
void control_set_manual(uint8_t index, float duty) { (void)index; (void)duty; }
void control_encoder_isr(uint8_t index) { (void)index; }
void control_get_actual_rpm(float out[MOTOR_COUNT])
{
    uint8_t i;
    for (i = 0u; i < MOTOR_COUNT; i++) out[i] = 0.0f;
}
void control_get_target_rpm(float out[MOTOR_COUNT])
{
    uint8_t i;
    for (i = 0u; i < MOTOR_COUNT; i++) out[i] = 0.0f;
}
void control_set_pid(uint8_t index, float kp, float ki, float kd)
{
    (void)index; (void)kp; (void)ki; (void)kd;
}
void control_set_deadzone(uint8_t index, float deadzone) { (void)index; (void)deadzone; }

static void feed(const char *text)
{
    while (*text != '\0') {
        protocol_rx_byte((uint8_t)*text);
        text++;
    }
}

static char captured[256];

static const char *capture_text(void)
{
    uint32_t index;
    for (index = 0u; index < harness_uart_index && index < 255u; index++) {
        captured[index] = (char)huart2.Instance->slot[index];
    }
    captured[index] = '\0';
    return captured;
}

int main(void)
{
    huart2.Instance = &uart;
    harness_reset();
    protocol_init();

    capture_text();
    harness_uart_index = 0u;
    huart2.Instance->SR = UART_FLAG_TXE;

    feed("FRST\n");
    feed("F,1,3\n");
    feed("FRST,ERR,NOFAULT\n");
    protocol_process();
    CHECK(stop_calls == 0u);
    CHECK(strlen(capture_text()) == 0u);
    CHECK(protocol_is_alive(HAL_GetTick()) == 0u);

    feed("STOP\n");
    protocol_process();
    CHECK(stop_calls == 1u);
    CHECK(protocol_is_alive(HAL_GetTick()) == 1u);

    printf("OLD_PROTOCOL_HARNESS_OK\n");
    return 0;
}
