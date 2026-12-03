#include <stdio.h>
#include <string.h>

#include "control.h"
#include "protocol.h"
#include "robot_config.h"
#include "stm32f1xx_hal.h"

UART_HandleTypeDef huart2;
static USART_TypeDef uart;

static uint8_t stub_code;
static uint8_t stub_mask;
static uint8_t stub_safe;
static uint32_t reset_calls;
static uint32_t stop_calls;
static uint32_t pid_calls;
static uint32_t deadzone_calls;
static uint32_t manual_calls;
static uint32_t velocity_calls;
static uint32_t rpm_calls;

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #condition); \
        return 1; \
    } \
} while (0)

void control_init(void) { }
void control_set_velocity(float vx, float vy, float omega)
{
    (void)vx; (void)vy; (void)omega;
    velocity_calls++;
}
void control_set_wheel_rpm(const float rpm[MOTOR_COUNT])
{
    (void)rpm;
    rpm_calls++;
}
void control_step(float dt, uint8_t enabled) { (void)dt; (void)enabled; }
void control_stop(void) { stop_calls++; }
void control_set_manual(uint8_t index, float duty) { (void)index; (void)duty; manual_calls++; }
void control_encoder_isr(uint8_t index) { (void)index; }
void control_get_actual_rpm(float out[MOTOR_COUNT])
{
    out[0] = 1.2f; out[1] = -1.2f; out[2] = 0.0f; out[3] = 33.3f;
}
void control_get_target_rpm(float out[MOTOR_COUNT])
{
    out[0] = 5.0f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 0.0f;
}
void control_set_pid(uint8_t index, float kp, float ki, float kd)
{
    (void)index; (void)kp; (void)ki; (void)kd;
    pid_calls++;
}
void control_set_deadzone(uint8_t index, float deadzone) { (void)index; (void)deadzone; deadzone_calls++; }
uint8_t control_fault_reset_is_safe(void) { return stub_safe; }
void control_reset_fault(void)
{
    reset_calls++;
    stub_code = 0u;
    stub_mask = 0u;
}
uint8_t control_get_fault_code(void) { return stub_code; }
uint8_t control_get_fault_wheel_mask(void) { return stub_mask; }

static void feed(const char *text)
{
    while (*text != '\0') {
        protocol_rx_byte((uint8_t)*text);
        text++;
    }
}

static void capture_start(void)
{
    while (protocol_tx_pending()) {
        protocol_tx_pump();
    }
    harness_uart_index = 0u;
    huart2.Instance->SR = UART_FLAG_TXE;
}

static char captured[256];

static const char *capture_text(void)
{
    uint32_t index;
    while (protocol_tx_pending()) {
        protocol_tx_pump();
    }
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

    stub_code = 0u; stub_mask = 0u; stub_safe = 1u;
    protocol_init();
    capture_start();
    feed("FRST\n");
    protocol_process();
    CHECK(reset_calls == 0u);
    CHECK(protocol_tx_pending() == 1u);
    CHECK(strcmp(capture_text(), "FRST,ERR,NOFAULT\n") == 0);
    CHECK(protocol_tx_pending() == 0u);
    CHECK(protocol_is_alive(HAL_GetTick()) == 0u);

    stub_code = 1u; stub_mask = 3u; stub_safe = 1u;
    protocol_process_fault_event();
    capture_start();
    feed("FRST\n");
    protocol_process();
    CHECK(reset_calls == 1u);
    CHECK(stop_calls == 0u);
    CHECK(strcmp(capture_text(), "F,0,0\n") == 0);
    CHECK(protocol_is_alive(HAL_GetTick()) == 1u);

    capture_start();
    feed("FRST\n");
    protocol_process();
    CHECK(reset_calls == 1u);
    CHECK(strcmp(capture_text(), "FRST,ERR,NOFAULT\n") == 0);

    stub_code = 1u; stub_mask = 4u; stub_safe = 0u;
    protocol_init();
    capture_start();
    feed("FRST\n");
    protocol_process();
    CHECK(reset_calls == 1u);
    CHECK(strcmp(capture_text(), "FRST,ERR,UNSAFE\n") == 0);
    CHECK(protocol_is_alive(HAL_GetTick()) == 0u);

    capture_start();
    feed("FRSTX\n");
    feed("frst\n");
    feed("FRST,ERR,NOFAULT\n");
    protocol_process();
    CHECK(reset_calls == 1u);
    CHECK(strlen(capture_text()) == 0u);

    stub_code = 1u; stub_mask = 8u; stub_safe = 1u;
    protocol_init();
    capture_start();
    feed("FRST\r\n");
    protocol_process();
    CHECK(reset_calls == 2u);
    CHECK(strcmp(capture_text(), "F,0,0\n") == 0);

    stub_code = 1u; stub_mask = 15u;
    capture_start();
    protocol_process_fault_event();
    CHECK(strcmp(capture_text(), "F,1,15\n") == 0);
    capture_start();
    protocol_process_fault_event();
    CHECK(strlen(capture_text()) == 0u);

    harness_tick_ms += FAULT_RESEND_MS;
    capture_start();
    protocol_process_fault_event();
    CHECK(strcmp(capture_text(), "F,1,15\n") == 0);
    capture_start();
    protocol_process_fault_event();
    CHECK(strlen(capture_text()) == 0u);

    pid_calls = 0u;
    deadzone_calls = 0u;
    manual_calls = 0u;
    feed("P,1.9,0.1,0.2,0.3\n");
    feed("D,2.5,0.05\n");
    feed("M,3.7,0.25\n");
    protocol_process();
    CHECK(pid_calls == 0u);
    CHECK(deadzone_calls == 0u);
    CHECK(manual_calls == 0u);

    feed("P,1,0.1,0.2,0.3\n");
    feed("D,2,0.05\n");
    feed("M,3,0.25\n");
    protocol_process();
    CHECK(pid_calls == 1u);
    CHECK(deadzone_calls == 1u);
    CHECK(manual_calls == 1u);

    velocity_calls = 0u;
    rpm_calls = 0u;
    stop_calls = 0u;
    feed("STOP\nR,100,100,100,100\nV,1,0,0\n");
    protocol_process();
    CHECK(stop_calls == 1u);
    CHECK(rpm_calls == 0u);
    CHECK(velocity_calls == 0u);

    stop_calls = 0u;
    capture_start();
    feed("stop\nping\n");
    protocol_process();
    CHECK(stop_calls == 0u);
    CHECK(strlen(capture_text()) == 0u);

    capture_start();
    protocol_send_telemetry(1000u);
    CHECK(strcmp(capture_text(), "T,1000,12,-12,0,333,50,0,0,0\n") == 0);

    protocol_init();
    for (uint32_t index = 0u; index < RX_RING_SIZE + 45u; index++) {
        protocol_rx_byte((uint8_t)'x');
    }
    CHECK(protocol_rx_overflow_count() == 46u);
    capture_start();
    protocol_process_overflows();
    CHECK(strcmp(capture_text(), "O,46,0\n") == 0);
    protocol_process();

    for (uint32_t index = 0u; index < PROTOCOL_LINE_MAX + 10u; index++) {
        protocol_rx_byte((uint8_t)'x');
    }
    protocol_rx_byte((uint8_t)'\n');
    protocol_process();
    CHECK(protocol_line_overflow_count() == 1u);
    harness_tick_ms += FAULT_RESEND_MS;
    capture_start();
    protocol_process_overflows();
    CHECK(strcmp(capture_text(), "O,46,1\n") == 0);

    printf("PROTOCOL_HARNESS_OK\n");
    return 0;
}
