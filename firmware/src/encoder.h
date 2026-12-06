#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

#include "board.h"
#include "stm32f1xx_hal.h"

/* ============================================================
 * ENCODER.H – API THỐNG NHẤT CHO 4 ENCODER JGB37-520
 * - M1: TIM2 encoder mode (PA0/PA1), M4: TIM4 encoder mode (PB6/PB7) (x4).
 * - M2/M3: EXTI trên CẢ HAI kênh A/B + giải mã quadrature (PB8/PB9, PB10/PB11) (x4).
 * - encoder_sample_all() được gọi một lần mỗi chu kỳ PID.
 * ============================================================ */

typedef MotorId EncoderId;
#define ENCODER_1 MOTOR_M1
#define ENCODER_2 MOTOR_M2
#define ENCODER_3 MOTOR_M3
#define ENCODER_4 MOTOR_M4

typedef struct {
    MotorId id;
    TIM_HandleTypeDef *timer;   /* NULL = giải mã bằng EXTI */
    GPIO_TypeDef *port_a;
    uint16_t pin_a;
    GPIO_TypeDef *port_b;
    uint16_t pin_b;
    uint8_t invert;
    float cpr;
    volatile uint32_t count;
    volatile uint8_t prev_state;
    uint32_t last_count;
    volatile int32_t last_delta;
    volatile float rpm;
    uint8_t seen_levels;        /* bit0 A=0, bit1 A=1, bit2 B=0, bit3 B=1 */
    volatile uint8_t transition_seen; /* có cạnh hợp lệ trong cửa sổ hiện tại */
    uint8_t bad_sample_seen;    /* có delta phi vật lý/nhiễu trong cửa sổ */
    uint8_t signal_fault;       /* có xung nhưng không đủ 4 mức A/B hoặc nhiễu */
    uint8_t bad_windows;        /* số cửa sổ lỗi liên tiếp */
    uint32_t signal_window_ms;
} Encoder;

void encoder_init(Encoder *enc, MotorId id, TIM_HandleTypeDef *timer,
                  GPIO_TypeDef *port_a, uint16_t pin_a,
                  GPIO_TypeDef *port_b, uint16_t pin_b,
                  float cpr, uint8_t invert);
void encoder_handle_edge(MotorId id);
void encoder_sample_all(float dt_sec);
int32_t encoder_get_count(MotorId id);
int32_t encoder_get_delta(MotorId id);
float encoder_get_rpm(MotorId id);
uint8_t encoder_get_signal_fault(MotorId id);
void encoder_clear_signal_fault(MotorId id);
void encoder_reset_signal_window(MotorId id);
void encoder_reset(MotorId id);

#endif /* ENCODER_H */
