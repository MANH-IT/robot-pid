#ifndef BOARD_H
#define BOARD_H

#include "stm32f1xx_hal.h"

/* ============================================================
 * BOARD.H – PINMAP DUY NHẤT CHO ROBOT MECANUM 4 BÁNH
 * M1 = FL, M2 = FR, M3 = RL, M4 = RR.
 * - Encoder: M1 dùng TIM2 (PA0/PA1), M4 dùng TIM4 (PB6/PB7) (x4).
 *   M2/M3 dùng EXTI A+B (PB8/PB9, PB10/PB11) (x4).
 * - Motor: M1/M3 dùng TIM3, M2/M4 dùng TIM1 (RPWM/LPWM), 20 kHz (BTS7960).
 * - UART: USART2 PA2/PA3, 230400 8N1.
 * - PC0: RESERVED / NOT CONNECTED (không có nút E-STOP vật lý trên robot).
 * - LED: PC13 (onboard, active low).
 * - SWDIO/PA13 và SWCLK/PA14 giữ nguyên cấu hình mặc định của SWJ.
 * ============================================================ */

typedef enum {
    MOTOR_M1 = 0,   /* FL – trước trái */
    MOTOR_M2 = 1,   /* FR – trước phải */
    MOTOR_M3 = 2,   /* RL – sau trái */
    MOTOR_M4 = 3,   /* RR – sau phải */
    MOTOR_COUNT = 4
} MotorId;

/* ------------------------------------------------------------
 * 1. QUY ƯỚC DẤU VÀ ĐẢO CHIỀU BÁNH
 * - Duty motor dương làm bánh lăn tới; count encoder dương khi bánh lăn tới.
 * - Bit 0..3 tương ứng M1 (FL)..M4 (RR), mỗi bit đảo riêng motor hoặc encoder.
 * - Lần chạy thật 08/12/2026: lệnh tiến (SP dương) cho RPM âm ở cả 4 bánh
 *   => dây encoder ngược chiều vật lý. Đảo encoder cả 4 bánh, giữ motor.
 * - Nếu sign-check phát hiện bánh lẻ sai chiều, chỉnh lại đúng bit bánh đó.
 * ------------------------------------------------------------ */
#define MOTOR_INVERT_MASK   0x0Cu
#define ENCODER_INVERT_MASK 0x03u
/* Kết quả quay tay 08/12: FL,FR quay tiến → RPM âm; RL,RR quay tiến → RPM dương. MOTOR_INVERT_MASK 0x0Cu đảo motor cho RL,RR. ENCODER_INVERT_MASK 0x03u đảo encoder cho FL,FR. */

/* ------------------------------------------------------------
 * 2. ENCODER – M1: TIM2 (PA0/PA1), M4: TIM4 (PB6/PB7), M2/M3: EXTI
 * ------------------------------------------------------------ */

/* --- Encoder M1 (FL) – TIM2_CH1/CH2 --- */
#define ENC1_A_PORT         GPIOA
#define ENC1_A_PIN          GPIO_PIN_0
#define ENC1_B_PORT         GPIOA
#define ENC1_B_PIN          GPIO_PIN_1
#define ENC1_INVERT         (((ENCODER_INVERT_MASK) >> 0u) & 1u)

/* --- Encoder M2 (FR) – PB8 EXTI8 (A) + PB9 EXTI9 (B) --- */
#define ENC2_A_PORT         GPIOB
#define ENC2_A_PIN          GPIO_PIN_8
#define ENC2_B_PORT         GPIOB
#define ENC2_B_PIN          GPIO_PIN_9
#define ENC2_INVERT         (((ENCODER_INVERT_MASK) >> 1u) & 1u)

/* --- Encoder M3 (RL) – PB10 EXTI10 (A) + PB11 EXTI11 (B) --- */
#define ENC3_A_PORT         GPIOB
#define ENC3_A_PIN          GPIO_PIN_10
#define ENC3_B_PORT         GPIOB
#define ENC3_B_PIN          GPIO_PIN_11
#define ENC3_INVERT         (((ENCODER_INVERT_MASK) >> 2u) & 1u)

/* --- Encoder M4 (RR) – TIM4_CH1/CH2 --- */
#define ENC4_A_PORT         GPIOB
#define ENC4_A_PIN          GPIO_PIN_6
#define ENC4_B_PORT         GPIOB
#define ENC4_B_PIN          GPIO_PIN_7
#define ENC4_INVERT         (((ENCODER_INVERT_MASK) >> 3u) & 1u)

/* ------------------------------------------------------------
 * 3. RPWM – M1: TIM3_CH1; M2: TIM1_CH1; M3: TIM3_CH3; M4: TIM1_CH3 (20 kHz)
 * ------------------------------------------------------------ */
#define MOTOR1_PWM_PORT     GPIOA
#define MOTOR1_PWM_PIN      GPIO_PIN_6
#define MOTOR2_PWM_PORT     GPIOA
#define MOTOR2_PWM_PIN      GPIO_PIN_8
#define MOTOR3_PWM_PORT     GPIOB
#define MOTOR3_PWM_PIN      GPIO_PIN_0
#define MOTOR4_PWM_PORT     GPIOA
#define MOTOR4_PWM_PIN      GPIO_PIN_10

/* ------------------------------------------------------------
 * 4. LPWM – M1: TIM3_CH2; M2: TIM1_CH2; M3: TIM3_CH4; M4: TIM1_CH4 (20 kHz)
 * ------------------------------------------------------------ */
#define MOTOR1_LPWM_PORT    GPIOA
#define MOTOR1_LPWM_PIN     GPIO_PIN_7
#define MOTOR2_LPWM_PORT    GPIOA
#define MOTOR2_LPWM_PIN     GPIO_PIN_9
#define MOTOR3_LPWM_PORT    GPIOB
#define MOTOR3_LPWM_PIN     GPIO_PIN_1
#define MOTOR4_LPWM_PORT    GPIOA
#define MOTOR4_LPWM_PIN     GPIO_PIN_11

#define DRV_EN_PORT         GPIOA
#define DRV_EN_PIN          GPIO_PIN_5

/* ------------------------------------------------------------
 * 5. USART2 – PA2 TX / PA3 RX → USB-UART
 * ------------------------------------------------------------ */
#define UART_TX_PORT        GPIOA
#define UART_TX_PIN         GPIO_PIN_2
#define UART_RX_PORT        GPIOA
#define UART_RX_PIN         GPIO_PIN_3

/* ------------------------------------------------------------
 * 6. PC0 – RESERVED / NOT CONNECTED
 * Robot hiện KHÔNG có nút E-STOP vật lý. Chân này không được cấu hình,
 * không tạo EXTI và không ảnh hưởng tới trạng thái động cơ.
 * ------------------------------------------------------------ */
#define RESERVED_PC0_PORT   GPIOC
#define RESERVED_PC0_PIN    GPIO_PIN_0

/* ------------------------------------------------------------
 * 7. LED STATUS & SWD
 * ------------------------------------------------------------ */
#define LED_PORT            GPIOC
#define LED_PIN             GPIO_PIN_13

#define SWDIO_PORT          GPIOA
#define SWDIO_PIN           GPIO_PIN_13
#define SWCLK_PORT          GPIOA
#define SWCLK_PIN           GPIO_PIN_14

#endif /* BOARD_H */
