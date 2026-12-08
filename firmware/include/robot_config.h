#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ============================================================
 * ROBOT_CONFIG.H – THÔNG SỐ CẤU HÌNH ROBOT MECANUM 4 BÁNH
 * ============================================================ */

/* Clock thực tế của firmware: HSI/2 × PLL16 = 64 MHz.
 * board Blue Pill thường có thạch anh 8 MHz, nhưng nhiều clone sai tần số
 * nên mặc định vẫn dùng HSI. Nếu đã xác nhận HSE 8 MHz trên robot, build với
 * -DROBOT_SYSCLK_HZ=72000000u; PWM_ARR tự động đổi để giữ 20 kHz. */
#ifndef ROBOT_SYSCLK_HZ
#define ROBOT_SYSCLK_HZ     64000000u
#endif

/* TIM1 (APB2) và TIM3 (APB1, clock ×2 vì APB1 divider = 2) đều chạy ở
 * ROBOT_SYSCLK_HZ với cấu hình RCC hiện tại. */
#define PWM_FREQUENCY_HZ    20000u
#if (ROBOT_SYSCLK_HZ % PWM_FREQUENCY_HZ) != 0u
#error "ROBOT_SYSCLK_HZ must be an integer multiple of PWM_FREQUENCY_HZ"
#endif
#define PWM_TIM_ARR         ((ROBOT_SYSCLK_HZ / PWM_FREQUENCY_HZ) - 1u)
#define PWM_TIM_PSC         0u

/* Chu kỳ điều khiển & truyền thông:
 * - 10 ms (100 Hz) cho PID
 * - 40 ms (25 Hz) cho telemetry
 * - 500 ms timeout mất lệnh */
#define ROBOT_CONTROL_PERIOD_MS     10u
#define ROBOT_TELEMETRY_PERIOD_MS   40u
#define ROBOT_UART_TIMEOUT_MS       500u
#define UART_TX_BYTE_TIMEOUT_MS     1u
#define FAULT_RESEND_MS             1000u

/* Hình học robot (đo thực tế trước khi chạy PID): */
#define WHEEL_RADIUS_M      0.04f
#define WHEELBASE_M         0.25f
#define TRACK_WIDTH_M       0.20f
#define YAW_ARM_M           ((WHEELBASE_M + TRACK_WIDTH_M) * 0.5f)

/* Encoder JGB37-520: 11 PPR motor × hộp giảm tốc 1:30 × giải mã x4.
 * Cả 4 bánh dùng chung CPR: M1/M4 qua TIM2/TIM4, M2/M3 qua EXTI A+B. */
#define ENCODER_PPR_MOTOR   11.0f
#define ENCODER_GEAR_RATIO  30.0f
#define ENCODER_DECODE_MULT 4.0f
#define ENCODER_CPR         (ENCODER_PPR_MOTOR * ENCODER_GEAR_RATIO * ENCODER_DECODE_MULT)
#define MAX_WHEEL_RPM       333.0f

/* Giám sát mất tín hiệu encoder: có lệnh chạy nhưng RPM đo = 0 hoặc tín
 * hiệu A/B sai quá lâu thì chốt dừng; chỉ xóa bằng reset fault rõ ràng. */
#define ENCODER_FAULT_TARGET_RPM    5.0f
#define ENCODER_FAULT_RPM_EPS       0.5f
#define ENCODER_NO_FEEDBACK_MS      1000u
#define MANUAL_ENCODER_DUTY_THRESHOLD 0.15f

#define RUNAWAY_CONFIRM_MS          1000u
#define RUNAWAY_RPM_THRESHOLD       60.0f
#define RUNAWAY_DUTY_THRESHOLD      0.3f
/* Lệnh target = 0 nhưng bánh vẫn quay nhanh: chờ coast-down trước khi tính lỗi,
 * rồi yêu cầu quay > 80 RPM liên tục trong RUNAWAY_CONFIRM_MS mới chốt. */
#define RUNAWAY_COASTDOWN_MS        800u
#define RUNAWAY_ZERO_TARGET_RPM     80.0f
#define FAULT_RESET_STOPPED_RPM     2.0f

/* Ramp đồng bộ 4 bánh: mọi bánh cùng xuất phát và cùng tới đích (giữ nguyên
 * tỉ lệ vector), tốc độ ramp giới hạn theo bánh có thay đổi lớn nhất.
 * 600 RPM/s đủ mượt cho bước 0 -> 300 RPM trong 0.5 s. */
#define SYNC_RAMP_RPM_PER_S         600.0f

/* Đảo chiều nếu cần (sau khi test thực tế) */
#define VY_INVERTED         0
#define OMEGA_INVERTED      0

/* Motor/BTS7960:
 * - duty bị kẹp trong [-MOTOR_DUTY_LIMIT, +MOTOR_DUTY_LIMIT].
 * - đổi chiều đưa PWM về 0 trong MOTOR_REVERSE_HOLD_MS rồi tăng lại với
 *   tốc độ MOTOR_SLEW_RATE_PER_SEC (đơn vị duty/s). */
#define MOTOR_DUTY_LIMIT            1.0f
#define MOTOR_REVERSE_HOLD_MS       5u
#define MOTOR_SLEW_RATE_PER_SEC     40.0f

/* PID: */
#define PID_KP_DEFAULT      0.0035f
#define PID_KI_DEFAULT      0.015f
#define PID_KD_DEFAULT      0.00015f
#define PID_KP_MAX          1.0f
#define PID_KI_MAX          1.0f
#define PID_KD_MAX          0.1f
#define PID_OUT_MIN         (-1.0f)
#define PID_OUT_MAX         (1.0f)
#define PID_I_MIN           (-1.0f)
#define PID_I_MAX           (1.0f)
#define PID_D_FILTER_ALPHA  0.30f
#define DEADZONE_DEFAULT    0.08f

/* UART & Protocol: */
#define UART_BAUDRATE       230400u
#define PROTOCOL_LINE_MAX   96u
#define RX_RING_SIZE        256u
#define TX_BUFFER_SIZE      128u

#endif /* ROBOT_CONFIG_H */
