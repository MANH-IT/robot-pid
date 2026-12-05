#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* ============================================================
 * MOTOR.H – ĐIỀU KHIỂN 4 BTS7960 (RPWM/LPWM)
 * Pinmap chuẩn ở board.h: M1 FL PA6/PA7, M2 FR PA8/PA9,
 * M3 RL PB0/PB1, M4 RR PA10/PA11 (RPWM/LPWM).
 * ============================================================ */

void motor_init(void);
void motor_driver_enable(uint8_t enabled);
void motor_set(uint8_t index, float command);
void motor_set_at(uint8_t index, float command, uint32_t now_ms);
float motor_get_applied_duty(uint8_t index);
void motor_stop_all(void);
void motor_brake_all(void);

#endif /* MOTOR_H */
