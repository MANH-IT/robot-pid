#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* ============================================================
 * MOTOR.H – ĐIỀU KHIỂN 4 BTS7960 (RPWM/LPWM)
 * M1 FL: PA8/PA6, M2 FR: PA9/PA7,
 * M3 RL: PA10/PB0, M4 RR: PA11/PB1.
 * ============================================================ */

void motor_init(void);
void motor_set(uint8_t index, float command);
void motor_stop_all(void);
void motor_brake_all(void);

#endif /* MOTOR_H */
