#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>

#include "board.h"

/* ============================================================
 * CONTROL.H – API ĐIỀU KHIỂN ROBOT MECANUM 4 BÁNH
 * Chỉ số motor dùng MotorId: M1=FL, M2=FR, M3=RL, M4=RR.
 * ============================================================ */

#define FAULT_NONE              0x00u
#define FAULT_ENCODER_FEEDBACK  0x01u
#define FAULT_RUNAWAY           0x02u

void control_init(void);
void control_set_velocity(float vx, float vy, float omega);
void control_set_wheel_rpm(const float rpm[MOTOR_COUNT]);
void control_step(float dt, uint8_t enabled);
void control_stop(void);
uint8_t control_fault_reset_is_safe(void);
void control_reset_fault(void);
uint8_t control_get_fault_code(void);
uint8_t control_get_fault_wheel_mask(void);
uint8_t control_is_stop_latched(void);
void control_set_manual(uint8_t index, float duty);
void control_encoder_isr(uint8_t index);
void control_get_actual_rpm(float out[MOTOR_COUNT]);
void control_get_target_rpm(float out[MOTOR_COUNT]);
void control_get_command_rpm(float out[MOTOR_COUNT]);
void control_set_pid(uint8_t index, float kp, float ki, float kd);
void control_set_deadzone(uint8_t index, float deadzone);

#endif /* CONTROL_H */
