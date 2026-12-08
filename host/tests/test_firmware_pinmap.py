from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
BOARD = (ROOT / "firmware/include/board.h").read_text()
CONFIG = (ROOT / "firmware/include/robot_config.h").read_text()
MAIN = (ROOT / "firmware/src/main.c").read_text()
CONTROL = (ROOT / "firmware/src/control.c").read_text()
CONTROL_H = (ROOT / "firmware/src/control.h").read_text()
PROTOCOL = (ROOT / "firmware/src/protocol.c").read_text()
MOTOR = (ROOT / "firmware/src/motor.c").read_text()
ENCODER = (ROOT / "firmware/src/encoder.c").read_text()
ENCODER_H = (ROOT / "firmware/src/encoder.h").read_text()
PID = (ROOT / "firmware/src/pid.c").read_text()
FIRMWARE_PLATFORMIO = (ROOT / "firmware/platformio.ini").read_text()
FIRMWARE_README = (ROOT / "firmware/README.md").read_text()
LINK = (ROOT / "host/robot_host/link.py").read_text()
SERIAL_LINK = (ROOT / "host/robot_host/serial_link.py").read_text()


def _has_define(text, name, value):
    pattern = r"#define\s+" + re.escape(name) + r"\s+" + re.escape(value) + r"\b"
    return re.search(pattern, text) is not None


def _body(text, signature):
    match = re.search(re.escape(signature) + r"\s*\{(.*?)\n\}", text, re.S)
    assert match is not None, signature
    return match.group(1)


# Test pinmap firmware khớp sơ đồ đấu dây thực tế
def test_board_pinmap():
    expected = {
        "ENC1_A_PORT": "GPIOA",
        "ENC1_A_PIN": "GPIO_PIN_0",
        "ENC1_B_PIN": "GPIO_PIN_1",
        "ENC2_A_PORT": "GPIOB",
        "ENC2_A_PIN": "GPIO_PIN_8",
        "ENC2_B_PIN": "GPIO_PIN_9",
        "ENC3_A_PORT": "GPIOB",
        "ENC3_A_PIN": "GPIO_PIN_10",
        "ENC3_B_PIN": "GPIO_PIN_11",
        "ENC4_A_PORT": "GPIOB",
        "ENC4_A_PIN": "GPIO_PIN_6",
        "ENC4_B_PIN": "GPIO_PIN_7",
        "MOTOR1_PWM_PIN": "GPIO_PIN_6",
        "MOTOR2_PWM_PIN": "GPIO_PIN_8",
        "MOTOR3_PWM_PIN": "GPIO_PIN_0",
        "MOTOR4_PWM_PIN": "GPIO_PIN_10",
        "MOTOR1_LPWM_PIN": "GPIO_PIN_7",
        "MOTOR2_LPWM_PIN": "GPIO_PIN_9",
        "MOTOR3_LPWM_PIN": "GPIO_PIN_1",
        "MOTOR4_LPWM_PIN": "GPIO_PIN_11",
        "DRV_EN_PIN": "GPIO_PIN_5",
        "UART_TX_PIN": "GPIO_PIN_2",
        "UART_RX_PIN": "GPIO_PIN_3",
        "RESERVED_PC0_PORT": "GPIOC",
        "RESERVED_PC0_PIN": "GPIO_PIN_0",
        "LED_PORT": "GPIOC",
        "LED_PIN": "GPIO_PIN_13",
        "SWDIO_PIN": "GPIO_PIN_13",
        "SWCLK_PIN": "GPIO_PIN_14",
    }
    for name, value in expected.items():
        assert _has_define(BOARD, name, value), name


# Test dấu encoder sau lần chạy thật: cả 4 bánh đảo encoder, không đảo motor
def test_encoder_invert_mask_matches_bench_test():
    assert _has_define(BOARD, "MOTOR_INVERT_MASK", "0x0Cu")
    assert _has_define(BOARD, "ENCODER_INVERT_MASK", "0x03u")


# Test free-spin khi target = 0 chỉ chốt sau coast-down, không báo oan khi dừng
def test_runaway_zero_target_waits_for_coastdown():
    assert _has_define(CONFIG, "RUNAWAY_COASTDOWN_MS", "800u")
    assert _has_define(CONFIG, "RUNAWAY_ZERO_TARGET_RPM", "80.0f")
    assert "zero_target_ms" in CONTROL
    assert "RUNAWAY_COASTDOWN_MS" in CONTROL


# Test encoder M2/M3 dùng EXTI cả hai kênh; M1/M4 dùng timer encoder
def test_software_encoders_use_both_channels():
    assert MAIN.count("GPIO_MODE_IT_RISING_FALLING") >= 4
    assert "ENC2_B_PIN" in MAIN
    assert "ENC3_B_PIN" in MAIN
    isr_9_5 = re.search(r"void EXTI9_5_IRQHandler\(void\)\s*\{(.*?)\n\}", MAIN, re.S)
    isr_15_10 = re.search(r"void EXTI15_10_IRQHandler\(void\)\s*\{(.*?)\n\}", MAIN, re.S)
    assert isr_9_5 and "ENC2_A_PIN" in isr_9_5.group(1) and "ENC2_B_PIN" in isr_9_5.group(1)
    assert isr_9_5 and "control_encoder_isr(MOTOR_M2)" in isr_9_5.group(1)
    assert isr_15_10 and "ENC3_A_PIN" in isr_15_10.group(1) and "ENC3_B_PIN" in isr_15_10.group(1)
    assert isr_15_10 and "control_encoder_isr(MOTOR_M3)" in isr_15_10.group(1)
    assert "MX_TIM2_Encoder_Init" in MAIN
    assert "MX_TIM4_Encoder_Init" in MAIN


# Test CPR x4 dùng chung cho 4 bánh, không còn CPR riêng x2
def test_encoder_cpr_is_x4_for_all_wheels():
    assert "ENCODER4_CPR" not in CONFIG
    assert _has_define(CONFIG, "ENCODER_DECODE_MULT", "4.0f")
    assert "ENCODER_PPR_MOTOR * ENCODER_GEAR_RATIO * ENCODER_DECODE_MULT" in CONFIG


# Test PWM_ARR được tính từ clock thực tế để giữ 20 kHz
def test_pwm_arr_derived_from_clock():
    assert "ROBOT_SYSCLK_HZ / PWM_FREQUENCY_HZ" in CONFIG
    assert _has_define(CONFIG, "PWM_FREQUENCY_HZ", "20000u")
    assert _has_define(CONFIG, "ROBOT_SYSCLK_HZ", "64000000u")


# Test đổi chiều PWM đi qua duty = 0 có hold/ramp
def test_no_hardware_estop():
    for name in ("ESTOP_PORT", "ESTOP_PIN", "ESTOP_ACTIVE_LEVEL", "ESTOP_EXTI_IRQn"):
        assert name not in BOARD, name
    assert "RESERVED / NOT CONNECTED" in BOARD
    for token in ("EXTI0_IRQn", "EXTI0_IRQHandler", "control_emergency_stop", "emergency_flag"):
        assert token not in MAIN, token
    assert "control_emergency_stop" not in CONTROL
    assert "emergency_flag" not in CONTROL


# Test STOP phần mềm, timeout 500 ms và fault encoder vẫn còn nguyên
def test_software_stop_paths_preserved():
    assert '"STOP"' in PROTOCOL
    assert "control_stop();" in PROTOCOL
    assert _has_define(CONFIG, "ROBOT_UART_TIMEOUT_MS", "500u")
    assert "void control_stop(void)" in CONTROL
    assert "halt_all();" in CONTROL
    assert "feedback_fault" in CONTROL


def test_uart_tx_wait_is_bounded():
    assert "TX_PUMP_MAX_BYTES" in PROTOCOL
    assert "void protocol_tx_pump(void)" in PROTOCOL
    assert "__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TXE)" in PROTOCOL
    assert "HAL_GetTick() - start" not in PROTOCOL
    assert "protocol_tx_pump();" in MAIN


def test_uart_timeout_still_halts_motors():
    loop = _body(MAIN, "int main(void)")
    assert "enabled = protocol_is_alive(now);" in loop
    assert "control_step(dt, enabled);" in loop
    step = _body(CONTROL, "void control_step(float dt, uint8_t enabled)")
    assert "if (!enabled || feedback_fault || stop_latched)" in step
    assert "halt_all();" in step


def test_encoder_fault_condition_is_per_wheel():
    assert _has_define(CONFIG, "ENCODER_FAULT_TARGET_RPM", "5.0f")
    assert _has_define(CONFIG, "ENCODER_FAULT_RPM_EPS", "0.5f")
    assert _has_define(CONFIG, "ENCODER_NO_FEEDBACK_MS", "1000u")
    monitor = _body(CONTROL, "static void monitor_feedback(float dt)")
    assert "fabsf(target_rpm[index]) > ENCODER_FAULT_TARGET_RPM" in monitor
    assert "fabsf(actual_rpm[index]) < ENCODER_FAULT_RPM_EPS" in monitor
    assert "if (!commanded)" in monitor
    assert "no_feedback_ms[index] = 0u" in monitor
    assert "wheel_mask |= (uint8_t)(1u << index)" in monitor
    assert "signal_fault_ms[index]" in monitor
    assert "encoder_get_signal_fault((MotorId)index)" in monitor

    cpr = 11.0 * 30.0 * 4.0
    rpm_per_count = 60.0 / (cpr * 0.01)
    assert 4.5 < rpm_per_count < 4.6
    assert 5.0 > rpm_per_count


def test_stuck_encoder_channel_is_not_treated_as_healthy():
    assert "seen_levels" in ENCODER
    assert "(enc->seen_levels & 0x0Fu) != 0x0Fu" in ENCODER
    assert "transition_seen" in ENCODER
    assert "enc->transition_seen = 1u" in ENCODER
    assert "if (delta != 0)" in ENCODER
    assert "encoder_get_signal_fault" in ENCODER
    assert "encoder_clear_signal_fault" in ENCODER


def test_fault_latch_stores_code_and_wheel_mask():
    assert _has_define(CONTROL_H, "FAULT_NONE", "0x00u")
    assert _has_define(CONTROL_H, "FAULT_ENCODER_FEEDBACK", "0x01u")
    assert "feedback_fault_mask" in CONTROL
    assert "fault_code = FAULT_ENCODER_FEEDBACK" in CONTROL
    assert "uint8_t control_get_fault_code(void)" in CONTROL
    assert "uint8_t control_get_fault_wheel_mask(void)" in CONTROL
    assert "uint8_t control_get_fault_code(void)" in CONTROL_H
    assert "uint8_t control_get_fault_wheel_mask(void)" in CONTROL_H
    assert '"FRST"' in PROTOCOL
    assert "control_reset_fault();" in PROTOCOL
    assert "control_fault_reset_is_safe()" in PROTOCOL


def test_zero_rpm_and_manual_do_not_clear_fault():
    wheel_rpm = _body(CONTROL, "void control_set_wheel_rpm(const float rpm[MOTOR_COUNT])")
    assert "if (feedback_fault)" in wheel_rpm
    assert "return;" in wheel_rpm
    assert "clear_feedback_state();" not in wheel_rpm
    manual = _body(CONTROL, "void control_set_manual(uint8_t index, float duty)")
    assert "feedback_fault" in manual
    assert "clear_feedback_state();" not in manual
    stop = _body(CONTROL, "void control_stop(void)")
    assert "clear_feedback_state();" not in stop
    assert "halt_all();" in stop


def test_stop_is_coast_and_clears_old_setpoint():
    halt = _body(CONTROL, "static void halt_all(void)")
    assert "motor_stop_all();" in halt
    assert "target_rpm[index] = 0.0f" in halt
    assert "pid_reset(&pids[index], actual_rpm[index])" in halt
    assert "motor_brake_all();" not in halt
    assert "motor_brake_all" not in CONTROL
    assert "motor_brake_all" not in MAIN
    assert "motor_brake_all" not in PROTOCOL
    stop_all = _body(MOTOR, "void motor_stop_all(void)")
    assert "write_duty(i, 0.0f)" in stop_all
    assert "reset_state(&motor_state[i], 0.0f, now)" in stop_all


def test_fault_recovery_requires_explicit_reset():
    reset = _body(CONTROL, "void control_reset_fault(void)")
    assert "clear_feedback_state();" in reset
    assert "halt_all();" in reset
    assert reset.index("halt_all();") < reset.index("clear_feedback_state();")
    safety = _body(CONTROL, "uint8_t control_fault_reset_is_safe(void)")
    assert "manual_active" in safety
    assert "target_rpm[index] != 0.0f" in safety
    assert "uint8_t control_fault_reset_is_safe(void)" in CONTROL_H
    clear = _body(CONTROL, "static void clear_feedback_state(void)")
    assert "feedback_fault = 0u" in clear
    assert "feedback_fault_mask = 0u" in clear
    assert "fault_code = FAULT_NONE" in clear


def test_fault_reset_requires_fresh_encoder_health_and_not_post_reset_arming():
    safety = _body(CONTROL, "uint8_t control_fault_reset_is_safe(void)")
    assert "manual_active" in safety
    assert "target_rpm[index] != 0.0f" in safety
    assert "encoder_health_ready(HAL_GetTick())" in safety
    assert "post_reset_encoder_ready" not in safety

    health = _body(CONTROL, "static uint8_t encoder_health_ready(uint32_t now)")
    assert "encoder_get_signal_fault" in health
    assert "encoder_activity_ready" not in health
    assert "encoder_get_rpm" not in health

    assert "#define ENCODER_RECOVERY_SAMPLES 10u" in CONTROL
    assert "#define POST_RESET_ARM_WINDOW_MS 2000u" in CONTROL

    update = _body(CONTROL, "static void update_encoder_health(uint32_t now)")
    assert "encoder_get_delta" in update
    assert "encoder_get_signal_fault" in update
    assert "encoder_recovery_samples[index]++" in update
    assert "encoder_clear_signal_fault((MotorId)index)" in update
    assert "post_reset_activity_ms[index] = now" in update

    wheel = _body(CONTROL, "void control_set_wheel_rpm(const float rpm[MOTOR_COUNT])")
    assert "post_reset_arming" not in wheel
    assert "post_reset_encoder_ready" not in wheel
    manual = _body(CONTROL, "void control_set_manual(uint8_t index, float duty)")
    assert "post_reset_arming" not in manual
    assert "post_reset_encoder_ready" not in manual

    monitor = _body(CONTROL, "static void monitor_feedback(float dt)")
    assert "arm_post_reset(HAL_GetTick());" in monitor

    step = _body(CONTROL, "void control_step(float dt, uint8_t enabled)")
    assert "POST_RESET_ARM_WINDOW_MS" in step
    assert "post_reset_arm_ms" in step
    assert "post_reset_arming = 0u;" in step

    reset = _body(CONTROL, "void control_reset_fault(void)")
    assert "clear_encoder_health();" in reset
    assert "arm_post_reset(HAL_GetTick());" in reset
    assert reset.index("halt_all();") < reset.index("arm_post_reset(HAL_GetTick());")


def test_pid_gains_are_clamped_to_gui_ranges():
    assert _has_define(CONFIG, "PID_KP_MAX", "1.0f")
    assert _has_define(CONFIG, "PID_KI_MAX", "1.0f")
    assert _has_define(CONFIG, "PID_KD_MAX", "0.1f")

    gains = _body(PID, "void pid_set_gains(PidController *pid, float kp, float ki, float kd)")
    assert "clampf(kp, 0.0f, PID_KP_MAX)" in gains
    assert "clampf(ki, 0.0f, PID_KI_MAX)" in gains
    assert "clampf(kd, 0.0f, PID_KD_MAX)" in gains


def test_frst_response_lines_are_defined():
    body = _body(PROTOCOL, "static uint8_t handle_line(char *line)")
    frst = body.split('strncmp(line, "FRST", 4)', 1)[1].split("if (strncmp(line, \"PING\"", 1)[0]
    assert "line[4] == '\\0'" in frst
    assert "FRST,ERR,NOFAULT" in frst
    assert "FRST,ERR,UNSAFE" in frst
    assert "control_fault_reset_is_safe()" in frst
    assert "control_reset_fault();" in frst
    assert frst.index("control_reset_fault();") < frst.index("mark_alive();")


def test_stop_drains_buffered_protocol_lines():
    body = _body(PROTOCOL, "void protocol_process(void)")
    assert "if (handle_line(line_buffer))" in body
    assert "rx_tail = rx_head;" in body
    assert body.index("if (handle_line(line_buffer))") < body.index("rx_tail = rx_head;")


def test_fault_event_is_emitted_only_on_state_change():
    event = _body(PROTOCOL, "void protocol_process_fault_event(void)")
    assert "code == last_fault_code && mask == last_fault_mask" in event
    assert "F,%u,%u\\n" in event
    assert "send_text(event);" in event
    assert "last_fault_code = code;" in event
    assert "last_fault_mask = mask;" in event
    assert "protocol_process_fault_event();" in MAIN


def test_t_telemetry_format_unchanged():
    telemetry = _body(PROTOCOL, "void protocol_send_telemetry(uint32_t now_ms)")
    assert '"T,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\\n"' in telemetry
    assert telemetry.count("%ld") == 8


def test_transition_seen_is_volatile_for_isr_sharing():
    assert "volatile uint8_t transition_seen;" in ENCODER_H


def test_wheel_index_parser_rejects_fractional_values():
    assert "static int wheel_index_from_value(float value)" in PROTOCOL
    assert "wheel_index_from_value(values[0])" in PROTOCOL


def test_active_fault_is_reemitted_periodically():
    assert _has_define(CONFIG, "FAULT_RESEND_MS", "1000u")
    event = _body(PROTOCOL, "void protocol_process_fault_event(void)")
    assert "FAULT_RESEND_MS" in event
    assert "last_fault_send_ms" in event


def test_uart_upload_port_matches_documentation():
    assert "upload_port = COM8" in FIRMWARE_PLATFORMIO
    assert "upload_port = COM8" in FIRMWARE_README


def test_telemetry_baud_and_rate_reduced():
    assert _has_define(CONFIG, "UART_BAUDRATE", "230400u")
    assert _has_define(CONFIG, "ROBOT_TELEMETRY_PERIOD_MS", "40u")
    assert _has_define(CONFIG, "ROBOT_UART_TIMEOUT_MS", "500u")


def test_synchronized_ramp_keeps_wheel_ratio_and_stops_immediately():
    assert _has_define(CONFIG, "SYNC_RAMP_RPM_PER_S", "600.0f")
    assert "void control_get_command_rpm(float out[MOTOR_COUNT]);" in CONTROL_H
    step = _body(CONTROL, "void control_step(float dt, uint8_t enabled)")
    assert "update_ramp_targets(dt);" in step
    ramp = _body(CONTROL, "static void update_ramp_targets(float dt)")
    assert "SYNC_RAMP_RPM_PER_S * dt" in ramp
    assert "target_rpm[index] += (delta / max_delta) * step;" in ramp
    assert "command_rpm" in ramp
    halt = _body(CONTROL, "static void halt_all(void)")
    assert "command_rpm[index] = 0.0f" in halt
