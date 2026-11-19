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
FIRMWARE_PLATFORMIO = (ROOT / "firmware/platformio.ini").read_text()
FIRMWARE_README = (ROOT / "firmware/README.md").read_text()
LINK = (ROOT / "host/robot_host/link.py").read_text()
TCP_LINK = (ROOT / "host/robot_host/tcp_link.py").read_text()
SERIAL_LINK = (ROOT / "host/robot_host/serial_link.py").read_text()
ESP = (ROOT / "esp8266/src/main.cpp").read_text()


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
        "ENC2_A_PIN": "GPIO_PIN_10",
        "ENC2_B_PIN": "GPIO_PIN_11",
        "ENC3_A_PORT": "GPIOB",
        "ENC3_A_PIN": "GPIO_PIN_6",
        "ENC3_B_PIN": "GPIO_PIN_7",
        "ENC4_A_PORT": "GPIOB",
        "ENC4_A_PIN": "GPIO_PIN_8",
        "ENC4_B_PIN": "GPIO_PIN_9",
        "MOTOR1_PWM_PIN": "GPIO_PIN_8",
        "MOTOR2_PWM_PIN": "GPIO_PIN_9",
        "MOTOR3_PWM_PIN": "GPIO_PIN_10",
        "MOTOR4_PWM_PIN": "GPIO_PIN_11",
        "MOTOR1_LPWM_PIN": "GPIO_PIN_6",
        "MOTOR2_LPWM_PIN": "GPIO_PIN_7",
        "MOTOR3_LPWM_PIN": "GPIO_PIN_0",
        "MOTOR4_LPWM_PIN": "GPIO_PIN_1",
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


# Test cả hai kênh encoder M2/M4 đều được cấu hình EXTI và xử lý trong ISR
def test_software_encoders_use_both_channels():
    assert MAIN.count("GPIO_MODE_IT_RISING_FALLING") >= 4
    assert "ENC2_B_PIN" in MAIN
    assert "ENC4_B_PIN" in MAIN
    isr_9_5 = re.search(r"void EXTI9_5_IRQHandler\(void\)\s*\{(.*?)\n\}", MAIN, re.S)
    isr_15_10 = re.search(r"void EXTI15_10_IRQHandler\(void\)\s*\{(.*?)\n\}", MAIN, re.S)
    assert isr_9_5 and "ENC4_A_PIN" in isr_9_5.group(1) and "ENC4_B_PIN" in isr_9_5.group(1)
    assert isr_15_10 and "ENC2_A_PIN" in isr_15_10.group(1) and "ENC2_B_PIN" in isr_15_10.group(1)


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
def test_motor_reversal_guard():
    assert "state->reversing" in MOTOR
    assert "write_duty(index, 0.0f)" in MOTOR
    assert _has_define(CONFIG, "MOTOR_REVERSE_HOLD_MS", "5u")
    assert _has_define(CONFIG, "MOTOR_SLEW_RATE_PER_SEC", "40.0f")


# Test ESP bridge giữ nguyên swap UART và cổng
def test_esp_bridge_unchanged():
    assert "Serial.swap()" in ESP
    assert _has_define(ESP, "STM32_RX_PIN", "13")
    assert _has_define(ESP, "STM32_TX_PIN", "15")
    assert _has_define(ESP, "TCP_PORT", "8080")
    assert _has_define(ESP, "DISCOVERY_PORT", "8266")


# Test robot KHÔNG có E-STOP phần cứng: PC0 chỉ dự phòng, không có EXTI0/ISR/boot check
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


def test_timeout_and_reconnect_do_not_replay_old_target():
    assert "protocol_is_alive(now)" in MAIN
    assert "control_step(dt, enabled)" in MAIN
    alive = _body(PROTOCOL, "uint8_t protocol_is_alive(uint32_t now_ms)")
    assert "ROBOT_UART_TIMEOUT_MS" in alive
    peek = LINK.split("def _peek_command(self):", 1)[1].split("def _command_line", 1)[0]
    assert peek.index("self._pending_stop") < peek.index("self._mode == \"rpm\"")
    assert "self.stop()" in TCP_LINK
    assert "self.stop()" in SERIAL_LINK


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


def test_fault_reset_requires_fresh_encoder_health_and_post_reset_arming():
    safety = _body(CONTROL, "uint8_t control_fault_reset_is_safe(void)")
    assert "manual_active" in safety
    assert "target_rpm[index] != 0.0f" in safety
    assert "encoder_health_ready(HAL_GetTick())" in safety
    assert "post_reset_encoder_ready(HAL_GetTick())" in safety

    health = _body(CONTROL, "static uint8_t encoder_health_ready(uint32_t now)")
    assert "encoder_get_signal_fault" in health
    assert "encoder_activity_ready" in health
    assert "encoder_get_rpm" not in health

    assert "#define ENCODER_RECOVERY_SAMPLES 10u" in CONTROL

    update = _body(CONTROL, "static void update_encoder_health(uint32_t now)")
    assert "encoder_get_delta" in update
    assert "encoder_get_signal_fault" in update
    assert "encoder_recovery_samples[index]++" in update
    assert "encoder_clear_signal_fault((MotorId)index)" in update
    assert "post_reset_activity_ms[index] = now" in update

    wheel = _body(CONTROL, "void control_set_wheel_rpm(const float rpm[MOTOR_COUNT])")
    assert "post_reset_arming &&" in wheel
    assert "encoder_health_ready(HAL_GetTick())" in wheel
    assert "post_reset_encoder_ready(HAL_GetTick())" in wheel
    manual = _body(CONTROL, "void control_set_manual(uint8_t index, float duty)")
    assert "post_reset_arming &&" in manual
    assert "encoder_health_ready(HAL_GetTick())" in manual
    assert "post_reset_encoder_ready(HAL_GetTick())" in manual

    reset = _body(CONTROL, "void control_reset_fault(void)")
    assert "clear_encoder_health();" in reset
    assert "post_reset_arming = 1u;" in reset
    assert reset.index("halt_all();") < reset.index("post_reset_arming = 1u;")


def test_frst_response_lines_are_defined():
    body = _body(PROTOCOL, "static void handle_line(char *line)")
    frst = body.split('strncmp(line, "FRST", 4)', 1)[1].split("if (strncmp(line, \"PING\"", 1)[0]
    assert "line[4] == '\\0'" in frst
    assert "FRST,ERR,NOFAULT" in frst
    assert "FRST,ERR,UNSAFE" in frst
    assert "control_fault_reset_is_safe()" in frst
    assert "control_reset_fault();" in frst
    assert frst.index("control_reset_fault();") < frst.index("mark_alive();")


def test_fault_event_is_emitted_only_on_state_change():
    event = _body(PROTOCOL, "void protocol_process_fault_event(void)")
    assert "code == last_fault_code && mask == last_fault_mask" in event
    assert "F,%u,%u\\n" in event
    assert "send_text(event);" in event
    assert "last_fault_code = code;" in event
    assert "last_fault_mask = mask;" in event
    assert "protocol_process_fault_event();" in MAIN


def test_esp_forwards_f_lines_without_double_newline():
    assert "uart_line[0] == 'T'" in ESP
    assert "uart_line[0] == 'V'" in ESP
    assert "uart_line[0] == 'F'" in ESP
    assert "tcp_queue_frame(uart_line, uart_line_len, true)" in ESP
    assert "client.println(uart_line)" not in ESP

    queue_frame = _body(
        ESP,
        "static void tcp_queue_frame(const char *line, size_t len, bool count_frame)",
    )
    assert "tcp_enqueue(line, len, count_frame)" in queue_frame
    assert "client.println(line)" not in queue_frame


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


def test_esp_allowlist_forwards_pong():
    assert '"PONG"' in ESP
    assert 'memcmp(uart_line, "PONG", 4)' in ESP


def test_esp_log_queue_drains_all_buffered_lines():
    flush = _body(ESP, "static void tcp_flush_pending(void)")
    assert "while (client && client.connected() && tcp_tx_count > 0u)" in flush


def test_esp_logs_use_same_writer_as_telemetry():
    log = _body(ESP, "static void logf(const char *fmt, ...)")
    assert "tcp_queue_log(line)" in log
    assert "TCP_TX_QUEUE_LINES" in ESP
    assert "static void tcp_queue_frame(const char *line, size_t len, bool count_frame)" in ESP
    assert "tcp_write_attempted" not in ESP


def test_esp_updates_mdns_in_main_loop():
    loop = _body(ESP, "void loop()")
    assert "MDNS.update();" in loop


def test_esp_has_single_wifi_reconnect_owner():
    assert "WiFi.setAutoReconnect(false);" in ESP
    wifi = _body(ESP, "static void handle_wifi(uint32_t now)")
    assert "tcp_drop_client();" in wifi
