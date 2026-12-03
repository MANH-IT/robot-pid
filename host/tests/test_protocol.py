from robot_host.protocol import (
    format_deadzone,
    format_pid,
    format_reset_fault,
    format_rpm,
    format_stop,
    format_velocity,
    parse_fault_event,
    parse_overflow_event,
    parse_reset_response,
    parse_telemetry,
)


# Test format_velocity: gửi lệnh vận tốc thân
def test_velocity_format():
    assert format_velocity(0.5, -0.25, 1.2) == "V,0.5000,-0.2500,1.2000\n"


# Test format_rpm: gửi lệnh RPM trực tiếp
def test_rpm_format():
    assert format_rpm([1, 2, 3.5, -4]) == "R,1.00,2.00,3.50,-4.00\n"


# Test format_stop và format_pid: gửi lệnh STOP và chỉnh PID
def test_stop_and_pid_format():
    assert format_stop() == "STOP\n"
    assert format_reset_fault() == "FRST\n"
    assert format_pid(1, 0.0035, 0.015, 0.00015) == "P,1,0.003500,0.015000,0.000150\n"
    assert format_deadzone(2, 0.08) == "D,2,0.0800\n"


# Test parse_telemetry: parse telemetry từ STM32
def test_parse_telemetry():
    telemetry = parse_telemetry("T,12345,10,-20,0,333,-1,2,-3,4\n")
    assert telemetry is not None
    assert telemetry.t_ms == 12345
    assert telemetry.rpm_actual == [1.0, -2.0, 0.0, 33.3]
    assert telemetry.rpm_setpoint == [-0.1, 0.2, -0.3, 0.4]


# Test parse_telemetry: reject bad lines
def test_parse_telemetry_rejects_bad_lines():
    assert parse_telemetry("") is None
    assert parse_telemetry("V,1,2,3") is None
    assert parse_telemetry("T,1,2,3") is None
    assert parse_telemetry("T,x,1,2,3,4,5,6,7,8") is None


# Test parse_telemetry: chấp nhận CRLF/khoảng trắng thừa
def test_parse_telemetry_strips_whitespace():
    telemetry = parse_telemetry(" T,100,0,0,0,0,0,0,0,0\r\n")
    assert telemetry is not None
    assert telemetry.t_ms == 100
    assert telemetry.rpm_actual == [0.0, 0.0, 0.0, 0.0]


# Test parse_telemetry: giá trị âm và số thực bị từ chối
def test_parse_telemetry_rejects_non_integer():
    assert parse_telemetry("T,1,1.5,0,0,0,0,0,0,0") is None


def test_parse_telemetry_rejects_float_overflow():
    huge = "9" * 400
    assert parse_telemetry("T,1,%s,0,0,0,0,0,0,0" % huge) is None


def test_parse_fault_event_accepts_all_wheel_masks():
    for mask in (1, 2, 4, 8, 15):
        event = parse_fault_event("F,1,%d\n" % mask)
        assert event is not None
        assert event.code == 1
        assert event.mask == mask
    cleared = parse_fault_event(" F,0,0\r\n")
    assert cleared is not None
    assert cleared.code == 0 and cleared.mask == 0


def test_parse_fault_event_rejects_unknown_lines():
    assert parse_fault_event("FRST,ERR,NOFAULT") is None
    assert parse_fault_event("F,1") is None
    assert parse_fault_event("F,x,1") is None
    assert parse_fault_event("F,1,16") is None
    assert parse_fault_event("T,1,0,0,0,0,0,0,0,0") is None


def test_parse_reset_response_accepts_success_and_errors():
    ok = parse_reset_response("F,0,0\n")
    assert ok is not None and ok.ok is True and ok.reason == ""
    for reason in ("NOFAULT", "UNSAFE"):
        response = parse_reset_response("FRST,ERR,%s\n" % reason)
        assert response is not None
        assert response.ok is False and response.reason == reason


def test_parse_reset_response_ignores_other_lines():
    assert parse_reset_response("F,1,3") is None
    assert parse_reset_response("FRST,ERR,UNKNOWN") is None
    assert parse_reset_response("PONG") is None
    assert parse_telemetry("F,1,3") is None


def test_parse_overflow_event_accepts_counters():
    event = parse_overflow_event("O,12,3\n")

    assert event is not None
    assert event.rx_dropped == 12
    assert event.line_overflow == 3


def test_parse_overflow_event_rejects_bad_lines():
    assert parse_overflow_event("O,1") is None
    assert parse_overflow_event("O,x,1") is None
    assert parse_overflow_event("O,-1,0") is None
    assert parse_overflow_event("F,1,3") is None
