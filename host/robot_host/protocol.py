"""Giao thức UART dạng text, newline-terminated.

Host -> STM32:
    V,<vx>,<vy>,<omega>          vận tốc thân (m/s, m/s, rad/s)
    R,<rpm1>,<rpm2>,<rpm3>,<rpm4>
    STOP
    FRST                         xóa fault latch sau khi đã STOP
    PING
    P,<1..4>,<kp>,<ki>,<kd>      chỉnh PID online
    D,<1..4>,<deadzone>          chỉnh bù dead-zone online (0..0.5)

STM32 -> Host (25 Hz):
    T,<t_ms>,<rpm_act_x10 x4>,<rpm_set_x10 x4>

STM32 -> Host (sự kiện, chỉ khi trạng thái đổi):
    F,<code>,<mask>
    FRST,ERR,NOFAULT
    FRST,ERR,UNSAFE

Telemetry gửi RPM nhân 10 dưới dạng số nguyên để tránh printf float trên MCU.
"""


class Telemetry(object):
    """Telemetry từ STM32:
    - t_ms: timestamp (ms)
    - rpm_actual: RPM thực tế 4 bánh
    - rpm_setpoint: RPM đặt 4 bánh"""
    def __init__(self, t_ms, rpm_actual, rpm_setpoint):
        self.t_ms = int(t_ms)
        self.rpm_actual = list(rpm_actual)
        self.rpm_setpoint = list(rpm_setpoint)

    def __repr__(self):
        return "Telemetry(t=%d, act=%s, sp=%s)" % (self.t_ms, self.rpm_actual, self.rpm_setpoint)


class FaultEvent(object):
    def __init__(self, code, mask):
        self.code = int(code)
        self.mask = int(mask)

    def __repr__(self):
        return "FaultEvent(code=%d, mask=%d)" % (self.code, self.mask)


class OverflowEvent(object):
    def __init__(self, rx_dropped, line_overflow):
        self.rx_dropped = int(rx_dropped)
        self.line_overflow = int(line_overflow)

    def __repr__(self):
        return "OverflowEvent(rx_dropped=%d, line_overflow=%d)" % (
            self.rx_dropped,
            self.line_overflow,
        )


class ResetFaultResponse(object):
    def __init__(self, ok, reason=""):
        self.ok = bool(ok)
        self.reason = str(reason)

    def __repr__(self):
        return "ResetFaultResponse(ok=%s, reason=%s)" % (self.ok, self.reason)


def format_velocity(vx, vy, omega):
    """Gửi lệnh vận tốc thân (m/s, m/s, rad/s)"""
    return "V,%.4f,%.4f,%.4f\n" % (float(vx), float(vy), float(omega))


def format_rpm(rpms):
    """Gửi lệnh RPM trực tiếp cho 4 bánh"""
    if len(rpms) != 4:
        raise ValueError("format_rpm cần đúng 4 giá trị")
    return "R,%.2f,%.2f,%.2f,%.2f\n" % tuple(float(r) for r in rpms)


def format_stop():
    """Gửi lệnh STOP: đặt setpoint 0, reset PID, PWM về 0"""
    return "STOP\n"


def format_reset_fault():
    """Gửi lệnh FRST: xóa fault latch, không kích hoạt động cơ"""
    return "FRST\n"


def format_ping():
    """Gửi lệnh PING: kiểm tra kết nối, STM32 trả PONG"""
    return "PING\n"


def format_pid(index, kp, ki, kd):
    """Gửi lệnh chỉnh PID online: P,<index>,<kp>,<ki>,<kd>"""
    return "P,%d,%.6f,%.6f,%.6f\n" % (int(index), float(kp), float(ki), float(kd))


def format_deadzone(index, deadzone):
    """Gửi lệnh chỉnh dead-zone online: D,<index>,<deadzone>"""
    return "D,%d,%.4f\n" % (int(index), float(deadzone))


def format_manual(index, duty):
    """Gửi lệnh PWM thủ công: M,<index>,<duty>"""
    return "M,%d,%.4f\n" % (int(index), float(duty))


def parse_telemetry(line):
    """Parse telemetry từ STM32:
    - Format: T,<t_ms>,<rpm_act x4>,<rpm_set x4>
    - RPM nhân 10 → chia 10 để trả về float
    - Trả về Telemetry object hoặc None nếu lỗi"""
    if line is None:
        return None
    line = line.strip()
    if not line:
        return None
    parts = line.split(",")
    if len(parts) != 10 or parts[0] != "T":
        return None
    try:
        t_ms = int(parts[1])
        values = [int(p) / 10.0 for p in parts[2:]]
    except (ValueError, OverflowError):
        return None
    return Telemetry(t_ms, values[0:4], values[4:8])


def parse_fault_event(line):
    """Parse dòng sự kiện fault: F,<code>,<mask>."""
    if line is None:
        return None
    line = line.strip()
    if not line.startswith("F,"):
        return None
    parts = line.split(",")
    if len(parts) != 3:
        return None
    try:
        code = int(parts[1])
        mask = int(parts[2])
    except ValueError:
        return None
    if code < 0 or mask < 0 or mask > 15:
        return None
    return FaultEvent(code, mask)


def parse_overflow_event(line):
    """Parse dòng sự kiện tràn RX/line: O,<rx_dropped>,<line_overflow>."""
    if line is None:
        return None
    line = line.strip()
    if not line.startswith("O,"):
        return None
    parts = line.split(",")
    if len(parts) != 3:
        return None
    try:
        rx_dropped = int(parts[1])
        line_overflow = int(parts[2])
    except ValueError:
        return None
    if rx_dropped < 0 or line_overflow < 0:
        return None
    return OverflowEvent(rx_dropped, line_overflow)


def parse_reset_response(line):
    """Parse phản hồi FRST: F,0,0 hoặc FRST,ERR,<reason>."""
    if line is None:
        return None
    line = line.strip()
    if line == "F,0,0":
        return ResetFaultResponse(True, "")
    if line.startswith("FRST,ERR,"):
        reason = line[len("FRST,ERR,"):]
        if reason in ("NOFAULT", "UNSAFE"):
            return ResetFaultResponse(False, reason)
    return None
