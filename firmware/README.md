# Firmware STM32F103C8T6

## Build và nạp

```bash
pio run
pio run -t upload
```

USART2 (PA2/PA3) nối tới USB-UART, **không** qua USB của Blue Pill — nên
không dùng `pio device monitor` để xem telemetry; dùng `python3 host/main.py --port ...`
tới USB-UART đang nối PA2/PA3.

Nếu chưa có PlatformIO:

```bash
pip install platformio
```

Board: `bluepill_f103c8`, framework `stm32cube`, clock mặc định 64 MHz từ HSI nội (HSI/2 × PLL16).
Nếu HSE 8 MHz trên board đã được xác nhận, build 72 MHz bằng:

```bash
PLATFORMIO_BUILD_FLAGS="-D USE_HAL_DRIVER -D STM32F103xB -I include -DROBOT_SYSCLK_HZ=72000000u" pio run -d firmware
```

`PWM_TIM_ARR` tự đổi (3199 → 3599) để giữ PWM 20 kHz. Upload mặc định dùng ROM UART Bootloader (`env:bluepill_uart`, USART1/PA9-PA10) như `default_envs` trong `firmware/platformio.ini`; muốn dùng ST-Link phải chọn rõ `-e bluepill_f103c8` hoặc `-e bluepill_stlink_reset`.

### Nạp qua ROM UART Bootloader (USB-TTL 3,3 V, chọn cổng thực tế)

STM32F103C8T6 thuộc họ Medium-density value line. Theo AN2606, ROM Bootloader
của STM32F10xxx chỉ hỗ trợ **USART1**, không hỗ trợ USART2; vì vậy không nạp qua
`PA2/PA3` dù firmware dùng USART2 làm telemetry. USB-TTL phải nối TX→`PA10`
(USART1_RX), RX→`PA9` (USART1_TX), GND chung, mức logic 3,3 V.

```bash
pio run -d firmware -e bluepill_uart -t upload --upload-port COMx
```

Từ thư mục `firmware`: `pio run -e bluepill_uart -t upload --upload-port COMx`.
Env `bluepill_uart` dùng `upload_protocol = serial`, `upload_speed = 115200` và
không khóa `upload_port`; thay `COMx` bằng cổng USB-TTL thực tế. **115200 chỉ là
baud của bootloader qua USART1 (PA9/PA10) khi nạp firmware**; telemetry/lệnh
điều khiển trên USART2 luôn là 230400 8N1 (`UART_BAUDRATE`). PlatformIO
ststm32 gọi `tool-stm32flash` với cờ tương đương:

```bash
stm32flash -g 0x08000000 -b 115200 -w .pio/build/bluepill_uart/firmware.bin COMx
```

Chuẩn bị: BOOT0=1, BOOT1/PB2=0, nhấn RESET, sau đó nạp. Xong gạt BOOT0=0 rồi
reset lại. Env `bluepill_serial` (`upload_port = COM8`) vẫn giữ nguyên để dùng dự phòng.

> **Cảnh báo:** PA9/PA10 (USART1 bootloader) dùng chung với LPWM M2 (FR) và RPWM M4 (RR).
> Phải ngắt 12 V động cơ và rút dây LPWM M2/RPWM M4 khỏi driver trước khi nạp, tránh bánh quay.

Nếu OpenOCD báo `init mode failed` dù driver OK, thử nối ST-Link `RST → R` và nạp
kiểu connect-under-reset:

```bash
pio run -e bluepill_stlink_reset -t upload
```

## Cấu trúc thư mục

| File | Nhiệm vụ |
|---|---|
| `src/main.c` | Clock, GPIO, TIM1/TIM3 PWM, TIM2/TIM4 encoder, EXTI A/B cho M2/M4, USART2, vòng lặp 10 ms, DRV_EN |
| `src/encoder.c` | API dùng chung: TIM2/TIM4 cho M1/M3, giải mã mềm x4 bằng EXTI cho M2/M4 |
| `src/pid.c` | PID anti-windup, derivative-on-measurement, dead-zone feedforward |
| `src/motor.c` | RPWM/LPWM cho BTS7960: M1/M3 dùng TIM3, M2/M4 dùng TIM1; điều khiển DRV_EN |
| `src/control.c` | 4 PID, động học nghịch, manual, STOP/fault encoder, timeout |
| `src/protocol.c` | Parser UART dòng lệnh, telemetry 25 Hz, STOP, FRST, sự kiện F/O và TX ring non-blocking |
| `include/board.h` | Chân encoder, RPWM/LPWM, DRV_EN PA5, UART, LED; PC0 `RESERVED / NOT CONNECTED` |
| `include/robot_config.h` | Hình học, CPR, gain mặc định, chu kỳ, timeout |

## Thông số mặc định

```c
#define WHEEL_RADIUS_M 0.04f
#define WHEELBASE_M 0.25f
#define TRACK_WIDTH_M 0.20f
#define ENCODER_CPR (11.0f * 30.0f * 4.0f)  /* 1320, dùng cho cả 4 bánh */
#define MAX_WHEEL_RPM 333.0f
#define PWM_TIM_ARR ((ROBOT_SYSCLK_HZ / PWM_FREQUENCY_HZ) - 1u) /* 3199 @64MHz, 3599 @72MHz */
#define ROBOT_CONTROL_PERIOD_MS 10u
#define ROBOT_TELEMETRY_PERIOD_MS 40u
#define ROBOT_UART_TIMEOUT_MS 500u
#define PID_KP_DEFAULT 0.0035f
#define PID_KI_DEFAULT 0.015f
#define PID_KD_DEFAULT 0.00015f
#define DEADZONE_DEFAULT 0.08f
```

`motor.c` đổi chiều qua duty = 0 (`MOTOR_REVERSE_HOLD_MS`) rồi tăng dần theo
`MOTOR_SLEW_RATE_PER_SEC`; `MOTOR_DUTY_LIMIT` là trần duty (hạ xuống sau khi đo dòng).
Nếu có lệnh chạy nhưng encoder không có xung hoặc tín hiệu A/B sai trong
`ENCODER_NO_FEEDBACK_MS`, firmware chốt dừng và lưu mã/bánh lỗi. `STOP` và RPM 0
không xóa fault; chỉ lệnh UART `FRST` mới clear khi đang có fault, manual tắt và
cả 4 setpoint RPM bằng 0. Kết quả là `F,0,0`; lỗi là `FRST,ERR,NOFAULT` hoặc
`FRST,ERR,UNSAFE`. Firmware cũng phát sự kiện `F,<code>,<mask>` khi latch đổi và lặp mỗi 1 giây khi fault còn active.

Các thông số này **phải được hiệu chuẩn** theo robot thật, xem `docs/calibration.md`.

## Đảo chiều bánh (đấu dây motor/encoder ngược)

Trong `include/board.h`:

```c
#define MOTOR_INVERT_MASK   0x0u   /* bit0..3 = M1..M4 */
#define ENCODER_INVERT_MASK 0x0u
```

- Bánh phải (M2, M4) quay ngược chiều tiến: đặt cả hai mask `0x0A`.
- Cả 4 bánh ngược: `0x0F`.
- Bánh quay đúng chiều nhưng RPM âm: chỉ đảo `ENCODER_INVERT_MASK` của bánh đó.
- Chỉ đảo motor mà không đảo encoder cùng bánh → PID hồi tiếp sai dấu, xe chạy full-speed.
  Kiểm tra bằng `M,1,0.10` với bánh kê cao, xem `docs/calibration.md` mục 1.

## Vòng lặp chính

1. `protocol_process()`: lấy byte từ ring buffer, parse dòng lệnh, xử lý `FRST`.
2. Mỗi 10 ms:
   - đọc delta 4 encoder,
   - tính RPM thực,
   - chạy `control_step()`,
   - phát sự kiện `F,<code>,<mask>` nếu latch fault đổi,
   - phát `O,<rx_dropped>,<line_overflow>` nếu bộ đếm tràn đổi (tối đa 1 lần/giây),
   - nếu timeout (>500 ms): PWM = 0, reset PID,
   - `protocol_tx_pump()` đẩy tối đa 8 byte TX đang chờ (không block điều khiển).
3. Mỗi 40 ms: xếp telemetry vào TX ring.
4. Mỗi 500 ms: nhấp nháy LED PC13.

## Thêm bánh hoặc đổi chân

1. Sửa `include/board.h` cho chân encoder.
2. Sửa `HAL_TIM_PWM_MspInit` và `MX_GPIO_Init` trong `main.c`.
3. Sửa `motor.c` nếu đổi timer/kênh PWM.
4. Sửa `control.c` nếu đổi thứ tự bánh hoặc thêm bánh.
5. Cập nhật host tương ứng.

## Lưu ý

- Với host hiện tại, chỉ dùng `--invert-vy`/`--invert-omega`; host gửi `R,...` nên không cần sửa `VY_INVERTED` hay `OMEGA_INVERTED` trong `robot_config.h`.
- Hai macro `VY_INVERTED`/`OMEGA_INVERTED` chỉ nên bật khi gửi trực tiếp lệnh `V,...`; bật ở cả hai nơi có thể gây đảo đôi khi chuyển sang `V,...`.
- Nếu host gửi lệnh `V,...`, cả host và firmware đều tính động học nghịch; phải dùng chung `WHEEL_RADIUS_M`, `WHEELBASE_M`, `TRACK_WIDTH_M`.
- Nếu host gửi lệnh `R,...`, chỉ host cần đúng hình học; firmware chỉ chạy PID tốc độ.
- Telemetry gửi RPM ×10 dạng số nguyên, không dùng printf float.
- **Không có E-STOP vật lý**: PC0 là `RESERVED / NOT CONNECTED`; firmware không cấu hình EXTI0, không đọc chân này. Chốt dừng hiện là latch **phần mềm** (xem dòng tiếp theo), không cắt nguồn.
- `STOP` (UART), timeout 500 ms và fault chỉ dừng điều khiển: PWM 4 bánh về 0, PID/setpoint reset và **stop latch bật**; chu kỳ sau chỉ gọi `motor_stop_all()`, không chạy PID. Lệnh `V/R` khác 0 hoặc `M` có duty khác 0 mới mở latch. Không có lệnh nào cắt nguồn động cơ.
- Fault là latch: `FAULT_ENCODER_FEEDBACK` (code 1) hoặc `FAULT_RUNAWAY` (code 2, RPM ngược dấu duty/target = 0 quá 1000 ms) + mask bánh; không tự clear khi RPM về 0, `STOP`, timeout hay manual. `FRST` chỉ clear khi `control_fault_reset_is_safe()` đúng (cả 4 bánh đứng yên); lỗi trả `FRST,ERR,NOFAULT` hoặc `FRST,ERR,UNSAFE` và không đổi trạng thái. Sự kiện `F,<code>,<mask>` gửi khi latch đổi và lặp mỗi 1 giây khi fault còn active (`FAULT_RESEND_MS`).
- DRV_EN (PA5, active high) nối tới R_EN và L_EN của cả 4 module BTS7960; firmware kéo thấp khi STOP chốt/timeout/fault và kéo cao lại khi chốt được mở hợp lệ. Trạng thái lúc MCU reset/boot phụ thuộc mạch kéo mức phần cứng; phải đo thực tế, không giả định an toàn.
- Muốn dừng khẩn cấp thực sự phải bổ sung mạch ngắt công suất 12 V động cơ độc lập với firmware.