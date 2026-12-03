# Giao thức UART

## 1. Tham số vật lý

| Thông số | Giá trị |
|---|---|
| UART | USART2 |
| Chân STM32 | PA2 = TX, PA3 = RX |
| Baudrate telemetry/lệnh điều khiển | 230400 (`UART_BAUDRATE` trong `firmware/include/robot_config.h:82`, host mặc định `--baud 230400`) |
| Frame | 8 data, no parity, 1 stop (8N1) |
| Baud nạp firmware (bootloader USART1) | 115200 — **không phải** baud telemetry, xem `firmware/platformio.ini` |
| Logic | 3,3 V |
| Kết thúc dòng | `\n` (firmware bỏ qua `\r`) |
| Độ dài dòng tối đa | 95 ký tự |
| Chu kỳ lệnh host | 50 Hz |
| Chu kỳ telemetry | 40 ms (25 Hz) |

Nối chéo TX/RX, nối chung GND. Không nối 5 V của Blue Pill với ESP8266 hoặc USB-UART.

Host có thể kết nối theo hai cách:

- **USB-UART có dây:** `/dev/ttyUSB0` hoặc `COMx`, dùng trực tiếp giao thức dưới đây.
- **WiFi qua ESP8266:** NodeMCU V3 yêu cầu `AUTH,<token>` rồi chuyển tiếp lệnh theo whitelist TCP → UART; chiều UART → TCP chỉ nhận `T/V/F/PONG`. Laptop mở TCP tới ESP, gửi AUTH rồi gửi đúng các dòng lệnh. Xem [esp8266.md](esp8266.md).

## 2. Host → STM32

### 2.1 Lệnh vận tốc thân

```
V,<vx>,<vy>,<omega>\n
```

- `vx`: m/s, dương là tiến.
- `vy`: m/s, dương là sang trái.
- `omega`: rad/s, dương là quay ngược chiều kim đồng hồ.

Ví dụ:

```
V,0.3000,0.0000,0.0000
V,0.0000,0.2500,0.0000
V,0.0000,0.0000,1.2000
```

Chỉ khi kết nối trực tiếp USB-UART: có thể bỏ tiền tố `V,` khi gửi đúng 3 số:

```
0.3,0,0
```

> **Host GUI gửi gì?** `main.py`/GUI tự tính động học nghịch (theo `--wheelbase`,
> `--track`, `--wheel-radius`, `--invert-vy`, `--invert-omega`) rồi gửi `R,...`
> để các cờ CLI có hiệu lực trên robot thật. Firmware vẫn chấp nhận `V,...`
> gửi trực tiếp và tự tính với `VY_INVERTED`/`OMEGA_INVERTED` trong
> `robot_config.h`.

### 2.2 Lệnh RPM trực tiếp

```
R,<rpm1>,<rpm2>,<rpm3>,<rpm4>\n
```

Thứ tự bánh: FL, FR, RL, RR. RPM dương = bánh quay chiều tiến.
Firmware kẹp từng giá trị vào `[-333, +333]`.
Chỉ khi kết nối trực tiếp USB-UART: có thể bỏ tiền tố `R,` khi gửi đúng 4 số.

Ví dụ:

```
R,100,100,100,100
-50,50,-50,50
```

### 2.3 Dừng

```
STOP\n
```

Đặt setpoint 0, reset PID, PWM về 0 ngay và **chốt dừng**: mọi chu kỳ sau gọi thẳng `motor_stop_all()`, không chạy PID, cho tới khi nhận lệnh `V,...`/`R,...` có ít nhất một giá trị khác 0 hoặc `M,<wheel>,<duty>` có duty khác 0. Lệnh `R,0,0,0,0` / `V,0,0,0` / `M,i,0` **không** mở chốt. Host cũng gửi lại `STOP` liên tục (50 Hz) trong lúc chốt và hiển thị "ĐÃ DỪNG". Driver để bánh quay tự do (coast).

### 2.4 Xóa fault latch

```
FRST\n
```

Lệnh này chỉ clear latch `FAULT_ENCODER_FEEDBACK` hoặc `FAULT_RUNAWAY` khi đang có fault **và** an toàn:
không có bánh nào ở chế độ manual `M,...`, cả 4 setpoint RPM đang bằng 0, **cả 4 bánh đã đứng yên** (`|RPM| ≤ 2`, cần cho `FAULT_RUNAWAY`), không
có bánh nào đang signal-fault, và cả 4 encoder có xung mới trong vòng 2 giây
(kể cả xung mới sau fault/reset gần nhất).

- Thành công: `F,0,0\n` (đồng thời là sự kiện clear).
- Không có fault: `FRST,ERR,NOFAULT\n`.
- Setpoint/manual/encoder chưa sạch: `FRST,ERR,UNSAFE\n`.

Nếu robot đứng yên không tạo xung encoder, hãy quay nhẹ bánh trước khi gửi
`FRST`. Cửa sổ xác thực sau reset là 2 giây; sau đó firmware trở lại cơ chế
giám sát feedback bình thường trong chu trình điều khiển.

Khi lỗi, firmware **không đổi trạng thái fault** và **không cập nhật alive timeout**.
Khi thành công, firmware halt PWM, xóa latch/PID/setpoint rồi đánh dấu alive; setpoint
cũ không được chạy lại. Host GUI/TCP gửi `STOP\n` rồi `FRST\n` trên cùng kết nối.
Firmware cũ không nhận lệnh này và sẽ bỏ qua dòng `FRST`.

### 2.5 Ping

```
PING\n
```

Phản hồi: `PONG\n`.

### 2.6 Chỉnh PID online

```
P,<index>,<kp>,<ki>,<kd>\n
```

- `index`: 1..4.
- Hệ số dạng thập phân.

Ví dụ:

```
P,1,0.0035,0.015,0.00015
```

### 2.7 Chỉnh bù dead-zone online

```
D,<index>,<deadzone>\n
```

- `index`: 1..4.
- `deadzone`: 0.0 .. 0.5 (tỷ lệ duty). Firmware kẹp giá trị.

Ví dụ:

```
D,1,0.08
D,2,0.09
```

### 2.8 PWM thủ công để hiệu chuẩn

```
M,<index>,<duty>\n
```

- `index`: 1..4.
- `duty`: -1.0 .. 1.0, dấu quyết định chiều quay.

Lệnh này đưa **một bánh** sang chế độ vòng hở, bỏ qua PID, để đo dead-zone và đặc tính PWM–RPM.
Các bánh còn lại dừng. Host phải gửi lặp lại `M,...` (50 Hz) để duy trì chế độ; gửi `V,...`, `R,...` hoặc `STOP` sẽ thoát chế độ thủ công.
Timeout 500 ms vẫn có hiệu lực.

Ví dụ:

```
M,1,0.10
M,1,-0.08
STOP
```

## 3. STM32 → Host

Telemetry 25 Hz:

```
T,<t_ms>,<a1>,<a2>,<a3>,<a4>,<s1>,<s2>,<s3>,<s4>\n
```

- `t_ms`: `HAL_GetTick()` (ms, uint32).
- `a1..a4`: RPM thực của 4 bánh, **nhân 10**, kiểu số nguyên.
- `s1..s4`: RPM đặt của 4 bánh, **nhân 10**, kiểu số nguyên.

Ví dụ:

```
T,123456,716,716,716,716,-10,20,-30,40
```

Nghĩa là RPM thực `[71.6, 71.6, 71.6, 71.6]`, RPM đặt `[-1.0, 2.0, -3.0, 4.0]`.

Gửi RPM ×10 để tránh printf số thực trên MCU, giảm flash và CPU.

Sự kiện fault được gửi khi trạng thái latch thay đổi; khi fault còn active, firmware lặp lại mỗi `FAULT_RESEND_MS` (1 giây):

```
F,<code>,<mask>\n
```

- `code = 0`: không có fault; `code = 1`: `FAULT_ENCODER_FEEDBACK`; `code = 2`: `FAULT_RUNAWAY` (RPM ngược dấu duty > 0,3 khi duty > 60 RPM, hoặc target = 0 mà RPM > 50, liên tục 300 ms).
- `mask`: bit 0..3 tương ứng M1..M4, gửi ở hệ thập phân; ví dụ `5` là M1 + M3.
- Sau `FRST` thành công, firmware gửi `F,0,0\n`. Firmware/host cũ bỏ qua dòng này.

Ví dụ:

```
F,1,9
F,0,0
```

Sự kiện tràn bộ đệm (chỉ gửi khi bộ đếm đổi, tối đa 1 lần/giây):

```
O,<rx_dropped>,<line_overflow>\n
```

- `rx_dropped`: tổng số byte bị bỏ vì ring RX đầy.
- `line_overflow`: tổng số dòng bị bỏ vì dài quá `PROTOCOL_LINE_MAX`.
- Bộ đếm là **tích lũy từ lúc reset**, không tự về 0. Host lưu giá trị mới nhất
  trong snapshot `rx_dropped` / `line_overflow`.
- ESP8266 hiện chỉ chuyển tiếp `T/V/F/PONG`; qua WiFi, dòng `O` bị bỏ. Dùng USB-UART
  trực tiếp nếu cần nhận sự kiện tràn cho tới khi whitelist ESP được cập nhật.

## 4. Timeout an toàn

- Firmware chỉ chạy PID khi đã nhận ít nhất một lệnh hợp lệ.
- Nếu `now - last_valid_rx > 500 ms`, firmware:
  - đặt setpoint 4 bánh = 0,
  - reset PID,
  - đặt cả 8 kênh RPWM/LPWM = 0,
  - tiếp tục gửi telemetry.
- Host gửi lệnh 50 Hz ngay cả khi robot đứng yên (`R,0,0,0,0` hoặc `V,0,0,0`) để duy trì kết nối.
- Sau timeout, cần một lệnh hợp lệ mới để chạy lại.

Các dòng lệnh không hợp lệ không được tính là "alive".

## 4.1 STOP phần mềm (không phải E-STOP phần cứng)

- Robot hiện **không có nút E-STOP vật lý**; PC0 là `RESERVED / NOT CONNECTED`, firmware không đọc chân này và không dùng EXTI0.
- Lệnh `STOP` gọi `control_stop()` → `halt_all()`: duty PWM cả 4 bánh = 0, reset PID/setpoint và **chốt dừng firmware** (xem 2.3). Một lệnh `V`/`R` có giá trị khác 0 hoặc `M` có duty khác 0 mới mở chốt.
- Timeout 500 ms và fault (encoder/runaway) dùng cùng cơ chế dừng điều khiển này.
- Lỗi là latch riêng: `STOP` và RPM 0 **không** clear; chỉ lệnh `FRST` hợp lệ mới clear (xem 2.4). `FRST` không tự chạy lại setpoint cũ, chốt STOP vẫn giữ tới lệnh chuyển động mới.
- Telemetry vẫn tiếp tục gửi 25 Hz với RPM thực và setpoint 0.
- Các cơ chế trên **không cắt nguồn động cơ**. Dừng khẩn cấp thực sự cần mạch ngắt công suất 12 V độc lập với firmware.

## 5. Ví dụ một phiên

```
Host → V,0.2000,0.0000,0.0000
STM32 → T,10020,286,286,286,286,286,286,286,286
STM32 → T,10040,290,289,290,289,286,286,286,286
Host → V,0.2000,0.0000,0.0000
...
Host → V,0.0000,0.0000,0.0000
```

## 6. Ghi chú triển khai

- Không có CRC/checksum. Trong môi trường nhiễu mạnh nên nâng cấp framing nhị phân có header + length + CRC.
- Parser dùng `strtof`, chấp nhận khoảng trắng quanh dấu phẩy.
- Dòng quá dài bị bỏ qua toàn bộ cho đến ký tự xuống dòng tiếp theo; sự kiện `O` báo số byte/dòng bị bỏ.
- TX dùng ring buffer non-blocking: `send_text()` chỉ xếp hàng, `protocol_tx_pump()` đẩy tối đa 8 byte mỗi vòng lặp 10 ms. Telemetry/fault không chặn `control_step()`.
- `PING`, `STOP` và `FRST` được xử lý trước khi parse số; chỉ khớp đúng cả dòng.
- Nếu cần thêm lệnh, giữ nguyên các lệnh cũ để không phá vỡ host.
- Khi dùng WiFi, byte có thể đến theo gói TCP không trùng với ranh giới dòng; host và firmware đều phải đệm và tách theo `\n`. Link TCP trong host đã xử lý việc này.
- WiFi có thể thêm trễ 5–50 ms; khi hiệu chuẩn PID nên dùng USB-UART để giảm jitter.
