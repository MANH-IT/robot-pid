# Kiến trúc hệ thống

## 1. Phân tầng điều khiển

```
┌────────────────────────────────────────────────────────────┐
│ CẤP CAO: Laptop/PC (Windows/Linux/macOS, Python)           │
│  - GUI Tkinter / teleop                                     │
│  - Động học nghịch Mecanum (vx, vy, ω) → RPM 4 bánh         │
│  - Odometry (RPM thực → x, y, θ)                            │
│  - Gửi lệnh 50 Hz, nhận telemetry 25 Hz                     │
└──────────────────────────────┬─────────────────────────────┘
                               │ WiFi TCP (hoặc USB-UART)
┌──────────────────────────────┴─────────────────────────────┐
│ ESP8266: AUTH + whitelist TCP ↔ UART, telemetry T/V/F/PONG   │
└──────────────────────────────┬─────────────────────────────┘
                               │ UART2 230400 8N1
                               │ TX/RX dạng text, newline
┌──────────────────────────────┴─────────────────────────────┐
│ CẤP THẤP: STM32F103C8T6 @ 64 MHz (HSI)                     │
│  - TIM2/TIM4 encoder mode cho bánh 1 & 3 (x4)               │
│  - EXTI10/11 + EXTI8/9 giải mã x4 cho bánh 2 & 4            │
│  - Đo RPM mỗi 10 ms                                         │
│  - 4 PID độc lập, anti-windup, derivative-on-measurement   │
│  - RPWM/LPWM 20 kHz: M1/M3 TIM3, M2/M4 TIM1 — 8 kênh BTS7960  │
│  - STOP/FRST/timeout/fault → PWM 0 (dừng điều khiển)           │
│  - Timeout 500 ms → PWM 0, reset PID                        │
└──────────────────────────────┬─────────────────────────────┘
                               │ 12 V power stage
                     4 × JGB37-520 + encoder Hall
```

Lý do phân tầng: vòng PID cần jitter thấp và phải chạy độc lập với GUI/WiFi. STM32 đảm bảo chu kỳ 10 ms ổn định; laptop có thể bận vẽ đồ thị hoặc mạng WiFi chập chờn mà không làm mất vòng kín. Nếu mất kết nối quá 500 ms, firmware tự dừng động cơ.

ESP8266 giữ nguyên framing TCP/UART theo dòng `\n`, nhưng chỉ chuyển tiếp các dòng bắt đầu bằng `T`, `V`, `F` hoặc `PONG` (gồm `F,...` và `FRST,ERR,...`). Bridge không parse nội dung giao thức; mọi lệnh vẫn do laptop tạo ra theo [uart_protocol.md](uart_protocol.md). Firmware ESP hiện tại là `esp8266/src/main.cpp` cho NodeMCU V3 (xem [esp8266.md](esp8266.md)).

## 2. Luồng dữ liệu

1. GUI đặt vận tốc thân `(vx, vy, ω)` hoặc 4 RPM trực tiếp, hoặc duty PWM thủ công cho một bánh.
2. Host tính động học nghịch → 4 RPM đặt, đóng gói `V,...` / `R,...` / `M,...`, gửi 50 Hz qua USB-UART hoặc TCP tới ESP8266.
3. ESP8266 chuyển nguyên văn byte xuống UART2; STM32 nhận UART ngắt từng byte, parser dòng lệnh, cập nhật setpoint.
4. Mỗi 10 ms: đọc delta encoder, tính RPM thực, chạy 4 PID, xuất RPWM/LPWM.
5. Mỗi 40 ms: gửi `T,...` gồm RPM thực và RPM đặt.
6. Khi latch fault đổi (và lặp mỗi 1 giây khi fault còn active), STM32 gửi `F,<code>,<mask>`; host/GUI hiện banner tương ứng. Tràn RX/line được báo bằng `O,<rx_dropped>,<line_overflow>`.
7. Host parse telemetry, cập nhật đồ thị và odometry.
8. Nếu quá 500 ms không có lệnh hợp lệ, STM32 dừng động cơ.
9. Lệnh `STOP`, timeout 500 ms hoặc fault (`FAULT_ENCODER_FEEDBACK` / `FAULT_RUNAWAY`) đưa PWM về 0, reset PID/setpoint và **chốt dừng** cho tới lệnh chuyển động mới khác 0. `FRST` chỉ clear latch khi manual tắt, cả 4 setpoint RPM bằng 0 và cả 4 bánh đã đứng yên, trả `F,0,0` hoặc `FRST,ERR,...`. Đây là dừng điều khiển, **không phải cắt nguồn động cơ**. Robot hiện chưa có E-STOP vật lý; PC0 chỉ dự phòng.

## 3. Động học nghịch Mecanum

Thứ tự bánh: `FL, FR, RL, RR` (trước-trái, trước-phải, sau-trái, sau-phải).
Quy ước: `+vx` tới trước, `+vy` sang trái, `+ω` ngược chiều kim đồng hồ.

```
w_FL = ( vx - vy - k·ω) / R
w_FR = ( vx + vy + k·ω) / R
w_RL = ( vx + vy - k·ω) / R
w_RR = ( vx - vy + k·ω) / R

k = (wheelbase + track_width) / 2
R = bán kính bánh hiệu dụng
```

Động học thuận dùng cho odometry:

```
vx = R/4 · ( w_FL + w_FR + w_RL + w_RR)
vy = R/4 · (-w_FL + w_FR + w_RL - w_RR)
ω  = R/(4k) · (-w_FL + w_FR - w_RL + w_RR)
```

Vì host hiện tại tự tính động học nghịch và gửi `R,...`, khi hiệu chỉnh chiều đi ngang/xoay chỉ dùng `--invert-vy`/`--invert-omega`; không cần sửa `VY_INVERTED` hay `OMEGA_INVERTED` trong `robot_config.h`. Hai macro firmware chỉ nên bật khi gửi trực tiếp lệnh `V,...`; bật ở cả hai nơi có thể gây đảo đôi khi chuyển sang `V,...`.

## 4. Đo tốc độ

- Encoder: JGB37-520 Hall 2 kênh A/B. Mỗi vòng motor có 11 PPR; sau hộp giảm tốc 1:30 và giải mã x4: `11 × 30 × 4 = 1320 CPR`.
- Cả 4 bánh dùng chung `ENCODER_CPR = 1320`. M1/M3 đếm phần cứng; M2/M4 đếm mềm nhưng cũng x4 vì EXTI được bật trên cả A và B.
- Chu kỳ đo `dt = 10 ms`, lấy mẫu cả 4 encoder trong cùng một hàm `encoder_sample_all()`.
- `RPM = Δcount · 60 / (CPR · dt)`, `CPR = 1320` cho cả 4 bánh.

Cách đọc trong firmware hiện tại:

| Bánh | Timer / chân | Chế độ | Hệ số thực tế |
|---|---|---|---|
| 1 – FL | TIM2, PA0/PA1 | Encoder phần cứng TI12 | x4 (1320 CPR) |
| 2 – FR | EXTI10 PB10 + EXTI11 PB11 | Giải mã mềm **cả A và B** | x4 (1320 CPR) |
| 3 – RL | TIM4, PB6/PB7 | Encoder phần cứng TI12 | x4 (1320 CPR) |
| 4 – RR | EXTI8 PB8 + EXTI9 PB9 | Giải mã mềm **cả A và B** | x4 (1320 CPR) |

> **Giải mã mềm:** ISR chỉ tra bảng quadrature 16 trạng thái và cộng bộ đếm; chuyển đổi không hợp lệ (nhiễu/hai kênh đổi cùng lúc) bị bỏ qua. RPM và anti-windup được tính ở chu kỳ 10 ms, không tính trong ISR. TIM2/TIM4 dùng bộ lọc `IC1Filter = IC2Filter = 6`; EXTI không có bộ lọc số nên cần dây xoắn đôi và đi xa dây động cơ.

Timer encoder dùng `TIM_ENCODERMODE_TI12`, bộ lọc `IC1Filter = IC2Filter = 6`.

## 5. PID

Mỗi bánh có một `PidController`:

- Sai lệch `e = RPM_set - RPM_actual`.
- `P = Kp·e`.
- `I` có điều kiện: chỉ tích phân khi đầu ra chưa bão hòa hoặc sai lệch đang kéo đầu ra ra khỏi bão hòa (anti-windup). `I` bị kẹp trong `[-0.5, 0.5]`.
- `D` tính trên tốc độ đo: `D = -Kd·d(RPM_actual)/dt`, có lọc thông thấp alpha = 0.30 để giảm nhiễu lượng tử encoder.
- Bù dead-zone: cộng `Dz` cùng dấu với setpoint khi đầu ra cùng dấu, giúp động cơ vượt ma sát tĩnh.
- Đầu ra chuẩn hóa `[-1, 1]`, sau đó map sang compare `0..PWM_TIM_ARR` của timer.

Thông số mặc định trong `robot_config.h` chỉ để khởi động: `Kp = 0.0035`, `Ki = 0.015`, `Kd = 0.00015`, dead-zone `0.08`, `MAX_WHEEL_RPM = 333`. Bắt buộc hiệu chuẩn trên robot thật.

## 6. PWM và driver

- Timer clock mặc định 64 MHz (HSI/2 × PLL16), `PSC = 0`, `ARR = 3199` → 20 kHz. Nếu build `-DROBOT_SYSCLK_HZ=72000000u` (HSE 8 MHz × 9), `ARR` tự động thành 3599 để vẫn ra 20 kHz.
- **BTS7960 (IBT-2):** mỗi bánh cần 2 kênh PWM riêng (RPWM và LPWM). Firmware hiện tại xuất **8 kênh**:
  - M1 (FL): RPWM PA6 (TIM3_CH1), LPWM PA7 (TIM3_CH2)
  - M2 (FR): RPWM PA8 (TIM1_CH1), LPWM PA9 (TIM1_CH2)
  - M3 (RL): RPWM PB0 (TIM3_CH3), LPWM PB1 (TIM3_CH4)
  - M4 (RR): RPWM PA10 (TIM1_CH3), LPWM PA11 (TIM1_CH4)
- `DRV_EN` (PA5, active high): firmware kéo thấp khi STOP chốt/timeout/fault, kéo cao lại khi chốt được mở hợp lệ.
- Tiến: `RPWM = duty`, `LPWM = 0`.
- Lùi: `RPWM = 0`, `LPWM = |duty|`.
- Dừng/coast: `RPWM = 0`, `LPWM = 0`.
- `motor_brake_all()`: `RPWM = LPWM = 100%` — **phanh tích cực** đúng chuẩn BTS7960.
- Nạp qua ROM bootloader USART1 dùng PA9/PA10; PA9 là LPWM M2 (FR), PA10 là RPWM M4 (RR) nên phải ngắt 12 V động cơ và rút hai dây này trước khi nạp.
- Encoder bánh 2 dùng giải mã mềm EXTI10/PB10 + EXTI11/PB11 (x4). PC0 là **RESERVED / NOT CONNECTED**, không dùng cho E-STOP hay chức năng khác.

> **Tương thích:** firmware hiện tương thích trực tiếp 4 × BTS7960 RPWM/LPWM. Không nối cấp nguồn 12 V vào chân logic RPWM/LPWM/EN của module.

## 7. Dừng điều khiển (không phải E-STOP phần cứng)

- Robot hiện **không có nút E-STOP vật lý**. PC0 được đánh dấu `RESERVED / NOT CONNECTED`; firmware không cấu hình GPIO/EXTI cho chân này, không có boot check và không có cờ chốt dừng.
- Lệnh `STOP` từ host gọi `control_stop()` → `halt_all()`: PWM 4 bánh = 0, setpoint = 0, PID reset, chế độ manual tắt, **stop latch bật**. Mọi chu kỳ sau chỉ `motor_stop_all()`, không chạy PID; `R/V` có giá trị khác 0 hoặc `M` có duty khác 0 mới mở. Host gửi `STOP` lặp 50 Hz và GUI hiện "ĐÃ DỪNG". `STOP` **không xóa fault latch**.
- Timeout 500 ms gọi cùng đường dừng khi không nhận lệnh hợp lệ.
- Fault feedback encoder (`ENCODER_NO_FEEDBACK_MS`) gọi `halt_all()`, lưu `FAULT_ENCODER_FEEDBACK` (code 1) và mask bánh. `FAULT_RUNAWAY` (code 2) chốt khi RPM ngược dấu duty > 0,3 hoặc target = 0 mà RPM > 50, liên tục 300 ms (`RUNAWAY_CONFIRM_MS`). Giữ dừng cho tới lệnh `FRST` hợp lệ. RPM 0, `STOP`, timeout và manual đều không clear fault. `FRST` bị từ chối với `FRST,ERR,UNSAFE` nếu còn setpoint/manual, bánh chưa đứng yên (`|RPM| > 2`), encoder còn signal-fault hoặc chưa có xung encoder mới trong cửa sổ 2 giây sau fault/reset, và không mark_alive khi lỗi.
- Các cơ chế trên chỉ dừng điều khiển; chúng **không ngắt nguồn 12 V động cơ**. Muốn dừng khẩn cấp thực sự cần mạch cắt công suất độc lập với firmware.

## 8. Odometry

Host tích phân vận tốc thân trong hệ tọa độ thế giới:

```
x += (vx·cosθ - vy·sinθ)·dt
y += (vx·sinθ + vy·cosθ)·dt
θ += ω·dt
```

`dt` lấy từ timestamp `t_ms` trong telemetry, không phụ thuộc tốc độ vẽ GUI. Góc θ được chuẩn hóa về `[-π, π]`.

## 9. Vòng điều khiển vị trí trên host

Vòng ngoài chạy trong `RobotLink._update_telemetry()` mỗi lần telemetry tới (25 Hz): pose odometry → sai số đã xoay về thân robot → `(vx, vy, ω)` → chế độ `velocity` hiện có → host tự tính động học nghịch và gửi lệnh `R,...`; firmware
 vẫn giữ nguyên PID tốc độ 10 ms. Luật này nằm ở `host/robot_host/link.py:219-245`, không thêm lệnh/protocol mới.

`PositionController` hỗ trợ đi tới điểm, đường thẳng, hình vuông và đường tròn; điều khiển gồm feed-forward quỹ đạo, P trên sai số, clamp giữ hướng, tốc độ tối thiểu, slew rate, ngưỡng `pos_eps`/`pos_eps_theta_deg`, hold time và timeout: `host/robot_host/position.py:242-518`. Các tham số nằm trong `RobotConfig` (`host/robot_host/config.py:43-58`), có cờ CLI `--pos-*` (`host/main.py:68-95`) và tab GUI **VỊ TRÍ** (`host/robot_host/gui.py:1153`, `host/robot_host/gui.py:1751`).

Mỗi lần kết thúc tự xuất CSV 18 cột qua `PositionController.export_csv()`; mapping lệnh vị trí của mô phỏng được đảo `vx/vy` để khớp chiều world của `SimulatedLink`: `host/robot_host/sim_link.py:53`. Lái tay, STOP, reset fault, stale telemetry hoặc latched safety đều gọi `abort()` trước khi phát lệnh, xem `host/robot_host/link.py:83-155` và `host/robot_host/link.py:270-286`.

## 10. Giới hạn và hướng phát triển

- Encoder bánh 2 & 4 giải mã mềm x4 nhưng vẫn nhạy nhiễu hơn TIM2/TIM4 vì EXTI không có bộ lọc phần cứng; cần kiểm tra realtime ở tốc độ tối đa.
- Chưa có E-STOP vật lý/cắt nguồn động cơ; `STOP` và timeout chỉ là dừng điều khiển, không thay thế mạch ngắt công suất.
- Chưa có IMU; odometry sẽ trôi khi bánh trượt.
- Vòng vị trí chạy trên host theo telemetry; firmware STM32 vẫn chỉ có vòng kín tốc độ.
- WiFi thêm độ trễ và jitter so với USB-UART; timeout 500 ms vẫn bảo vệ robot nhưng nên ưu tiên USB-UART khi hiệu chuẩn PID.
- Chế độ PWM thủ công chỉ điều khiển một bánh tại một thời điểm; các bánh còn lại dừng.
- Có thể lưu PID vào flash hoặc thêm ROS 2 bridge.
