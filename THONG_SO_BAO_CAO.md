# THÔNG SỐ BÁO CÁO – Robot-PID

- **Ngày:** 2026-12-08
- **Nguồn:** working tree sau GĐ5 (`61af7d0`); GĐ6 chỉ thêm tài liệu/hình. Số liệu mới nhất nằm ở `report/SO_LIEU.md`.
- **Quy ước:** "Giá trị" là giá trị **thực tế trong code**, không phải giá trị lý thuyết. Chỗ nào chưa xác định trên robot thật ghi rõ **CHƯA XÁC ĐỊNH**.

---

## 1. Xung nhịp & PWM (firmware)

| Thông số | Giá trị | file:line |
|---|---|---|
| SYSCLK mặc định | `64000000` Hz (HSI/2 × PLL16) | `firmware/include/robot_config.h:12-14` |
| SYSCLK thay thế | `72000000` Hz nếu build `-DROBOT_SYSCLK_HZ=72000000u` | `firmware/include/robot_config.h:10-14` |
| Tần số PWM | `20000` Hz | `firmware/include/robot_config.h:18` |
| PWM ARR | `SYSCLK/20000 - 1` → **3199** @64 MHz, **3599** @72 MHz | `firmware/include/robot_config.h:22` |
| PWM PSC | `0` | `firmware/include/robot_config.h:23` |
| IWDG prescaler / reload | `IWDG_PRESCALER_64` / `625` → timeout ≈ **1 s** | `firmware/src/main.c:305-314` |

> `firmware/platformio.ini` **không** override `ROBOT_SYSCLK_HZ` → bản build hiện tại chạy **64 MHz** (`firmware/platformio.ini:1-14`).

---

## 2. Chu kỳ & timeout (firmware)

| Thông số | Giá trị | file:line |
|---|---|---|
| Chu kỳ điều khiển (PID) | `10` ms (100 Hz) | `firmware/include/robot_config.h:29` |
| Chu kỳ telemetry | `40` ms (**25 Hz**) | `firmware/include/robot_config.h:30` |
| Timeout mất lệnh UART | `500` ms | `firmware/include/robot_config.h:31` |
| TX | Ring non-blocking, `TX_PUMP_MAX_BYTES = 8` byte/vòng 10 ms | `firmware/src/protocol.c:111-148`, `firmware/src/main.c:86` |
| Chu kỳ gửi lại fault | `1000` ms | `firmware/include/robot_config.h:33` |

> Ghi chú: header firmware, parser host và nhãn GUI đã được sửa đồng bộ thành **25 Hz** (`firmware/src/protocol.h:9`, `host/robot_host/protocol.py:12`, `host/robot_host/gui.py`, `host/robot_host/sim_link.py`).

### 2.1. Kết quả mô phỏng suite (bảng lịch sử 2026-12-02)

> Bảng dưới giữ để đối chiếu lịch sử. Số liệu hiện hành 2026-12-08 (8 bài + bậc/ramp) nằm ở `report/SO_LIEU.md`.

Lệnh: `cd host && python3 -u main.py --sim --monitor --pos-suite`.

| Bài | Trạng thái | Sai số dừng (m) | Sai số góc (°) | Thời gian (s) | Vọt lố (%) | RMS tròn (m) |
|---|---|---:|---:|---:|---:|---:|
| đi tới `(1, 0, 0°)` | `REACHED` | 0.008 | 0.3 | 3.16 | 0.0 | 0.000 |
| đi tới `(1, 1, 0°)` | `REACHED` | 0.008 | 0.4 | 3.15 | 0.0 | 0.000 |
| đi tới `(0, 0, 90°)` | `REACHED` | 0.008 | 0.5 | 4.07 | 0.0 | 0.000 |
| hình vuông 1 m | `REACHED` | 0.007 | 0.7 | 8.52 | 0.0 | 0.000 |
| đường tròn `r=0.5 m` | `REACHED` | 0.007 | 0.4 | 17.22 | 0.0 | 0.129 |
| về HOME `(0, 0, 0°)` | `REACHED` | 0.002 | 2.0 | 1.58 | 27.3 | 0.000 |

Kiểm tra kèm GĐ4–GĐ5: `python3 -m pytest -q` → `309 passed`; `ruff check host tools` pass; `pio run -d firmware` → SUCCESS (RAM 2100/20480, Flash 30060/65536). Số liệu mô phỏng mới nhất: `report/SO_LIEU.md`.

---

## 3. Hình học & động cơ (firmware)

| Thông số | Giá trị | file:line |
|---|---|---|
| Bán kính bánh `WHEEL_RADIUS_M` | `0.04` m | `firmware/include/robot_config.h:36` |
| Wheelbase (trước–sau) | `0.25` m | `firmware/include/robot_config.h:37` |
| Track (trái–phải) | `0.20` m | `firmware/include/robot_config.h:38` |
| Yaw arm | `(0.25+0.20)/2 = 0.225` m | `firmware/include/robot_config.h:39` |
| Encoder PPR (motor) | `11.0` | `firmware/include/robot_config.h:43` |
| Gear ratio | `30.0` | `firmware/include/robot_config.h:44` |
| Decode multiplier | `4.0` (x4) | `firmware/include/robot_config.h:45` |
| CPR (dẫn xuất) | `11 × 30 × 4 = 1320` xung/vòng | `firmware/include/robot_config.h:46` |
| Max wheel RPM | `333.0` | `firmware/include/robot_config.h:47` |
| `MOTOR_INVERT_MASK` | `0x00` | `firmware/include/board.h:34` |
| `ENCODER_INVERT_MASK` | `0x0F` (giả định, xác nhận bằng quay tay) | `firmware/include/board.h:35` |

> **Quan trọng:** giá trị hình học là mặc định; comment code ghi "đo thực tế trước khi chạy PID" (`firmware/include/robot_config.h:35`). Giá trị **đo thực tế trên robot hiện tại: CHƯA XÁC ĐỊNH**. Mask đảo chiều đang dùng `ENCODER=0x0F`, `MOTOR=0x00` theo lần chạy thật 08/12; quay tay vẫn cần xác nhận lại.

---

## 4. Ngưỡng fault (firmware)

| Thông số | Giá trị | file:line |
|---|---|---|
| Encoder: target RPM tối thiểu để giám sát | `5.0` | `firmware/include/robot_config.h:51` |
| Encoder: ngưỡng coi như "không quay" | `0.5` RPM | `firmware/include/robot_config.h:52` |
| Encoder: thời gian mất feedback | `1000` ms | `firmware/include/robot_config.h:53` |
| Runaway: xác nhận | `1000` ms | `firmware/include/robot_config.h:56` |
| Runaway: ngưỡng RPM | `60.0` | `firmware/include/robot_config.h:57` |
| Runaway: ngưỡng duty | `0.3` | `firmware/include/robot_config.h:58` |
| Runaway: coastdown khi target = 0 | `800` ms | `firmware/include/robot_config.h:61` |
| Runaway: RPM khi target = 0 | `80.0` | `firmware/include/robot_config.h:62` |
| Ramp đồng bộ | `600` RPM/s | `firmware/include/robot_config.h:68` |
| FRST: RPM coi là "đứng yên" | `2.0` | `firmware/include/robot_config.h:63` |

Mã fault: `FAULT_ENCODER_FEEDBACK=0x01`, `FAULT_RUNAWAY=0x02` (`firmware/src/control.h:13-15`).

---

## 5. Động cơ & PID (firmware)

| Thông số | Giá trị | file:line |
|---|---|---|
| Giới hạn duty | `[-1.0, +1.0]` | `firmware/include/robot_config.h:69` |
| Giữ khi đổi chiều | `5` ms | `firmware/include/robot_config.h:70` |
| Tốc độ slew duty | `40.0` /s | `firmware/include/robot_config.h:71` |
| PID `KP` | `0.0035` | `firmware/include/robot_config.h:74` |
| PID `KI` | `0.015` | `firmware/include/robot_config.h:75` |
| PID `KD` | `0.00015` | `firmware/include/robot_config.h:76` |
| PID output | `[-1.0, +1.0]` | `firmware/include/robot_config.h:80-81` |
| Tích phân I | `[-0.5, +0.5]` | `firmware/include/robot_config.h:82-83` |
| Lọc đạo hàm alpha | `0.30` | `firmware/include/robot_config.h:84` |
| Deadzone mặc định | `0.08` | `firmware/include/robot_config.h:85` |
| `VY_INVERTED` / `OMEGA_INVERTED` | `0` / `0` | `firmware/include/robot_config.h:62-63` |

> Host hiện gửi `R,...` (RPM đã tính IK trên host), nên `VY_INVERTED`/`OMEGA_INVERTED` của firmware không dùng trong đường host bình thường. Xem `host/robot_host/kinematics.py:52-54`, `host/robot_host/link.py:415-424`.

---

## 6. UART & buffer (firmware)

| Thông số | Giá trị | file:line |
|---|---|---|
| Baud USART2 | `230400` 8N1 | `firmware/include/robot_config.h:88` |
| Oversampling | 16 | `firmware/src/main.c:238` |
| PCLK1 @64 MHz (APB1/2) | `32` MHz | `firmware/src/main.c:105-122` |
| USARTDIV @64 MHz | `32e6/(16×230400)=8.68056` → BRR `139` → thực `230215.8` Bd, **sai −0.08%** | tính từ `firmware/include/robot_config.h:88`, `firmware/src/main.c:238` |
| PCLK1 @72 MHz | `36` MHz → BRR `156` → thực `230769.2` Bd, **sai +0.16%** | `firmware/src/main.c:99-104`, `:122` |
| Line buffer tối đa | `96` byte | `firmware/include/robot_config.h:89` |
| RX ring | `256` byte | `firmware/include/robot_config.h:90` |
| TX ring | `128` byte | `firmware/include/robot_config.h:91` |
| Tràn RX/line | Đếm tích lũy, báo `O,<rx>,<line>` tối đa 1 lần/giây | `firmware/src/protocol.c:363-385` |
| CRC/checksum | **KHÔNG CÓ TRONG CODE** | `firmware/src/protocol.c`, `firmware/src/protocol.h` |

---

## 7. Bản đồ chân (firmware – nguồn chuẩn)

| Chức năng | Chân | Ghi chú | file:line |
|---|---|---|---|
| M1 encoder A/B | PA0 / PA1 | TIM2_CH1/CH2 | `firmware/include/board.h:36-41` |
| M2 encoder A/B | PB10 / PB11 | EXTI10/11 | `firmware/include/board.h:43-48` |
| M3 encoder A/B | PB6 / PB7 | TIM4_CH1/CH2 | `firmware/include/board.h:50-55` |
| M4 encoder A/B | PB8 / PB9 | EXTI8/9 | `firmware/include/board.h:57-62` |
| M1 RPWM / LPWM | PA6 / PA7 | TIM3_CH1 / TIM3_CH2 | `firmware/include/board.h:67-68`, `:79-80` |
| M2 RPWM / LPWM | PA8 / PA9 | TIM1_CH1 / TIM1_CH2 | `firmware/include/board.h:69-70`, `:81-82` |
| M3 RPWM / LPWM | PB0 / PB1 | TIM3_CH3 / TIM3_CH4 | `firmware/include/board.h:71-72`, `:83-84` |
| M4 RPWM / LPWM | PA10 / PA11 | TIM1_CH3 / TIM1_CH4 | `firmware/include/board.h:73-74`, `:85-86` |
| `DRV_EN` | PA5 | set HIGH lúc boot | `firmware/include/board.h:88-89`, `firmware/src/main.c:51` |
| USART2 TX/RX | PA2 / PA3 | tới USB-TTL | `firmware/include/board.h:94-97` |
| E-STOP PC0 | PC0 | **RESERVED / không dùng** | `firmware/include/board.h:99-105` |
| LED | PC13 | active-low | `firmware/include/board.h:110-111` |

> `docs/pinout.md`, `docs/architecture.md`, `BAO_CAO_CODE.md` đang **sai** bản đồ PWM so với bảng trên; xem `REVIEW_HE_THONG.md` P1-3.

---

## 8. Thông số host (Python)

| Thông số | Giá trị | file:line |
|---|---|---|
| Wheel radius | `0.04` m | `host/robot_host/config.py:25` |
| Wheelbase | `0.25` m | `host/robot_host/config.py:26` |
| Track | `0.20` m | `host/robot_host/config.py:27` |
| `counts_per_rev` | `1320` (không dùng trong odometry) | `host/robot_host/config.py:28` |
| Max wheel RPM | `333.0` | `host/robot_host/config.py:29` |
| Baudrate | `230400` | `host/robot_host/config.py:34` |
| Transport mặc định | `serial` | `host/robot_host/config.py:35` |
| Command rate | `50` Hz | `host/robot_host/config.py:39` |
| Telemetry timeout | `0.5` s (khớp 500 ms firmware) | `host/robot_host/config.py:40` |
| Max linear speed | `1.2` m/s | `host/robot_host/config.py:41` |
| Max angular speed | `2.5` rad/s | `host/robot_host/config.py:42` |
| `pos_kpx` / `pos_kpy` | `2.0` / `2.0` | `host/robot_host/config.py:43-44` |
| `pos_kp_theta` | `3.0` | `host/robot_host/config.py:45` |
| `pos_v_max` / `pos_omega_max` | `0.6` m/s / `2.0` rad/s | `host/robot_host/config.py:46-47` |
| `pos_v_min` / `pos_omega_min` | `0.03` m/s / `0.15` rad/s | `host/robot_host/config.py:48-49` |
| `pos_a_max` / `pos_alpha_max` | `0.8` m/s² / `3.0` rad/s² | `host/robot_host/config.py:50-51` |
| `pos_eps` | `0.010` m | `host/robot_host/config.py:52` |
| `pos_eps_theta_deg` | `2.0` ° | `host/robot_host/config.py:53` |
| `pos_hold_time` | `0.3` s | `host/robot_host/config.py:54` |
| `pos_timeout` | `20.0` s | `host/robot_host/config.py:55` |
| `pos_circle_radius` | `0.5` m | `host/robot_host/config.py:56` |
| `pos_circle_speed` | `0.2` m/s | `host/robot_host/config.py:52` |
| `pos_sync` | `True` | `host/robot_host/config.py:54` |
| `pos_sync_profile` | `trapezoid` | `host/robot_host/config.py:55` |
| `sync_ramp_rpm_per_s` | `600` | `host/robot_host/config.py:56` |
| Serial port mặc định | `/dev/ttyUSB0` (Windows phải truyền `--port COM9`) | `host/main.py:29` |
| Baud mặc định CLI | `230400` | `host/main.py:30` |

> `counts_per_rev` khai báo nhưng không có điểm đọc trong `host/main.py`/`host/robot_host/*.py`; odometry dùng RPM từ telemetry.

---

## 9. Đồng bộ host ↔ firmware

| Thông số | Firmware | Host | Khớp? |
|---|---|---|---|
| Wheel radius | `0.04` (`robot_config.h:36`) | `0.04` (`config.py:25`) | Có |
| Wheelbase | `0.25` (`robot_config.h:37`) | `0.25` (`config.py:26`) | Có |
| Track | `0.20` (`robot_config.h:38`) | `0.20` (`config.py:27`) | Có |
| CPR | `1320` (`robot_config.h:46`) | `1320` (`config.py:28`, không dùng) | Có |
| Max RPM | `333.0` (`robot_config.h:47`) | `333.0` (`config.py:29`) | Có |
| Baud | `230400` (`robot_config.h:88`) | `230400` (`config.py:34`) | Có |
| Timeout lệnh | `500` ms (`robot_config.h:31`) | `500` ms (`config.py:40`) | Có |
| Chu kỳ telemetry | `40` ms / 25 Hz (`robot_config.h:30`) | `40` ms / 25 Hz (`protocol.py:12`, `sim_link.py`) | Có |

---

## 10. Việc chưa có trong code / chưa xác định

- Giá trị hình học **đo thực tế** (R, wheelbase, track): **CHƯA XÁC ĐỊNH** trong repo; code chỉ có mặc định.
- `MOTOR_INVERT_MASK` / `ENCODER_INVERT_MASK` đúng cho robot: **CHƯA XÁC ĐỊNH** (đang `0x0`).
- CRC/checksum khung truyền: **KHÔNG CÓ TRONG CODE**.
- E-STOP vật lý / cắt nguồn 12 V: **KHÔNG CÓ TRONG CODE** (`board.h:99-105`).
- Homing/HOME: **KHÔNG CÓ TRONG CODE** (chỉ reset odometry `host/robot_host/link.py:277-279`).
- Cổng COM9: **KHÔNG CÓ TRONG CODE**; người dùng truyền `--port`/`--upload-port`.
