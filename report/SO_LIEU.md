# SỐ LIỆU BÁO CÁO – Robot Mecanum PID

- **Ngày chạy số liệu:** 2026-12-08
- **Mã nguồn:** working tree sau commit `61af7d0` (GĐ5); GĐ6 chỉ thêm tài liệu/hình.
- **Môi trường:** host Python + `SimulatedLink` (không dùng robot thật).
- **Lệnh tạo số liệu:**
  ```bash
  python host/main.py --sim --pos-suite --pos-csv-dir report/data
  python report/make_figures.py
  ```
- **Kiểm chứng:** `python -m pytest -q` → **309 passed**; `ruff check host tools` → pass; `pio run -d firmware` → SUCCESS, RAM **2100/20480 byte (10,3%)**, Flash **30060/65536 byte (45,9%)**.

> Toàn bộ số liệu dưới đây là **mô phỏng trên host**. Các ô ghi **CHƯA ĐO** phải đo lại trên robot thật trước khi kết luận.

---

## 1. Thông số phần cứng và quy ước dấu

| Thông số | Giá trị | Nguồn |
|---|---|---|
| MCU | STM32F103C8T6 Blue Pill, 64 KB Flash, 20 KB RAM | `firmware/platformio.ini` |
| Động cơ | 4 × JGB37-520 12 V, 333 RPM, hộp giảm tốc 1:30 | `docs/bom.md` |
| Encoder | Hall A/B, 11 PPR motor, giải mã x4 → 1320 CPR | `firmware/include/robot_config.h:46` |
| Bánh | Mecanum đường kính 80 mm, R = 0,04 m | `firmware/include/robot_config.h:36` |
| Driver | 4 × BTS7960, điều khiển RPWM + LPWM | `firmware/src/motor.c` |
| UART | USART2 PA2/PA3, 230400 8N1 | `firmware/include/board.h:97`, `firmware/include/robot_config.h:97` |
| Kết nối host | USB-UART có dây, không WiFi/TCP | `docs/architecture.md` |
| Thứ tự bánh | FL, FR, RL, RR = M1..M4 | `firmware/include/board.h` |
| Quy ước | +vx tiến, +vy sang trái, +ω CCW; RPM dương = bánh quay chiều tiến | `host/robot_host/kinematics.py` |

### 1.1. Dấu encoder/motor hiện tại

| Thông số | Giá trị | Nguồn |
|---|---:|---|
| `MOTOR_INVERT_MASK` | `0x00` | `firmware/include/board.h:34` |
| `ENCODER_INVERT_MASK` | `0x0F` (cả 4 bánh đảo encoder) | `firmware/include/board.h:35` |

Lý do: lần chạy thật 08/12, lệnh tiến cho RPM hồi tiếp âm tới −333 RPM và chốt `FAULT_RUNAWAY` mask `0x04`. Kết luận tạm thời: cả 4 encoder ngược dấu motor.

> **CHƯA ĐO:** kết quả quay tay 4 bánh trong phiếu ban đầu còn trống. Giá trị `ENCODER_INVERT_MASK = 0x0F` là giả định có căn cứ, chưa được xác nhận độc lập bằng quay tay. Phải chạy lại mục 1 của `report/QUY_TRINH_THU_ROBOT_THAT.md`.

---

## 2. Thông số firmware

| Thông số | Giá trị | Nguồn |
|---|---:|---|
| SYSCLK mặc định | 64 MHz (HSI/2 × PLL16) | `firmware/include/robot_config.h:13` |
| PWM | 20 kHz, ARR = 3199 @64 MHz | `firmware/include/robot_config.h:18-22` |
| Chu kỳ PID | 10 ms (100 Hz) | `firmware/include/robot_config.h:29` |
| Telemetry | 40 ms (25 Hz) | `firmware/include/robot_config.h:30` |
| Timeout mất lệnh | 500 ms | `firmware/include/robot_config.h:31` |
| Max wheel RPM | 333 | `firmware/include/robot_config.h:47` |
| `PID_KP_DEFAULT` | 0,0035 | `firmware/include/robot_config.h:83` |
| `PID_KI_DEFAULT` | 0,015 | `firmware/include/robot_config.h:84` |
| `PID_KD_DEFAULT` | 0,00015 | `firmware/include/robot_config.h:85` |
| `DEADZONE_DEFAULT` | 0,08 | `firmware/include/robot_config.h:94` |
| Ramp đồng bộ | 600 RPM/s | `firmware/include/robot_config.h:68` |
| Runaway confirm | 1000 ms | `firmware/include/robot_config.h:56` |
| Runaway RPM / duty | 60 RPM / 0,3 | `firmware/include/robot_config.h:57-58` |
| Runaway coastdown | 800 ms | `firmware/include/robot_config.h:61` |
| Runaway target = 0 | 80 RPM | `firmware/include/robot_config.h:62` |
| Encoder no-feedback | 1000 ms | `firmware/include/robot_config.h:53` |

Ramp đồng bộ nằm ở `update_ramp_targets()`: `command_rpm[]` là lệnh mong muốn, `target_rpm[]` là giá trị ramp; mọi bánh được scale theo bánh có delta lớn nhất để cùng tới đích và giữ hướng vector (`firmware/src/control.c:349-379`). Telemetry `rpm_setpoint` lấy từ `control_get_target_rpm()` nên phản ánh ramp, không phải lệnh thô.

---

## 3. Thông số host

| Thông số | Giá trị | Nguồn |
|---|---:|---|
| `pos_sync` | `True` (mặc định) | `host/robot_host/config.py:54` |
| `pos_sync_profile` | `trapezoid` | `host/robot_host/config.py:55` |
| `sync_ramp_rpm_per_s` | 600 | `host/robot_host/config.py:56` |
| `SYNC_ACCEL_FRACTION` | 0,25 | `host/robot_host/position.py:45` |
| `pos_v_max` / `pos_omega_max` | 0,6 m/s / 2,0 rad/s | `host/robot_host/config.py:41-42` |
| `pos_a_max` / `pos_alpha_max` | 0,8 m/s² / 3,0 rad/s² | `host/robot_host/config.py:45-46` |
| `pos_eps` / `pos_eps_theta_deg` | 0,010 m / 2,0° | `host/robot_host/config.py:47-48` |
| `pos_timeout` | 20 s | `host/robot_host/config.py:50` |
| CSV vị trí | 22 cột, thêm `t_x,t_y,t_theta,dt_sync` | `host/robot_host/position.py:24-43` |

CLI tương ứng: `--pos-unsync` tắt đồng bộ; `--pos-sync-profile linear|trapezoid` đổi biên dạng. Mặc định vẫn đồng bộ.

---

## 4. Kết quả `--sim --pos-suite`

Nguồn: `report/data/pos_suite.log`.

| Bài | Trạng thái | Sai số cuối (m) | Sai số góc (°) | Thời gian (s) | Vọt lố (%) | RMS tròn (m) |
|---|---|---:|---:|---:|---:|---:|
| đi tới (1; 0; 0°) | REACHED | 0,007 | 0,5 | 4,36 | 0,7 | 0,000 |
| đi tới (1; 1; 0°) | REACHED | 0,006 | 0,6 | 2,50 | 0,0 | 0,000 |
| đi tới (0; 0; 90°) | REACHED | 0,007 | 0,3 | 4,27 | 0,5 | 0,000 |
| hình vuông 1 m | REACHED | 0,008 | 0,2 | 8,43 | 0,0 | 0,000 |
| đường tròn r = 0,5 m | REACHED | 0,008 | 0,5 | 17,19 | 0,0 | 0,129 |
| về HOME (0; 0; 0°) | REACHED | 0,002 | 1,0 | 3,02 | 0,4 | 0,000 |
| **đồng bộ CŨ** (0;0;0) → (0,5;0,3;90°) | REACHED | 0,007 | 0,7 | 3,47 | 0,7 | 0,000 |
| **đồng bộ THỜI GIAN** (0;0;0) → (0,5;0,3;90°) | REACHED | 0,007 | 0,4 | 3,47 | 0,0 | 0,000 |

### 4.1. So sánh đồng bộ

Hai bài cuối dùng cùng điểm đầu/điểm đích, chỉ khác `pos_sync`:

| Đại lượng | CŨ | ĐỒNG BỘ THỜI GIAN |
|---|---:|---:|
| `t_x` (s) | 1,8257 | 1,8257 |
| `t_y` (s) | 1,4142 | 1,4142 |
| `t_theta` (s) | 1,6711 | 1,6711 |
| `dt_sync` (s) | **0,4115** | **0,0000** |
| thời gian chạy thực (s) | 3,47 | 3,47 |
| sai số cuối (m) | 0,007 | 0,007 |
| sai số góc (°) | 0,7 | 0,4 |

**Nhận xét:** ở chế độ cũ, trục y về đích sớm hơn trục x **0,4115 s** và θ về trước x **0,1546 s**. Ở chế độ đồng bộ, cả ba trục dùng chung `s(t)` nên `dt_sync = 0`; quỹ đạo X–Y là đường thẳng và góc xoay về cùng lúc. Thời gian chạy thực vẫn 3,47 s vì đây là thời gian vòng P hội tụ, không phải thời lượng tham chiếu.

---

## 5. Đáp ứng bậc tốc độ và ramp

Nguồn: `report/data/drive_step_*.csv`, `report/data/drive_ramp_sync_*.csv`.

### 5.1. Bậc tốc độ (tắt ramp mô phỏng để đo vòng PID)

| Đặt (RPM) | rise 90% (s) | Xác lập (RPM) | Vọt lố (%) |
|---:|---:|---:|---:|
| 100 | 0,20 | 100,0 | 0,0 |
| 200 | 0,20 | 200,0 | 0,0 |
| 300 | 0,21 | 300,0 | 0,0 |

Đây là mô hình quán tính bậc nhất `τ = 0,08 s` của `SimulatedLink`, không phải PID firmware thật. Số liệu dùng để kiểm tra công cụ đo, không thay thế nhận dạng động cơ thật.

### 5.2. Ramp đồng bộ 0 → (100, 300, 100, 300) RPM

| Bánh | Đặt (RPM) | rise 90% (s) | Xác lập (RPM) | Vọt lố (%) |
|---|---:|---:|---:|---:|
| FL | 100 | 0,57 | 100,0 | 0,0 |
| FR | 300 | 0,57 | 300,0 | 0,0 |
| RL | 100 | 0,57 | 100,0 | 0,1 |
| RR | 300 | 0,57 | 300,0 | 0,0 |

**Nhận xét:** cả 4 bánh cùng đạt 90% tại **0,57 s**, chứng minh ramp giữ tỉ lệ vector. Với 600 RPM/s, bánh 300 RPM cần 0,5 s để setpoint tới đích; cộng quán tính mô phỏng 0,08 s cho kết quả 0,57 s. Bánh 100 RPM cũng bị “kéo” chậm theo bánh 300 RPM, đúng thiết kế đồng bộ.

---

## 6. Hình báo cáo

| Tệp | Nội dung |
|---|---|
| `report/hinh/01_pid_step.png` | Đáp ứng bậc 0 → 100/200/300 RPM |
| `report/hinh/02_sync_xy.png` | Quỹ đạo X–Y cũ vs đồng bộ tới (0,5; 0,3; 90°) |
| `report/hinh/03_sync_axes.png` | Ba trục chuẩn hóa và `Δt_sync` cũ vs đồng bộ |
| `report/hinh/04_ramp_sync.png` | Ramp đồng bộ 0 → (100, 300, 100, 300) RPM |
| `report/hinh/05_square_circle.png` | Hình vuông 1 m và đường tròn r = 0,5 m |
| `report/hinh/06_fault_safety.png` | Timeline runaway/coastdown khi encoder ngược dấu |

Tái tạo bằng `python report/make_figures.py` (matplotlib 150 dpi, font DejaVu Sans).

---

## 7. Giá trị CHƯA ĐO trên robot thật

| Đại lượng | Trạng thái |
|---|---|
| Bán kính bánh hiệu dụng `R_eff` | CHƯA ĐO |
| Wheelbase / track thực tế | CHƯA ĐO |
| Dead-zone PWM từng bánh, từng chiều | CHƯA ĐO |
| RPM tối đa có tải / không tải | CHƯA ĐO |
| `MOTOR_INVERT_MASK` / `ENCODER_INVERT_MASK` xác nhận bằng quay tay | CHƯA XÁC NHẬN (đang dùng `0x00` / `0x0F`) |
| PID gain tối ưu trên robot thật | CHƯA ĐO (đang dùng mặc định) |
| Sai số vị trí/RMS trên mặt đất | CHƯA ĐO |
| Dòng điện/ nhiệt độ driver khi chạy 4 bánh | CHƯA ĐO |

---

## 8. Kết luận

- GĐ1–GĐ5 pass toàn bộ kiểm thử tự động và build firmware.
- Đồng bộ thời gian làm `dt_sync` giảm từ **0,4115 s** xuống **0** ở bài (0,5; 0,3; 90°), không làm tăng sai số cuối.
- Ramp đồng bộ 600 RPM/s đưa cả 4 bánh đạt 90% cùng lúc **0,57 s** ở bài trộn 100/300 RPM.
- Các kết luận định lượng về robot thật vẫn phải chờ số liệu mục 7; đặc biệt phải xác nhận dấu encoder bằng quay tay trước khi cấp 12 V.
