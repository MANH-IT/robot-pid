# Robot Mecanum PID

Robot di động 4 bánh Mecanum điều khiển phân tầng:

- **Cấp thấp – STM32F103C8T6 (Blue Pill):** đọc 4 encoder Hall (TIM2/TIM4 ở chế độ encoder + 2 bộ giải mã mềm qua EXTI10/EXTI8), chạy 4 bộ PID vòng kín chu kỳ 10 ms, xuất 4 cặp RPWM/LPWM 20 kHz (8 kênh) cho driver BTS7960, có ngắt E-STOP phần cứng, giao tiếp UART2 115200 bps và tự dừng sau 500 ms mất lệnh.
- **Cấp cao – Laptop/PC:** tính động học nghịch Mecanum, gửi lệnh vận tốc hoặc RPM, nhận telemetry 50 Hz, vẽ đồ thị và tính odometry. Kết nối robot qua USB-UART hoặc WiFi qua ESP8266 (cầu nối trong suốt UART-WiFi).

## Cấu trúc repo

```
.
├── firmware/                 # PlatformIO + STM32Cube HAL
│   ├── include/
│   │   ├── board.h           # chân encoder, RPWM/LPWM, UART, E-STOP, LED
│   │   ├── robot_config.h    # hình học, CPR, PID mặc định, chu kỳ
│   │   └── stm32f1xx_hal_conf.h
│   ├── src/
│   │   ├── main.c            # clock, GPIO, TIM PWM/encoder, UART, vòng lặp 10 ms
│   │   ├── encoder.c/.h      # TIM2/TIM4 phần cứng + giải mã mềm cho encoder 2 & 4
│   │   ├── motor.c/.h        # RPWM + LPWM cho BTS7960
│   │   ├── pid.c/.h          # PID anti-windup, derivative-on-measurement
│   │   ├── control.c/.h      # 4 PID + động học nghịch + manual + E-STOP + timeout
│   │   └── protocol.c/.h     # UART line protocol, telemetry
│   └── platformio.ini
├── esp8266/                  # NodeMCU V3, cầu nối trong suốt TCP ↔ UART
│   ├── src/main.cpp           # UART0 sau Serial.swap() (GPIO13/GPIO15)
│   ├── src/secrets.example.h  # mẫu SSID/mật khẩu; secrets.h được gitignore
│   └── platformio.ini
├── host/                     # Python 3 cho Laptop/PC
│   ├── main.py               # GUI Tkinter hoặc chế độ monitor
│   ├── web_control.py        # điều khiển qua trình duyệt (HTTP, token, POST)
│   ├── robot_host/
│   │   ├── config.py
│   │   ├── kinematics.py
│   │   ├── odometry.py
│   │   ├── odometry_map.py   # quỹ đạo X-Y, viewport, thống kê cho tab BẢN ĐỒ
│   │   ├── protocol.py
│   │   ├── link.py
│   │   ├── serial_link.py
│   │   ├── tcp_link.py       # WiFi TCP tới ESP8266
│   │   ├── discovery.py      # dò ESP qua UDP broadcast (port 8266)
│   │   ├── pulse.py          # tạo xung bậc thang/vuông cho tab XUNG
│   │   ├── sim_link.py
│   │   └── gui.py
│   └── tests/
├── tools/
│   └── step_response.py      # đo step response PID, xuất CSV
├── docs/
│   ├── architecture.md
│   ├── uart_protocol.md
│   ├── pinout.md
│   ├── calibration.md
│   ├── esp8266.md            # cầu nối WiFi UART
│   └── bom.md                # danh mục linh kiện
└── Makefile
```

## Chạy nhanh

### 1. Host mô phỏng (không cần phần cứng)

```bash
cd host
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements-dev.txt
python3 main.py --sim
```

Trên Linux, nếu nhãn hiện chữ dạng `\uXXXX`, Tk đang thiếu Xft. Với Conda, thay Tk bằng bản Xft:
`conda install --no-deps -c conda-forge "tk=8.6.13=xft_h2e05e87_1"`.

Phím tắt: `W/S` tiến-lùi, `A/D` đi ngang, `Q/E` xoay, `Space` dừng khẩn cấp
(phím hoạt động cả khi focus ở slider/ô nhập; có Caps Lock/IME cũng nhận).
Tab **RPM trực tiếp** gửi 4 RPM riêng và chỉnh PID online.
Tab **XUNG** phát xung bậc thang/xung vuông (biên độ, độ rộng, chu kỳ, số xung)
cho một bánh hoặc cả 4 để đo đáp ứng PID realtime; tự dừng khi WASD/E-STOP/ẩn cửa sổ.
Sau mỗi lần chạy, tab XUNG hiện **rise time / overshoot / settling / sai số xác lập**
của pha ON đầu tiên và **biểu đồ đích vs RPM thực** (bậc thang/vuông) ngay trên tab.
Giao diện có hai bộ màu sáng/tối: mở bằng `python3 main.py --sim --theme dark`
hoặc bấm nút **NỀN TỐI / NỀN SÁNG** ở góc phải header (đổi ngay, giữ nguyên giá trị đang nhập).
Lần chạy đầu hiện hướng dẫn 3 bước (kết nối, phím lái, E-STOP); bỏ chọn
“Không hiện lại lần sau” để xem lại, hoặc dùng `--no-onboarding`. Tuỳ chọn lưu tại
`~/.config/robot-pid/ui.json` (theo `$XDG_CONFIG_HOME`).
Nút **HỒ SƠ** trên header lưu/nạp/xóa cấu hình PID, dead-zone, tốc độ và giao diện;
file JSON nằm trong `~/.config/robot-pid/profiles` (đổi bằng `$ROBOT_PID_PROFILE_DIR`).
Nạp hồ sơ sẽ gửi luôn PID/dead-zone xuống robot và đổi theme nếu khác.
Biểu đồ RPM có **tạm dừng**, zoom 2–30 s, pan theo thời gian, cursor đọc RPM,
overlay setpoint nét đứt và xuất **PNG/CSV** đúng vùng đang xem (PNG dùng Pillow).
Tab **BẢN ĐỒ** vẽ quỹ đạo X-Y từ odometry: lưới tỷ lệ bằng nhau, robot Mecanum +
hướng/vector vận tốc, displacement và tổng quãng đường; có pan/zoom/fit, bám robot,
bật/tắt lưới, xóa trail (không reset odometry) và xuất CSV/PNG.
Card **KẾT NỐI** có ô IP/port, nút **Dò ESP** (UDP broadcast) và **Kết nối lại** ngay
trong app. Tab **NHẬT KÝ** lọc theo mức (Info/Cảnh báo/Lỗi), tự cuộn, copy và xuất
toàn bộ telemetry ra CSV.

### 2. Host với robot thật

Qua USB-UART có dây:

```bash
cd host
source .venv/bin/activate
python3 main.py --port /dev/ttyUSB0
```

Qua WiFi (ESP8266 cầu nối trong suốt):

```bash
python3 main.py --discover                # tự dò ESP qua UDP broadcast (khuyến nghị)
python3 main.py --tcp 172.20.10.10:8080   # hoặc dùng IP cố định do hotspot cấp
```

Linux cần quyền cổng serial nếu dùng USB-UART:

```bash
sudo usermod -aG dialout $USER
```

Nếu robot đi ngang ngược chiều, thêm `--invert-vy`; nếu xoay ngược chiều, thêm `--invert-omega`
(host tự tính động học nghịch và gửi RPM nên các cờ này có hiệu lực ngay, không cần nạp lại firmware).
Sau khi đo hình học thật, truyền `--wheelbase`, `--track`, `--wheel-radius` (mét).
Nếu một bánh quay ngược chiều tiến (đấu dây motor/encoder), xem mục "Đảo chiều bánh" trong [firmware/README.md](firmware/README.md).
Cấu hình ESP8266: [docs/esp8266.md](docs/esp8266.md).

### 3. Nạp firmware

```bash
cd firmware
pio run
pio run -t upload
```

Dùng ST-Link (mặc định). Nếu ST-Link báo `init mode failed`, nạp qua bootloader USART1:

```bash
pio run -e bluepill_serial -t upload
```

BOOT0=1, BOOT1=0; USB-TTL 3,3 V TX→PA10, RX→PA9, GND chung; sửa `upload_port`
(COMx) trong `platformio.ini`. Xong gạt BOOT0=0 và reset.
Nếu đã nối ST-Link `RST → R`, có thể thử `pio run -e bluepill_stlink_reset -t upload`
(connect-under-reset) trước khi chuyển sang USB-TTL.
**Ngắt 12 V động cơ và rút RPWM2/RPWM3** vì PA9/PA10 dùng chung với PWM 2 bánh.
Telemetry của STM32 đi qua USART2 (PA2/PA3) tới ESP8266/USB-UART, không qua USB của Blue Pill.

### 4. Kiểm thử

```bash
cd host
python3 -m pytest -q
```

### 5. Kết nối WiFi qua ESP8266

NodeMCU V3 (ESP8266) chạy như cầu nối trong suốt: nhận byte TCP từ laptop và chuyển nguyên văn xuống UART2 của STM32, theo chiều ngược lại cho telemetry. Firmware có sẵn tại `esp8266/src/main.cpp` (PlatformIO, `env:nodemcuv2`).

- ESP chạy **STA**, tự kết nối hotspot WiFi cấu hình trong `esp8266/src/secrets.h` (xem `secrets.example.h`); TCP server cổng `8080`.
- IP do hotspot cấp DHCP (ví dụ `172.20.10.10`) và **có thể đổi sau mỗi lần ESP khởi động lại**. Dùng `python3 main.py --discover` để tự dò (ESP trả lời UDP cổng 8266), hoặc `python3 main.py --tcp <IP_ESP>:8080`; ESP cũng quảng bá mDNS `robot.local`.
- Khi mất kết nối TCP, host tự xóa vận tốc đích và gửi `STOP` trước khi phát lại lệnh sau khi nối lại.
- Sau khi kết nối TCP, ESP gửi log khởi động (IP, WiFi) trước telemetry; USB không còn log sau `Serial.swap()`.
- Nếu dùng USB-UART có dây, giữ `--port /dev/ttyUSB0`.
- Nạp: `pio run -d esp8266 -t upload`.
- Hướng dẫn nạp và cấu hình ESP: [docs/esp8266.md](docs/esp8266.md).

### 6. Điều khiển bằng trình duyệt (tuỳ chọn)

`host/web_control.py` chạy HTTP server trên laptop rồi chuyển lệnh từ trình duyệt tới ESP8266.

```bash
cd host
ROBOT_WEB_TOKEN='chuoi-bi-mat' python3 web_control.py --host 172.20.10.10
# mở http://127.0.0.1:8000/?token=chuoi-bi-mat
```

- Mặc định chỉ nghe `127.0.0.1`. Dùng điện thoại trong LAN: thêm `--bind 0.0.0.0`
  (bắt buộc đặt `ROBOT_WEB_TOKEN`; nếu không script sẽ từ chối chạy).
- Token được đổi thành cookie `HttpOnly`/`SameSite=Strict` và tự xóa khỏi URL sau lần mở đầu.
- `/cmd` chỉ nhận `POST`, kiểm tra `Origin`, giới hạn tần suất và validate định dạng lệnh;
  `GET /cmd` bị từ chối (tránh prefetch/CSRF).
- Giao diện có slider tốc độ, nút giữ để chạy, STOP cố định đáy màn hình và Wake Lock giữ sáng màn hình.
- Telemetry realtime qua SSE tại `/events` (cookie/token như trang chính): hiển thị RPM 4 bánh,
  độ trễ telemetry, trạng thái link và mini chart RPM thực/setpoint. Tối đa 8 client SSE.
- Không có HTTPS tích hợp: chỉ dùng trong LAN tin cậy; nếu cần ra Internet, đặt sau reverse proxy TLS.
- Chạy nhanh qua Makefile: `make web TOKEN='chuoi-bi-mat'` (thêm `BIND=0.0.0.0` cho điện thoại).

## Giao thức UART tóm tắt

Host → STM32:

```
V,<vx>,<vy>,<omega>\n          # m/s, m/s, rad/s
R,<rpm1>,<rpm2>,<rpm3>,<rpm4>\n
STOP\n
PING\n
P,<1..4>,<kp>,<ki>,<kd>\n     # chỉnh PID online
D,<1..4>,<deadzone>\n         # bù dead-zone online
M,<1..4>,<duty>\n             # PWM vòng hở để hiệu chuẩn
```

STM32 → Host, 50 Hz:

```
T,<t_ms>,<rpm_actual_x10 x4>,<rpm_setpoint_x10 x4>\n
```

`rpm_actual_x10` / `rpm_setpoint_x10` là RPM × 10 (số nguyên) để tránh in số thực trên MCU.

Mất lệnh hợp lệ quá **500 ms** → STM32 đặt PWM = 0 và reset PID.
Chi tiết: [docs/uart_protocol.md](docs/uart_protocol.md).

## Phần cứng chính

| Khối | Linh kiện |
|---|---|
| Động cơ | 4 × JGB37-520 12 V, 333 RPM, hộp giảm tốc 1:30 |
| Encoder | Hall 2 kênh A/B: 11 PPR × hộp giảm tốc 1:30 × 4 = **1320 CPR** (bánh 1 & 3, encoder phần cứng TIM2/TIM4); bánh 2 & 4 giải mã mềm x2 (**ENCODER4_CPR = 660**) — RPM báo đúng, độ phân giải chỉ x2 — xem [docs/architecture.md](docs/architecture.md) |
| Bánh | Mecanum đường kính 80 mm, R = 0.04 m |
| Driver | 4 × **BTS7960** (IBT-2); firmware xuất **RPWM + LPWM** trực tiếp — tương thích, xem [docs/pinout.md](docs/pinout.md) |
| MCU | STM32F103C8T6 Blue Pill |
| Giao tiếp | NodeMCU V3 ESP8266 cầu nối trong suốt UART, hoặc USB-UART có dây |
| Host | Laptop/PC chạy Python 3 (Windows/Linux/macOS) |
| Nguồn | Pin Li-ion 5S 18 V danh định (21 V đầy) → buck 12 V (động cơ), buck 5 V (logic), buck 3,3 V (ESP8266) |

Danh mục linh kiện đầy đủ (số lượng, trạng thái mua): [docs/bom.md](docs/bom.md).
Sơ đồ chân và cảnh báo mức điện áp: [docs/pinout.md](docs/pinout.md).

## Hiệu chuẩn bắt buộc trên robot thật

Thông số lý thuyết chỉ là điểm khởi đầu. Giá trị khởi điểm trong `firmware/include/robot_config.h`: `Kp = 0.0035`, `Ki = 0.015`, `Kd = 0.00015`, dead-zone `0.08`, `MAX_WHEEL_RPM = 333`, `ENCODER_CPR = 1320`, `ENCODER4_CPR = 660`. Cần đo:

1. Dead-zone PWM từng bánh, riêng chiều tiến/lùi.
2. Đặc tính PWM → RPM có tải và không tải.
3. PID từng bánh: thời gian xác lập < 0.3 s, overshoot < 10%.
4. Bán kính bánh hiệu dụng `Reff` bằng cách chạy 2 m và so sánh odometry.
5. Dấu encoder và dấu `vy` (đi ngang) của từng bánh.

Quy trình chi tiết: [docs/calibration.md](docs/calibration.md).

## An toàn

- Encoder Hall thường dùng 5 V. **Không nối trực tiếp vào STM32 3,3 V** nếu chưa kiểm tra; dùng level shifter hoặc cầu chia áp.
- Nối chung GND giữa pin, buck, STM32, driver, ESP8266 và USB-UART.
- ESP8266 (NodeMCU V3) dùng logic 3,3 V, cấp qua VIN 5 V hoặc buck 3,3 V đủ dòng (đỉnh ~500 mA); không lấy từ chân 3V3 của Blue Pill.
- E-STOP có hai lớp: cắt nguồn động cơ và ngõ vào PC0/EXTI0 của STM32. Firmware **chốt** trạng thái dừng (`emergency_flag`) khi có cạnh xuống; nếu nút E-STOP đang giữ (LOW) tại thời điểm boot, firmware cũng chốt dừng ngay. Cờ chỉ được xóa khi reset MCU (nút reset) hoặc cắt nguồn hoàn toàn, không có lệnh UART để clear.
- Khi hiệu chuẩn PID, kê bánh khỏi mặt bàn hoặc đặt robot trong khu vực an toàn.
- Luôn có nút dừng khẩn cấp vật lý cắt nguồn động cơ.

## Giấy phép

MIT. Xem [LICENSE](LICENSE).
