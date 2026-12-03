# Robot Mecanum PID

Robot di động 4 bánh Mecanum điều khiển phân tầng:

- **Cấp thấp – STM32F103C8T6 (Blue Pill):** đọc 4 encoder Hall (TIM2/TIM4 cho M1/M3; EXTI trên cả kênh A và B cho M2/M4, đều giải mã x4), chạy 4 bộ PID vòng kín chu kỳ 10 ms, xuất 4 cặp RPWM/LPWM 20 kHz (8 kênh) cho driver BTS7960, dừng điều khiển qua lệnh `STOP` và tự dừng sau 500 ms mất lệnh, giao tiếp UART2 230400 bps. Robot hiện **không có nút E-STOP vật lý**. Clock mặc định HSI 64 MHz; có thể build 72 MHz qua `-DROBOT_SYSCLK_HZ=72000000u` (xem `firmware/README.md`).
- **Cấp cao – Laptop/PC:** tính động học nghịch Mecanum, gửi lệnh vận tốc hoặc RPM, nhận telemetry 25 Hz, vẽ đồ thị và tính odometry. Kết nối robot qua USB-UART hoặc WiFi qua ESP8266 (yêu cầu token AUTH; telemetry `T/V/F/PONG`).

## Cấu trúc repo

```
.
├── firmware/                 # PlatformIO + STM32Cube HAL
│   ├── include/
│   │   ├── board.h           # chân encoder, RPWM/LPWM, UART, LED; PC0 reserved
│   │   ├── robot_config.h    # hình học, CPR, PID mặc định, chu kỳ
│   │   └── stm32f1xx_hal_conf.h
│   ├── src/
│   │   ├── main.c            # clock, GPIO, TIM PWM/encoder, UART, vòng lặp 10 ms
│   │   ├── encoder.c/.h      # TIM2/TIM4 phần cứng + giải mã mềm cho encoder 2 & 4
│   │   ├── motor.c/.h        # RPWM + LPWM cho BTS7960
│   │   ├── pid.c/.h          # PID anti-windup, derivative-on-measurement
│   │   ├── control.c/.h      # 4 PID + động học nghịch + manual + STOP/fault + timeout
│   │   └── protocol.c/.h     # UART line protocol, telemetry, STOP/FRST/F
│   └── platformio.ini
├── esp8266/                  # NodeMCU V3, AUTH + whitelist TCP ↔ UART
│   ├── src/main.cpp           # UART0 sau Serial.swap() (GPIO13/GPIO15)
│   ├── src/secrets.example.h  # mẫu SSID/mật khẩu; secrets.h được gitignore
│   └── platformio.ini
├── host/                     # Python 3 cho Laptop/PC
│   ├── main.py               # GUI Tkinter hoặc chế độ monitor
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

Giao diện Tk Desktop (`host/main.py`) là giao diện điều khiển chính. Host cũng có CLI telemetry qua `main.py --monitor` và công cụ kiểm tra TCP thụ động `host/tools/tcp_telemetry_probe.py`; probe chỉ gửi `AUTH` và không phát lệnh điều khiển. GUI không phải chế độ chỉ đọc. Trên Windows:

```cmd
cd /d D:\Robot-PID\host
set ROBOT_CONTROL_TOKEN=<token-của-bạn>
python main.py --tcp 172.20.10.10:8080
```

Mô phỏng và tự tìm ESP8266:

```cmd
python main.py --sim
python main.py --discover
```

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

Phím tắt: `W/S` tiến-lùi, `A/D` đi ngang, `Q/E` xoay, `Space` gửi `STOP` (dừng điều khiển)
(phím hoạt động cả khi focus ở slider/ô nhập; có Caps Lock/IME cũng nhận).
Tab **RPM trực tiếp** gửi 4 RPM riêng và chỉnh PID online; card **KIỂM TRA DẤU** chạy duty nhỏ và đọc RPM hồi tiếp để kiểm tra dấu encoder/motor. CLI tương đương: `python3 main.py --port COM9 --sign-check 1`.
Tab **XUNG** phát xung bậc thang/xung vuông (biên độ, độ rộng, chu kỳ, số xung)
cho một bánh hoặc cả 4 để đo đáp ứng PID realtime; tự dừng khi WASD/STOP/ẩn cửa sổ.
Sau mỗi lần chạy, tab XUNG hiện **rise time / overshoot / settling / sai số xác lập**
của pha ON đầu tiên và **biểu đồ đích vs RPM thực** (bậc thang/vuông) ngay trên tab.
Giao diện có hai bộ màu sáng/tối: mở bằng `python3 main.py --sim --theme dark`
hoặc bấm nút **NỀN TỐI / NỀN SÁNG** ở góc phải header (đổi ngay, giữ nguyên giá trị đang nhập).
Lần chạy đầu hiện hướng dẫn 3 bước (kết nối, phím lái, STOP); bỏ chọn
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
Tab **VỊ TRÍ** điều khiển cascade trên host: nhập `x_d`, `y_d`, `θ_d` (độ), chọn
`tương đối`, rồi bấm **Đi tới**; có sẵn nút hình vuông 1 m, đường tròn r=0,5 m và
**Hủy**. Card **HOME / VỊ TRÍ BAN ĐẦU** cho phép đặt `x0/y0/θ0`, lấy vị trí hiện tại
làm HOME, về HOME, hoặc tự về HOME sau khi xong hình vuông/đường tròn. Tham số vòng
ngoài chỉnh trực tiếp trên tab, mỗi lần chạy hiện sai số, thời gian, vọt lố/RMS và
tự lưu CSV 18 cột. Bản đồ vẽ nét đứt quỹ đạo tham chiếu, mục tiêu và marker HOME;
WASD/QE, `Space`, mất telemetry hoặc mất kết nối sẽ hủy mục tiêu.
CLI tương đương: `python3 main.py --sim --pos-goal 1 0 0`,
`--init-pose X Y THETA_DEG`, `--pos-shape square|circle`, `--pos-suite` (3 điểm +
square + circle + về HOME). Cờ
`--pos-kpx`, `--pos-kpy`, `--pos-kp-theta`, `--pos-v-max`, `--pos-omega-max`,
`--pos-v-min`, `--pos-omega-min`, `--pos-a-max`, `--pos-alpha-max`, `--pos-eps`,
`--pos-eps-theta-deg`, `--pos-hold-time`, `--pos-timeout`, `--pos-circle-radius`,
`--pos-circle-speed`, `--pos-csv-dir` ghi đè cấu hình; không sửa firmware.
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

Qua WiFi (ESP8266 cầu nối dòng `T/V/F/PONG`, yêu cầu token AUTH):

```bash
export ROBOT_CONTROL_TOKEN="<token-của-bạn>"
python3 main.py --discover                # tự dò ESP qua UDP broadcast (khuyến nghị)
python3 main.py --tcp 172.20.10.10:8080   # hoặc dùng IP cố định do hotspot cấp
```

Token phải khớp giá trị `ROBOT_CONTROL_TOKEN` lúc build ESP; không lưu token vào repo. Xem [docs/esp8266.md](docs/esp8266.md).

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

Env mặc định trong `firmware/platformio.ini` là `bluepill_uart`: nạp qua ROM UART Bootloader (USART1) bằng USB-TTL 3,3 V. Env này không khóa cổng cố định, nên truyền cổng USB-TTL thực tế lúc nạp:

```bash
pio run -t upload --upload-port COMx
```

STM32F103C8T6 chỉ hỗ trợ USART1 ở ROM Bootloader (AN2606), không hỗ trợ USART2. Theo cấu hình trong repo: BOOT0=1, BOOT1/PB2=0; USB-TTL 3,3 V TX→PA10, RX→PA9, GND chung; sau khi nạp gạt BOOT0=0 rồi reset.

**Trước khi nạp qua UART: ngắt nguồn động cơ 12 V và rút dây LPWM M2 (FR)/RPWM M4 (RR) khỏi driver.** PA9/PA10 dùng chung với LPWM M2/RPWM M4 của BTS7960 (xem ghi chú trong `firmware/platformio.ini`).

Để nạp bằng ST-Link, chọn env `bluepill_f103c8` (`upload_protocol = stlink`):

```bash
pio run -e bluepill_f103c8 -t upload
```

Nếu đã nối ST-Link `RST → R`, dùng env `bluepill_stlink_reset` (connect-under-reset). Env `bluepill_serial` giữ cổng `COM8` cố định và `upload_protocol = serial`.

Telemetry của STM32 đi qua USART2 (PA2/PA3) tới ESP8266/USB-UART, không qua USB của Blue Pill.

### 4. Kiểm thử

```bash
cd host
python3 -m pytest -q
```

### 5. Kết nối WiFi qua ESP8266

NodeMCU V3 (ESP8266) giữ nguyên framing dòng `\n` giữa TCP và UART2. Chiều STM32 → host chỉ chuyển tiếp telemetry/sự kiện (`T/V/F/PONG`); chiều host → STM32 cần `AUTH,<token>` rồi mới chuyển tiếp lệnh điều khiển theo whitelist. Firmware có sẵn tại `esp8266/src/main.cpp` (PlatformIO, `env:nodemcuv2`).

- ESP chạy **STA**, tự kết nối hotspot WiFi cấu hình trong `esp8266/src/secrets.h` (xem `secrets.example.h`); TCP server cổng `8080`.
- IP do hotspot cấp DHCP (ví dụ `172.20.10.10`) và **có thể đổi sau mỗi lần ESP khởi động lại**. Dùng `python3 main.py --discover` để tự dò (ESP trả lời UDP cổng 8266), hoặc `python3 main.py --tcp <IP_ESP>:8080`; ESP cũng quảng bá mDNS `robot.local`.
- Khi mất kết nối TCP, host tự xóa vận tốc đích và gửi `STOP` trước khi phát lại lệnh sau khi nối lại.
- Sau khi kết nối TCP, ESP gửi log khởi động (IP, WiFi) trước telemetry; USB không còn log sau `Serial.swap()`.
- Nếu dùng USB-UART có dây, giữ `--port /dev/ttyUSB0`.
- Nạp: `ROBOT_CONTROL_TOKEN="<token-của-bạn>" pio run -d esp8266 -t upload`.
- Hướng dẫn nạp và cấu hình ESP: [docs/esp8266.md](docs/esp8266.md).

## Giao thức UART tóm tắt

Host → STM32:

```
V,<vx>,<vy>,<omega>\n          # m/s, m/s, rad/s
R,<rpm1>,<rpm2>,<rpm3>,<rpm4>\n
STOP\n
FRST\n                         # xóa fault latch khi an toàn
PING\n
P,<1..4>,<kp>,<ki>,<kd>\n     # chỉnh PID online
D,<1..4>,<deadzone>\n         # bù dead-zone online
M,<1..4>,<duty>\n             # PWM vòng hở để hiệu chuẩn
```

STM32 → Host, 25 Hz:

```
T,<t_ms>,<rpm_actual_x10 x4>,<rpm_setpoint_x10 x4>\n
F,<code>,<mask>\n           # khi latch fault đổi; lặp mỗi 1 s khi còn fault; F,0,0 sau FRST thành công
O,<rx_dropped>,<line_overflow>\n  # chỉ khi bộ đếm tràn đổi, tối đa 1 lần/giây; chỉ nhận qua USB-UART
FRST,ERR,NOFAULT\n          # hoặc FRST,ERR,UNSAFE
```

`rpm_actual_x10` / `rpm_setpoint_x10` là RPM × 10 (số nguyên) để tránh in số thực trên MCU.

Mất lệnh hợp lệ quá **500 ms** → STM32 đặt PWM = 0 và reset PID.
Chi tiết: [docs/uart_protocol.md](docs/uart_protocol.md).

## Phần cứng chính

| Khối | Linh kiện |
|---|---|
| Động cơ | 4 × JGB37-520 12 V, 333 RPM, hộp giảm tốc 1:30 |
| Encoder | Hall 2 kênh A/B: 11 PPR × hộp giảm tốc 1:30 × giải mã x4 = **1320 CPR** cho cả 4 bánh. M1/M3 dùng TIM2/TIM4; M2/M4 dùng EXTI trên cả A và B (PB10/PB11, PB8/PB9) — xem [docs/architecture.md](docs/architecture.md) |
| Bánh | Mecanum đường kính 80 mm, R = 0.04 m |
| Driver | 4 × **BTS7960** (IBT-2); firmware xuất **RPWM + LPWM** trực tiếp — tương thích, xem [docs/pinout.md](docs/pinout.md) |
| MCU | STM32F103C8T6 Blue Pill |
| Giao tiếp | NodeMCU V3 ESP8266 (AUTH + whitelist TCP ↔ UART, telemetry `T/V/F/PONG`), hoặc USB-UART có dây |
| Host | Laptop/PC chạy Python 3 (Windows/Linux/macOS) |
| Nguồn | Pin Li-ion 5S 18 V danh định (21 V đầy) → buck 12 V (động cơ), buck 5 V (logic), buck 3,3 V (ESP8266) |

Danh mục linh kiện đầy đủ (số lượng, trạng thái mua): [docs/bom.md](docs/bom.md).
Sơ đồ chân và cảnh báo mức điện áp: [docs/pinout.md](docs/pinout.md).

## Hiệu chuẩn bắt buộc trên robot thật

Thông số lý thuyết chỉ là điểm khởi đầu. Giá trị khởi điểm trong `firmware/include/robot_config.h`: `Kp = 0.0035`, `Ki = 0.015`, `Kd = 0.00015`, dead-zone `0.08`, `MAX_WHEEL_RPM = 333`, `ENCODER_CPR = 11 × 30 × 4 = 1320` (dùng chung cho 4 bánh). Cần đo:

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
- Robot hiện **chưa có nút E-STOP vật lý**. PC0 chỉ để dự phòng, đánh dấu `RESERVED / NOT CONNECTED`; firmware không đọc chân này, không cấu hình EXTI0 và không chốt dừng lúc boot.
- `STOP` qua UART/TCP, timeout 500 ms và fault feedback encoder chỉ là **cơ chế dừng điều khiển**: đặt duty PWM 4 bánh về 0 và đưa controller về trạng thái an toàn. Chúng **không cắt nguồn động cơ**.
- Để có dừng khẩn cấp thực sự, cần bổ sung mạch ngắt công suất động cơ độc lập với firmware (cầu chì + công tắc/contact cắt VM 12 V trước driver).
- Khi hiệu chuẩn PID, kê bánh khỏi mặt bàn hoặc đặt robot trong khu vực an toàn.

## Giấy phép

MIT. Xem [LICENSE](LICENSE).
