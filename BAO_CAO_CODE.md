# BÁO CÁO ĐỐI CHIẾU CODE

## A. THIẾT BỊ VÀ CẤU HÌNH PHẦN CỨNG

### A.1. Linh kiện/module mà code đang dùng hoặc giả định có

- Vi điều khiển STM32F103C8T6 (Blue Pill), ARM Cortex-M3, 72 MHz, 64 KB Flash, 20 KB SRAM: `docs/bom.md:7`; board `bluepill_f103c8`, framework `stm32cube`: `firmware/platformio.ini:6-9`.
- Mạch nạp ST-Link V2 (SWD): `docs/bom.md:8`; env nạp ST-Link: `firmware/platformio.ini:6-10`, `firmware/platformio.ini:37-40`.
- ESP8266EX dạng bo mạch phát triển WiFi 2.4 GHz, logic 3,3 V: `docs/bom.md:9`; firmware bridge dùng env `nodemcuv2` (NodeMCU V3): `esp8266/platformio.ini:1-10`, `docs/esp8266.md:7`.
- 4 module driver cầu H BTS7960, điều khiển bằng RPWM + LPWM: `docs/bom.md:10`; firmware dùng cặp kênh `TIM1_CHx + TIM3_CHx`: `firmware/src/motor.c:10-24`.
- 4 động cơ DC giảm tốc JGB37-520 12 V, 333 RPM, encoder Hall A/B: `docs/bom.md:11`; `MAX_WHEEL_RPM = 333.0f`: `firmware/include/robot_config.h:46`.
- 4 bánh Mecanum đường kính 80 mm: `docs/bom.md:12`; bán kính dùng trong code `WHEEL_RADIUS_M = 0.04f`: `firmware/include/robot_config.h:35`.
- Khung gầm mica 200 x 200 mm: `docs/bom.md:13`.
- Buck 20 A 21 V → 12 V cho 4 driver: `docs/bom.md:14`, `docs/pinout.md:5-8`.
- LM2596 21 V → 5 V / 3 A: `docs/bom.md:15`, `docs/pinout.md:7`.
- Đế lấy nguồn pin 4 cm: `docs/bom.md:16`.
- Pin Li-ion 5S, 18 V danh định / 21 V đầy, 6,0 Ah, BMS: `docs/bom.md:17`, `docs/pinout.md:5`.
- Buck 3,3 V: 5 V → 3,3 V, đỉnh > 500 mA cho ESP8266: `docs/bom.md:18`, `docs/pinout.md:8`.
- Dây silicon 14 AWG 2 m, dây jumper 20 sợi, terminal/connector, 16 cọc trụ đồng 40 mm, đế HW-389 cho NodeMCU: `docs/bom.md:19-23`.
- Host Python chạy GUI Tkinter/teleop, nhận telemetry 25 Hz: `README.md:6`, `docs/architecture.md:7-11`.
- USB-UART 3,3 V (CP2102/CH340) thay WiFi: `docs/pinout.md:253-262`; NodeMCU V3 có USB CH340G: `docs/bom.md:47`.
- Nút E-STOP vật lý: **KHÔNG CÓ TRONG CODE**; PC0 được ghi `RESERVED / NOT CONNECTED`, không cấu hình GPIO/EXTI: `firmware/include/board.h:12`, `firmware/include/board.h:97-102`, `docs/uart_protocol.md:217-224`.

### A.2. Thông số động cơ/encoder trong code

- Encoder: `ENCODER_PPR_MOTOR = 11.0f` PPR motor; `ENCODER_GEAR_RATIO = 30.0f`; `ENCODER_DECODE_MULT = 4.0f`: `firmware/include/robot_config.h:40-44`.
- `ENCODER_CPR = ENCODER_PPR_MOTOR * ENCODER_GEAR_RATIO * ENCODER_DECODE_MULT`, tức `11.0f * 30.0f * 4.0f`: `firmware/include/robot_config.h:45`; repo ghi rõ `1320 CPR` cho cả 4 bánh: `README.md:223`, `docs/architecture.md:76-79`.
- Giải mã x4:
  - M1/M3 dùng TIM2/TIM4 chế độ `TIM_ENCODERMODE_TI12`: `firmware/src/main.c:160-186`, `firmware/src/main.c:188`, `firmware/src/main.c:224`.
  - M2/M4 dùng EXTI trên cả hai kênh A/B, GPIO `GPIO_MODE_IT_RISING_FALLING`: `firmware/src/main.c:257-281`; bảng quadrature x4: `firmware/src/encoder.c:5-13`.
- Tốc độ tối đa: `MAX_WHEEL_RPM = 333.0f`: `firmware/include/robot_config.h:46`.
- Bán kính bánh: `WHEEL_RADIUS_M = 0.04f`: `firmware/include/robot_config.h:35`.
- Tên định danh `Lx`/`Ly`: **KHÔNG CÓ TRONG CODE**. Code dùng `WHEELBASE_M = 0.25f`, `TRACK_WIDTH_M = 0.20f`, `YAW_ARM_M = ((WHEELBASE_M + TRACK_WIDTH_M) * 0.5f)`: `firmware/include/robot_config.h:34-38`.
- Host dùng cùng các thông số qua CLI mặc định: `wheel_radius = 0.04`, `wheelbase = 0.25`, `track = 0.20`, `counts_per_rev = 1320`, `max_wheel_rpm = 333.0`: `host/robot_host/config.py:22-31`.

### A.3. Clock hệ thống STM32

- Mặc định: `ROBOT_SYSCLK_HZ = 64000000u`, ghi chú `HSI/2 × PLL16 = 64 MHz`: `firmware/include/robot_config.h:8-14`.
- Cấu hình thực: `RCC_OSCILLATORTYPE_HSI`, `RCC_HSI_ON`, `PLLSource = RCC_PLLSOURCE_HSI_DIV2`, `PLLMUL = RCC_PLL_MUL16`, `SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK`, `AHBCLKDivider = RCC_SYSCLK_DIV1`, `APB1CLKDivider = RCC_HCLK_DIV2`, `APB2CLKDivider = RCC_HCLK_DIV1`: `firmware/src/main.c:87-122`.
- Build tùy chọn 72 MHz khi có HSE 8 MHz: `-DROBOT_SYSCLK_HZ=72000000u`, dùng `RCC_OSCILLATORTYPE_HSE`, `PLLMUL = RCC_PLL_MUL9`: `firmware/include/robot_config.h:10-11`, `firmware/src/main.c:92-101`; lệnh build: `firmware/README.md:20-27`.
- Timer PWM nhận clock bằng `ROBOT_SYSCLK_HZ` theo ghi chú trong code: `firmware/include/robot_config.h:16-17`; docs ghi HCLK mặc định 64 MHz, TIM1/TIM3/TIM2/TIM4 đều nhận 64 MHz: `docs/pinout.md:303-306`.

## B. MẠCH NGUYÊN LÝ / ĐẤU DÂY

### B.4. Bảng đầy đủ các chân STM32 đang dùng

| Chân | Chức năng | Timer/ngoại vi + kênh | Nối tới | Nguồn |
|---|---|---|---|---|
| PA0 | Encoder M1 (FL) kênh A | TIM2_CH1, encoder mode TI12 | Encoder #1 A | `firmware/include/board.h:36-41`; `docs/pinout.md:276` |
| PA1 | Encoder M1 (FL) kênh B | TIM2_CH2, encoder mode TI12 | Encoder #1 B | `firmware/include/board.h:36-41`; `docs/pinout.md:277` |
| PA2 | USART2_TX | USART2 | RX của ESP8266 GPIO13 hoặc RX USB-UART | `firmware/include/board.h:89-94`; `docs/pinout.md:278`; `docs/esp8266.md:53` |
| PA3 | USART2_RX | USART2 | TX của ESP8266 GPIO15 hoặc TX USB-UART | `firmware/include/board.h:89-94`; `docs/pinout.md:279`; `docs/esp8266.md:54` |
| PA5 | DRV_EN chung, active high | GPIO output | Chân enable chung driver (nếu dùng) | `firmware/include/board.h:88-89`; `docs/pinout.md:280` |
| PA6 | RPWM M1 (FL) | TIM3_CH1 | Driver #1 RPWM | `firmware/include/board.h:67-68`; `docs/pinout.md:281` |
| PA7 | LPWM M1 (FL) | TIM3_CH2 | Driver #1 LPWM | `firmware/include/board.h:79-80`; `docs/pinout.md:282` |
| PA8 | RPWM M2 (FR) | TIM1_CH1 | Driver #2 RPWM | `firmware/include/board.h:69-70`; `docs/pinout.md:283` |
| PA9 | LPWM M2 (FR); dùng chung USART1_RX khi nạp bootloader | TIM1_CH2; USART1_RX | Driver #2 LPWM; USB-TTL TX khi nạp | `firmware/include/board.h:81-82`; `firmware/platformio.ini:18-23`; `docs/pinout.md:284`, `docs/pinout.md:264-269` |
| PA10 | RPWM M4 (RR); dùng chung USART1_TX khi nạp bootloader | TIM1_CH3; USART1_TX | Driver #4 RPWM; USB-TTL RX khi nạp | `firmware/include/board.h:73-74`; `firmware/platformio.ini:18-23`; `docs/pinout.md:285`, `docs/pinout.md:264-269` |
| PA11 | LPWM M4 (RR) | TIM1_CH4 | Driver #4 LPWM | `firmware/include/board.h:85-86`; `docs/pinout.md:286` |
| PB0 | RPWM M3 (RL) | TIM3_CH3 | Driver #3 RPWM | `firmware/include/board.h:71-72`; `docs/pinout.md:287` |
| PB1 | LPWM M3 (RL) | TIM3_CH4 | Driver #3 LPWM | `firmware/include/board.h:83-84`; `docs/pinout.md:288` |
| PB6 | Encoder M3 (RL) kênh A | TIM4_CH1, encoder mode TI12 | Encoder #3 A | `firmware/include/board.h:50-55`; `docs/pinout.md:289` |
| PB7 | Encoder M3 (RL) kênh B | TIM4_CH2, encoder mode TI12 | Encoder #3 B | `firmware/include/board.h:50-55`; `docs/pinout.md:290` |
| PB8 | Encoder M4 (RR) kênh A | EXTI8 + GPIO input both edges | Encoder #4 A | `firmware/include/board.h:57-62`; `firmware/src/main.c:270-275`; `docs/pinout.md:291` |
| PB9 | Encoder M4 (RR) kênh B | EXTI9 + GPIO input both edges | Encoder #4 B | `firmware/include/board.h:57-62`; `firmware/src/main.c:277-281`; `docs/pinout.md:292` |
| PB10 | Encoder M2 (FR) kênh A | EXTI10 + GPIO input both edges | Encoder #2 A | `firmware/include/board.h:43-48`; `firmware/src/main.c:257-262`; `docs/pinout.md:293` |
| PB11 | Encoder M2 (FR) kênh B | EXTI11 + GPIO input both edges | Encoder #2 B | `firmware/include/board.h:43-48`; `firmware/src/main.c:264-268`; `docs/pinout.md:294` |
| PC0 | RESERVED / NOT CONNECTED | Không cấu hình GPIO, không EXTI | Không nối | `firmware/include/board.h:97-102`; `firmware/src/main.c:283`; `docs/pinout.md:295`, `docs/pinout.md:313-318` |
| PC13 | LED onboard, active low | GPIO output push-pull | LED trên board | `firmware/include/board.h:104-108`; `firmware/src/main.c:249-255`; `docs/pinout.md:296` |
| PA13 | SWDIO | SWJ/SWD mặc định | ST-Link SWDIO | `firmware/include/board.h:110-111`; `firmware/src/main.c:247`; `docs/pinout.md:297` |
| PA14 | SWCLK | SWJ/SWD mặc định | ST-Link SWCLK | `firmware/include/board.h:112-113`; `firmware/src/main.c:247`; `docs/pinout.md:298` |
| NRST | Reset | — | ST-Link R khi dùng connect-under-reset | `firmware/platformio.ini:36-40`; `docs/pinout.md:239-247` |
| BOOT0, BOOT1/PB2 | Chọn ROM bootloader | — | BOOT0=1, BOOT1=0 lúc nạp UART; sau nạp BOOT0=0 | `firmware/platformio.ini:18-23`; `docs/pinout.md:264-269` |
| 3V3 | Nguồn logic | — | Cầu chia áp / tham chiếu 3,3 V | `docs/pinout.md:299` |
| 5V | Nguồn vào Blue Pill | — | Bus 5 V | `docs/pinout.md:300`, `docs/pinout.md:181-191` |
| GND | Ground | — | Điểm sao GND | `docs/pinout.md:301`, `docs/pinout.md:34-38` |

Thứ tự bánh trong code là M1=FL, M2=FR, M3=RL, M4=RR: `firmware/include/board.h:17-23`; `docs/pinout.md:303`.

### B.5. Cách đọc 4 encoder; remap chân; tắt JTAG

- M1 (FL): TIM2_CH1/CH2 trên PA0/PA1; M3 (RL): TIM4_CH1/CH2 trên PB6/PB7: `firmware/include/board.h:36-41`, `firmware/include/board.h:50-55`; khởi tạo `encoder_init(... &htim2 ...)` và `encoder_init(... &htim4 ...)`: `firmware/src/control.c:162-173`.
- Cả TIM2 và TIM4 dùng chung `MX_TIM_Encoder_Common()`: `Prescaler = 0`, `Period = 65535`, `EncoderMode = TIM_ENCODERMODE_TI12`, `IC1Polarity/IC2Polarity = TIM_ICPOLARITY_RISING`, `IC1Prescaler/IC2Prescaler = TIM_ICPSC_DIV1`, `IC1Filter = IC2Filter = 6`: `firmware/src/main.c:160-186`; `HAL_TIM_Encoder_Start(timer, TIM_CHANNEL_ALL)`: `firmware/src/encoder.c:70-75`.
- M2 (FR): PB10 = EXTI10 (A), PB11 = EXTI11 (B); M4 (RR): PB8 = EXTI8 (A), PB9 = EXTI9 (B): `firmware/include/board.h:43-48`, `firmware/include/board.h:57-62`. Cả 4 chân được cấu hình `GPIO_MODE_IT_RISING_FALLING`, `GPIO_PULLUP`, `GPIO_SPEED_FREQ_HIGH`: `firmware/src/main.c:257-281`.
- NVIC bật `EXTI9_5_IRQn` và `EXTI15_10_IRQn`, priority `1u`, subpriority `0u`: `firmware/src/main.c:288-294`; ISR gọi `control_encoder_isr(MOTOR_M4)` cho PB8/PB9 và `control_encoder_isr(MOTOR_M2)` cho PB10/PB11: `firmware/src/main.c:412-434`; `control_encoder_isr()` gọi `encoder_handle_edge()`: `firmware/src/control.c:443-448`.
- Giải mã mềm dùng bảng 16 trạng thái `(prev_state << 2) | state`, cạnh không hợp lệ có giá trị `0` thì không cộng count: `firmware/src/encoder.c:5-13`, `firmware/src/encoder.c:80-100`.
- Remap chân: **KHÔNG CÓ TRONG CODE**; code chỉ bật clock AFIO tại `HAL_MspInit()`: `firmware/src/main.c:307-311`, không có lệnh `__HAL_AFIO_REMAP_*`.
- Tắt JTAG/full SWJ để giải phóng PA15/PB3/PB4: **KHÔNG CÓ TRONG CODE**. Code ghi chú PA13/PA14 giữ nguyên cấu hình SWJ mặc định sau reset: `firmware/include/board.h:14`, `firmware/src/main.c:247`.

### B.6. R_EN / L_EN của BTS7960

- Firmware **không điều khiển R_EN/L_EN**: repo ghi rõ `Firmware không điều khiển R_EN/L_EN` và `phải nối cố định lên mức active theo module (thường 5 V)`: `docs/pinout.md:150`.
- Bảng đấu dây ghi `EN (nếu có) | 5 V (qua 10 kΩ hoặc nối thẳng) — phải BẬT để motor chạy`: `docs/pinout.md:152-161`, cụ thể dòng `docs/pinout.md:158`.
- Ghi chú tương thích BTS7960: `Chỉ cần đảm bảo module được cấp VCC 5 V và R_EN/L_EN = mức active (thường 5 V). Firmware không sinh tín hiệu Enable.`: `docs/pinout.md:172`; firmware README nhắc trạng thái lúc reset/boot phụ thuộc mạch kéo mức phần cứng: `firmware/README.md:148`.

### B.7. Nối STM32 – ESP8266

- STM32 dùng USART2, PA2 = TX, PA3 = RX, baudrate `UART_BAUDRATE = 230400u`, 8 data / no parity / 1 stop: `firmware/include/board.h:89-94`, `firmware/include/robot_config.h:80-84`, `firmware/src/main.c:226-237`.
- ESP8266 dùng UART0 sau `Serial.swap()`: RX = GPIO13, TX = GPIO15, baud `LINK_BAUD = 230400`: `esp8266/src/main.cpp:11-18`, `esp8266/src/main.cpp:223-249`, `esp8266/src/main.cpp:871-877`.
- Đấu nối: STM32 PA2 → ESP GPIO13, STM32 PA3 ← ESP GPIO15, GND chung: `docs/esp8266.md:48-60`, `docs/pinout.md:197-210`.
- Giao tiếp theo dòng `\n`; ESP lỏng `\r` khi nhận TCP/UART: `esp8266/src/main.cpp:627-629`, `esp8266/src/main.cpp:968-972`; STM32 bỏ `\r` trong `protocol_process()`: `firmware/src/protocol.c:269-292`.

### B.8. File mô phỏng đấu dây và nguồn cấp

- File mô phỏng đấu dây kèm phần mềm (Wokwi/Tinkercad/Proteus/Falstad hoặc tương đương): **KHÔNG CÓ TRONG CODE**. Repo có `--sim` nhưng đó là chế độ mô phỏng host/robot, không phải mô phỏng sơ đồ đấu dây: `README.md:67-82`.
- Nguồn cấp được mô tả trong repo:
  - Pin Li-ion 5S 6,0 Ah, 18 V danh định / 21 V đầy, có BMS: `docs/pinout.md:5`; `P+ → cầu chì 15 A → bus pin`, `P- → điểm sao GND`: `docs/pinout.md:15-18`.
  - Buck 20 A: 21 V → 12 V nuôi 4 driver; LM2596: 21 V → 5 V / 3 A nuôi Blue Pill, logic driver, encoder; buck 3,3 V: 5 V → 3,3 V / > 500 mA cho ESP8266: `docs/pinout.md:5-9`, `docs/pinout.md:22-32`.
  - Bus 12 V → VM 4 driver → 4 động cơ JGB37-520: `docs/pinout.md:148-161`.
  - Bus 5 V → Blue Pill 5V, driver VCC logic, 4 encoder VCC, input buck 3,3 V: `docs/pinout.md:181-191`.
  - Bus 3,3 V hoặc NodeMCU VIN 5 V: `VIN (5 V) | Bus 5 V (khuyến nghị, qua regulator onboard)`, `3V3 | Chỉ dùng khi đã ngắt USB; không cấp đồng thời VIN và 3V3`: `docs/pinout.md:193-208`.
  - Encoder A/B 5 V phải qua cầu chia `10 kΩ / 20 kΩ` xuống STM32: `docs/pinout.md:212-237`.

## C. NGUYÊN LÝ ĐIỀU KHIỂN

### C.9. PWM

- Timer PWM: M1/M3 dùng TIM3, M2/M4 dùng TIM1. M1 RPWM/LPWM `PA6/PA7` (TIM3_CH1/CH2), M2 `PA8/PA9` (TIM1_CH1/CH2), M3 `PB0/PB1` (TIM3_CH3/CH4), M4 `PA10/PA11` (TIM1_CH3/CH4): `firmware/include/board.h:64-86`, `docs/pinout.md:276-287`; cấu hình kênh trong `MX_TIM1_PWM_Init()` và `MX_TIM3_PWM_Init()`: `firmware/src/main.c:124-158`, `firmware/src/main.c:189-223`.
- `DRV_EN` chung `PA5`, active high; firmware kéo thấp khi STOP chốt/timeout/fault, kéo cao khi có lệnh hợp lệ: `firmware/include/board.h:88-89`, `firmware/src/motor.c:31-39`, `firmware/src/control.c`.
- `PWM_TIM_PSC = 0u`; `PWM_TIM_ARR = ((ROBOT_SYSCLK_HZ / PWM_FREQUENCY_HZ) - 1u)`; `PWM_FREQUENCY_HZ = 20000u`: `firmware/include/robot_config.h:16-23`.
- Với clock mặc định `64000000u`, docs ghi `ARR = 3199`; nếu build `72000000u` thì `ARR = 3599`, vẫn 20 kHz: `docs/pinout.md:303-306`, `firmware/README.md:20-27`.
- `OCMode = TIM_OCMODE_PWM1`, xung ban đầu `Pulse = 0u`, polarity HIGH, MOE TIM1 được bật trong `motor_init()`: `firmware/src/main.c:146-157`, `firmware/src/main.c:211-222`, `firmware/src/motor.c:73-88`.
- Duty tối đa: `MOTOR_DUTY_LIMIT = 1.0f`: `firmware/include/robot_config.h:58-64`; `write_duty()` kẹp `duty` trong `[-MOTOR_DUTY_LIMIT, +MOTOR_DUTY_LIMIT]`, `compare = (uint32_t)(magnitude * (float)PWM_TIM_ARR + 0.5f)` rồi kẹp `compare ≤ PWM_TIM_ARR`: `firmware/src/motor.c:43-53`.
- Đổi chiều: `duty >= 0` → RPWM = compare, LPWM = 0; `duty < 0` → RPWM = 0, LPWM = compare: `firmware/src/motor.c:55-61`. `motor_set()` ghi rõ đổi chiều luôn đi qua duty 0, giữ `MOTOR_REVERSE_HOLD_MS = 5u` rồi tăng lại theo `MOTOR_SLEW_RATE_PER_SEC = 40.0f`: `firmware/src/motor.c:90-149`, `firmware/include/robot_config.h:58-64`.
- Dừng: `motor_stop_all()` ghi cả RPWM/LPWM = 0: `firmware/src/motor.c:152-167`; `motor_brake_all()` ghi cả hai = `PWM_TIM_ARR`: `firmware/src/motor.c:169-180`.

### C.10. Tính RPM từ encoder

- Công thức trong code: `enc->rpm = ((float)delta * 60.0f) / (enc->cpr * dt_sec)` khi `cpr > 0.0f && dt_sec > 0.0f`, ngược lại `0.0f`: `firmware/src/encoder.c:163-167`.
- `delta`:
  - TIM2/TIM4: `delta = (int16_t)((uint16_t)current - (uint16_t)enc->last_count)`: `firmware/src/encoder.c:129-130`.
  - EXTI M2/M4: `delta = current - enc->last_count`: `firmware/src/encoder.c:131-133`.
  - Đảo dấu nếu `enc->invert`: `firmware/src/encoder.c:135-137`.
- `dt` là thời gian giữa các lần `control_step()`, được tính từ `HAL_GetTick()` trong vòng lặp chính: `firmware/src/main.c:64-70`; `encoder_sample_all(dt)` được gọi mỗi chu kỳ điều khiển: `firmware/src/control.c:315-327`.
- Chu kỳ lấy mẫu: `ROBOT_CONTROL_PERIOD_MS = 10u`: `firmware/include/robot_config.h:25-32`; docs ghi chu kỳ đo `dt = 10 ms` và lấy cả 4 encoder trong cùng hàm: `docs/architecture.md:74-79`.
- Lọc:
  - Phép tính RPM trong `encoder_sample_all()` **không có lọc trung bình/thông thấp**; nó dùng trực tiếp `delta` và `dt`: `firmware/src/encoder.c:163-167`.
  - TIM2/TIM4 có bộ lọc đầu vào `IC1Filter = 6`, `IC2Filter = 6`: `firmware/src/main.c:172-180`; docs ghi EXTI không có bộ lọc số: `docs/architecture.md:90-92`.
  - Bộ lọc Present trong code nằm ở đạo hàm PID: `pid->d_filtered += PID_D_FILTER_ALPHA * (d_raw - pid->d_filtered)` với `PID_D_FILTER_ALPHA = 0.30f`: `firmware/src/pid.c:92-94`, `firmware/include/robot_config.h:66-78`.

### C.11. PID tốc độ

- Công thức đúng theo `pid_update()`:
  - `error = setpoint - measurement`, `p_term = pid->kp * error`: `firmware/src/pid.c:89-90`.
  - `d_raw = (measurement - pid->prev_meas) / dt`; `pid->d_filtered += PID_D_FILTER_ALPHA * (d_raw - pid->d_filtered)`; `d_term = -pid->kd * pid->d_filtered`: `firmware/src/pid.c:92-95`.
  - `i_candidate = clampf(pid->i_term + pid->ki * error * dt, pid->i_min, pid->i_max)`; `out_candidate = p_term + i_candidate + d_term`: `firmware/src/pid.c:97-98`.
  - Anti-windup: chỉ gán `pid->i_term = i_candidate` khi không rơi vào trường hợp `out_candidate >= out_max && error > 0` hoặc `out_candidate <= out_min && error < 0`: `firmware/src/pid.c:100-105`.
  - Dead-zone: nếu `setpoint > 0 && out_candidate > 0` thì `out_candidate += deadzone`; nếu `setpoint < 0 && out_candidate < 0` thì `out_candidate -= deadzone`: `firmware/src/pid.c:107-111`.
  - Đầu ra cuối `clampf(out_candidate, pid->out_min, pid->out_max)`: `firmware/src/pid.c:113`.
- Hệ số mặc định: `PID_KP_DEFAULT = 0.0035f`, `PID_KI_DEFAULT = 0.015f`, `PID_KD_DEFAULT = 0.00015f`: `firmware/include/robot_config.h:66-69`.
- Giá trị riêng biệt cho từng bánh: **KHÔNG CÓ TRONG CODE**; `control_init()` chạy vòng lặp 4 bánh và cấp cho cả 4 cùng `PID_KP_DEFAULT`, `PID_KI_DEFAULT`, `PID_KD_DEFAULT`, `DEADZONE_DEFAULT`: `firmware/src/control.c:175-179`.
- PID online: lệnh `P,<index>,<kp>,<ki>,<kd>` được parse tại `firmware/src/protocol.c:170-178`, gọi `control_set_pid()` → `pid_set_gains()` rồi `pid_reset()`: `firmware/src/control.c:466-471`.
- Chu kỳ: PID chạy trong nhánh `(now - last_control) >= ROBOT_CONTROL_PERIOD_MS` với `ROBOT_CONTROL_PERIOD_MS = 10u`: `firmware/src/main.c:64-71`, `firmware/include/robot_config.h:25-32`. `pid_dt` bị giới hạn `dt > 0.05f ? 0.05f : dt`: `firmware/src/control.c:343`.
- Thang/giới hạn: `PID_OUT_MIN = -1.0f`, `PID_OUT_MAX = 1.0f`, `PID_I_MIN = -0.5f`, `PID_I_MAX = 0.5f`, `PID_D_FILTER_ALPHA = 0.30f`: `firmware/include/robot_config.h:66-78`; gains bị kẹp `kp ∈ [0, 1.0]`, `ki ∈ [0, 1.0]`, `kd ∈ [0, 0.1]`, dead-zone `∈ [0, 0.5]`: `firmware/src/pid.c:40-51`.
- Bù vùng chết mặc định `DEADZONE_DEFAULT = 0.08f`: `firmware/include/robot_config.h:78`; chỉnh online qua `D,<index>,<deadzone>`: `firmware/src/protocol.c:182-191`.
- PID chặn NaN/Inf: `pid_init()`/`pid_set_gains()`/`pid_set_deadzone()` thay giá trị không hữu hạn bằng 0, `pid_update()` trả 0 nếu `dt`/setpoint/measurement không hữu hạn hoặc `dt <= 0`: `firmware/src/pid.c:23-29`, `:44-58`, `:80-90`. Harness test PID thật tại `host/tests/firmware_harness/pid_main.c`. Host chặn NaN/Inf ở lệnh V/R/M/P/D, pose HOME, odometry và position (`host/robot_host/link.py`, `odometry.py`, `position.py`, `gui.py`).
- Feed-forward trong firmware là cộng/trừ `deadzone` cùng dấu setpoint ở `firmware/src/pid.c:107-111`; header mô tả `Dead-zone feedforward`: `firmware/src/pid.h:6-10`. Feed-forward theo vận tốc/quỹ đạo có trên host tại `host/robot_host/position.py:482-484` (`reference.vx/vy/omega`).

### C.12. Động học nghịch Mecanum

- Công thức được trích nguyên từ host:
  - `w_FL = ( vx - vy - k*w) / R`
  - `w_FR = ( vx + vy + k*w) / R`
  - `w_RL = ( vx + vy - k*w) / R`
  - `w_RR = ( vx - vy + k*w) / R`
  - `k = (wheelbase + track_width) / 2`
  - Nguồn: `host/robot_host/kinematics.py:7-12`.
- Implement host đổi `w` sang RPM bằng `rad_s * 60.0 / (2.0 * pi)`: `host/robot_host/kinematics.py:34-41`, `host/robot_host/kinematics.py:58-63`.
- Firmware có cùng công thức khi nhận lệnh `V,...`: `w1 = (vx - vy - arm * omega) / radius`, `w2 = (vx + vy + arm * omega) / radius`, `w3 = (vx + vy - arm * omega) / radius`, `w4 = (vx - vy + arm * omega) / radius`, với `arm = YAW_ARM_M`, `radius = WHEEL_RADIUS_M`: `firmware/src/control.c:241-273`.
- Thứ tự bánh: `[FL, FR, RL, RR]`: `host/robot_host/kinematics.py:3`, `firmware/include/board.h:17-23`.
- Chiều dương: `+vx` hướng tới, `+vy` sang trái, `+omega` quay ngược chiều kim đồng hồ, bánh quay dương khi robot tiến tới: `host/robot_host/kinematics.py:3-5`; firmware/host đảo dấu theo `VY_INVERTED`/`OMEGA_INVERTED` hoặc `config.vy_inverted`/`config.omega_inverted`: `firmware/src/control.c:258-263`, `host/robot_host/kinematics.py:52-54`.
- Scale/clamp khi vượt RPM max: `host/robot_host/kinematics.py:64-71`, `firmware/src/control.c:275-285`.

### C.13. Odometry `(x, y, θ)`

- Có odometry ở host. `Odometry.update()` nhận `rpm_actual` và `t_ms`, bỏ qua nếu `dt <= 0.0 or dt > 1.0`, rồi gọi `forward_kinematics()` và `body_to_world()`: `host/robot_host/odometry.py:47-69`.
- Động học thuận để lấy vận tốc thân:
  - `vx = radius * (w[0] + w[1] + w[2] + w[3]) / 4.0`
  - `vy_left = radius * (-w[0] + w[1] + w[2] - w[3]) / 4.0`
  - `omega = radius * (-w[0] + w[1] - w[2] + w[3]) / (4.0 * arm)`
  - Nguồn: `host/robot_host/kinematics.py:76-94`.
- Tích phân sang hệ thế giới:
  - `dx = (vx * cos_t - vy * sin_t) * dt`
  - `dy = (vx * sin_t + vy * cos_t) * dt`
  - `dtheta = omega * dt`
  - Nguồn: `host/robot_host/kinematics.py:97-109`.
- Cập nhật trạng thái: `pose.x += dx`, `pose.y += dy`, `pose.theta = math.atan2(math.sin(theta + dtheta), math.cos(theta + dtheta))`, `total_distance_m += math.hypot(dx, dy)`: `host/robot_host/odometry.py:61-69`.
- Firmware STM32 không có hàm tính odometry: **KHÔNG CÓ TRONG CODE**.

### C.14. Điều khiển vị trí / tới điểm đích / bám quỹ đạo

- Đã có module vòng ngoài `PositionController` trên host: `host/robot_host/position.py:242`; các entry point là `begin_goal()` (`host/robot_host/position.py:285`), `begin_line()` (`host/robot_host/position.py:296`), `begin_square()` (`host/robot_host/position.py:308`) và `begin_circle()` (`host/robot_host/position.py:322`).
- Luật điều khiển nằm ở `update()`: sai số thế giới được xoay về thân robot bằng `rotate_error()` rồi cộng feed-forward, nhân `pos_kpx/pos_kpy/pos_kp_theta`, clamp bởi `limit_velocity()`, áp tốc độ tối thiểu và slew: `host/robot_host/position.py:446-495`.
- Ngưỡng dừng lấy `pos_eps`, `pos_eps_theta_deg`, `pos_hold_time`, `pos_timeout`: `host/robot_host/config.py:52-55`; trạng thái `REACHED` được xét ở `host/robot_host/position.py:456-478`, `TIMEOUT` ở `host/robot_host/position.py:500-509`.
- `RobotLink` chạy vòng ngoài trong `_update_telemetry()` rồi gọi chế độ `velocity` hiện có; host tự tính động học nghịch (`format_rpm` + `inverse_kinematics`) như lệnh tay thường: `host/robot_host/link.py:219-245`. `SimulatedLink` đảo `vx/vy` trước khi vào IK của mô phỏng để khớp chiều odometry: `host/robot_host/sim_link.py:53`.
- Lệnh vị trí bị hủy bởi các setter tay/stop/reset fault (`host/robot_host/link.py:83-155`)
, abort khi bắt đầu lệnh mới (`host/robot_host/link.py:161-209`) và stale/latch (`host/robot_host/link.py:270-286`).
- Tham số cấu hình có trong `RobotConfig`: `host/robot_host/config.py:43-58`, copy sang bản mới ở `host/robot_host/config.py:155-170`. CLI có `--pos-goal`, `--pos-shape`, `--pos-suite` và các cờ `--pos-*`: `host/main.py:68-95`; suite monitor chạy 3 điểm + square + circle: `host/main.py:131-141`.
- GUI có tab **VỊ TRÍ**: `host/robot_host/gui.py:1153`, dựng ở `host/robot_host/gui.py:1751`, xử lý đi tới/hủy/hình vuông/tròn ở `host/robot_host/gui.py:1853-1924`; overlay quỹ đạo/mục tiêu trên bản đồ: `host/robot_host/gui.py:3570`.
 Kết thúc lần chạy log qua `_log_position_metrics()`: `host/robot_host/gui.py:1926`.
- CSV tự xuất khi kết thúc với 18 cột định nghĩa tại `host/robot_host/position.py:21-40`; `_finish()` chụp snapshot và ghi async tại `host/robot_host/position.py:353-432`, worker ghi file tại `host/robot_host/position.py:608-623`.
- Firmware STM32 vẫn không có PID vị trí/lệnh vị trí mới: parser vẫn chỉ nhận lệnh cũ ở `firmware/src/protocol.c:129-233`, host vẫn định nghĩa lệnh cũ ở `host/robot_host/protocol.py:3-20`.
- Tài liệu đã cập nhật để phản ánh vòng vị trí trên host: `docs/architecture.md:141-154`; hướng dẫn tab/CLI tại `README.md:104-123`.

### C.15. Giới hạn/chuẩn hóa tốc độ

- Firmware, khi nhận `V,...`: tính `peak = max(|rpm[i]|)`, nếu `peak > MAX_WHEEL_RPM && peak > 0.0f` thì `scale = MAX_WHEEL_RPM / peak` và nhân cả 4 RPM với `scale`: `firmware/src/control.c:241-288`; `MAX_WHEEL_RPM = 333.0f`: `firmware/include/robot_config.h:46`.
- Firmware, khi nhận `R,...` trực tiếp: mỗi bánh bị kẹp `clampf(rpm[index], -MAX_WHEEL_RPM, MAX_WHEEL_RPM)`: `firmware/src/control.c:290-313`.
- Host: mặc định `max_wheel_rpm = 333.0`, `scale_to_limit = True`: `host/robot_host/config.py:22-31`. Nếu `peak > config.max_wheel_rpm`, `scale = config.max_wheel_rpm / peak` và co toàn bộ vector; nếu `scale_to_limit=False`, từng RPM bị clamp riêng: `host/robot_host/kinematics.py:64-71`.
- GUI dùng `max_linear_speed = 1.2` và `max_angular_speed = 2.5` làm giới hạn điều khiển đầu vào: `host/robot_host/config.py:40-41`, `host/robot_host/gui.py:851-852`, `host/robot_host/gui.py:1302`, `host/robot_host/gui.py:1330`.

## D. CẤU TRÚC CHƯƠNG TRÌNH, GIAO TIẾP VÀ GIAO DIỆN

### D.16. Cấu trúc chương trình và lưu đồ text

- Host là entry point Python: `parse_args()` đọc CLI, `main()` tạo `RobotConfig`, chọn `SimulatedLink`/`TcpLink`/`SerialLink`, `link.start()`, rồi chạy `RobotGUI` hoặc `run_monitor()`: `host/main.py:27-67`, `host/main.py:114-172`.
- STM32 chạy firmware HAL đơn luồng: `HAL_Init()` → `SystemClock_Config()` → init GPIO/PWM/encoder/UART → `control_init()` → `protocol_init()` → bật EXTI → IWDG → `HAL_UART_Receive_IT()` → vòng lặp `while (1)`: `firmware/src/main.c:30-57`.
- ESP8266 là bridge không làm logic điều khiển: WiFi STA, TCP server, UDP discovery, AUTH/whitelist, chuyển tiếp TCP↔UART0; comment đầu file ghi rõ “Không xử lý logic, chỉ bridge trong suốt”: `esp8266/src/main.cpp:1-18`; services khởi động ở `esp8266/src/main.cpp:688-703`; vòng lặp ở `esp8266/src/main.cpp:919-1006`.
- Chia module:
  - STM32: parse/gửi dòng lệnh ở `firmware/src/protocol.c:138-233`, `firmware/src/protocol.c:239-384`; giám sát encoder/fault ở `firmware/src/control.c:189-239`; PID vòng tốc độ và ghi PWM ở `firmware/src/control.c:315-373`; tính RPM ở `firmware/src/encoder.c:163-167`; đổi chiều/giới hạn duty ở `firmware/src/motor.c:43-61`.
  - Host: hàng đợi lệnh + an toàn + odometry ở `host/robot_host/link.py:27-57`, `host/robot_host/link.py:263-295`; serial/TCP/sim ở `host/robot_host/serial_link.py:21-28`, `host/robot_host/tcp_link.py:227-235`, `host/robot_host/sim_link.py:32-36`; GUI ở `host/robot_host/gui.py:64-68`.
- Lưu đồ text theo code:
  1. Người dùng bấm nút/phím WASD/Q/E hoặc nhập RPM/PID → `RobotGUI` gọi `link.operator_set_*()` / `link.set_pid()` / `link.stop()`: `host/robot_host/gui.py:2046-2063`, `host/robot_host/gui.py:2128-2141`, `host/robot_host/gui.py:2302-2354`.
  2. `RobotLink._peek_command()` ưu tiên STOP/reset/PING rồi mới lệnh chuyển động; chế độ `velocity` được host tính động học nghịch thành `R,...`: `host/robot_host/link.py:263-295`.
  3. Writer thread gửi lệnh theo `command_period_s = 1 / command_rate_hz`, mặc định `command_rate_hz = 50.0`: `host/robot_host/serial_link.py:78-96`, `host/robot_host/tcp_link.py:475-483`, `host/robot_host/config.py:38`, `host/robot_host/config.py:76-77`.
  4. Serial đi thẳng USART2; TCP đi qua ESP8266, nơi dòng lệnh phải qua AUTH rồi whitelist trước khi `Serial.write()` xuống UART0: `esp8266/src/main.cpp:621-685`.
  5. STM32 nhận byte qua `HAL_UART_RxCpltCallback()` → ring buffer → `protocol_process()` → `handle_line()` → `control_set_*()`: `firmware/src/main.c:380-385`, `firmware/src/protocol.c:255-300`, `firmware/src/protocol.c:138-233`.
  6. Cứ 10 ms, `control_step(dt, enabled)` đọc encoder, giám sát feedback, chạy PID 4 bánh và ghi PWM: `firmware/src/main.c:64-71`, `firmware/src/control.c:315-373`.
  7. Cứ 40 ms, STM32 gửi telemetry `T,...`; ESP chuyển tiếp dòng `T/V/F/PONG` lên TCP; host parse telemetry, cập nhật odometry, biểu đồ và GUI: `firmware/src/main.c:74-77`, `esp8266/src/main.cpp:989-999`, `host/robot_host/protocol.py:98-116`, `host/robot_host/link.py:237-243`.

### D.17. Định dạng gói lệnh GUI → ESP8266 → STM32 và telemetry ngược

- Tất cả là giao thức text, kết thúc bằng `\n`; CRC/checksum: **KHÔNG CÓ TRONG CODE**: `host/robot_host/protocol.py:1-21`, `docs/uart_protocol.md:237-245`.
- Chiều host → ESP8266 → STM32:

| Lệnh | Định dạng | Host tạo | ESP lọc/forward | STM32 xử lý |
|---|---|---|---|---|
| AUTH TCP | `AUTH,<token>\n` | `host/robot_host/tcp_link.py:240-260` | `esp8266/src/main.cpp:585-599`, `esp8266/src/main.cpp:630-668` | không chuyển xuống UART; chỉ mở quyền TCP |
| Vận tốc | `V,<vx>,<vy>,<omega>\n` | `host/robot_host/protocol.py:56-58` | whitelist `V,` tại `esp8266/src/main.cpp:601-619` | `firmware/src/protocol.c:206-213` → `control_set_velocity()` |
| RPM 4 bánh | `R,<rpm1>,<rpm2>,<rpm3>,<rpm4>\n` | `host/robot_host/protocol.py:61-65` | whitelist `R,` tại `esp8266/src/main.cpp:601-619` | `firmware/src/protocol.c:215-222` → `control_set_wheel_rpm()` |
| Dừng | `STOP\n` | `host/robot_host/protocol.py:68-70` | whitelist `STOP` tại `esp8266/src/main.cpp:603-606` | `firmware/src/protocol.c:143-147` → `control_stop()` |
| Reset fault | `FRST\n` | `host/robot_host/protocol.py:73-75` | whitelist `FRST` tại `esp8266/src/main.cpp:603-606` | `firmware/src/protocol.c:149-162` |
| Ping | `PING\n` | `host/robot_host/protocol.py:78-80` | whitelist `PING` tại `esp8266/src/main.cpp:603-606` | `firmware/src/protocol.c:164-168` → trả `PONG\n` |
| PID online | `P,<1..4>,<kp>,<ki>,<kd>\n` | `host/robot_host/protocol.py:83-85` | whitelist `P,` tại `esp8266/src/main.cpp:603-606` | `firmware/src/protocol.c:170-180` → `control_set_pid()` |
| Dead-zone | `D,<1..4>,<deadzone>\n` | `host/robot_host/protocol.py:88-90` | whitelist `D,` tại `esp8266/src/main.cpp:603-606` | `firmware/src/protocol.c:182-192` → `control_set_deadzone()` |
| PWM tay | `M,<1..4>,<duty>\n` | `host/robot_host/protocol.py:93-95` | whitelist `M,` tại `esp8266/src/main.cpp:603-606` | `firmware/src/protocol.c:194-204` → `control_set_manual()` |

- Firmware còn nhận dạng cũ không có tiền tố: 3 số → vận tốc, 4 số → RPM: `firmware/src/protocol.c:224-231`; host hiện không dùng dạng này.
- Parser bỏ `\r`, chia dòng tại `\n`, dòng quá dài bị bỏ đến hết dòng: `firmware/src/protocol.c:269-300`, `esp8266/src/main.cpp:627-629`, `esp8266/src/main.cpp:968-972`.
- Chiều STM32 → ESP8266 → host:
  - Telemetry: `T,<t_ms>,<rpm_act_x10 x4>,<rpm_set_x10 x4>\n`; RPM nhân 10 thành số nguyên, đưa vào ring TX non-blocking: `firmware/src/protocol.c:423-442`; host chia 10 ở `host/robot_host/protocol.py:98-116`.
  - TX: `send_text()` xếp khung vào ring, `protocol_tx_pump()` đẩy tối đa 8 byte mỗi vòng 10 ms nên không chặn `control_step()`: `firmware/src/protocol.c:111-148`, `firmware/src/main.c:86`.
  - Sự kiện fault: `F,<code>,<mask>\n`, gửi khi latch đổi và lặp mỗi `FAULT_RESEND_MS = 1000u` khi fault còn active: `firmware/src/protocol.c:395-417`, `firmware/include/robot_config.h:32`; host parse ở `host/robot_host/protocol.py:119-136`.
  - Sự kiện tràn: `O,<rx_dropped>,<line_overflow>\n`, gửi khi bộ đếm đổi, tối đa 1 lần/giây: `firmware/src/protocol.c:363-385`; host parse ở `host/robot_host/protocol.py:151-168`, lưu ở `host/robot_host/link.py:403-407`.
  - Phản hồi reset: `FRST,ERR,NOFAULT\n` hoặc `FRST,ERR,UNSAFE\n`: `firmware/src/protocol.c:170-183`; host parse ở `host/robot_host/protocol.py:139-150`.
  - PING: `PONG\n`: `firmware/src/protocol.c:185-189`.
  - ESP chỉ forward UART → TCP khi đã AUTH và dòng bắt đầu `T`, `V`, `F` hoặc `PONG`: `esp8266/src/main.cpp:989-999`.

### D.18. Cơ chế timeout tự dừng / watchdog

- STM32 xét host còn “sống” bằng `protocol_is_alive(now)`: cần đã từng nhận byte và `now - last_rx_ms <= ROBOT_UART_TIMEOUT_MS` với `ROBOT_UART_TIMEOUT_MS = 500u`: `firmware/src/protocol.c:29-33`, `firmware/src/protocol.c:306-312`, `firmware/include/robot_config.h:28-31`.
- Mọi lệnh hợp lệ đều gọi `mark_alive()` để cập nhật `last_rx_ms`: STOP/FRST/PING/P/D/M/V/R và dạng số không tiền tố: `firmware/src/protocol.c:143-231`.
- Nếu `enabled = 0` hoặc có `feedback_fault`, `control_step()` gọi `halt_all()`; `halt_all()` tắt PWM, đưa target RPM về 0 và reset PID nhưng **không xóa cờ fault**: `firmware/src/control.c:131-142`, `firmware/src/control.c:338-341`.
- IWDG: LSI 40 kHz / prescaler 64, reload `625u` → comment ghi timeout ~1 s; `HAL_IWDG_Refresh()` được gọi mỗi vòng lặp chính: `firmware/src/main.c:296-305`, `firmware/src/main.c:58-62`.
- Fault encoder: nếu `|target_rpm| > 5.0` nhưng `|actual_rpm| < 0.5` hoặc tín hiệu A/B sai liên tục `ENCODER_NO_FEEDBACK_MS = 1000u`, firmware chốt `FAULT_ENCODER_FEEDBACK = 0x01`, ghi mask từng bánh và `halt_all()`: `firmware/src/control.c:189-239`, `firmware/include/robot_config.h:48-52`, `firmware/src/control.h:13-15`.
- FRST chỉ được phép khi không manual, target RPM bằng 0, encoder health sẵn sàng và post-reset encoder sẵn sàng; sau reset có cửa sổ `POST_RESET_ARM_WINDOW_MS = 2000u`: `firmware/src/control.c:380-407`, `firmware/src/control.c:14-16`.
- Host cũng có safety latch riêng: `telemetry_timeout_s = 0.5`; telemetry cũ hơn 0,5 s hoặc chưa từng thấy thì vào `STALE_LATCHED`, tăng `operator_epoch`, clear target và xếp STOP: `host/robot_host/config.py:38-39`, `host/robot_host/link.py:162-180`, `host/robot_host/link.py:263-281`.
- GUI dừng khi mất focus hoặc bị ẩn/thu nhỏ: `host/robot_host/gui.py:1993-2019`.
- Kết nối TCP: client không có byte hai chiều trong `CLIENT_IDLE_TIMEOUT_MS = 10000u` thì ESP gỡ client; host reconnect backoff tăng từ `0.5` đến tối đa `4.0` giây: `esp8266/src/main.cpp:258-263`, `esp8266/src/main.cpp:943-950`, `host/robot_host/tcp_link.py:115-126`, `host/robot_host/tcp_link.py:358-363`. Serial reconnect chờ 1 s: `host/robot_host/serial_link.py:75-76`.
- WiFi: timeout kết nối 15 s, retry mỗi 5 s; mất WiFi thì drop client TCP: `esp8266/src/main.cpp:239-240`, `esp8266/src/main.cpp:791-858`, `esp8266/src/main.cpp:827-835`.

### D.19. ESP8266: STA/AP, TCP/UDP/HTTP/WebSocket, địa chỉ/cổng

- Chế độ WiFi là STA, gọi `WiFi.mode(WIFI_STA)` và `WiFi.begin(WIFI_SSID, WIFI_PASSWORD)`: `esp8266/src/main.cpp:889-893`, `esp8266/src/main.cpp:791-803`; AP/SoftAP: **KHÔNG CÓ TRONG CODE**.
- TCP server: `WiFiServer server(TCP_PORT)` với `TCP_PORT = 8080`; `server.begin()` + `setNoDelay(true)`: `esp8266/src/main.cpp:223-225`, `esp8266/src/main.cpp:254-255`, `esp8266/src/main.cpp:688-701`.
- UDP discovery: `DISCOVERY_PORT = 8266`; nhận `ROBOT?` và trả `ROBOT!<ip>:8080\n`: `esp8266/src/main.cpp:225`, `esp8266/src/main.cpp:899-917`; host broadcast 3 lần tới `255.255.255.255:8266`: `host/robot_host/discovery.py:10-12`, `host/robot_host/discovery.py:31-58`.
- mDNS: `MDNS.begin("robot")` và đăng ký service `robot`/`tcp`/`8080`: `esp8266/src/main.cpp:696-698`, `esp8266/src/main.cpp:924`.
- HTTP/WebSocket/MQTT server: **KHÔNG CÓ TRONG CODE**; `setup()`/`loop()` chỉ khởi động WiFi, UDP discovery, mDNS và TCP server: `esp8266/src/main.cpp:863-894`, `esp8266/src/main.cpp:919-1006`.
- Địa chỉ host mặc định `172.20.10.10:8080`, có thể đổi bằng `--tcp HOST[:PORT]`, `--discover`, hoặc ô địa chỉ + nút “Dò ESP”/“Kết nối lại” trên GUI: `host/main.py:31-42`, `host/main.py:98-133`, `host/robot_host/config.py:35-36`, `host/robot_host/gui.py:1166-1194`, `host/robot_host/gui.py:1228-1286`.
- SSID/password lấy từ `esp8266/src/secrets.h`; file mẫu có `WIFI_SSID` và `WIFI_PASSWORD`: `esp8266/src/main.cpp:37`, `esp8266/src/secrets.example.h:4-5`, `docs/esp8266.md:21-23`.
- Token điều khiển không lưu trong repo mà lấy từ env lúc build: `esp8266/platformio.ini:10-18`; script pre-build kiểm tra 1–122 ký tự `[A-Za-z0-9._~-]`: `esp8266/check_control_token.py:4-15`; build flag mặc định của source là rỗng nếu thiếu define: `esp8266/src/main.cpp:229-230`.
- Env `nodemcuv2_debug_usb` bỏ `Serial.swap()`, đưa log ra USB UART0 GPIO1/GPIO3 và tạm ngắt bridge STM32: `esp8266/platformio.ini:27-33`, `docs/esp8266.md:38-44`.

### D.20. GUI: công nghệ, nút/chức năng, dữ liệu/log, chế độ mô phỏng

- Công nghệ: Python + Tkinter/ttk; class `RobotGUI`, khung cửa sổ `1260x820`, tối thiểu `1120x720`, dùng `tk.Notebook`, `tk.Canvas`, `ttk.Combobox`, `ttk.Spinbox`: `host/robot_host/gui.py:7-10`, `host/robot_host/gui.py:64-68`, `host/robot_host/gui.py:138-147`, `host/robot_host/gui.py:1140-1153`.
- Header: trạng thái kết nối, pin/độ tuổi telemetry, badge chế độ `VẬN TỐC`, badge transport `WIFI`/`SERIAL`/`MÔ PHỎNG`, nút `RESET FAULT`, `STOP`, đổi theme, `HỒ SƠ`: `host/robot_host/gui.py:344-452`, `host/robot_host/config.py:95-100`.
- Kết nối: nhập host/port TCP, `Dò ESP`, `Kết nối lại`, hiển thị trạng thái/lỗi: `host/robot_host/gui.py:1155-1286`.
- Điều khiển: slider tịnh tiến `0.05..max_linear_speed` và xoay `0.1..max_angular_speed`, preset `0.2/0.4/0.6`, pad 3x3, xoay trái/phải, nút STOP; phím `W/S` tiến/lùi, `A/D` ngang, `Q/E` xoay, `Space` STOP: `host/robot_host/gui.py:1288-1367`, `host/robot_host/gui.py:1390-1449`, `host/robot_host/gui.py:1960-2063`.
- Odometry: hiện `x, y, θ`, quãng đường, đơn vị `(m cho x,y; deg cho θ)`, nút `Reset odometry`, card HOME `x0/y0/θ0` cùng `Đặt vị trí ban đầu`/`Đặt vị trí hiện tại làm HOME`/`Về HOME`: `host/robot_host/gui.py`.
- 4 tab: `HIỆU CHUẨN`, `BẢN ĐỒ`, `XUNG`, `NHẬT KÝ`: `host/robot_host/gui.py:1140-1153`.
  - Hiệu chuẩn: RPM trực tiếp 4 bánh, PWM thủ công, PID online, dead-zone: `host/robot_host/gui.py:1602-1629`, `host/robot_host/gui.py:2302-2354`.
  - Bản đồ: vẽ quỹ đạo X-Y, export PNG/CSV: `host/robot_host/gui.py:3031-3091`, `host/robot_host/gui.py:3640-3725`.
  - XUNG: chọn bánh/dạng/biên độ/độ rộng/chu kỳ/số xung; mặc định `100 RPM`, `800 ms`, `1600 ms`, `1 xung`; nút `Bắt đầu`/`Dừng`; tính rise/overshoot/settle/SSE/peak: `host/robot_host/gui.py:1744-1815`, `host/robot_host/gui.py:2171-2263`, `host/robot_host/gui.py:2265-2289`.
  - NHẬT KÝ: lọc mức, tự cuộn, Copy, Xóa, `CSV telemetry`: `host/robot_host/gui.py:1865-1927`, `host/robot_host/gui.py:2416-2446`.
- Telemetry: 4 ô FL/FR/RL/RR, RPM thực/setpoint, thanh/biểu đồ, cursor đọc RPM, nút `Mới nhất`, `PNG`, `CSV`: `host/robot_host/gui.py:1468-1600`.
- Dữ liệu trong bộ nhớ: `history`, `history_times`, `history_setpoints` mỗi `deque(maxlen=600)`; `_telemetry_log = deque(maxlen=60000)`; `_log_entries = deque(maxlen=3000)`; quỹ đạo dùng `TrajectoryHistory()`: `host/robot_host/gui.py:90-92`, `host/robot_host/gui.py:116-117`, `host/robot_host/gui.py:128`.
- Hồ sơ/theme/onboarding: lưu preferences, profile, đổi sáng/tối, hướng dẫn lần đầu và checkbox ẩn: `host/robot_host/gui.py:556-704`, `host/robot_host/gui.py:704-816`, `host/robot_host/gui.py:980-1048`.
- Chế độ mô phỏng `--sim` dùng `SimulatedLink`: mô phỏng PID bằng time constant `0.08 s`, nhiễu Gaussian `0.8 RPM`, seed `1`, tick `10 ms`, emit telemetry `40 ms` (25 Hz): `host/main.py:48`, `host/main.py:133-152`, `host/robot_host/sim_link.py:13-18`, `host/robot_host/sim_link.py:53-89`. Đây là mô phỏng host, không phải mô phỏng sơ đồ dây.
- `--monitor` in telemetry/odometry trên console mà không mở GUI: `host/main.py:60`, `host/main.py:70-95`.

### D.21. Trích 5 đoạn code quan trọng (mỗi đoạn ≤ 30 dòng)

1. Vòng lặp chính STM32 — `firmware/src/main.c:58-77`:

```c
    while (1) {
        uint32_t now;
        protocol_process();
        HAL_IWDG_Refresh(&hiwdg);
        now = HAL_GetTick();

        if ((uint32_t)(now - last_control) >= ROBOT_CONTROL_PERIOD_MS) {
            float dt = (float)(now - last_control) / 1000.0f;
            uint8_t enabled;
            last_control = now;
            if (dt <= 0.0f) dt = 0.001f;
            enabled = protocol_is_alive(now);
            control_step(dt, enabled);
            protocol_process_fault_event();
        }

        if ((uint32_t)(now - last_telemetry) >= ROBOT_TELEMETRY_PERIOD_MS) {
            last_telemetry = now;
            protocol_send_telemetry(now);
        }
```

2. Chốt ngắn vùng ghi PWM — `firmware/src/control.c:355-372`:

```c
    {
        float outputs[MOTOR_COUNT];
        uint32_t primask;

        for (index = 0; index < MOTOR_COUNT; index++) {
            outputs[index] = pid_update(&pids[index], target_rpm[index], actual_rpm[index], pid_dt);
        }

        /* Chốt ngắn vùng ghi PWM để ISR encoder không làm gián đoạn. */
        primask = __get_PRIMASK();
        __disable_irq();
        for (index = 0; index < MOTOR_COUNT; index++) {
            motor_set(index, outputs[index]);
        }
        if (primask == 0u) {
            __enable_irq();
        }
    }
```

3. Telemetry RPM nhân 10, xếp vào TX ring — `firmware/src/protocol.c:423-442`:

```c
    length = snprintf(text, sizeof(text),
                      "T,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
                      (unsigned long)now_ms,
                      rpm_x10(actual[0]), rpm_x10(actual[1]), rpm_x10(actual[2]), rpm_x10(actual[3]),
                      rpm_x10(target[0]), rpm_x10(target[1]), rpm_x10(target[2]), rpm_x10(target[3]));
    if (length <= 0 || length >= (int)sizeof(text)) {
        return;
    }
    send_text(text);
```

4. Đẩy TX non-blocking — `firmware/src/protocol.c:111-148`, gọi ở `firmware/src/main.c:86`:

```c
#define TX_PUMP_MAX_BYTES 8u

void protocol_tx_pump(void)
{
    uint8_t sent = 0u;

    while (tx_count > 0u && sent < TX_PUMP_MAX_BYTES) {
        if (!__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TXE)) {
            return;
        }
        huart2.Instance->DR = (uint8_t)tx_buffer[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) % TX_BUFFER_SIZE);
        tx_count--;
        sent++;
    }
}
```

5. ESP forward UART → TCP có điều kiện — `esp8266/src/main.cpp:989-1000`:

```cpp
            if (c == '\n') {
                uint8_t forward = 0u;
                if (tcp_authenticated && uart_line_len > 0u &&
                    (uart_line[0] == 'T' || uart_line[0] == 'V' ||
                     uart_line[0] == 'F' ||
                     (uart_line_len >= 4u && memcmp(uart_line, "PONG", 4) == 0))) {
                    forward = 1u;
                }
                if (forward) {
                    tcp_queue_frame(uart_line, uart_line_len, true);
                }
                uart_line_len = 0u;
                uart_line_overflow = 0u;
            }
```

6. Ưu tiên lệnh an toàn trong host — `host/robot_host/link.py:268-295`:

```python
        with self._lock:
            self._refresh_safety_locked()
            if not self._telemetry_fresh_locked():
                return "stop", format_stop()
            if self._pending_stop:
                return "stop", format_stop()
            if self._pending_reset_fault:
                return "reset_fault", format_reset_fault()
            if self._pending_ping:
                return "ping", format_ping()
            if self._pending_lines:
                return "line", self._pending_lines[0]
            if self._motion_latch_active:
                return "stop", format_stop()
            if self._mode == "rpm":
                return "periodic", format_rpm(self._target_rpm)
            if self._mode == "manual":
                return "periodic", format_manual(self._manual[0], self._manual[1])
            # Chế độ vận tốc: host tự tính động học nghịch (theo hình học và
            # --invert-vy/--invert-omega) rồi gửi RPM, để các cờ CLI có hiệu lực
            # trên robot thật thay vì phụ thuộc hằng số trong firmware.
            rpms = inverse_kinematics(
                self._target_velocity[0],
                self._target_velocity[1],
                self._target_velocity[2],
                self.config,
            )
            return "periodic", format_rpm(rpms)
```

## E. DỮ LIỆU, HƯỚNG DẪN ĐO VÀ TODO

### E.22. File dữ liệu/log/đồ thị/kết quả chạy thử

- File dữ liệu/log/đồ thị/kết quả chạy thử có sẵn trong repo: **KHÔNG CÓ TRONG CODE**. Danh sách file tracked không có `.csv`, `.png`, `.log` hay file kết quả đo; repo chỉ có code/docs/tests và script tạo phép đo.
- Dữ liệu tồn tại lúc chạy trong RAM:
  - Biểu đồ telemetry: `history`, `history_times`, `history_setpoints` (`maxlen=600`): `host/robot_host/gui.py:90-92`.
  - Log telemetry để xuất CSV: `_telemetry_log = deque(maxlen=60000)`: `host/robot_host/gui.py:116`.
  - Nhật ký sự kiện GUI: `_log_entries = deque(maxlen=3000)`: `host/robot_host/gui.py:117`.
  - Quỹ đạo bản đồ: `TrajectoryHistory()`: `host/robot_host/gui.py:128`.
- Chức năng xuất dữ liệu có trong code:
  - Tab NHẬT KÝ → nút `CSV telemetry`; hàm ghi header `t_ms`, `rpm1_actual..rpm4_actual`, `rpm1_setpoint..rpm4_setpoint`: `host/robot_host/gui.py:1896-1898`, `host/robot_host/gui.py:2416-2446`.
  - Biểu đồ telemetry → nút `CSV` và `PNG`: `host/robot_host/gui.py:1571-1579`, `host/robot_host/gui.py:2801-2821`, `host/robot_host/gui.py:3006-3024`.
  - Bản đồ → xuất CSV/PNG: `host/robot_host/gui.py:3031-3091`, `host/robot_host/gui.py:3640-3725`.
- Script đo có sẵn: `tools/step_response.py` ghi `step_response.csv` với các cột `t_ms, rpm1..rpm4, sp1..sp4` và in `peak`, `overshoot`, `settle`: `tools/step_response.py:128-143`.
- Chế độ `--monitor` chỉ in telemetry ra console, không ghi file: `host/main.py:60`, `host/main.py:70-95`.
- GUI tab XUNG có metrics tính trong RAM (`rise_time_ms`, `overshoot_pct`, `settling_time_ms`, `steady_error_rpm`, `peak_rpm`) nhưng không tự export file CSV cho riêng metrics đó: `host/robot_host/pulse.py:43-95`, `host/robot_host/gui.py:2265-2289`.

### E.23. Hướng dẫn ghi đáp ứng 0 → 100 RPM ra CSV

- Đã có sẵn `tools/step_response.py`, không cần viết script mới nếu dùng serial trực tiếp: `tools/step_response.py:1-2`, `tools/step_response.py:55-68`.
- Lệnh mẫu dùng serial:

```bash
python3 tools/step_response.py --port /dev/ttyUSB0 --baud 230400 --wheel 1 --rpm 100 --duration 3 --out step_response.csv
```

- Script đặt targets `[0,0,0,0]`, gán bánh chọn thành `100 RPM`, gửi lệnh `R,...` lặp mỗi `0.05 s`, parse telemetry, lưu mẫu và cuối cùng gửi `STOP`: `tools/step_response.py:90-126`.
- CSV được ghi với header `["t_ms", "rpm1", "rpm2", "rpm3", "rpm4", "sp1", "sp2", "sp3", "sp4"]`: `tools/step_response.py:128-135`.
- Có thể truyền `--kp --ki --kd` để gửi lệnh `P,...` trước khi đo; nếu bỏ qua thì dùng gain hiện có trong firmware: `tools/step_response.py:64-66`, `tools/step_response.py:94-98`.
- Quy trình an toàn/đo theo repo: kê bánh hoặc đặt robot an toàn, đặt `Ki = 0`, `Kd = 0`, gửi bước 100 RPM cho một bánh, mục tiêu overshoot < 10% và settling < 0.3 s: `docs/calibration.md:107-131`.
- Nếu dùng TCP (`--tcp`), cần sửa code: `SocketPort` hiện chỉ `socket.create_connection()` rồi `sendall()` dữ liệu lệnh, **không gửi `AUTH,<token>`**: `tools/step_response.py:16-42`, `tools/step_response.py:79-82`. Thêm handshake giống `TcpLink._connect()` — gửi `AUTH,<token>\n`, đợi `AUTH,OK`, xử lý `AUTH,ERR`/timeout — trước khi gọi `format_rpm()`: `host/robot_host/tcp_link.py:236-284`.
- Cách không sửa code: dùng tab XUNG trong GUI với mặc định biên độ `100 RPM`, độ rộng `800 ms`, số xung `1`, rồi dùng `CSV telemetry` ở tab NHẬT KÝ để lưu toàn bộ quá trình: `host/robot_host/gui.py:1744-1754`, `host/robot_host/gui.py:1896-1898`, `host/robot_host/gui.py:2416-2446`.

### E.24. TODO / chưa hoàn thiện / hard-code chưa hiệu chỉnh

- PID vị trí/bám quỹ đạo chạy trên host, không phải firmware: `docs/architecture.md:141-154`, `host/robot_host/position.py:242`, `host/robot_host/link.py:219-245`.
- Chưa có IMU; odometry host sẽ trôi khi bánh trượt: `docs/architecture.md:145`, `host/robot_host/odometry.py:47-69`.
- Chưa có E-STOP vật lý/cắt nguồn động cơ; `STOP` và timeout chỉ dừng điều khiển: `firmware/include/board.h:97-102`, `docs/uart_protocol.md:217-224`, `host/robot_host/gui.py:2128-2134`.
- Chưa có file mô phỏng đấu dây; `--sim` chỉ là mô phỏng host: `README.md:67-82`, `host/robot_host/sim_link.py:1-18`.
- Gain PID mặc định dùng chung cho 4 bánh, chưa có giá trị riêng từng bánh và chưa lưu flash: `firmware/include/robot_config.h:66-78`, `firmware/src/control.c:175-179`, `docs/architecture.md:146`, `docs/architecture.md:149`.
- Hình học, CPR, RPM max, tốc độ GUI là hard-code cần đo thực tế: `firmware/include/robot_config.h:34-46`, `host/robot_host/config.py:22-41`, `docs/calibration.md:1-9`.
- SSID/password nằm trong `esp8266/src/secrets.h` (ngoài repo); file mẫu là placeholder: `esp8266/src/secrets.example.h:4-5`, `docs/esp8266.md:21-25`. Token build lấy env, không nên lưu vào repo: `esp8266/platformio.ini:10-18`.
- Không có CRC/checksum cho giao thức text; repo khuyến nghị nâng cấp framing có CRC nếu nhiễu: `docs/uart_protocol.md:237-244`.
- PWM thủ công chỉ điều khiển một bánh tại một thời điểm, các bánh còn lại dừng: `firmware/src/control.c:345-353`, `docs/architecture.md:148`.
- Encoder M2/M4 dùng EXTI, không có bộ lọc phần cứng như TIM2/TIM4; cần kiểm tra nhiễu ở tốc độ cao: `firmware/src/main.c:257-281`, `docs/architecture.md:143`.
- `esp8266/check_control_token.py` được `esp8266/platformio.ini:13-18` gọi làm pre-script nhưng hiện là file chưa được git track; clone sạch có thể thiếu script này: `esp8266/check_control_token.py:1-15`.
- Báo cáo này đối chiếu working tree hiện tại; `git status` cho thấy nhiều file repo đang modified/untracked, nên số dòng có thể khác HEAD nếu checkout lại phiên bản đã commit.

## RỦI RO TỔNG HỢP

- Không có E-STOP cắt nguồn:timeout/PWM=0 không thay thế ngắt công suất 12 V: `docs/uart_protocol.md:217-224`.
- `AUTH` chỉ bảo vệ chiều TCP → UART. Ai có quyền kết nối serial/USART2 hoặc bypass ESP vẫn gửi lệnh trực tiếp được: `esp8266/src/main.cpp:621-685`, `firmware/src/protocol.c:138-233`.
- `tools/step_response.py --tcp` đã được thêm AUTH `AUTH,<token>` + chờ `AUTH,OK` trước khi gửi lệnh: `tools/step_response.py:16-52`, `host/robot_host/tcp_link.py:241-285`.
- ESP lọc UART → TCP nhận `T/V/F/PONG`; `F` đã bao gồm `FRST,ERR,NOFAULT` / `FRST,ERR,UNSAFE` từ STM32 nên host TCP vẫn thấy lý do reset fault; `esp8266/src/main.cpp:989-999`, `firmware/src/protocol.c:149-156`, `host/robot_host/protocol.py:139-150`.
- ESP whitelist đã bỏ `stop`, `frst`, `ping` chữ thường; firmware chỉ khớp `STOP`, `FRST`, `PING` hoa, nên lệnh thường bị ESP từ chối thay vì forward rồi bị STM32 bỏ qua: `esp8266/src/main.cpp:603-605`, `firmware/src/protocol.c:143-167`.
- Giao thức text không CRC; nhiễu có thể tạo lệnh giả dù parser có kiểm tra NaN và khoảng `[-1e6, 1e6]`: `firmware/src/protocol.c:86-100`, `docs/uart_protocol.md:239`.
- Fake telemetry/độ trễ WiFi có thể làm host tưởng robot còn sống; firmware vẫn tự dừng sau 500 ms không nhận lệnh, nhưng PID hiệu chuẩn qua WiFi có jitter 5–50 ms: `docs/uart_protocol.md:244-245`, `firmware/src/protocol.c:306-312`.
- IWDG ~1 s reset MCU nếu loop treo, nhưng khi debug ST-Link dừng CPU >1 s cũng bị reset: `firmware/src/main.c:296-305`.
- PA9/PA10 dùng chung LPWM M2/RPWM M4 và USART1 bootloader; nạp UART phải ngắt 12 V/rút dây LPWM M2/RPWM M4 để tránh driver hoạt động bất thường: `firmware/platformio.ini:18-23`, `docs/pinout.md:264-269`.
- `tools/step_response.py` tính settle từ timestamp firmware đầu tiên và dùng ngưỡng 2%/1 RPM, khác GUI dùng tolerance 5%/1 RPM trong `analyze_step()`; kết quả hai nơi không trực tiếp so sánh được: `tools/step_response.py:153-179`, `host/robot_host/pulse.py:72-86`.

## F. ĐIỀU KHIỂN VỊ TRÍ (MỚI)

### F.1. File và luật điều khiển

- Module mới chứa toàn bộ vòng ngoài: `host/robot_host/position.py:1-586`. States `IDLE/RUNNING/REACHED/TIMEOUT/ABORTED`: `host/robot_host/position.py:15-19`.
- Chuẩn hóa góc về `(-π, π]`: `wrap_angle()` tại `host/robot_host/position.py:45-51`. Quay sai số thế giới về hệ robot bằng `ex_r = cosθ·ex + sinθ·ey`, `ey_r = -sinθ·ex + cosθ·ey`: `host/robot_host/position.py:54-58`. Cờ `--invert-vy/--invert-omega` không đổi dấu ở đây; chúng được áp dụng một lần trong `inverse_kinematics()`/`forward_kinematics()` khi lệnh đi qua chế độ `velocity` hiện có: `host/robot_host/kinematics.py:52-54`, `host/robot_host/kinematics.py:91-94`, `host/robot_host/link.py:393-402`.
- Bão hòa giữ hướng: `limit_velocity()` co tỉ lệ cả `(vx, vy)` khi vượt `v_max`, kẹp riêng `omega`: `host/robot_host/position.py:61-74`. Tốc độ tối thiểu chỉ nâng giá trị khác 0 và giữ dấu/hướng: `host/robot_host/position.py:77-93`. Slew giới hạn `a_max/alpha_max` và chặn `dt ≤ 0` hoặc `dt > 0.1 s`: `host/robot_host/position.py:105-125`.
- Luật trong `update()`: lấy reference, tính `ex/ey/eθ`, xoay sai số, cộng feed-forward `reference.vx/vy/omega`, nhân gain P, clamp, min-speed, slew: `host/robot_host/position.py:430-518`. Feed-forward nằm ở `host/robot_host/position.py:482-484`.
- Entry point quỹ đạo: `begin_goal()` (`host/robot_host/position.py:285`), `begin_line()` (`host/robot_host/position.py:296`), `begin_square()` (`host/robot_host/position.py:308`), `begin_circle()` (`host/robot_host/position.py:322`). `_PathTrajectory` và `_CircleTrajectory` tạo mốc thời gian/reference cho feed-forward: `host/robot_host/position.py:128-239`.
- Tích hợp vào host: khởi tạo controller trong `RobotLink.__init__`: `host/robot_host/link.py:58-59`; telemetry gọi `_step_position_locked()` trong `RobotLink` và `TcpLink`: `host/robot_host/link.py:343-350`, `host/robot_host/tcp_link.py:80-94`;
 vòng ngoài chạy ở chế độ `velocity`, host tự gọi IK và gửi RPM như lệnh tay: `host/robot_host/link.py:219-245`, `host/robot_host/link.py:370-394`. Không thêm lệnh giao thức mới; firmware giữ nguyên (`firmware/src/protocol.c:129-233`).

### F.2. Tham số mặc định thực tế

- Tất cả nằm trong `RobotConfig.__init__`: `host/robot_host/config.py:43-58`; gán vào instance tại `host/robot_host/config.py:79-94`; copy sang config mới tại `host/robot_host/config.py:155-170`.

| Tham số | Giá trị mặc định | Đơn vị/ghi chú |
|---|---:|---|
| `pos_kpx` | `2.0` | P theo `ex_r` |
| `pos_kpy` | `2.0` | P theo `ey_r` |
| `pos_kp_theta` | `3.0` | P theo `eθ` |
| `pos_v_max` | `0.6` | m/s; bị chặn bởi `max_linear_speed` |
| `pos_omega_max` | `2.0` | rad/s; bị chặn bởi `max_angular_speed` |
| `pos_v_min` | `0.03` | m/s |
| `pos_omega_min` | `0.15` | rad/s |
| `pos_a_max` | `0.8` | m/s² |
| `pos_alpha_max` | `3.0` | rad/s² |
| `pos_eps` | `0.010` | m |
| `pos_eps_theta_deg` | `2.0` | độ |
| `pos_hold_time` | `0.3` | s |
| `pos_timeout` | `20.0` | s |
| `pos_circle_radius` | `0.5` | m |
| `pos_circle_speed` | `0.2` | m/s |
| `pos_csv_dir` | `""` | dùng thư mục hiện tại |
| `max_linear_speed` | `1.2` | m/s, giới hạn chung của GUI/host |
| `max_angular_speed` | `2.5` | rad/s, giới hạn chung của GUI/host |

- `pos_v_max/pos_omega_max` bị lấy min với tốc độ tối đa chung tại `host/robot_host/position.py:399-403`. CLI ghi đè từng tham số `pos_*` qua `apply_position_args()`: `host/main.py:95-118`, `host/main.py:260-262`; các cờ khai báo tại `host/main.py:68-91`.

### F.3. REACHED, TIMEOUT, hủy và an toàn

- `REACHED`: `hypot(ex, ey) < pos_eps` và `|eθ| < pos_eps_theta_deg`, giữ liên tục `pos_hold_time`, sau đó trả lệnh zero: `host/robot_host/position.py:456-478`. `TIMEOUT`: `elapsed >= pos_timeout` thì `_finish(TIMEOUT)` và trả lệnh zero: `host/robot_host/position.py:500-509`. `_finish()` ghi metrics, chụp snapshot CSV, tăng `finished_seq` và ghi async: `host/robot_host/position.py:353-432`.
- `abort()` chỉ tác động khi controller đang active, gọi `_finish(ABORTED)` và trả lệnh zero ở lần update/không phát lệnh mới: `host/robot_host/position.py:339-343`, `host/robot_host/link.py:241-245`.
- Hủy từ robot/host: setter tay `set_velocity/set_rpm/set_manual` và các biến thể operator: `host/robot_host/link.py:83-126`; `STOP`: `host/robot_host/link.py:128-143`; `reset_fault`: `host/robot_host/link.py:145-155`; nút Hủy: `host/robot_host/link.py:206-213`; stale/latch: `host/robot_host/link.py:270-286`. Khi start bị từ chối do stale/latch mà có lịch chạy cũ, helper cũng clear target và đưa STOP vào hàng đợi: `host/robot_host/link.py:270-276`.
- Hủy từ GUI: Space/nút STOP gọi `_software_stop()` → `link.stop()`: `host/robot_host/gui.py:2331-2336`; mất focus nhận diện cả `position.active` dù lệnh vận tốc đang bằng 0: `host/robot_host/gui.py:2195-2207`; ẩn cửa sổ gọi `link.stop()`: `host/robot_host/gui.py:2209-2221`; latch an toàn chặn hướng đang giữ: `host/robot_host/gui.py:2190-2193`.
- E-STOP vật lý/cắt nguồn: **KHÔNG CÓ TRONG CODE**; chỉ có STOP phần mềm như trên và timeout/stale của firmware: `docs/uart_protocol.md:217-224`, `host/robot_host/gui.py:607-610`.
- Mất kết nối: `_set_connected(False, ...)` chỉ đổi trạng thái tại `host/robot_host/link.py:338-341`; khi telemetry quá hạn, `_refresh_safety_locked()` → `_enter_stale_latch_locked()` abort, clear target và đưa STOP vào hàng đợi (`host/robot_host/link.py:318-336`, `host/robot_host/link.py:278-286`), writer cũng ưu tiên STOP khi telemetry không tươi hoặc latch còn (`host/robot_host/link.py:370-380`).
- Race: odometry, controller, target, mode, snapshot, writer peek/commit đều nằm sau cùng một `self._lock` của `RobotLink`: `host/robot_host/link.py:35`, `host/robot_host/link.py:335-349`, `host/robot_host/link.py:370-429`, `host/robot_host/link.py:431-465`
; `TcpLink._apply_telemetry()` được gọi trong cùng lock: `host/robot_host/tcp_link.py:80-98`. GUI chỉ đọc snapshot copy: `host/robot_host/link.py:431-465`, `host/robot_host/gui.py:4144-4155`.

### F.4. GUI, CLI và CSV

- Tab **VỊ TRÍ** dựng card **HOME / VỊ TRÍ BAN ĐẦU** trước card mục tiêu: `x0/y0/θ0(°)`, nút **Đặt vị trí ban đầu**, **Đặt vị trí hiện tại làm HOME**, **Về HOME**, checkbox **Về HOME khi kết thúc hình vuông/đường tròn**: `host/robot_host/gui.py`.
- Card mục tiêu giữ ô `x_d/y_d/θ_d(°)`, checkbox tương đối, nút **Đi tới/Hủy/Hình vuông 1 m/Đường tròn r=0,5 m**, 7 ô thông số, **Áp dụng**, vùng trạng thái: `host/robot_host/gui.py`.
- A1: GUI đổi `θ_d(°)` sang radian bằng `math.radians()` trước khi gọi `start_position_goal()`; CLI `--pos-goal` và `--pos-suite` cũng quy đổi độ→radian ở biên. Test: `host/tests/test_position.py::test_gui_position_theta_degrees_is_converted_to_radians`, `host/tests/test_cli.py::test_position_suite_converts_heading_degrees_to_radians`.
- A2: ba nút đi tới/vuông/tròn gọi `release_motion_latch()` trước start nếu link có helper; lõi `start_position_goal()` vẫn không auto-release. Test: `test_gui_position_buttons_release_motion_latch_first`.
- HOME: `_home_go()` khóa latch, đổi `θ0` sang radian, gọi `start_position_goal(x0, y0, θ0, False)`; `_home_use_current()` lấy `snapshot()["pose"]`; `_home_set_initial()` gọi `link.set_odometry_pose()` rồi reset trail; `_reset_odometry()` đưa HOME về `(0,0,0°)`; `_maybe_auto_home()` chỉ chạy khi metrics `kind in ("square","circle")` và `state=="REACHED"`.
- Profile lưu/khôi phục HOME dạng `{"x","y","theta_deg"}` optional, profile cũ không có `home` vẫn hợp lệ: `host/robot_host/profiles.py`, `host/tests/test_home.py`, `host/tests/test_profiles.py`.
- Bản đồ canvas và PNG vẽ marker HOME tròn + hướng θ + chữ `H` màu tím.
- CLI thêm `--init-pose X Y THETA_DEG`; sau `link.start()` gọi `set_odometry_pose(..., math.radians(theta_deg))`: `host/main.py`, `host/tests/test_cli.py::test_parse_args_accepts_init_pose`.
- Overlay bản đồ: nét đứt tham chiếu + mục tiêu `D`; full-redraw khi đổi `run_seq`: `host/robot_host/gui.py`.
- CLI suite chạy 6 bài, gồm `về HOME (0, 0, 0°)`: `host/main.py`.
- CSV tự ghi khi `_finish()` với tên `pos_<kind>_<YYYYmmdd_HHMMSS>.csv`, thêm hậu tố nếu trùng, thư mục `pos_csv_dir` hoặc cwd: `host/robot_host/position.py`. Header 18 cột: `t_ms, x, y, theta_deg, xd, yd, thetad_deg, ex_r, ey_r, etheta_deg, vx_cmd, vy_cmd, w_cmd, rpm1_actual, rpm2_actual, rpm3_actual, rpm4_actual, state`.

### F.5. Kết quả `--sim --pos-suite` sau sửa A1/HOME

Lệnh: `cd host && python3 -u main.py --sim --monitor --pos-suite`. Tất cả dùng tham số mặc định của `RobotConfig`.

| Bài | Trạng thái | Sai số dừng (m) | Sai số góc (°) | Thời gian (s) | Vọt lố (%) | RMS tròn (m) |
|---|---|---:|---:|---:|---:|---:|
| đi tới `(1, 0, 0°)` | `REACHED` | 0.008 | 0.3 | 3.16 | 0.0 | 0.000 |
| đi tới `(1, 1, 0°)` | `REACHED` | 0.008 | 0.4 | 3.15 | 0.0 | 0.000 |
| đi tới `(0, 0, 90°)` | `REACHED` | 0.008 | 0.5 | 4.07 | 0.0 | 0.000 |
| hình vuông 1 m | `REACHED` | 0.007 | 0.7 | 8.52 | 0.0 | 0.000 |
| đường tròn `r=0.5 m` | `REACHED` | 0.007 | 0.4 | 17.22 | 0.0 | 0.129 |
| về HOME `(0, 0, 0°)` | `REACHED` | 0.002 | 2.0 | 1.58 | 27.3 | 0.000 |

- Bài 90° kết thúc `0.5°`, xác nhận lỗi độ/radian A1 đã được sửa.
- `python3 -m pytest -q` → `390 passed`; `pio run -d firmware` → SUCCESS, RAM `2080/20480` (10.2%), Flash `29276/65536` (44.7%).
- Vọt lố 27.3% của bài HOME là overshoot góc nhỏ quanh đích (dừng ở `2.0°`), không phải vọt vị trí; sai số vị trí cuối `0.002 m`.

### F.6. Hạn chế/rủi ro còn lại

- Không có E-STOP cắt nguồn; STOP chỉ dừng điều khiển: `docs/uart_protocol.md:217-224`, `host/robot_host/gui.py`.
- Vòng ngoài phụ thuộc odometry bánh; trượt bánh gây trôi pose và không có IMU để hiệu chỉnh: `docs/architecture.md:153-154`.
- `SimulatedLink` đảo `vx/vy` trước IK để khớp chiều world mô phỏng: `host/robot_host/sim_link.py`; robot thật cần hiệu chuẩn hình học và dấu bánh bằng `--invert-vy/--invert-omega`.
- Đường tròn là reference theo thời gian + P; RMS tại bán kính 0,5 m và tốc độ 0,2 m/s là `0.129 m`, không phải bám sát không sai số.
- `pos_v_min/pos_omega_min` bị bỏ qua khi đã vào vùng `at_target`, nhưng có thể gây vọt nhỏ ngay trước ngưỡng.
- CSV được chụp snapshot trong `_finish()` và ghi bởi thread nền (`flush_csv_async`/`wait_csv`), không giữ `link._lock`; `run_monitor` chờ tối đa 1 s trước khi in metrics: `host/robot_host/position.py:405-432`, `host/robot_host/link.py:383-391`, `host/main.py`.
- HOME tự động chỉ dành cho hình vuông/đường tròn và chỉ một lần mỗi `finished_seq`; không áp dụng cho bài `goal` để tránh quay về ngoài ý muốn.

## G. BỔ SUNG

### G.1. Giá trị mặc định thực tế

| Tham số | Giá trị mặc định trong code | file:line |
|---|---|---|
| `Kpx` | `2.0` (`pos_kpx`) | `host/robot_host/config.py:43`, gán tại `:79` |
| `Kpy` | `2.0` (`pos_kpy`) | `host/robot_host/config.py:44`, gán tại `:80` |
| `Kpθ` | `3.0` (`pos_kp_theta`) | `host/robot_host/config.py:45`, gán tại `:81` |
| `v_max` | `0.6 m/s` (`pos_v_max`) | `host/robot_host/config.py:46`, gán tại `:82` |
| `ω_max` | `2.0 rad/s` (`pos_omega_max`) | `host/robot_host/config.py:47`, gán tại `:83` |
| `v_min` | `0.03 m/s` (`pos_v_min`) | `host/robot_host/config.py:48`, gán tại `:84` |
| `ω_min` | `0.15 rad/s` (`pos_omega_min`) | `host/robot_host/config.py:49`, gán tại `:85` |
| `a_max` | `0.8 m/s²` (`pos_a_max`) | `host/robot_host/config.py:50`, gán tại `:86` |
| `α_max` | `3.0 rad/s²` (`pos_alpha_max`) | `host/robot_host/config.py:51`, gán tại `:87` |
| `eps_pos` | `0.010 m` (`pos_eps`) | `host/robot_host/config.py:52`, gán tại `:88` |
| `eps_theta` | `2.0°` (`pos_eps_theta_deg`) | `host/robot_host/config.py:53`, gán tại `:89` |
| `hold_time` | `0.3 s` (`pos_hold_time`) | `host/robot_host/config.py:54`, gán tại `:90` |
| `timeout` | `20.0 s` (`pos_timeout`) | `host/robot_host/config.py:55`, gán tại `:91` |
| nhịp chạy | `50 Hz` (`command_rate_hz`), chu kỳ `1/50 = 0.02 s` | `host/robot_host/config.py:39`, `host/robot_host/config.py:108-110`, vòng gửi lệnh `host/robot_host/tcp_link.py:476-484`; vòng vị trí chạy theo telemetry `host/robot_host/tcp_link.py:80-90` |
| bán kính quỹ đạo tròn | `0.5 m` (`pos_circle_radius`) | `host/robot_host/config.py:56`, gán tại `:92` |
| vận tốc quỹ đạo tròn | `0.2 m/s` (`pos_circle_speed`) | `host/robot_host/config.py:57`, gán tại `:93` |
| kích thước hình vuông | `1.0 m` mỗi cạnh (`size=1.0`) | `host/robot_host/link.py:184-189`, `host/robot_host/position.py:308-320` |

### G.2. Nút dừng trên thanh tiêu đề GUI

- Nhãn chính xác là **`"STOP"`**, không phải `"E-STOP"`: `host/robot_host/gui.py:434-443`. Header được ghi chú là nút STOP phần mềm: `host/robot_host/gui.py:348-349`.
- Callback `RobotGUI._software_stop()` gọi `self.link.stop()`: `host/robot_host/gui.py:2331-2337`.
- `RobotLink.stop()` abort position, tăng `operator_epoch`, đưa về `velocity`, zero target và đặt `_pending_stop`: `host/robot_host/link.py:128-137`.
- Lệnh thực gửi xuống là `STOP\n` qua `format_stop()`: `host/robot_host/protocol.py:68-70`. Đây là dừng điều khiển, **KHÔNG CÓ TRONG CODE** mạch cắt nguồn động cơ; onboarding cũng ghi rõ `Robot chưa có E-STOP vật lý cắt nguồn động cơ.`: `host/robot_host/gui.py:607-610`.

### G.3. Điện áp pin trên thanh tiêu đề GUI

- `pin_var` được khởi tạo bằng chuỗi cố định `"Pin: --V"` và chỉ gán vào label; **KHÔNG CÓ TRONG CODE** lệnh `pin_var.set(...)` hay nguồn đo pin: `host/robot_host/gui.py:377`, `host/robot_host/gui.py:386-393`.
- Telemetry `T` không có trường pin: format `T,<t_ms>,<rpm_act_x10 x4>,<rpm_set_x10 x4>` tại `host/robot_host/protocol.py:12-20`; parser chỉ nhận đúng 10 trường và trả `t_ms + 4 rpm_actual + 4 rpm_setpoint`: `host/robot_host/protocol.py:98-116`; class `Telemetry` cũng chỉ có ba nhóm đó: `host/robot_host/protocol.py:24-35`.
- Vì vậy giá trị hiển thị là placeholder, **không phải đo thật**.

### G.4. Góc θ trên ODOMETRY và giá trị tích lũy

- `Odometry.update()` cộng `dtheta` rồi chuẩn hóa bằng `atan2(sin(...), cos(...))`, nên `pose.theta` nằm trong `(-π, π]`: `host/robot_host/odometry.py:62-65`.
- Khung ODOMETRY in `math.degrees(pose.theta)` nên hiển thị θ đã quy về `±180°`: `host/robot_host/gui.py:4310-4314`. Bản đồ cũng in `math.degrees(stats["theta"])` từ `current.theta`: `host/robot_host/gui.py:3409-3412`, `host/robot_host/odometry_map.py:173`.
- Góc tích lũy/unwrapped kiểu `theta_total`: **KHÔNG CÓ TRONG CODE**. `TrajectoryPoint` chỉ lưu `theta` đã chuẩn hóa: `host/robot_host/odometry_map.py:15-17`.
- CSV bản đồ có cột `heading_deg`, nhưng ghi `math.degrees(point.theta)` nên vẫn là góc đã quy về `±180°`, không phải góc tích lũy: `host/robot_host/gui.py:3915-3939`.

### G.5. Header CSV chính xác

- CSV telemetry tab NHẬT KÝ: `t_ms, rpm1_actual, rpm2_actual, rpm3_actual, rpm4_actual, rpm1_setpoint, rpm2_setpoint, rpm3_setpoint, rpm4_setpoint` — `host/robot_host/gui.py:2635-2639`.
- CSV biểu đồ telemetry: `time_s, rpm1_actual, rpm2_actual, rpm3_actual, rpm4_actual, rpm1_setpoint, rpm2_setpoint, rpm3_setpoint, rpm4_setpoint` — `host/robot_host/gui.py:3025-3029`.
- CSV tab BẢN ĐỒ: `elapsed_s, x_m, y_m, heading_deg, vx_m_s, vy_m_s, omega_rad_s, total_distance_m` — `host/robot_host/gui.py:3915-3926`.
- CSV `pos_*.csv`: `t_ms, x, y, theta_deg, xd, yd, thetad_deg, ex_r, ey_r, etheta_deg, vx_cmd, vy_cmd, w_cmd, rpm1_actual, rpm2_actual, rpm3_actual, rpm4_actual, state` — `host/robot_host/position.py:21-40`, writer tại `host/robot_host/position.py:608-623`.

### G.6. Công thức tab XUNG

Tất cả lấy từ `analyze_step()` trong `host/robot_host/pulse.py:43-95`; GUI gọi hàm này tại `host/robot_host/gui.py:2469-2491`.

- Cửa sổ mẫu: chỉ mẫu có `0.0 <= t_value <= on_duration_s + 0.05`: `host/robot_host/pulse.py:52-56`.
- `sign = +1` nếu target dương, ngược lại `-1`; `magnitude = abs(target)`: `host/robot_host/pulse.py:60-61`.
- Rise time: thời điểm mẫu **đầu tiên** có `rpm * sign >= 0.9 * magnitude`, tức **90% của target**, không nội suy, không ngưỡng 10%: `host/robot_host/pulse.py:63-67`.
- Peak: `max(sign * rpm)` rồi đổi lại dấu target, trả `peak_rpm`: `host/robot_host/pulse.py:69`, `:90`.
- Overshoot: `max(0.0, (peak - magnitude) / magnitude * 100.0)`, tính trên `|target|` và clamp về 0: `host/robot_host/pulse.py:70`.
- Settling time: quét ngược từ mẫu cuối, lấy timestamp của mẫu **ngay sau** mẫu cuối cùng nằm ngoài dải; dải là `|rpm - target| <= tolerance`, với `tolerance = max(0.05 * magnitude, 1.0)` tức **±5% `|target|` nhưng tối thiểu 1 RPM**. Nếu không có mẫu nào ngoài dải thì `0.0 ms`: `host/robot_host/pulse.py:72-81`.
- SSE/steady error: `mean(tail) - target`. `tail` là các mẫu có `t_value >= 0.8 * duration`, tức **20% cuối của pha ON**; nếu rỗng thì lấy `20%` mẫu cuối theo số lượng: `host/robot_host/pulse.py:83-86`. Giá trị xác lập là trung bình cộng của `tail`, không phải mẫu cuối.
- `tools/step_response.py` khác GUI: dùng absolute peak, overshoot không clamp, settle là timestamp mẫu cuối ngoài dải so với telemetry đầu tiên và dải **±2%/1 RPM**; tool này không tính rise time/SSE: `tools/step_response.py:153-179`.

### G.7. RMS đường tròn 0,129 m và đoạn tính

- `rms_circle_error_m = sqrt(_sum_sq_error / _error_count)`, với `_sum_sq_error += ex*ex + ey*ey` ở **mỗi lần `PositionController.update()`** khi `kind == "circle"`: `host/robot_host/position.py:359-361`, `host/robot_host/position.py:452-454`. Bộ đếm được reset trong `_begin()`: `host/robot_host/position.py:263-264`.
- Quỹ đạo tròn bắt đầu ngay tại pose hiện tại; tâm nằm bên trái điểm bắt đầu và reference tại `elapsed=0` trùng điểm xuất phát, nên **KHÔNG CÓ TRONG CODE** đoạn "tiếp cận từ điểm xuất phát" riêng biệt: `host/robot_host/position.py:195-203`, `host/robot_host/position.py:217-223`. Tuy nhiên RMS vẫn gồm toàn bộ transient đầu từ robot đứng yên sang reference có vận tốc.
- Từ CSV kết quả `/tmp/opencode/pos-suite-final/pos_circle_20261129_000047.csv:1-860` (860 mẫu, `t_ms` 19570→36750): RMS toàn bộ = `0.1291 m` → `0.129 m` như báo cáo F.5.
- Bỏ 1 giây đầu (810 mẫu còn lại): RMS = `0.1307 m` → `0.131 m`. Bỏ 2 giây đầu: `0.1285 m`.
- Nếu định nghĩa "đã vào quỹ đạo" là sai số bán kính `<= 0,02 m` liên tục 20 mẫu (từ khoảng 3,5 s sau khi bắt đầu), RMS trên 685 mẫu còn lại = `0.1213 m` → `0.121 m`. Con số này là phép tính bổ sung từ CSV, không phải metric mà code in ra.
