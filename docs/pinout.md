# Sơ đồ chân và đấu dây

Thiết kế dây dưới đây được tính lại theo **BOM hiện tại** ([bom.md](bom.md)):

- Pin Li-ion 5S 6,0 Ah (18 V danh định, 21 V khi đầy) có BMS.
- Buck 20 A: 21 V → 12 V cho 4 × driver cầu H.
- LM2596: 21 V → 5 V / 3 A cho Blue Pill, logic driver, encoder.
- Buck 3,3 V: 5 V → 3,3 V / > 500 mA cho ESP8266 (hoặc cấp NodeMCU qua VIN 5 V).
- 4 × JGB37-520 12 V 333 RPM + encoder Hall; 4 × driver cầu H; STM32F103C8T6.

> Các giá trị dòng của động cơ là **giả thiết tiêu biểu**, phải đối chiếu datasheet lô hàng thực tế. Nếu sai khác nhiều, tính lại theo mục 2.

## 1. Sơ đồ khối nguồn

```
Pin 5S 18 V (21 V đầy) 6,0 Ah + BMS
  P+ ──► Cầu chì 15 A ──► [dự phòng: E-STOP cắt công suất, hiện chưa lắp] ──► Bus pin
  P- ───────────────────────────────► Điểm sao GND
                                         │
        ┌────────────────────────────────┼─────────────────────────────┐
        │                                │                             │
   Buck 20 A 21V→12V              LM2596 21V→5V                 Buck 3.3V
        │                                │                        (5V→3.3V)
   Bus 12 V                         Bus 5 V                          │
        │                          ┌─────┼──────────┐           Bus 3,3 V
        │                          │     │          │                │
   4 × driver VM            Blue Pill 5V  Driver VCC Encoder VCC  NodeMCU V3
        │                          │         │          │             │
   4 × động cơ JGB37-520      STM32 3.3V logic  R_EN/L_EN       (TX/RX 3.3V)
        │
    Encoder A/B ──► cầu chia 10k/20k ──► PA0/PA1, PB10/PB11, PB6/PB7, PB8/PB9
```

Nguyên tắc:

- Cầu chì nằm **ngay sau pin**, trước mọi buck. Nếu sau này bổ sung E-STOP, đặt tiếp điểm cắt công suất ngay sau cầu chì; robot hiện chưa có E-STOP vật lý.
- Buck 12 V chỉ nuôi động cơ; buck 5 V nuôi logic; buck 3,3 V chỉ nuôi ESP.
- Tất cả GND nối về **một điểm sao** tại cực âm pin/BMS.

## 2. Tính toán phụ tải và chọn nguồn

### 2.1 Giả thiết động cơ JGB37-520 12 V 333 RPM

| Thông số | Giá trị dùng tính toán |
|---|---|
| Điện áp định mức | 12 V |
| Dòng không tải | 0,18 A |
| Dòng định mức | 0,60 A |
| Dòng kẹt (stall) | 3,2 A |
| 4 động cơ – định mức | 2,4 A |
| 4 động cơ – stall | 12,8 A |
| Công suất 4 động cơ – định mức | 28,8 W |
| Công suất 4 động cơ – stall | 153,6 W |

### 2.2 Dòng từng rail

| Rail | Tải | Dòng trung bình | Dòng đỉnh |
|---|---|---|---|
| 12 V | 4 × JGB37-520 | 2,4 A | 12,8 A (stall) |
| 5 V | Blue Pill | 0,05 A | 0,05 A |
| 5 V | 4 × logic driver cầu H | 0,06 A | 0,06 A |
| 5 V | 4 × encoder Hall | 0,08 A | 0,08 A |
| 5 V | Đầu vào buck 3,3 V | 0,27 A | 0,39 A |
| **5 V** | **Tổng** | **0,46 A** | **0,58 A** |
| 3,3 V | ESP8266 / NodeMCU V3 | 0,08 A | 0,35 A (thiết kế 0,5 A) |

### 2.3 Dòng pin và thời gian chạy

Dùng hiệu suất thực tế: buck 12 V ≈ 0,90; LM2596 ≈ 0,78; buck 3,3 V ≈ 0,85.

```
Chế độ định mức:
P_pin = 28,8/0,90 + (5 × 0,46)/0,78 = 32,0 + 2,95 ≈ 35,0 W
I_pin = 35,0 / 18,5 ≈ 1,89 A

Chế độ stall:
P_pin = 153,6/0,90 + 2,95 ≈ 173,6 W
I_pin = 173,6 / 18,5 ≈ 9,4 A
```

- BMS và cầu chì phải chịu **≥ 10 A liên tục ngắn hạn**, tốt nhất ≥ 20 A đỉnh.
- Thời gian chạy lý thuyết: `6,0 Ah × 0,8 / 1,89 ≈ 2,5 h`; thực tế 1,8–2,2 h do tải thay đổi.
- Dòng khởi động có thể vượt 9,4 A trong vài trăm ms; chọn cầu chì **slow-blow**.

### 2.4 Kiểm tra công suất buck

| Buck | Dòng ra cần | Định mức | Hệ số dư |
|---|---|---|---|
| 21 V → 12 V | 12,8 A (stall), 2,4 A (định mức) | 20 A | 1,56× stall |
| 21 V → 5 V | 0,58 A | 3 A | 5,2× |
| 5 V → 3,3 V | 0,5 A | > 0,5 A | 1,0× (nên chọn ≥ 1 A) |

Lưu ý:

- Buck 12 V 20 A là đủ cho stall ngắn hạn; không chạy stall liên tục.
- LM2596 3 A chỉ đạt 3 A khi tản nhiệt tốt; tải thực 0,58 A nên không cần heatsink lớn.
- Buck 3,3 V loại "> 500 mA" đang sát đỉnh ESP; nếu mua mới nên chọn **≥ 1 A**.

## 3. Chọn dây và cầu chì

### 3.1 Tiết diện dây

Điện trở 14 AWG ≈ **8,286 mΩ/m**; ampacity chassis ≈ **15 A**.
Sụt áp: `ΔV = I × 2L × R_per_m` (L là chiều dài một chiều).

| Nhánh | Dòng lớn nhất | Dây | Ghi chú |
|---|---|---|---|
| Pin → cầu chì → bus | 9,4 A | 14 AWG (12 AWG nếu > 0,5 m) | đỏ (+), đen (−) |
| Bus 12 V → mỗi driver | 3,2 A/nhánh, 12,8 A tổng | 14 AWG bus, 14–16 AWG nhánh | giữ nhánh < 0,5 m |
| 5 V | 0,58 A | 20–22 AWG | |
| 3,3 V | 0,5 A | 22–24 AWG | |
| Encoder A/B | < 5 mA | 24–26 AWG | nên xoắn đôi |
| PWM, UART | < 1 mA | 24–26 AWG (jumper) | |

Ví dụ sụt áp: bus 12 V dài 0,5 m, dòng 12,8 A:

```
ΔV = 12,8 × 2 × 0,5 × 0,008286 ≈ 0,106 V  (≈ 0,9 %)
```

Giữ tổng chiều dài nhánh 12 V **< 1 m** để sụt áp < 2 %.

### 3.2 Cầu chì

| Vị trí | Định mức | Loại |
|---|---|---|
| Tổng, ngay sau pin | 15 A | ATO blade slow-blow |
| Mỗi động cơ (tùy chọn) | 5 A | slow-blow |
| 5 V (tùy chọn) | 1 A | |
| 3,3 V (tùy chọn) | 1 A | |

Kiểm tra: 15 A > 9,4 A đỉnh và ≤ ampacity 14 AWG (15 A); dòng định mức chỉ 1,9 A nên an toàn.

## 4. Đấu dây chi tiết

### 4.1 Pin → phân phối

| Từ | Tới | Dây |
|---|---|---|
| Pin P+ | Cầu chì 15 A | 14 AWG đỏ |
| Cầu chì | Bus + (buck 12 V, LM2596) | 14 AWG đỏ |
| Pin P- | Điểm sao GND | 14 AWG đen |
| Bus GND | GND các buck, BTS, Blue Pill, ESP | 14–22 AWG đen |

- Robot hiện **chưa có E-STOP vật lý**. Nếu bổ sung, chọn tiếp điểm DC ≥ 20 A (tiếp điểm AC dễ hàn dính) và đặt sau cầu chì để cắt VM 12 V trước driver.
- Đặt cầu chì sát cực pin nhất có thể.

### 4.2 Bus 12 V → driver cầu H → động cơ

Firmware điều khiển mỗi bánh bằng **RPWM + LPWM** (8 kênh) — tương thích trực tiếp BTS7960. M1/M3 dùng TIM3, M2/M4 dùng TIM1, đều 20 kHz; dừng = cả hai = 0; `motor_brake_all()` = cả hai 100% (phanh tích cực, **không được gọi** bởi STOP/timeout/fault). Đổi chiều luôn đưa duty về 0 trong 5 ms rồi tăng lại theo slew rate; duty bị kẹp bởi `MOTOR_DUTY_LIMIT`. Firmware điều khiển **DRV_EN (PA5, active high)**: kéo thấp khi STOP chốt/timeout/fault và kéo cao lại khi chốt được mở hợp lệ. Các chân R_EN/L_EN riêng của từng module BTS7960 vẫn phải nối cố định mức active (thường 5 V). Khi MCU reset/boot hoặc mất nguồn logic, cần điện trở kéo mức phần cứng và phải đo mức thực tế trước khi vận hành.

| Driver | Nối |
|---|---|
| VM / V+ | Bus 12 V |
| GND (power) | Power GND (điểm sao) |
| VCC (logic) | 5 V logic (nếu module yêu cầu) |
| GND (logic) | Logic GND |
| EN (nếu có) | 5 V (qua 10 kΩ hoặc nối thẳng) — **phải BẬT** để motor chạy |
| DRV_EN chung (nếu dùng) | PA5, active high; firmware kéo thấp khi STOP/timeout/fault |
| RPWM M1/M2/M3/M4 | PA6 / PA8 / PB0 / PA10 (TIM3_CH1, TIM1_CH1, TIM3_CH3, TIM1_CH3) |
| LPWM M1/M2/M3/M4 | PA7 / PA9 / PB1 / PA11 (TIM3_CH2, TIM1_CH2, TIM3_CH4, TIM1_CH4) |
| M+ / M− | Hai cực động cơ |

Bảng ghép bánh và encoder:

| Bánh | RPWM | LPWM | Encoder A | Encoder B |
|---|---|---|---|---|
| 1 – FL (trước-trái) | PA6 (TIM3_CH1) | PA7 (TIM3_CH2) | PA0 (TIM2_CH1) | PA1 (TIM2_CH2) |
| 2 – FR (trước-phải) | PA8 (TIM1_CH1) | PA9 (TIM1_CH2) | PB10 (EXTI10) | PB11 (GPIO input) |
| 3 – RL (sau-trái) | PB0 (TIM3_CH3) | PB1 (TIM3_CH4) | PB6 (TIM4_CH1) | PB7 (TIM4_CH2) |
| 4 – RR (sau-phải) | PA10 (TIM1_CH3) | PA11 (TIM1_CH4) | PB8 (EXTI8) | PB9 (GPIO input) |

> **Tương thích BTS7960:** firmware đã phù hợp với module BTS7960 RPWM/LPWM — không cần đổi firmware. Chỉ cần đảm bảo module được cấp VCC 5 V và R_EN/L_EN = mức active (thường 5 V). Firmware chỉ điều khiển enable chung DRV_EN/PA5, không điều khiển riêng R_EN/L_EN của từng module.

Lưu ý mức logic:

- Nếu module driver dùng buffer **74HC244** ở 5 V, mức cao 3,3 V có thể không đạt VIH ⇒ dùng **74HCT244** hoặc **TXS0108E** (8 kênh, 3,3 V → 5 V) cho 8 kênh RPWM/LPWM.
- Nếu đầu vào driver (VIH ≈ 2 V) nhận trực tiếp 3,3 V thì không cần level shifter; kiểm tra datasheet/module thực tế.
- **Không** nối 12 V vào VCC/RPWM/LPWM/EN.
- Đặt tụ **1000 µF/25 V** gần thanh phân phối 12 V hoặc 470 µF mỗi module để giảm sụt áp khi đảo chiều.

### 4.3 Bus 5 V

| Tải | Nối |
|---|---|
| Blue Pill | Chân 5V và GND |
| 4 × driver VCC (logic) | 5 V (nếu module yêu cầu) |
| 4 × encoder VCC | 5 V |
| Buck 3,3 V input | 5 V |

- Dùng dây 20–22 AWG, nối hình sao từ bus 5 V, tránh daisy-chain dài.
- Đặt **470 µF/16 V + 100 nF** tại đầu vào LM2596 và đầu ra 5 V.

### 4.4 Bus 3,3 V → ESP8266 (NodeMCU V3)

Firmware bridge hiện tại chạy trên **NodeMCU V3** (`env:nodemcuv2`), dùng UART0 qua `Serial.swap()` (UART1 không có RX):

| NodeMCU V3 | Nối |
|---|---|
| VIN (5 V) | Bus 5 V (khuyến nghị, qua regulator onboard) |
| 3V3 | Chỉ dùng khi đã ngắt USB; không cấp đồng thời VIN và 3V3 |
| GND | GND chung |
| GPIO13 (D7, RX sau swap) | PA2 (USART2_TX của STM32) |
| GPIO15 (D8, TX sau swap) | PA3 (USART2_RX của STM32) |
| EN / CH_PD | 3,3 V (module đã kéo sẵn) |
| GPIO0 | 3,3 V khi chạy bình thường |

- NodeMCU V3 có thể hút ~300–500 mA khi phát WiFi; dùng buck 3,3 V ≥ 1 A nếu không cấp qua VIN.
- Đặt **470 µF/10 V + 100 nF** sát chân nguồn của module để chịu đỉnh dòng WiFi.
- PA2/PA3 của STM32 là 3,3 V nên nối trực tiếp TX↔RX (chéo).
- **ESP-01S không dùng được với sketch hiện tại** vì ESP-01S không có GPIO13/GPIO15. Nếu vẫn dùng ESP-01S, phải bỏ `Serial.swap()` để dùng UART0 trên GPIO1/GPIO3 và nạp qua USB-TTL 3,3 V.

### 4.5 Encoder Hall → STM32

Mỗi JGB37-520 có 6 dây: `M1`, `M2`, `VCC`, `GND`, `A`, `B`.

Cầu chia áp cho A/B (5 V → 3,3 V):

```
Encoder A/B ──[ 10 kΩ ]──┬──► chân STM32 (xem bảng)
                         │
                      [ 20 kΩ ]
                         │
                        GND
```

```
Vout = 5 × 20 / (10 + 20) = 3,33 V
Dòng qua cầu chia ≈ 5 / 30 kΩ ≈ 0,167 mA
```

- Encoder 11 PPR motor; sau hộp giảm tốc 1:30 = 330 xung/vòng trục ra mỗi kênh; giải mã x4 = **1320 CPR**.
- Tần số xung mỗi kênh: `333/60 × 330 ≈ 1,83 kHz` (chu kỳ ≈ 546 µs).
- Nếu cần lọc nhiễu, chỉ dùng tụ **≤ 100 pF** (với 6,67 kΩ cho fc ≈ 240 kHz). **Không dùng 100 nF** vì sẽ lọc mất xung.
- Dùng cặp dây xoắn A/B, tránh song song sát dây động cơ.
- Nếu encoder là open-collector, bật pull-up nội trong firmware (đã bật `GPIO_PULLUP`) hoặc thêm 10 kΩ lên 3,3 V sau cầu chia.
- Nếu RPM hiển thị âm khi bánh tiến: đặt `ENCx_INVERT 1` trong `firmware/include/board.h`.
- Cả 4 bánh dùng **1320 CPR** (11 PPR × 30 × 4). Bánh 1 & 3 đếm bằng TIM2/TIM4; bánh 2 & 4 giải mã mềm nhưng đã bật EXTI trên **cả A và B** (PB10/PB11, PB8/PB9) nên cũng x4. Chu kỳ xung kênh A ở 333 RPM ≈ 546 µs; xung quadrature ≈ 7326 count/s mỗi encoder, hai encoder mềm ≈ 14,7 k IRQ/s.

### 4.6 ST-Link V2

| ST-Link | Blue Pill |
|---|---|
| 3,3 V | 3,3 V (chỉ tham chiếu; hoặc cấp nguồn khi nạp với động cơ OFF) |
| GND | GND |
| SWDIO | PA13 |
| SWCLK | PA14 |
| 5 V | **Không nối** |

- Khi nạp firmware, **ngắt nguồn 12 V động cơ**.
- Không nối 5 V của ST-Link vào Blue Pill khi Blue Pill đã được cấp 5 V từ LM2596.
- Tránh để ST-Link 3,3 V đấu song song với regulator onboard khi hệ thống đang chạy.

### 4.7 USB-UART có dây (thay WiFi)

| USB-UART (3,3 V) | STM32 |
|---|---|
| TX | PA3 (USART2_RX) |
| RX | PA2 (USART2_TX) |
| GND | GND |
| 3,3 V / 5 V | **Không nối** (chỉ dùng TX/RX/GND) |

Dùng CP2102/CH340 ở mức logic 3,3 V. Không nối 5 V TTL vào PA2/PA3.

Khi nạp qua ROM Bootloader (`pio run -e bluepill_uart -t upload --upload-port COMx`,
USB-TTL 3,3 V), cần BOOT0=1, BOOT1/PB2=0 và TX→PA10, RX→PA9. AN2606 chỉ hỗ trợ
USART1 cho STM32F10xxx, không hỗ trợ USART2. **PA9 dùng chung với LPWM M2 (FR), PA10 dùng chung với RPWM M4 (RR)**,
nên phải ngắt 12 V động cơ và rút dây LPWM M2/RPWM M4 khỏi driver trước khi nạp. Thay
`COMx` bằng cổng USB-TTL thực tế; env `bluepill_serial` (`upload_port = COM8`) vẫn
giữ nguyên để dùng dự phòng.

### 4.8 Bảng chân STM32F103C8T6

| Chân | Chức năng | Nối tới |
|---|---|---|
| PA0 | TIM2_CH1 | Encoder #1 kênh A (TIM2 encoder) |
| PA1 | TIM2_CH2 | Encoder #1 kênh B (TIM2 encoder) |
| PA2 | USART2_TX | RX của ESP8266 hoặc USB-UART (3,3 V) |
| PA3 | USART2_RX | TX của ESP8266 hoặc USB-UART (3,3 V) |
| PA5 | GPIO output | DRV_EN chung (active high) |
| PA6 | TIM3_CH1 | RPWM driver #1 (FL) |
| PA7 | TIM3_CH2 | LPWM driver #1 (FL) |
| PA8 | TIM1_CH1 | RPWM driver #2 (FR) |
| PA9 | TIM1_CH2 | LPWM driver #2 (FR) — dùng chung USART1 bootloader |
| PA10 | TIM1_CH3 | RPWM driver #4 (RR) — dùng chung USART1 bootloader |
| PA11 | TIM1_CH4 | LPWM driver #4 (RR) |
| PB0 | TIM3_CH3 | RPWM driver #3 (RL) |
| PB1 | TIM3_CH4 | LPWM driver #3 (RL) |
| PB6 | TIM4_CH1 | Encoder #3 kênh A (TIM4 encoder) |
| PB7 | TIM4_CH2 | Encoder #3 kênh B (TIM4 encoder) |
| PB8 | EXTI8 | Encoder M4 kênh A (giải mã mềm x4) |
| PB9 | EXTI9 | Encoder M4 kênh B (giải mã mềm x4) |
| PB10 | EXTI10 | Encoder M2 kênh A (giải mã mềm x4) |
| PB11 | EXTI11 | Encoder M2 kênh B (giải mã mềm x4) |
| PC0 | — | RESERVED / NOT CONNECTED (không dùng, không EXTI) |
| PC13 | LED onboard | Active low |
| PA13 | SWDIO | ST-Link |
| PA14 | SWCLK | ST-Link |
| 3V3 | Nguồn logic | Cầu chia áp / tham chiếu 3,3 V |
| 5V | Nguồn vào Blue Pill | Bus 5 V |
| GND | Ground | Điểm sao GND |

Thứ tự bánh: **#1 = FL, #2 = FR, #3 = RL, #4 = RR**.

### 4.9 Timer và tần số PWM

- HCLK mặc định = 64 MHz (HSI/2 × PLL16); TIM1/TIM3 (và TIM2/TIM4) đều nhận 64 MHz. Build với `-DROBOT_SYSCLK_HZ=72000000u` nếu có HSE 8 MHz đã xác nhận.
- PWM: `PSC = 0`, `ARR = ROBOT_SYSCLK_HZ / 20000 - 1` ⇒ 3199 ở 64 MHz (hoặc 3599 ở 72 MHz), luôn 20 kHz.
- TIM3 CH1/CH2 (PA6/PA7) → RPWM/LPWM M1 (FL).
- TIM1 CH1/CH2 (PA8/PA9) → RPWM/LPWM M2 (FR).
- TIM3 CH3/CH4 (PB0/PB1) → RPWM/LPWM M3 (RL).
- TIM1 CH3/CH4 (PA10/PA11) → RPWM/LPWM M4 (RR).
- TIM2/TIM4 encoder mode TI12 → M1/M3 (x4).
- M2/M4 giải mã mềm x4 qua EXTI10/11 (PB10/PB11) và EXTI8/9 (PB8/PB9).
- USART2 (PA2/PA3) @ 230400 8N1.

### 4.10 PC0 – RESERVED / NOT CONNECTED

- Robot hiện **không có nút E-STOP vật lý**. PC0 không được nối với công tắc, không được cấu hình làm GPIO input/EXTI và không ảnh hưởng tới trạng thái động cơ.
- Firmware đã bỏ cấu hình EXTI0, ISR, boot check và cờ chốt dừng liên quan đến PC0.
- `STOP` qua UART/TCP, timeout 500 ms và fault feedback encoder chỉ là dừng điều khiển: PWM 4 bánh = 0, PID/setpoint reset. Không có cơ chế firmware nào cắt nguồn 12 V.
- Nếu sau này lắp E-STOP thật, dùng tiếp điểm công suất DC ≥ 20 A cắt VM 12 V trước driver, **độc lập với firmware**. Không đưa 12 V/5 V vào chân STM32.

## 5. Kế hoạch connector

| Ký hiệu | Chức năng | Loại đề xuất |
|---|---|---|
| J1 | Pin vào | XT60 (đực trên robot) |
| J2 | Bus 12 V | Terminal bắt vít 2P hoặc XT60 |
| J3–J6 | Động cơ M+/M− | Terminal bắt vít 2P trên driver cầu H |
| J7 | Bus 5 V | Terminal 2P |
| J8 | Bus 3,3 V | Terminal 2P |
| J9 | ST-Link | Header 1×4 2,54 mm |
| J10 | NodeMCU V3 | Header 2×15 2,54 mm |
| J11–J14 | Động cơ + encoder | JST-XH 6P hoặc Dupont 6P |
| J15 | USB-UART | Header 1×4 (TX, RX, GND) |
| J16 | Blue Pill 5V/GND | Terminal 2P |

- Dùng **cọc trụ đồng 40 mm** (16 cái trong BOM) để gá Blue Pill, 4 module driver, các buck và ESP lên khung mica; tránh chạm mass giữa các board.
- Xiết terminal bằng ferrule/đầu cos trước khi hàn dây 14 AWG.

## 6. Quy ước màu dây

| Nhóm | Màu |
|---|---|
| Pin + / bus 12 V | Đỏ (14 AWG) |
| GND | Đen (14–22 AWG) |
| Bus 5 V | Đỏ (20–22 AWG) |
| Bus 3,3 V | Cam (22–24 AWG) |
| Encoder A | Xanh lá |
| Encoder B | Xanh dương |
| PWM | Trắng / xám |
| UART TX | Xanh lá |
| UART RX | Xanh dương |

Luôn dán nhãn hai đầu dây; không chỉ dựa vào màu.

## 7. Nối đất và chống nhiễu

- Điểm sao GND tại **cực âm pin/BMS**; mọi GND quay về đây.
- Tách **power GND** (pin, buck, driver power, động cơ) và **logic GND** (Blue Pill, ESP, encoder, driver logic); nối hai phần tại đúng một điểm.
- Không cho dòng động cơ chạy qua dây GND logic.
- Dây động cơ xoắn đôi; dây encoder xoắn đôi và đi xa dây động cơ; nếu bắt buộc giao nhau thì vuông góc.
- Nếu cáp encoder dài > 30 cm, dùng cáp có vỏ bọc, nối shield một đầu về GND.
- Đặt tụ gốm 100 nF sát chân VCC/GND của Blue Pill, ESP và mỗi encoder.

## 8. Checklist trước khi cấp nguồn

- [ ] Đo 12 V, 5 V, 3,3 V bằng đồng hồ **trước khi** cắm Blue Pill/ESP.
- [ ] Kiểm tra cực tính pin, XT60, terminal.
- [ ] Đã nối GND chung (pin, buck, BTS, STM32, ESP, encoder).
- [ ] Cầu chì 15 A có mặt đúng vị trí; nếu đã bổ sung E-STOP thì cắt được VM 12 V (robot hiện chưa lắp).
- [ ] Điện áp ra cầu chia encoder ≤ 3,3 V ở cả hai mức.
- [ ] Không cấp đồng thời VIN 5 V và 3V3 cho NodeMCU.
- [ ] ST-Link không nối 5 V; động cơ OFF khi nạp.
- [ ] BTS7960: RPWM/LPWM đã nối đúng (hardware firmware 8 PWM); GND chung; không cấp 12 V vào chân logic.
- [ ] PC0 để RESERVED / NOT CONNECTED; firmware không đọc chân này và không có boot check/latch dừng.
- [ ] Encoder bánh 2 & 4 nối đúng PB10/PB11 và PB8/PB9; firmware đếm x4 trên cả hai kênh.
- [ ] Lần đầu cấp nguồn nên dùng nguồn bench có giới hạn dòng.
- [ ] Kiểm tra chiều quay từng bánh trước khi đặt robot xuống đất.

## 9. Vật tư bổ sung khuyến nghị

Các mục dưới đây **chưa có trong BOM hiện tại** nhưng cần cho hệ thống dây an toàn/ổn định:

| Vật tư | Thông số | SL | Ghi chú |
|---|---|---|---|
| Cầu chì + đế | 15 A ATO slow-blow | 1 | bắt buộc |
| Nút dừng khẩn cấp | DC ≥ 20 A | 1 | chưa lắp; khuyến nghị bổ sung để cắt VM 12 V |
| Level shifter | 74HCT244 hoặc TXS0108E (8 kênh) | 1 | nếu driver cần logic 5 V cho 8 kênh RPWM/LPWM |
| Tụ 12 V | 1000 µF/25 V | 1–4 | gần driver cầu H |
| Tụ 5 V | 470 µF/16 V + 100 nF | 1 bộ | đầu vào/ra LM2596 |
| Tụ 3,3 V | 470 µF/10 V + 100 nF | 1 bộ | sát NodeMCU/ESP8266 |
| Điện trở chia áp | 10 kΩ + 20 kΩ | 8 bộ | cho 8 dây encoder |
| Dây 12 AWG | đỏ/đen | 0,5 m | nếu nhánh pin > 0,5 m |
| Cầu chì nhánh | 5 A slow-blow | 4 | tùy chọn, bảo vệ từng động cơ |
| Co nhiệt / đầu cos | phù hợp 14 AWG | 1 bộ | chống chập, đứt sợi |
