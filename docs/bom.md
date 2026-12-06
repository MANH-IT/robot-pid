# Danh mục linh kiện (BOM)

Danh sách linh kiện thực tế cho robot Mecanum 4 bánh.

| STT | Tên linh kiện | Thông số kỹ thuật chính | SL |
|---|---|---|---|
| 1 | Vi điều khiển STM32F103C8T6 (Blue Pill) | ARM Cortex-M3, 72MHz, 64KB Flash, 20KB SRAM | 1 |
| 2 | Mạch nạp ST-Link V2 | Cổng USB, giao tiếp SWD | 1 |
| 3 | **KHÔNG DÙNG** – Bo mạch ESP8266EX, WiFi 2.4GHz (WiFi đã bỏ khỏi dự án). | WiFi 2.4GHz, giao tiếp UART, logic 3.3V | 1 |
| 4 | Module Driver cầu H BTS7960 | Cầu H công suất; BTS7960 dùng RPWM/LPWM. Firmware xuất **RPWM (TIM1) + LPWM (TIM3)** tương thích trực tiếp | 4 |
| 5 | Động cơ DC giảm tốc JGB37-520 | 12V, 333 RPM, tích hợp Encoder Hall 2 kênh A/B | 4 |
| 6 | Bánh xe Mecanum | Đường kính 80mm, con lăn góc 45° | 4 |
| 7 | Khung gầm robot | Chất liệu mica, kích thước 200 x 200 mm | 1 |
| 8 | Mạch hạ áp DC-DC (Mạch hạ áp 20 A) | Hạ áp 21V xuống 12V, chịu tải dòng lớn cho 4 động cơ | 1 |
| 9 | Mạch hạ áp DC-DC (Mạch LM2596 có led hiển thị ) | Hạ áp 21V xuống 5V, dòng 3A | 1 |
| 10 | Đế lấy nguồn pin | Loại chân đế 4cm, tương thích bộ pin thực tế | 1 |
| 11 | Pin Li-ion | 5S (18V danh định, 21V khi sạc đầy), 6,0 Ah, tích hợp BMS | 1 |
| 12 | **KHÔNG DÙNG cho WiFi** – Mạch hạ áp DC-DC (Buck) 3.3V (chỉ dự phòng). | Hạ áp 5V xuống 3.3V, cấp dòng đỉnh > 500mA | 1 |
| 13 | Dây điện Silicon | Loại 14AWG (màu đỏ - 1mét và đen – 1 mét), chịu dòng lớn | 2m |
| 14 | Dây Jumper | Đầu đực - cái, dài 20cm | 20 sợi |
| 15 | Terminal & Connector | Đầu nối cắm nguồn, động cơ (dạng XT60 hoặc Terminal bắt vít) | 1 bộ |
| 16 | Cọc trụ đồng đực cái 40 mm |  | 16 cái |
| 17 | **KHÔNG DÙNG** – Đế mở rộng chân cắm cho NodeMCU HW-389 (WiFi đã bỏ). |  | 1 |

## Sơ đồ phân phối nguồn

```
Pin Li-ion 5S 18 V (21 V khi đầy) 6,0 Ah + BMS
   │
   ├── Cầu chì tổng + Công tắc nguồn (dự phòng lắp E-STOP; hiện chưa có)
   │
   ├── Buck 20 A: 21 V → 12 V ──► VM 4 × driver cầu H ──► 4 × JGB37-520
   │
   ├── LM2596: 21 V → 5 V ─────► Blue Pill 5V, logic driver, encoder VCC
   │
   ├── Buck 5 V → 3,3 V ───────► rail 3,3 V dự phòng
   │
   └── MP1584 (dự phòng) ──────► rail điều chỉnh 0.8–20 V, tối đa 3 A
```

## Ghi chú

- Công tắc 3 chân ≥ 20 A (nếu bổ sung) dùng làm công tắc nguồn / E-STOP cắt 12 V, nhưng **không thay thế cầu chì**. Robot hiện chưa lắp E-STOP vật lý. Cầu chì tổng, tụ lọc nguồn, level shifter (nếu driver cần logic 5 V cho 8 kênh RPWM/LPWM) và điện trở chia áp encoder chưa có trong BOM; xem [pinout.md](pinout.md) mục 9.
- Firmware **không có ngõ E-STOP phần cứng**: PC0 là `RESERVED / NOT CONNECTED`, không cấu hình EXTI0, không boot check, không cờ chốt. `STOP` qua UART, timeout 500 ms và fault encoder chỉ dừng điều khiển (PWM = 0), không cắt nguồn động cơ. Muốn dừng khẩn cấp thực sự cần thêm mạch ngắt công suất 12 V độc lập với firmware.
- Buck 12 V phải chịu được dòng khởi động lớn của 4 động cơ (12,8 A stall); dùng dây 14 AWG cho nhánh nguồn động cơ.
- WiFi bridge ESP8266/NodeMCU đã được bỏ khỏi repo; các mục ESP8266 và đế NodeMCU trong BOM không còn dùng. Host nối STM32 trực tiếp qua USB-UART 3,3 V.
- Các mục buck 3,3 V và đế NodeMCU chỉ giữ làm dự phòng; không cấp nguồn cho module WiFi.
- MP1584 là buck điều chỉnh: **chỉnh đúng điện áp ra trước khi nối tải**, dùng dự phòng cho rail 5 V hoặc 3,3 V; không nối song song hai buck khác điện áp.
- BTS7960 ghi 43 A là dòng đỉnh của chip/module; dòng stall thực mỗi JGB37-520 chỉ ~3,2 A. Vẫn dùng dây 14 AWG cho nhánh 12 V và giữ nhánh ngắn.
- Firmware điều khiển **RPWM/LPWM** cho mỗi bánh (TIM1/TIM3) — tương thích trực tiếp BTS7960; xem [pinout.md](pinout.md) mục 4.2.
- Encoder Hall của JGB37-520 thường dùng 5 V: dùng cầu chia 10 kΩ/20 kΩ hoặc level shifter trước khi vào STM32 3,3 V.
- Host chỉ hỗ trợ USB-UART có dây (`python3 main.py --port <COMx>`); không còn WiFi/TCP hay token.
- Sơ đồ đấu dây chi tiết: [pinout.md](pinout.md).
