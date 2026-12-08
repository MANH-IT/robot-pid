# QUY TRÌNH THỬ TRÊN ROBOT THẬT

Tài liệu dành cho lần chạy đầu tiên và các lần hiệu chuẩn lại. Robot **không có E-STOP vật lý**; `STOP` và timeout 500 ms chỉ dừng điều khiển, không cắt nguồn 12 V.

---

## 0. An toàn bắt buộc

1. Kê 4 bánh khỏi mặt bàn hoặc đặt robot trong khu vực trống, không có người/vật cản.
2. Chuẩn bị **công tắc hoặc cầu chì cắt nguồn 12 V** trước driver, do người thao tác điều khiển.
3. Không nối 12 V vào chân logic RPWM/LPWM/EN của BTS7960.
4. Kiểm tra cực pin, cầu chì 15 A, buck 12 V/5 V/3,3 V trước khi cấp nguồn.
5. Lần đầu chỉ cấp 12 V khi bánh đã kê cao và đã kiểm tra dấu encoder bằng quay tay.
6. Không để tay gần bánh khi đang cấp 12 V, kể cả khi đã gửi `STOP`.

---

## 1. Nạp firmware

```bash
pio run -d firmware
pio run -d firmware -t upload --upload-port COMx
```

- Nạp qua ROM bootloader USART1: BOOT0=1, BOOT1/PB2=0; TX USB-TTL → PA10, RX → PA9, GND chung.
- **Ngắt nguồn 12 V và rút dây LPWM M2 (PA9) / RPWM M4 (PA10) trước khi nạp UART.**
- Sau khi nạp: BOOT0=0, reset.
- Kiểm tra build: `pio run -d firmware` phải SUCCESS; kỳ vọng RAM ~2100 byte, Flash ~30060 byte (có thể lệch vài chục byte).

Nếu dùng ST-Link:

```bash
pio run -e bluepill_f103c8 -t upload
```

---

## 2. Kết nối host

```bash
cd host
python3 main.py --port COM9
```

- USART2 PA2 (TX STM32) → RX USB-UART; PA3 (RX STM32) ← TX USB-UART; GND chung.
- Baud 230400 8N1, logic 3,3 V.
- Mở tab **NHẬT KÝ**, xác nhận telemetry 25 Hz và `age_s` nhỏ.
- Nếu không thấy telemetry: kiểm tra TX/RX có đảo đúng, cổng COM, quyền `dialout` trên Linux.

Chạy không phần cứng để làm quen:

```bash
python3 main.py --sim
python3 main.py --sim --pos-suite
```

---

## 3. Kiểm tra dấu encoder và motor

### 3.1. Quay tay — chưa cấp 12 V

Với từng bánh, quay tay theo chiều **tiến** và xem RPM trên GUI/telemetry:

- RPM dương → dấu encoder đúng.
- RPM âm → cần đảo encoder bánh đó.

Ghi kết quả thực tế:

| Bánh | RPM quay tay | Kết luận |
|---|---:|---|
| FL | CHƯA ĐO | |
| FR | CHƯA ĐO | |
| RL | CHƯA ĐO | |
| RR | CHƯA ĐO | |

Bit mask: FL=`0x1`, FR=`0x2`, RL=`0x4`, RR=`0x8`. Hiện repo đang đặt `ENCODER_INVERT_MASK = 0x0F`, `MOTOR_INVERT_MASK = 0x00` dựa trên lần chạy thật 08/12. **Phải xác nhận lại bằng bảng trên.**

### 3.2. Kiểm tra tự động bằng GUI/CLI

Bánh kê cao, kết nối robot, chạy:

```bash
python3 main.py --port COM9 --sign-check 1
python3 main.py --port COM9 --sign-check-all
```

GUI: tab **RPM trực tiếp** → card **KIỂM TRA DẤU** → chọn bánh → chạy. Duty dương `+0,15` trong 3 s được quy ước là lệnh tiến.

Trả lời câu hỏi “bánh có quay cùng chiều lệnh không?”:

- **Có** + RPM cùng dấu → OK.
- **Có** + RPM ngược dấu → đảo ENCODER.
- **Không** + RPM ngược dấu lệnh → đảo MOTOR.
- **Không** + RPM cùng dấu lệnh → đảo cả hai.

Phần mềm chỉ **đề xuất** mask; không tự sửa `firmware/include/board.h`. Ghi lại đề xuất, sửa mask, nạp lại firmware, rồi chạy lại đến khi cả 4 bánh OK.

### 3.3. Kiểm tra chiều motor — có 12 V, bánh kê

Gửi PWM thủ công duty `+0,15` cho từng bánh:

```
M,1,0.15
M,2,0.15
M,3,0.15
M,4,0.15
STOP
```

Bánh phải quay **tiến**. Nếu quay lùi, đảo bit motor bánh đó trong `MOTOR_INVERT_MASK`, nạp lại, rồi lặp lại mục 3.1 vì thay đổi motor có thể làm dấu encoder đổi.

---

## 4. Đo dead-zone

Bánh kê cao, từng bánh một:

1. Gửi `M,<i>,0.04`, đợi 0,5 s.
2. Nếu chưa quay, tăng 0,01 cho đến khi quay đều.
3. Ghi `D_fwd`; làm lại với duty âm để lấy `D_rev`.
4. Chọn `D = max(D_fwd, D_rev)` nếu lệch nhiều, hoặc trung bình nếu gần nhau.
5. Gửi online `D,<i>,<D>` hoặc sửa `DEADZONE_DEFAULT` trong `robot_config.h`.

Bảng ghi:

| Bánh | D_fwd | D_rev | D dùng |
|---|---:|---:|---:|
| FL | CHƯA ĐO | CHƯA ĐO | |
| FR | CHƯA ĐO | CHƯA ĐO | |
| RL | CHƯA ĐO | CHƯA ĐO | |
| RR | CHƯA ĐO | CHƯA ĐO | |

---

## 5. Đo đáp ứng tốc độ và PID

### 5.1. Lưu ý ramp 600 RPM/s

Firmware GĐ4 có ramp đồng bộ `SYNC_RAMP_RPM_PER_S = 600`. Khi gửi bậc 100 RPM, setpoint mất khoảng `100/600 = 0,167 s` mới tới đích; bậc 300 RPM mất 0,5 s. Vì vậy:

- Đo đáp ứng **có ramp** giống điều kiện chạy thật.
- Nếu cần nhận dạng PID thuần (không ramp), tạm thời tăng `SYNC_RAMP_RPM_PER_S` trong `robot_config.h`, nạp lại, đo, rồi trả về 600.
- Không đánh giá overshoot của PID chỉ dựa vào rise time khi ramp còn active.

### 5.2. Chạy bậc thang

GUI tab **XUNG**: chọn bánh, biên độ 100/200/300 RPM, độ rộng 800 ms, 1 xung. Hoặc CLI/GUI tab RPM trực tiếp.

Ghi lại:

| Đặt (RPM) | rise 90% (s) | overshoot (%) | settling (s) | sai số xác lập (RPM) |
|---:|---:|---:|---:|---:|
| 100 | CHƯA ĐO | | | |
| 200 | CHƯA ĐO | | | |
| 300 | CHƯA ĐO | | | |

Mục tiêu gợi ý: rise < 0,3 s, overshoot < 10%, sai số xác lập < 2% (có thể nới tùy tải).

### 5.3. Chỉnh PID

1. Đặt `Ki = 0`, `Kd = 0`, tăng `Kp` từ 0,002 đến khi đáp ứng nhanh nhưng overshoot < 10%.
2. Thêm `Ki` từ 0,005–0,02 để khử sai số xác lập.
3. Thêm `Kd` rất nhỏ (0,0001–0,0003) nếu còn dao động; giảm nếu RPM giật do nhiễu encoder.
4. Ghi gain cuối cùng vào `robot_config.h` hoặc hồ sơ GUI.

---

## 6. Hiệu chuẩn odometry

1. Đặt `--wheel-radius 0.04` ban đầu.
2. Đánh dấu điểm xuất phát, chạy thẳng chậm 2 m trên sàn phẳng.
3. Đọc quãng đường odometry `D_odom`.
4. Đo thực tế `D_actual`.
5. Tính `R_eff = 0.04 × D_actual / D_odom`, truyền `--wheel-radius R_eff`.
6. Kiểm tra đi ngang và xoay 360°; nếu ngược chiều, dùng `--invert-vy` / `--invert-omega` (host gửi `R,...`, không cần sửa firmware).
7. Đo wheelbase/track thực tế nếu sai số xoay lớn; truyền `--wheelbase`, `--track`.

Bảng ghi:

| Bài | Quãng đường thực (m) | Odometry (m) | Sai số (%) |
|---|---:|---:|---:|
| thẳng 2 m | | | |
| ngang 1 m | | | |
| xoay 360° | | | |

---

## 7. Thử vòng vị trí và đồng bộ thời gian

### 7.1. Một mục tiêu

GUI tab **VỊ TRÍ**: nhập `x_d`, `y_d`, `θ_d`, bấm **Đi tới**. Hoặc:

```bash
python3 main.py --port COM9 --pos-goal 0.5 0.3 90
```

Mặc định `pos_sync=True`, profile `trapezoid`. Muốn so sánh với chế độ cũ:

```bash
python3 main.py --port COM9 --pos-goal 0.5 0.3 90 --pos-unsync
python3 main.py --port COM9 --pos-goal 0.5 0.3 90 --pos-sync-profile linear
```

### 7.2. So sánh cũ/đồng bộ

Chạy cùng điểm `(0;0;0) → (0,5; 0,3; 90°)` hai lần, ghi:

| Chế độ | `dt_sync` (s) | sai số cuối (m) | sai số góc (°) | thời gian (s) |
|---|---:|---:|---:|---:|
| Cũ (`--pos-unsync`) | CHƯA ĐO | | | |
| Đồng bộ (mặc định) | CHƯA ĐO | | | |

Kỳ vọng mô phỏng: `dt_sync` từ 0,4115 s về 0; sai số cuối không tăng.

### 7.3. Hình vuông/đường tròn

```bash
python3 main.py --port COM9 --pos-shape square
python3 main.py --port COM9 --pos-shape circle
```

Hoặc nút trên GUI. Luôn có người sẵn sàng nhấn `Space`/`STOP` và cắt 12 V.

### 7.4. CSV

Mỗi lần kết thúc, host ghi CSV 22 cột, gồm `t_x,t_y,t_theta,dt_sync`. Dùng `--pos-csv-dir` để chọn thư mục. So sánh `dt_sync` và sai số trong CSV, không chỉ nhìn hình.

---

## 8. Thử fault và dừng an toàn

1. **Mất telemetry/lệnh**: rút USB-UART khi robot đang chạy chậm. Sau 500 ms firmware phải dừng PWM. Ghi thời gian quan sát.
2. **Runaway do ngược dấu**: chỉ thử khi bánh kê cao. Cố ý để sai dấu encoder/motor, gửi RPM thấp, xác nhận `F,2,<mask>` xuất hiện sau khoảng 1 s và PWM = 0.
3. **Coastdown**: sau khi target = 0, bánh còn quay. Xác nhận không báo runaway trong 800 ms đầu; chỉ báo nếu vẫn > 80 RPM sau 800 ms + 1000 ms xác nhận.
4. **FRST**: gửi `STOP`, đợi bánh đứng yên, gửi `FRST`. Phải nhận `F,0,0`. Nếu nhận `FRST,ERR,UNSAFE`, kiểm tra setpoint/manual/RPM còn khác 0.
5. **STOP**: nhấn `Space` hoặc gửi `STOP`. Xác nhận PWM = 0, `DRV_EN` thấp, GUI hiện “ĐÃ DỪNG”.

Bảng ghi:

| Bài | Hiện tượng | Thời gian phản ứng | Kết luận |
|---|---|---:|---|
| rút UART | | | |
| runaway | | | |
| coastdown | | | |
| FRST | | | |
| STOP | | | |

---

## 9. Ghi số liệu và xuất báo cáo

1. Lưu CSV telemetry/position vào một thư mục riêng, ví dụ `report/data/robot_20261208/`.
2. Ghi ngày, thời tiết/sàn, điện áp pin, tải, gain PID, mask, dead-zone.
3. Chụp ảnh/ghi hình bài chạy nếu được.
4. Cập nhật `report/SO_LIEU.md` mục 7 bằng số đo thật; không xóa dòng **CHƯA ĐO** nếu chưa đo.
5. Tạo ZIP mã nguồn:

```bash
zip -r code_baocao.zip firmware host docs report README.md Makefile \
  -x "*/__pycache__/*" "*/.pytest_cache/*" "*/.ruff_cache/*" "firmware/.pio/*"
```

6. Quét secret trước khi nộp:

```bash
grep -RInE "password|passwd|secret|api[_-]?key|token|BEGIN .*PRIVATE KEY" \
  --exclude-dir=.git --exclude-dir=.pio --exclude-dir=__pycache__ .
```

---

## 10. Tiêu chí nghiệm thu

- [ ] Cả 4 bánh quay đúng chiều tiến khi duty dương.
- [ ] Cả 4 encoder tăng RPM dương khi quay tay chiều tiến.
- [ ] Không còn `FAULT_RUNAWAY` khi chạy tiến/lùi/ngang/xoay bình thường.
- [ ] Dead-zone và PID đã đo, gain lưu trong repo/hồ sơ.
- [ ] Đi thẳng 2 m sai số < 5%; xoay 360° sai số < 5° (mục tiêu tham khảo).
- [ ] `--pos-goal` tới đích với sai số < 2 cm, góc < 3° trên sàn phẳng.
- [ ] `dt_sync` trong CSV = 0 khi đồng bộ; `> 0` khi `--pos-unsync`.
- [ ] Rút UART/STOP → PWM = 0 trong < 1 s.
- [ ] `FRST` chỉ thành công khi bánh đứng yên và không còn setpoint.
- [ ] Không có secret trong ZIP nộp bài.

---

## 11. Xử lý sự cố nhanh

| Hiện tượng | Kiểm tra |
|---|---|
| Không có telemetry | TX/RX đảo, cổng COM, baud 230400, GND chung, quyền `dialout` |
| Bánh quay ngược | `MOTOR_INVERT_MASK`, dấu duty, đấu dây motor |
| RPM âm khi tiến | `ENCODER_INVERT_MASK`, đấu dây A/B, cầu chia áp |
| RPM giật ở 300 RPM | Dây encoder xoắn đôi, xa dây động cơ, cầu chia áp, filter TIM2/TIM4 |
| `FAULT_RUNAWAY` khi vừa dừng | Chờ hết coastdown 800 ms; kiểm tra bánh còn quay > 80 RPM |
| `FRST,ERR,UNSAFE` | Setpoint/manual còn khác 0, bánh chưa đứng yên, encoder signal-fault |
| Vị trí lệch dần | `R_eff`, wheelbase/track, trượt bánh, pin yếu |
| Đồng bộ không có tác dụng | Thiếu `pos_sync=True` hoặc đang truyền `--pos-unsync`; kiểm tra cột `dt_sync` |
