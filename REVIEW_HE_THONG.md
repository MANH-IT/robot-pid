# REVIEW HỆ THỐNG – Robot-PID

- **Ngày review:** 2026-12-02
- **Phạm vi:** firmware STM32 (`firmware/`), host Python (`host/`), tài liệu (`README.md`, `docs/`, `firmware/README.md`, `BAO_CAO_CODE.md`), kiểm thử (`host/tests/`).
- **Baseline git:** nhánh `main`, commit `29b09da` + thay đổi chưa commit trong working tree.
- **Kênh điều khiển thực tế:** USB-TTL (Windows COM9) → USART2 STM32, 230400 baud. ESP8266/WiFi/TCP **không** phải kênh chính.
- **Nạp firmware thực tế:** ROM UART bootloader USART1 (PA9/PA10), 115200 baud, cùng mạch USB-TTL. ST-Link chỉ là dự phòng.
- **Lưu ý bắt buộc:** `MOTOR_INVERT_MASK` và `ENCODER_INVERT_MASK` đang là `0x0` và **chưa được xác định trên robot thật** → review này **không đổi** hai cờ này (`firmware/include/board.h:29-30`).
- **Nguyên tắc:** mọi kết luận có `file:line`; nếu không có trong code ghi rõ **KHÔNG CÓ TRONG CODE**; không suy đoán.

---

## 0. Kết quả BƯỚC 1 (build / test / mô phỏng)

| Hạng mục | Lệnh | Kết quả |
|---|---|---|
| Build firmware | `pio run -d firmware` | **SUCCESS**, RAM `2052/20480` (10.0%), Flash `28556/65536` (43.6%) |
| Unit test host | `cd host && python3 -m pytest -q` | **341 passed** (sau khi thêm 1 test P0; trước là 340) |
| Suite vị trí | `python3 -u main.py --sim --monitor --pos-suite` | **5/5 REACHED** (xem dưới) |
| Đo lại suite | sau khi sửa P0 | goal(1,0,0°): 0.007 m / 0.3° / 3.14 s; goal(1,1,0°): 0.007 m / 0.4° / 3.14 s; goal(0,0,90°): 0.008 m / 0.7° / 4.23 s (**góc thực tế ~116° – xem P1-1**); square: 0.008 m / 0.3° / 8.76 s; circle: 0.008 m / 0.2° / 17.23 s, RMS 0.129 m |

> Trước khi sửa P0, lệnh `--sim --pos-suite` **treo im lặng**: không kịch bản nào bắt đầu, `pose` đứng yên, `pos=IDLE` vô hạn.

### 0.1. Cập nhật sau review (2026-12-03)

| Hạng mục | Kết quả |
|---|---|
| Build firmware | **SUCCESS**, RAM `2080/20480` (10.2%), Flash `29276/65536` (44.7%) |
| Unit test host | **390 passed** (`pytest`), `ruff` sạch |
| Suite vị trí | **6/6 REACHED** (3 goal, square, circle, goal cuối) |

Đã xử lý trong firmware:
- Manual mode vẫn giám sát encoder-feedback: duty ≥ `0.15` mà RPM≈0 trong 1 s → `FAULT_ENCODER_FEEDBACK` (`control.c`).
- Boot thường gọi `arm_post_reset()`, không cho chạy trước khi có bằng chứng encoder (`control.c`).
- TX UART non-blocking bằng ring buffer, `protocol_tx_pump()` tối đa 8 byte/vòng 10 ms; telemetry/fault không chặn `control_step()` (`protocol.c`, `main.c`).
- Tràn RX/line được đếm và báo `O,<rx_dropped>,<line_overflow>` tối đa 1 lần/giây (`protocol.c`); host parse và đưa vào snapshot (`protocol.py`, `link.py`).
- PID chặn NaN/Inf ở init/gain/deadzone/update (`pid.c`); harness test PID thật thay vì stub (`pid_main.c`).
- Comment telemetry/TX cập nhật; `UART_TX_BYTE_TIMEOUT_MS` không còn dùng trong `protocol.c`.

Đã xử lý trong host:
- CSV vị trí ghi async ngoài `_lock`, snapshot dữ liệu tại lúc finish, giới hạn 20 000 mẫu (`position.py`, `link.py`, `tcp_link.py`).
- `_pending_lines` giới hạn 64 dòng (`link.py`); STOP serial không block GUI (`serial_link.py`).
- `RobotConfig` validate số dương/hữu hạn và `__repr__` không lộ token (`config.py`).
- Thêm kiểm tra dấu qua CLI `--sign-check` và card GUI **KIỂM TRA DẤU** (`sign_check.py`, `main.py`, `gui.py`).
- Comment giải thích đảo dấu trong `SimulatedLink` (`sim_link.py`).
- Chặn NaN/Inf ở lệnh V/R/M/P/D, mục tiêu vị trí (goal/line/square/circle), đặt pose HOME, cập nhật odometry và `PositionController.update()`; GUI từ chối duty/PID/dead-zone không hữu hạn (`link.py`, `odometry.py`, `position.py`, `gui.py`).
- `--sim` nâng `telemetry_timeout_s` tối thiểu 2 s để stall lập lịch của host/WSL không làm suite mô phỏng abort oan; kênh thật vẫn dùng 0,5 s (`main.py`).

Vẫn cần làm trên robot thật: xác định `MOTOR_INVERT_MASK`/`ENCODER_INVERT_MASK`, đo dead-zone/PID/`Reff`, và bổ sung ngắt nguồn 12 V độc lập (chưa có E-STOP vật lý).

---

## 1. Quy ước mức độ

- **P0** – Chặn vận hành an toàn / workflow cốt lõi hỏng / crash / mất dữ liệu. **Đã sửa ngay** nếu tìm thấy.
- **P1** – Lỗi chức năng nghiêm trọng hoặc sai lệch tài liệu nguy hiểm; **đề xuất**, chưa sửa.
- **P2** – Rủi ro trung bình, cần xử lý trước khi chạy thật lâu dài.
- **P3** – Vệ sinh code/tài liệu, không chặn chạy thử.

---

## 2. P0 – ĐÃ SỬA

### P0-1. Latch STOP mới trong `link.stop()` làm `--pos-suite` / `--pos-goal` không bao giờ chạy

**Hiện tượng:** `python3 -u main.py --sim --pos-suite` chạy mãi, in telemetry nhưng `pos=IDLE`, không có dòng `[VỊ TRÍ] Bắt đầu`. Log xác nhận pose đứng yên và mọi lần `start_position_goal()` trả `False`.

**Nguyên nhân gốc:**
- Thay đổi chưa commit thêm latch vào `stop()`: `host/robot_host/link.py:131-144` (đặc biệt `self._motion_latch_active = True` tại `link.py:140`).
- `run_monitor()` gọi `link.stop()` ngay đầu: `host/main.py:141-143`.
- `start_position_goal()` từ chối khi latch bật: `host/robot_host/link.py:183-188`.
- Chế độ monitor không có thao tác nào mở latch (GUI mở latch nhờ lệnh chuyển động khác 0, monitor thì không): `host/robot_host/link.py:350-358`.
→ Mọi kịch bản vị trí bị chặn vĩnh viễn, không có cảnh báo.

**Sửa (before → after):**
- `host/robot_host/link.py`: thêm `release_motion_latch()` – chỉ mở latch khi telemetry còn tươi, chuyển trạng thái `RESUMED`.
  - Trước: không có API mở latch cho monitor.
  - Sau: `link.py:146-156`.
- `host/main.py`: gọi `link.release_motion_latch()` **trước mỗi lần thử bắt đầu** kịch bản, để retry được khi telemetry thật chưa tới (không chỉ một lần lúc khởi động):
  - suite: `main.py:161-166`
  - goal/shape đơn: `main.py:171-174`
- `host/tests/test_position.py`: thêm test hồi quy `test_release_motion_latch_allows_position_suite_after_stop` (`test_position.py:363-372`).

**Kiểm chứng:** pytest `341 passed`; `--sim --pos-suite` in đủ 5 dòng `REACHED` và `Đã chạy xong tất cả kịch bản.`

**Rủi ro còn lại:** `release_motion_latch()` là API công khai mở latch; hiện chỉ dùng ở monitor. GUI **không** dùng (xem P1-2).

---

## 3. P1 – ĐỀ XUẤT (chưa sửa)

### P1-1. Góc đích nhập bằng **độ** nhưng controller dùng **radian** (không quy đổi)

- GUI ghi nhãn `θ_d (°)`: `host/robot_host/gui.py:1772`; đọc và truyền nguyên giá trị: `gui.py:1856-1859`.
- CLI metavar `THETA_DEG`: `host/main.py:68`; suite truyền `90.0`: `main.py:135`; truyền nguyên vào link: `main.py:174-179`.
- `link.start_position_goal` chuyển tiếp nguyên: `host/robot_host/link.py:183-189`.
- `begin_goal` bọc `wrap_angle(theta)` coi là radian: `host/robot_host/position.py:285-294`; `wrap_angle` chuẩn hoá `(-π, π]`: `position.py:44-50`.
- README khẳng định nhập theo độ: `README.md:107`.

**Bằng chứng thực đo:** kịch bản `(0, 0, 90°)` kết thúc ở heading **116.0°** (log `pose=(0.007, 0.002, 116.0deg)`); `wrap_angle(90.0)` = 2.035 rad ≈ **116.6°**. Chỉ số `final_angle=0.7°` trong báo cáo là sai số so với **tham chiếu sai**, nên trông như thành công.

**Đề xuất:** quy đổi `math.radians(theta)` ngay tại biên nhập (GUI + CLI + suite), hoặc đổi nhãn/metavar sang radian. Cần test cho `θ=90°` ra đúng 90°.

> Trong lúc chưa sửa: nếu muốn đặt 90°, phải truyền `1.5708` (radian) dù nhãn ghi độ.

### P1-2. Tab VỊ TRÍ trên GUI bị chặn sau khi kết nối cho tới khi có lệnh chuyển động khác 0

- Latch khởi tạo bật: `host/robot_host/link.py:40-42`.
- `start_position_goal` từ chối khi latch bật: `link.py:183-188`.
- GUI không gọi `release_motion_latch()` (chỉ `main.py:143` dùng, và chỉ trong monitor): kiểm chứng `grep -rn release_motion_latch host/` → chỉ `main.py`, `link.py`, test.
- Nút "Đi tới": `gui.py:1852-1864` gọi trực tiếp `start_position_goal`; nếu latch bật sẽ báo "không bắt được mục tiêu".

**Đề xuất:** coi việc bấm "Đi tới" là hành động operator hợp lệ và mở latch (hoặc gọi `release_motion_latch()` trước khi bắt đầu) – có test GUI.

### P1-3. Bản đồ chân PWM trong tài liệu **sai** và cảnh báo nạp firmware nêu nhầm chân

Bản đồ thật (`firmware/include/board.h:64-86`, áp dụng `firmware/src/main.c:325-340`):

| Bánh | RPWM | LPWM |
|---|---|---|
| M1 (FL) | PA6 (TIM3_CH1) | PA7 (TIM3_CH2) |
| M2 (FR) | PA8 (TIM1_CH1) | PA9 (TIM1_CH2) |
| M3 (RL) | PB0 (TIM3_CH3) | PB1 (TIM3_CH4) |
| M4 (RR) | PA10 (TIM1_CH3) | PA11 (TIM1_CH4) |

Tài liệu sai:
- `docs/pinout.md:159-160`: `RPWM PA8/PA9/PA10/PA11 (TIM1_CH1–CH4)`, `LPWM PA6/PA7/PB0/PB1 (TIM3_CH1–CH4)`.
- Bảng theo bánh sai: `docs/pinout.md:167-170`, `:279-286`.
- `docs/architecture.md:111-112` cùng bản đồ sai.
- `BAO_CAO_CODE.md:53-60` (và `:117`): PA9=RPWM M2, PA10=RPWM M3, … trái với `board.h`.
- **Cảnh báo nạp:** `README.md:170` nói "rút dây RPWM2/RPWM3; PA9/PA10 dùng chung RPWM2/RPWM3". Thực tế **PA9 = LPWM M2, PA10 = RPWM M4** (`board.h:79-86`; chính xác ở `firmware/platformio.ini:22`).

**Rủi ro:** khi nạp qua USART1, người dùng rút nhầm dây; khi đấu driver có thể nối nhầm RPWM/LPWM. Đề xuất sửa tài liệu theo `board.h`.

### P1-4. IWDG được feed vô điều kiện, không chứng minh vòng điều khiển còn sống

- Feed watchdog mỗi vòng lặp, **trước** khi kiểm tra nhánh 10 ms: `firmware/src/main.c:63-67` (`HAL_IWDG_Refresh(&hiwdg)` tại `main.c:64`).
- Nếu `HAL_GetTick()` đứng (SysTick lỗi) thì nhánh điều khiển không chạy nhưng watchdog vẫn được feed → PWM giữ giá trị cuối, không reset.
- IWDG ~1 s: `firmware/src/main.c:305-314`.

**Đề xuất:** chỉ feed IWDG sau khi `control_step()` thực sự chạy (hoặc kiểm tra `now` tiến triển), để watchdog phản ánh liveness của vòng điều khiển.

### P1-5. Không có cắt nguồn; `DRV_EN` bật cao lúc boot và không hạ khi STOP/fault

- `DRV_EN` được set HIGH lúc khởi tạo và là lần ghi duy nhất: `firmware/src/main.c:51`, `main.c:260-264`.
- STOP/fault chỉ đưa duty về 0 (coast), không hạ `DRV_EN`, không cắt 12 V: `firmware/src/motor.c:163-177`, `firmware/src/control.c:134-145`.
- Trạng thái an toàn lúc reset phụ thuộc phần cứng, tài liệu đã cảnh báo: `firmware/README.md:150`.
- Không có E-STOP vật lý; PC0 reserved: `firmware/include/board.h:99-105`.

**Đề xuất:** giữ nguyên hành vi phần mềm, nhưng checklist chạy thử phải yêu cầu công tắc nguồn 12 V độc lập; cân nhắc hạ `DRV_EN` khi latch.

### P1-6. Thông tin nhạy cảm tồn tại cục bộ (không bị git track)

- `esp8266/src/secrets.h` tồn tại và chứa `WIFI_SSID`/`WIFI_PASSWORD` thật (không in giá trị). File **không** tracked, đã ignore: `.gitignore:9`; bản mẫu chỉ có placeholder: `esp8266/src/secrets.example.h`.
- Audit cục bộ báo token lộ trong build artifacts: `docs/audit/ROBOT_CONTROL_TOKEN_FORENSIC_AUDIT.md:9-13` (artifacts không tracked, ignore tại `.gitignore:8`).
- Đường dẫn cá nhân trong `.venv/pyvenv.cfg:1` (không tracked, ignore `.gitignore:3`).

**Đề xuất:** tuyệt đối không `git add -f` các file trên; nên rotate token/WiFi nếu từng chia sẻ máy. Không sửa `esp8266/` theo yêu cầu.

---

## 4. P2 – ĐỀ XUẤT

**An toàn / firmware**
- P2 – Giám sát encoder-feedback **bị tắt ở manual mode** (xoá bộ đếm rồi `return`): `firmware/src/control.c:230-236`. Manual chỉ còn bắt được runaway ngược dấu.
- P2 – `signal_fault` chỉ bắt lỗi "có cạnh nhưng thiếu mức A/B", không bắt encoder chết hoàn toàn (không có cạnh); trường hợp chết được bắt gián tiếp qua "có lệnh nhưng RPM≈0": `firmware/src/encoder.c:143-155`, `control.c:247-251`.
- P2 – `post_reset_arming` khởi tạo 0 sau boot thường → lệnh đầu có thể chạy trước khi có bằng chứng encoder: `firmware/src/control.c:39-49`, `:188-189`.
- P2 – `FRST` trên robot đang đứng yên trả `UNSAFE` (đòi quay đủ 4 bánh trong 2 s): `control.c:431-461`. Đúng thiết kế nhưng cần hướng dẫn rõ.
- P2 – Không giới hạn dòng; `MOTOR_DUTY_LIMIT=1.0` chỉ kẹp duty: `firmware/include/robot_config.h:69`.
- P2 – `motor_brake_all()` (RPWM/LPWM=100%) không được gọi ở đâu: `firmware/src/motor.c:179-190`.

**Truyền thông**
- P2 – Không có CRC/checksum; nhiễu lật bit trong số vẫn được chấp nhận: `firmware/src/protocol.c:49-100` (KHÔNG CÓ CRC trong `protocol.c`/`protocol.h`).
- P2 – RX ring đầy thì **bỏ byte im lặng**; line buffer tràn thì bỏ cả dòng: `firmware/src/protocol.c:255-262`, `:279-298`.
- P2 – TX blocking tới ~128 ms mỗi lần (1 ms/byte), chạy trước `control_step()` nên có thể trễ điều khiển: `firmware/src/protocol.c:107-127`, `:355-384`; `firmware/src/main.c:63-75`.
- P2 – `parse_telemetry` chỉ bắt `ValueError`; trường số khổng lồ gây `OverflowError` làm rơi reader/reconnect: `host/robot_host/protocol.py:111-115`.
- P2 – Telemetry 40 ms = 25 Hz, nhưng nhiều nhãn ghi 50 Hz: `firmware/src/protocol.h:9`, `host/robot_host/protocol.py:12`, `host/robot_host/gui.py:1830`, `gui.py:2137`.

**Host / concurrency**
- P2 – `cancel_position()` ghi "gửi STOP" nhưng chỉ đặt `_pending_stop`, không gửi ngay: `host/robot_host/link.py:228-235` (so với `stop()` `link.py:131-144`).
- P2 – `reset_odometry()` không abort vòng vị trí / không xoá `_position_last_t_ms`: `link.py:277-279`.
- P2 – `_reset_fault()` không chặn phím đang giữ (khác `_software_stop`), key-repeat có thể phát lệnh chuyển động ngay sau reset: `host/robot_host/gui.py:2341-2346` vs `gui.py:2333-2339`.
- P2 – Ghi CSV nằm trong `link._lock` (giữ lock khi I/O đĩa): `link.py:365-372`; `host/robot_host/position.py:345-366`, `:546-560`.
- P2 – `_send_stop_now` serial blocking dưới `_serial_lock` (write+flush, timeout 0.2 s), gọi đồng bộ từ GUI: `host/robot_host/serial_link.py:30-42`, `:58`.
- P2 – `_pending_lines` không giới hạn; khi telemetry cũ, lệnh tuning không được rút nên có thể phình: `host/robot_host/link.py:52`, `:269-275`, `:399-408`.
- P2 – `PositionController.samples` tăng suốt một lần chạy: `host/robot_host/position.py:257`.
- P2 – `RobotConfig` cho phép hình học 0/âm nếu khởi tạo trực tiếp (CLI đã chặn) → chia 0 trong IK/FK: `host/robot_host/config.py:60-63`; `host/robot_host/kinematics.py:55-61`, `:84-90`.

---

## 5. P3 – ĐỀ XUẤT

- P3 – Comment "Timeout 10 ms mỗi byte" vs hằng `UART_TX_BYTE_TIMEOUT_MS 1u`: `firmware/src/protocol.c:106` vs `firmware/include/robot_config.h:32`.
- P3 – `firmware/README.md:87` ghi `ROBOT_TELEMETRY_PERIOD_MS 20u`; thực tế `40u` (`firmware/include/robot_config.h:30`).
- P3 – `board.h:10` ghi RPWM=TIM1_CH1..4 / LPWM=TIM3_CH1..4, nhưng thực tế trộn TIM1/TIM3 theo bánh: `firmware/include/board.h:64-86`.
- P3 – `firmware/README.md:150` nói R_EN/L_EN không do firmware điều khiển, nhưng firmware có và điều khiển `DRV_EN` PA5: `firmware/src/main.c:51`, `:260-264`.
- P3 – `docs/esp8266.md:151` ghi telemetry ~50 lần/giây (thực tế 25 Hz).
- P3 – Quick-start Windows ưu tiên TCP: `README.md:61-65`; mặc định host là serial: `host/robot_host/config.py:35`. `COM9` là **KHÔNG CÓ TRONG CODE** (người dùng truyền qua `--port`).
- P3 – Sơ đồ kiến trúc xếp WiFi trước: `docs/architecture.md:13`.
- P3 – `docs/pinout.md:236` nhắc macro `ENCx_INVERT` **KHÔNG CÓ TRONG CODE**; thật là `ENCODER_INVERT_MASK` (`board.h:30`).
- P3 – `BAO_CAO_CODE.md:468` nói script token "chưa được git track", nhưng `esp8266/check_control_token.py` đã tracked (`git ls-files`).
- P3 – Đường dẫn tuyệt đối `D:\Robot-PID`: `README.md:62`, `docs/audit/ROBOT_CONTROL_TOKEN_FORENSIC_AUDIT.md:4`.
- P3 – File rác không track, không ignore: `host/BluePill`, `host/python`, `host/sock.close()` (0 byte); `code_baocao.zip`; `.kilo/`.
- P3 – **ĐÃ XỬ LÝ** Host thiếu guard hữu hạn (NaN/Inf) ở lệnh và odometry: `host/robot_host/link.py`, `odometry.py`, `position.py`, `gui.py`.
- P3 – Firmware PID chặn `dt<=0` nhưng không chặn NaN: `firmware/src/pid.c:81-83`, `:92`; `control.c:381`.
- P3 – Quy ước đảo dấu trong `SimulatedLink` không có comment giải thích: `host/robot_host/sim_link.py:51-54` (được test chấp nhận ở `host/tests/test_simulation_map.py:90-132`).
- P3 – `counts_per_rev`/`counts_per_meter` của host không được dùng (odometry dùng RPM từ telemetry): `host/robot_host/config.py:28`, `:105-106`.

---

## 6. Đối chiếu 9 phạm vi bắt buộc

| # | Phạm vi | Kết quả chính |
|---|---|---|
| 1 | An toàn | STOP/latch/PWM=0 đúng (`control.c:134-145`, `motor.c:163-177`); boot phụ thuộc phần cứng (P1-5); IWDG feed vô điều kiện (P1-4); encoder-fault tắt ở manual (P2); không E-STOP (P2) |
| 2 | Dấu & đơn vị | IK/FK khớp, odometry đúng dt (verified); **góc độ→radian thiếu quy đổi (P1-1)**; sim đảo dấu có chủ đích nhưng thiếu comment (P3) |
| 3 | Thời gian & truyền thông | 10 ms / 40 ms; baud error −0.08% @64 MHz, +0.16% @72 MHz; không CRC (P2); buffer có giới hạn; TX blocking (P2) |
| 4 | Tràn/NaN/dt/parse | firmware và host đều chặn NaN/Inf; `OverflowError` telemetry đã xử lý (P2) |
| 5 | Đồng thời host | Không có lock cycle; không gọi Tk từ thread khác (verified); STOP chậm ở `cancel_position` (P2); CSV dưới lock (P2) |
| 6 | Đồng bộ cấu hình | Hình học/CPR/RPM/baud khớp host↔firmware; nhãn 50 Hz sai (P2/P3); `counts_per_rev` host không dùng (P3) |
| 7 | Chất lượng test | 341 pass; harness stub PID/encoder nên **không test PID thật** (P2); thiếu test timeout/IWDG thật, overflow, NaN (P3) |
| 8 | Tài liệu cũ | Bản đồ PWM sai ở pinout/architecture/BAO_CAO; cảnh báo nạp sai chân (P1-3); telemetry 20/50 Hz (P2/P3); ESP/WiFi vẫn được đặt trước ở vài chỗ (P3) |
| 9 | Bảo mật | Không có secret nào bị git track; secrets thật nằm ở file ignored (P1-6); đường dẫn cá nhân trong .venv ignored; docs lộ path `D:\Robot-PID` (P3) |

---

## 7. CHECKLIST CHẠY THỬ

> Mục tiêu: chạy thử lần đầu an toàn trên robot thật, **không đổi** `MOTOR_INVERT_MASK` / `ENCODER_INVERT_MASK` cho tới khi xác định bằng đo.

### 7.1. Trước khi cấp nguồn
- [ ] Robot kê bánh lên giá (bánh quay không tải), khu vực trống quanh bánh.
- [ ] Có **công tắc/ngắt nguồn 12 V** độc lập, tay luôn với tới (phần mềm không cắt nguồn: `firmware/README.md:150`; không E-STOP: `board.h:99-105`).
- [ ] USB-TTL 3.3 V: TX→PA10, RX→PA9 khi nạp; sau nạp BOOT0=0, reset.
- [ ] Kiểm tra 4 driver BTS7960: VCC 5 V, R_EN/L_EN active; `DRV_EN` (PA5) được firmware kéo cao (`main.c:51`).
- [ ] Xác nhận đấu RPWM/LPWM **theo code**, không theo `docs/pinout.md` (P1-3): M1 PA6/PA7, M2 PA8/PA9, M3 PB0/PB1, M4 PA10/PA11.

### 7.2. Build & nạp
- [ ] `pio run -d firmware` → SUCCESS (RAM 10.0%, Flash 43.6%).
- [ ] Nạp: `pio run -d firmware -t upload --upload-port COM9` (env mặc định `bluepill_uart`, 115200: `firmware/platformio.ini:30-33`).
- [ ] **Ngắt 12 V động cơ và rút dây khỏi PA9/PA10 trước khi nạp** (PA9=LPWM M2, PA10=RPWM M4 — `platformio.ini:20-22`, không phải "RPWM2/RPWM3" như `README.md:170`).
- [ ] Sau nạp: BOOT0=0, reset; LED PC13 nhấp nháy (`board.h:110-111`).

### 7.3. Kết nối & telemetry
- [ ] Cắm USB-TTL vào USART2 (PA2/PA3), 230400 8N1.
- [ ] `cd host && python3 main.py --port COM9 --baud 230400 --monitor` (Windows dùng `--port COM9`).
- [ ] Thấy dòng `T,...` ~25 Hz; `age` < 120 ms; nếu `CHỜ TELEMETRY` kiểm tra dây/nguồn.
- [ ] Thử `STOP`: telemetry dừng nhận lệnh; PWM về 0; latch bật (chỉ lệnh `R`/`M` khác 0 mới mở: `control.c:344-350`, `:498-502`).

### 7.4. Xác định dấu bánh (KHÔNG sửa mask trước khi đo)
- [ ] Dùng GUI tab PWM (manual) hoặc `M,<bánh>,<duty>` nhỏ (ví dụ 0.10) cho từng bánh.
- [ ] Ghi lại: chiều quay thực tế vs chiều "tiến" mong muốn; dấu RPM telemetry so với duty.
- [ ] Nếu một bánh quay ngược: **ghi nhận**, tạm dùng `R` đảo dấu cho bánh đó trong host; **chỉ đặt bit `MOTOR_INVERT_MASK`/`ENCODER_INVERT_MASK` sau khi xác định đủ 4 bánh** (`board.h:29-30`), rồi build/nạp lại và test lại.
- [ ] Với mỗi bánh: xác nhận encoder tăng/giảm đúng chiều; nếu không, ghi nhận để đặt cờ đảo tương ứng (không đổi ngay).

### 7.5. PID tốc độ (bánh đang kê)
- [ ] Gửi `R` nhỏ (ví dụ 20 RPM) cả 4 bánh; quan sát RPM thực bám setpoint, không dao động mạnh.
- [ ] Gửi `R` 0; xác nhận dừng.
- [ ] Thử ngắt dây encoder 1 bánh khi đang có lệnh >5 RPM: sau ~1 s phải có `F,1,<mask>` và PWM=0 (`control.c:238-272`).
- [ ] `FRST`: trên robot đứng yên có thể trả `UNSAFE`; quay tay đủ 4 bánh trong 2 s rồi `FRST` lại (`control.c:431-461`).

### 7.6. Điều khiển vận tốc / vị trí (bánh vẫn kê)
- [ ] GUI phím W/S/A/D/Q/E: kiểm tra đúng hướng (P1-2: nếu tab VỊ TRÍ báo không bắt được mục tiêu, gửi một lệnh vận tốc khác 0 trước để mở latch).
- [ ] `--sim --pos-suite` (không cần phần cứng) phải in **5 REACHED** (đã kiểm chứng).
- [ ] Trên thật: `python3 main.py --port COM9 --pos-goal 0.3 0 0` (nhỏ). **Lưu ý P1-1:** góc hiện được hiểu là **radian** dù nhãn độ; muốn 90° phải nhập `1.5708`.
- [ ] Kiểm tra STOP giữa chừng dừng ngay; Space / nút STOP hoạt động.

### 7.7. Ghi log & đối chiếu
- [ ] Lưu CSV vị trí (`--pos-csv-dir`), log telemetry, mã lỗi `F,...`/`FRST,ERR,...`.
- [ ] Đối chiếu kết quả với `THONG_SO_BAO_CAO.md` trước khi kết luận đạt.

### 7.8. Việc cần làm trước khi chạy thật dài
- [ ] Sửa P1-1 (độ→radian) và P1-3 (tài liệu chân) trước khi tin vào kết quả heading.
- [ ] Cân nhắc P1-4 (IWDG) và P1-5 (cắt nguồn) cho an toàn.
- [ ] Không commit `esp8266/src/secrets.h` hay build artifacts (P1-6).
