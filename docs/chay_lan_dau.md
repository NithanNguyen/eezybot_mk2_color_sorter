# Chạy tay máy thật lần đầu

Tài liệu này nối tiếp `docs/hieu_chuan_servo.md`. Từ bản này env `robot` **phát xung servo thật**: mỗi nhịp 20 ms, góc khớp được đổi sang độ rộng xung theo số hiệu chuẩn trong `eezybot_mk2_sim/params.py` (mục 4, `SERVO_PULSE_*`), rồi kẹp vào 500–2500 µs.

## 0. Trạng thái hiện tại

> **2026-11-30 (cập nhật):** hiệu chuẩn lại xong theo `docs/hieu_chuan_lai.md` (`measurements_v2.csv`, commit `4340ebe`). Vì khuỷu thật chỉ chúc tới φ ≈ −57° (J3 = 830 µs) và vai chỉ tới J2 = 2030 µs, **kệ trạm được nâng từ 43 lên 65 mm** và **vùng vứt bỏ dời ra r = 310 mm**. Bảng xung ở mục 2 đã tính lại theo số mới.

**Thay đổi bố trí bạn cần làm trên bàn** (hệ tọa độ: gốc tại trục đế, x hướng Home ra trạm, y sang trái khi đứng sau robot nhìn ra trước):

| Vật | Trước | Bây giờ |
|---|---|---|
| Kệ trạm (tâm lỗ) | (279; 0) mm, mặt mica cao 43 mm | **Giữ (279; 0) mm, mặt kệ cao 65 mm**: chân 62 mm + tấm mặt 3 mm. GY-33 vẫn sát mặt dưới tấm mặt |
| Vùng vứt bỏ (tâm, 80 × 80 mm) | r = 285 mm, góc +30° → (246,8; 142,5) mm | **r = 310 mm, góc +30° → (268,5; 155,0) mm** |
| Hộp 3 ngăn | tâm r = 266 mm, góc −30° | Không đổi |

Nếu chân kệ làm xong không đúng 62 mm, đo chiều cao mặt kệ thật và báo lại. Khi đó chỉ cần sửa `SHELF_LEG_HEIGHT` rồi xuất lại cấu hình, **không phải hiệu chuẩn lại servo**.

> **2026-11-30 (tối):** tấm mặt kệ đã đổi từ mica sang **bìa carton**. Mô phỏng vẫn lấy tấm mặt dày 3 mm (`SHELF_THICKNESS`), nên nếu bìa dày khác 3 mm thì mặt kệ không còn ở 65 mm: đo chiều cao mặt bìa thật rồi sửa `SHELF_THICKNESS` hoặc `SHELF_LEG_HEIGHT` trong `params.py` mục 8 và xuất lại `arm_config.h` (`CAP_GRASP_Z` = mặt kệ + 16 mm tự đổi theo). Vật liệu mặt kệ đổi thì tín hiệu GY-33 cũng đổi, vì vậy mô hình màu đã được hiệu chỉnh lại trên mặt bìa (dòng "Mô hình màu" bên dưới).

| Phần | Trạng thái | Hệ quả |
|---|---|---|
| Đế, vai, khuỷu (MG996R) | Hiệu chuẩn lại 2026-11-30: đế dư 0,45°; vai + khuỷu fit vị trí đầu kẹp dư RMS 2,5 mm, kiểm tra độc lập lệch ≤ 3 mm | Home = **1487 / 1369 / 1480 µs** (vai không còn ở 1500 µs) |
| Kẹp (SG90 mới) | Đã hiệu chuẩn 2026-11-30 (`[DO-THAT]`, sai số dư 0,22°, `GRIP_PULSE_MEASURED = True`) | Firmware phát xung GPIO33: đóng 1877 µs, giữ nắp (15°) 1694 µs, chạm nắp (21,27°) 1618 µs, mở (40°) 1389 µs |
| Mô hình màu | Hiệu chỉnh lại 2026-11-30 trên mặt bìa carton (`reports/color/report.md`): d_max = 0,0241, C_empty = 243,0, C_margin = 72,7; tập kiểm tra 100/100, ESP32 và Python cùng nhãn ở 100/100 mẫu | Model nằm trong NVS sau `colorcal.py push`; `include/color_model.h` chứa cùng số liệu và chỉ dùng khi NVS chưa có model |

Do đó có thể chạy đủ chu trình gắp–thả. Làm lần lượt mục 1 → 5, không bỏ bước.

## 1. Kiểm thử trên PC (không cần phần cứng)

```bash
python3 tools/kinematics/test_kinematics_parity.py   # gồm cả độ rộng xung C++ so với mk2_kinematics.to_pulse()
python3 tools/motion/test_motion_parity.py           # chu trình từng nhịp so với mô phỏng
python3 tools/sorter/test_autoboot.py               # AUTO BOOT (tự chạy khi cấp nguồn)
```
Hai lệnh đầu phải kết thúc bằng `0 khac biet.`, lệnh thứ ba in `TEST AUTO BOOT: DAT`.

## 2. Kiểm tra từng tư thế thật chậm bằng firmware `calib`

Firmware `robot` đi hết chu trình với tốc độ đầu kẹp tới 150 mm/s. Vì vậy trước tiên bạn đưa tay tới từng tư thế bằng `calib` với tốc độ đổi xung 50 µs/s. Mục đích là phát hiện sớm chiều quay sai hoặc va chạm khi tay còn đi chậm.

Chuẩn bị an toàn giống bước B0 của `hieu_chuan_servo.md`: tắt S1, **tháo dây OUT+ Buck 2 khỏi chân 5V**, hạ CC Buck 1 về khoảng 1,0 A, cắm USB, nạp `pio run -e calib -t upload`, mở monitor, bật S1.

```
RATE 50
LIM J1 700 2300
LIM J2 1300 2000
LIM J3 850 1550
ON J1
ON J2
ON J3 1490
SEL J2
US 1369
SEL J1
US 1487
SEL J3
US 1480
```
`ON` nhảy ngay tới 1500 µs (đúng tư thế tay đang nằm sau buổi hiệu chuẩn), sau đó `US` đưa chậm về Home mới. Ở Home mới cánh tay chính ngả về sau khoảng 12° so với tư thế ở 1500 µs.

Xung của từng tư thế, tính bằng `mk2_kinematics.to_pulse()` với số hiệu chuẩn 2026-11-30 (điểm công tác là tâm nắp). Toàn bộ chu trình mô phỏng (`run_sort.py --foreign 2`, 11/11 nắp đúng đích) dùng J1 763–2216, J2 1368–1933, J3 853–1476 µs, tức là nằm trong các giới hạn cơ khí thật (J2 ≤ 2030, J3 ≥ 830):

| Tư thế | p (mm) | Góc khớp θ₁ / θ₂ / φ (°) | Xung J1 / J2 / J3 (µs) |
|---|---|---|---|
| Home | — | 0 / 90 / 0 | 1487 / 1369 / 1480 |
| Trạm: phía trên | (279; 0; 121) | −0,10 / 64,76 / −40,70 | 1489 / 1639 / 1017 |
| Trạm: điểm kẹp | (279; 0; 81) | −0,10 / 51,70 / −54,51 | 1489 / 1778 / 859 |
| Ngăn 1 đỏ: thả | (280,6; −162; 116) | −30,08 / 48,09 / −32,61 | 2215 / 1817 / 1109 |
| Ngăn 2 xanh lá: thả | (230,4; −133; 116) | −30,10 / 67,52 / −44,75 | 2215 / 1609 / 970 |
| Ngăn 3 trắng: thả | (180,1; −104; 116) | −30,13 / 87,97 / −50,65 | 2216 / 1391 / 903 |
| Vứt bỏ: phía trên | (268,5; 155; 121) | 29,91 / 54,25 / −34,52 | 763 / 1751 / 1087 |
| Vứt bỏ: thả | (268,5; 155; 66) | 29,91 / 38,48 / −50,09 | 763 / 1920 / 910 |

**Thứ tự đổi xung** để tay không quét xuống mặt bàn: khi đi ra, đổi **J3 trước**, rồi J2, rồi J1. Khi về Home thì làm ngược lại (J1, J2, rồi J3). Ví dụ từ Home tới "Trạm: phía trên":
```
SEL J3
US 1017
SEL J2
US 1639
SEL J1
US 1489
```

Ở mỗi tư thế, kiểm tra:
- **Chiều quay.** Ngăn hộp nằm bên **phải** robot (y âm) khi đứng sau robot nhìn ra trước. Vùng vứt bỏ nằm bên **trái**. Nếu đế quay ngược thì dấu của dữ liệu `chord` bị ghi ngược: dừng lại và đo lại J1.
- **Vị trí.** Tâm giữa hai ngón kẹp phải nằm gần đúng điểm p. Ví dụ ở "Trạm: phía trên", tâm kẹp ở ngay trên tâm kệ và cao hơn mặt kệ 56 mm (121 − 65); đáy gripper cao khoảng 113,5 mm so với mặt bàn. Lệch vài mm là bình thường vì đế có độ rơ và cánh tay bị võng.
- **"Trạm: điểm kẹp" làm sau cùng.** Đây là tư thế sát giới hạn nhất: J3 = 859 µs, cách giới hạn lệnh 850 µs và điểm chặn cơ khí 830 µs. Theo mô hình, mép dưới ngón kẹp cách mặt kệ 8,5 mm khi mặt kệ ở 65 mm (`check_sort_layout.py` [2]), còn sai số mô hình đo được khoảng 3 mm. Đi từ "phía trên" xuống bằng các bước nhỏ và dừng ngay nếu ngón chạm kệ.

Xong thì đưa tay về Home theo thứ tự ngược lại, gõ `STOP` rồi tắt S1.

## 3. Nạp firmware `robot` và về Home

1. Tắt S1. Dây OUT+ Buck 2 **vẫn tháo** vì bạn cần USB để gửi lệnh.
2. **Đặt tay về gần Home bằng tay.** Firmware không có cảm biến vị trí, nên ngay khi khởi động nó phát xung Home (1487 / 1369 / 1480 µs) và lệnh kẹp mở 40° (1389 µs). Nếu tay đang ở xa Home, servo sẽ giật về Home với tốc độ tối đa. Kết thúc mục 2 bằng `US` về đúng 1487 / 1369 / 1480 µs rồi mới tắt S1, khi đó tay đã nằm đúng Home. Không để vật gì giữa hai ngón kẹp.
3. Cắm USB, nạp `pio run -e robot -t upload`, mở monitor. Phải thấy hai dòng:
   ```
   # arm: task 20 ms, ARM_OUTPUT_ENABLED=1 (phat xung)
   ```
   Nếu còn thấy dòng `# arm: kep CHUA hieu chuan ...` thì `arm_config.h` chưa được xuất lại: dừng và kiểm tra.
4. Gõ `ARM STATUS`. Dòng trả về phải có `output=1` và `us=1487/1369/1480/1389` (số thứ tư là xung kẹp mở 40°).
5. Bật S1. Tay giữ ở Home.

**Dừng khẩn cấp:** gõ `ARM OFF` (ngừng xung, servo thả lỏng) hoặc tắt S1. Sau `ARM OFF`, đỡ tay về Home rồi nhấn **EN** để bật lại. Lệnh này chốt, không tự bật lại được bằng lệnh khác.

## 4. Chạy chuyển động của chu trình (chưa có nắp)

Dọn trạm, hộp và vùng vứt bỏ, để tay gần S1. Gõ lần lượt và chờ `ARM DONE <tên> status=OK` sau mỗi lệnh:
```
ARM SORT WHITE
ARM SORT GREEN
ARM SORT RED
ARM SORT REJECT
ARM TIMING
```
Ngăn trắng gần robot nhất nên chạy trước. Kẹp phải đóng ở trạm rồi mở ở đích. `ARM TIMING` phải có `sat=0` (không xung nào bị kẹp vào giới hạn: 500–2500 µs với MG996R, 500–2400 µs với SG90) và `late=0`.

Khi đã ổn ở CC 1,0 A, **trả CC Buck 1 về 3,0 A** rồi chạy lại 4 lệnh trên. Theo sơ đồ đấu nối (mục 4 bước 9), lúc chạy thì áp OUT Buck 1 phải ≥ 4,8 V và đèn giới hạn dòng không được sáng liên tục.

## 5. Phân loại nắp thật

Kẹp đã hiệu chuẩn (2026-11-30): số trong `params.py` mục 4, đã xuất vào `arm_config.h`.

1. Gắp thử bằng tay: đặt một nắp lên trạm rồi `ARM SORT WHITE`. Nắp phải được nhấc khỏi kệ, không trượt khi di chuyển và rơi vào ngăn trắng. Nếu kẹp không giữ nổi hoặc SG90 nóng/rít khi giữ, báo lại để chỉnh `GRIP_HOLD_DEG` trong `params.py` (không sửa `arm_config.h`).
2. Lặp lại với `GREEN`, `RED`, `REJECT`.
3. Kiểm tra cảm biến màu bằng vài nắp đặt trên trạm (lệnh `MEAS`, `CLS`: xem `color_console.h`). Nếu nhận sai thì chạy lại `python3 tools/colorcal/colorcal.py wizard`.
4. `AUTO 1`, đặt từng nắp lên trạm rồi rút tay ra. Firmware chỉ gắp khi 3 phép đo liên tiếp cùng nhãn và kênh C lệch nhau không quá 3 % (khoảng 2,3 s), trong lúc chờ sẽ in `# CHO ON DINH k/3`. Đề cương yêu cầu 25 chu trình không có lỗi nghiêm trọng.

## 6. Chạy tự động khi bật S1 (không cắm USB), từ firmware `robot-0.4`

Firmware có lệnh `AUTO BOOT 1|0`, lưu vào NVS nên vẫn giữ sau khi tắt nguồn. Khi `AUTO BOOT 1`, mỗi lần cấp nguồn firmware phát xung Home, chờ **5 s**, rồi tự bật `AUTO`. Nếu trong 5 s đó có bất kỳ lệnh Serial nào gửi tới thì lần tự bật này bị hủy. Mặc định là `AUTO BOOT 0`.

**Bật (làm một lần, qua USB):**
1. Nạp firmware mới `pio run -e robot -t upload` (dây OUT+ Buck 2 vẫn tháo), mở monitor và gõ `AUTO BOOT 1`. Phải thấy `OK AUTO BOOT 1`. `STATUS` sẽ có thêm trường `autoboot=1`.
2. Tắt S1, **rút USB**, rồi **lắp lại dây OUT+ Buck 2 vào chân 5V** để ESP32 lấy nguồn từ Buck 2.

**Mỗi lần chạy:**
1. Khi S1 đang tắt, đặt tay về gần Home bằng tay (firmware phát Home ngay lúc khởi động) và để trạm trống.
2. Bật S1. Sau khoảng 5 s tay về Home và bắt đầu chờ nắp. Đặt nắp áp sát mặt kệ, đúng tâm lỗ, như khi hiệu chỉnh màu, rồi rút tay ra để 3 phép đo liên tiếp ổn định.
3. Dừng bằng cách tắt S1.

**Lưu ý:**
- Không có đèn báo trạng thái. Nếu cảm biến màu không phản hồi hoặc chưa có model màu, firmware **từ chối** bật `AUTO` (`ERR AUTO_REFUSED`) và tay chỉ đứng yên ở Home. Khi đó kiểm tra qua USB bằng lệnh `STATUS`.
- **Không cắm USB khi S1 bật mà dây OUT+ Buck 2 đang nối chân 5V** (quy tắc một nguồn ở `hieu_chuan_servo.md` mục 0).
- Khi cần làm việc qua USB, tắt S1, tháo dây OUT+ Buck 2, cắm USB rồi gõ một lệnh bất kỳ trong 5 s đầu (ví dụ `STATUS`) để hủy tự chạy. Nếu `AUTO` đã chạy rồi thì gõ `AUTO 0`. Muốn tắt hẳn thì gõ `AUTO BOOT 0`. Việc mở Serial Monitor có thể làm ESP32 khởi động lại, khi đó lại có 5 s chờ. `colorcal.py` tự gửi `PING` và `AUTO 0` khi kết nối, nên không bị tay máy chen ngang lúc hiệu chỉnh màu.

## Nguồn
- `eezybot_mk2_sim/params.py` mục 4 (`SERVO_PULSE_*`, `GRIP_PULSE_*`, `MG996R_PULSE_US`); `sort_scene.task_points()` (các điểm p).
- `include/arm_config.h` (sinh từ `params.py`); `src/robot/arm.cpp` (`pulses()`, `output()`, lệnh `ARM OFF`).
- `docs/hieu_chuan_servo.md` (an toàn nguồn, CC Buck 1, lệnh `calib`).
- `mk2_connection_diagram.html` (Project): mục 4 bước 9, mục 5.
- Đề cương CE212 mục 5.8 (25 chu trình) và mục 6.2 (độ võng tại điểm kẹp).
