# Hiệu chuẩn lại vai, khuỷu và đế (không cần thước đo góc)

> **Kết quả 2026-11-30** (`measurements_v2.csv`, commit `4340ebe`): đế 1486,7 µs / −24,2054 µs/độ (dư 0,45°); vai 1368,9 / −10,6931; khuỷu 1480,5 / +11,3990 (dư RMS 2,51 mm, lớn nhất 5,0 mm). RMS vượt ngưỡng 1,5 mm của mục 5 nhưng được chấp nhận vì: (1) không biến thể mô hình nào (lệch độ cao, chiều dài khâu, phi tuyến, độ rơ) giảm RMS dưới 2 mm, nên phần dư chủ yếu là sai số đọc thước và độ rơ; (2) kiểm tra độc lập ở 1906/925 µs lệch ≤ 3 mm và ở 2030/830 µs lệch 2,6 mm; (3) dung sai gắp–thả (khe ngón–nắp 8,9 mm mỗi bên, lòng ngăn 55 × 60 mm) lớn hơn nhiều. Đã đưa vào `params.py` và chạy lại bố trí; xem `docs/chay_lan_dau.md` mục 0.

Tài liệu này thay bước B3 của `docs/hieu_chuan_servo.md` cho **J1, J2, J3**. Số của kẹp (SG90, đo 2026-11-30) giữ nguyên.

## 0. Vì sao phải đo lại

Ở "Trạm: phía trên" (1906 / 925 µs), đầu kẹp thật cách trục đế 310 mm và đáy gripper cao 58 mm, trong khi mô phỏng tính ra 279 mm và 91 mm. Tư thế Home lại khớp về độ cao (222 mm so với 222,2 mm) và gripper nằm ngang, nên nhiều khả năng nguyên nhân là hệ số µs/độ của J2 bị sai.

Lần đo cũ có hai điểm yếu:
- Chỉ đo trong khoảng 1300–1700 µs, trong khi chu trình dùng tới 2088 µs, nên phải ngoại suy gần gấp đôi.
- Cách đo `cos` (khoảng cách ngang từ dây dọi tại E tới O) phụ thuộc vào việc lấy đúng tâm trục O và E.

Cách đo mới khắc phục cả hai điểm này:
- Chỉ đo **vị trí đầu kẹp**, tức là khoảng cách ngang trên một thước dán trên bàn và độ cao đáy gripper. Đây chính là hai phép đo bạn vừa làm được.
- Đo phủ **toàn vùng làm việc**.
- Script fit đồng thời J2 và J3 qua động học thuận của mô phỏng, đồng thời tự tìm gốc của thước.

Selftest với sai số thước 1 mm cho xung Home lệch ≤ 9 µs và k lệch ≤ 1,8% (`fit_servo_cal.py --selftest`).

## 1. Dụng cụ

- Thước thẳng chia mm: tốt nhất hai cây, một cây dán nằm trên bàn và một cây dựng đứng.
- Dây dọi: sợi chỉ buộc một đai ốc.
- Băng dính, bút, một tờ A4.
- Đồng hồ vạn năng, để chỉnh CC của Buck 1.
- File `tools/servo_cal/measurements_v2.csv` (đã có sẵn các dòng cần điền).

## 2. Chuẩn bị

1. **Nguồn** (giống `hieu_chuan_servo.md` mục 0):
   - Tắt S1 và **tháo dây OUT+ Buck 2 khỏi chân 5V ESP32**.
   - Hạ CC Buck 1 về khoảng 1,0 A. Nếu tay rũ xuống, không giữ được tư thế khi vươn ra trước, thì tăng dần lên, tối đa 3,0 A.
2. **Dọn bàn**: bỏ kệ cảm biến, hộp và mọi vật trong tầm tay máy.
3. **Đánh dấu một điểm cố định dưới gripper.** Chấm bút một điểm ở **mặt đáy thân gripper**, không chấm lên ngón kẹp vì ngón kẹp di chuyển. Mọi phép đo đều lấy tại điểm này. Script tự bù khoảng lệch giữa điểm này và tâm kẹp, nên chọn điểm nào cũng được, miễn là **giữ nguyên điểm đó suốt buổi đo**.
4. **Dán thước nằm trên bàn**, dọc theo hướng tay vươn ra trước (hướng Home), với số tăng dần khi ra xa robot. Thước phải nằm ngay dưới đường đi của điểm đánh dấu, từ khoảng 240 mm tới 340 mm tính từ trục đế. Gốc 0 của thước đặt ở đâu cũng được, nhưng **thước không được xê dịch** cho tới khi đo xong mục 3.
5. Cắm USB, nạp `pio run -e calib -t upload`, mở `pio device monitor`, bật S1, rồi gõ:
   ```
   RATE 50
   LIM J1 650 2350
   LIM J2 1450 2000
   LIM J3 850 1550
   ON J1
   ON J2
   ON J3 1490
   ```
   `LIM J2 … 2000` và `LIM J3 850 …` cách các giới hạn cơ khí bạn đã tìm (2030 µs và 830 µs) khoảng 20–30 µs. Kẹp không cần bật.

## 3. Đo vai + khuỷu (12 tư thế)

**Cách đo ở mỗi tư thế:**
- **r**: cầm đầu sợi chỉ áp vào điểm đánh dấu, thả cho đai ốc lơ lửng cách mặt thước 1–2 mm. Chờ đai ốc hết đung đưa rồi đọc số trên thước ngay dưới mũi đai ốc (mm).
- **z**: dựng thước đứng trên bàn sát cạnh gripper, đặt mắt ngang mặt đáy gripper để tránh sai số thị sai, rồi đọc độ cao của mặt đáy tại điểm đánh dấu (mm).
- Ghi r và z vào dòng `arm` có cùng `us` (J2) và `us3` (J3) trong CSV.

**Thứ tự lệnh.** Làm đúng thứ tự trong bảng vì mỗi bước chỉ đổi một khớp, và thứ tự này giữ hiệu góc φ − θ₂ trong giới hạn va chạm của mô phỏng (`params.py` `REL_LIM`). Mỗi lệnh `US` phải chờ dòng `AT …` rồi mới đo.

| Bước | Lệnh | J2 / J3 (µs) | Đo |
|---|---|---|---|
| 1 | (Home) | 1500 / 1490 | r, z |
| 2 | `SEL J3` → `US 1250` | 1500 / 1250 | r, z |
| 3 | `US 1050` | 1500 / 1050 | r, z |
| 4 | `SEL J2` → `US 1650` | 1650 / 1050 | r, z |
| 5 | `SEL J3` → `US 880` | 1650 / 880 | r, z |
| 6 | `US 1250` | 1650 / 1250 | r, z |
| 7 | `US 1490` | 1650 / 1490 | r, z |
| 8 | `US 1250` → `SEL J2` → `US 1800` | 1800 / 1250 | r, z |
| 9 | `SEL J3` → `US 1050` | 1800 / 1050 | r, z |
| 10 | `US 880` | 1800 / 880 | r, z |
| 11 | `SEL J2` → `US 1900` | 1900 / 880 | r, z |
| 12 | `SEL J3` → `US 1050` | 1900 / 1050 | r, z |

**Về Home:** `SEL J2` → `US 1500`, sau đó `SEL J3` → `US 1490`. Ở bước 12, J3 đang ở 1050 nên quay J2 về trước là an toàn.

**Dừng ngay** nếu nghe servo rè liên tục, thấy hai chi tiết chạm nhau, hoặc đáy gripper cách mặt bàn dưới 20 mm. Khi đó gõ lại `US <xung trước đó>` để lùi về, bỏ qua tư thế ấy và xóa dòng tương ứng trong CSV. Script chỉ cần tối thiểu 6 tư thế với ít nhất 3 mức xung cho mỗi khớp. Nếu có nguy hiểm, đỡ tay bằng tay rồi tắt S1.

## 4. Đo đế J1 (7 mức)

Giữ J2 và J3 ở Home (1500 / 1490). Ở mức này điểm đánh dấu cao khoảng 220 mm và quét một cung khoảng ±29°.

1. Dán tờ A4 nằm ngang trên bàn, ngay dưới điểm đánh dấu. Thả dây dọi như ở mục 3 và chấm **vết gốc** tại 1500 µs.
2. **Đo radius**: khoảng cách ngang (mm) từ tâm trục quay của đế tới vết gốc. **Đây phải là số đo thật.** Số 285 trong CSV cũ là số mẫu của template, có thể chưa phải số đo. Với k ≈ −27 µs/độ, 1% sai số của radius gây sai khoảng 0,3° ở góc 30°.
3. `SEL J1`, sau đó lần lượt `US 1250`, `US 1000`, `US 700`, `US 1500`, `US 1750`, `US 2000`, `US 2300`, `US 1500`. Ở mỗi mức (trừ 1500), chấm một vết và đo **dây cung** (khoảng cách thẳng trên giấy) từ vết gốc tới vết đó. Ghi **dương** nếu vết lệch sang **trái** khi bạn đứng sau robot nhìn ra trước.
4. **Kiểm tra độ rơ của đế.** Hai lần quay về 1500 phải chấm trùng vết gốc, lệch không quá 2 mm. Nếu lệch nhiều hơn, ghi lại con số đó và báo cho tôi.
5. Điền `value` (dây cung) và `radius` (cùng một số cho mọi dòng) vào các dòng `base`.

Xong thì gõ `STOP`, tắt S1, **lắp lại dây OUT+ Buck 2** và **trả CC Buck 1 về 3,0 A**.

## 5. Tính và gửi kết quả

```bash
source ~/venvs/mk2/bin/activate
python3 tools/servo_cal/fit_servo_cal.py tools/servo_cal/measurements_v2.csv
```

Kết quả đạt yêu cầu khi:
- Phần "Vai + khuyu tu vi tri dau kep" có `sai so du RMS` ≤ 1,5 mm, không có tư thế nào bị đánh dấu `<- lon` (lệch > 3 mm) và không có dòng `CANH BAO`. Nếu một tư thế bị lệch lớn, đo lại riêng tư thế đó.
- Cột `du (do)` của `base` ≤ 1°.
- Dòng `CANH BAO: gioi han khop can xung ngoai 500..2500 us` ở `base` là bình thường, vì nó đã có từ lần đo trước (giới hạn ±45° của đế cần dải xung rộng hơn) và chu trình chỉ dùng ±30°.

Sau đó commit và push `measurements_v2.csv`, rồi báo cho tôi. Tôi sẽ làm tiếp các việc sau:
1. Đưa số vào `params.py`.
2. Đổi hai giới hạn cơ khí thật (J2 2030 µs, J3 830 µs) sang góc khớp để cập nhật `THETA2_LIM`, `PHI_LIM`, `CTRL_*` kèm biên an toàn.
3. Kiểm tra trạm cao 43 mm còn với tới được hay không.
4. Xuất lại `arm_config.h` và cập nhật bảng xung trong `docs/chay_lan_dau.md`.

> **Đã làm xong (2026-11-30):** kết quả bước 3 là tay thật không hạ tới kệ 43 mm, do đó kệ được nâng lên 65 mm và vùng vứt bỏ dời ra r = 310 mm. Số liệu mới nằm ở `docs/chay_lan_dau.md` mục 0 và mục 2.

## Giới hạn của cách đo

- Script dùng hình học của mô phỏng: `L_UPPER` = 135 mm, `L_FORE` = 147 mm, `H_SHOULDER` và khoảng lệch gripper trong `params.py`. Nếu các số này sai, sai số dư sẽ lớn hơn khoảng 1,5 mm. Khi đó cần đo lại kích thước khâu chứ không phải chỉ đo lại servo.
- Độ cao Home trùng mô phỏng (222 so với 222,2 mm) là bằng chứng hình học đúng theo phương đứng, nhưng **chưa** kiểm chứng theo phương ngang. Lúc đó Home đo được 265 mm so với 257 mm trong mô phỏng, nhưng con số này đo từ trục đế mà chưa rõ đã lấy đúng tâm trục hay chưa. Script tự tìm gốc thước nên không cần tới số này.

## Nguồn
- `tools/servo_cal/fit_servo_cal.py`: `arm_model()`, `fit_arm()`, `selftest_arm()`; cách đo `chord`.
- `eezybot_mk2_sim/mk2_kinematics.fk()` (đầu công tác `cap`), `params.py`: `CAP_GRIP_W`, `GRIP_W_HEIGHT` (điểm `cap` cao hơn đáy gripper 7,5 mm), `REL_LIM`, `THETA2_LIM`, `PHI_LIM`.
- `src/calib`: lệnh `ON`, `SEL`, `US`, `RATE`, `LIM`, `STOP`.
- `docs/hieu_chuan_servo.md` mục 0 (an toàn nguồn).
