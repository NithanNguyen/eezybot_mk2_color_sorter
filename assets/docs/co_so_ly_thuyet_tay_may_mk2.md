# Cơ sở lý thuyết tay máy EEZYbotARM Mk2 phân loại nắp chai

**Khung lý thuyết cho báo cáo đồ án CE212, viết từ code mô phỏng `eezybot_mk2_sim`**

> **Phạm vi và cách đọc tài liệu.** Tài liệu đi theo đúng thứ tự mà robot thực hiện một chuyển động. Đầu tiên là động học thuận (FK) cho biết đầu kẹp nằm ở đâu khi biết các góc khớp. Tiếp theo là động học ngược (IK) giải bài toán ngược lại để tìm góc khớp khi biết điểm cần tới. Sau đó bộ sinh quỹ đạo double-S quyết định robot đi từ điểm này sang điểm kia **nhanh và êm** như thế nào. Cuối cùng chu trình phân loại ghép ba khối trên với cảm biến màu thành một quy trình hoàn chỉnh.
>
> Mỗi mục đều có **công thức**, **lý do** của công thức, **ví dụ số** chạy được bằng code và **vị trí trong code** để người đọc tự kiểm chứng. Mọi con số trong tài liệu đều lấy từ code sim (nhánh `main`, commit `047691f`) hoặc từ kết quả chạy `run_sort.py --seed 0` (2026-12-01). Các thông số còn là giả định thì được ghi rõ là **[GIẢ ĐỊNH]** và được tập hợp lại ở Mục 6.
>
> **Cập nhật 2026-12-01.** Các công thức FK, IK và double-S không đổi, nhưng số liệu đã được cập nhật theo bốn thay đổi trên phần cứng: (1) hiệu chuẩn servo ngày 2026-11-30 thay góc servo giả định bằng lớp ánh xạ độ rộng xung đo thật (Mục 1.6); (2) cận dưới $\theta_2$ và $\varphi$ là điểm chặn cơ khí đo trên tay thật nên kệ trạm được nâng từ 43 lên 65 mm và vùng vứt bỏ dời ra $r = 310$ mm (Mục 2.6, 2.7 và 4.1); (3) mặt kệ đổi từ mica sang bìa carton nên mô hình màu được hiệu chỉnh lại và $d_{max}$ có thêm sàn $0{,}5\,D_{min}/2$ (Mục 4.3); (4) firmware chỉ gắp khi 3 phép đo liên tiếp ổn định (Mục 4.2 và 4.3).

---

## Mục lục

0. [Ký hiệu, đơn vị và hệ tọa độ](#0-ký-hiệu-đơn-vị-và-hệ-tọa-độ)
1. [Động học thuận (FK)](#1-động-học-thuận-fk)
2. [Động học ngược (IK)](#2-động-học-ngược-ik)
3. [Quỹ đạo double-S](#3-quỹ-đạo-double-s)
4. [Chu trình phân loại](#4-chu-trình-phân-loại)
5. [Mô phỏng kiểm chứng điều gì và không kiểm chứng điều gì](#5-mô-phỏng-kiểm-chứng-điều-gì-và-không-kiểm-chứng-điều-gì)
6. [Thông số tạm thời và các điểm cần thống nhất trước khi nạp firmware](#6-thông-số-tạm-thời-và-các-điểm-cần-thống-nhất-trước-khi-nạp-firmware)
7. [Câu hỏi tự kiểm tra](#7-câu-hỏi-tự-kiểm-tra)
8. [Nguồn và tài liệu tham khảo](#8-nguồn-và-tài-liệu-tham-khảo)

---

## 0. Ký hiệu, đơn vị và hệ tọa độ

### 0.1 Hệ tọa độ thế giới

Gốc tọa độ $O_0$ đặt tại giao điểm giữa trục quay của đế và mặt bàn. Trục $x$ hướng ra phía trước robot và trục $y$ hướng sang trái robot còn trục $z$ hướng thẳng lên. Đơn vị độ dài là **mm** và đơn vị góc trong công thức là **rad** nhưng khi trình bày số liệu thì dùng **độ** cho dễ đọc. (Nguồn: `params.py` mục 8 dòng chú thích hệ thế giới.)

### 0.2 Bảng ký hiệu

| Ký hiệu | Ý nghĩa | Giá trị | Nguồn trong code |
|---|---|---|---|
| $\theta_1$ | Góc khớp đế quanh trục $z$, bằng 0 khi tay hướng theo $+x$ | biến | `mk2_kinematics.py` |
| $\theta_2$ | Góc **tuyệt đối** của cánh tay chính $O \to E$ so với phương ngang | biến | `mk2_kinematics.py` |
| $\varphi$ | Góc **tuyệt đối** của tay ngang $E \to W$ so với phương ngang | biến | `mk2_kinematics.py` |
| $O$ | Tâm trục vai | — | `params.py` |
| $E$ | Tâm trục khuỷu | — | `params.py` |
| $W$ | Tâm trục cổ tay ở đầu tay ngang | — | `params.py` |
| $L_2$ | Chiều dài cánh tay chính $OE$ | 135 mm | `L_UPPER` |
| $L_3$ | Chiều dài tay ngang $EW$ | 147 mm | `L_FORE` |
| $H$ | Độ cao trục vai so với mặt bàn | 94,25 mm **[GIẢ ĐỊNH, cần đo lại]** | `H_SHOULDER` |
| $(D_X, D_Z)$ | Vị trí điểm công tác so với $W$ trong mặt phẳng cánh tay | (110,00; 0,50) mm cho tâm nắp | `TOOL_OFFSETS["cap"]` |
| $D_Y$ | Độ lệch ngang của điểm công tác khỏi mặt phẳng cánh tay | 0,48 mm **[GIẢ ĐỊNH]** | `TOOL_OFFSET_Y` |
| $g_b$ | Tỉ số truyền bánh răng đế (50 răng / 25 răng) | 2,0 | `BASE_GEAR_RATIO` |
| $T_s$ | Chu kỳ cập nhật lệnh servo (= chu kỳ xung PWM 50 Hz) | 20 ms | `CMD_PERIOD` |

### 0.3 Bản đồ code

| Khối lý thuyết | File và hàm |
|---|---|
| Động học thuận | `mk2_kinematics.py`: `fk()` và `wrist()` và `linkage_points()` |
| Động học ngược | `mk2_kinematics.py`: `ik()` và `within_limits()` |
| Ánh xạ góc khớp sang góc servo danh nghĩa và độ rộng xung | `mk2_kinematics.py`: `to_servo()` và `from_servo()` và `to_pulse()` |
| Jacobian | `mk2_kinematics.py`: `jacobian()` |
| Double-S một chiều | `trajectories.py`: `ruckig_1d()` |
| Double-S đồng bộ pha 3 khớp và giãn thời gian | `run_sort.py`: `joint_move()` và `tool_peaks()` |
| Đoạn thẳng trong không gian Descartes | `run_sort.py`: `line_move()` |
| Các điểm gắp và thả của chu trình | `sort_scene.py`: `task_points()` |
| Xuất tham số sang firmware | `tools/export_arm_config.py` → `include/arm_config.h` |
| Phân loại màu | `color_sim.py`: `classify()` (bản Python của `colormath::classify()` trong firmware) |
| Chu trình phân loại | `run_sort.py`: `wait_for_cap()` và vòng lặp chính |
| Toàn bộ tham số | `params.py` |

---

## 1. Động học thuận (FK)

### 1.1 Bài toán

Động học thuận trả lời câu hỏi: **khi biết các góc khớp $(\theta_1, \theta_2, \varphi)$ thì điểm công tác $\mathbf p = (x, y, z)$ nằm ở đâu?** Bài toán này luôn có đúng một đáp án và đáp án đó tính được trực tiếp bằng hình học. Do đó FK là nền móng để kiểm tra mọi khối phía sau. Ví dụ IK đúng khi và chỉ khi đưa nghiệm IK vào FK thì thu lại đúng điểm ban đầu.

### 1.2 Robot có bao nhiêu bậc tự do và vì sao chỉ cần ba biến

EEZYbotARM Mk2 có ba servo dẫn động cánh tay (đế và vai và khuỷu) cùng một servo đóng mở kẹp. Servo kẹp không làm đổi vị trí điểm công tác. Do đó vị trí đầu kẹp chỉ phụ thuộc vào ba biến khớp và robot là tay máy **3 bậc tự do kiểu articulated** (chuỗi khớp quay RRR).

Điểm đặc biệt của Mk2 là **hướng của cụm kẹp luôn cố định** (kẹp luôn nằm ngang và hướng ra xa trục đế) dù robot ở bất kỳ tư thế nào. Tính chất này đến từ cơ cấu hình bình hành ở Mục 1.3. Vì hướng không đổi nên robot chỉ cần điều khiển **vị trí** $(x, y, z)$ chứ không cần điều khiển hướng. Suy ra ba biến khớp là vừa đủ cho ba tọa độ vị trí.

### 1.3 Cơ cấu hình bình hành: vì sao code dùng góc tuyệt đối

Trong mô hình tay máy RRR chuẩn (ví dụ trong sách của Craig) thì khớp thứ ba đo **góc tương đối** giữa hai khâu. Nhưng servo khuỷu của Mk2 không gắn ở khuỷu mà gắn ở vai và truyền chuyển động lên tay ngang qua một **hình bình hành** $O\text{–}V\text{–}T\text{–}E$:

- Tay quay $OV$ dài 57 mm gắn với trục servo khuỷu tại $O$.
- Đuôi tay ngang $ET$ cũng dài 57 mm.
- Thanh truyền $VT$ dài 135 mm bằng đúng cánh tay chính $OE$.

Hai cặp cạnh đối bằng nhau nên tứ giác $OVTE$ luôn là hình bình hành. Do đó cạnh $ET$ luôn **song song** với tay quay $OV$ và tay ngang (chứa $ET$) luôn có cùng hướng với tay quay. Kết luận: **servo khuỷu đặt trực tiếp góc tuyệt đối $\varphi$ của tay ngang so với phương ngang** chứ không đặt góc tương đối. (Code: `linkage_points()` tính $V = O - 57\,\mathbf u$ và $T = E - 57\,\mathbf u$ với $\mathbf u = (\cos\varphi, \sin\varphi)$.)

Hai hình bình hành còn lại có nhiệm vụ giữ hướng của cụm kẹp:

- Hình bình hành $O\text{–}F\text{–}A\text{–}E$ có $F$ là điểm cố định trên đế. Nhờ đó tam giác khuỷu (chi tiết 007) luôn giữ nguyên hướng khi cánh tay di chuyển.
- Hình bình hành $E\text{–}C\text{–}Q\text{–}W$ chép hướng cố định của tam giác khuỷu sang cụm kẹp tại cổ tay. Suy ra cụm kẹp luôn nằm ngang.

Theo tác giả thiết kế, cơ cấu này mô phỏng robot công nghiệp ABB IRB460 thu nhỏ tỉ lệ 1:7 (nguồn: đề cương dẫn Thingiverse thing:1454048).

### 1.4 Công thức động học thuận

Vì cả $\theta_2$ và $\varphi$ đều là góc tuyệt đối nên ta làm việc trong **mặt phẳng cánh tay** (mặt phẳng đứng chứa trục đế, quay theo $\theta_1$) với hai tọa độ: $r$ là khoảng cách ngang tính từ trục đế và $z$ là độ cao.

**Bước 1: vị trí tâm cổ tay $W$ trong mặt phẳng cánh tay.** Đi từ vai $O$ (nằm trên trục đế ở độ cao $H$) dọc cánh tay chính rồi dọc tay ngang:

$$
r_W = L_2\cos\theta_2 + L_3\cos\varphi, \qquad
z_W = H + L_2\sin\theta_2 + L_3\sin\varphi
$$

**Bước 2: cộng độ lệch của điểm công tác.** Cụm kẹp luôn nằm ngang nên độ lệch $(D_X, D_Z)$ từ $W$ tới điểm công tác **không quay theo tay ngang** mà luôn nằm theo phương ngang và phương đứng:

$$
r = r_W + D_X, \qquad z = z_W + D_Z
$$

**Bước 3: quay mặt phẳng cánh tay quanh trục đế một góc $\theta_1$.** Điểm công tác còn lệch ngang khỏi mặt phẳng cánh tay một đoạn nhỏ $D_Y$. Do đó tọa độ trong hệ cánh tay là $(r, D_Y)$ và phép quay quanh $z$ cho:

$$
\boxed{
\begin{aligned}
x &= r\cos\theta_1 - D_Y\sin\theta_1 \\
y &= r\sin\theta_1 + D_Y\cos\theta_1 \\
z &= H + L_2\sin\theta_2 + L_3\sin\varphi + D_Z
\end{aligned}
}
\qquad\text{với } r = L_2\cos\theta_2 + L_3\cos\varphi + D_X
$$

Đây đúng là hàm `fk()` trong `mk2_kinematics.py` (dòng 50–55).

### 1.5 Liên hệ với bảng Denavit–Hartenberg

Đề cương yêu cầu lập bảng tham số Denavit–Hartenberg (DH) cho chuỗi RRR tương đương. Cách làm này và công thức hình học ở trên cho **cùng một kết quả** nếu đổi biến khớp thứ ba thành góc tương đối:

$$
q_3^{DH} = \varphi - \theta_2
$$

| Khâu $i$ | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ |
|---|---|---|---|---|
| 1 | $\theta_1$ | $H$ | 0 | $+90^\circ$ |
| 2 | $\theta_2$ | 0 | $L_2$ | 0 |
| 3 | $\varphi - \theta_2$ | 0 | $L_3$ | 0 |

Ma trận biến đổi thuần nhất của mỗi khâu theo quy ước DH chuẩn là $A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)$. Nhân ba ma trận $T_3^0 = A_1A_2A_3$ thì phần tịnh tiến của $T_3^0$ chính là vị trí $W$ ở Mục 1.4. Sau đó chỉ cần cộng thêm độ lệch $(D_X, D_Y, D_Z)$ đã quay theo $\theta_1$ là được điểm công tác.

> **Đã kiểm chứng bằng code.** Em lấy 1000 bộ góc ngẫu nhiên trong giới hạn khớp và so kết quả của tích ma trận DH với `fk()`. Sai lệch lớn nhất là $1{,}1\times10^{-13}$ mm, tức là chỉ còn sai số làm tròn của máy tính.

Vì sao code không dùng ma trận DH? Lý do là công thức hình học ngắn hơn (chỉ vài phép $\sin$ và $\cos$) và dễ chuyển sang C trên ESP32 hơn. Đồng thời cụm kẹp nằm ngang làm cho độ lệch đầu công tác là hằng số trong hệ thế giới. Nếu dùng DH thì phải thêm một khâu ảo có góc $-\varphi$ để triệt tiêu hướng của tay ngang và do đó phức tạp hơn mà không đem lại gì mới.

### 1.6 Lớp ánh xạ từ góc động học sang góc servo

Góc động học $(\theta_1, \theta_2, \varphi)$ chưa phải là góc gửi cho servo. Hàm `to_servo()` chuyển đổi theo dạng tuyến tính:

$$
s_0 = o_0 + \sigma_0\, g_b\, \theta_1,\qquad
s_1 = o_1 + \sigma_1\,(\theta_2 - 90^\circ),\qquad
s_2 = o_2 + \sigma_2\,\varphi
$$

Trong đó $o_i$ là góc servo tại tư thế Home và $\sigma_i = \pm1$ là chiều quay. Hệ số $g_b = 2$ xuất hiện ở servo đế vì servo quay bánh răng 25 răng còn đế gắn bánh răng 50 răng. Suy ra đế quay $1^\circ$ thì servo phải quay $2^\circ$ và tầm $\pm45^\circ$ của đế dùng hết tầm $0\ldots180^\circ$ của servo.

Tư thế **Home** được quy ước là $\theta_1 = 0$ và $\theta_2 = 90^\circ$ (cánh tay chính dựng đứng) và $\varphi = 0$ (tay ngang nằm ngang). Code đặt $o_i = 90^\circ$ và $\sigma_i = +1$ nhưng bộ số này chỉ là **góc danh nghĩa** dùng trong mô phỏng và để kiểm tra tầm $0\ldots180^\circ$.

**Lớp độ rộng xung đo thật (từ 2026-11-30).** Phần cứng không dùng góc danh nghĩa mà phát xung tính trực tiếp từ góc khớp theo quan hệ tuyến tính đã hiệu chuẩn:

$$
u_i = u_{Home,i} + k_i\,(q_i - q_{Home,i}),\qquad \mathbf q = (\theta_1, \theta_2, \varphi),\quad \mathbf q_{Home} = (0,\ 90^\circ,\ 0)
$$

với $u_{Home} = (1486{,}7;\ 1368{,}9;\ 1480{,}5)$ µs và $k = (-24{,}2054;\ -10{,}6931;\ +11{,}3990)$ µs/độ khớp (hệ số đế đã gồm tỉ số truyền 2). Hệ số đế được fit từ dây cung đo được (sai số dư 0,45°) còn vai và khuỷu được fit **đồng thời** từ vị trí đầu kẹp đo ở 12 tư thế (sai số dư RMS 2,51 mm). Dấu của $k$ cho biết chiều lắp thật của từng servo. (Nguồn: `params.py` mục 4, `to_pulse()`, firmware `docs/hieu_chuan_lai.md` và `tools/servo_cal/measurements_v2.csv` commit `4340ebe`.)

### 1.7 Ví dụ số

Ở tư thế Home với điểm công tác là tâm nắp (`set_tool("cap")`):

$$
r = 135\cos 90^\circ + 147\cos 0 + 110 = 257 \text{ mm},\quad
z = 94{,}25 + 135 + 0 + 0{,}5 = 229{,}75 \text{ mm}
$$

$$
\Rightarrow \mathbf p_{Home} = (257;\ 0{,}48;\ 229{,}75) \text{ mm}
$$

Kết quả chạy `K.fk(0, pi/2, 0)` cho đúng `[257. 0.48 229.75]`.

### 1.8 Nâng cao (đọc thêm): Jacobian và điểm kỳ dị

Jacobian $J = \partial\mathbf p / \partial\mathbf q$ cho biết vận tốc đầu kẹp khi các khớp quay với vận tốc $\dot{\mathbf q}$:

$$
\dot{\mathbf p} = J(\mathbf q)\,\dot{\mathbf q}
$$

Đạo hàm công thức FK theo từng biến cho ra hàm `jacobian()`. Định thức của $J$ rút gọn được thành (em đã kiểm tra bằng số với `np.linalg.det`):

$$
\det J = -\,r\,L_2 L_3 \sin(\varphi - \theta_2)
$$

Khi $\det J = 0$ thì robot ở **điểm kỳ dị**. Tại đó có hướng mà đầu kẹp không thể di chuyển dù khớp quay nhanh đến mấy và IK trở nên rất nhạy với sai số. Định thức bằng 0 trong hai trường hợp:

- $r = 0$: điểm công tác nằm trên trục đế. Khi đó $\theta_1$ không xác định.
- $\sin(\varphi - \theta_2) = 0$: cánh tay duỗi thẳng hoặc gập sát hoàn toàn.

Giới hạn $\varphi - \theta_2 \in [-145^\circ; -60^\circ]$ trong `params.py` (`REL_LIM`) được chọn để tránh va chạm giữa các chi tiết. Nhưng giới hạn này **đồng thời** giữ $|\sin(\varphi-\theta_2)| \ge \sin 35^\circ \approx 0{,}57$. Kết luận: trong tầm làm việc cho phép thì robot luôn cách xa điểm kỳ dị.

---

## 2. Động học ngược (IK)

### 2.1 Bài toán

Động học ngược trả lời câu hỏi ngược lại: **muốn đầu kẹp tới điểm $\mathbf p = (x, y, z)$ thì phải đặt các góc khớp bằng bao nhiêu?** Bài toán này khó hơn FK vì có thể có hai nghiệm hoặc vô số nghiệm hoặc không có nghiệm nào (khi điểm nằm ngoài tầm với). Với Mk2 thì có thể giải **giải tích**, tức là có công thức đóng và không cần lặp. Đây là lợi thế lớn khi chạy trên ESP32 vì thời gian tính là cố định và rất ngắn.

Ý tưởng chung là **tách bài toán 3D thành một góc quay đế và một bài toán phẳng hai khâu**. Hàm `ik()` (dòng 66–89) làm theo bốn bước dưới đây.

### 2.2 Bước 1: tìm góc đế $\theta_1$

Nếu $D_Y = 0$ thì điểm công tác nằm trong mặt phẳng cánh tay và đơn giản là $\theta_1 = \operatorname{atan2}(y, x)$. Nhưng điểm công tác lệch ngang một đoạn $D_Y$. Do đó trong hệ cánh tay điểm này có tọa độ $(r, D_Y)$ và khoảng cách từ trục đế $\rho = \sqrt{x^2+y^2}$ thỏa định lý Pythagore $\rho^2 = r^2 + D_Y^2$. Suy ra:

$$
r = \sqrt{x^2 + y^2 - D_Y^2}, \qquad
\theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(D_Y, r)
$$

Số hạng thứ hai là góc nhỏ bù cho độ lệch ngang. Điều kiện để có nghiệm là $x^2 + y^2 > D_Y^2$ và code báo lỗi "điểm quá gần trục đế" nếu điều kiện này sai.

### 2.3 Bước 2: quy về bài toán phẳng của tâm cổ tay

Trừ độ lệch đầu công tác và độ cao vai để có vị trí của $W$ so với vai $O$:

$$
r' = r - D_X, \qquad z' = z - H - D_Z, \qquad d^2 = r'^2 + z'^2
$$

Lúc này bài toán chỉ còn là: **tay máy phẳng hai khâu $L_2$ và $L_3$ phải với tới điểm $(r', z')$ cách gốc một đoạn $d$.**

### 2.4 Bước 3: định lý cosin cho góc khuỷu tương đối

Tam giác $O\text{–}E\text{–}W$ có ba cạnh $L_2$ và $L_3$ và $d$. Áp dụng định lý cosin cho góc tương đối $\gamma = \varphi - \theta_2$ giữa hai khâu:

$$
d^2 = L_2^2 + L_3^2 + 2L_2L_3\cos\gamma
\quad\Rightarrow\quad
c = \cos\gamma = \frac{d^2 - L_2^2 - L_3^2}{2L_2L_3}
$$

- Nếu $|c| > 1$ thì điểm nằm ngoài tầm với (quá xa khi $d > L_2 + L_3$ hoặc quá gần khi $d < |L_2 - L_3|$) và code báo lỗi.
- Nếu $|c| \le 1$ thì có hai nghiệm $\gamma = \pm\arccos c$ ứng với hai cấu hình "khuỷu trên" và "khuỷu dưới".

Code chọn $\gamma = -\arccos c$ (tức là $\varphi - \theta_2 < 0$) vì đây là cấu hình duy nhất mà cơ cấu Mk2 thực hiện được. Lý do là giới hạn cơ khí $\varphi - \theta_2 \in [-145^\circ; -60^\circ]$ chỉ chứa góc âm. Do đó **IK của Mk2 có tối đa một nghiệm hợp lệ** và robot không bao giờ phải chọn giữa hai tư thế.

### 2.5 Bước 4: tìm $\theta_2$ và $\varphi$

Góc của đường thẳng $O \to W$ là $\operatorname{atan2}(z', r')$. Góc giữa cánh tay chính và đường $O \to W$ là $\beta = \operatorname{atan2}(L_3\sin\gamma,\ L_2 + L_3\cos\gamma)$. Suy ra:

$$
\boxed{\theta_2 = \operatorname{atan2}(z', r') - \operatorname{atan2}(L_3\sin\gamma,\ L_2 + L_3\cos\gamma),
\qquad \varphi = \theta_2 + \gamma}
$$

Code dùng $\operatorname{atan2}$ thay cho $\arctan$ vì $\operatorname{atan2}$ xét dấu của cả hai đối số và do đó trả về góc đúng góc phần tư trong toàn bộ khoảng $(-\pi; \pi]$.

### 2.6 Kiểm tra giới hạn trước khi gửi lệnh

Một nghiệm toán học đúng chưa chắc robot thực hiện được. Do đó `within_limits()` kiểm tra nghiệm theo ba lớp và IK báo lỗi nếu vi phạm bất kỳ lớp nào:

| Lớp | Giới hạn | Lý do |
|---|---|---|
| Góc khớp | $\theta_1 \in [-45^\circ; 45^\circ]$ và $\theta_2 \in [28{,}2^\circ; 125^\circ]$ và $\varphi \in [-57{,}1^\circ; 20^\circ]$ và $\varphi - \theta_2 \in [-145^\circ; -60^\circ]$ | Cận dưới của $\theta_2$ và $\varphi$ là điểm chặn cơ khí **đo trên tay thật** (J2 = 2030 µs và J3 = 830 µs, 2026-11-30). Các cận còn lại lấy từ kiểm tra va chạm giữa các chi tiết STL (`tools/check_assembly.py`) rồi lùi vào $\ge 2{,}5^\circ$ |
| Tầm lệnh actuator | `CTRL_BASE_DEG` $= (-90^\circ; 90^\circ)$ áp lên $g_b\theta_1$ và `CTRL_SHOULDER_DEG` $= (-59^\circ; 40^\circ)$ áp lên $\theta_2 - 90^\circ$ và `CTRL_ELBOW_DEG` $= (-55{,}3^\circ; 17{,}5^\circ)$ áp lên $\varphi$ | Tầm đế tương đương $\theta_1 \in [-45^\circ; 45^\circ]$. Tầm vai tương đương $\theta_2 \in [31^\circ; 130^\circ]$ và cận $31^\circ$ (J2 = 2000 µs) cách điểm chặn 2030 µs đúng 30 µs. Tầm khuỷu chặt hơn `PHI_LIM` nên giới hạn hiệu dụng của $\varphi$ là $[-55{,}3^\circ; 17{,}5^\circ]$ (hàm `phi_limits()`) và cận $-55{,}3^\circ$ (J3 = 850 µs) cách điểm chặn 830 µs đúng 20 µs. Cận cũ $-62{,}5^\circ$ (cho kệ 43 mm) vượt giới hạn thật nên kệ được nâng lên 65 mm |
| Tầm servo | $0^\circ \ldots 180^\circ$ sau khi qua `to_servo()` (góc danh nghĩa) | Firmware còn kẹp xung vào 500–2500 µs (`MG996R_PULSE_US`, [CHỌN]) và đếm số lần bị kẹp (`sat`) |

### 2.7 Ví dụ số: điểm kẹp nắp trên trạm cảm biến

Điểm kẹp là $\mathbf p = (279;\ 0;\ 81)$ mm (tâm kệ tại $x = 279$ mm và độ cao kẹp `CAP_GRASP_Z` = mặt kệ 65 mm + 16 mm = 81 mm). Tính từng bước:

| Bước | Phép tính | Kết quả |
|---|---|---|
| 1 | $r = \sqrt{279^2 + 0 - 0{,}48^2}$ | 279,000 mm |
| 1 | $\theta_1 = 0 - \operatorname{atan2}(0{,}48;\ 279)$ | $-0{,}099^\circ$ |
| 2 | $r' = 279 - 110$ và $z' = 81 - 94{,}25 - 0{,}5$ | $r' = 169{,}00$ mm và $z' = -13{,}75$ mm |
| 2 | $d = \sqrt{r'^2 + z'^2}$ | 169,56 mm |
| 3 | $c = (169{,}56^2 - 135^2 - 147^2)/(2\cdot135\cdot147)$ | $-0{,}2793$ |
| 3 | $\gamma = -\arccos(-0{,}2793)$ | $-106{,}22^\circ$ |
| 4 | $\operatorname{atan2}(z', r')$ và $\beta$ | $-4{,}65^\circ$ và $-56{,}35^\circ$ |
| 4 | $\theta_2 = -4{,}65^\circ + 56{,}35^\circ$ và $\varphi = \theta_2 + \gamma$ | $\theta_2 = 51{,}70^\circ$ và $\varphi = -54{,}51^\circ$ |
| Servo | `to_servo()` (góc danh nghĩa) | $(89{,}80^\circ;\ 51{,}70^\circ;\ 35{,}49^\circ)$ |
| Xung | `to_pulse()` | $(1489;\ 1778;\ 859)$ µs |

Nhận xét: $\theta_2 = 51{,}70^\circ$ còn cách cận hiệu dụng $31^\circ$ khoảng $20{,}7^\circ$ nhưng $\varphi = -54{,}51^\circ$ chỉ cách cận lệnh $-55{,}3^\circ$ khoảng $0{,}79^\circ$ (J3 = 859 µs so với 850 µs). Do đó điểm kẹp nắp là **tư thế sát giới hạn nhất** của cả chu trình (`summary.txt` ghi dự trữ 0,79°). Đây là lý do phải kiểm tra tư thế này trên robot thật sau cùng và đi xuống bằng các bước nhỏ (firmware `docs/chay_lan_dau.md` mục 2).

### 2.8 Kiểm chứng IK

Phép kiểm tra chuẩn cho IK là **khứ hồi**: chọn góc $\mathbf q$ → tính $\mathbf p = FK(\mathbf q)$ → tính $\mathbf q' = IK(\mathbf p)$ → so $\mathbf q'$ với $\mathbf q$. Em chạy 3840 bộ góc ngẫu nhiên hợp lệ và sai lệch lớn nhất là $8{,}9\times10^{-16}$ rad. Kết luận: công thức IK là nghịch đảo đúng của FK trên toàn bộ vùng làm việc.

Khi chuyển sang C++ thì phép kiểm tra tương tự được làm với **bộ vector chuẩn**: Python xuất ra các cặp $(\mathbf p, \mathbf q)$ và ESP32 (hoặc bản C++ chạy trên PC) phải cho cùng kết quả trong một sai số cho phép. Repo firmware đã làm đúng cách này cho bộ phân loại màu (`tools/colorcal/host_parity.cpp`).

---

## 3. Quỹ đạo double-S

### 3.1 Vì sao không gửi thẳng góc đích cho servo

IK chỉ cho biết **điểm đến**. Nếu gửi ngay góc đích thì servo sẽ quay hết tốc độ và dừng đột ngột. Khi đó nắp có thể văng khỏi kẹp và khung in 3D bị rung. Servo RC như MG996R có bộ điều khiển vị trí nằm bên trong và vi điều khiển chỉ gửi **góc đặt** mỗi 20 ms. Suy ra **chất lượng chuyển động phụ thuộc hoàn toàn vào chuỗi góc đặt** mà ESP32 sinh ra (đề cương mục 2.1).

Hãy so sánh hai cách sinh chuỗi góc đặt mà đề cương đưa ra:

- **M0 (đối chứng):** nội suy tuyến tính với vận tốc không đổi. Vận tốc nhảy bậc tại điểm đầu và điểm cuối và tại mỗi góc đổi hướng. Do đó gia tốc (đạo hàm của vận tốc) là một xung rất lớn và jerk (đạo hàm của gia tốc) **không bị chặn**.
- **M2 (đề xuất):** double-S. Vận tốc và gia tốc đều liên tục và jerk bị chặn bởi $j_{max}$. Đây là tiêu chí "quỹ đạo trơn hơn" trong đề cương.

**Jerk** là tốc độ thay đổi của gia tốc (đơn vị mm/s³). Lực tác dụng lên khung tỉ lệ với gia tốc. Do đó jerk lớn nghĩa là lực thay đổi đột ngột và chính sự thay đổi đột ngột này kích thích rung động của cơ cấu.

### 3.2 Định nghĩa: biên dạng 7 đoạn

Xét chuyển động một chiều đi quãng đường $L$ từ trạng thái đứng yên tới trạng thái đứng yên với ba giới hạn $v_{max}$ và $a_{max}$ và $j_{max}$. Ý tưởng của double-S là **điều khiển jerk** theo dạng bậc thang gồm tối đa 7 đoạn:

| Đoạn | Jerk $j(t)$ | Gia tốc | Vận tốc | Pha |
|---|---|---|---|---|
| 1 | $+j_{max}$ | tăng tuyến tính từ 0 | tăng dạng bậc 2 | Tăng tốc |
| 2 | 0 | giữ $a_{max}$ | tăng tuyến tính | Tăng tốc |
| 3 | $-j_{max}$ | giảm về 0 | tăng chậm dần tới $v_{max}$ | Tăng tốc |
| 4 | 0 | 0 | giữ $v_{max}$ | Chạy đều |
| 5 | $-j_{max}$ | giảm từ 0 xuống âm | giảm | Giảm tốc |
| 6 | 0 | giữ $-a_{max}$ | giảm tuyến tính | Giảm tốc |
| 7 | $+j_{max}$ | tăng về 0 | giảm tới 0 | Giảm tốc |

Lấy tích phân jerk một lần cho gia tốc dạng hình thang và lấy tích phân lần nữa cho vận tốc có **dạng chữ S** ở hai sườn. Pha tăng tốc và pha giảm tốc mỗi pha một chữ S nên biên dạng được gọi là **double-S**. Vị trí $s(t)$ là đa thức bậc 3 theo từng đoạn và do đó liên tục tới đạo hàm bậc hai.

### 3.3 Tính thời gian các pha

Với chuyển động nghỉ → nghỉ và giới hạn đối xứng thì có thể tính trực tiếp thời gian các pha (theo Biagiotti và Melchiorri, chương 3). Ký hiệu $T_j$ là thời gian một đoạn jerk và $T_a$ là thời gian cả pha tăng tốc (đoạn 1–3) và $T_v$ là thời gian chạy đều (đoạn 4).

**Trường hợp 1: đạt được cả $a_{max}$ và $v_{max}$.** Điều kiện đạt $a_{max}$ là $v_{max}\,j_{max} \ge a_{max}^2$. Khi đó:

$$
T_j = \frac{a_{max}}{j_{max}}, \qquad
T_a = T_j + \frac{v_{max}}{a_{max}}, \qquad
T_v = \frac{L}{v_{max}} - T_a
$$

Nếu $T_v \ge 0$ thì quãng đường đủ dài để chạy đều và tổng thời gian là $T = 2T_a + T_v$.

**Trường hợp 2: quãng đường ngắn và không đạt $v_{max}$** ($T_v < 0$). Khi đó bỏ đoạn chạy đều và tính lại pha tăng tốc:

$$
T_v = 0, \qquad T_a = \frac{T_j}{2} + \sqrt{\left(\frac{T_j}{2}\right)^2 + \frac{L}{a_{max}}}
$$

Nếu kết quả cho $T_a < 2T_j$ thì quãng đường còn ngắn hơn nữa và gia tốc cũng không đạt $a_{max}$. Khi đó $T_j = \sqrt[3]{L/(2j_{max})}$ và $T_a = 2T_j$.

Thư viện Ruckig mà sim dùng xử lý tổng quát hơn các công thức trên vì Ruckig chấp nhận cả vận tốc và gia tốc đầu và cuối khác 0. Nhưng với chuyển động nghỉ → nghỉ thì Ruckig cho cùng kết quả. Em đã so cả ba trường hợp với Ruckig (lấy mẫu 0,1 ms): $L = 40$ mm cho $T = 0{,}4167$ s (trường hợp 1) và $L = 15$ mm cho $T = 0{,}2562$ s (trường hợp 2) và $L = 1$ mm cho $T = 0{,}1022$ s (trường hợp 3). Sai lệch giữa công thức và Ruckig đều nhỏ hơn một chu kỳ lấy mẫu.

### 3.4 Ví dụ số: hạ kẹp thẳng đứng 40 mm

Đoạn hạ từ điểm phía trên ($z = 121$ mm) xuống điểm kẹp ($z = 81$ mm) có $L = 40$ mm. Giới hạn lấy theo `params.py` (`TRAJ_V` và `TRAJ_A` và `TRAJ_J`) và firmware nhận đúng các giá trị này qua `arm_config.h` được sinh tự động: $v_{max} = 150$ mm/s và $a_{max} = 1500$ mm/s² và $j_{max} = 30\,000$ mm/s³.

- Kiểm tra điều kiện: $v_{max}j_{max} = 4{,}5\times10^6 \ge a_{max}^2 = 2{,}25\times10^6$ nên đạt $a_{max}$.
- $T_j = 1500/30000 = 0{,}05$ s và $T_a = 0{,}05 + 150/1500 = 0{,}15$ s.
- $T_v = 40/150 - 0{,}15 = 0{,}1167$ s $\ge 0$ nên có chạy đều.
- $T = 2(0{,}15) + 0{,}1167 = 0{,}4167$ s.

Chạy `ruckig_1d(40, 150, 1500, 30000, 0.001)` cho $T = 0{,}417$ s và vận tốc lớn nhất 150,0 mm/s và gia tốc lớn nhất 1500,0 mm/s². Kết quả khớp với tính tay.

### 3.5 Hai không gian áp dụng double-S trong chu trình

Chu trình phân loại dùng double-S theo hai cách và mỗi cách phù hợp với một loại đoạn đường:

**(a) Đoạn thẳng trong không gian Descartes** (`line_move()`): dùng cho đoạn **hạ xuống** và **nhấc lên** tại trạm cảm biến và vùng vứt bỏ. Biến chạy là độ dài cung $s(t)$ dọc đoạn thẳng $\mathbf p_0 \to \mathbf p_1$:

$$
\mathbf p(t) = \mathbf p_0 + \frac{s(t)}{L}(\mathbf p_1 - \mathbf p_0)
$$

Mỗi 20 ms code tính $\mathbf p(t)$ rồi gọi IK. Lợi ích là đầu kẹp đi **đúng đường thẳng đứng** nên không quẹt vào nắp hay kệ. Nhưng mỗi mẫu đều phải gọi IK và kiểm tra giới hạn.

**(b) Không gian khớp có đồng bộ pha** (`joint_move()`): dùng cho các đoạn **di chuyển xa** như Home → trạm hoặc trạm → hộp đích. Ba khớp dùng chung một biên dạng double-S một chiều $\sigma(t)$ chạy từ 0 tới 1:

$$
\mathbf q(t) = \mathbf q_0 + \sigma(t)\,(\mathbf q_1 - \mathbf q_0)
$$

Chỉ cần IK ở hai đầu mút nên không phải gọi IK ở từng mẫu. Nhưng đường đi của đầu kẹp trong không gian là một đường cong và không phải đường thẳng. Do đó code kiểm tra riêng khe hở giữa đường cong này và các vật cản (hàm `clearance()`, kết quả ở Mục 4.6).

Hai cách (a) và (b) thật ra dùng **cùng một bộ sinh double-S một chiều** và chỉ khác nhau ở phép ánh xạ: cách (a) ánh xạ $s(t)$ lên đoạn thẳng rồi gọi IK còn cách (b) ánh xạ $\sigma(t)$ thẳng lên góc khớp. Đây cũng là cấu trúc mà firmware sẽ dùng trên ESP32.

### 3.6 Đồng bộ pha ba khớp

Nếu mỗi khớp chạy double-S với thời gian ngắn nhất của riêng nó thì khớp có quãng đường ngắn sẽ dừng trước còn khớp có quãng đường dài vẫn chạy. Khi đó đường đi của đầu kẹp bị "gãy" và khó dự đoán. Thư viện Ruckig có hai cách đồng bộ (Berscheid và Kröger 2021):

- **Đồng bộ thời gian** (`Synchronization.Time`): tính thời gian ngắn nhất $T_i$ của từng khớp rồi lấy $T = \max_i T_i$ và tính lại biên dạng của các khớp còn lại sao cho tất cả cùng xuất phát và cùng dừng tại $T$. Hình dạng biên dạng của mỗi khớp có thể khác nhau.
- **Đồng bộ pha** (`Synchronization.Phase`): ba khớp dùng chung **một** biên dạng $\sigma(t)$ như công thức ở Mục 3.5(b). Mỗi khớp $i$ đi quãng $|\Delta q_i|$ nên vận tốc của nó là $\dot q_i = \Delta q_i\,\dot\sigma$. Suy ra cả ba khớp cùng xuất phát và cùng đạt đỉnh và cùng dừng một cách tự nhiên và đường đi trong không gian khớp là một đoạn thẳng.

Code dùng **đồng bộ pha** (từ commit `dd1d03c`). Lý do là firmware chỉ cần một bộ sinh double-S một chiều và mô phỏng với firmware sinh ra cùng một quỹ đạo nên có thể đối chiếu từng mẫu. Giới hạn của $\sigma$ được suy từ khớp có quãng đường dài nhất:

$$
\dot\sigma_{max} = \min_i \frac{\omega_{max}}{|\Delta q_i|},\qquad
\ddot\sigma_{max} = \min_i \frac{\alpha_{max}}{|\Delta q_i|},\qquad
\dddot\sigma_{max} = \min_i \frac{j_{\omega,max}}{|\Delta q_i|}
$$

Ba khớp đang dùng chung một bộ giới hạn nên khớp có $|\Delta q_i|$ lớn nhất bị chặn ở cả ba đại lượng. Do đó đồng bộ pha **không làm chậm** chuyển động so với đồng bộ thời gian. Em đã chạy cả hai chế độ trên bốn đoạn của chu trình và thời gian trùng nhau (0,64 s và 1,74 s và 1,14 s và 1,52 s, đo với bố trí kệ 43 mm trước 2026-11-30). Nếu sau này mỗi khớp có giới hạn riêng thì đồng bộ pha có thể chậm hơn một chút.

### 3.7 Quy đổi giới hạn sang không gian khớp

Giới hạn trong `arm_config.h` có đơn vị mm/s nhưng khớp quay có đơn vị rad/s. Khi một khớp quay với vận tốc góc $\omega$ thì một điểm cách trục quay một khoảng $R$ chạy với vận tốc dài $v = \omega R$. Code chọn bán kính đặc trưng $R_{ref} = 280$ mm (gần bằng tầm với tại trạm cảm biến) và quy đổi:

$$
\omega_{max} = \frac{150}{280} = 0{,}536 \text{ rad/s},\quad
\alpha_{max} = \frac{1500}{280} = 5{,}36 \text{ rad/s}^2,\quad
j_{\omega,max} = \frac{30000}{280} = 107{,}1 \text{ rad/s}^3
$$

Đây là phép quy đổi **gần đúng** do lựa chọn thiết kế (`TRAJ_R_REF` gắn nhãn [CHỌN]). Nó chỉ chính xác cho một khớp quay riêng lẻ với cánh tay dài đúng 280 mm. Khi nhiều khớp quay cùng lúc thì vận tốc đầu kẹp là tổng hợp và có thể lớn hơn hoặc nhỏ hơn 150 mm/s. Thực tế đo được trước khi sửa là đầu kẹp chạy tới **178 mm/s** ở đoạn trạm → ngăn 1.

**Giãn thời gian để đầu kẹp không vượt giới hạn.** Do đó `joint_move()` làm thêm một bước. Sau khi giải với giới hạn khớp thì hàm `tool_peaks()` đo vận tốc và gia tốc và jerk lớn nhất của đầu kẹp dọc quỹ đạo (vận tốc tính đúng bằng $\dot{\mathbf p} = J(\mathbf q)\,\dot{\mathbf q}$ còn gia tốc và jerk là đạo hàm số với bước 0,5 ms). Sau đó code tính hệ số

$$
k = \max\!\left(1,\ \frac{v}{v_{max}},\ \sqrt{\frac{a}{a_{max}}},\ \sqrt[3]{\frac{j}{j_{max}}}\right)
$$

rồi giải lại với giới hạn khớp $(\omega_{max}/k,\ \alpha_{max}/k^2,\ j_{\omega,max}/k^3)$. Kết quả chính là quỹ đạo cũ chạy chậm đi $k$ lần theo thời gian ($\mathbf q(t/k)$) nên đường đi giữ nguyên còn vận tốc giảm $k$ lần và gia tốc giảm $k^2$ lần và jerk giảm $k^3$ lần. Ví dụ với bố trí kệ 43 mm thì đoạn trạm → ngăn 1 có $k = 1{,}186$ (do vận tốc quyết định) và thời gian tăng từ 1,127 s lên 1,336 s còn đoạn Home → trạm có $k = 1$ vì đầu kẹp chỉ đạt 92 mm/s. Sau khi sửa thì `summary.txt` ghi vận tốc đầu kẹp lớn nhất trên toàn chu trình là **150,0 mm/s**.

### 3.8 Rời rạc hóa 20 ms và kiểm tra khả năng của servo

Servo nhận một góc đặt mới mỗi chu kỳ xung 20 ms. Do đó quỹ đạo được **lấy mẫu** mỗi $T_s = 20$ ms và servo giữ góc đặt đó cho tới mẫu tiếp theo. Đường lệnh thực tế vì thế có dạng bậc thang nhỏ (đề cương đã ghi nhận đây là giới hạn của phép đo).

Một điều kiện cần là vận tốc lệnh không vượt khả năng của servo. Datasheet MG996R ghi 0,19 s/60° ở 4,8 V. Suy ra vận tốc không tải lớn nhất là $(\pi/3)/0{,}19 = 5{,}51$ rad/s. Mô phỏng ghi lại vận tốc lệnh lớn nhất của ba servo là $(1{,}07;\ 0{,}90;\ 0{,}93)$ rad/s (đã nhân tỉ số truyền 2 cho servo đế). Kết luận: quỹ đạo chỉ dùng khoảng 20% tốc độ không tải và còn dư địa lớn cho tải thật.

---

## 4. Chu trình phân loại

### 4.1 Bố trí và các tư thế then chốt

Chu trình ghép ba khối trên lại với cảm biến màu. Trước hết cần biết robot phải tới những điểm nào. Bảng dưới lấy trực tiếp từ `results/sort/summary.txt` (điểm công tác là tâm nắp khi kẹp):

| Tư thế | $\mathbf p$ (mm) | Góc servo (°) | Dự trữ tới giới hạn gần nhất |
|---|---|---|---|
| Trạm: điểm kẹp | (279; 0; 81) | (89,80; 51,70; 35,49) | 0,79° |
| Trạm: phía trên | (279; 0; 121) | (89,80; 64,76; 49,30) | 14,60° |
| Ngăn 3 (trắng): thả | (180,1; −104,0; 116) | (29,74; 87,97; 39,35) | 4,65° |
| Ngăn 2 (xanh lá): thả | (230,4; −133,0; 116) | (29,79; 67,52; 45,25) | 10,55° |
| Ngăn 1 (đỏ): thả | (280,6; −162,0; 116) | (29,83; 48,09; 57,39) | 14,92° |
| Vứt bỏ: phía trên | (268,5; 155,0; 121) | (149,82; 54,25; 55,48) | 15,09° |
| Vứt bỏ: thả | (268,5; 155,0; 66) | (149,82; 38,48; 39,91) | 5,21° |

Bố trí theo `params.py` mục 8: kệ cảm biến đặt thẳng trước robot, mặt kệ cao 65 mm (chân 62 mm và tấm mặt 3 mm, tấm mặt là bìa carton từ 2026-11-30). Hộp 3 ngăn nằm ở góc $-30^\circ$ (bên phải) và ngăn 1 (đỏ) xa robot nhất. Vùng vứt bỏ nằm ở góc $+30^\circ$ (bên trái) với tâm cách trục đế $r = 310$ mm. Độ rộng xung của từng tư thế nằm trong firmware `docs/chay_lan_dau.md` mục 2.

**Cách tính độ cao thả.** Yêu cầu là đáy nắp cách mặt trên hộp 50 mm. Khi kẹp thì đáy nắp thấp hơn điểm công tác $81 - 65 = 16$ mm. Suy ra:

$$
z_{thả,\,hộp} = 50 + 50 + 16 = 116 \text{ mm}, \qquad
z_{thả,\,vứt\,bỏ} = 0 + 50 + 16 = 66 \text{ mm}
$$

### 4.2 Máy trạng thái của chu trình

Chu trình được tổ chức thành một **máy trạng thái hữu hạn**. Mỗi trạng thái làm một việc và chỉ chuyển sang trạng thái kế tiếp khi điều kiện chuyển được thỏa. Cách tổ chức này dễ kiểm tra và cũng chính là cấu trúc mà firmware cần (`src/robot/sorter.cpp`).

```mermaid
stateDiagram-v2
    [*] --> Home: khởi động, mở kẹp
    Home --> ChoNap: tay ở Home
    ChoNap --> DoMau: mỗi 500 ms khi trạm trống
    DoMau --> ChoNap: NO_CAP, đặt k = 0
    DoMau --> XacNhan: GREEN / RED / WHITE / UNKNOWN
    XacNhan --> DoMau: k < 3, đo lại ngay
    XacNhan --> Gap: k = 3
    Gap --> Tha: tới trên trạm → hạ thẳng → đóng kẹp → nhấc thẳng
    Tha --> VeHome: tới điểm thả (hộp hoặc vùng vứt bỏ) → mở kẹp
    VeHome --> ChoNap: về Home
```

Mỗi lần ở trạng thái DoMau firmware chờ 300 ms rồi lấy trung bình 5 lần đọc. Bộ đếm $k$ tăng thêm 1 khi nhãn trùng lần đo trước và $|C - C_{trước}| \le 3\,\% \cdot C_{trước}$, nếu không thì $k = 1$ (`src/robot/sorter.cpp`, `STABLE_N = 3`, `STABLE_C_TOL = 0,03`). Mô phỏng chỉ đọc kênh C để phát hiện nắp rồi mới đo đầy đủ, nhưng quy tắc xác nhận giống firmware.

| Bước | Hành động | Loại quỹ đạo | Hàm trong `run_sort.py` |
|---|---|---|---|
| 1 | Ở Home và mở kẹp $40^\circ$ | — | `set_grip(GRIP_OPEN)` |
| 2 | Kiểm tra trạm mỗi 500 ms cho tới khi phát hiện có vật | — | `wait_for_cap()` |
| 3 | Đo màu, phân loại và chờ 3 phép đo liên tiếp ổn định (≈ 2,3 s) | — | `wait_for_cap()` và `classify()` |
| 4a | Home → phía trên trạm | Khớp, đồng bộ pha | `joint_move()` |
| 4b | Hạ thẳng 40 mm | Descartes | `line_move()` |
| 4c | Đóng kẹp (lệnh $15^\circ$) và chờ 0,5 s | — | `set_grip(GRIP_HOLD)` |
| 4d | Nhấc thẳng 40 mm | Descartes | `line_move()` |
| 5 | Tới điểm thả rồi mở kẹp và chờ 0,6 s | Khớp, đồng bộ pha (thêm đoạn hạ thẳng khi vứt bỏ) | `joint_move()` |
| 6 | Về Home | Khớp, đồng bộ pha | `joint_move()` |

### 4.3 Đo và phân loại màu

Thuật toán phân loại là bản sao chính xác của firmware (`colormath::classify()` trong `lib/ColorClassifier/ColorMath.h`) và tham số lấy từ `data/color/model.json` (đo trên trạm thật).

**(a) Phát hiện có vật bằng kênh C.** Kênh C (clear) đo tổng cường độ ánh sáng phản xạ. Khi trạm trống thì C xấp xỉ một giá trị nền $C_{empty} = 243{,}0$ (hiệu chỉnh 2026-11-30 trên mặt bìa carton, thấp hơn giá trị 258,0 của bản hiệu chỉnh 23/10 trên mặt mica). Khi có nắp thì ánh sáng phản xạ thay đổi rõ rệt. Do đó:

$$
|C - C_{empty}| < C_{margin} \;\Rightarrow\; \text{không có nắp (NO\_CAP)}
$$

Ngưỡng được đặt ở **giữa** độ dao động lớn nhất khi trạm trống và khoảng cách nhỏ nhất từ một nắp bất kỳ tới $C_{empty}$ (`tools/colorcal/colorcal.py`, hàm `fit_model()`):

$$
C_{margin} = \frac{\max|C_{trống} - C_{empty}| + \min|C_{nắp} - C_{empty}|}{2} = \frac{0{,}58 + 144{,}78}{2} = 72{,}7
$$

**(b) Lấy trung bình để giảm nhiễu.** Sau khi phát hiện vật thì hệ chờ `settle_ms` = 300 ms (đáp ứng yêu cầu chờ ≥ 200 ms) rồi đọc 5 lần cách nhau 120 ms và lấy trung bình. Lấy trung bình $n$ lần đọc độc lập làm giảm độ lệch chuẩn của nhiễu ngẫu nhiên khoảng $\sqrt n$ lần. Tổng thời gian một phép đo là $300 + 4\times120 = 780$ ms. Firmware cần 3 phép đo cho cổng ổn định ở (f) nên mô phỏng ghi trung bình 2,34 s từ lúc đặt nắp tới lúc ra quyết định.

**(c) Chuẩn hóa sắc độ.** Cường độ R, G, B phụ thuộc vào độ sáng của đèn và khoảng cách tới nắp. Nhưng **tỉ lệ** giữa chúng chủ yếu phụ thuộc vào màu. Do đó chuẩn hóa thành tọa độ sắc độ:

$$
r = \frac{R}{R+G+B}, \qquad g = \frac{G}{R+G+B}
$$

Thành phần thứ ba $b = 1 - r - g$ là phụ thuộc nên không cần dùng. Kết luận: mỗi phép đo trở thành một điểm trong mặt phẳng $(r, g)$ và gần như không đổi khi độ sáng thay đổi.

**(d) Phân loại theo tâm lớp gần nhất.** Mỗi màu có một **tâm lớp** là trung bình của 30 mẫu huấn luyện (hiệu chỉnh 2026-11-30, LED mức 3):

| Lớp | Tâm $(r, g)$ | $\bar d_k$ | $\sigma_k$ |
|---|---|---|---|
| Xanh lá | (0,2068; 0,4558) | 0,0019 | 0,0014 |
| Đỏ | (0,3813; 0,3178) | 0,0024 | 0,0013 |
| Trắng | (0,2674; 0,3808) | 0,0002 | 0,0001 |

Phép đo được gán cho lớp có tâm gần nhất theo khoảng cách Euclid $d_k = \sqrt{(r - r_k)^2 + (g - g_k)^2}$.

**(e) Loại bỏ vật lạ bằng ngưỡng $d_{max}$.** Bộ phân loại tâm gần nhất luôn trả về **một** lớp kể cả khi vật không thuộc lớp nào. Do đó cần thêm ngưỡng: nếu $\min_k d_k > d_{max}$ thì kết quả là UNKNOWN và nắp được đưa vào vùng vứt bỏ kèm dòng báo lỗi `# ERR UNKNOWN_COLOR` qua Serial. Ngưỡng lấy giá trị lớn hơn giữa quy tắc $3\sigma$ và một sàn tính từ khoảng cách giữa các tâm lớp:

$$
d_{max} = \max\left(\max_k\left(\bar d_k + 3\,\sigma_k\right),\ f\,\frac{D_{min}}{2}\right) = \max(0{,}0063;\ 0{,}0241) = 0{,}0241,\qquad f = 0{,}5
$$

Trong đó $\bar d_k$ và $\sigma_k$ là trung bình và độ lệch chuẩn của khoảng cách từ các mẫu lớp $k$ tới tâm lớp $k$ và $D_{min} = 0{,}0964$ là khoảng cách nhỏ nhất giữa hai tâm lớp (xanh lá–trắng). Quy tắc $3\sigma$ cho riêng $0{,}0063$ (lớp đỏ quyết định) vì 30 lần đặt nắp lúc hiệu chỉnh gần như giống hệt nhau nên $\sigma_k$ rất nhỏ, do đó ngưỡng này quá hẹp so với biến động của chu trình thật và nắp thật bị UNKNOWN. Sàn $f\,D_{min}/2$ khắc phục điều đó mà vẫn giữ các vùng chấp nhận tách rời, vì bán kính $d_{max}$ chỉ bằng $0{,}5$ lần nửa khoảng cách giữa hai tâm gần nhất nên không phép đo nào thuộc vùng chấp nhận của hai lớp cùng lúc (`tools/colorcal/colorcal.py`, `fit_model()`, `--dmax-frac`).

**Ví dụ số** (nắp 1 trong `summary.txt`): $R = 150{,}4$ và $G = 128{,}0$ và $B = 121{,}0$. Suy ra $r = 150{,}4/399{,}4 = 0{,}3766$ và $g = 0{,}3205$. Khoảng cách tới tâm đỏ là $0{,}0054 < d_{max}$ nên kết quả là **RED**.

**Đánh giá độc lập.** Trên tập kiểm tra 100 mẫu đo thật (`data/color/test.csv`, không dùng để huấn luyện) bộ phân loại đúng 100/100 (khoảng tin cậy 95% Wilson 96,3–100%) và 20 mẫu vật lạ đều bị xếp UNKNOWN. Chạy cùng tập này trên ESP32 cho cùng nhãn với Python ở 100/100 mẫu (`reports/color/report.md`, commit `07889a8`).

**(f) Cổng ổn định trước khi gắp.** Một phép đo lẻ có thể rơi vào lúc nắp đang được đặt xuống hoặc nhấc ra. Khi đó kênh C nằm giữa giá trị trạm trống và giá trị có nắp (ví dụ đo được $C = 356$ trong khi trạm trống $\approx 246$ và nắp đỏ $\approx 424$) và sắc độ bị pha trộn nên kết quả thường là UNKNOWN. Do đó firmware chỉ gắp khi **3 phép đo liên tiếp** cùng nhãn và kênh C lệch nhau không quá 3 %, trong lúc chờ in `# CHO ON DINH k/3`, còn một phép đo NO_CAP sẽ xóa chuỗi (`src/robot/sorter.cpp`, commit `a184696`). Cái giá là thêm khoảng $2 \times 0{,}78 = 1{,}56$ s mỗi chu trình.

### 4.4 Gắp: giữ nắp bằng ma sát

Gripper kẹp nắp từ hai bên. Nắp được giữ lại nhờ **lực ma sát** giữa mặt ngón và thành nắp. Điều kiện để nắp không trượt là tổng lực ma sát lớn hơn trọng lượng:

$$
\mu\, F_N \ge m g
$$

với $F_N$ là tổng lực pháp tuyến từ hai ngón. Mô phỏng ghi $F_N = 5{,}40$ N và hệ số ma sát giả định $\mu = 0{,}4$ **[GIẢ ĐỊNH]**. Suy ra lực ma sát tối đa là khoảng 2,16 N trong khi trọng lượng nắp chỉ là $0{,}0025 \times 9{,}81 = 0{,}025$ N. Hệ số an toàn khoảng 88 lần nên kết quả gắp **ít nhạy** với sai số của $\mu$.

**Vì sao lệnh kẹp là $15^\circ$ trong khi ngón chạm nắp ở $21{,}27^\circ$?** Servo RC giữ vị trí bằng một vòng điều khiển bên trong. Khi ngón bị nắp chặn lại thì tại thời điểm chạm còn sai lệch $21{,}27^\circ - 15^\circ = 6{,}27^\circ$ giữa góc đặt và góc thực. Ở trạng thái giữ ổn định thì mô phỏng ghi góc ngón là $20{,}29^\circ$ (`summary.txt` dòng "kep 20.29 do" và `caps.csv` cột `grip_deg`) vì tiếp xúc trong mô hình hơi lún. Do đó sai lệch thực tế khi giữ nắp là $20{,}29^\circ - 15^\circ = 5{,}29^\circ$. Sai lệch này vẫn lớn hơn ngưỡng bão hòa mô-men giả định $5^\circ$ (`SERVO_ERR_SAT_DEG`) nên servo ép ngón với mô-men lớn nhất và lực kẹp ổn định mà không cần cảm biến lực. Nhưng dự trữ chỉ còn $0{,}29^\circ$ và ngưỡng $5^\circ$ lại là **[GIẢ ĐỊNH]** vì nhà sản xuất không công bố bộ điều khiển bên trong servo. Do đó cần kiểm tra lực kẹp trên SG90 thật và có thể phải hạ lệnh kẹp xuống thấp hơn $15^\circ$.

### 4.5 Thả và về Home

Tại điểm thả thì kẹp mở về $40^\circ$ và chờ 0,6 s cho nắp rơi. Sau đó robot về Home bằng chuyển động khớp đồng bộ pha. Riêng đường thả vào vùng vứt bỏ có thêm một đoạn hạ thẳng vì điểm thả ở đó thấp hơn ($z = 66$ mm).

### 4.6 Kết quả mô phỏng

| Chỉ số | Kết quả | Nguồn |
|---|---|---|
| Nắp vào đúng ngăn | 9/9 với seed 0 (seed 1–3 cũng 9/9) | `summary.txt` |
| Có 2 vật lạ (`--foreign 2`) | 11/11 và 2 vật lạ vào vùng vứt bỏ | lần chạy `--foreign 2` |
| Tổng lực pháp tuyến khi kẹp | 5,40 N | `caps.csv` |
| Nắp trượt trong kẹp khi di chuyển | tối đa 0,17 mm | `summary.txt` |
| Khe hở nhỏ nhất tới thành hộp khi mang nắp | 50,0 mm | `summary.txt` |
| Vận tốc đầu kẹp lớn nhất trên quỹ đạo lệnh | 150,0 mm/s (giới hạn 150 mm/s) | `summary.txt` |
| Số chu kỳ có ngón chạm kệ/hộp/bàn | 0 | `summary.txt` |
| Từ lúc đặt nắp tới lúc ra quyết định | trung bình 2,34 s (3 phép đo xác nhận) | `summary.txt` |
| Thời gian một chu trình (đặt nắp → về Home) | trung bình 8,77 s (8,62–8,88 s); đường vứt bỏ 9,70 s | `summary.txt` và `caps.csv` |

Số liệu chạy ngày 2026-12-01 với MuJoCo 4.0.1 (bản cố định trong `requirements.txt` là 3.2.3 nên chữ số cuối có thể khác) và mặt kệ 65 mm. Nếu đo lại chiều cao mặt bìa carton khác 65 mm thì phải chạy lại.

---

## 5. Mô phỏng kiểm chứng điều gì và không kiểm chứng điều gì

Khi báo cáo cần phân biệt rõ hai loại kết luận. Loại thứ nhất **không phụ thuộc phần cứng** và đã được kiểm chứng chặt chẽ. Loại thứ hai **chỉ đúng trong phạm vi mô hình** và phải đo lại trên robot thật.

| Không phụ thuộc phần cứng (đã kiểm chứng) | Chỉ đúng trong phạm vi mô hình |
|---|---|
| FK và DH cho cùng kết quả (sai số $10^{-13}$ mm) | Tỉ lệ gắp thành công 9/9 |
| IK là nghịch đảo đúng của FK (sai số $10^{-16}$ rad) | Lực kẹp 5,40 N và độ trượt 0,17 mm |
| Biên dạng double-S tôn trọng $v_{max}$ và $a_{max}$ và $j_{max}$ | Độ võng khi kẹp (lệnh $z = 81$ mm nhưng thực tế 78,9 mm) |
| Bộ phân loại Python cho cùng ma trận nhầm lẫn với firmware (100/100) | Thời gian chu trình 8,77 s |

**Độ võng khi kẹp** cần được giải thích trong báo cáo. Servo trong mô hình là bộ điều khiển P có bão hòa mô-men. Bộ điều khiển P chỉ sinh mô-men khi có sai lệch vị trí. Do đó khi trọng lực kéo cánh tay xuống thì phải tồn tại một sai lệch tĩnh để sinh mô-men cân bằng trọng lực. Sai lệch này làm đầu kẹp thấp hơn lệnh khoảng 2,1 mm tại tư thế kẹp hiện tại (5,5 mm với kệ 43 mm cũ vì cánh tay phải chúc thấp hơn). Trên robot thật thì độ võng phụ thuộc vào servo thật cùng khối lượng thật của các chi tiết in và vì thế có thể khác.

Các giới hạn khác của mô hình (vật rắn tuyệt đối và không có độ rơ và vùng chết của servo và chỉ có va chạm ở tấm kẹp) đã được liệt kê trong `README.md` mục 11.

---

## 6. Thông số tạm thời và các điểm cần thống nhất trước khi nạp firmware

### 6.1 Thông số cần đo hoặc hiệu chuẩn

Công thức ở các Mục 1–4 **không thay đổi** khi chuyển sang robot thật. Chỉ các số dưới đây có thể thay đổi:

| Thông số | Giá trị hiện tại | Trạng thái | Cách xác định |
|---|---|---|---|
| Ánh xạ xung servo | Home (1486,7; 1368,9; 1480,5) µs và $k$ = (−24,2054; −10,6931; +11,3990) µs/độ | **Đã đo** 2026-11-30 | `fit_servo_cal.py` trên `measurements_v2.csv` |
| Cận dưới $\theta_2$ và $\varphi$ | $28{,}2^\circ$ và $-57{,}1^\circ$ (lệnh dừng ở $31^\circ$ và $-55{,}3^\circ$) | **Đã đo** (điểm chặn J2 = 2030 µs và J3 = 830 µs) | Đẩy từng khớp tới điểm chặn cơ khí |
| Độ rộng xung giới hạn MG996R | 500–2500 µs | [CHỌN], hãng không công bố | Firmware kẹp xung vào khoảng này và đếm `sat` |
| $H$ (độ cao vai) | 94,25 mm | Suy ra từ STL; độ cao Home đo được khớp mô hình (222 so với 222,2 mm) | Đo trên robot đã lắp |
| $D_Y$ (`GRIP_CENTER_Y`) | 0,48 mm | [GIẢ ĐỊNH] | Đo trên gripper thật |
| Chiều cao mặt kệ | 65 mm (thiết kế: chân 62 mm và tấm mặt 3 mm) | Chưa đo lại sau khi đổi tấm mặt sang bìa carton | Đo rồi sửa `SHELF_THICKNESS` hoặc `SHELF_LEG_HEIGHT` |
| Lực giữ nắp ở `GRIP_HOLD_DEG` = 15° | — | Chưa kiểm chứng trên SG90 thật | Gắp thử bằng `ARM SORT` |
| Hệ số ma sát $\mu$ | 0,4 | [GIẢ ĐỊNH] | Ít ảnh hưởng (hệ số an toàn ~88) |
| Ngưỡng bão hòa servo | $5^\circ$ | [GIẢ ĐỊNH] | Đo đáp ứng bước của servo |

### 6.2 Chỗ firmware và sim từng ghi khác nhau (đã xử lý)

Khi đối chiếu `include/arm_config.h` (firmware, commit `a172b69`) với `params.py` (sim) thì có ba thông số khác nhau như bảng dưới. Ngày 12/11/2026 chỗ lệch này đã được xử lý bằng cách cho `params.py` làm **nguồn duy nhất**. Script `tools/export_arm_config.py` trong repo sim (commit `dd1d03c`) sinh lại toàn bộ `arm_config.h` (firmware commit `c27fc69`) và lệnh `python tools/export_arm_config.py --check` báo khi header đã cũ. Do đó firmware hiện dùng đúng cột `params.py`. Bảng dưới được giữ lại để biết giá trị cũ:

| Thông số | `arm_config.h` cũ (`a172b69`) | `params.py` (= `arm_config.h` hiện tại) | Ghi chú |
|---|---|---|---|
| Độ cao vai | `SHOULDER_HEIGHT` = 93,3 mm (ghi là "TẠM") | `H_SHOULDER` = 94,25 mm | Lệch 0,95 mm và trực tiếp làm lệch $z$ của đầu kẹp |
| Cận dưới $\theta_2$ | `THETA2_MIN` = 35° | `THETA2_LIM` = 42,5° | Sim chặt hơn vì đã kiểm tra va chạm với STL |
| Góc tương đối khuỷu | `ELBOW_MIN/MAX` = (−160°; −70°) | `REL_LIM` = (−145°; −60°) | Hai tầm khác nhau rõ rệt |

Firmware giờ đã khớp với mô phỏng. Từ 2026-11-30 cận dưới $\theta_2$ và $\varphi$ được thay bằng số đo trên tay thật ($28{,}2^\circ$ và $-57{,}1^\circ$) nên giá trị `THETA2_LIM` = 42,5° trong bảng chỉ còn là giá trị lịch sử của ngày 12/11. $H$ vẫn suy từ STL nên nếu đo lại được thì sửa `params.py` và chạy lại script xuất.

---

## 7. Câu hỏi tự kiểm tra

1. Vì sao servo khuỷu của Mk2 đặt góc **tuyệt đối** $\varphi$ chứ không đặt góc tương đối $\varphi - \theta_2$? Hình bình hành nào tạo ra tính chất này?
2. Vì sao Mk2 chỉ cần 3 biến khớp mà vẫn gắp được nắp ở mọi vị trí trong vùng làm việc? Tính chất nào của cụm kẹp cho phép điều này?
3. Trong IK nếu $c = \cos\gamma = 1{,}05$ thì điều gì đã xảy ra với điểm đích?
4. Vì sao IK của Mk2 chỉ có tối đa một nghiệm hợp lệ trong khi bài toán hai khâu phẳng thường có hai nghiệm?
5. Tính lại $T$ của double-S cho quãng đường $L = 15$ mm với cùng giới hạn. Có đạt $v_{max}$ không? (Đáp số để tự kiểm tra ở Mục 3.3.)
6. Khi nào nên dùng đoạn thẳng Descartes và khi nào nên dùng chuyển động khớp đồng bộ? Mỗi cách đổi lấy điều gì?
7. Vì sao phải chuẩn hóa $r = R/(R+G+B)$ thay vì dùng trực tiếp $R$ và $G$?
8. Nếu bỏ ngưỡng $d_{max}$ thì một vật màu xanh dương sẽ bị xếp vào đâu?
9. Lệnh kẹp $15^\circ$ thấp hơn góc chạm $21{,}27^\circ$. Nếu đặt lệnh kẹp đúng bằng $21{,}27^\circ$ thì điều gì xảy ra với lực kẹp?
10. Kết quả nào trong Mục 4.6 có thể thay đổi trên robot thật và vì sao?
11. Vì sao $d_{max}$ theo quy tắc $3\sigma$ lại quá hẹp khi 30 mẫu huấn luyện gần như giống hệt nhau, và vì sao sàn $0{,}5\,D_{min}/2$ vẫn không làm hai lớp chồng lấn?
12. Một phép đo lúc nắp đang được đặt xuống cho $C = 356$. Cổng ổn định 3 phép đo xử lý phép đo này như thế nào?

---

## 8. Nguồn và tài liệu tham khảo

### 8.1 Code và dữ liệu (để kiểm chứng từng con số)

- Repo mô phỏng [NithanNguyen/eezybot_mk2_sim](https://github.com/NithanNguyen/eezybot_mk2_sim) (nhánh `main`, commit `047691f`): `mk2_kinematics.py` và `params.py` và `trajectories.py` và `run_sort.py` và `sort_scene.py` và `tools/export_arm_config.py` và `tools/check_sort_layout.py` và `color_sim.py` và `assets/docs/sorting-task.md`. Kết quả `run_sort.py --seed 0` chạy lại ngày 2026-12-01.
- Repo firmware [NithanNguyen/eezybot_mk2_robot](https://github.com/NithanNguyen/eezybot_mk2_robot) (commit `72c6216`): `include/arm_config.h` (sinh từ `params.py`) và `lib/ColorClassifier/ColorMath.h` và `src/robot/sorter.h`/`sorter.cpp` (cổng ổn định) và `tools/colorcal/colorcal.py` (hàm `fit_model()`) và `data/color/model.json` và `data/color/test.csv` và `reports/color/report.md` (hiệu chỉnh màu 2026-11-30, commit `07889a8`) và `docs/hieu_chuan_lai.md` và `tools/servo_cal/` (hiệu chuẩn servo, commit `4340ebe`).
- Đề cương đồ án `De_cuong_CE212_Tay_may_3DOF` (mục 2, mục 4.1, mục 4.3 và mục 5).
- Các phép kiểm chứng số trong tài liệu (DH so với FK, IK khứ hồi, $\det J$, thời gian double-S 40 mm) được em chạy lại trực tiếp trên code sim khi soạn tài liệu này.

### 8.2 Sách và bài báo

1. J. J. Craig (2005). *Introduction to Robotics: Mechanics and Control*, 3rd ed. Pearson Prentice Hall. Chương 3 (động học thuận và quy ước DH) và chương 4 (động học ngược) và chương 5 (Jacobian).
2. K. M. Lynch, F. C. Park (2017). *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press. Chương 4 (động học thuận) và chương 6 (động học ngược) và chương 9 (sinh quỹ đạo). Bản PDF miễn phí: <http://modernrobotics.org>.
3. L. Biagiotti, C. Melchiorri (2008). *Trajectory Planning for Automatic Machines and Robots*. Springer. Chương 3 (quỹ đạo double-S và công thức thời gian các pha).
4. L. Berscheid, T. Kröger (2021). *Jerk-limited Real-time Trajectory Generation with Arbitrary Target States*. Robotics: Science and Systems XVII. DOI: [10.15607/RSS.2021.XVII.015](https://doi.org/10.15607/RSS.2021.XVII.015). Đây là bài báo của thư viện Ruckig.
5. daGHIZmo. *EEZYbotARM Mk2*. Thingiverse thing:1454048. <https://www.thingiverse.com/thing:1454048>.
6. TowerPro. *MG996R* (thông số tốc độ 0,19 s/60° ở 4,8 V). <https://towerpro.com.tw/product/mg996r/>.

> **Ghi chú về nguồn sách.** Số chương ở mục 8.2 em ghi theo hiểu biết về cấu trúc các cuốn sách này và chưa mở lại sách trong lúc soạn. Công thức double-S ở Mục 3.3 em đã kiểm chứng bằng số với Ruckig cho cả ba trường hợp nhưng anh nên đối chiếu lại với chương 3 của Biagiotti và Melchiorri trước khi trích dẫn vào báo cáo.
