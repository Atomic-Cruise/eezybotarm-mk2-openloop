# Robot Magician (EEZYbotARM MK2) 4 DOF – điều khiển vòng hở

- Vi điều khiển: Arduino Mega2560, giao tiếp với GUI Python qua USB Serial 115200

| Khớp | Cơ cấu chấp hành | STEP | DIR | Công tắc home (NO) |
|---|---|---|---|---|
| 1 – đế | NEMA17 + 2M542 | 47 | 46 | 29 |
| 2 – tay trên | NEMA17 + TB6600 | 45 | 44 | 30 |
| 3 – cẳng tay (hình bình hành) | NEMA17 + TB6600 | 43 | 42 | 31 |
| 4 – xoay khâu cuối | servo MG90S | chân 32 | | |
| Đầu kẹp | servo MG90S | chân 33 | | |

| Thiết bị ngoài | Chân Mega | Ghi chú |
|---|---|---|
| Băng tải (relay/driver) | 37 | HIGH = chạy (`CONVEYOR_ACTIVE_HIGH`) |
| Cảm biến hồng ngoại phát hiện vật (NPN, NO) | 38 | Có vật → kéo xuống GND (INPUT_PULLUP) |
| Nút START (NO) | 28 | Chân kia nối GND |
| Nút STOP (NO) | 27 | Chân kia nối GND |
| Nút HOME (NO) | 26 | Chân kia nối GND |

Driver đặt 3200 xung/vòng, 1.5 A; tỉ số truyền 4,5 → 40 xung/độ (trước đây dùng tỉ số 5 → 44,4 xung/độ).
STEP−/DIR− nối GND Mega; ENA chưa nối (driver luôn bật).

```
Code1OpenLoop/
├── platformio.ini          cấu hình build + thư viện (AccelStepper, Servo)
├── include/
│   ├── Config.h            ★ chân nối, vi bước, tỉ số truyền, giới hạn khớp, servo
│   ├── Kinematics.h        động học thuận/nghịch (theo bảng DH)
│   ├── RobotArm.h          điều khiển động cơ, lập quỹ đạo đồng bộ
│   ├── Station.h           nút START/STOP/HOME, băng tải, cảm biến vật
│   └── CommandParser.h     giao thức lệnh Serial
├── src/
│   ├── main.cpp
│   ├── Kinematics.cpp
│   ├── RobotArm.cpp
│   ├── Station.cpp
│   └── CommandParser.cpp
└── gui/
    ├── app.py              giao diện (chạy file này)
    ├── kinematics.py       động học (giống firmware) + vẽ 3D theo ma trận DH
    ├── serial_link.py      kết nối COM + bộ mô phỏng
    ├── vision.py           camera, nhận màu + hình, hiệu chuẩn pixel → mm
    ├── autosort.py         trình tự phân loại tự động + file cấu hình
    ├── sort_window.py      cửa sổ Camera – Phân loại
    └── requirements.txt
coordinates/
    ├── toado_ophanloai.json    6 ô phân loại (điểm dạy)
    └── cauhinh_phanloai.json   cấu hình phân loại, điểm gắp/chờ, hiệu chuẩn camera
```

## 1. Nạp firmware

1. Sửa `include/Config.h` cho đúng phần cứng (xem mục 3).
2. PlatformIO: **Build** rồi **Upload** (hoặc `pio run -t upload`).

## 2. Chạy giao diện

```
cd gui
pip install -r requirements.txt
python app.py
```

Khi chưa kết nối, GUI chạy ở chế độ **MÔ PHỎNG** để thử. Chọn cổng COM → **Kết nối**.

> **Vận hành hệ thống:** bật nguồn thì hệ thống ở trạng thái **DỪNG**: băng tải tắt,
> robot từ chối mọi lệnh chạy (`ERR NOT_STARTED`).
> - **START** (nút cứng chân 28 hoặc nút trên GUI): băng tải chạy, robot được phép hoạt động.
> - Cảm biến phát hiện vật → chỉ dừng băng tải; hết vật (liên tục 300 ms) → băng tải chạy lại.
> - **STOP** (nút cứng chân 27 hoặc nút trên GUI): dừng toàn bộ, kể cả khi robot đang homing.
>   Nếu lúc đó robot đang chạy dở thì phải homing lại; nếu robot đang đứng yên thì giữ vị trí.
> - **HOME** (nút cứng chân 26): chạy homing bằng công tắc, chỉ khi đã START và robot đang rảnh.
>
> Trong chế độ mô phỏng, gõ `SIMOBJ 1` / `SIMOBJ 0` ở Console để giả lập cảm biến có / hết vật.

> **Homing bắt buộc:** mỗi lần cấp nguồn hoặc mở cổng COM (Mega tự reset), robot
> chưa biết vị trí và sẽ từ chối lệnh chạy (`ERR NOT_HOMED`). Bấm **Homing (công tắc)**:
> khớp 2 + 3 quay chiều âm cùng lúc tới công tắc, quay ngược lại `HOME_OFFSET_DEG`,
> sau đó tới khớp 1. Cuối cùng servo khớp 4 về góc giữa (`SERVO4_CENTER`) và đầu kẹp
> mở ra (`HOME_GRIP`). Kết thúc ở HOME (θ = 0, −120, 120, 0: tay trên ngả ra sau 30°,
> cẳng tay nằm ngang). Nếu đang chạy mà chạm công tắc, robot dừng ngay và phải homing lại.

Chức năng: điều khiển từng khớp (thanh trượt / jog), điều khiển theo tọa độ X Y Z Yaw
(IK), tay kẹp, tốc độ, dạy điểm & chạy lại chuỗi (lưu/mở file JSON), console gửi lệnh
tay, mô hình 3D (xanh = thực tế, cam = đích). Phím **Esc** = dừng khẩn cấp.

## 2b. Camera – phân loại tự động

Webcam USB cắm vào PC, đặt cố định nhìn **thẳng từ trên xuống** chỗ vật dừng trên băng tải.
Vật: 3 màu (đỏ, vàng, xanh dương) × 2 hình (hộp vuông, trụ tròn **đặt đứng**). Nền băng tải
không được có màu đỏ / vàng / xanh. Bấm **📷 Camera / Phân loại** trong khung "Hệ thống".

Cấu hình lưu ở `coordinates/cauhinh_phanloai.json` (bấm "Sửa cấu hình…" rồi "Tải lại"):

| Khóa | Ý nghĩa |
|---|---|
| `bins_file`, `bin_map` | File 6 ô phân loại (trong `coordinates/`) và loại vật → số thứ tự ô (1–6) |
| `pick`, `wait_q` | Điểm gắp (X Y Z yaw) và điểm chờ – dạy bằng nút trong cửa sổ Camera |
| `approach_dz`, `z_travel` | Hạ xuống vật từ Z+approach_dz; độ cao di chuyển giữa băng tải và ô |
| `retract_dx` | Kẹp xong thì vừa nâng lên `z_travel` vừa lùi X về phía đế bấy nhiêu mm (θ2 giảm, θ3 tăng) trong một lần chạy, rồi mới xoay sang ô, để đầu kẹp tránh cảm biến; 0 = nâng thẳng đứng |
| `grip_open`, `grip_close` | % độ mở kẹp khi nhả / khi kẹp vật (chỉnh theo kích thước vật) |
| `settle_ms`, `capture_frames` | Chờ vật đứng yên; số khung hình bỏ phiếu nhận dạng |
| `max_offset_mm` | Vật cách điểm gắp đã dạy quá mức này thì không gắp |
| `vision.hsv` | Ngưỡng HSV từng màu (H 0–179 của OpenCV); đỏ có 2 dải |
| `vision.box_ell_err_min` | Ngưỡng phân biệt hình theo "lệch elip": ≥ ngưỡng là hộp (≈ 0,045–0,095), nhỏ hơn là trụ (≈ 0,005–0,04). Mặc định 0,042 |
| `vision.min_area`, `vision.roi` | Diện tích nhỏ nhất (px²); vùng nhận dạng: đa giác `[[x, y], …]` (chọn bằng nút **Chọn vùng nhận dạng (4 điểm)** rồi bấm vào 4 chấm mốc trên băng tải) hoặc chữ nhật `[x, y, w, h]`; `null` = cả ảnh |
| `vision.roi_margin` | Tâm vật phải nằm trong vùng ít nhất bấy nhiêu px (mặc định 12) – để bỏ qua chính các chấm mốc ở đỉnh vùng |

Các bước chuẩn bị (làm một lần):
1. **START** hệ thống, **Homing**, mở camera trong cửa sổ Camera.
2. **Điểm chờ:** jog robot ra ngoài khung hình camera → "Ghi điểm CHỜ".
3. **Điểm gắp:** đặt vật tại chỗ dừng, jog đầu kẹp tới đúng vị trí kẹp (đúng độ cao) → "Ghi điểm GẮP".
4. **Hiệu chuẩn** (để robot gắp đúng khi vật lệch): với ≥ 4 vị trí trải đều vùng gắp:
   robot ở điểm chờ, đặt 1 vật → "① Chụp tâm vật"; jog đầu kẹp tới tâm vật → "② Ghi tọa độ robot".
   Chưa đủ 4 điểm thì robot luôn gắp tại điểm gắp đã dạy.
5. Xem số "lệch elip" hiện dưới khung hình để chỉnh `box_ell_err_min`, chỉnh `hsv` nếu nhận sai màu.

Chạy: bấm **▶ Bắt đầu**. Mỗi lần cảm biến báo có vật (băng tải đã tự dừng) → chờ vật đứng yên →
chụp 5 khung hình, bỏ phiếu màu + hình → gắp (hộp: xoay đầu kẹp theo cạnh hộp) → thả vào ô →
về điểm chờ. Hết vật thì băng tải tự chạy lại. Esc, STOP hệ thống hoặc lỗi bất kỳ đều dừng phân loại.

Tự kiểm tra xử lý ảnh không cần camera: `cd gui; python vision.py`.

## 3. Hiệu chỉnh `Config.h` (bắt buộc trước khi chạy thật)

Các mục đánh dấu `[CẦN ĐO]` trong file:

| Thông số | Ý nghĩa |
|---|---|
| `HOME_OFFSET_DEG` | Góc quay ngược lại sau khi chạm công tắc để tới HOME (độ khớp; khớp 3 tính theo góc cẳng tay so với phương ngang) |
| `DIR_INVERT` | Đảo nếu khớp quay ngược chiều dương của bảng DH |
| `SERVO4_CENTER`, `SERVO4_DIR` | Góc servo khi đầu kẹp thẳng hàng (θ4 = 0) và chiều quay |
| `FOREARM_MIN/MAX`, `JOINT_MIN/MAX[2]` | Giới hạn cẳng tay – **sửa cả trong `gui/kinematics.py`** |
| `MAX_SPEED_DEG` | Mặc định 30/25/25 °/s – giới hạn bởi tốc độ phát xung của AccelStepper |

Chiều dương các khớp (theo bảng DH): θ1 quay ngược chiều kim đồng hồ nhìn từ trên;
θ2 = −90° là tay trên thẳng đứng, tăng θ2 thì tay ngả về trước/xuống;
θ2+θ3 = 0 là cẳng tay nằm ngang, dương là chúc xuống; yaw = θ1 − θ4.

Cách kiểm tra: tốc độ 10–20 %, jog từng khớp ±5° trong GUI và so với robot thật.

## 4. Giao thức Serial (115200, mỗi lệnh kết thúc bằng `\n`)

| Lệnh | Mô tả |
|---|---|
| `MOVJ t1 t2 t3 [t4]` | Chạy tới góc khớp (độ) |
| `MOVP x y z [yaw]` | Chạy tới tọa độ (mm, độ); IK tính trên Arduino |
| `GRIP p` | Độ mở kẹp 0–100 % |
| `HOME` · `SETHOME` · `HOMING` | Về HOME · gán vị trí hiện tại là HOME · homing bằng công tắc |
| `SPEED [p]` | Tốc độ 1–100 % |
| `STOP` hoặc `!` | Dừng khẩn (`!` có hiệu lực ngay) |
| `ENABLE 0/1` | Tắt/bật driver động cơ bước |
| `SYS 0/1` | STOP / START hệ thống (giống nút cứng) |
| `STAT` hoặc `?` | Trạng thái |
| `IK x y z yaw` · `FK t1 t2 t3 t4` | Tính thử, không chạy |

Phản hồi: `OK <lệnh>`, `ERR <mã>`, `DONE` (khi chuyển động xong), và
`STAT t1 t2 t3 t4 x y z yaw grip busy enabled speed homed started conveyor object`
(gửi mỗi 100 ms khi đang chạy, và khi băng tải / cảm biến / trạng thái hệ thống đổi),
`ERR LIMIT_HIT_J<n>` khi chạm công tắc lúc đang chạy, `ERR NOT_STARTED` khi chưa START,
`INFO HOMING...`, `INFO SYSTEM_START`, `INFO SYSTEM_STOP`.
Có thể thử lệnh trực tiếp bằng Serial Monitor của PlatformIO.
