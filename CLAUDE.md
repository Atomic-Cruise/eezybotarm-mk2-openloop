# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Dự án

Điều khiển vòng hở robot EEZYbotARM MK2 ("Magician") 4 bậc tự do. Gồm hai phần, giao tiếp qua USB Serial 115200 baud:

- **Firmware** (PlatformIO, Arduino Mega2560, thư mục `src/` + `include/`): khớp 1–3 dùng động cơ bước NEMA17 (thư viện AccelStepper, driver STEP/DIR 2M542/TB6600). Khớp 4 và đầu kẹp dùng servo MG90S.
- **GUI** (`gui/`, Python + Tkinter + matplotlib vẽ 3D nhúng): gửi lệnh ASCII và đọc phản hồi. Có sẵn bộ mô phỏng firmware.

Chú thích code, chuỗi giao diện và README đều viết bằng tiếng Việt. Giữ nguyên phong cách này khi sửa code.

## Quy tắc làm việc và Ranh giới an toàn

- **Ngôn ngữ:** Luôn trao đổi, giải thích và tóm tắt thay đổi với người dùng bằng **tiếng Việt**.
- **Kiểm tra sau khi sửa:** Khi sửa firmware, chạy `pio run` để kiểm tra lỗi biên dịch. Khi sửa động học hoặc giới hạn khớp, chạy `python kinematics.py` trong thư mục `gui/` và đảm bảo đồng bộ cả hai phía C++ và Python.

## Lệnh thường dùng

```powershell
# Firmware (upload_port cố định trong platformio.ini)
pio run                      # build
pio run -t upload            # nạp chương trình
pio device monitor           # Serial Monitor (đã bật echo + send_on_enter); gõ thử HELP, STAT, HOMING

# GUI: phải chạy trong thư mục gui/ vì các module import trực tiếp (import kinematics)
cd gui
pip install -r requirements.txt
python app.py                # chạy ở chế độ MÔ PHỎNG cho tới khi kết nối cổng COM

# Tự kiểm tra động học: so công thức FK rút gọn với chuỗi ma trận DH đầy đủ, và kiểm tra IK(FK(q)) trên 2000 tư thế ngẫu nhiên
cd gui; python kinematics.py
```

Dự án không có bộ unit test (`test/` chỉ có file README mẫu của PlatformIO).

## Kiến trúc: các điểm liên quan nhiều file

**Hằng số bị lặp lại, phải giữ đồng bộ.** Thông số DH, giới hạn khớp (`JOINT_MIN/MAX`, `FOREARM_MIN/MAX`), `HOME_Q`/`HOME_GRIP` và ánh xạ servo khớp 4 (`SERVO4_CENTER/DIR/MIN/MAX`) nằm ở cả [include/Config.h](include/Config.h) và [gui/kinematics.py](gui/kinematics.py). FK/IK được viết hai lần với cùng công thức: [src/Kinematics.cpp](src/Kinematics.cpp) và `gui/kinematics.py`. `SimLink.VMAX` trong [gui/serial_link.py](gui/serial_link.py) lấy theo `MAX_SPEED_DEG`. Sửa một bên thì phải sửa cả bên kia.

**Giao thức Serial được cài ở ba nơi.** Đó là firmware [src/CommandParser.cpp](src/CommandParser.cpp), bộ mô phỏng `SimLink._handle` trong [gui/serial_link.py](gui/serial_link.py), và phần đọc phản hồi `_handle_line`/`_on_stat` trong [gui/app.py](gui/app.py).
- Các trường của dòng `STAT` được đọc theo vị trí (`t1 t2 t3 t4 x y z yaw grip busy enabled speed homed started conveyor object`), nên thêm trường thì phải sửa cả ba nơi.
- Các phản hồi gồm `OK <lệnh>`, `ERR <mã>`, `DONE` (gửi một lần khi chuyển động xong), `INFO ...`, `READY ...`, `ERR LIMIT_HIT_J<n>` và `ERR NOT_STARTED`. GUI dựa vào `INFO HOMING...` để khóa lệnh khi homing được bắt đầu từ nút cứng. Danh sách lệnh đầy đủ xem ở [include/CommandParser.h](include/CommandParser.h).
- `!` được xử lý theo từng byte, không cần `\n`, và dừng khẩn ngay lập tức. `SerialLink.send` gửi `!` không kèm `\n`.

**Góc khớp và góc động cơ (cơ cấu hình bình hành).** Khi `JOINT3_COUPLED=1`, động cơ bước 3 điều khiển góc tuyệt đối của cẳng tay θ2+θ3, không phải θ3 theo DH. Việc chuyển đổi chỉ nằm trong `RobotArm::jointsToMotors` / `currentJoints`. Góc lùi sau homing của khớp 3 cũng tính theo θ2+θ3. Quy ước chiều: θ2 = −90° là tay trên thẳng đứng, θ2+θ3 = 0 là cẳng tay nằm ngang (dương là chúc xuống), yaw = θ1 − θ4.

**Chuyển động đồng bộ ([src/RobotArm.cpp](src/RobotArm.cpp)).**
- `moveJoints` lập một biên dạng hình thang cho quãng đường chuẩn hóa từ 0 đến 1. Nó lấy vmax/amax chuẩn hóa nhỏ nhất trong các khớp có chạy, kể cả servo J4.
- Mỗi động cơ bước được đặt `setMaxSpeed(dist*V)` / `setAcceleration(dist*A)`, nhờ đó mọi khớp kết thúc cùng lúc. Servo J4 chạy theo cùng `Profile::s(t)` trong `update()`, cập nhật mỗi 10 ms. Đầu kẹp chạy tuyến tính, có thời gian riêng.
- Các hàm lệnh trả về `const char*`: `nullptr` là OK, ngược lại là chuỗi mã lỗi được in thẳng ra thành `ERR <mã>`.

**Ràng buộc thời gian trên Mega:**
- `loop()` không được chặn. Xung STEP chỉ được phát từ `steppers_[i].run()` trong `RobotArm::update()`.
- `STAT` định kỳ chỉ được gửi khi `Serial.availableForWrite() > 100`, và bộ đệm TX/RX đã được tăng trong `platformio.ini`. Cả hai để việc gửi Serial không làm nghẽn xung STEP.
- AccelStepper phát tối đa khoảng 4000 xung/s cho cả ba động cơ. Vì vậy `MAX_SPEED_DEG` để quanh 30°/s (tỉ số truyền 4,5 → 40 xung/độ).
- `presetDir()` ghi DIR rồi chờ `DIR_SETUP_US` trước xung STEP đầu tiên, vì driver cách ly quang cần điều này. Khi thêm đường chuyển động mới cũng phải làm như vậy.

**Homing và an toàn vòng hở:**
- `runHoming()` chạy kiểu chặn: khớp 2 + 3 tìm công tắc cùng lúc, sau đó tới khớp 1 (`HOMING_STAGES`), cuối cùng servo J4 về giữa và kẹp mở (không chặn). Trong lúc homing, firmware không gửi STAT và chỉ dừng được bằng byte `!` (đọc qua `Serial.peek`) hoặc nút STOP (qua `RobotArm::setAbortCheck`, callback này cũng gọi `Station::update()` để băng tải vẫn hoạt động). GUI tự khóa các lệnh khác cho tới khi nhận STAT sau DONE/ERR.
- Khi bật `REQUIRE_HOMING`, mỗi lần reset các lệnh chạy đều bị từ chối với `NOT_HOMED`. Mở cổng COM làm Mega reset qua DTR, GUI chờ khoảng 3 s rồi mới gửi STAT.
- `HOMING` hoặc `SETHOME` sẽ đặt `homed_`. Nếu đang chạy về phía công tắc mà chạm công tắc, robot dừng khẩn và xóa `homed_`.

**Hệ thống băng tải và nút nhấn ([src/Station.cpp](src/Station.cpp)).**
- Khi cấp nguồn, hệ thống ở trạng thái dừng. Các lệnh MOVJ/MOVP/GRIP/HOME/HOMING/SETHOME trả `ERR NOT_STARTED` cho tới khi nhấn nút START (chân 28) hoặc nhận lệnh `SYS 1`. Bộ mô phỏng làm giống như vậy.
- Băng tải (chân 37) chạy khi `started && !object`. Cảm biến (chân 38) có chống dội riêng cho lúc phát hiện vật và lúc hết vật.
- STOP (chân 27 hoặc `SYS 0`) gọi `Station::stop()`: nếu động cơ bước đang chạy dở thì xóa `homed_`, rồi `emergencyStop()`. Nút HOME (chân 26) gọi `CommandParser::doHoming()`, chỉ khi đã START và robot rảnh.
- `Station::update()` chỉ đọc ngõ vào tối đa 1 lần mỗi ms để không làm chậm xung STEP. Khi robot đứng yên, `main.cpp` gửi STAT mỗi khi trạng thái hệ thống, băng tải hoặc cảm biến thay đổi.
- Chỉ trong bộ mô phỏng: lệnh `SIMOBJ 0|1` giả lập cảm biến.
- Lệnh `CONV 0|1` (`Station::setHold`) khóa băng tải đứng yên: băng tải chạy khi `started && !object && !hold`. `AutoSorter` gửi `CONV 0` trước khi đưa tay tới vật và `CONV 1` khi đã ra tới trên ô. Lý do: tay robot đi sát cảm biến hồng ngoại (dưới tầm đo 10 cm) làm cảm biến mất tín hiệu, băng tải tự chạy và chở vật đi. Trạng thái khóa không có trong STAT; GUI tự giữ cờ `conv_hold` (`RobotApp.set_conveyor_hold`) và xóa khi nhận READY hoặc đổi kết nối. Chỉ nút khóa thủ công trong GUI (dùng lúc hiệu chuẩn) là `[TẠM]`.

**Hiệu chỉnh phần cứng.** Các mục đánh dấu `[CẦN ĐO]` trong `Config.h` chưa được kiểm tra trên robot thật: `HOME_OFFSET_DEG`, `DIR_INVERT`, `SERVO4_CENTER/DIR`, giới hạn cẳng tay. README hướng dẫn kiểm tra ở tốc độ 10–20 %, jog từng khớp ±5° trong GUI và so với robot thật.

**Cấu trúc GUI.**
- `RobotApp` (một lớp con duy nhất của `tk.Tk` trong `app.py`) đọc kết nối mỗi 30 ms bằng `after()`.
- Nó giữ hai trạng thái: *thực tế* lấy từ STAT, vẽ màu xanh, và *đích* do người dùng đặt, vẽ màu cam.
- Các điểm dạy được lưu thành file JSON và chạy lần lượt, chuyển sang điểm tiếp theo mỗi khi nhận `DONE`.

**Phân loại bằng camera (chỉ ở phía PC, firmware không đổi).**
- [gui/vision.py](gui/vision.py) nhận màu bằng ngưỡng HSV. Hình được phân biệt bằng `ell_err`, tức độ lệch bán kính chuẩn hóa của đường bao lồi so với elip khớp với nó. Trụ nằm trong khoảng 0,005–0,04, hộp trong khoảng 0,045–0,095, kể cả khi nghiêng tới 35° và thấy mặt bên. Ngưỡng là `box_ell_err_min` = 0,042. Không dùng extent vì hộp nghiêng sẽ thành lục giác, lẫn với trụ. Homography đổi pixel sang X, Y robot. Chạy `python vision.py` để tự kiểm tra trên ảnh tổng hợp.
- Vùng nhận dạng `vision.roi` là đa giác `[[x, y], …]` (chọn bằng chuột trong `SortWindow`, bấm vào 4 chấm mốc xanh trên băng tải) hoặc chữ nhật `[x, y, w, h]`. `detect` xét cả ảnh rồi chỉ giữ vật có tâm nằm trong vùng ít nhất `roi_margin` px, để vật sát mép vẫn giữ đủ đường bao và chính các chấm mốc bị loại.
- [gui/autosort.py](gui/autosort.py) là `AutoSorter`, một máy trạng thái điều khiển qua `RobotApp`. Nó được kích hoạt khi STAT có `object=1` và robot rảnh. Mỗi bước gửi một lệnh rồi chờ `DONE`. Gặp ERR, Esc, STOP hệ thống hoặc đổi kết nối thì dừng. `app._handle_line` gọi `sorter.on_stat/on_done/on_error`.
- Với hộp, yaw kẹp được chọn sao cho trục hai ngàm (y6, luôn lệch yaw −90°) vuông góc mặt hộp, lấy nghiệm gần yaw đã dạy nhất.
- Cấu hình, điểm gắp/chờ và điểm hiệu chuẩn lưu ở `coordinates/cauhinh_phanloai.json`. Các ô phân loại lấy từ `coordinates/toado_ophanloai.json` (định dạng file điểm dạy của GUI).
- `SerialLink` và `SimLink` có cùng giao diện: `send`, `read_lines`, `close`, `name`, `is_sim`.
