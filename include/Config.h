/*
 * Config.h - Toàn bộ thông số cấu hình robot Magician (EEZYbotARM MK2) 4 DOF
 *
 *   Khớp 1 (đế)        : NEMA17 + driver 2M542
 *   Khớp 2 (tay trên)  : NEMA17 + driver TB6600
 *   Khớp 3 (cẳng tay)  : NEMA17 + driver TB6600 (cơ cấu hình bình hành)
 *   Khớp 4, đầu kẹp    : servo MG90S
 *
 * Các mục đánh dấu [CẦN ĐO] phải kiểm tra trên robot thật.
 * Nếu đổi DH / giới hạn / HOME thì sửa cả gui/kinematics.py cho giống.
 */
#pragma once
#include <Arduino.h>

/* ============================ GIAO TIẾP ============================ */
#define SERIAL_BAUD        115200
#define STATUS_PERIOD_MS   100      // chu kỳ gửi STAT khi robot đang chạy

/* ======================= THÔNG SỐ DH (mm) ========================== */
const float DH_D1 = 140.2f;
const float DH_D2 = 0.0f;
const float DH_D3 = 0.0f;
const float DH_L3 = 140.0f;
const float DH_L4 = 140.0f;
const float DH_L5 = 50.24f;
const float DH_D5 = 20.0f;
const float DH_D6 = 53.21f;

/* ========================== CHÂN KẾT NỐI ============================
 * Driver nối chung cathode: STEP-, DIR- -> GND Mega; STEP+, DIR+ -> chân Mega.
 * Index 0..2 = khớp 1..3.
 */
const uint8_t NO_PIN = 0xFF;
const uint8_t STEP_PIN[3] = {47, 45, 43};
const uint8_t DIR_PIN[3]  = {46, 44, 42};
// Chưa nối ENA -> driver luôn bật. Nếu nối ENA+ vào Mega (ENA- -> GND) thì
// điền số chân; mức HIGH = ngắt dòng động cơ với 2M542/TB6600.
const uint8_t EN_PIN[3]   = {NO_PIN, NO_PIN, NO_PIN};
const bool    EN_ACTIVE_LOW = true;

const uint8_t SERVO_J4_PIN   = 32;      // servo khớp 4
const uint8_t SERVO_GRIP_PIN = 33;      // servo đầu kẹp

/* ======================= ĐỘNG CƠ BƯỚC ============================== */
const float PULSES_PER_REV[3] = {3200.0f, 3200.0f, 3200.0f};  // DIP switch driver
// Cũ: const float GEAR_RATIO[3] = {5.0f, 5.0f, 5.0f};  // puly 100 / 20 răng
const float GEAR_RATIO[3]     = {4.5f, 4.5f, 4.5f};           // tỉ số truyền 4.5
// [CẦN ĐO] Đảo nếu jog +5° mà khớp quay ngược chiều dương:
//   θ1+ : ngược chiều kim đồng hồ nhìn từ trên | θ2+ : tay trên ngả về trước
//   θ2+θ3 tăng : cẳng tay chúc xuống
const bool    DIR_INVERT[3]   = {false, true, false};
const uint8_t STEP_PULSE_US   = 5;   // 2M542 / TB6600 cần xung >= 2.5 us
const uint8_t DIR_SETUP_US    = 10;  // DIR phải đổi trước STEP >= 5 us

// Tốc độ / gia tốc tối đa ở 100% (độ khớp/s, độ/s²).
// 3200 xung * 4.5 / 360 = 40 xung/độ (cũ: * 5 = 44.4 xung/độ). AccelStepper trên Mega phát tổng
// khoảng 4000 xung/s cho cả 3 động cơ -> không nên tăng quá ~30 độ/s.
const float MAX_SPEED_DEG[3] = {30.0f, 25.0f, 25.0f};
const float MAX_ACCEL_DEG[3] = {60.0f, 50.0f, 50.0f};

/*
 * Cơ cấu hình bình hành: động cơ khớp 3 quyết định góc tuyệt đối của cẳng
 * tay (θ2+θ3); quay riêng khớp 2 thì cẳng tay giữ nguyên hướng.
 *   1 : động cơ 3 điều khiển θ2+θ3   |   0 : động cơ 3 điều khiển θ3
 */
#ifndef JOINT3_COUPLED
#define JOINT3_COUPLED 1
#endif

/* ============================ SERVO ================================= */
// Dải xung mặc định của thư viện Servo (Servo.write) - giữ nguyên để góc
// servo khớp với các giá trị đã đo bằng Servo.write().
const int   SERVO_MIN_US = 544;      // 0°
const int   SERVO_MAX_US = 2400;     // 180°

// Khớp 4: góc servo = SERVO4_CENTER + SERVO4_DIR * θ4
const float SERVO4_MIN_ANGLE = 18.0f;    // giới hạn góc servo đo được
const float SERVO4_MAX_ANGLE = 180.0f;
const float SERVO4_CENTER    = 99.0f;    // góc servo khi θ4 = 0 (đã đo)
const int8_t SERVO4_DIR      = 1;        // [CẦN ĐO] -1 nếu θ4+ quay ngược
const float SERVO4_MAX_SPEED = 180.0f;   // độ/s ở 100%
const float SERVO4_MAX_ACCEL = 360.0f;   // độ/s²

// Đầu kẹp: 0% = đóng, 100% = mở
const float GRIP_CLOSED_ANGLE = 100.0f;
const float GRIP_OPEN_ANGLE   = 0.0f;
const float GRIP_SPEED        = 150.0f;  // độ/s (góc servo) ở 100%

/* ======================= GIỚI HẠN KHỚP (độ) =========================
 * θ2 = -90 là tay trên thẳng đứng, θ2 = 0 là nằm ngang về trước.
 * θ2+θ3 = 0 là cẳng tay nằm ngang, dương là chúc xuống.
 */
const float J4_MIN = (SERVO4_DIR > 0) ? SERVO4_MIN_ANGLE - SERVO4_CENTER
                                      : SERVO4_CENTER - SERVO4_MAX_ANGLE;
const float J4_MAX = (SERVO4_DIR > 0) ? SERVO4_MAX_ANGLE - SERVO4_CENTER
                                      : SERVO4_CENTER - SERVO4_MIN_ANGLE;
//                          θ1      θ2     θ3      θ4
const float JOINT_MIN[4] = {-85.0f, -120.0f,  20.0f, J4_MIN};
const float JOINT_MAX[4] = { 85.0f,    0.0f, 170.0f, J4_MAX};
const float FOREARM_MIN  = -60.0f;   // [CẦN ĐO] giới hạn θ2+θ3
const float FOREARM_MAX  =  90.0f;   // [CẦN ĐO]

/* Tư thế HOME = tư thế sau khi homing xong.
 * HOME -> X=120.24, Y=0.00, Z=188.23 mm, yaw=0
 * (tay trên ngả ra sau 30° so với phương thẳng đứng, cẳng tay nằm ngang;
 *  θ2 = -120 trùng JOINT_MIN[1]) */
const float HOME_Q[4]   = {0.0f, -120.0f, 120.0f, 0.0f};
const float HOME_GRIP   = 100.0f;    // % độ mở kẹp

/* ===================== HOMING (công tắc hành trình) =================
 * Công tắc NO: một chân nối chân Mega, chân kia nối GND (INPUT_PULLUP).
 * Mỗi khớp quay theo HOMING_DIR tới khi chạm công tắc, rồi quay ngược lại
 * HOME_OFFSET_DEG -> đó là tư thế HOME_Q. Khớp 2 + 3 chạy cùng lúc trước,
 * xong mới tới khớp 1.
 * Góc tính theo góc động cơ quy về khớp: khớp 1 = θ1, khớp 2 = θ2,
 * khớp 3 = θ2+θ3 (góc cẳng tay so với phương ngang).
 */
#ifndef USE_LIMIT_SWITCHES
#define USE_LIMIT_SWITCHES 1
#endif
#define REQUIRE_HOMING     1   // từ chối lệnh chạy cho tới khi HOMING / SETHOME

const uint8_t LIMIT_PIN[3]      = {29, 30, 31};
const bool    LIMIT_ACTIVE_LOW  = true;
const uint8_t LIMIT_DEBOUNCE    = 5;              // số lần đọc liên tiếp
const int8_t  HOMING_DIR[3]     = {-1, -1, -1};   // quay chiều âm tới công tắc
// Cũ (chỉnh khi GEAR_RATIO = 5): {86.0f, 39.0f, 20.0f}
// Mới = cũ * 5 / 4.5 -> cùng số xung, robot về đúng tư thế HOME như trước.
// Khớp 2: công tắc ở θ2 = -90 - 43.3 = -133.3°. HOME θ2 đổi -90 -> -120 nên
// offset = 43.3 - 30 = 13.3. Khớp 3 (θ2+θ3) vẫn = 0 nên giữ nguyên 22.2.
const float   HOME_OFFSET_DEG[3]= {95.1f, 13.8f, 21.7f};  // góc quay lại
const uint8_t HOMING_STAGES[2]  = {0b110, 0b001}; // bit i = khớp i+1
const float   HOMING_SPEED_DEG  = 10.0f;          // tốc độ tìm công tắc
const float   HOMING_RETURN_SPEED_DEG = 20.0f;    // tốc độ quay về HOME
const float   HOMING_MAX_TRAVEL_DEG   = 200.0f;   // quá mức này mà chưa chạm -> lỗi

/* ============ HỆ THỐNG: NÚT NHẤN, BĂNG TẢI, CẢM BIẾN VẬT ============
 * Cấp nguồn: hệ thống DỪNG - băng tải tắt, robot từ chối lệnh chạy
 * (ERR NOT_STARTED).
 *   START : băng tải chạy, robot được phép hoạt động.
 *   STOP  : dừng toàn bộ (kể cả đang homing). Nếu robot đang chạy dở thì
 *           phải homing lại (dừng gấp có thể mất bước).
 *   HOME  : chạy HOMING bằng công tắc - chỉ khi đã START và robot rảnh.
 * Cảm biến có vật -> dừng băng tải; hết vật -> băng tải chạy lại.
 * Nút nhấn NO: một chân nối chân Mega, chân kia nối GND (INPUT_PULLUP).
 */
const uint8_t  BTN_START_PIN    = 28;
const uint8_t  BTN_STOP_PIN     = 27;
const uint8_t  BTN_HOME_PIN     = 26;
const uint16_t BTN_DEBOUNCE_MS  = 30;

const uint8_t  CONVEYOR_PIN         = 37;    // điều khiển băng tải
const bool     CONVEYOR_ACTIVE_HIGH = true;  // HIGH = băng tải chạy

// Cảm biến hồng ngoại NPN NO: có vật -> kéo chân xuống GND (INPUT_PULLUP)
const uint8_t  OBJ_SENSOR_PIN        = 38;
const bool     OBJ_SENSOR_ACTIVE_LOW = true;
const uint16_t OBJ_DETECT_MS = 5;     // có vật liên tục >= 5 ms -> dừng băng tải
const uint16_t OBJ_CLEAR_MS  = 300;   // hết vật liên tục >= 300 ms -> chạy lại
