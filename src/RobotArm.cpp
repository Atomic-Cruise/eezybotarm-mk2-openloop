#include "RobotArm.h"
#include "Config.h"

/* ======================= Biên dạng hình thang ======================== */
void RobotArm::Profile::plan(float vmax, float amax) {
  A = amax;
  if (vmax * vmax / amax >= 1.0f) {     // tam giác: không kịp đạt vmax
    ta = sqrtf(1.0f / amax);
    V  = amax * ta;
    T  = 2.0f * ta;
  } else {                              // hình thang
    V  = vmax;
    ta = vmax / amax;
    T  = 1.0f / vmax + ta;
  }
}

float RobotArm::Profile::s(float t) const {
  if (t <= 0.0f) return 0.0f;
  if (t >= T)    return 1.0f;
  if (t < ta)    return 0.5f * A * t * t;
  if (t < T - ta) return 0.5f * A * ta * ta + V * (t - ta);
  const float r = T - t;
  return 1.0f - 0.5f * A * r * r;
}

/* ============================ Tiện ích =============================== */
float RobotArm::stepsPerDeg(uint8_t i) {
  return PULSES_PER_REV[i] * GEAR_RATIO[i] / 360.0f;
}

// Góc khớp DH -> góc động cơ quy về khớp (độ)
void RobotArm::jointsToMotors(const JointAngles& q, float m[3]) {
  m[0] = q.t1;
  m[1] = q.t2;
#if JOINT3_COUPLED
  m[2] = q.t2 + q.t3;
#else
  m[2] = q.t3;
#endif
}

JointAngles RobotArm::currentJoints() const {
  float m[3];
  for (uint8_t i = 0; i < 3; i++)
    m[i] = steppers_[i].currentPosition() / stepsPerDeg(i);
  JointAngles q;
  q.t1 = m[0];
  q.t2 = m[1];
#if JOINT3_COUPLED
  q.t3 = m[2] - m[1];
#else
  q.t3 = m[2];
#endif
  q.t4 = t4_;
  return q;
}

/*
 * Driver cách ly quang (2M542, TB6600) cần DIR ổn định >= 5 us trước cạnh
 * STEP. AccelStepper đổi DIR ngay sát xung đầu tiên -> có thể mất bước khi
 * đảo chiều. Vì vậy ghi DIR trước (cùng quy ước với AccelStepper: chiều
 * dương = HIGH, đảo nếu DIR_INVERT) rồi chờ DIR_SETUP_US.
 */
void RobotArm::presetDir(uint8_t i, bool positive) {
  digitalWrite(DIR_PIN[i], (positive != DIR_INVERT[i]) ? HIGH : LOW);
}

bool RobotArm::limitPressed(uint8_t i) {
#if USE_LIMIT_SWITCHES
  return digitalRead(LIMIT_PIN[i]) == (LIMIT_ACTIVE_LOW ? LOW : HIGH);
#else
  (void)i;
  return false;
#endif
}

static int angleToUs(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  return SERVO_MIN_US + (int)((SERVO_MAX_US - SERVO_MIN_US) * deg / 180.0f + 0.5f);
}

void RobotArm::writeJ4(float t4) {
  t4_ = t4;
  const float a = constrain(SERVO4_CENTER + SERVO4_DIR * t4, SERVO4_MIN_ANGLE, SERVO4_MAX_ANGLE);
  servoJ4_.writeMicroseconds(angleToUs(a));
}

float RobotArm::gripAngle(float percent) {
  return GRIP_CLOSED_ANGLE + (GRIP_OPEN_ANGLE - GRIP_CLOSED_ANGLE) * percent / 100.0f;
}

void RobotArm::writeGrip(float percent) {
  grip_ = percent;
  servoGrip_.writeMicroseconds(angleToUs(gripAngle(percent)));
}

float RobotArm::gripperPercent() const { return grip_; }

const char* RobotArm::checkLimits(const JointAngles& q) {
  const float v[4] = {q.t1, q.t2, q.t3, q.t4};
  static const char* const errs[4] = {"LIMIT_J1", "LIMIT_J2", "LIMIT_J3", "LIMIT_J4"};
  for (uint8_t i = 0; i < 4; i++)
    if (v[i] < JOINT_MIN[i] - 0.001f || v[i] > JOINT_MAX[i] + 0.001f) return errs[i];
  const float t23 = q.t2 + q.t3;
  if (t23 < FOREARM_MIN - 0.001f || t23 > FOREARM_MAX + 0.001f) return "LIMIT_J2+J3";
  return nullptr;
}

/* ============================== Khởi tạo ============================== */
void RobotArm::begin() {
  for (uint8_t i = 0; i < 3; i++) {
    steppers_[i].setPinsInverted(DIR_INVERT[i], false, false);
    steppers_[i].setMinPulseWidth(STEP_PULSE_US);
    if (EN_PIN[i] != NO_PIN) pinMode(EN_PIN[i], OUTPUT);
#if USE_LIMIT_SWITCHES
    pinMode(LIMIT_PIN[i], LIMIT_ACTIVE_LOW ? INPUT_PULLUP : INPUT);
#endif
  }
  // Vòng hở: tạm coi đang ở HOME. Nếu REQUIRE_HOMING thì chưa cho chạy
  // cho tới khi HOMING (hoặc SETHOME).
  assignHomePosition();
  homed_ = !(USE_LIMIT_SWITCHES && REQUIRE_HOMING);
  setEnabled(true);

  servoJ4_.attach(SERVO_J4_PIN, SERVO_MIN_US, SERVO_MAX_US);
  servoGrip_.attach(SERVO_GRIP_PIN, SERVO_MIN_US, SERVO_MAX_US);
  writeJ4(HOME_Q[3]);
  writeGrip(HOME_GRIP);
}

void RobotArm::assignHomePosition() {
  float m[3];
  const JointAngles h = {HOME_Q[0], HOME_Q[1], HOME_Q[2], HOME_Q[3]};
  jointsToMotors(h, m);
  for (uint8_t i = 0; i < 3; i++)
    steppers_[i].setCurrentPosition(lround(m[i] * stepsPerDeg(i)));
}

void RobotArm::setHomeHere() {
  assignHomePosition();
  homed_ = true;
}

const char* RobotArm::setEnabled(bool en) {
  bool hasPin = false;
  for (uint8_t i = 0; i < 3; i++) {
    if (EN_PIN[i] == NO_PIN) continue;
    hasPin = true;
    digitalWrite(EN_PIN[i], (en == EN_ACTIVE_LOW) ? LOW : HIGH);
  }
  if (!hasPin) {
    enabled_ = true;                    // driver luôn bật
    return en ? nullptr : "NO_ENABLE_PIN";
  }
  enabled_ = en;
  return nullptr;
}

void RobotArm::setSpeedPercent(float p) { speedPct_ = constrain(p, 1.0f, 100.0f); }

/* ============================ Vòng cập nhật =========================== */
bool RobotArm::steppersMoving() const {
  for (uint8_t i = 0; i < 3; i++)
    if (steppers_[i].distanceToGo() != 0) return true;
  return false;
}

bool RobotArm::isBusy() const {
  return steppersMoving() || j4Move_.active || gripMove_.active;
}

bool RobotArm::consumeDone() {
  if (donePending_ && !isBusy()) {
    donePending_ = false;
    return true;
  }
  return false;
}

uint8_t RobotArm::consumeLimitAlarm() {
  const uint8_t a = limitAlarm_;
  limitAlarm_ = 0;
  return a;
}

// Bảo vệ: đang chạy về phía công tắc mà công tắc bị chạm -> dừng khẩn.
// (thường do mất bước hoặc giới hạn mềm đặt vượt quá vị trí công tắc)
void RobotArm::checkLimitSwitches() {
#if USE_LIMIT_SWITCHES
  for (uint8_t i = 0; i < 3; i++) {
    const long togo = steppers_[i].distanceToGo();
    if (togo != 0 && (togo > 0) == (HOMING_DIR[i] > 0) && limitPressed(i)) {
      if (++limitHits_[i] >= LIMIT_DEBOUNCE) {
        emergencyStop();
        homed_ = false;
        limitAlarm_ = i + 1;
        limitHits_[i] = 0;
        return;
      }
    } else {
      limitHits_[i] = 0;
    }
  }
#endif
}

void RobotArm::update() {
  for (uint8_t i = 0; i < 3; i++) steppers_[i].run();
  checkLimitSwitches();

  const unsigned long now = micros();
  if (now - lastServoUs_ < 10000UL) return;     // cập nhật servo mỗi 10 ms
  lastServoUs_ = now;

  if (j4Move_.active) {
    const float t = (now - j4Move_.t0) * 1e-6f;
    if (t >= prof_.T) {
      j4Move_.active = false;
      writeJ4(j4Move_.end);
    } else {
      writeJ4(j4Move_.start + (j4Move_.end - j4Move_.start) * prof_.s(t));
    }
  }
  if (gripMove_.active) {
    const float t = (now - gripMove_.t0) * 1e-6f;
    if (t >= gripDuration_) {
      gripMove_.active = false;
      writeGrip(gripMove_.end);
    } else {
      writeGrip(gripMove_.start + (gripMove_.end - gripMove_.start) * t / gripDuration_);
    }
  }
}

/* ============================ Lệnh chuyển động ======================== */
const char* RobotArm::moveJoints(const JointAngles& q) {
  if (isBusy())  return "BUSY";
  if (!homed_)   return "NOT_HOMED";
  if (!enabled_) return "MOTORS_DISABLED";
  const char* err = checkLimits(q);
  if (err) return err;

  const float k = speedPct_ / 100.0f;
  float m[3];
  jointsToMotors(q, m);

  // Đồng bộ: tìm tốc độ/gia tốc chuẩn hóa nhỏ nhất thỏa giới hạn mọi khớp
  long  target[3];
  float dist[3];
  float V = 1e9f, Acc = 1e9f;
  bool  any = false;
  for (uint8_t i = 0; i < 3; i++) {
    target[i] = lround(m[i] * stepsPerDeg(i));
    dist[i]   = fabsf((float)(target[i] - steppers_[i].currentPosition()));
    if (dist[i] > 0.0f) {
      V   = min(V,   MAX_SPEED_DEG[i] * stepsPerDeg(i) * k / dist[i]);
      Acc = min(Acc, MAX_ACCEL_DEG[i] * stepsPerDeg(i) * k / dist[i]);
      any = true;
    }
  }
  const float d4 = fabsf(q.t4 - t4_);
  if (d4 > 0.01f) {
    V   = min(V,   SERVO4_MAX_SPEED * k / d4);
    Acc = min(Acc, SERVO4_MAX_ACCEL * k / d4);
    any = true;
  }

  donePending_ = true;
  if (!any) return nullptr;            // đã ở đúng vị trí

  prof_.plan(V, Acc);
  bool stepperMoves = false;
  for (uint8_t i = 0; i < 3; i++) {
    if (dist[i] > 0.0f) {
      presetDir(i, target[i] > steppers_[i].currentPosition());
      steppers_[i].setMaxSpeed(dist[i] * prof_.V);
      steppers_[i].setAcceleration(dist[i] * prof_.A);
      steppers_[i].moveTo(target[i]);
      stepperMoves = true;
    }
  }
  if (stepperMoves) delayMicroseconds(DIR_SETUP_US);
  if (d4 > 0.01f) {
    j4Move_.start  = t4_;
    j4Move_.end    = q.t4;
    j4Move_.t0     = micros();
    j4Move_.active = true;
  }
  return nullptr;
}

const char* RobotArm::movePose(const Pose& p, bool keepT4) {
  JointAngles q;
  const IkResult r = Kinematics::inverse(p, q, true);
  if (r != IK_OK) return Kinematics::ikErrorString(r);
  if (keepT4) q.t4 = t4_;
  return moveJoints(q);
}

const char* RobotArm::goHome() {
  const JointAngles h = {HOME_Q[0], HOME_Q[1], HOME_Q[2], HOME_Q[3]};
  return moveJoints(h);
}

const char* RobotArm::setGripper(float percent) {
  percent = constrain(percent, 0.0f, 100.0f);
  const float dAngle = fabsf(gripAngle(percent) - gripAngle(grip_));
  donePending_ = true;
  if (dAngle < 0.01f) return nullptr;
  gripMove_.start  = grip_;
  gripMove_.end    = percent;
  gripMove_.t0     = micros();
  gripMove_.active = true;
  gripDuration_    = dAngle / (GRIP_SPEED * speedPct_ / 100.0f);
  return nullptr;
}

void RobotArm::emergencyStop() {
  // setCurrentPosition() đặt target = vị trí hiện tại và tốc độ = 0 -> dừng ngay
  for (uint8_t i = 0; i < 3; i++)
    steppers_[i].setCurrentPosition(steppers_[i].currentPosition());
  j4Move_.active   = false;
  gripMove_.active = false;
  donePending_     = false;
}

/* =============================== Homing =============================== */
// Hủy homing: byte '!' từ Serial hoặc abortFn_ (nút STOP)
bool RobotArm::abortRequested() const {
  if (Serial.available() && Serial.peek() == '!') return true;
  return abortFn_ && abortFn_();
}

// Homing đồng thời các khớp trong mask (bit i = khớp i+1)
const char* RobotArm::homeStage(uint8_t mask) {
  static const char* const notFound[3] = {
    "HOMING_J1_NO_SWITCH", "HOMING_J2_NO_SWITCH", "HOMING_J3_NO_SWITCH"};

  float home[3];
  const JointAngles h = {HOME_Q[0], HOME_Q[1], HOME_Q[2], HOME_Q[3]};
  jointsToMotors(h, home);

  // 1) Chạy tốc độ không đổi theo HOMING_DIR tới khi chạm công tắc
  bool    seeking[3] = {false, false, false};
  uint8_t hits[3]    = {0, 0, 0};
  long    start[3]   = {0, 0, 0};
  uint8_t remaining  = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (!(mask & (1 << i))) continue;
    const float spd = stepsPerDeg(i);
    steppers_[i].setMaxSpeed(HOMING_SPEED_DEG * spd);
    steppers_[i].setSpeed(HOMING_DIR[i] * HOMING_SPEED_DEG * spd);
    presetDir(i, HOMING_DIR[i] > 0);
    start[i]   = steppers_[i].currentPosition();
    seeking[i] = true;
    remaining++;
  }
  delayMicroseconds(DIR_SETUP_US);

  while (remaining) {
    for (uint8_t i = 0; i < 3; i++) {
      if (!seeking[i]) continue;
      if (limitPressed(i)) {
        if (++hits[i] >= LIMIT_DEBOUNCE) {
          seeking[i] = false;
          remaining--;
          continue;
        }
      } else {
        hits[i] = 0;
      }
      steppers_[i].runSpeed();
      if (labs(steppers_[i].currentPosition() - start[i]) >
          (long)(HOMING_MAX_TRAVEL_DEG * stepsPerDeg(i))) {
        emergencyStop();
        return notFound[i];
      }
    }
    if (abortRequested()) {
      emergencyStop();
      return "HOMING_ABORTED";
    }
  }

  // 2) Tại công tắc: góc = HOME + HOMING_DIR*OFFSET. Quay ngược OFFSET về HOME.
  bool moving = false;
  for (uint8_t i = 0; i < 3; i++) {
    if (!(mask & (1 << i))) continue;
    const float spd = stepsPerDeg(i);
    steppers_[i].setCurrentPosition(lround((home[i] + HOMING_DIR[i] * HOME_OFFSET_DEG[i]) * spd));
    steppers_[i].setMaxSpeed(HOMING_RETURN_SPEED_DEG * spd);
    steppers_[i].setAcceleration(HOMING_RETURN_SPEED_DEG * 2.0f * spd);
    steppers_[i].moveTo(lround(home[i] * spd));
    presetDir(i, HOMING_DIR[i] < 0);
    moving = true;
  }
  if (moving) delayMicroseconds(DIR_SETUP_US);

  while (moving) {
    moving = false;
    for (uint8_t i = 0; i < 3; i++) {
      if (!(mask & (1 << i))) continue;
      if (steppers_[i].run()) moving = true;
    }
    if (abortRequested()) {
      emergencyStop();
      return "HOMING_ABORTED";
    }
  }
  return nullptr;
}

const char* RobotArm::runHoming() {
#if !USE_LIMIT_SWITCHES
  return "NO_LIMIT_SWITCHES";
#else
  if (isBusy())  return "BUSY";
  if (!enabled_) return "MOTORS_DISABLED";

  homed_ = false;
  for (uint8_t k = 0; k < sizeof(HOMING_STAGES); k++) {
    const char* err = homeStage(HOMING_STAGES[k]);
    if (err) return err;
  }
  homed_ = true;
  // 3) Servo: khớp 4 về góc giữa (HOME_Q[3]), đầu kẹp về HOME_GRIP (mở).
  //    Động cơ bước đã ở HOME nên moveJoints chỉ chạy servo J4. Không chặn
  //    loop(); DONE được gửi khi cả hai servo chạy xong.
  const JointAngles h = {HOME_Q[0], HOME_Q[1], HOME_Q[2], HOME_Q[3]};
  const char* err = moveJoints(h);
  if (err) return err;
  setGripper(HOME_GRIP);
  donePending_ = true;
  return nullptr;
#endif
}
