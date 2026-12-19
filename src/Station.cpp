#include "Station.h"

/* ========================= Ngõ vào chống dội ========================= */
void Station::Input::begin() {
  pinMode(pin, activeLow ? INPUT_PULLUP : INPUT);
  // Lấy mức hiện tại làm trạng thái ban đầu: nút bị giữ lúc cấp nguồn
  // không tạo ra sự kiện nhấn.
  last = state = readRaw();
  since = millis();
}

bool Station::Input::update(unsigned long now) {
  const bool r = readRaw();
  if (r != last) {
    last  = r;
    since = now;
  }
  if (r != state && now - since >= (r ? onMs : offMs)) {
    state = r;
    return state;
  }
  return false;
}

/* ============================== Station ============================== */
void Station::begin() {
  // Tắt băng tải ngay khi khởi động
  pinMode(CONVEYOR_PIN, OUTPUT);
  digitalWrite(CONVEYOR_PIN, CONVEYOR_ACTIVE_HIGH ? LOW : HIGH);
  conveyorOn_ = false;

  btnStart_.begin();
  btnStop_.begin();
  btnHome_.begin();
  obj_.begin();
  lastMs_ = millis();
}

void Station::update() {
  // Đọc tối đa 1 lần / ms: đủ cho chống dội, không làm chậm xung STEP
  const unsigned long now = millis();
  if (now == lastMs_) return;
  lastMs_ = now;

  if (btnStop_.update(now))  evStop_  = true;
  if (btnStart_.update(now)) evStart_ = true;
  if (btnHome_.update(now))  evHome_  = true;

  const bool objBefore = obj_.state;
  obj_.update(now);
  if (obj_.state != objBefore) changed_ = true;
  applyConveyor();
}

Station::Event Station::takeEvent() {
  if (evStop_) {                     // STOP ưu tiên, bỏ các nút nhấn cùng lúc
    evStop_ = evStart_ = evHome_ = false;
    return EV_STOP;
  }
  if (evStart_) { evStart_ = false; return EV_START; }
  if (evHome_)  { evHome_  = false; return EV_HOME; }
  return EV_NONE;
}

void Station::applyConveyor() {
  const bool on = started_ && !obj_.state && !hold_;
  if (on == conveyorOn_) return;
  conveyorOn_ = on;
  digitalWrite(CONVEYOR_PIN, (on == CONVEYOR_ACTIVE_HIGH) ? HIGH : LOW);
  changed_ = true;
}

bool Station::start() {
  if (started_) return false;
  started_ = true;
  changed_ = true;
  applyConveyor();
  return true;
}

bool Station::stop() {
  // Động cơ bước đang chạy dở mà dừng gấp -> có thể mất bước -> homing lại
  if (arm_.steppersMoving()) arm_.invalidateHome();
  arm_.emergencyStop();
  const bool wasStarted = started_;
  started_ = false;
  changed_ = true;
  applyConveyor();
  return wasStarted;
}

// Khóa băng tải (CONV 0): lúc robot gắp vật và lúc hiệu chuẩn camera
void Station::setHold(bool h) {
  hold_ = h;
  applyConveyor();
}

bool Station::consumeChanged() {
  const bool c = changed_;
  changed_ = false;
  return c;
}
