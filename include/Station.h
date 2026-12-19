/*
 * Station.h - Hệ thống quanh robot: nút START / STOP / HOME, băng tải,
 * cảm biến hồng ngoại phát hiện vật. Xem mô tả trong Config.h.
 *
 * update() không chặn, gọi liên tục trong loop() và cả trong lúc homing
 * (qua RobotArm::setAbortCheck) để băng tải / nút STOP vẫn hoạt động.
 */
#pragma once
#include <Arduino.h>
#include "RobotArm.h"

class Station {
public:
  enum Event : uint8_t { EV_NONE = 0, EV_STOP, EV_START, EV_HOME };

  explicit Station(RobotArm& arm) : arm_(arm) {}
  void  begin();
  void  update();                 // đọc nút + cảm biến, điều khiển băng tải
  Event takeEvent();              // lấy sự kiện nút (STOP ưu tiên nhất)
  bool  stopPending() const { return evStop_; }
  void  discardStartHome() { evStart_ = evHome_ = false; }

  bool  start();                  // true nếu trạng thái thay đổi
  bool  stop();                   // dừng robot + băng tải; true nếu thay đổi

  bool  started() const        { return started_; }
  bool  conveyorOn() const     { return conveyorOn_; }
  bool  objectDetected() const { return obj_.state; }
  bool  consumeChanged();         // true 1 lần khi started/băng tải/cảm biến đổi

  // Khóa băng tải (lệnh CONV 0|1): giữ băng tải đứng yên dù cảm biến không
  // thấy vật. Phân loại tự động khóa suốt lúc gắp, vì tay robot đi sát cảm
  // biến làm cảm biến mất tín hiệu. Cũng dùng lúc hiệu chuẩn camera.
  void  setHold(bool h);
  bool  hold() const           { return hold_; }

private:
  // Ngõ vào có chống dội: trạng thái chỉ đổi khi mức mới giữ đủ onMs / offMs
  struct Input {
    uint8_t  pin;
    bool     activeLow;
    uint16_t onMs, offMs;
    bool     state = false, last = false;
    unsigned long since = 0;
    Input(uint8_t p, bool al, uint16_t on, uint16_t off)
        : pin(p), activeLow(al), onMs(on), offMs(off) {}
    bool readRaw() const { return (digitalRead(pin) == LOW) == activeLow; }
    void begin();
    bool update(unsigned long now);   // true khi vừa chuyển sang tích cực
  };

  void applyConveyor();

  RobotArm& arm_;
  Input btnStart_{BTN_START_PIN, true, BTN_DEBOUNCE_MS, BTN_DEBOUNCE_MS};
  Input btnStop_ {BTN_STOP_PIN,  true, BTN_DEBOUNCE_MS, BTN_DEBOUNCE_MS};
  Input btnHome_ {BTN_HOME_PIN,  true, BTN_DEBOUNCE_MS, BTN_DEBOUNCE_MS};
  Input obj_     {OBJ_SENSOR_PIN, OBJ_SENSOR_ACTIVE_LOW, OBJ_DETECT_MS, OBJ_CLEAR_MS};

  bool started_ = false, conveyorOn_ = false, changed_ = false;
  bool hold_ = false;             // khóa băng tải (CONV 0)
  bool evStart_ = false, evStop_ = false, evHome_ = false;
  unsigned long lastMs_ = 0;
};
