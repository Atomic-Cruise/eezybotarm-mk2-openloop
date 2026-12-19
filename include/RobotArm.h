/*
 * RobotArm.h - Điều khiển 3 động cơ bước (khớp 1..3) + 2 servo (khớp 4, kẹp)
 *
 * Mọi chuyển động khớp được lập quỹ đạo hình thang (trapezoid) chuẩn hóa
 * chung: tất cả các khớp (kể cả servo khớp 4) bắt đầu và kết thúc cùng lúc.
 * Các hàm lệnh trả về nullptr nếu OK, ngược lại trả về chuỗi mã lỗi.
 */
#pragma once
#include <AccelStepper.h>
#include <Servo.h>
#include "Config.h"
#include "Kinematics.h"

class RobotArm {
public:
  void begin();
  void update();                       // gọi liên tục trong loop()

  const char* moveJoints(const JointAngles& q);
  const char* movePose(const Pose& p, bool keepT4 = false);
  const char* setGripper(float percent);
  const char* goHome();
  const char* runHoming();             // chặn (blocking), cần công tắc hành trình
  void        setHomeHere();           // khai báo robot đang ở tư thế HOME
  void        emergencyStop();
  const char* setEnabled(bool en);
  void        setSpeedPercent(float p);
  void        invalidateHome()    { homed_ = false; }
  // Hàm gọi liên tục trong lúc homing (chặn); trả về true -> hủy homing.
  // Dùng cho nút STOP và để băng tải / cảm biến vẫn được cập nhật.
  void        setAbortCheck(bool (*fn)()) { abortFn_ = fn; }

  bool        isBusy() const;
  bool        steppersMoving() const;
  bool        isEnabled() const   { return enabled_; }
  bool        isHomed() const     { return homed_; }
  float       speedPercent() const { return speedPct_; }
  float       gripperPercent() const;
  JointAngles currentJoints() const;
  bool        consumeDone();           // true đúng 1 lần khi chuyển động vừa xong
  uint8_t     consumeLimitAlarm();     // 1..3 nếu vừa chạm công tắc khi đang chạy

  static const char* checkLimits(const JointAngles& q);

private:
  // Biên dạng hình thang cho quãng đường chuẩn hóa 0 -> 1
  struct Profile {
    float V, A, ta, T;
    float s(float t) const;
    void  plan(float vmax, float amax);
  };

  struct ServoMove {
    bool          active = false;
    float         start = 0, end = 0;
    unsigned long t0 = 0;
  };

  static float stepsPerDeg(uint8_t i);
  static void  jointsToMotors(const JointAngles& q, float m[3]);
  static void  presetDir(uint8_t i, bool positive);
  static bool  limitPressed(uint8_t i);
  void         assignHomePosition();
  void         checkLimitSwitches();
  const char*  homeStage(uint8_t mask);
  bool         abortRequested() const;
  void         writeJ4(float t4);
  void         writeGrip(float percent);
  static float gripAngle(float percent);

  // mutable: các getter của AccelStepper không khai báo const
  mutable AccelStepper steppers_[3] = {
    AccelStepper(AccelStepper::DRIVER, STEP_PIN[0], DIR_PIN[0]),
    AccelStepper(AccelStepper::DRIVER, STEP_PIN[1], DIR_PIN[1]),
    AccelStepper(AccelStepper::DRIVER, STEP_PIN[2], DIR_PIN[2])};
  Servo servoJ4_, servoGrip_;

  Profile   prof_{};
  ServoMove j4Move_, gripMove_;
  float     t4_ = 0, grip_ = 0;          // giá trị servo hiện tại
  float     gripDuration_ = 0;
  float     speedPct_ = 50.0f;
  bool      enabled_ = false;
  bool      homed_ = false;
  bool      donePending_ = false;
  uint8_t   limitAlarm_ = 0;
  uint8_t   limitHits_[3] = {0, 0, 0};
  unsigned long lastServoUs_ = 0;
  bool (*abortFn_)() = nullptr;
};
