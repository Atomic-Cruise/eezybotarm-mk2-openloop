/*
 * CommandParser.h - Giao thức lệnh ASCII qua Serial (mỗi lệnh 1 dòng, '\n')
 *
 *  MOVJ t1 t2 t3 [t4]   chạy tới góc khớp (độ)
 *  MOVP x y z [yaw]     chạy tới tọa độ (mm, độ) - IK trên vi điều khiển
 *                       (bỏ yaw: giữ nguyên góc θ4 hiện tại)
 *  GRIP p               độ mở kẹp 0..100 %
 *  HOME                 về tư thế HOME
 *  SPEED [p]            đặt / đọc tốc độ 1..100 %
 *  STOP  hoặc  !        dừng khẩn cấp ('!' có hiệu lực ngay, không cần '\n')
 *  ENABLE 0|1           tắt / bật driver động cơ bước
 *  SETHOME              khai báo robot đang ở tư thế HOME (căn chỉnh tay)
 *  HOMING               homing bằng công tắc hành trình
 *  SYS 0|1              dừng / START hệ thống (giống nút STOP / START)
 *  CONV 0|1             0 = khóa băng tải (đứng yên dù không có vật),
 *                       1 = tự động theo cảm biến. Mất khi reset. Phân loại tự
 *                       động khóa suốt lúc gắp; cũng dùng lúc hiệu chuẩn camera.
 *  STAT  hoặc  ?        đọc trạng thái
 *  IK x y z yaw         tính IK (không chạy)
 *  FK t1 t2 t3 t4       tính FK (không chạy)
 *  HELP
 *
 * Khi hệ thống chưa START: MOVJ, MOVP, GRIP, HOME, HOMING, SETHOME trả về
 * ERR NOT_STARTED.
 *
 * Phản hồi:
 *  OK <lệnh> | ERR <mã lỗi> | DONE | READY ... | INFO ...
 *  STAT t1 t2 t3 t4 x y z yaw grip busy enabled speed homed started conveyor object
 *  ERR LIMIT_HIT_J<n>  (chạm công tắc khi đang chạy -> đã dừng, cần HOMING lại)
 *  INFO HOMING...      (bắt đầu homing, từ lệnh HOMING hoặc nút HOME)
 *  INFO SYSTEM_START | INFO SYSTEM_STOP   (từ nút nhấn)
 */
#pragma once
#include <Arduino.h>
#include "RobotArm.h"
#include "Station.h"

class CommandParser {
public:
  CommandParser(RobotArm& arm, Station& st, Stream& io) : arm_(arm), st_(st), io_(io) {}
  void poll();          // đọc Serial, thực thi khi đủ 1 dòng
  void sendStatus();
  void doHoming();      // chạy HOMING + in phản hồi (lệnh HOMING / nút HOME)

private:
  void execute(char* line);
  int  parseFloats(float* out, int maxN);
  void reply(const char* cmd, const char* err);

  RobotArm& arm_;
  Station&  st_;
  Stream&   io_;
  char      buf_[96];
  uint8_t   len_ = 0;
  bool      overflow_ = false;
};
