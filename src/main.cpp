/*
 * Điều khiển robot Magician (EEZYbotARM MK2) 4 bậc tự do - Arduino Mega2560
 *
 *   Khớp 1, 2, 3 : động cơ bước (AccelStepper), điều khiển vòng hở
 *   Khớp 4, kẹp : servo MG90S
 *   Băng tải, cảm biến vật, nút START / STOP / HOME : xem Station.h
 *
 * Giao tiếp với giao diện Python (gui/app.py) qua Serial 115200 baud.
 * Xem danh sách lệnh trong include/CommandParser.h.
 *
 * Cấp nguồn: hệ thống DỪNG. Nhấn START (hoặc lệnh SYS 1) thì băng tải chạy
 * và robot mới nhận lệnh. Vòng hở: sau mỗi lần reset phải HOMING (nút HOME,
 * lệnh HOMING) hoặc đưa tay về HOME rồi gửi SETHOME, robot mới nhận lệnh chạy.
 */
#include <Arduino.h>
#include "Config.h"
#include "RobotArm.h"
#include "Station.h"
#include "CommandParser.h"

RobotArm      arm;
Station       station(arm);
CommandParser parser(arm, station, Serial);

static unsigned long lastStatusMs = 0;

// Gọi liên tục trong lúc homing (chặn): băng tải / cảm biến vẫn hoạt động,
// nhấn STOP thì hủy homing. Các nút START / HOME nhấn lúc này bị bỏ qua.
static bool homingAbortCheck() {
  station.update();
  station.discardStartHome();
  return station.stopPending();
}

static void handleButtons() {
  switch (station.takeEvent()) {
    case Station::EV_STOP:
      station.stop();
      Serial.println(F("INFO SYSTEM_STOP"));
      parser.sendStatus();
      break;

    case Station::EV_START:
      if (station.start()) {
        Serial.println(F("INFO SYSTEM_START"));
        parser.sendStatus();
      }
      break;

    case Station::EV_HOME:
      if (!station.started()) {
        Serial.println(F("ERR NOT_STARTED"));
      } else if (arm.isBusy()) {
        Serial.println(F("ERR BUSY"));
      } else {
        parser.doHoming();
      }
      break;

    default:
      break;
  }
}

void setup() {
  station.begin();                    // tắt băng tải ngay khi khởi động
  Serial.begin(SERIAL_BAUD);
  arm.begin();
  arm.setAbortCheck(homingAbortCheck);
  Serial.println(F("READY Magician 4DOF"));
  parser.sendStatus();
}

void loop() {
  parser.poll();
  arm.update();
  station.update();
  handleButtons();

  const uint8_t hit = arm.consumeLimitAlarm();
  if (hit) {
    Serial.print(F("ERR LIMIT_HIT_J"));
    Serial.println(hit);
    parser.sendStatus();
  } else if (arm.consumeDone()) {
    Serial.println(F("DONE"));
    parser.sendStatus();
  } else if (arm.isBusy()) {
    // Gửi trạng thái định kỳ, chỉ khi bộ đệm TX còn chỗ để không chặn xung STEP
    const unsigned long now = millis();
    if (now - lastStatusMs >= STATUS_PERIOD_MS && Serial.availableForWrite() > 100) {
      lastStatusMs = now;
      parser.sendStatus();
    }
  } else if (Serial.availableForWrite() > 100 && station.consumeChanged()) {
    // Robot đứng yên: báo GUI khi băng tải / cảm biến / trạng thái hệ thống đổi
    parser.sendStatus();
  }
}
