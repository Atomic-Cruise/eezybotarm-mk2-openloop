#include "CommandParser.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

static const char* const DELIMS = " ,\t";

void CommandParser::poll() {
  while (io_.available()) {
    const char c = (char)io_.read();

    if (c == '!') {                       // dừng khẩn tức thì
      arm_.emergencyStop();
      io_.println(F("OK STOP"));
      len_ = 0;
      overflow_ = false;
      continue;
    }
    if (c == '\r') continue;
    if (c == '\n') {
      if (overflow_) {
        io_.println(F("ERR LINE_TOO_LONG"));
      } else if (len_ > 0) {
        buf_[len_] = '\0';
        execute(buf_);
      }
      len_ = 0;
      overflow_ = false;
      continue;
    }
    if (len_ < sizeof(buf_) - 1) buf_[len_++] = c;
    else overflow_ = true;
  }
}

// Đọc các số thực còn lại trên dòng. Trả về số lượng, -1 nếu có token lỗi.
int CommandParser::parseFloats(float* out, int maxN) {
  int n = 0;
  char* tok;
  while ((tok = strtok(nullptr, DELIMS)) != nullptr) {
    if (n >= maxN) return -1;
    char* end;
    const double v = strtod(tok, &end);
    if (end == tok || *end != '\0') return -1;
    out[n++] = (float)v;
  }
  return n;
}

void CommandParser::reply(const char* cmd, const char* err) {
  if (err) {
    io_.print(F("ERR "));
    io_.println(err);
  } else {
    io_.print(F("OK "));
    io_.println(cmd);
  }
}

void CommandParser::sendStatus() {
  const JointAngles q = arm_.currentJoints();
  Pose p;
  Kinematics::forward(q, p);
  io_.print(F("STAT "));
  io_.print(q.t1, 2);  io_.print(' ');
  io_.print(q.t2, 2);  io_.print(' ');
  io_.print(q.t3, 2);  io_.print(' ');
  io_.print(q.t4, 2);  io_.print(' ');
  io_.print(p.x, 2);   io_.print(' ');
  io_.print(p.y, 2);   io_.print(' ');
  io_.print(p.z, 2);   io_.print(' ');
  io_.print(p.yaw, 2); io_.print(' ');
  io_.print(arm_.gripperPercent(), 1); io_.print(' ');
  io_.print(arm_.isBusy() ? 1 : 0);    io_.print(' ');
  io_.print(arm_.isEnabled() ? 1 : 0); io_.print(' ');
  io_.print(arm_.speedPercent(), 0);   io_.print(' ');
  io_.print(arm_.isHomed() ? 1 : 0);   io_.print(' ');
  io_.print(st_.started() ? 1 : 0);    io_.print(' ');
  io_.print(st_.conveyorOn() ? 1 : 0); io_.print(' ');
  io_.println(st_.objectDetected() ? 1 : 0);
}

void CommandParser::doHoming() {
  io_.println(F("INFO HOMING..."));
  reply("HOMING", arm_.runHoming());
}

// Các lệnh làm robot chuyển động / đổi vị trí: chỉ cho phép khi đã START
static bool needsStart(const char* cmd) {
  static const char* const CMDS[] = {"MOVJ", "MOVP", "GRIP", "HOME", "HOMING", "SETHOME"};
  for (const char* c : CMDS)
    if (!strcmp(cmd, c)) return true;
  return false;
}

void CommandParser::execute(char* line) {
  char* cmd = strtok(line, DELIMS);
  if (!cmd) return;
  for (char* c = cmd; *c; c++) *c = toupper(*c);

  float a[4];
  const int n = parseFloats(a, 4);
  if (n < 0) { io_.println(F("ERR BAD_ARGS")); return; }
  if (needsStart(cmd) && !st_.started()) { io_.println(F("ERR NOT_STARTED")); return; }

  if (!strcmp(cmd, "MOVJ")) {
    if (n < 3) { io_.println(F("ERR BAD_ARGS")); return; }
    const JointAngles q = {a[0], a[1], a[2], (n == 4) ? a[3] : arm_.currentJoints().t4};
    reply(cmd, arm_.moveJoints(q));

  } else if (!strcmp(cmd, "MOVP")) {
    if (n < 3) { io_.println(F("ERR BAD_ARGS")); return; }
    const Pose p = {a[0], a[1], a[2], (n == 4) ? a[3] : 0.0f};
    reply(cmd, arm_.movePose(p, n == 3));

  } else if (!strcmp(cmd, "GRIP")) {
    if (n != 1) { io_.println(F("ERR BAD_ARGS")); return; }
    reply(cmd, arm_.setGripper(a[0]));

  } else if (!strcmp(cmd, "HOME")) {
    reply(cmd, arm_.goHome());

  } else if (!strcmp(cmd, "SPEED")) {
    if (n == 1) arm_.setSpeedPercent(a[0]);
    io_.print(F("OK SPEED "));
    io_.println(arm_.speedPercent(), 0);

  } else if (!strcmp(cmd, "STOP")) {
    arm_.emergencyStop();
    reply(cmd, nullptr);

  } else if (!strcmp(cmd, "ENABLE")) {
    if (n != 1) { io_.println(F("ERR BAD_ARGS")); return; }
    if (arm_.isBusy()) { io_.println(F("ERR BUSY")); return; }
    reply(cmd, arm_.setEnabled(a[0] != 0.0f));

  } else if (!strcmp(cmd, "SETHOME")) {
    if (arm_.isBusy()) { io_.println(F("ERR BUSY")); return; }
    arm_.setHomeHere();
    reply(cmd, nullptr);

  } else if (!strcmp(cmd, "HOMING")) {
    doHoming();

  } else if (!strcmp(cmd, "SYS")) {
    if (n != 1) { io_.println(F("ERR BAD_ARGS")); return; }
    if (a[0] != 0.0f) st_.start();
    else              st_.stop();
    reply(cmd, nullptr);
    sendStatus();

  } else if (!strcmp(cmd, "CONV")) {    // CONV 0 = khóa băng tải, 1 = tự động
    if (n != 1) { io_.println(F("ERR BAD_ARGS")); return; }
    st_.setHold(a[0] == 0.0f);
    reply(cmd, nullptr);
    sendStatus();

  } else if (!strcmp(cmd, "STAT") || !strcmp(cmd, "?")) {
    sendStatus();

  } else if (!strcmp(cmd, "IK")) {
    if (n != 4) { io_.println(F("ERR BAD_ARGS")); return; }
    const Pose p = {a[0], a[1], a[2], a[3]};
    JointAngles q;
    const IkResult r = Kinematics::inverse(p, q);
    if (r != IK_OK) { reply(cmd, Kinematics::ikErrorString(r)); return; }
    const char* lim = RobotArm::checkLimits(q);
    io_.print(F("IK "));
    io_.print(q.t1, 2); io_.print(' ');
    io_.print(q.t2, 2); io_.print(' ');
    io_.print(q.t3, 2); io_.print(' ');
    io_.print(q.t4, 2); io_.print(' ');
    io_.println(lim ? lim : "IN_LIMITS");

  } else if (!strcmp(cmd, "FK")) {
    if (n != 4) { io_.println(F("ERR BAD_ARGS")); return; }
    const JointAngles q = {a[0], a[1], a[2], a[3]};
    Pose p;
    Kinematics::forward(q, p);
    io_.print(F("FK "));
    io_.print(p.x, 2); io_.print(' ');
    io_.print(p.y, 2); io_.print(' ');
    io_.print(p.z, 2); io_.print(' ');
    io_.println(p.yaw, 2);

  } else if (!strcmp(cmd, "HELP")) {
    io_.println(F("INFO MOVJ t1 t2 t3 [t4] | MOVP x y z [yaw] | GRIP 0-100 | HOME"));
    io_.println(F("INFO SPEED [1-100] | STOP | ! | ENABLE 0|1 | SETHOME | HOMING"));
    io_.println(F("INFO SYS 0|1 | STAT | ? | IK x y z yaw | FK t1 t2 t3 t4"));
    io_.println(F("INFO CONV 0|1 (khoa / mo khoa bang tai)"));

  } else {
    io_.println(F("ERR UNKNOWN_CMD"));
  }
}
