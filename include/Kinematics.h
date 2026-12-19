/*
 * Kinematics.h - Động học thuận / nghịch theo bảng DH (BangDH_VINH.pdf)
 */
#pragma once
#include <Arduino.h>

struct JointAngles {   // độ
  float t1, t2, t3, t4;
};

struct Pose {          // mm, độ
  float x, y, z, yaw;  // yaw = góc trục x6 của đầu kẹp = θ1 - θ4
};

enum IkResult : int8_t {
  IK_OK          = 0,
  IK_TOO_CLOSE   = -1,   // Px² + Py² < B²
  IK_UNREACHABLE = -2    // |D| > 1
};

namespace Kinematics {
  void        forward(const JointAngles& q, Pose& p);
  IkResult    inverse(const Pose& p, JointAngles& q, bool elbowUp = true);
  const char* ikErrorString(IkResult r);
  float       wrap180(float deg);
}
