#include "Kinematics.h"
#include "Config.h"

namespace Kinematics {

float wrap180(float deg) {
  while (deg > 180.0f)   deg -= 360.0f;
  while (deg <= -180.0f) deg += 360.0f;
  return deg;
}

/*
 * A  = l5 + l3*c2 + l4*c23 ;  B = d2 + d3
 * Px = A*c1 - B*s1
 * Py = A*s1 + B*c1
 * Pz = d1 - d5 - d6 - l3*s2 - l4*s23
 * yaw = θ1 - θ4
 */
void forward(const JointAngles& q, Pose& p) {
  const float t1 = radians(q.t1);
  const float t2 = radians(q.t2);
  const float t23 = radians(q.t2 + q.t3);

  const float A = DH_L5 + DH_L3 * cosf(t2) + DH_L4 * cosf(t23);
  const float B = DH_D2 + DH_D3;

  p.x   = A * cosf(t1) - B * sinf(t1);
  p.y   = A * sinf(t1) + B * cosf(t1);
  p.z   = DH_D1 - DH_D5 - DH_D6 - DH_L3 * sinf(t2) - DH_L4 * sinf(t23);
  p.yaw = wrap180(q.t1 - q.t4);
}

/*
 * B  = d2 + d3 ; A = +sqrt(Px² + Py² - B²)
 * θ1 = atan2(Py, Px) - atan2(B, A)
 * X  = A - l5 ; Z = d1 - d5 - d6 - Pz
 * D  = (X² + Z² - l3² - l4²) / (2 l3 l4)
 * θ3 = atan2(±sqrt(1 - D²), D)
 * θ2 = atan2(Z, X) - atan2(l4 s3, l3 + l4 c3)
 * θ4 = θ1 - yaw
 */
IkResult inverse(const Pose& p, JointAngles& q, bool elbowUp) {
  const float B  = DH_D2 + DH_D3;
  const float A2 = p.x * p.x + p.y * p.y - B * B;
  if (A2 < 0.0f) return IK_TOO_CLOSE;
  const float A  = sqrtf(A2);
  const float t1 = atan2f(p.y, p.x) - atan2f(B, A);

  const float X = A - DH_L5;
  const float Z = DH_D1 - DH_D5 - DH_D6 - p.z;
  float D = (X * X + Z * Z - DH_L3 * DH_L3 - DH_L4 * DH_L4) / (2.0f * DH_L3 * DH_L4);
  if (D > 1.0001f || D < -1.0001f) return IK_UNREACHABLE;
  D = constrain(D, -1.0f, 1.0f);

  float s3 = sqrtf(1.0f - D * D);
  if (!elbowUp) s3 = -s3;
  const float t3 = atan2f(s3, D);
  const float t2 = atan2f(Z, X) - atan2f(DH_L4 * s3, DH_L3 + DH_L4 * D);

  q.t1 = wrap180(degrees(t1));
  q.t2 = wrap180(degrees(t2));
  q.t3 = wrap180(degrees(t3));
  q.t4 = wrap180(q.t1 - p.yaw);
  return IK_OK;
}

const char* ikErrorString(IkResult r) {
  switch (r) {
    case IK_OK:          return "OK";
    case IK_TOO_CLOSE:   return "IK_TOO_CLOSE";
    case IK_UNREACHABLE: return "IK_UNREACHABLE";
  }
  return "IK_ERROR";
}

}  // namespace Kinematics
