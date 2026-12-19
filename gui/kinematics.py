"""
Động học thuận / nghịch robot Magician (EEZYbotARM MK2) 4 bậc tự do.

Theo bảng DH (quy ước Craig - DH cải tiến) trong BangDH_VINH.pdf:

    i | a(i-1) | alpha(i-1) |   d(i)  | theta(i)
    1 |   0    |     0      |  140.2  | θ1
    2 |   0    |    -90     |    0    | θ2
    3 |  140   |     0      |    0    | θ3
    4 |  140   |     0      |    0    | -(θ2+θ3)
    5 | 50.24  |    -90     |   20    | θ4
    6 |   0    |     0      |  53.21  | 0

QUAN TRỌNG: các hằng số + giới hạn khớp ở đây phải trùng với include/Config.h
của firmware.
"""
from __future__ import annotations

import math

import numpy as np

# ----------------------------- Thông số DH (mm) -----------------------------
D1 = 140.2
D2 = 0.0
D3 = 0.0
L3 = 140.0
L4 = 140.0
L5 = 50.24
D5 = 20.0
D6 = 53.21

# ----------------------------- Giới hạn khớp (độ) ----------------------------
# Servo khớp 4: góc servo = SERVO4_CENTER + SERVO4_DIR * θ4, giới hạn 18..180°
SERVO4_MIN_ANGLE, SERVO4_MAX_ANGLE = 18.0, 180.0
SERVO4_CENTER, SERVO4_DIR = 99.0, 1
if SERVO4_DIR > 0:
    J4_MIN, J4_MAX = SERVO4_MIN_ANGLE - SERVO4_CENTER, SERVO4_MAX_ANGLE - SERVO4_CENTER
else:
    J4_MIN, J4_MAX = SERVO4_CENTER - SERVO4_MAX_ANGLE, SERVO4_CENTER - SERVO4_MIN_ANGLE

# Khớp: θ1 (đế), θ2 (cánh tay trên), θ3 (khuỷu - góc tương đối), θ4 (xoay đầu kẹp)
JOINT_MIN = [-85.0, -120.0, 20.0, J4_MIN]
JOINT_MAX = [85.0, 0.0, 170.0, J4_MAX]
# Góc tuyệt đối cẳng tay so với phương ngang θ23 = θ2 + θ3 (cơ cấu hình bình hành)
FOREARM_MIN = -60.0
FOREARM_MAX = 90.0

HOME_Q = [0.0, -120.0, 120.0, 0.0]
HOME_GRIP = 100.0


class IKError(ValueError):
    """Điểm không với tới được."""


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


# ------------------------------- Động học thuận ------------------------------
def forward(q) -> tuple[float, float, float, float]:
    """q = (θ1, θ2, θ3, θ4) [độ] -> (x, y, z, yaw) [mm, độ].

    Công thức rút gọn trong PDF:
        A  = l5 + l3*c2 + l4*c23 ;  B = d2 + d3
        Px = A*c1 - B*s1
        Py = A*s1 + B*c1
        Pz = d1 - d5 - d6 - l3*s2 - l4*s23
        yaw = θ1 - θ4  (trục x6 của đầu kẹp, z6 hướng xuống)
    """
    t1, t2, t3, t4 = (math.radians(v) for v in q)
    A = L5 + L3 * math.cos(t2) + L4 * math.cos(t2 + t3)
    B = D2 + D3
    x = A * math.cos(t1) - B * math.sin(t1)
    y = A * math.sin(t1) + B * math.cos(t1)
    z = D1 - D5 - D6 - L3 * math.sin(t2) - L4 * math.sin(t2 + t3)
    yaw = wrap180(q[0] - q[3])
    return x, y, z, yaw


# ------------------------------- Động học nghịch -----------------------------
def inverse(x: float, y: float, z: float, yaw: float, elbow_up: bool = True):
    """(x, y, z, yaw) -> (θ1, θ2, θ3, θ4) [độ]. Ném IKError nếu không với tới.

        B  = d2 + d3
        A  = +sqrt(Px² + Py² - B²)
        θ1 = atan2(Py, Px) - atan2(B, A)
        X  = A - l5 ;  Z = d1 - d5 - d6 - Pz
        D  = (X² + Z² - l3² - l4²) / (2 l3 l4)
        θ3 = atan2(±sqrt(1 - D²), D)
        θ2 = atan2(Z, X) - atan2(l4 s3, l3 + l4 c3)
        θ4 = θ1 - yaw
    """
    B = D2 + D3
    a2 = x * x + y * y - B * B
    if a2 < 0:
        raise IKError("Điểm quá gần trục khớp 1")
    A = math.sqrt(a2)
    t1 = math.atan2(y, x) - math.atan2(B, A)

    X = A - L5
    Z = D1 - D5 - D6 - z
    D = (X * X + Z * Z - L3 * L3 - L4 * L4) / (2 * L3 * L4)
    if D > 1.0 + 1e-6 or D < -1.0 - 1e-6:
        raise IKError("Điểm nằm ngoài vùng làm việc")
    D = max(-1.0, min(1.0, D))
    s3 = math.sqrt(1 - D * D) * (1 if elbow_up else -1)
    t3 = math.atan2(s3, D)
    t2 = math.atan2(Z, X) - math.atan2(L4 * s3, L3 + L4 * D)

    d1 = wrap180(math.degrees(t1))
    d2 = wrap180(math.degrees(t2))
    d3 = wrap180(math.degrees(t3))
    d4 = wrap180(d1 - yaw)
    return [d1, d2, d3, d4]


def check_limits(q) -> str | None:
    """Trả về chuỗi lỗi nếu vượt giới hạn, None nếu hợp lệ."""
    names = ["θ1", "θ2", "θ3", "θ4"]
    for i in range(4):
        if not (JOINT_MIN[i] - 1e-3 <= q[i] <= JOINT_MAX[i] + 1e-3):
            return f"{names[i]}={q[i]:.1f}° ngoài [{JOINT_MIN[i]:.0f}, {JOINT_MAX[i]:.0f}]"
    t23 = q[1] + q[2]
    if not (FOREARM_MIN - 1e-3 <= t23 <= FOREARM_MAX + 1e-3):
        return f"θ2+θ3={t23:.1f}° ngoài [{FOREARM_MIN:.0f}, {FOREARM_MAX:.0f}]"
    return None


# ----------------------- Ma trận DH đầy đủ (để vẽ 3D) ------------------------
def _dh(a: float, alpha_deg: float, d: float, theta_deg: float) -> np.ndarray:
    """Ma trận biến đổi DH cải tiến (Craig): Rx(α) Dx(a) Rz(θ) Dz(d)."""
    ca, sa = math.cos(math.radians(alpha_deg)), math.sin(math.radians(alpha_deg))
    ct, st = math.cos(math.radians(theta_deg)), math.sin(math.radians(theta_deg))
    return np.array([
        [ct, -st, 0, a],
        [st * ca, ct * ca, -sa, -sa * d],
        [st * sa, ct * sa, ca, ca * d],
        [0, 0, 0, 1],
    ])


def dh_table(q):
    t1, t2, t3, t4 = q
    return [
        (0.0, 0.0, D1, t1),
        (0.0, -90.0, D2, t2),
        (L3, 0.0, D3, t3),
        (L4, 0.0, 0.0, -(t2 + t3)),
        (L5, -90.0, D5, t4),
        (0.0, 0.0, D6, 0.0),
    ]


def frames(q) -> list[np.ndarray]:
    """Danh sách ma trận 0T0, 0T1, ..., 0T6."""
    T = np.eye(4)
    out = [T.copy()]
    for row in dh_table(q):
        T = T @ _dh(*row)
        out.append(T.copy())
    return out


if __name__ == "__main__":
    # Tự kiểm tra: công thức rút gọn == chuỗi ma trận DH; IK(FK(q)) == q
    import random

    random.seed(1)
    worst_fk = worst_ik = 0.0
    n = 0
    while n < 2000:
        q = [random.uniform(JOINT_MIN[i], JOINT_MAX[i]) for i in range(4)]
        if check_limits(q):
            continue
        n += 1
        T = frames(q)[-1]
        x, y, z, yaw = forward(q)
        worst_fk = max(worst_fk, float(np.abs(T[:3, 3] - [x, y, z]).max()))
        # Ma trận xoay theo PDF: [c(1-4) s(1-4) 0; s(1-4) -c(1-4) 0; 0 0 -1]
        r = math.radians(q[0] - q[3])
        R = np.array([[math.cos(r), math.sin(r), 0], [math.sin(r), -math.cos(r), 0], [0, 0, -1]])
        worst_fk = max(worst_fk, float(np.abs(T[:3, :3] - R).max()))
        qi = inverse(x, y, z, yaw)
        worst_ik = max(worst_ik, max(abs(wrap180(a - b)) for a, b in zip(q, qi)))
    print(f"FK sai số lớn nhất: {worst_fk:.2e}   IK sai số lớn nhất: {worst_ik:.2e} độ")
    print("HOME:", [round(v, 2) for v in forward(HOME_Q)])
