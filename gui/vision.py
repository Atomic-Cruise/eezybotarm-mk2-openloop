"""
Xử lý ảnh phân loại vật: 3 màu (đỏ, vàng, xanh dương) × 2 hình (hộp vuông,
trụ tròn đặt đứng). Camera nhìn từ trên xuống: hộp -> hình vuông, trụ -> hình tròn.

* Màu   : lọc ngưỡng HSV cho từng màu (đỏ có 2 dải vì H quấn quanh 0/180).
* Hình  : độ lệch so với elip "ell_err" - khớp elip vào đường bao lồi rồi lấy
          sai lệch bán kính chuẩn hóa trung bình. Trụ (tròn, hoặc elip khi
          nghiêng) ≈ 0.005-0.04; hộp (vuông, hoặc lục giác khi nghiêng thấy cả
          mặt bên) ≈ 0.045-0.095. Không phụ thuộc kích thước vật trong ảnh.
          (Đặc trưng cũ extent = S bao lồi / S chữ nhật bao chỉ còn để tham khảo:
          hộp nghiêng nhẹ đã cho extent ~0.84, lẫn với trụ.)
* Vị trí: homography từ >= 4 cặp điểm  (pixel tâm vật  <->  X, Y robot, mm).

Tự kiểm tra trên ảnh tổng hợp (không cần camera):   python vision.py
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

COLORS = ("red", "yellow", "blue")
SHAPES = ("box", "cyl")
COLOR_VN = {"red": "đỏ", "yellow": "vàng", "blue": "xanh"}
SHAPE_VN = {"box": "hộp", "cyl": "trụ"}
DRAW_BGR = {"red": (0, 0, 255), "yellow": (0, 220, 255), "blue": (255, 90, 0)}

# Ngưỡng mặc định - chỉnh trong coordinates/cauhinh_phanloai.json theo ánh sáng thực tế
DEFAULT_VISION = {
    "camera_index": 0,
    "width": 640,
    "height": 480,
    # Mỗi màu: danh sách dải [[Hmin, Smin, Vmin], [Hmax, Smax, Vmax]] (H của OpenCV: 0..179)
    "hsv": {
        "red": [[[0, 110, 70], [8, 255, 255]], [[170, 110, 70], [179, 255, 255]]],
        "yellow": [[[18, 90, 90], [35, 255, 255]]],
        "blue": [[[95, 110, 50], [130, 255, 255]]],
    },
    "min_area": 200,          # px² - nhỏ hơn: coi là nhiễu (vật 2 cm ≈ 400-1000 px²)
    "max_area": 20000,
    "box_ell_err_min": 0.042,  # ell_err >= ngưỡng -> hộp, nhỏ hơn -> trụ
    # Vùng nhận dạng (pixel): [[x, y], ...] (>= 3 đỉnh đa giác, chọn bằng chuột trong
    # cửa sổ camera) hoặc [x, y, w, h] (chữ nhật); None = cả ảnh.
    "roi": None,
    "roi_margin": 12,         # px - tâm vật phải nằm trong vùng ít nhất chừng này
                              # (bỏ qua chấm mốc dán ở các đỉnh vùng)
}


def roi_polygon(roi) -> np.ndarray | None:
    """Đa giác vùng nhận dạng (N×2, int32) từ giá trị "roi" trong cấu hình."""
    if not roi:
        return None
    if isinstance(roi[0], (list, tuple)):
        pts = np.array(roi, np.int32).reshape(-1, 2)
        return pts if len(pts) >= 3 else None
    x, y, w, h = (int(v) for v in roi)
    return np.array([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], np.int32)


def label_vn(label: str) -> str:
    shape, color = label.split("_")
    return f"{SHAPE_VN[shape]} {COLOR_VN[color]}"


@dataclass
class Detection:
    color: str
    shape: str
    cx: float               # tâm (pixel)
    cy: float
    area: float
    extent: float
    ell_err: float          # độ lệch so với elip: dùng để phân biệt hộp / trụ
    angle: float            # góc cạnh hộp trong ảnh (độ, mod 90)
    box: np.ndarray = field(repr=False)        # 4 đỉnh hình chữ nhật bao (để vẽ)
    contour: np.ndarray = field(repr=False)

    @property
    def label(self) -> str:
        return f"{self.shape}_{self.color}"


def _color_mask(hsv: np.ndarray, ranges) -> np.ndarray:
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    k = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)


def ellipse_error(hull: np.ndarray) -> float:
    """Sai lệch trung bình |r - 1| của đường bao lồi so với elip khớp với nó
    (r = bán kính chuẩn hóa theo elip). Tròn / elip ≈ 0, vuông / lục giác lớn hơn."""
    pts = hull.reshape(-1, 2).astype(np.float32)
    if len(pts) < 3:
        return 1.0
    # Rải điểm đều dọc biên (mỗi ~1 px) để cạnh thẳng dài có trọng số đúng
    dense = []
    for i in range(len(pts)):
        p, q = pts[i], pts[(i + 1) % len(pts)]
        n = max(1, int(np.linalg.norm(q - p)))
        dense.append(p + (q - p) * (np.arange(n)[:, None] / n))
    dense = np.vstack(dense).astype(np.float32)
    if len(dense) < 5:
        return 1.0
    (cx, cy), (w, h), ang = cv2.fitEllipse(dense)
    if w <= 0 or h <= 0:
        return 1.0
    th = math.radians(ang)
    dx, dy = dense[:, 0] - cx, dense[:, 1] - cy
    xr = dx * math.cos(th) + dy * math.sin(th)
    yr = -dx * math.sin(th) + dy * math.cos(th)
    r = np.sqrt((xr / (w / 2)) ** 2 + (yr / (h / 2)) ** 2)
    return float(np.mean(np.abs(r - 1.0)))


def detect(frame: np.ndarray, cfg: dict) -> list[Detection]:
    """Tìm mọi vật đỏ / vàng / xanh trong ảnh BGR có tâm nằm trong vùng nhận dạng.
    Sắp xếp theo diện tích giảm dần.
    Xét cả ảnh rồi lọc theo tâm (không cắt ảnh) để vật nằm sát mép vùng vẫn giữ
    đủ đường bao -> phân biệt hộp / trụ đúng."""
    poly = roi_polygon(cfg.get("roi"))
    poly_f = poly.astype(np.float32) if poly is not None else None
    margin = float(cfg.get("roi_margin", 0))
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)

    out: list[Detection] = []
    for color in COLORS:
        mask = _color_mask(hsv, cfg["hsv"][color])
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if not (cfg["min_area"] <= area <= cfg["max_area"]):
                continue
            hull = cv2.convexHull(c)
            rect = cv2.minAreaRect(hull)
            (_, _), (rw, rh), _ = rect
            if rw * rh <= 0:
                continue
            extent = cv2.contourArea(hull) / (rw * rh)
            m = cv2.moments(hull)
            if m["m00"] <= 0:
                continue
            cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
            if poly_f is not None and \
                    cv2.pointPolygonTest(poly_f, (float(cx), float(cy)), True) < margin:
                continue    # ngoài vùng nhận dạng (hoặc là chấm mốc ở đỉnh vùng)
            box = cv2.boxPoints(rect)
            e = box[1] - box[0]
            angle = math.degrees(math.atan2(e[1], e[0])) % 90.0
            ell = ellipse_error(hull)
            shape = "box" if ell >= cfg["box_ell_err_min"] else "cyl"
            out.append(Detection(color, shape, cx, cy, area, extent, ell, angle,
                                 box.astype(np.int32), c))
    out.sort(key=lambda d: d.area, reverse=True)
    return out


def draw(frame: np.ndarray, dets: list[Detection], calib: "Calibration | None" = None,
         roi=None, target_px=None) -> np.ndarray:
    """Vẽ kết quả nhận dạng lên bản sao của ảnh."""
    img = frame.copy()
    poly = roi_polygon(roi)
    if poly is not None:
        cv2.polylines(img, [poly], True, (255, 255, 0), 2)
    if target_px is not None:
        u, v = int(target_px[0]), int(target_px[1])
        cv2.drawMarker(img, (u, v), (255, 255, 255), cv2.MARKER_CROSS, 24, 2)
    for d in dets:
        col = DRAW_BGR[d.color]
        if d.shape == "box":
            cv2.drawContours(img, [d.box], 0, col, 2)
        else:
            (ex, ey), r = cv2.minEnclosingCircle(d.contour)
            cv2.circle(img, (int(ex), int(ey)), int(r), col, 2)
        cv2.circle(img, (int(d.cx), int(d.cy)), 3, (255, 255, 255), -1)
        txt = f"{d.shape} {d.color} e={d.ell_err:.3f}"
        if calib and calib.ok:
            wx, wy = calib.to_world(d.cx, d.cy)
            txt += f" ({wx:.0f},{wy:.0f})"
        org = (int(d.cx) - 60, int(d.cy) - 12)
        cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
        cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return img


class Calibration:
    """Ánh xạ pixel -> (X, Y) robot trên mặt phẳng băng tải bằng homography."""

    def __init__(self, pixels=None, world=None):
        self.pixels = [list(map(float, p)) for p in (pixels or [])]
        self.world = [list(map(float, p)) for p in (world or [])]
        self.H = None
        self.Hinv = None
        self._fit()

    def _fit(self):
        self.H = self.Hinv = None
        if len(self.pixels) < 4:
            return
        H, _ = cv2.findHomography(np.float32(self.pixels), np.float32(self.world), 0)
        if H is None or abs(np.linalg.det(H)) < 1e-12:
            return
        self.H, self.Hinv = H, np.linalg.inv(H)

    @property
    def ok(self) -> bool:
        return self.H is not None

    def add(self, px, wxy):
        self.pixels.append([float(px[0]), float(px[1])])
        self.world.append([float(wxy[0]), float(wxy[1])])
        self._fit()

    def remove_last(self):
        if self.pixels:
            self.pixels.pop()
            self.world.pop()
            self._fit()

    def clear(self):
        self.pixels.clear()
        self.world.clear()
        self._fit()

    @staticmethod
    def _apply(H, u, v):
        p = H @ np.array([u, v, 1.0])
        return float(p[0] / p[2]), float(p[1] / p[2])

    def to_world(self, u, v):
        return self._apply(self.H, u, v)

    def to_pixel(self, x, y):
        return self._apply(self.Hinv, x, y)

    def angle_to_world(self, u, v, angle_deg) -> float:
        """Đổi hướng một cạnh trong ảnh (độ) sang hướng trong hệ robot (độ)."""
        a = math.radians(angle_deg)
        x0, y0 = self.to_world(u, v)
        x1, y1 = self.to_world(u + 20 * math.cos(a), v + 20 * math.sin(a))
        return math.degrees(math.atan2(y1 - y0, x1 - x0))

    def rms_error(self) -> float | None:
        """Sai số trung bình (mm) của các điểm hiệu chuẩn sau khi khớp."""
        if not self.ok:
            return None
        errs = [math.dist(self.to_world(*p), w) for p, w in zip(self.pixels, self.world)]
        return math.sqrt(sum(e * e for e in errs) / len(errs))

    def to_json(self) -> dict:
        return {"pixels": self.pixels, "world": self.world}


class Camera:
    """Đọc webcam trong luồng riêng, luôn giữ khung hình mới nhất."""

    def __init__(self, index=0, width=640, height=480):
        self.cap = cv2.VideoCapture(int(index), cv2.CAP_DSHOW)
        if not self.cap.isOpened():
            self.cap = cv2.VideoCapture(int(index))
        if not self.cap.isOpened():
            raise RuntimeError(f"Không mở được camera {index}")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self._lock = threading.Lock()
        self._frame = None
        self._t = 0.0
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with self._lock:
                self._frame, self._t = frame, time.time()

    def read(self):
        """Trả về (khung hình, thời điểm chụp) hoặc (None, 0)."""
        with self._lock:
            if self._frame is None:
                return None, 0.0
            return self._frame.copy(), self._t

    def close(self):
        self._running = False
        time.sleep(0.1)
        self.cap.release()


# =========================================================== Tự kiểm tra
def _synthetic_scene():
    """Ảnh băng tải xám có 6 vật (3 màu × 2 hình), hộp xoay các góc khác nhau."""
    img = np.full((480, 640, 3), (90, 90, 90), np.uint8)
    bgr = {"red": (30, 30, 200), "yellow": (40, 210, 230), "blue": (200, 90, 20)}
    truth = []
    for k, color in enumerate(COLORS):
        cx, cy = 110 + 200 * k, 140
        ang = [0, 25, 60][k]
        box = cv2.boxPoints(((cx, cy), (70, 70), ang)).astype(np.int32)
        cv2.fillPoly(img, [box], bgr[color])
        truth.append(("box_" + color, cx, cy, ang % 90))
        cx2, cy2 = 110 + 200 * k, 340
        cv2.circle(img, (cx2, cy2), 38, bgr[color], -1)
        truth.append(("cyl_" + color, cx2, cy2, None))
    noise = np.random.default_rng(0).normal(0, 6, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8), truth


def _render_tilted(shape, tilt_x, tilt_y, yaw, px_per_mm):
    """Ảnh 1 vật 2 cm (hộp 2×2×2 cm / trụ Ø2×2 cm) nghiêng 3D, chiếu song song.
    Bóng của vật lồi = bao lồi các đỉnh chiếu -> hộp nghiêng thấy cả mặt bên."""
    def rot(ax, ay, az):
        ax, ay, az = map(math.radians, (ax, ay, az))
        rx = np.array([[1, 0, 0], [0, math.cos(ax), -math.sin(ax)], [0, math.sin(ax), math.cos(ax)]])
        ry = np.array([[math.cos(ay), 0, math.sin(ay)], [0, 1, 0], [-math.sin(ay), 0, math.cos(ay)]])
        rz = np.array([[math.cos(az), -math.sin(az), 0], [math.sin(az), math.cos(az), 0], [0, 0, 1]])
        return rz @ ry @ rx
    if shape == "box":
        pts = np.array([[x, y, z] for x in (-10, 10) for y in (-10, 10) for z in (0, 20)], float)
    else:
        t = np.linspace(0, 2 * math.pi, 72, endpoint=False)
        c = np.stack([10 * np.cos(t), 10 * np.sin(t)], 1)
        pts = np.vstack([np.c_[c, np.zeros(72)], np.c_[c, np.full(72, 20.0)]])
    uv = (pts @ rot(tilt_x, tilt_y, yaw).T)[:, :2] * px_per_mm + [320, 240]
    hull = cv2.convexHull(np.round(uv * 8).astype(np.int32))
    img = np.full((480, 640, 3), (90, 90, 90), np.uint8)
    cv2.fillPoly(img, [hull], (30, 30, 200), lineType=cv2.LINE_AA, shift=3)
    noise = np.random.default_rng(1).normal(0, 5, img.shape)
    return np.clip(cv2.GaussianBlur(img, (3, 3), 0) + noise, 0, 255).astype(np.uint8)


def _self_test():
    # Vật nghiêng 3D 0..35°, xoay 0..45°, kích thước 2 cm = 24..60 px trong ảnh
    wrong = total = 0
    for ppm in (1.2, 1.8, 3.0):
        for shape in SHAPES:
            for tx in range(0, 36, 5):
                for ty in (0, 10, 20):
                    for yaw in (0, 20, 45):
                        if math.hypot(tx, ty) > 35:
                            continue
                        dets = detect(_render_tilted(shape, tx, ty, yaw, ppm), DEFAULT_VISION)
                        total += 1
                        wrong += not dets or dets[0].shape != shape
    print(f"Vật nghiêng 3D: sai {wrong}/{total}", "OK" if wrong == 0 else "LỖI")

    img, truth = _synthetic_scene()
    dets = detect(img, DEFAULT_VISION)
    ok = True
    for label, cx, cy, ang in truth:
        m = [d for d in dets if math.hypot(d.cx - cx, d.cy - cy) < 10]
        if len(m) != 1 or m[0].label != label:
            print("SAI:", label, [(d.label, round(d.extent, 2)) for d in m])
            ok = False
            continue
        d = m[0]
        dang = abs((d.angle - ang + 45) % 90 - 45) if ang is not None else 0.0
        print(f"  {label:11s} ell_err={d.ell_err:.3f} tâm lệch="
              f"{math.hypot(d.cx - cx, d.cy - cy):.1f}px  góc lệch={dang:.1f}°")
        ok &= dang < 3
    print("Nhận dạng:", "OK" if ok and len(dets) == 6 else f"LỖI ({len(dets)} vật)")

    # Homography: dựng ánh xạ đã biết, khớp lại từ 5 điểm, kiểm tra điểm khác
    Ht = np.array([[0.4, 0.05, 60.0], [-0.03, -0.42, 260.0], [1e-5, 2e-5, 1.0]])
    cal = Calibration()
    for u, v in [(50, 60), (600, 40), (620, 430), (30, 450), (320, 240)]:
        cal.add((u, v), Calibration._apply(Ht, u, v))
    err = max(math.dist(cal.to_world(u, v), Calibration._apply(Ht, u, v))
              for u, v in [(100, 100), (500, 300), (250, 400)])
    print(f"Hiệu chuẩn: rms={cal.rms_error():.2e} mm, sai số điểm kiểm tra={err:.2e} mm",
          "OK" if err < 1e-3 else "LỖI")


if __name__ == "__main__":
    _self_test()
