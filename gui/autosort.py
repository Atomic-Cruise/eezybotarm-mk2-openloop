"""
Phân loại tự động: chờ cảm biến báo có vật (băng tải đã tự dừng) -> camera nhận
màu + hình + vị trí -> robot gắp -> thả vào ô phân loại -> về điểm chờ.

Cấu hình + vị trí đã dạy lưu ở  coordinates/cauhinh_phanloai.json
Vị trí 6 ô phân loại lấy từ   coordinates/<bins_file>  (file điểm dạy của GUI).

Trình tự 1 vật (mỗi lệnh chờ DONE rồi mới gửi lệnh sau; CONV không chờ):
  CONV 0 (khóa băng tải) -> GRIP mở -> MOVP trên vật (z + approach_dz)
  -> MOVP hạ xuống z gắp -> GRIP kẹp
  -> MOVP nâng lên z_travel đồng thời lùi X về phía đế retract_dx (1 lệnh)
  -> MOVP trên ô (z_travel) -> CONV 1 (mở khóa) -> MOVJ ô -> GRIP mở
  -> MOVP nâng lên z_travel -> MOVJ điểm chờ
Khóa băng tải vì tay robot đi sát cảm biến hồng ngoại (dưới tầm đo tối thiểu)
làm cảm biến mất tín hiệu -> băng tải tự chạy lại, chở vật đi trước khi kẹp.
"""
from __future__ import annotations

import copy
import json
import math
import time
from collections import Counter
from pathlib import Path

import kinematics as kin
import vision

COORD_DIR = Path(__file__).resolve().parent.parent / "coordinates"
CONFIG_PATH = COORD_DIR / "cauhinh_phanloai.json"

LABELS = [f"{s}_{c}" for s in vision.SHAPES for c in vision.COLORS]

DEFAULT_CONFIG = {
    "bins_file": "toado_ophanloai.json",
    # loại vật -> số thứ tự ô (1..6) trong bins_file
    "bin_map": {"box_red": 1, "box_yellow": 2, "box_blue": 3,
                "cyl_red": 6, "cyl_yellow": 5, "cyl_blue": 4},
    "pick": None,          # {"x","y","z","yaw"}: điểm gắp đã dạy (z = độ cao kẹp vật)
    "wait_q": None,        # góc khớp điểm chờ (robot nằm ngoài khung hình camera)
    "approach_dz": 40.0,   # hạ xuống điểm gắp từ độ cao z + approach_dz
    "z_travel": 160.0,     # độ cao di chuyển giữa băng tải và ô
    "retract_dx": 0.0,     # mm - vừa nâng vật lên z_travel vừa lùi X về phía đế
                           # (θ2 giảm, θ3 tăng) rồi mới xoay sang ô; 0 = nâng thẳng
    "grip_open": 100,
    "grip_close": 28,      # % độ mở khi kẹp vật 2 cm - chỉnh theo thực tế
    "grip_wait_ms": 300,   # chờ thêm sau khi kẹp / nhả
    "settle_ms": 600,      # chờ vật đứng yên sau khi băng tải dừng
    "capture_frames": 5,   # số khung hình bỏ phiếu
    "max_offset_mm": 60.0, # vật lệch quá xa điểm gắp đã dạy -> không gắp
    "calib": {"pixels": [], "world": []},
    "vision": vision.DEFAULT_VISION,
}


def _merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict) and k not in ("hsv", "bin_map"):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def load_config() -> dict:
    if CONFIG_PATH.exists():
        with open(CONFIG_PATH, encoding="utf-8") as f:
            return _merge(DEFAULT_CONFIG, json.load(f))
    cfg = copy.deepcopy(DEFAULT_CONFIG)
    save_config(cfg)
    return cfg


def save_config(cfg: dict):
    COORD_DIR.mkdir(exist_ok=True)
    with open(CONFIG_PATH, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2, ensure_ascii=False)


def load_bins(cfg: dict) -> list[list[float]]:
    """Góc khớp của các ô phân loại (theo thứ tự trong file)."""
    with open(COORD_DIR / cfg["bins_file"], encoding="utf-8") as f:
        data = json.load(f)
    return [[float(v) for v in w["q"]] for w in data["waypoints"]]


def _jaw_offset(q) -> float:
    """Góc trục 2 ngàm kẹp (y6) trừ yaw, trong hệ robot (độ)."""
    T = kin.frames(q)[6]
    jaw = math.degrees(math.atan2(T[1, 1], T[0, 1]))
    return jaw - kin.forward(q)[3]


def _ik_ok(x, y, z, yaw):
    try:
        q = kin.inverse(x, y, z, yaw)
    except kin.IKError:
        return None
    return None if kin.check_limits(q) else q


class AutoSorter:
    """Máy trạng thái phân loại. host = RobotApp (send, after, _msg, cur_*)."""

    def __init__(self, host, camera: vision.Camera, cfg: dict, calib: vision.Calibration):
        self.host = host
        self.camera = camera
        self.cfg = cfg
        self.calib = calib
        self.state = "off"   # off | wait_obj | settle | capture | run
        self.steps: list[tuple] = []
        self.counts = Counter()
        self.last_result = ""
        self._fails = 0
        self._frames: list = []
        self._t_capture = 0.0
        self._token = 0      # hủy các after() cũ khi dừng

    # ------------------------------------------------------------ điều khiển
    @property
    def running(self) -> bool:
        return self.state != "off"

    def start(self) -> str | None:
        """Bắt đầu. Trả về chuỗi lỗi nếu chưa đủ điều kiện."""
        cfg, h = self.cfg, self.host
        if not cfg.get("pick"):
            return "Chưa dạy điểm gắp"
        if not cfg.get("wait_q"):
            return "Chưa dạy điểm chờ"
        try:
            bins = load_bins(cfg)
        except (OSError, ValueError, KeyError) as e:
            return f"Không đọc được file ô phân loại: {e}"
        for lb in LABELS:
            k = cfg["bin_map"].get(lb)
            if not isinstance(k, int) or not 1 <= k <= len(bins):
                return f"bin_map[{lb}] = {k} không hợp lệ (file có {len(bins)} ô)"
        if not h.cur_started:
            return "Hệ thống chưa START"
        if not h.cur_homed:
            return "Robot chưa HOME"
        if h.cur_busy or h.seq:
            return "Robot đang chạy"
        self.bins = bins
        self._fails = 0
        self._token += 1
        if h.conv_hold:                 # còn khóa từ lúc hiệu chuẩn / lần dừng trước
            h.set_conveyor_hold(False)
        self._run_steps([("GRIP", cfg["grip_open"]), ("MOVJ", cfg["wait_q"])], self._to_wait)
        return None

    def stop(self, reason: str = ""):
        if self.state == "off":
            return
        self.state = "off"
        self.steps = []
        self._token += 1
        if reason:
            # Băng tải vẫn khóa nếu đang gắp dở -> vật không bị chở đi
            extra = " (băng tải vẫn KHÓA)" if self.host.conv_hold else ""
            self.host._msg(f"Phân loại dừng: {reason}{extra}")

    # ------------------------------------------------------- sự kiện từ GUI
    def on_stat(self):
        if self.state == "wait_obj":
            self._check_object()

    def on_done(self):
        if self.state == "run":
            self._next_step()

    def on_error(self, line: str):
        if self.state in ("run", "settle", "capture"):
            self.stop(line)

    # ------------------------------------------------------------ trình tự
    def _later(self, ms, fn):
        tok = self._token
        self.host.after(int(ms), lambda: tok == self._token and fn())

    def _to_wait(self):
        self.state = "wait_obj"
        self.host._msg("Phân loại: chờ vật…")
        self._check_object()

    def _check_object(self):
        h = self.host
        if h.cur_object and not h.cur_busy:
            self.state = "settle"
            self._later(self.cfg["settle_ms"], self._begin_capture)

    def _begin_capture(self):
        if not self.host.cur_object:      # vật đã đi mất
            self.state = "wait_obj"
            return
        self.state = "capture"
        self._frames = []
        self._t_capture = time.time()
        self._poll_capture()

    def _poll_capture(self):
        frame, t = self.camera.read()
        if frame is not None and t > self._t_capture:
            self._t_capture = t
            self._frames.append(vision.detect(frame, self.cfg["vision"]))
        if len(self._frames) >= self.cfg["capture_frames"]:
            self._decide()
        else:
            self._later(60, self._poll_capture)

    def _pick_target(self, dets):
        """Chọn vật cần gắp trong 1 khung hình."""
        if not dets:
            return None
        if self.calib.ok:
            px, py = self.cfg["pick"]["x"], self.cfg["pick"]["y"]
            best = min(dets, key=lambda d: math.dist(self.calib.to_world(d.cx, d.cy), (px, py)))
            if math.dist(self.calib.to_world(best.cx, best.cy), (px, py)) > self.cfg["max_offset_mm"]:
                return None
            return best
        return dets[0]   # chưa hiệu chuẩn: vật lớn nhất

    def _decide(self):
        targets = [d for d in (self._pick_target(f) for f in self._frames) if d]
        if len(targets) < max(1, len(self._frames) // 2):
            self._fails += 1
            if self._fails >= 3:
                self.stop("không nhận được vật trong vùng gắp (3 lần)")
                return
            self.host._msg(f"Phân loại: chưa thấy vật rõ, thử lại ({self._fails}/3)")
            self.state = "settle"
            self._later(800, self._begin_capture)
            return
        self._fails = 0
        label = Counter(d.label for d in targets).most_common(1)[0][0]
        sel = [d for d in targets if d.label == label]

        pick = self.cfg["pick"]
        if self.calib.ok:
            pts = [self.calib.to_world(d.cx, d.cy) for d in sel]
            x = sum(p[0] for p in pts) / len(pts)
            y = sum(p[1] for p in pts) / len(pts)
        else:
            x, y = pick["x"], pick["y"]
        z = pick["z"]
        yaw = self._grip_yaw(label, sel, x, y, z)
        err = self._plan(label, x, y, z, yaw)
        if err:
            self.stop(err)

    def _grip_yaw(self, label, sel, x, y, z) -> float:
        """Hộp: xoay đầu kẹp cho 2 ngàm vuông góc mặt hộp. Trụ: giữ yaw đã dạy."""
        yaw0 = self.cfg["pick"]["yaw"]
        if not label.startswith("box") or not self.calib.ok:
            return yaw0
        # góc cạnh hộp trong hệ robot (trung bình theo mod 90 bằng vector góc ×4)
        s = c = 0.0
        for d in sel:
            a = math.radians(self.calib.angle_to_world(d.cx, d.cy, d.angle) * 4)
            s, c = s + math.sin(a), c + math.cos(a)
        edge = math.degrees(math.atan2(s, c)) / 4
        q0 = _ik_ok(x, y, z, yaw0)
        off = _jaw_offset(q0) if q0 else -90.0
        # trục ngàm (yaw + off) song song pháp tuyến mặt hộp (edge + k·90)
        cands = [kin.wrap180(edge - off + k * 90) for k in range(4)]
        cands.sort(key=lambda a: abs(kin.wrap180(a - yaw0)))
        for a in cands:
            if _ik_ok(x, y, z, a) and _ik_ok(x, y, z + self.cfg["approach_dz"], a):
                return a
        return yaw0

    def _plan(self, label, x, y, z, yaw) -> str | None:
        cfg = self.cfg
        zt, za = cfg["z_travel"], z + cfg["approach_dz"]
        qbin = self.bins[cfg["bin_map"][label] - 1]
        bx, by, _, byaw = kin.forward(qbin)
        # Kẹp xong: nâng lên z_travel và đồng thời lùi X về phía đế retract_dx
        # (θ2 giảm, θ3 tăng) trong 1 lệnh MOVP để đầu kẹp tránh cảm biến khi xoay
        # sang ô. Firmware nội suy theo góc khớp nên đầu kẹp đi lên gần như thẳng
        # đứng lúc đầu rồi mới cong về phía đế -> không kéo lê vật trên băng tải.
        lift = (x - cfg["retract_dx"], y, zt, yaw)
        above_bin = (bx, by, zt, byaw)
        poses = [(x, y, za, yaw), (x, y, z, yaw), lift, above_bin]
        for p in poses:
            if _ik_ok(*p) is None:
                return f"không tới được ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f}, yaw {p[3]:.0f})"
        if kin.check_limits(qbin):
            return f"ô {cfg['bin_map'][label]} vượt giới hạn khớp"
        self.last_result = (f"{vision.label_vn(label)} tại ({x:.0f}, {y:.0f}) yaw {yaw:.0f}°"
                            f" -> ô {cfg['bin_map'][label]}")
        self.host._msg("Phân loại: " + self.last_result)
        # Khóa băng tải suốt lúc gắp: tay robot đi sát cảm biến (dưới tầm đo
        # tối thiểu) làm cảm biến mất tín hiệu -> băng tải chạy, chở vật đi.
        # Chỉ mở lại khi vật đã nhấc lên và robot đã ra tới trên ô (xa cảm biến).
        steps = [
            ("CONV", 0),
            ("GRIP", cfg["grip_open"]),
            ("MOVP", poses[0]), ("MOVP", poses[1]),
            ("GRIP", cfg["grip_close"]), ("WAIT", cfg["grip_wait_ms"]),
            ("MOVP", lift),
            ("MOVP", above_bin),
            ("CONV", 1),
            ("MOVJ", qbin),
            ("GRIP", cfg["grip_open"]), ("WAIT", cfg["grip_wait_ms"]),
            ("MOVP", above_bin),
            ("MOVJ", cfg["wait_q"]),
        ]

        def finished():
            self.counts[label] += 1
            self._to_wait()
        self._run_steps(steps, finished)
        return None

    def _run_steps(self, steps, on_finish):
        self.state = "run"
        self.steps = list(steps)
        self._on_finish = on_finish
        self._next_step()

    def _next_step(self):
        if self.state != "run":
            return
        if not self.steps:
            self._on_finish()
            return
        kind, arg = self.steps.pop(0)
        h = self.host
        if kind == "WAIT":
            self._later(arg, self._next_step)
        elif kind == "CONV":            # không chờ DONE -> sang bước sau ngay
            h.set_conveyor_hold(not arg)
            self._next_step()
        elif kind == "GRIP":
            h.grip_var.set(arg)
            h.send(f"GRIP {arg:.0f}")
        elif kind == "MOVJ":
            h.target_q = list(arg)
            h._refresh_target_widgets()
            h.send("MOVJ " + " ".join(f"{v:.2f}" for v in arg))
        elif kind == "MOVP":
            h.send("MOVP " + " ".join(f"{v:.2f}" for v in arg))
