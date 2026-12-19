"""
Kết nối tới robot:
  * SerialLink : giao tiếp Arduino Mega qua cổng COM (pyserial)
  * SimLink    : bộ mô phỏng firmware (cùng giao thức) để chạy GUI khi chưa có robot

Cả hai có cùng giao diện: send(line), read_lines(), close(), name.
"""
from __future__ import annotations

import math
import queue
import threading
import time

import serial
import serial.tools.list_ports

import kinematics as kin


def list_ports() -> list[str]:
    return [p.device for p in sorted(serial.tools.list_ports.comports())]


class SerialLink:
    is_sim = False

    def __init__(self, port: str, baud: int = 115200):
        self.name = port
        # Mở cổng sẽ làm Mega reset (DTR) -> firmware in "READY" sau ~2 s
        self._ser = serial.Serial(port, baud, timeout=0.05, write_timeout=1)
        self._rx: queue.Queue[str] = queue.Queue()
        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self):
        buf = b""
        while self._running:
            try:
                data = self._ser.read(256)
            except (serial.SerialException, OSError) as e:
                self._rx.put(f"ERR SERIAL_LOST {e}")
                self._running = False
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", "replace").strip()
                if text:
                    self._rx.put(text)

    def send(self, line: str):
        payload = line if line == "!" else line + "\n"
        self._ser.write(payload.encode("ascii", "replace"))

    def read_lines(self) -> list[str]:
        out = []
        while True:
            try:
                out.append(self._rx.get_nowait())
            except queue.Empty:
                return out

    def close(self):
        self._running = False
        try:
            self._ser.close()
        except Exception:
            pass


class SimLink:
    """Mô phỏng firmware: nhận đúng các lệnh và trả lời giống Arduino."""

    is_sim = True
    name = "Mô phỏng"
    VMAX = [30.0, 25.0, 25.0, 180.0]   # độ/s ở 100%, giống Config.h
    GRIP_SPEED_PCT = 200.0              # %/s ở 100%

    def __init__(self):
        self._rx: queue.Queue[str] = queue.Queue()
        self._lock = threading.Lock()
        self.q = list(kin.HOME_Q)
        self.grip = kin.HOME_GRIP
        self.speed = 50.0
        self.enabled = True
        self.homed = False  # giống firmware: phải HOMING / SETHOME trước khi chạy
        self.started = False  # giống firmware: phải START (SYS 1) robot mới chạy
        self.obj = False      # cảm biến vật (mô phỏng bằng lệnh SIMOBJ 0|1)
        self.hold = False     # khóa băng tải (lệnh CONV 0|1)
        self._move = None   # (q0, q1, t0, T)
        self._gmove = None  # (g0, g1, t0, T)
        self._done_pending = False
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()
        self._rx.put("READY Magician 4DOF (SIM)")
        self._rx.put(self._stat())

    # ---------------------------------------------------------------- helpers
    def _busy(self):
        return self._move is not None or self._gmove is not None

    def _stat(self):
        x, y, z, yaw = kin.forward(self.q)
        v = list(self.q) + [x, y, z, yaw]
        return ("STAT " + " ".join(f"{a:.2f}" for a in v) +
                f" {self.grip:.1f} {int(self._busy())} {int(self.enabled)} {self.speed:.0f}"
                f" {int(self.homed)} {int(self.started)}"
                f" {int(self.started and not self.obj and not self.hold)}"
                f" {int(self.obj)}")

    def _start_move(self, q):
        k = self.speed / 100.0
        T = max(abs(q[i] - self.q[i]) / (self.VMAX[i] * k) for i in range(4))
        self._done_pending = True
        if T > 0:
            self._move = (list(self.q), list(q), time.time(), max(T * 1.5, 0.2))

    def _loop(self):
        last_stat = 0.0
        while self._running:
            time.sleep(0.02)
            with self._lock:
                now = time.time()
                if self._move:
                    q0, q1, t0, T = self._move
                    u = min(1.0, (now - t0) / T)
                    s = 0.5 - 0.5 * math.cos(math.pi * u)   # biên dạng mượt
                    self.q = [a + (b - a) * s for a, b in zip(q0, q1)]
                    if u >= 1.0:
                        self._move = None
                if self._gmove:
                    g0, g1, t0, T = self._gmove
                    u = min(1.0, (now - t0) / T)
                    self.grip = g0 + (g1 - g0) * u
                    if u >= 1.0:
                        self._gmove = None
                if self._done_pending and not self._busy():
                    self._done_pending = False
                    self._rx.put("DONE")
                    self._rx.put(self._stat())
                elif self._busy() and now - last_stat >= 0.1:
                    last_stat = now
                    self._rx.put(self._stat())

    # -------------------------------------------------------------- interface
    def send(self, line: str):
        with self._lock:
            self._rx.put(self._handle(line.strip()))

    def _handle(self, line: str) -> str:
        if line in ("!", "STOP"):
            self._move = self._gmove = None
            self._done_pending = False
            return "OK STOP"
        parts = line.replace(",", " ").split()
        if not parts:
            return "ERR UNKNOWN_CMD"
        cmd = parts[0].upper()
        try:
            a = [float(v) for v in parts[1:]]
        except ValueError:
            return "ERR BAD_ARGS"

        if cmd in ("STAT", "?"):
            return self._stat()
        if cmd in ("MOVJ", "MOVP", "GRIP", "HOME", "HOMING", "SETHOME") and not self.started:
            return "ERR NOT_STARTED"
        if cmd == "SYS":
            if len(a) != 1:
                return "ERR BAD_ARGS"
            if a[0]:
                self.started = True
            else:
                # Giống firmware: dừng khi đang chạy dở -> phải homing lại
                if self._move:
                    self.homed = False
                self._move = self._gmove = None
                self._done_pending = False
                self.started = False
            self._rx.put("OK SYS")
            return self._stat()
        if cmd == "CONV":     # 0 = khóa băng tải, 1 = tự động theo cảm biến
            if len(a) != 1:
                return "ERR BAD_ARGS"
            self.hold = not a[0]
            self._rx.put("OK CONV")
            return self._stat()
        if cmd == "SIMOBJ":   # chỉ có trong mô phỏng: giả lập cảm biến có / hết vật
            self.obj = bool(a and a[0])
            return self._stat()
        if cmd == "SPEED":
            if a:
                self.speed = min(100.0, max(1.0, a[0]))
            return f"OK SPEED {self.speed:.0f}"
        if cmd == "ENABLE":
            if self._busy():
                return "ERR BUSY"
            return "OK ENABLE" if (a and a[0]) else "ERR NO_ENABLE_PIN"
        if cmd == "SETHOME":
            self.q[:3] = kin.HOME_Q[:3]
            self.homed = True
            return "OK SETHOME"
        if cmd == "HOMING":
            if self._busy():
                return "ERR BUSY"
            self._rx.put("INFO HOMING...")
            # Giống firmware: 3 khớp về HOME, rồi khớp 4 về giữa, kẹp mở (HOME_GRIP)
            self._start_move(list(kin.HOME_Q))
            g = kin.HOME_GRIP
            if abs(g - self.grip) > 0.01:
                T = abs(g - self.grip) / (self.GRIP_SPEED_PCT * self.speed / 100.0)
                self._gmove = (self.grip, g, time.time(), T)
            self.homed = True
            return "OK HOMING"
        if cmd == "GRIP":
            if len(a) != 1:
                return "ERR BAD_ARGS"
            g = min(100.0, max(0.0, a[0]))
            self._done_pending = True
            if abs(g - self.grip) > 0.01:
                T = abs(g - self.grip) / (self.GRIP_SPEED_PCT * self.speed / 100.0)
                self._gmove = (self.grip, g, time.time(), T)
            return "OK GRIP"
        if cmd == "FK" and len(a) == 4:
            return "FK " + " ".join(f"{v:.2f}" for v in kin.forward(a))
        if cmd == "IK" and len(a) == 4:
            try:
                q = kin.inverse(*a)
            except kin.IKError:
                return "ERR IK_UNREACHABLE"
            return "IK " + " ".join(f"{v:.2f}" for v in q) + " " + (
                "IN_LIMITS" if kin.check_limits(q) is None else "LIMIT")

        if cmd in ("MOVJ", "MOVP", "HOME"):
            if self._busy():
                return "ERR BUSY"
            if not self.homed:
                return "ERR NOT_HOMED"
            if cmd == "HOME":
                q = list(kin.HOME_Q)
            elif cmd == "MOVJ":
                if len(a) not in (3, 4):
                    return "ERR BAD_ARGS"
                q = a if len(a) == 4 else a + [self.q[3]]
            else:
                if len(a) not in (3, 4):
                    return "ERR BAD_ARGS"
                try:
                    q = kin.inverse(a[0], a[1], a[2], a[3] if len(a) == 4 else 0.0)
                except kin.IKError:
                    return "ERR IK_UNREACHABLE"
                if len(a) == 3:
                    q[3] = self.q[3]
            if kin.check_limits(q):
                return "ERR LIMIT"
            self._start_move(q)
            return f"OK {cmd}"
        return "ERR UNKNOWN_CMD"

    def read_lines(self) -> list[str]:
        out = []
        while True:
            try:
                out.append(self._rx.get_nowait())
            except queue.Empty:
                return out

    def close(self):
        self._running = False
