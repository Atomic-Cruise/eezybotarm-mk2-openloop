"""
Cửa sổ Camera - Phân loại tự động (mở từ nút "📷 Camera / Phân loại" trong app.py).

* Xem camera trực tiếp + kết quả nhận dạng (màu, hình, extent, tọa độ robot).
* Dạy điểm gắp / điểm chờ, hiệu chuẩn camera (pixel -> X, Y robot).
* Chạy / dừng phân loại tự động, đếm số vật mỗi loại.
"""
from __future__ import annotations

import os
import tkinter as tk
from tkinter import messagebox, ttk

import cv2
import numpy as np
from PIL import Image, ImageTk

import autosort
import kinematics as kin
import vision


class SortWindow(tk.Toplevel):
    VIEW_W, VIEW_H = 640, 480

    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.title("Camera – Phân loại tự động")
        self.cfg = autosort.load_config()
        self.calib = vision.Calibration(**self.cfg["calib"])
        self.camera: vision.Camera | None = None
        self.sorter: autosort.AutoSorter | None = None
        self._pending_px = None      # pixel tâm vật chờ ghép với tọa độ robot
        self._roi_pick: list | None = None   # đang chọn vùng: các điểm đã bấm (pixel ảnh)
        self._scale = 1.0            # tỉ lệ ảnh hiển thị / ảnh camera
        self._frame_wh = None        # (w, h) ảnh camera
        self._photo = None
        self._last_dets: list[vision.Detection] = []

        self._build()
        self._refresh_info()
        self.protocol("WM_DELETE_WINDOW", self.close)
        self.after(66, self._update_view)

    # ================================================================== UI
    def _build(self):
        left = ttk.Frame(self, padding=6)
        left.pack(side="left", fill="both")
        # Ảnh trống làm nền: có ảnh thì width/height của Label tính theo pixel
        # (không có ảnh thì Tk hiểu là số ký tự -> cửa sổ rộng gấp nhiều lần màn hình)
        self._blank = tk.PhotoImage(width=self.VIEW_W, height=self.VIEW_H)
        self.view = tk.Label(left, image=self._blank, compound="center", bg="#222222",
                             text="Camera chưa mở", fg="white")
        self.view.pack()
        self.view.bind("<Button-1>", self._on_view_click)
        self.view.bind("<Button-3>", lambda _e: self.roi_cancel())
        self.det_lbl = ttk.Label(left, font=("Consolas", 10), anchor="w", justify="left")
        self.det_lbl.pack(fill="x", pady=(4, 0))

        right = ttk.Frame(self, padding=6)
        right.pack(side="left", fill="y")

        # ---- Camera
        fr = ttk.Labelframe(right, text="Camera", padding=6)
        fr.pack(fill="x", pady=(0, 6))
        row = ttk.Frame(fr)
        row.pack(fill="x")
        ttk.Label(row, text="Số camera:").pack(side="left")
        self.cam_idx = tk.StringVar(value=str(self.cfg["vision"]["camera_index"]))
        ttk.Spinbox(row, from_=0, to=9, width=3, textvariable=self.cam_idx).pack(side="left", padx=4)
        self.cam_btn = ttk.Button(row, text="Mở camera", command=self.toggle_camera)
        self.cam_btn.pack(side="left", padx=4)
        ttk.Button(row, text="Sửa cấu hình…", command=self.open_config).pack(side="left", padx=4)
        ttk.Button(row, text="Tải lại", command=self.reload_config).pack(side="left")
        row = ttk.Frame(fr)
        row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="Chọn vùng nhận dạng (4 điểm)",
                   command=self.roi_start).pack(side="left")
        ttk.Button(row, text="Bỏ vùng (cả ảnh)", command=self.roi_clear).pack(side="left", padx=4)
        self.roi_lbl = ttk.Label(fr, font=("Consolas", 9), wraplength=380, justify="left")
        self.roi_lbl.pack(fill="x", pady=(4, 0))

        # ---- Dạy vị trí
        fr = ttk.Labelframe(right, text="Dạy vị trí (jog robot rồi bấm ghi)", padding=6)
        fr.pack(fill="x", pady=(0, 6))
        row = ttk.Frame(fr)
        row.pack(fill="x")
        ttk.Button(row, text="Ghi điểm GẮP", command=self.teach_pick).pack(side="left")
        ttk.Button(row, text="Ghi điểm CHỜ", command=self.teach_wait).pack(side="left", padx=4)
        ttk.Button(row, text="Về điểm chờ", command=self.goto_wait).pack(side="left")
        self.teach_lbl = ttk.Label(fr, font=("Consolas", 9), justify="left")
        self.teach_lbl.pack(fill="x", pady=(4, 0))

        # ---- Hiệu chuẩn
        fr = ttk.Labelframe(right, text="Hiệu chuẩn camera (≥ 4 điểm, trải đều vùng gắp)",
                            padding=6)
        fr.pack(fill="x", pady=(0, 6))
        ttk.Label(fr, wraplength=380, justify="left", text=(
            "① Robot ở điểm chờ, đặt 1 vật trong khung hình → bấm 'Chụp tâm vật'.\n"
            "② Jog đầu kẹp tới ngay tâm vật (đúng độ cao gắp) → bấm 'Ghi tọa độ robot'.\n"
            "Lặp lại ở các vị trí khác nhau.")).pack(fill="x")
        row = ttk.Frame(fr)
        row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="① Chụp tâm vật", command=self.calib_capture).pack(side="left")
        ttk.Button(row, text="② Ghi tọa độ robot", command=self.calib_record).pack(side="left", padx=4)
        ttk.Button(row, text="Xóa điểm cuối", command=self.calib_undo).pack(side="left")
        ttk.Button(row, text="Xóa hết", command=self.calib_clear).pack(side="left", padx=4)
        self.calib_lbl = ttk.Label(fr, font=("Consolas", 9))
        self.calib_lbl.pack(fill="x", pady=(4, 0))

        # ---- Tự động
        fr = ttk.Labelframe(right, text="Phân loại tự động", padding=6)
        fr.pack(fill="x", pady=(0, 6))
        row = ttk.Frame(fr)
        row.pack(fill="x")
        ttk.Button(row, text="▶ Bắt đầu", style="Start.TButton",
                   command=self.start_auto).pack(side="left", fill="x", expand=True)
        ttk.Button(row, text="■ Dừng", style="SysStop.TButton",
                   command=self.stop_auto).pack(side="left", fill="x", expand=True, padx=(4, 0))
        self.auto_lbl = ttk.Label(fr, font=("Segoe UI", 9, "bold"), wraplength=380)
        self.auto_lbl.pack(fill="x", pady=(4, 0))
        self.count_lbl = ttk.Label(fr, font=("Consolas", 10), justify="left")
        self.count_lbl.pack(fill="x", pady=(4, 0))

    # ============================================================== Camera
    def toggle_camera(self):
        if self.camera:
            self.stop_auto()
            self.camera.close()
            self.camera = None
            self.cam_btn.config(text="Mở camera")
            self.view.config(image=self._blank, text="Camera chưa mở")
            return
        v = self.cfg["vision"]
        try:
            idx = int(self.cam_idx.get())
            self.camera = vision.Camera(idx, v["width"], v["height"])
        except (ValueError, RuntimeError) as e:
            messagebox.showerror("Camera", str(e), parent=self)
            return
        if v["camera_index"] != idx:
            v["camera_index"] = idx
            autosort.save_config(self.cfg)
        self.cam_btn.config(text="Đóng camera")

    def _update_view(self):
        try:
            if self.camera:
                frame, _ = self.camera.read()
                if frame is not None:
                    self._show(frame)
            self._refresh_auto()
        finally:
            self.after(66, self._update_view)

    def _show(self, frame):
        v = self.cfg["vision"]
        dets = vision.detect(frame, v)
        self._last_dets = dets
        target = None
        pick = self.cfg.get("pick")
        if pick and self.calib.ok:
            target = self.calib.to_pixel(pick["x"], pick["y"])
        img = vision.draw(frame, dets, self.calib, v.get("roi"), target)
        if self._pending_px:
            u, w = (int(a) for a in self._pending_px)
            cv2.drawMarker(img, (u, w), (0, 255, 0), cv2.MARKER_TILTED_CROSS, 20, 2)
        if self._roi_pick:
            pts = [(int(a), int(b)) for a, b in self._roi_pick]
            for i, p in enumerate(pts):
                cv2.drawMarker(img, p, (255, 0, 255), cv2.MARKER_CROSS, 18, 2)
                cv2.putText(img, str(i + 1), (p[0] + 6, p[1] - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
                if i:
                    cv2.line(img, pts[i - 1], p, (255, 0, 255), 1)
        h, w = img.shape[:2]
        self._frame_wh = (w, h)
        scale = min(self.VIEW_W / w, self.VIEW_H / h)
        self._scale = scale
        rgb = Image.fromarray(img[:, :, ::-1])
        if scale != 1:
            rgb = rgb.resize((int(w * scale), int(h * scale)))
        self._photo = ImageTk.PhotoImage(rgb)
        self.view.config(image=self._photo, text="")
        lines = [f"{vision.label_vn(d.label):10s} lệch elip={d.ell_err:.3f}  "
                 f"tâm=({d.cx:.0f},{d.cy:.0f})px  S={d.area:.0f}px²" for d in dets[:4]]
        self.det_lbl.config(text="\n".join(lines) if lines else "Không thấy vật")

    # =================================================== Vùng nhận dạng
    def roi_start(self):
        if not self.camera:
            messagebox.showwarning("Vùng nhận dạng", "Chưa mở camera", parent=self)
            return
        if self.sorter and self.sorter.running:
            messagebox.showwarning("Vùng nhận dạng", "Dừng phân loại tự động trước", parent=self)
            return
        self._roi_pick = []
        self._refresh_info()

    def roi_cancel(self):
        if self._roi_pick is not None:
            self._roi_pick = None
            self._refresh_info()

    def roi_clear(self):
        self._roi_pick = None
        self.cfg["vision"]["roi"] = None
        self._save()

    def _on_view_click(self, e):
        if self._roi_pick is None or not self._photo or not self._frame_wh:
            return
        # Ảnh nằm giữa Label -> trừ phần lề rồi đổi về pixel ảnh camera
        ox = (self.view.winfo_width() - self._photo.width()) / 2
        oy = (self.view.winfo_height() - self._photo.height()) / 2
        fw, fh = self._frame_wh
        u = min(max((e.x - ox) / self._scale, 0), fw - 1)
        v = min(max((e.y - oy) / self._scale, 0), fh - 1)
        self._roi_pick.append((u, v))
        if len(self._roi_pick) < 4:
            self._refresh_info()
            return
        # Đủ 4 điểm: sắp theo thứ tự vòng quanh (bấm theo thứ tự nào cũng được)
        hull = cv2.convexHull(np.array(self._roi_pick, np.float32)).reshape(-1, 2)
        self._roi_pick = None
        if len(hull) < 4 or cv2.contourArea(hull) < 400:
            messagebox.showwarning("Vùng nhận dạng", "4 điểm phải tạo thành một tứ giác lồi "
                                   "đủ lớn – hãy chọn lại", parent=self)
            self._refresh_info()
            return
        self.cfg["vision"]["roi"] = [[int(round(x)), int(round(y))] for x, y in hull]
        self._save()
        self.app._msg("Đã lưu vùng nhận dạng")

    # ============================================================ Cấu hình
    def _save(self):
        self.cfg["calib"] = self.calib.to_json()
        autosort.save_config(self.cfg)
        self._refresh_info()

    def open_config(self):
        autosort.save_config(self.cfg)
        os.startfile(autosort.CONFIG_PATH)   # mở bằng trình soạn thảo mặc định (Windows)

    def reload_config(self):
        if self.sorter and self.sorter.running:
            messagebox.showwarning("Cấu hình", "Dừng phân loại trước khi tải lại", parent=self)
            return
        try:
            self.cfg = autosort.load_config()
        except (OSError, ValueError) as e:
            messagebox.showerror("Cấu hình", f"File cấu hình lỗi:\n{e}", parent=self)
            return
        self.calib = vision.Calibration(**self.cfg["calib"])
        self._refresh_info()
        self.app._msg("Đã tải lại cấu hình phân loại")

    def _refresh_info(self):
        p, w = self.cfg.get("pick"), self.cfg.get("wait_q")
        t1 = (f"Gắp: X={p['x']:.1f} Y={p['y']:.1f} Z={p['z']:.1f} yaw={p['yaw']:.1f}"
              if p else "Gắp: (chưa dạy)")
        t2 = f"Chờ: θ={[round(v, 1) for v in w]}" if w else "Chờ: (chưa dạy)"
        self.teach_lbl.config(text=t1 + "\n" + t2)
        n = len(self.calib.pixels)
        if self.calib.ok:
            txt = f"{n} điểm – sai số {self.calib.rms_error():.1f} mm (định vị BẬT)"
        else:
            txt = f"{n} điểm – cần ≥ 4 (chưa định vị: gắp tại điểm gắp đã dạy)"
        if self._pending_px:
            txt += "\nĐã chụp tâm vật, chờ ② Ghi tọa độ robot"
        self.calib_lbl.config(text=txt)

        if self._roi_pick is not None:
            n = 4 - len(self._roi_pick)
            txt = (f"Bấm lần lượt vào 4 chấm xanh trên ảnh (còn {n} điểm). "
                   "Chuột phải để hủy.")
        elif vision.roi_polygon(self.cfg["vision"].get("roi")) is not None:
            txt = "Vùng nhận dạng: trong khung xanh nhạt (chỉ xét vật có tâm nằm trong)"
        else:
            txt = "Vùng nhận dạng: cả ảnh"
        self.roi_lbl.config(text=txt)

    # ============================================================ Dạy điểm
    def _robot_ready(self) -> bool:
        if self.sorter and self.sorter.running:
            messagebox.showwarning("Phân loại", "Dừng phân loại tự động trước", parent=self)
            return False
        if not self.app.cur_homed:
            messagebox.showwarning("Robot", "Robot chưa HOME – vị trí không tin cậy", parent=self)
            return False
        return True

    def teach_pick(self):
        if not self._robot_ready():
            return
        x, y, z, yaw = kin.forward(self.app.cur_q)
        if messagebox.askyesno("Điểm gắp", f"Ghi điểm gắp X={x:.1f} Y={y:.1f} Z={z:.1f} "
                               f"yaw={yaw:.1f}?\n(Z là độ cao đầu kẹp khi kẹp vật)", parent=self):
            self.cfg["pick"] = {"x": round(x, 2), "y": round(y, 2), "z": round(z, 2),
                                "yaw": round(yaw, 2)}
            self._save()

    def teach_wait(self):
        if not self._robot_ready():
            return
        if messagebox.askyesno("Điểm chờ", "Ghi vị trí hiện tại làm điểm chờ?\n"
                               "Robot phải nằm ngoài khung hình camera.", parent=self):
            self.cfg["wait_q"] = [round(v, 2) for v in self.app.cur_q]
            self._save()

    def goto_wait(self):
        w = self.cfg.get("wait_q")
        if not w:
            return
        if self.app._guard_busy():
            return
        self.app.target_q = list(w)
        self.app._refresh_target_widgets()
        self.app.send_target_joints()

    # ========================================================== Hiệu chuẩn
    def calib_capture(self):
        if not self.camera:
            messagebox.showwarning("Hiệu chuẩn", "Chưa mở camera", parent=self)
            return
        if not self._last_dets:
            messagebox.showwarning("Hiệu chuẩn", "Không thấy vật nào trong khung hình", parent=self)
            return
        if len(self._last_dets) > 1:
            messagebox.showwarning("Hiệu chuẩn", "Thấy nhiều hơn 1 vật – chỉ để 1 vật trong "
                                   "khung hình", parent=self)
            return
        d = self._last_dets[0]
        self._pending_px = (d.cx, d.cy)
        self._refresh_info()

    def calib_record(self):
        if not self._pending_px:
            messagebox.showwarning("Hiệu chuẩn", "Bấm '① Chụp tâm vật' trước", parent=self)
            return
        if not self._robot_ready():
            return
        x, y, _, _ = kin.forward(self.app.cur_q)
        self.calib.add(self._pending_px, (x, y))
        self._pending_px = None
        self._save()

    def calib_undo(self):
        self._pending_px = None
        self.calib.remove_last()
        self._save()

    def calib_clear(self):
        if messagebox.askyesno("Hiệu chuẩn", "Xóa toàn bộ điểm hiệu chuẩn?", parent=self):
            self._pending_px = None
            self.calib.clear()
            self._save()

    # ============================================================ Tự động
    def start_auto(self):
        if not self.camera:
            messagebox.showwarning("Phân loại", "Chưa mở camera", parent=self)
            return
        if self.sorter and self.sorter.running:
            return
        new = autosort.AutoSorter(self.app, self.camera, self.cfg, self.calib)
        if self.sorter:
            new.counts = self.sorter.counts     # giữ số đếm giữa các lần chạy
        err = new.start()
        if err:
            messagebox.showwarning("Phân loại", err, parent=self)
            return
        self.sorter = new
        self.app.sorter = new

    def stop_auto(self):
        if self.sorter and self.sorter.running:
            self.sorter.stop("người dùng bấm Dừng")
            self.app.send("!")          # dừng robot ngay
            self.app.after(100, lambda: self.app.send("STAT"))

    def _refresh_auto(self):
        s = self.sorter
        names = {"off": "ĐANG TẮT", "wait_obj": "Chờ vật", "settle": "Chờ vật đứng yên",
                 "capture": "Đang chụp ảnh", "run": "Đang gắp / thả"}
        st = names[s.state] if s else names["off"]
        txt = f"Trạng thái: {st}"
        if s and s.last_result:
            txt += f"\nVật gần nhất: {s.last_result}"
        self.auto_lbl.config(text=txt)
        counts = s.counts if s else {}
        rows = []
        for shape in vision.SHAPES:
            rows.append(f"{vision.SHAPE_VN[shape]:4s}: " + "  ".join(
                f"{vision.COLOR_VN[c]} {counts.get(f'{shape}_{c}', 0):3d}"
                for c in vision.COLORS))
        self.count_lbl.config(text="\n".join(rows))

    def close(self):
        if self.sorter and self.sorter.running:
            if not messagebox.askyesno("Đóng", "Đang phân loại tự động. Dừng và đóng?",
                                       parent=self):
                return
            self.stop_auto()
        if self.camera:
            self.camera.close()
        self.app.sorter = None
        self.app.sort_win = None
        self.destroy()
