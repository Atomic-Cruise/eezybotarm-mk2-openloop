"""
Giao diện điều khiển robot Magician (EEZYbotARM MK2) 4 bậc tự do.

Chạy:   python app.py
Khi chưa kết nối, giao diện chạy ở chế độ MÔ PHỎNG (cùng giao thức với firmware).
"""
from __future__ import annotations

import json
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

import kinematics as kin  # noqa: E402
from serial_link import SerialLink, SimLink, list_ports  # noqa: E402

JOINT_NAMES = ["θ1  đế", "θ2  tay trên", "θ3  khuỷu", "θ4  xoay kẹp"]
CART_NAMES = ["X (mm)", "Y (mm)", "Z (mm)", "Yaw (°)"]
COLOR_CUR = "#1f5fbf"
COLOR_TGT = "#e8871e"


class RobotApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Magician 4DOF – Điều khiển robot")
        self.geometry("1420x880")
        self.minsize(1200, 760)

        self.link = SimLink()
        # Trạng thái thực tế (từ STAT) và trạng thái đích (người dùng đặt)
        self.cur_q = list(kin.HOME_Q)
        self.cur_grip = kin.HOME_GRIP
        self.cur_busy = False
        self.cur_enabled = True
        self.cur_homed = False
        self.cur_started = False    # hệ thống đã START (nút cứng hoặc SYS 1)
        self.cur_conveyor = False   # băng tải đang chạy
        self.cur_object = False     # cảm biến đang phát hiện vật
        self.target_q = list(kin.HOME_Q)
        self._sync_target = True
        self._redraw_pending = False
        self._ready_timer = None

        self.waypoints: list[dict] = []
        self.seq = None  # trạng thái chạy chuỗi
        self.sorter = None    # autosort.AutoSorter khi đang mở cửa sổ phân loại
        self.sort_win = None

        self._build_style()
        self._build_topbar()
        body = ttk.Panedwindow(self, orient="horizontal")
        body.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        left = ttk.Frame(body, width=450)
        right = ttk.Frame(body)
        body.add(left, weight=0)
        body.add(right, weight=1)
        self._build_joint_panel(left)
        self._build_cart_panel(left)
        self._build_gripper_panel(left)
        self._build_system_panel(left)
        self._build_view(right)

        self.bind("<Escape>", lambda e: self.stop())
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self._refresh_target_widgets()
        self._update_mode_label()
        self.after(30, self._poll)

    # ================================================================== UI
    def _build_style(self):
        st = ttk.Style(self)
        if "vista" in st.theme_names():
            st.theme_use("vista")
        st.configure("TLabelframe.Label", font=("Segoe UI", 10, "bold"))
        st.configure("Stop.TButton", font=("Segoe UI", 12, "bold"), foreground="#b00000")
        st.configure("Big.TButton", font=("Segoe UI", 10, "bold"))
        st.configure("Start.TButton", font=("Segoe UI", 10, "bold"), foreground="#107010")
        st.configure("SysStop.TButton", font=("Segoe UI", 10, "bold"), foreground="#b00000")
        st.configure("Mono.TLabel", font=("Consolas", 10))

    def _build_topbar(self):
        bar = ttk.Frame(self, padding=6)
        bar.pack(fill="x")
        ttk.Label(bar, text="Cổng COM:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(bar, textvariable=self.port_var, width=12, state="readonly")
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(bar, text="⟳", width=3, command=self._refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(bar, text="Kết nối", command=self._toggle_connect)
        self.conn_btn.pack(side="left", padx=6)
        self.mode_lbl = ttk.Label(bar, font=("Segoe UI", 10, "bold"))
        self.mode_lbl.pack(side="left", padx=10)

        ttk.Button(bar, text="■  DỪNG KHẨN (Esc)", style="Stop.TButton",
                   command=self.stop).pack(side="right", ipadx=10, ipady=4)
        self.msg_lbl = ttk.Label(bar, foreground="#b00000")
        self.msg_lbl.pack(side="right", padx=12)
        self._refresh_ports()

    def _jog_step_box(self, parent, values, default):
        var = tk.StringVar(value=default)
        ttk.Combobox(parent, textvariable=var, values=values, width=5).pack(side="left", padx=4)
        return var

    def _build_joint_panel(self, parent):
        fr = ttk.Labelframe(parent, text="Điều khiển khớp (độ)", padding=6)
        fr.pack(fill="x", pady=(0, 6))
        self.joint_vars = []
        for i in range(4):
            ttk.Label(fr, text=JOINT_NAMES[i], width=13).grid(row=i, column=0, sticky="w")
            ttk.Button(fr, text="−", width=2,
                       command=lambda i=i: self.jog_joint(i, -1)).grid(row=i, column=1)
            var = tk.DoubleVar()
            sc = ttk.Scale(fr, from_=kin.JOINT_MIN[i], to=kin.JOINT_MAX[i], variable=var,
                           length=200, command=lambda _v, i=i: self._on_joint_slider(i))
            sc.grid(row=i, column=2, padx=2, pady=2)
            sc.bind("<ButtonRelease-1>", lambda e: self._on_slider_release())
            ttk.Button(fr, text="+", width=2,
                       command=lambda i=i: self.jog_joint(i, +1)).grid(row=i, column=3)
            sp = ttk.Spinbox(fr, from_=kin.JOINT_MIN[i], to=kin.JOINT_MAX[i], increment=1,
                             width=7, format="%.1f", textvariable=var,
                             command=lambda i=i: self._on_joint_slider(i))
            sp.grid(row=i, column=4, padx=(4, 0))
            sp.bind("<Return>", lambda e, i=i: (self._on_joint_slider(i), self.send_target_joints()))
            self.joint_vars.append(var)

        row = ttk.Frame(fr)
        row.grid(row=4, column=0, columnspan=5, sticky="we", pady=(6, 0))
        ttk.Label(row, text="Bước jog:").pack(side="left")
        self.jjog_var = self._jog_step_box(row, ["0.5", "1", "2", "5", "10", "20"], "5")
        self.auto_send = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="Gửi khi thả thanh trượt",
                        variable=self.auto_send).pack(side="left", padx=6)
        ttk.Button(row, text="Chạy khớp ▶", style="Big.TButton",
                   command=self.send_target_joints).pack(side="right")
        self.limit_lbl = ttk.Label(fr, foreground="#b00000")
        self.limit_lbl.grid(row=5, column=0, columnspan=5, sticky="w")

    def _build_cart_panel(self, parent):
        fr = ttk.Labelframe(parent, text="Điều khiển tọa độ (động học nghịch)", padding=6)
        fr.pack(fill="x", pady=(0, 6))
        self.cart_vars = []
        for i in range(4):
            r, c = divmod(i, 2)
            cell = ttk.Frame(fr)
            cell.grid(row=r, column=c, padx=4, pady=2, sticky="w")
            ttk.Label(cell, text=CART_NAMES[i], width=8).pack(side="left")
            ttk.Button(cell, text="−", width=2,
                       command=lambda i=i: self.jog_cart(i, -1)).pack(side="left")
            var = tk.StringVar()
            ent = ttk.Entry(cell, textvariable=var, width=8, justify="right")
            ent.pack(side="left", padx=2)
            ent.bind("<Return>", lambda e: self.send_target_pose())
            ttk.Button(cell, text="+", width=2,
                       command=lambda i=i: self.jog_cart(i, +1)).pack(side="left")
            self.cart_vars.append(var)
        row = ttk.Frame(fr)
        row.grid(row=2, column=0, columnspan=2, sticky="we", pady=(6, 0))
        ttk.Label(row, text="Bước jog:").pack(side="left")
        self.cjog_var = self._jog_step_box(row, ["1", "2", "5", "10", "20", "50"], "10")
        ttk.Button(row, text="Tính IK", command=self.preview_ik).pack(side="left", padx=4)
        ttk.Button(row, text="Chạy tới điểm ▶", style="Big.TButton",
                   command=self.send_target_pose).pack(side="right")

    def _build_gripper_panel(self, parent):
        fr = ttk.Labelframe(parent, text="Tay kẹp (% độ mở)", padding=6)
        fr.pack(fill="x", pady=(0, 6))
        self.grip_var = tk.DoubleVar(value=kin.HOME_GRIP)
        ttk.Button(fr, text="Đóng", command=lambda: self.send_grip(0)).pack(side="left")
        sc = ttk.Scale(fr, from_=0, to=100, variable=self.grip_var, length=220)
        sc.pack(side="left", padx=6)
        sc.bind("<ButtonRelease-1>", lambda e: self.send_grip(self.grip_var.get()))
        self.grip_lbl = ttk.Label(fr, width=5)
        self.grip_lbl.pack(side="left")
        self.grip_var.trace_add("write", lambda *a: self.grip_lbl.config(
            text=f"{self.grip_var.get():.0f}%"))
        ttk.Button(fr, text="Mở", command=lambda: self.send_grip(100)).pack(side="right")

    def _build_system_panel(self, parent):
        fr = ttk.Labelframe(parent, text="Hệ thống", padding=6)
        fr.pack(fill="x")
        # START / STOP hệ thống (tương đương nút cứng) + trạng thái băng tải, cảm biến
        srow = ttk.Frame(fr)
        srow.pack(fill="x")
        ttk.Button(srow, text="▶ START hệ thống", style="Start.TButton",
                   command=self.start_system).pack(side="left", fill="x", expand=True)
        ttk.Button(srow, text="■ STOP hệ thống", style="SysStop.TButton",
                   command=self.stop_system).pack(side="left", fill="x", expand=True, padx=(4, 0))
        # Cờ khóa băng tải (CONV 0) - phân loại tự động khóa suốt lúc gắp
        self.conv_hold = False
        # [TẠM] Nút khóa băng tải lúc hiệu chuẩn camera - bỏ khi chạy hoàn chỉnh
        self.hold_btn = ttk.Button(fr, command=self.toggle_conveyor_hold)
        self.hold_btn.pack(fill="x", pady=(4, 0))
        self.sys_lbl = ttk.Label(fr, font=("Segoe UI", 9, "bold"))
        self.sys_lbl.pack(fill="x", pady=(2, 6))
        self._refresh_sys_label()

        row = ttk.Frame(fr)
        row.pack(fill="x")
        ttk.Label(row, text="Tốc độ:").pack(side="left")
        self.speed_var = tk.DoubleVar(value=50)
        sc = ttk.Scale(row, from_=1, to=100, variable=self.speed_var, length=250)
        sc.pack(side="left", padx=6)
        sc.bind("<ButtonRelease-1>", lambda e: self.send(f"SPEED {self.speed_var.get():.0f}"))
        self.speed_lbl = ttk.Label(row, width=5)
        self.speed_lbl.pack(side="left")
        self.speed_var.trace_add("write", lambda *a: self.speed_lbl.config(
            text=f"{self.speed_var.get():.0f}%"))
        self.speed_lbl.config(text="50%")

        grid = ttk.Frame(fr)
        grid.pack(fill="x", pady=(6, 0))
        buttons = [
            ("⌂ Về HOME", self.go_home),
            ("Homing (công tắc)", self.do_homing),
            ("Đặt HOME tại đây", self.set_home_here),
            ("Bật động cơ", lambda: self.send("ENABLE 1")),
            ("Tắt động cơ", self.disable_motors),
            ("Đọc trạng thái", lambda: self.send("STAT")),
            ("📷 Camera / Phân loại", self.open_sort_window),
        ]
        for k, (txt, cmd) in enumerate(buttons):
            ttk.Button(grid, text=txt, command=cmd).grid(
                row=k // 3, column=k % 3, sticky="we", padx=2, pady=2)
        for c in range(3):
            grid.columnconfigure(c, weight=1)

    def _build_view(self, parent):
        self.fig = Figure(figsize=(7, 5), dpi=100)
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        self.canvas = FigureCanvasTkAgg(self.fig, master=parent)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self._init_plot()

        self.status_lbl = ttk.Label(parent, style="Mono.TLabel", anchor="w", padding=(4, 2))
        self.status_lbl.pack(fill="x")

        nb = ttk.Notebook(parent, height=230)
        nb.pack(fill="x")
        teach = ttk.Frame(nb, padding=4)
        console = ttk.Frame(nb, padding=4)
        nb.add(teach, text="Dạy & chạy lại")
        nb.add(console, text="Console")
        self._build_teach(teach)
        self._build_console(console)

    def _build_teach(self, parent):
        cols = ("#", "θ1", "θ2", "θ3", "θ4", "Kẹp", "X", "Y", "Z", "Yaw")
        self.tree = ttk.Treeview(parent, columns=cols, show="headings", height=7,
                                 selectmode="browse")
        for c in cols:
            self.tree.heading(c, text=c)
            self.tree.column(c, width=40 if c == "#" else 62, anchor="e")
        self.tree.pack(side="left", fill="both", expand=True)
        self.tree.bind("<Double-1>", lambda e: self.goto_waypoint())
        sb = ttk.Scrollbar(parent, orient="vertical", command=self.tree.yview)
        sb.pack(side="left", fill="y")
        self.tree.configure(yscrollcommand=sb.set)

        side = ttk.Frame(parent, padding=(6, 0))
        side.pack(side="left", fill="y")
        btns = [
            ("Ghi điểm hiện tại", self.add_waypoint),
            ("Sửa = vị trí hiện tại", self.update_waypoint),
            ("Xóa điểm", self.delete_waypoint),
            ("▲ Lên", lambda: self.move_waypoint(-1)),
            ("▼ Xuống", lambda: self.move_waypoint(+1)),
            ("Đi tới điểm", self.goto_waypoint),
            ("Lưu file…", self.save_waypoints),
            ("Mở file…", self.load_waypoints),
        ]
        for k, (txt, cmd) in enumerate(btns):
            ttk.Button(side, text=txt, command=cmd, width=18).grid(
                row=k % 4, column=k // 4, padx=2, pady=1)
        run = ttk.Frame(side)
        run.grid(row=4, column=0, columnspan=2, pady=(6, 0), sticky="we")
        ttk.Button(run, text="▶ Chạy chuỗi", style="Big.TButton",
                   command=self.run_sequence).pack(side="left")
        ttk.Button(run, text="■ Dừng", command=self.stop).pack(side="left", padx=4)
        self.loop_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(run, text="Lặp", variable=self.loop_var).pack(side="left")
        r2 = ttk.Frame(side)
        r2.grid(row=5, column=0, columnspan=2, pady=(4, 0), sticky="w")
        ttk.Label(r2, text="Chờ giữa các bước (ms):").pack(side="left")
        self.pause_var = tk.StringVar(value="200")
        ttk.Spinbox(r2, from_=0, to=10000, increment=100, width=6,
                    textvariable=self.pause_var).pack(side="left", padx=4)
        ttk.Button(r2, text="Xóa hết", command=self.clear_waypoints).pack(side="left")

    def _build_console(self, parent):
        top = ttk.Frame(parent)
        top.pack(fill="both", expand=True)
        self.log_txt = tk.Text(top, height=9, font=("Consolas", 9), state="disabled",
                               wrap="none", background="#fbfbfb")
        self.log_txt.pack(side="left", fill="both", expand=True)
        sb = ttk.Scrollbar(top, orient="vertical", command=self.log_txt.yview)
        sb.pack(side="left", fill="y")
        self.log_txt.configure(yscrollcommand=sb.set)
        self.log_txt.tag_config("tx", foreground="#1f5fbf")
        self.log_txt.tag_config("err", foreground="#c00000")
        self.log_txt.tag_config("stat", foreground="#888888")

        bot = ttk.Frame(parent)
        bot.pack(fill="x", pady=(4, 0))
        self.cmd_var = tk.StringVar()
        ent = ttk.Entry(bot, textvariable=self.cmd_var, font=("Consolas", 10))
        ent.pack(side="left", fill="x", expand=True)
        ent.bind("<Return>", lambda e: self._send_manual())
        ttk.Button(bot, text="Gửi", command=self._send_manual).pack(side="left", padx=4)
        self.show_stat = tk.BooleanVar(value=False)
        ttk.Checkbutton(bot, text="Hiện STAT", variable=self.show_stat).pack(side="left")
        ttk.Button(bot, text="HELP", command=lambda: self.send("HELP")).pack(side="left")

    # ============================================================== Plot 3D
    def _init_plot(self):
        ax = self.ax
        ax.set_xlim(-120, 380)
        ax.set_ylim(-280, 280)
        ax.set_zlim(0, 420)
        ax.set_box_aspect((500, 560, 420))
        ax.set_xlabel("X (mm)")
        ax.set_ylabel("Y (mm)")
        ax.set_zlabel("Z (mm)")
        ax.view_init(elev=22, azim=-60)
        # Đế robot
        import numpy as np
        t = np.linspace(0, 2 * np.pi, 40)
        ax.plot(70 * np.cos(t), 70 * np.sin(t), 0 * t, color="#999999")
        ax.plot([0, 0], [0, 0], [0, kin.D1], color="#999999", lw=6, alpha=0.4)
        # Trục tọa độ gốc
        for d, c in (((80, 0, 0), "r"), ((0, 80, 0), "g"), ((0, 0, 80), "b")):
            ax.plot([0, d[0]], [0, d[1]], [0, d[2]], color=c, lw=1)

        self.l_cur, = ax.plot([], [], [], "-o", color=COLOR_CUR, lw=4, ms=6,
                              mfc="white", label="Thực tế")
        self.l_cur_grip, = ax.plot([], [], [], "-", color=COLOR_CUR, lw=3)
        self.l_tgt, = ax.plot([], [], [], "--o", color=COLOR_TGT, lw=2, ms=4, label="Đích")
        self.l_tgt_grip, = ax.plot([], [], [], "--", color=COLOR_TGT, lw=2)
        self.l_shadow, = ax.plot([], [], [], "-", color="#cccccc", lw=3)
        ax.legend(loc="upper left")
        self.txt_tcp = ax.text2D(0.99, 0.98, "", transform=ax.transAxes, ha="right",
                                 va="top", family="Consolas", fontsize=9)

    @staticmethod
    def _robot_points(q, grip):
        T = kin.frames(q)
        # O0, O1, O2, O3, O4, (O4 + l5·x4), O5, O6 -> vẽ đúng hình chữ L của khâu 5
        pts = [T[k][:3, 3] for k in range(5)]
        pts.append((T[4] @ [kin.L5, 0, 0, 1])[:3])
        pts += [T[5][:3, 3], T[6][:3, 3]]
        # Đầu kẹp: 2 ngón theo trục y6, dài 25 mm theo z6
        T6 = T[6]
        y6, z6, o6 = T6[:3, 1], T6[:3, 2], T6[:3, 3]
        w = 8 + 32 * grip / 100.0
        palm = o6 - 25 * z6
        g = [palm + w / 2 * y6 + 25 * z6, palm + w / 2 * y6, palm - w / 2 * y6,
             palm - w / 2 * y6 + 25 * z6]
        return pts, g

    def _schedule_redraw(self):
        if not self._redraw_pending:
            self._redraw_pending = True
            self.after(40, self._redraw)

    def _redraw(self):
        self._redraw_pending = False
        pts, g = self._robot_points(self.cur_q, self.cur_grip)
        self.l_cur.set_data_3d(*zip(*pts))
        self.l_cur_grip.set_data_3d(*zip(*g))
        self.l_shadow.set_data_3d([p[0] for p in pts], [p[1] for p in pts], [0] * len(pts))

        differs = max(abs(a - b) for a, b in zip(self.target_q, self.cur_q)) > 0.3
        if differs:
            tp, tg = self._robot_points(self.target_q, self.grip_var.get())
            self.l_tgt.set_data_3d(*zip(*tp))
            self.l_tgt_grip.set_data_3d(*zip(*tg))
        else:
            self.l_tgt.set_data_3d([], [], [])
            self.l_tgt_grip.set_data_3d([], [], [])
        x, y, z, yaw = kin.forward(self.cur_q)
        self.txt_tcp.set_text(f"TCP  X={x:7.1f}\n     Y={y:7.1f}\n     Z={z:7.1f}\n   Yaw={yaw:7.1f}")
        self.canvas.draw_idle()

    # ====================================================== Đồng bộ widgets
    def _refresh_target_widgets(self):
        for i in range(4):
            self.joint_vars[i].set(round(self.target_q[i], 2))
        self._refresh_cart_from_target()

    def _refresh_cart_from_target(self):
        for var, v in zip(self.cart_vars, kin.forward(self.target_q)):
            var.set(f"{v:.2f}")
        err = kin.check_limits(self.target_q)
        self.limit_lbl.config(text=f"⚠ {err}" if err else "")
        self._schedule_redraw()

    def _on_joint_slider(self, i):
        try:
            self.target_q[i] = float(self.joint_vars[i].get())
        except (tk.TclError, ValueError):
            return
        self._refresh_cart_from_target()

    def _on_slider_release(self):
        if self.auto_send.get():
            self.send_target_joints()

    def _read_cart(self):
        try:
            return [float(v.get().replace(",", ".")) for v in self.cart_vars]
        except ValueError:
            self._msg("Giá trị tọa độ không hợp lệ")
            return None

    # ============================================================= Lệnh
    def send(self, cmd: str):
        try:
            self.link.send(cmd)
        except Exception as e:  # noqa: BLE001
            self._msg(f"Lỗi gửi: {e}")
            return
        self._log("» " + cmd, "tx")

    def _guard_busy(self) -> bool:
        if self.cur_busy:
            self._msg("Robot đang chạy – chờ xong lệnh trước")
            return True
        if self.seq:
            self._msg("Đang chạy chuỗi – bấm Dừng trước")
            return True
        if self.sorter and self.sorter.running:
            self._msg("Đang phân loại tự động – bấm Dừng trong cửa sổ Camera trước")
            return True
        if not self.cur_started:
            self._msg("Hệ thống chưa START – nhấn nút START")
            return True
        if not self.cur_homed:
            self._msg("Robot chưa HOME – bấm 'Homing (công tắc)' trước")
            return True
        return False

    def do_homing(self):
        if self.cur_busy or self.seq:
            self._msg("Robot đang chạy – chờ xong lệnh trước")
            return
        if not self.cur_started:
            self._msg("Hệ thống chưa START – nhấn nút START")
            return
        self.send("HOMING")
        self._on_homing_started()

    def _on_homing_started(self):
        # Firmware homing kiểu chặn, không gửi STAT trong lúc chạy -> tự khóa
        # các lệnh khác cho tới khi nhận STAT sau DONE/ERR.
        # Gọi khi bấm nút trên GUI và khi nhận "INFO HOMING..." (cả nút HOME cứng).
        self.cur_busy = True
        self._sync_target = True
        self._msg("Đang homing… (Esc / STOP để dừng)")

    def start_system(self):
        self.send("SYS 1")

    def stop_system(self):
        self.send("SYS 0")
        self._on_system_stopped()

    def set_conveyor_hold(self, on: bool):
        """Khóa / mở khóa băng tải (lệnh CONV 0|1). Firmware không báo trạng thái
        khóa trong STAT nên GUI tự giữ cờ conv_hold."""
        self.conv_hold = on
        self.send(f"CONV {0 if on else 1}")
        self._refresh_sys_label()

    def toggle_conveyor_hold(self):
        """[TẠM] Nút khóa băng tải để hiệu chuẩn camera."""
        if self.sorter and self.sorter.running:
            self._msg("Đang phân loại tự động – băng tải do bộ phân loại điều khiển")
            return
        self.set_conveyor_hold(not self.conv_hold)

    def open_sort_window(self):
        if self.sort_win:
            self.sort_win.lift()
            return
        try:
            from sort_window import SortWindow
        except ImportError as e:
            messagebox.showerror("Camera", f"Thiếu thư viện: {e}\n"
                                 "Chạy: pip install -r requirements.txt")
            return
        self.sort_win = SortWindow(self)

    def _stop_sorter(self, reason):
        if self.sorter:
            self.sorter.stop(reason)

    def _on_system_stopped(self):
        self._stop_sorter("hệ thống DỪNG")
        if self.seq:
            self.seq = None
        self._sync_target = True
        self._msg("Hệ thống đã DỪNG – nhấn START để chạy lại")

    def _refresh_sys_label(self):
        if self.cur_started:
            txt, color = "HỆ THỐNG: CHẠY", "#107010"
        else:
            txt, color = "HỆ THỐNG: DỪNG", "#b00000"
        conv = "chạy" if self.cur_conveyor else "dừng"
        if self.conv_hold:
            conv = "KHÓA"
        txt += (f"  |  Băng tải: {conv}"
                f"  |  Cảm biến: {'CÓ VẬT' if self.cur_object else 'không'}")
        self.sys_lbl.config(text=txt, foreground=color)
        self.hold_btn.config(text="🔓 Mở khóa băng tải (chạy lại theo cảm biến)"
                             if self.conv_hold else "🔒 Khóa băng tải (để hiệu chuẩn camera)")

    def send_target_joints(self):
        if self._guard_busy():
            return
        err = kin.check_limits(self.target_q)
        if err:
            self._msg(f"Vượt giới hạn: {err}")
            return
        q = self.target_q
        self.send(f"MOVJ {q[0]:.2f} {q[1]:.2f} {q[2]:.2f} {q[3]:.2f}")

    def _ik_to_target(self, pose) -> bool:
        try:
            q = kin.inverse(*pose)
        except kin.IKError as e:
            self._msg(str(e))
            return False
        err = kin.check_limits(q)
        if err:
            self._msg(f"IK ra ngoài giới hạn: {err}")
            return False
        self.target_q = q
        for i in range(4):
            self.joint_vars[i].set(round(q[i], 2))
        self._refresh_cart_from_target()
        return True

    def preview_ik(self):
        pose = self._read_cart()
        if pose and self._ik_to_target(pose):
            self._msg("")

    def send_target_pose(self):
        if self._guard_busy():
            return
        pose = self._read_cart()
        if pose and self._ik_to_target(pose):
            self.send("MOVP " + " ".join(f"{v:.2f}" for v in pose))

    def jog_joint(self, i, sign):
        if self._guard_busy():
            return
        try:
            step = float(self.jjog_var.get())
        except ValueError:
            return
        q = list(self.cur_q)
        q[i] = min(kin.JOINT_MAX[i], max(kin.JOINT_MIN[i], q[i] + sign * step))
        err = kin.check_limits(q)
        if err:
            self._msg(f"Vượt giới hạn: {err}")
            return
        self.target_q = q
        self._refresh_target_widgets()
        self.send_target_joints()

    def jog_cart(self, i, sign):
        if self._guard_busy():
            return
        try:
            step = float(self.cjog_var.get())
        except ValueError:
            return
        pose = list(kin.forward(self.cur_q))
        pose[i] += sign * step
        if self._ik_to_target(pose):
            self.send("MOVP " + " ".join(f"{v:.2f}" for v in pose))

    def send_grip(self, pct):
        self.grip_var.set(pct)
        self.send(f"GRIP {pct:.0f}")

    def go_home(self):
        if self._guard_busy():
            return
        self.target_q = list(kin.HOME_Q)
        self._refresh_target_widgets()
        self.send("HOME")

    def set_home_here(self):
        if messagebox.askyesno("Đặt HOME", "Robot đang thực sự ở tư thế HOME "
                               f"(θ = {kin.HOME_Q[:3]})?\nVị trí động cơ bước sẽ được gán lại."):
            self.send("SETHOME")
            self._sync_target = True
            self.send("STAT")

    def disable_motors(self):
        if messagebox.askyesno("Tắt động cơ", "Tắt driver: cánh tay có thể rơi và mất vị trí "
                               "(cần đưa về HOME + 'Đặt HOME tại đây' sau đó).\nTiếp tục?"):
            self.send("ENABLE 0")

    def stop(self):
        self.send("!")
        self._stop_sorter("dừng khẩn (Esc)")
        if self.seq:
            self.seq = None
            self._msg("Đã dừng chuỗi")
        self._sync_target = True
        self.after(100, lambda: self.send("STAT"))

    def _send_manual(self):
        cmd = self.cmd_var.get().strip()
        if cmd:
            self.send(cmd)
            self.cmd_var.set("")

    # ============================================================ Teach
    def _wp_from_current(self):
        return {"q": [round(v, 2) for v in self.cur_q], "grip": round(self.cur_grip, 1)}

    def _refresh_tree(self, select=None):
        self.tree.delete(*self.tree.get_children())
        for k, wp in enumerate(self.waypoints):
            x, y, z, yaw = kin.forward(wp["q"])
            vals = [k + 1, *[f"{v:.1f}" for v in wp["q"]], f"{wp['grip']:.0f}",
                    f"{x:.1f}", f"{y:.1f}", f"{z:.1f}", f"{yaw:.1f}"]
            self.tree.insert("", "end", iid=str(k), values=vals)
        if select is not None and 0 <= select < len(self.waypoints):
            self.tree.selection_set(str(select))
            self.tree.see(str(select))

    def _selected(self):
        sel = self.tree.selection()
        return int(sel[0]) if sel else None

    def add_waypoint(self):
        k = self._selected()
        k = len(self.waypoints) if k is None else k + 1
        self.waypoints.insert(k, self._wp_from_current())
        self._refresh_tree(k)

    def update_waypoint(self):
        k = self._selected()
        if k is not None:
            self.waypoints[k] = self._wp_from_current()
            self._refresh_tree(k)

    def delete_waypoint(self):
        k = self._selected()
        if k is not None:
            del self.waypoints[k]
            self._refresh_tree(min(k, len(self.waypoints) - 1))

    def clear_waypoints(self):
        if self.waypoints and messagebox.askyesno("Xóa hết", "Xóa toàn bộ điểm?"):
            self.waypoints.clear()
            self._refresh_tree()

    def move_waypoint(self, d):
        k = self._selected()
        if k is None or not (0 <= k + d < len(self.waypoints)):
            return
        w = self.waypoints
        w[k], w[k + d] = w[k + d], w[k]
        self._refresh_tree(k + d)

    def goto_waypoint(self):
        k = self._selected()
        if k is None or self._guard_busy():
            return
        wp = self.waypoints[k]
        self.target_q = list(wp["q"])
        self._refresh_target_widgets()
        self.send_target_joints()
        self.send_grip(wp["grip"])

    def save_waypoints(self):
        path = filedialog.asksaveasfilename(defaultextension=".json",
                                            filetypes=[("JSON", "*.json")])
        if path:
            with open(path, "w", encoding="utf-8") as f:
                json.dump({"robot": "Magician 4DOF", "waypoints": self.waypoints}, f, indent=2)

    def load_waypoints(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if not path:
            return
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            wps = [{"q": [float(v) for v in w["q"]], "grip": float(w["grip"])}
                   for w in data["waypoints"]]
        except (OSError, ValueError, KeyError, TypeError) as e:
            messagebox.showerror("Lỗi", f"Không đọc được file:\n{e}")
            return
        bad = [k + 1 for k, w in enumerate(wps) if kin.check_limits(w["q"])]
        if bad:
            messagebox.showwarning("Cảnh báo", f"Các điểm vượt giới hạn: {bad}")
        self.waypoints = wps
        self._refresh_tree()

    def run_sequence(self):
        if not self.waypoints:
            self._msg("Chưa có điểm nào")
            return
        if self._guard_busy():
            return
        bad = [k + 1 for k, w in enumerate(self.waypoints) if kin.check_limits(w["q"])]
        if bad:
            self._msg(f"Điểm vượt giới hạn: {bad}")
            return
        steps = []
        grip = None   # điểm đầu luôn gửi GRIP (đúng cả khi lặp lại chuỗi)
        for k, wp in enumerate(self.waypoints):
            q = wp["q"]
            steps.append((f"MOVJ {q[0]:.2f} {q[1]:.2f} {q[2]:.2f} {q[3]:.2f}", k))
            if grip is None or abs(wp["grip"] - grip) > 0.5:
                steps.append((f"GRIP {wp['grip']:.0f}", k))
                grip = wp["grip"]
        self.seq = {"steps": steps, "i": 0, "waiting": False}
        self._msg("")
        self._seq_next()

    def _seq_next(self):
        s = self.seq
        if not s or s["waiting"]:
            return
        if s["i"] >= len(s["steps"]):
            if self.loop_var.get():
                s["i"] = 0
            else:
                self.seq = None
                self._msg("Chạy chuỗi xong")
                return
        cmd, k = s["steps"][s["i"]]
        self.tree.selection_set(str(k))
        self.tree.see(str(k))
        s["waiting"] = True
        if cmd.startswith("MOVJ"):
            self.target_q = [float(v) for v in cmd.split()[1:]]
            self._refresh_target_widgets()
        self.send(cmd)

    def _seq_on_done(self):
        s = self.seq
        if s and s["waiting"]:
            s["waiting"] = False
            s["i"] += 1
            try:
                pause = max(0, int(float(self.pause_var.get())))
            except ValueError:
                pause = 0
            self.after(pause, self._seq_next)

    # ========================================================== Kết nối
    def _refresh_ports(self):
        ports = list_ports()
        self.port_cb["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _toggle_connect(self):
        self.seq = None
        self._stop_sorter("đổi kết nối")
        if not self.link.is_sim:
            self.link.close()
            self.link = SimLink()
            self.conn_btn.config(text="Kết nối")
        else:
            port = self.port_var.get()
            if not port:
                messagebox.showwarning("Kết nối", "Chưa chọn cổng COM")
                return
            try:
                new = SerialLink(port)
            except Exception as e:  # noqa: BLE001
                messagebox.showerror("Kết nối", f"Không mở được {port}:\n{e}")
                return
            self.link.close()
            self.link = new
            self.conn_btn.config(text="Ngắt kết nối")
            self._log(f"--- Đã mở {port}, chờ Arduino khởi động (READY)…", "stat")
            # Nếu board không tự reset khi mở cổng thì vẫn đọc được trạng thái
            self._ready_timer = self.after(3000, lambda: self.send("STAT"))
        self._sync_target = True
        self.conv_hold = False      # board / mô phỏng mới: băng tải không khóa
        self._refresh_sys_label()
        self._update_mode_label()

    def _update_mode_label(self):
        if self.link.is_sim:
            self.mode_lbl.config(text="● MÔ PHỎNG (chưa kết nối robot)", foreground="#b36b00")
        else:
            self.mode_lbl.config(text=f"● ĐÃ KẾT NỐI {self.link.name}", foreground="#107010")

    # ======================================================= Nhận dữ liệu
    def _poll(self):
        try:
            for line in self.link.read_lines():
                self._handle_line(line)
        finally:
            self.after(30, self._poll)

    def _handle_line(self, line: str):
        if line.startswith("STAT"):
            if self.show_stat.get():
                self._log("« " + line, "stat")
            self._on_stat(line)
            if self.sorter:
                self.sorter.on_stat()
            return
        self._log("« " + line, "err" if line.startswith("ERR") else None)
        if line.startswith("READY"):
            if self._ready_timer:
                self.after_cancel(self._ready_timer)
                self._ready_timer = None
            self._sync_target = True
            self.conv_hold = False      # Arduino reset -> hết khóa băng tải
            self._refresh_sys_label()
            if not self.link.is_sim:
                self.send(f"SPEED {self.speed_var.get():.0f}")
        elif line.startswith("INFO HOMING"):
            # Homing bắt đầu (từ GUI hoặc nút HOME cứng) -> khóa lệnh tới khi xong
            self._on_homing_started()
        elif line.startswith("INFO SYSTEM_STOP"):
            self._on_system_stopped()
        elif line == "DONE":
            if self.msg_lbl.cget("text").startswith("Đang homing"):
                self._msg("Homing xong")
            self._seq_on_done()
            if self.sorter:
                self.sorter.on_done()
        elif line.startswith("ERR"):
            self._msg(line)
            if self.sorter:
                self.sorter.on_error(line)
            if "LIMIT_HIT" in line:
                self._msg(f"{line}: chạm công tắc khi đang chạy – đã dừng, cần Homing lại")
            elif "NOT_STARTED" in line:
                self._msg("Hệ thống chưa START – nhấn nút START")
            elif "HOMING" in line or "NOT_HOMED" in line:
                self.send("STAT")
            if self.seq:
                self.seq = None
                self._msg(f"Dừng chuỗi: {line}")
            if "SERIAL_LOST" in line:
                self._toggle_connect()
        elif line.startswith("OK STOP"):
            self._sync_target = True

    def _on_stat(self, line: str):
        p = line.split()
        if len(p) < 13:
            return
        try:
            v = [float(x) for x in p[1:13]]
        except ValueError:
            return
        self.cur_q = v[0:4]
        self.cur_grip = v[8]
        self.cur_busy = bool(v[9])
        self.cur_enabled = bool(v[10])
        if len(p) >= 14:
            was_homed = self.cur_homed
            self.cur_homed = p[13] == "1"
            if was_homed and not self.cur_homed:
                self._sync_target = True
        if len(p) >= 17:
            was_started = self.cur_started
            self.cur_started = p[14] == "1"
            self.cur_conveyor = p[15] == "1"
            self.cur_object = p[16] == "1"
            if was_started and not self.cur_started:
                self._on_system_stopped()
            self._refresh_sys_label()
        if self._sync_target:
            self._sync_target = False
            self.target_q = list(self.cur_q)
            self.grip_var.set(self.cur_grip)
            self.speed_var.set(v[11])
            self._refresh_target_widgets()
        q = self.cur_q
        self.status_lbl.config(text=(
            f"Thực tế  θ=[{q[0]:7.2f} {q[1]:7.2f} {q[2]:7.2f} {q[3]:7.2f}]  "
            f"P=({v[4]:7.1f},{v[5]:7.1f},{v[6]:7.1f})  yaw={v[7]:6.1f}  kẹp={v[8]:3.0f}%  "
            f"{'ĐANG CHẠY' if self.cur_busy else 'rảnh'}  "
            f"{'đã home' if self.cur_homed else 'CHƯA HOME'}  "
            f"{'' if self.cur_started else 'HT DỪNG'}"))
        self._schedule_redraw()

    # ============================================================ Tiện ích
    def _log(self, text, tag=None):
        t = self.log_txt
        t.configure(state="normal")
        t.insert("end", text + "\n", tag)
        if int(t.index("end-1c").split(".")[0]) > 1500:
            t.delete("1.0", "500.0")
        t.see("end")
        t.configure(state="disabled")

    def _msg(self, text):
        self.msg_lbl.config(text=text)

    def _on_close(self):
        if self.sort_win and self.sort_win.camera:
            self.sort_win.camera.close()
        self.link.close()
        self.destroy()


if __name__ == "__main__":
    RobotApp().mainloop()
