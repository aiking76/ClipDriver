"""M2 + E2 输出轴 0–360° 串口上位机。运行：python motor_gui.py。"""
import math
import queue
import time
import tkinter as tk
from tkinter import ttk, messagebox
from tkinter.scrolledtext import ScrolledText
from serial.tools import list_ports
from protocol import MOTOR_ID, encode_target, parse_feedback, parse_pwm_feedback, PWM_RUN_COMMAND
from serial_link import SerialLink

STATE_NAMES = {
    "WAIT_FEEDBACK": "等待编码器反馈", "TRACK": "运动中", "WAIT_DIRECTION": "停稳后换向",
    "SETTLING": "到位稳定中", "DONE": "已就绪 / 已到位", "FAULT": "故障停机",
    "DISABLED": "已禁用", "SERVO_DISABLED": "已禁用",
}
TEST_FIRMWARE_PREFIXES = ("[SPI4]", "[SPI1-", "[CS-AB]", "[MISO-METER]", "[MISO-IDLE]", "[MISO-CS-LOW]")
FAULT_HINTS = {
    "no_position_progress": "持续输出后未检测到位置进展",
    "reference_check_required": "当前故障不允许直接恢复，需要重新建立零点",
    "encoder_position_gap": "采样断档，累计位置基准需要检查",
    "position_reference_lost": "累计位置基准丢失",
    "sample_gap": "控制采样间隔超限",
    "encoder_read_failed": "编码器读取失败",
}


class MotorApp:
    def __init__(self, root):
        self.root = root
        self.link = None
        self.feedback = None
        self.feedback_time = 0.0
        self.firmware_mismatch = False
        self.pwm_mode = False
        self.pwm_feedback = None
        self.pwm_time = 0.0
        self.pending_target = False
        self.last_send = 0.0
        self.stale_stopped = False
        self.setting = False
        self.port_map = {}
        self.target_var = tk.DoubleVar(value=90)
        self.entry_var = tk.StringVar(value="90.0")
        self.live_var = tk.BooleanVar(value=True)
        self.port_var = tk.StringVar()
        self.status_var = tk.StringVar(value="未连接串口")
        self.position_var = tk.StringVar(value="— °")
        self.confirmed_var = tk.StringVar(value="— °")
        self.detail_var = tk.StringVar(value="速度 — °/s    输出 — %    误差 — °")
        self.reason_var = tk.StringVar(value=f"等待 M{MOTOR_ID} 的 [SERVO] 实时反馈。")
        self.heading_var = tk.StringVar(value=f"M{MOTOR_ID} 输出轴角度控制")
        self.subtitle_var = tk.StringVar(value=f"M{MOTOR_ID} + E2   /   减速比 107:1   /   0° 为本次上电建立的零点，360° 为完整一圈")
        # Tk 字号使用点，Canvas/窗口尺寸使用像素；统一缩放，避免高分屏截断控件。
        self.ui_scale = max(1.0, float(root.tk.call("tk", "scaling")) / (96 / 72))
        available_w = root.winfo_screenwidth() - 80
        available_h = root.winfo_screenheight() - 120
        root.title(f"M{MOTOR_ID} 电机角度控制  |  0–360°")
        root.geometry(f"{min(int(1000*self.ui_scale),available_w)}x{min(int(800*self.ui_scale),available_h)}")
        root.minsize(min(int(860*self.ui_scale),available_w), min(int(710*self.ui_scale),available_h))
        root.configure(bg="#eef2f6")
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background="#eef2f6")
        style.configure("TLabel", background="#eef2f6", font=("Microsoft YaHei UI", 10))
        style.configure("TButton", font=("Microsoft YaHei UI", 10), padding=(12, 7))
        style.configure("Title.TLabel", font=("Microsoft YaHei UI", 20, "bold"))
        style.configure("Value.TLabel", font=("Microsoft YaHei UI", 30, "bold"), foreground="#176a88")
        style.configure("Stop.TButton", background="#c93543", foreground="white")
        self._build()
        self.refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self._poll)

    def _build(self):
        outer = ttk.Frame(self.root, padding=int(20*self.ui_scale))
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, textvariable=self.heading_var, style="Title.TLabel").pack(anchor="w")
        ttk.Label(outer, textvariable=self.subtitle_var).pack(anchor="w", pady=(4, 14))
        connection = ttk.Frame(outer)
        connection.pack(fill="x")
        ttk.Label(connection, text="串口").pack(side="left")
        self.ports = ttk.Combobox(connection, textvariable=self.port_var, width=40, state="readonly")
        self.ports.pack(side="left", padx=8)
        self.refresh_button = ttk.Button(connection, text="刷新", command=self.refresh_ports)
        self.refresh_button.pack(side="left")
        self.connect_button = ttk.Button(connection, text="连接", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=8)
        ttk.Label(connection, text="115200 / 8N1").pack(side="left")
        ttk.Label(outer, textvariable=self.status_var, foreground="#176a88").pack(anchor="w", pady=(8, 10))

        display = ttk.Frame(outer)
        display.pack(fill="x")
        self.dial = tk.Canvas(display, width=int(260*self.ui_scale), height=int(260*self.ui_scale), bg="#eef2f6", highlightthickness=0)
        self.dial.pack(side="left", padx=(0, int(25*self.ui_scale)))
        values = ttk.Frame(display)
        values.pack(side="left", fill="both", expand=True, pady=18)
        ttk.Label(values, text="实际输出轴角度").pack(anchor="w")
        ttk.Label(values, textvariable=self.position_var, style="Value.TLabel").pack(anchor="w", pady=(3, 12))
        ttk.Label(values, text="固件已接受的目标").pack(anchor="w")
        ttk.Label(values, textvariable=self.confirmed_var, font=("Microsoft YaHei UI", 19)).pack(anchor="w", pady=(3, 12))
        ttk.Label(values, textvariable=self.detail_var).pack(anchor="w")
        ttk.Label(values, textvariable=self.reason_var, wraplength=int(550*self.ui_scale)).pack(anchor="w", pady=(10, 0))
        self._draw_dial()

        ttk.Separator(outer).pack(fill="x", pady=12)
        edit = ttk.Frame(outer)
        edit.pack(fill="x")
        ttk.Label(edit, text="请求目标（°）").pack(side="left")
        self.entry = ttk.Entry(edit, textvariable=self.entry_var, width=10, font=("Microsoft YaHei UI", 13))
        self.entry.pack(side="left", padx=8)
        self.entry.bind("<Return>", lambda _: self.send_target())
        self.send_button = ttk.Button(edit, text="发送目标", command=self.send_target)
        self.send_button.pack(side="left")
        self.stop_button = ttk.Button(edit, text="停止运动", style="Stop.TButton", command=self.stop)
        self.stop_button.pack(side="right")
        self.live_check = ttk.Checkbutton(edit, text="拖动实时发送", variable=self.live_var, command=self._live_changed)
        self.live_check.pack(side="right", padx=15)
        self.slider = ttk.Scale(outer, from_=0, to=360, orient="horizontal", variable=self.target_var, command=self._slider_changed)
        self.slider.pack(fill="x", pady=(14, 2))
        self.slider.bind("<ButtonRelease-1>", self._release)
        ticks = ttk.Frame(outer)
        ticks.pack(fill="x")
        for i, text in enumerate(("0°", "90°", "180°", "270°", "360°")):
            ticks.columnconfigure(i, weight=1)
            ttk.Label(ticks, text=text).grid(row=0, column=i, sticky="w" if i == 0 else "e" if i == 4 else "")
        presets = ttk.Frame(outer)
        presets.pack(fill="x", pady=10)
        self.preset_buttons = []
        for angle in (0, 90, 180, 270, 360):
            button = ttk.Button(presets, text=f"到 {angle}°", command=lambda a=angle: self.preset(a))
            button.pack(side="left", padx=(0, 8))
            self.preset_buttons.append(button)
        self.pwm_button = ttk.Button(presets, text="PWM持续运行 25%", command=self.run_pwm_test, state="disabled")
        self.pwm_button.pack(side="left", padx=(8, 0))
        ttk.Label(outer, text="连接时不自动运动；滑条最多每秒发送 10 次最新目标。停止后需重新发目标；故障会暂停实时发送。").pack(anchor="w", pady=(0, 8))
        log_header = ttk.Frame(outer)
        log_header.pack(fill="x")
        ttk.Label(log_header, text="串口收发日志").pack(side="left")
        ttk.Button(log_header, text="清空日志", command=lambda: self.log.delete("1.0", "end")).pack(side="right")
        self.log = ScrolledText(outer, height=8, font=("Consolas", 9), wrap="word", relief="flat")
        self.log.pack(fill="both", expand=True, pady=(5, 0))
        self._set_controls(False)

    def _set_controls(self, ready):
        ready = bool(ready and self.link and self.link.connected and self.feedback
                     and not self.firmware_mismatch and not self.pwm_mode and not self._reference_blocked())
        self.send_button.configure(state="normal" if ready else "disabled")
        self.send_button.configure(text="需重建零点" if self._reference_blocked() else
                                   "重试目标" if self.feedback and self.feedback.state == "FAULT" else "发送目标")
        movement = ready and self.feedback and self.feedback.state not in ("FAULT", "DISABLED", "SERVO_DISABLED", "WAIT_FEEDBACK")
        self.slider.configure(state="normal" if movement else "disabled")
        for button in self.preset_buttons:
            button.configure(state="normal" if ready else "disabled")
        self.stop_button.configure(state="normal" if self.link and self.link.connected else "disabled")
        self.pwm_button.configure(state="normal" if self._pwm_ready() else "disabled")

    def _pwm_ready(self):
        return bool(self.pwm_mode and self.link and self.link.connected and self.pwm_feedback and
                    self.pwm_feedback["ready"] == "1" and self.pwm_feedback["state"] in ("IDLE", "DONE") and
                    time.monotonic() - self.pwm_time <= 1.5)

    def run_pwm_test(self):
        if self._pwm_ready():
            self.pending_target = False
            self.live_var.set(False)
            self.link.target(PWM_RUN_COMMAND)
            self.status_var.set("已请求 PWM 持续运行，可点击停止运动。" if int(self.pwm_feedback["durationMs"]) == 0
                                else "已请求 PWM 点动，固定占空比运行，到时自动停机。")

    def _reference_blocked(self):
        if not self.feedback or self.feedback.state != "FAULT":
            return False
        return (self.feedback.fields.get("canRetry") == "0" or
                self.feedback.rx == "blocked_reference_check" or
                self.feedback.reason == "reference_check_required")

    def refresh_ports(self):
        if self.link:
            return
        old = self.port_var.get()
        self.port_map = {f"{p.device} — {p.description}": p.device for p in sorted(list_ports.comports())}
        choices = list(self.port_map)
        self.ports.configure(values=choices)
        self.port_var.set(old if old in self.port_map else choices[0] if choices else "")

    def toggle_connection(self):
        if self.link:
            self.pending_target = False
            self.link.close_link()
            self._set_controls(False)
            self.status_var.set("正在请求停止并断开…")
            return
        port = self.port_map.get(self.port_var.get())
        if not port:
            messagebox.showinfo("选择串口", "请插入 USB-TTL，刷新并选择对应串口。")
            return
        self.feedback = None
        self.feedback_time = 0
        self.firmware_mismatch = False
        self.pwm_mode = False
        self.pwm_feedback = None
        self.pwm_time = 0
        self.pending_target = False
        self.stale_stopped = False
        self.link = SerialLink(port)
        self.ports.configure(state="disabled")
        self.refresh_button.configure(state="disabled")
        self.connect_button.configure(text="断开")
        self.status_var.set(f"正在连接 {port}…")
        self.link.start()

    def _slider_changed(self, value):
        if self.setting:
            return
        self.entry_var.set(f"{float(value):.1f}")
        self.pending_target = self.live_var.get()
        self._draw_dial()

    def _release(self, _event):
        if self.live_var.get() and self.pending_target:
            self.send_target(quiet=True)

    def _live_changed(self):
        # 勾选本身不发指令；之后拖动或点击发送才会运动。
        self.pending_target = False

    def _set_target_display(self, value):
        self.setting = True
        self.target_var.set(value)
        self.entry_var.set(f"{value:.1f}")
        self.setting = False
        self._draw_dial()

    def preset(self, angle):
        self._set_target_display(angle)
        self.send_target()

    def send_target(self, quiet=False):
        if self.pwm_mode:
            self.pending_target = False
            if not quiet:
                messagebox.showinfo("当前为纯 PWM 测试", "请使用 PWM 运行按钮控制运行，或点击停止运动。")
            return
        if self._reference_blocked():
            self.pending_target = False
            if not quiet:
                messagebox.showinfo("目标未被接受", "固件故障已锁定，当前目标不能通过重发指令改变。检查故障原因后，按板上 RST 重新建立本次零点；仅断开重连上位机不会清除故障。")
            return
        if self.firmware_mismatch:
            self.pending_target = False
            if not quiet:
                messagebox.showinfo("板上仍是 SPI 测试固件", "请烧录 davinc_foc 的单电机闭环固件。收到 [SERVO] 反馈后才能控制角度。")
            return
        try:
            value = float(self.entry_var.get())
            payload = encode_target(value)
        except ValueError:
            self.pending_target = False
            if not quiet:
                messagebox.showerror("角度无效", "请输入 0–360 之间的数字，可带小数。")
            return
        if not self.link or not self.link.connected or not self.feedback or time.monotonic() - self.feedback_time > 1.5:
            self.pending_target = False
            if not quiet:
                messagebox.showinfo("反馈未就绪", f"尚未收到有效的 M{MOTOR_ID} 实时反馈，请检查串口、固件和接线。")
            return
        if self.feedback.state in ("WAIT_FEEDBACK", "DISABLED", "SERVO_DISABLED"):
            self.pending_target = False
            if not quiet:
                messagebox.showinfo("电机未就绪", "请先等待固件完成反馈检查；禁用或基准丢失时需要检查并重新上电。")
            return
        if quiet and self.feedback.state == "FAULT":
            self.pending_target = False
            return
        self._set_target_display(value)
        self.pending_target = False
        self.link.target(payload)
        self.last_send = time.monotonic()

    def stop(self):
        self.pending_target = False
        self.live_var.set(False)
        if self.link and self.link.connected:
            self.link.stop_motor()
            if self.pwm_mode:
                self.status_var.set("已请求停止 PWM 输出。")
            elif self.firmware_mismatch:
                self.status_var.set("当前为 SPI 测试固件，请烧录 davinc_foc 单电机闭环固件。")
            elif self.feedback is None:
                self.status_var.set("已请求停止；尚未收到闭环程序的 [SERVO] 反馈。")
            else:
                self.status_var.set("已请求停止；故障仍锁定，需要检查原因并重新建立零点。" if self._reference_blocked()
                                    else "已请求停止；重新发送目标可继续。")

    def _append_log(self, text):
        self.log.insert("end", text + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 800:
            self.log.delete("1.0", "201.0")
        self.log.see("end")

    def _receive(self, line):
        self._append_log("RX  " + line)
        pwm = parse_pwm_feedback(line)
        if pwm is not None:
            continuous = int(pwm["durationMs"]) == 0
            motor = pwm.get("motor", "1")
            self.root.title(f"M{motor} 纯 PWM 测试")
            self.heading_var.set(f"M{motor} 纯 PWM 持续运行" if continuous else f"M{motor} 纯 PWM 点动测试")
            self.subtitle_var.set("上电自动正转，持续输出至收到停止指令或断电。" if continuous else
                                  "点击 PWM 点动按钮运行一次，到时自动停止。")
            self.pwm_mode = True
            self.pwm_feedback = pwm
            self.pwm_time = time.monotonic()
            self.firmware_mismatch = False
            self.feedback = None
            self.feedback_time = 0
            self.pending_target = False
            self.live_var.set(False)
            self.stale_stopped = False
            self.position_var.set("未读取")
            self.confirmed_var.set("纯 PWM 持续运行" if continuous else "纯 PWM 点动")
            timing = "持续运行模式" if continuous else f"剩余 {pwm['remainingMs']} ms"
            self.detail_var.set(f"运行占空比 {pwm['dutyLow']}%    PWM读回 {pwm['pwmHz']} Hz    {timing}")
            self.reason_var.set(f"PWM=GPIO{pwm.get('PWM', '—')}  DIR=GPIO{pwm.get('DIR_PIN', '—')}  BRK=GPIO{pwm.get('BRK_PIN', '—')}；BRAKE={pwm['BRAKE']}  pwmRaw={pwm['pwmRaw']}  rx={pwm.get('rx','none')}；不进行角度定位。")
            if pwm["ready"] == "0":
                self.status_var.set("PWM 初始化失败，未启用输出。")
            elif pwm["state"] == "RUNNING":
                self.status_var.set("PWM 持续运行中，可点击停止运动。" if continuous else "PWM 点动运行中，到时自动停止。")
            else:
                self.status_var.set("PWM 已停止，点击 PWM 运行按钮可重新启动。")
            self.pwm_button.configure(text=f"PWM持续运行 {float(pwm['testPct']):g}%" if continuous else
                                      f"PWM点动 {float(pwm['testPct']):g}% / {int(pwm['durationMs'])/1000:g}秒")
            self._set_controls(False)
            self._draw_dial()
            return
        if line.strip().startswith(TEST_FIRMWARE_PREFIXES):
            self.pwm_mode = False
            self.pwm_feedback = None
            # SPI 测试只有原始角度，不具备电机控制协议，不能伪装成闭环反馈。
            if not self.firmware_mismatch and self.link and self.link.connected:
                self.link.stop_motor()  # 清掉可能遗留的待发目标。
            self.firmware_mismatch = True
            self.feedback = None
            self.feedback_time = 0
            self.pending_target = False
            self.position_var.set("— °")
            self.confirmed_var.set("— °")
            self.detail_var.set("速度 — °/s    输出 — %    误差 — °")
            self.status_var.set("当前为 SPI 测试固件，请烧录 davinc_foc 单电机闭环固件。")
            self.reason_var.set("已收到测试日志，但没有闭环 [SERVO] 反馈。烧录成功后控制按钮会自动启用。")
            self._set_controls(False)
            self._draw_dial()
            return
        snapshot = parse_feedback(line)
        if snapshot is None:
            return
        self.firmware_mismatch = False
        self.pwm_mode = False
        self.pwm_feedback = None
        self.heading_var.set(f"M{MOTOR_ID} 输出轴角度控制")
        self.root.title(f"M{MOTOR_ID} 电机角度控制  |  0–360°")
        self.subtitle_var.set(f"M{MOTOR_ID} + E2   /   减速比 107:1   /   0° 为本次上电建立的零点，360° 为完整一圈")
        previous = self.feedback
        self.feedback = snapshot
        self.feedback_time = time.monotonic()
        self.stale_stopped = False
        if previous and snapshot.ms < previous.ms:
            self.stop()
            self._append_log("提示：检测到固件计时归零；本次零点已重新建立，请重新确认目标。")
        if snapshot.state == "FAULT":
            self.pending_target = False
            self.live_var.set(False)
            # 固件已经执行故障停机。只取消本机待发目标，不补发 STOP，
            # 避免旧固件把目标改成当前位置、让界面误显示“目标0”。
            self.link.cancel_target()
        self.position_var.set(f"{snapshot.position:+.2f} °")
        self.confirmed_var.set(f"{snapshot.target:.2f} °")
        self.detail_var.set(f"速度 {snapshot.velocity:+.2f} °/s    输出 {snapshot.output:+.1f} %    误差 {snapshot.target-snapshot.position:+.2f} °")
        info = f"reason={snapshot.reason}    rx={snapshot.rx}"
        if "requested" in snapshot.fields:
            info += f"    请求={snapshot.fields['requested']}°"
        if snapshot.state == "FAULT":
            hint = FAULT_HINTS.get(snapshot.reason)
            if hint:
                info = hint + "；" + info
        self.reason_var.set(info)
        status = STATE_NAMES.get(snapshot.state, snapshot.state)
        if self._reference_blocked():
            status = ("故障锁定：新目标未接受，请检查原因后按 RST 重建零点。"
                      if snapshot.rx == "blocked_reference_check" else
                      "故障锁定：保留故障时目标，请检查原因后按 RST 重建零点。")
        self.status_var.set(status)
        ready = snapshot.state != "WAIT_FEEDBACK"
        self._set_controls(ready)
        self._draw_dial()

    def _draw_dial(self):
        c = self.dial
        c.delete("all")
        if self.pwm_mode:
            c.create_text(130, 100, text="PWM 测试", fill="#176a88", font=("Microsoft YaHei UI", 22, "bold"))
            c.create_text(130, 150, text="不读取角度", fill="#596b7e", font=("Microsoft YaHei UI", 12))
            c.scale("all", 0, 0, self.ui_scale, self.ui_scale)
            return
        x, y, radius = 130, 123, 93
        c.create_oval(x-radius, y-radius, x+radius, y+radius, outline="#d5dee7", width=8)
        for angle in range(0, 360, 30):
            a = math.radians(angle-90)
            c.create_line(x+86*math.cos(a), y+86*math.sin(a), x+99*math.cos(a), y+99*math.sin(a), fill="#8795a5", width=2)
        for angle in (0, 90, 180, 270):
            a=math.radians(angle-90)
            c.create_text(x+112*math.cos(a), y+112*math.sin(a), text=str(angle), fill="#596b7e", font=("Segoe UI", 9))
        def needle(angle, color, length, width):
            a=math.radians(angle-90)
            c.create_line(x, y, x+length*math.cos(a), y+length*math.sin(a), fill=color, width=width, arrow="last")
        needle(self.target_var.get(), "#e4a640", 83, 3)
        if self.feedback:
            needle(self.feedback.position, "#176a88", 74, 5)
        c.create_oval(x-5, y-5, x+5, y+5, fill="#176a88", outline="")
        c.create_text(130, 248, text="蓝：实际角度   黄：请求目标", fill="#596b7e", font=("Microsoft YaHei UI", 9))
        c.scale("all", 0, 0, self.ui_scale, self.ui_scale)

    def _poll(self):
        link = self.link
        if link:
            for _ in range(120):
                try:
                    kind, data = link.events.get_nowait()
                except queue.Empty:
                    break
                if kind == "line":
                    self._receive(data)
                elif kind == "tx":
                    self._append_log("TX  " + data)
                elif kind == "connected":
                    self.status_var.set(f"已连接 {data}，等待 M{MOTOR_ID} 反馈…")
                    self._set_controls(False)
                elif kind in ("error", "warning"):
                    self._append_log(kind.upper() + "  " + data)
                    self.status_var.set("串口异常：" + data)
                elif kind == "closed":
                    self.link = None
                    self.pending_target = False
                    self._set_controls(False)
                    self.connect_button.configure(text="连接")
                    self.ports.configure(state="readonly")
                    self.refresh_button.configure(state="normal")
                    self.status_var.set("串口已断开；画面保留最后一次反馈。")
                    break
        now = time.monotonic()
        if self.link and self.pwm_mode and now-self.pwm_time > 1.5:
            if not self.stale_stopped:
                self.stop()
                self.stale_stopped = True
            self._set_controls(False)
            self.status_var.set("PWM 测试反馈超时，已请求停止。")
        if self.link and self.feedback and now-self.feedback_time > 1.5:
            self._set_controls(False)
            self.status_var.set("反馈已超时，已请求停止，请检查串口连接。")
            if not self.stale_stopped:
                self.stop()
                self.stale_stopped = True
        if self.pending_target and now-self.last_send >= 0.1:
            self.send_target(quiet=True)
        self.root.after(50, self._poll)

    def close(self):
        if self.link:
            self.link.close_link()
            self.link.join(timeout=0.7)
        self.root.destroy()


def main():
    # 使 Windows 高分屏上的控件和中文更清晰。
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):
        pass
    root = tk.Tk()
    import sys
    if "--legacy" in sys.argv:
        MotorApp(root)
    else:
        from dashboard import Dashboard
        dashboard = Dashboard(root)
        if len(sys.argv) == 3 and sys.argv[1] == "--port":
            dashboard.port.set(sys.argv[2])
            dashboard.toggle()
    root.mainloop()


if __name__ == "__main__":
    main()
