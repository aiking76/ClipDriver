"""Four independent output shafts. Only explicit user actions can request motion."""
from collections import deque
import math
import queue
import time
import tkinter as tk
from tkinter import ttk
from serial.tools import list_ports
from protocol import encode_target, parse_feedback
from serial_link import SerialLink

BG = "#080f19"
PANEL = "#101d2c"
EDGE = "#26394b"
MUTED = "#93abc1"
TEXT = "#eff7ff"
DARK = "#091421"
RED = "#ff6679"
GOLD = "#ffc165"
MINT = "#46dfb1"
COLORS = ("#47dcff", "#779fff", "#43e1bf", "#b69aff")
STATES = {"FAULT": "故障", "WAIT_FEEDBACK": "校验反馈", "DONE": "就绪",
          "WAIT_DIRECTION": "等待换向", "TRACK": "跟踪中", "SETTLING": "稳定中",
          "SERVO_DISABLED": "已禁用"}
FONT = "Microsoft YaHei UI"
MONO = "Consolas"


def label(parent, text, size=14, color=TEXT, font=FONT, bold=False, **kw):
    return tk.Label(parent, text=text, bg=parent["bg"], fg=color, bd=0,
                    font=(font, -size, "bold" if bold else "normal"), **kw)


def button(parent, text, command, bg=EDGE, fg=TEXT):
    return tk.Button(parent, text=text, command=command, bg=bg, fg=fg,
                     activebackground="#36526c", activeforeground=TEXT,
                     disabledforeground="#70869c", cursor="hand2", relief="flat",
                     font=(FONT, -14, "bold"), bd=0, padx=14, pady=6, highlightthickness=0)


class AxisPanel:
    def __init__(self, app, parent, axis):
        self.app, self.axis = app, axis
        self.color = COLORS[axis-1]
        self.sample = None
        self.timestamp = 0
        self.history = deque(maxlen=100)
        self.live = tk.BooleanVar(value=False)
        self.value = tk.StringVar(value="0.0")
        box = tk.Frame(parent, bg=PANEL, highlightbackground=EDGE, highlightthickness=1)
        box.grid(row=(axis-1)//2, column=(axis-1)%2, sticky="nsew", padx=6, pady=6)
        head = tk.Frame(box, bg=PANEL)
        head.pack(fill="x", padx=18, pady=(13, 4))
        tk.Frame(head, bg=self.color, width=4, height=19).pack(side="left", padx=(0, 10))
        label(head, f"M{axis}", 21, self.color, MONO, True).pack(side="left")
        label(head, f"  /  E{axis}", 15, MUTED, MONO).pack(side="left")
        self.state = label(head, "●  离线", 14, MUTED, bold=True)
        self.state.pack(side="right")
        self.single = label(head, "电机单圈  —", 14, MUTED)
        self.single.pack(side="left", padx=20)
        controls = tk.Frame(box, bg=PANEL)
        controls.pack(side="bottom", fill="x", padx=18, pady=(5, 15))
        self.entry = tk.Entry(controls, textvariable=self.value, width=7, font=(MONO, -18),
                              bg=DARK, fg=TEXT, insertbackground=TEXT, justify="center",
                              disabledbackground=DARK, disabledforeground=MUTED,
                              relief="flat", highlightthickness=1, highlightbackground=EDGE,
                              highlightcolor=self.color)
        self.entry.pack(side="left", ipady=5)
        self.entry.bind("<Return>", lambda e: self.send())
        self.entry.bind("<KeyRelease>", self.sync_entry)
        label(controls, "°", 19, MUTED).pack(side="left", padx=(4, 9))
        self.send_btn = button(controls, "发送", self.send, self.color, BG)
        self.send_btn.pack(side="left")
        self.stop_btn = button(controls, "停止", self.stop, "#382331", RED)
        self.stop_btn.pack(side="right")
        self.check = tk.Checkbutton(controls, text="实时拖动", variable=self.live,
                                    font=(FONT, -13), bg=PANEL, fg=MUTED, selectcolor=DARK,
                                    activebackground=PANEL, activeforeground=TEXT, bd=0)
        self.check.pack(side="right", padx=10)
        self.note = label(box, "等待串口反馈", 13, MUTED, anchor="w")
        self.note.pack(side="bottom", fill="x", padx=18)
        self.track = tk.Canvas(box, bg=PANEL, height=41, highlightthickness=0)
        self.track.pack(side="bottom", fill="x", padx=18)
        self.track.bind("<Configure>", self.draw_slider)
        for event in ("<Button-1>", "<B1-Motion>"):
            self.track.bind(event, self.slide)
        self.dial = tk.Canvas(box, bg=PANEL, width=1, height=1, highlightthickness=0)
        self.dial.pack(fill="both", expand=True, padx=12)
        self.dial.bind("<Configure>", self.draw)
        self.reset("离线")

    def reset(self, status):
        self.sample = None
        self.single.config(text="电机单圈  —")
        self.history.clear()
        self.live.set(False)
        self.state.config(text="●  "+status, fg=MUTED)
        self.note.config(text="等待四轴闭环反馈", fg=MUTED)
        self.controls(False)
        self.draw()

    def controls(self, enabled, retry=False):
        self.enabled = enabled
        for widget in (self.entry, self.check):
            widget.config(state="normal" if enabled else "disabled")
        self.send_btn.config(state="normal" if enabled or retry else "disabled",
                             bg=self.color if enabled or retry else EDGE,
                             text="复检" if retry else "发送")
        self.draw_slider()

    def fresh(self):
        return self.sample and time.monotonic()-self.timestamp < 1.5 and self.app.online()

    def sync_entry(self, event=None):
        self.draw_slider()
        self.draw()

    def target(self):
        try:
            number = float(self.value.get())
            if 0 <= number <= 360:
                return number
        except ValueError:
            pass
        return None

    def slide(self, event):
        if not self.enabled or not self.fresh():
            return
        span = max(1, self.track.winfo_width()-32)
        angle = min(360, max(0, (event.x-16)*360/span))
        self.value.set(f"{angle:.1f}")
        self.sync_entry()
        if self.live.get():
            self.send()

    def send(self):
        if not self.fresh():
            return
        if self.sample.state == "FAULT" and self.sample.fields.get("canRetry") == "1":
            self.app.link.target(f"RETRY{self.axis:02d}\r\n".encode(), self.axis)
            return
        if not self.enabled:
            return
        if self.target() is None:
            self.note.config(text="请输入 0 到 360 之间的角度", fg=RED)
            return
        self.app.link.target(encode_target(self.target(), self.axis), self.axis)

    def stop(self):
        self.live.set(False)
        if self.app.online():
            self.app.link.stop_motor(self.axis)

    def receive(self, sample):
        if self.sample and sample.ms < self.sample.ms:
            self.live.set(False)
            self.app.link.cancel_target(self.axis)
            self.history.clear()
        self.timestamp = time.monotonic()
        self.sample = sample
        raw = sample.fields.get("raw", "")
        if raw.isdigit() and int(raw) < 16384:
            angle = int(raw)*360/16384
            self.single.config(text=f"电机单圈  {angle:.2f}°", fg=self.color)
        self.history.append(sample.position)
        fault = sample.state == "FAULT"
        enabled = sample.state in ("DONE", "WAIT_DIRECTION", "TRACK", "SETTLING")
        if not enabled:
            self.live.set(False)
            self.app.link.cancel_target(self.axis)
        retry = fault and sample.fields.get("canRetry") == "1"
        self.controls(enabled, retry)
        name = STATES.get(sample.state, sample.state)
        if sample.rx == "stopped" and sample.state == "DONE":
            name = "已停止"
        self.state.config(text="●  "+name, fg=RED if fault else MINT if enabled else GOLD)
        if fault:
            warning = "编码器反馈超时" if sample.reason == "startup_feedback_timeout" else sample.reason
            if raw == "0" and sample.fields.get("status") == "00":
                warning = "编码器读零 · " + warning
            info = warning + ("  ·  复检后重新发目标" if retry else "  ·  请检查故障并重建零点")
        elif sample.rx == "blocked":
            info = "目标未接受，请检查反馈后重新发送"
        elif self.target() is None:
            info = "请输入 0 到 360 之间的角度"
        else:
            info = f"误差  {sample.target-sample.position:+.2f}°     ·     采样  {sample.fields.get('egap','—')} μs     ·     异常帧  {sample.fields.get('bad','—')}"
        self.note.config(text=info, fg=RED if fault or sample.rx == "blocked" else MUTED)
        self.draw()

    def draw_slider(self, event=None):
        c = self.track
        c.delete("all")
        span = c.winfo_width()-32
        if span < 1:
            return
        color = self.color if self.enabled else MUTED
        x = 16+span*(self.target() or 0)/360
        c.create_line(16, 12, span+16, 12, width=4, fill="#2a4055", capstyle="round")
        c.create_line(16, 12, x, 12, width=4, fill=color, capstyle="round")
        for i in range(5):
            tick = 16+span*i/4
            c.create_text(tick, 30, text=f"{90*i}°", font=(MONO,-12), fill=MUTED)
        c.create_oval(x-7,5,x+7,19,fill=DARK,outline=color,width=3)

    def draw(self, event=None):
        c = self.dial
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if h < 30 or w < 100:
            return
        s = self.sample
        color = self.color if s else "#496077"
        r = min(h*.48, w*.205, 110)
        cx, cy = w*.225, h*.53
        def point(deg, radius):
            a = math.radians(225-.75*deg)
            return cx+radius*math.cos(a), cy-radius*math.sin(a)
        for i in range(61):
            c.create_line(*point(i*6,r*.89), *point(i*6,r*(.99 if i%5==0 else .94)),
                          fill=color if i%5==0 else "#35506a", width=2 if i%5==0 else 1)
        radius = r*.79
        bounds = (cx-radius, cy-radius, cx+radius, cy+radius)
        c.create_arc(*bounds, start=225, extent=-270, style="arc", outline="#253c51", width=7)
        if s:
            pos = max(0,min(360,s.position))
            c.create_arc(*bounds, start=225, extent=-.75*pos, style="arc", outline=color, width=7)
            x,y = point(pos,radius)
            c.create_oval(x-4,y-4,x+4,y+4,fill=TEXT,outline=color,width=2)
            c.create_line(*point(s.target,r*.68),*point(s.target,r*.88),fill=GOLD,width=3)
        c.create_text(cx,cy-r*.18,text="输出轴角度",fill=MUTED,font=(FONT,-12))
        c.create_text(cx,cy+r*.12,text=f"{s.position:.2f}°" if s else "—",
                      fill=TEXT,font=(MONO,-max(15,int(r*.30)),"bold"))
        c.create_text(cx,cy+r*.64,text="0 — 360°",fill=MUTED,font=(MONO,-11))
        x0 = int(w*.45)
        for i,(title,val,ink) in enumerate([
                ("反馈目标",f"{s.target:.2f}°" if s else "—",GOLD),
                ("轴速",f"{s.velocity:+.2f} °/s" if s else "—",TEXT),
                ("输出",f"{s.output:+.1f} %" if s else "—",TEXT)]):
            y = h*(.13+.19*i)
            c.create_text(x0,y,anchor="w",text=title,fill=MUTED,font=(FONT,-14))
            c.create_text(w-12,y,anchor="e",text=val,fill=ink,font=(MONO,-19,"bold"))
        top, bottom = h*.67, h*.94
        for i in range(4):
            y = top+(bottom-top)*i/3
            c.create_line(x0,y,w-12,y,fill=EDGE)
        for i in range(11):
            x = x0+(w-12-x0)*i/10
            c.create_line(x,top,x,bottom,fill=EDGE)
        if len(self.history)>1:
            pts = []
            for i,pos in enumerate(reversed(self.history)):
                pts.extend((w-12-(w-12-x0)*i/99, bottom-(bottom-top)*max(0,min(360,pos))/360))
            c.create_line(*pts, fill=color,width=2)


class Dashboard:
    def __init__(self, root):
        self.root = root
        root.title("AXIS / 04    四轴运动控制台")
        root.configure(bg=BG)
        root.geometry(f"{min(1280,root.winfo_screenwidth()-36)}x{min(888,root.winfo_screenheight()-88)}")
        root.minsize(980, 690)
        self.link = None
        self.logs = deque(maxlen=600)
        self.log_window = None
        self.closing = False
        self.started = 0
        top = tk.Frame(root, bg=BG)
        top.pack(fill="x", padx=24, pady=(16,10))
        logo = tk.Canvas(top, width=38,height=38,bg=BG,highlightthickness=0)
        logo.pack(side="left")
        for i in range(4):
            x, y = 2+17*(i%2), 2+17*(i//2)
            logo.create_polygon(x,y+13,x+5,y,x+17,y,x+12,y+13,fill=COLORS[i])
        label(top, "四轴运动控制台", 23, bold=True).pack(side="left", padx=10)
        label(top, "AXIS / 04", 15, MUTED, MONO, True).pack(side="left")
        button(top,"■   全部停止",self.stop_all, "#cc344e","white").pack(side="right", ipady=3)
        self.toggle_btn = button(top,"连接",self.toggle,MINT,BG)
        self.toggle_btn.pack(side="right",padx=(6,18))
        self.refresh_btn = button(top,"刷新",self.refresh)
        self.refresh_btn.pack(side="right",padx=(6,0))
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("Port.TCombobox",padding=6,arrowcolor=TEXT,arrowsize=13,
                        bordercolor=EDGE,lightcolor=EDGE,darkcolor=EDGE,background=EDGE)
        style.map("Port.TCombobox",fieldbackground=[("readonly",PANEL),("disabled",PANEL)],
                  foreground=[("readonly",TEXT),("disabled",MUTED)],selectbackground=[("readonly",PANEL)],
                  selectforeground=[("readonly",TEXT)])
        self.port = ttk.Combobox(top, state="readonly", font=(MONO,-16), width=9,style="Port.TCombobox")
        self.port.pack(side="right")
        label(top,"UART  115200",14,MUTED,MONO).pack(side="right",padx=12)
        self.refresh()
        footer = tk.Frame(root,bg=BG)
        footer.pack(side="bottom",fill="x",padx=24,pady=(6,12))
        self.status = label(footer,"●  未连接",14,MUTED)
        self.status.pack(side="left")
        button(footer,"串口日志",self.show_log).pack(side="right")
        label(footer,"输出轴  0–360°    /    上电位置为零点    /    减速比 107:1",13,MUTED).pack(side="right",padx=20)
        body = tk.Frame(root,bg=BG)
        body.pack(expand=True,fill="both",padx=16)
        for i in range(2):
            body.grid_columnconfigure(i,weight=1,uniform="column")
            body.grid_rowconfigure(i,weight=1,uniform="row")
        self.panels = [AxisPanel(self,body,i) for i in range(1,5)]
        root.protocol("WM_DELETE_WINDOW",self.close)
        root.bind("<Escape>",lambda e:self.stop_all())
        self.timer = root.after(40,self.poll)

    def refresh(self):
        ports = sorted(list_ports.comports(),key=lambda p:(p.vid!=0x1a86,p.device))
        names = [p.device for p in ports]
        self.port.config(values=names)
        if self.port.get() not in names:
            self.port.set(names[0] if names else "")

    def online(self):
        return self.link and self.link.connected and not self.closing

    def toggle(self):
        if self.link:
            self.closing = True
            self.toggle_btn.config(state="disabled")
            self.link.close_link()
            return
        if not self.port.get():
            self.status.config(text="请接入串口并刷新",fg=GOLD)
            return
        self.link = SerialLink(self.port.get())
        self.started = time.monotonic()
        self.closing = False
        self.port.config(state="disabled")
        self.refresh_btn.config(state="disabled")
        self.toggle_btn.config(text="断开",bg=EDGE,fg=TEXT)
        self.status.config(text="等待四轴反馈",fg=GOLD)
        self.link.start()

    def stop_all(self):
        for panel in self.panels:
            panel.live.set(False)
        if self.online():
            self.link.stop_motor()
            self.status.config(text="已请求全部停止",fg=GOLD)

    def show_log(self):
        if self.log_window and self.log_window.winfo_exists():
            self.log_window.lift()
            return
        self.log_window = tk.Toplevel(self.root)
        self.log_window.title("串口日志  /  RX + TX")
        self.console = tk.Text(self.log_window,bg=DARK,fg=TEXT,font=(MONO,-14),
                               width=114,height=30,padx=14,pady=10,wrap="char")
        self.console.pack(fill="both",expand=True)
        self.console.insert("end","\n".join(self.logs)+"\n")
        self.console.see("end")
        self.console.config(state="disabled")

    def log(self, kind, data):
        line = f"{'RX' if kind=='line' else kind.upper()}  {data}"
        self.logs.append(line)
        if self.log_window and self.log_window.winfo_exists():
            self.console.config(state="normal")
            bottom = self.console.yview()[1] >= .99
            self.console.insert("end",line+"\n")
            if int(self.console.index("end").split(".")[0]) > 650:
                self.console.delete("1.0","61.0")
            if bottom:
                self.console.see("end")
            self.console.config(state="disabled")

    def receive(self,line):
        if line.startswith(("[SPI4]", "[PWM-TEST]")) or (line.startswith("[SERVO]") and "axes=4" not in line):
            self.link.cancel_target()
            for panel in self.panels:
                panel.reset("固件不匹配")
            self.status.config(text="请连接四轴闭环固件",fg=GOLD)
            return
        if "axes=4" not in line.split():
            return
        for panel in self.panels:
            sample = parse_feedback(line,panel.axis)
            if sample and sample.fields.get("axis")==f"{panel.axis:02d}":
                panel.receive(sample)
                return

    def poll(self):
        while self.link:
            try:
                kind,data = self.link.events.get_nowait()
            except queue.Empty:
                break
            self.log(kind,data)
            if kind == "line" and self.online():
                self.receive(data)
            elif kind == "closed":
                self.link = None
                self.closing = False
                self.port.config(state="readonly")
                self.toggle_btn.config(text="连接",bg=MINT,fg=BG,state="normal")
                self.refresh_btn.config(state="normal")
                self.status.config(text="连接已关闭  ·  详情见串口日志",fg=MUTED)
                for panel in self.panels:
                    panel.reset("离线")
        if self.online():
            for panel in self.panels:
                if panel.sample and not panel.fresh():
                    panel.stop()
                    panel.reset("反馈超时")
            count = sum(bool(p.fresh()) for p in self.panels)
            if count:
                self.status.config(text=f"●  {self.link.port}    /    实时反馈  {count} / 4",
                                   fg=MINT if count==4 else GOLD)
            elif time.monotonic()-self.started > 2 and "固件" not in self.status["text"]:
                self.status.config(text="未收到反馈，请检查 J1 串口和波特率",fg=GOLD)
        self.timer = self.root.after(40,self.poll)

    def close(self):
        self.root.after_cancel(self.timer)
        if self.link:
            self.link.close_link()
            self.link.join(timeout=.8)
        self.root.destroy()
