"""Four independent output shafts. Only explicit user actions can request motion."""
from collections import deque
import sys
import math
import queue
import time
import tkinter as tk
from tkinter import ttk, messagebox
from serial.tools import list_ports
from protocol import encode_target, parse_feedback, encode_jaw, LIMITS, KEYS, jog_target
from serial_link import SerialLink

# Tk on Windows uses Mod1 for Num Lock and 0x20000 for Alt.
SHORTCUT_MASK = 0x20004 if sys.platform == "win32" else 0x0c

def motion_key(event):
    name=event.keysym.lower()
    return {"kp_1":"1","kp_2":"2"}.get(name,name)

if sys.platform == "win32":
    import ctypes
    associate_ime=ctypes.WinDLL("imm32").ImmAssociateContext
    associate_ime.argtypes=[ctypes.c_void_p,ctypes.c_void_p]
    associate_ime.restype=ctypes.c_void_p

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



NAMES = ("主轴旋转", "俯仰", "夹爪 A", "夹爪 B")
REF = {"unset":"临时坐标 · 未标零", "temporary":"临时坐标 · 待保存", "saving":"停稳后保存",
       "saved":"零位及角度已保存", "lost":"位置不确定 · 请重新对中标零",
       "boot":"正在核对位置", "error":"存储异常 · 禁止运动"}


class AxisPanel:
    def __init__(self,app,parent,axis):
        self.app,self.axis = app,axis
        self.lo,self.hi = LIMITS[axis-1]
        self.color = COLORS[axis-1]
        self.value = tk.StringVar(value="0.0")
        self.live = tk.BooleanVar(value=False)
        self.timestamp = 0
        self.sample = None
        self.enabled = False
        self.scales = []
        box = tk.Frame(parent,bg=PANEL,padx=9,pady=12)
        box.grid(row=0,column=axis-1,sticky="nsew",padx=3)
        tk.Frame(box,bg=self.color,height=2).pack(fill="x",pady=(0,10))
        label(box,f"M{axis}   /   E{axis}",16,self.color,MONO,True).pack()
        label(box,NAMES[axis-1],14).pack(pady=3)
        self.state = label(box,"离线",12,MUTED)
        self.state.pack()
        self.dial = tk.Canvas(box,bg=PANEL,width=1,height=125,highlightthickness=0)
        self.dial.pack(fill="both",expand=True)
        self.dial.bind("<Configure>",self.draw)
        self.single = label(box,"",12,MUTED)
        self.single.pack()
        self.metrics = label(box,"",13,TEXT,MONO)
        self.metrics.pack(pady=(6,3))
        self.note = label(box,"",12,MUTED,wraplength=145,height=2)
        self.note.pack(fill="x")
        self.add_scale(box)
        label(box,f"{self.lo}°  —  {self.hi}°",12,MUTED,MONO).pack()
        row=tk.Frame(box,bg=PANEL)
        row.pack(pady=6)
        self.entry=tk.Entry(row,textvariable=self.value,width=6,justify="center",fg=TEXT,
                            insertbackground=TEXT,bg=DARK,font=(MONO,-16),relief="flat")
        self.entry.pack(side="left",ipady=5)
        self.entry.bind("<Return>",lambda e:self.send())
        self.entry.bind("<FocusOut>",lambda e:self.sync_entry())
        self.send_btn=button(row,"发送",self.send,self.color,BG)
        self.send_btn.config(padx=7)
        self.send_btn.pack(side="left",padx=(4,0))
        self.check=tk.Checkbutton(box,text="实时拖动",variable=self.live,bg=PANEL,fg=MUTED,
            selectcolor=DARK,activebackground=PANEL,activeforeground=TEXT,font=(FONT,-12),bd=0)
        self.check.pack()
        button(box,"停止",self.stop,"#382331",RED).pack(fill="x",pady=(7,0))
        self.reset("离线")

    def add_scale(self,parent):
        # Shared draft angle on the main control and individual trim panels.
        v=tk.DoubleVar(value=0)
        scale=tk.Scale(parent,variable=v,from_=self.lo,to=self.hi,orient="horizontal",
            resolution=.1,bg=parent["bg"],fg=TEXT,troughcolor=EDGE,activebackground=self.color,
            highlightthickness=0,bd=0,width=9,sliderlength=18,length=60,showvalue=False)
        scale.pack(fill="x",expand=True if parent["bg"]==DARK else False)
        self.scales.append((v,scale))
        def changed(*_):
            if getattr(self,"syncing",False) or not self.enabled or not self.fresh(): return
            self.value.set(f"{v.get():.1f}")
            self.sync_entry()
            if self.live.get(): self.send()
        v.trace_add("write",changed)
        scale.config(state="normal" if self.enabled else "disabled")

    def sync_entry(self):
        n=self.target()
        if n is None: return
        self.syncing=True
        try:
            for v,_ in self.scales: v.set(n)
        finally: self.syncing=False

    def controls(self,enabled,retry=False):
        self.enabled=enabled
        state="normal" if enabled else "disabled"
        for w in (self.entry,self.check,*(w for _,w in self.scales)): w.config(state=state)
        self.send_btn.config(state="normal" if enabled or retry else "disabled",
            text="复检" if retry else "发送",bg=self.color if enabled or retry else EDGE)
        if not enabled: self.live.set(False)

    def reset(self,status):
        self.sample=None
        self.controls(False)
        self.state.config(text=status,fg=MUTED)
        self.metrics.config(text="目标 —\n速度 —\n输出 —")
        self.note.config(text="等待反馈")
        self.single.config(text="单圈 —")
        self.draw()

    def fresh(self):
        return self.sample and time.monotonic()-self.timestamp<1.5 and self.app.online()

    def target(self):
        try:
            v=float(self.value.get())
            if self.lo<=v<=self.hi: return v
        except ValueError: pass

    def send(self):
        if not self.fresh(): return
        if self.sample.state=="FAULT" and self.sample.fields.get("canRetry")=="1":
            self.app.link.target(f"RETRY{self.axis:02d}\r\n".encode(),self.axis)
        elif self.enabled and self.target() is not None:
            self.sync_entry()
            self.app.link.target(encode_target(self.target(),self.axis),self.axis)

    def stop(self):
        self.live.set(False)
        if self.app.online(): self.app.link.stop_motor(self.axis)

    def receive(self,s):
        old=self.sample
        reset=not old or s.ms<old.ms or old.state=="WAIT_FEEDBACK" or old.fields.get("ref")=="boot"
        if reset or (s.rx=="marked" and old.fields.get("cmd")!=s.fields.get("cmd")):
            self.live.set(False)
            self.app.link.cancel_target(self.axis)
            self.value.set(f"{max(self.lo,min(self.hi,s.position)):.1f}")
            self.sync_entry()
        self.timestamp=time.monotonic()
        self.sample=s
        f=s.fields
        raw=f.get("raw","")
        self.single.config(text=f"单圈 {int(raw)*360/16384:.2f}°" if raw.isdigit() else "单圈 —")
        fault=s.state=="FAULT"
        enabled=(s.state in ("DONE","WAIT_DIRECTION","TRACK","SETTLING") and
                 f.get("home")!="1" and f.get("ref") not in ("boot","error") and
                 not (self.axis>=3 and f.get("jaw")=="1"))
        if not enabled and not (self.axis>=3 and f.get("jaw")=="1" and not fault):
            self.app.link.cancel_target(self.axis)
        if self.app.holding and self.app.active_key and (
                KEYS[self.app.active_key][0]==self.axis or
                (self.axis>=3 and KEYS[self.app.active_key][0]==34)):
            self.value.set(f"{s.target:.2f}")
            self.sync_entry()
        self.controls(enabled,fault and f.get("canRetry")=="1")
        name=STATES.get(s.state,s.state)
        self.state.config(text="●  "+name,fg=RED if fault else MINT if enabled else GOLD)
        self.metrics.config(text=f"目标 {s.target:.2f}°\n速度 {s.velocity:.1f}°/s\n输出 {s.output:.1f}%")
        warn={"blocked":"目标未接受","jaw_skew":"联动偏差超限","jaw_fault":"联动故障",
              "jaw_blocked":"联动目标超限或未静止","home_fault":"归零中断","home_timeout":"归零超时"}.get(s.rx)
        if fault: warn=s.reason
        self.note.config(text=warn or f"误差 {s.target-s.position:+.2f}°",fg=RED if warn else MUTED)
        self.draw()

    def draw(self,event=None):
        c=self.dial
        c.delete("all")
        w,h=c.winfo_width(),c.winfo_height()
        r=min(w*.43,h*.48,91)
        if r<12:return
        x,y=w/2,h*.54
        box=(x-r,y-r,x+r,y+r)
        c.create_arc(*box,start=225,extent=-270,style="arc",width=5,outline=EDGE)
        s=self.sample
        if s:
            k=270/(self.hi-self.lo)
            c.create_arc(*box,start=225+self.lo*k,extent=-s.position*k,style="arc",width=5,outline=self.color)
            for a,color in ((0,MUTED),(s.target,GOLD),(s.position,self.color)):
                t=math.radians(225-(a-self.lo)*k)
                dx,dy=r*math.cos(t),-r*math.sin(t)
                c.create_line(x+.86*dx,y+.86*dy,x+1.08*dx,y+1.08*dy,fill=color,width=3)
        c.create_text(x,y,text=f"{s.position:.2f}°" if s else "—",fill=TEXT,
                      font=(MONO,-max(13,int(r*.32)),"bold"))


class JawBar:
    """与单轴面板共享反馈。拖动只预览，每次点击只执行一步。"""
    def __init__(self, app):
        self.app = app
        self.pending = 0
        bar=app.left
        self.values=[tk.DoubleVar(value=0) for _ in range(2)]
        self.motion=[]
        for p in app.panels[:2]:
            row=tk.Frame(bar,bg=PANEL)
            row.pack(fill="x",pady=(0,8))
            label(row,NAMES[p.axis-1],16,TEXT,bold=True).pack(side="left")
            b=button(row,"发送",p.send,EDGE,p.color)
            b.pack(side="right")
            self.motion.append(b)
            label(row,"",16,p.color,MONO,textvariable=p.value).pack(side="right",padx=10)
            track=tk.Frame(bar,bg=DARK)
            track.pack(fill="x",pady=(0,16))
            p.add_scale(track)
        tk.Frame(bar,bg=EDGE,height=1).pack(fill="x",pady=(0,12))
        label(bar,"夹爪联动   /   每次增量",16,MINT,bold=True).pack(anchor="w")
        self.actions=[]
        for i,words in enumerate((("闭合","张开"),("右偏","左偏"))):
            row=tk.Frame(bar,bg=PANEL)
            row.pack(fill="x",pady=(9,0))
            for j,name in enumerate(words):
                b=button(row,name,lambda i=i,j=j:self.select(i,1 if j else -1),EDGE,COLORS[2+i])
                b.pack(side="right" if j else "left")
                self.actions.append(b)
            label(row,"",16,TEXT,MONO,textvariable=self.values[i]).pack(expand=True)
            tk.Scale(bar,variable=self.values[i],from_=-5,to=5,resolution=.5,orient="horizontal",
                     bg=PANEL,fg=TEXT,troughcolor=EDGE,activebackground=COLORS[2+i],highlightthickness=0,
                     showvalue=False,bd=0,width=9,sliderlength=18,length=80).pack(fill="x",pady=4)
            self.values[i].trace_add("write",self.refresh)
        self.preview=label(bar,"",14,MUTED)
        self.preview.pack(pady=7)
        row=tk.Frame(bar,bg=PANEL)
        row.pack(fill="x")
        self.go=button(row,"执行一步",self.send,MINT,BG)
        self.go.pack(side="left",expand=True,fill="x")
        button(row,"双停",self.stop,"#382331",RED).pack(side="right",padx=(6,0))
        self.refresh()

    def select(self,i,sign):
        self.values[1-i].set(0)
        self.values[i].set(sign*(abs(self.values[i].get()) or 1))

    def clear(self):
        for v in self.values:
            v.set(0)

    def ready(self):
        return all(p.fresh() and p.sample.state=="DONE" and p.enabled and p.sample.fields.get("jaw")=="0"
                   and abs(p.sample.velocity)<=1.5 for p in self.app.panels[2:])

    def refresh(self,*_):
        g,y = [v.get() for v in self.values]
        valid = 0.5 <= abs(g)+abs(y) <= 5
        ready = self.ready() and time.monotonic() >= self.pending
        for p,b in zip(self.app.panels,self.motion):
            b.config(state="normal" if p.enabled and p.fresh() else "disabled")
        if not ready:
            text = "等待两轴就绪"
        elif any(abs(p.sample.position+d)>80 for p,d in zip(self.app.panels[2:],(g+y,g-y))):
            text = f"M3 {g+y:+.1f}°  M4 {g-y:+.1f}°"
            valid = False
        elif abs(g)+abs(y)>5:
            text = f"M3 {g+y:+.1f}°  M4 {g-y:+.1f}°"
        else:
            text = f"M3 {g+y:+.1f}°  M4 {g-y:+.1f}°"
        self.preview.config(text=text,fg=TEXT if ready and valid else GOLD)
        self.go.config(state="normal" if valid and ready else "disabled",
                       bg=MINT if valid and ready else EDGE)

    def send(self):
        if not self.ready() or time.monotonic() < self.pending:
            return
        g,y=(v.get() for v in self.values)
        if any(abs(p.sample.position+d)>80 for p,d in zip(self.app.panels[2:],(g+y,g-y))): return
        try:
            data = encode_jaw(*(v.get() for v in self.values))
        except ValueError:
            return
        for p in self.app.panels[2:]:
            p.live.set(False)
        self.pending = time.monotonic()+.4
        self.app.link.target(data,34)
        self.clear()

    def stop(self):
        self.clear()
        for p in self.app.panels[2:]:
            p.stop()


class Dashboard:
    def __init__(self, root):
        self.root = root
        root.title("AXIS / 04    四轴运动控制台")
        root.configure(bg=BG)
        root.geometry(f"{min(1260,root.winfo_screenwidth()-36)}x{min(740,root.winfo_screenheight()-88)}")
        root.minsize(1060, 690)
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
        label(top,"BLE / UART",14,MUTED,MONO).pack(side="right",padx=12)
        self.refresh()
        footer = tk.Frame(root,bg=BG)
        footer.pack(side="bottom",fill="x",padx=24,pady=(6,12))
        self.status = label(footer,"●  未连接",14,MUTED)
        self.status.pack(side="left")
        button(footer,"通信日志",self.show_log).pack(side="right")
        self.reference = label(footer,"等待位置反馈",13,GOLD)
        self.reference.pack(side="right",padx=16)
        body=tk.Frame(root,bg=BG)
        body.pack(fill="both",expand=True,padx=19)
        body.grid_rowconfigure(1,weight=1)
        body.grid_columnconfigure(0,weight=34,uniform="layout")
        body.grid_columnconfigure(1,weight=66,uniform="layout")
        label(body,"01    末端控制",16,MINT,bold=True).grid(row=0,column=0,sticky="w",padx=5,pady=8)
        label(body,"02    单轴监测与调整    /    输出轴角度",16,MUTED,bold=True).grid(row=0,column=1,sticky="w",padx=5,pady=8)
        self.left=tk.Frame(body,bg=PANEL,padx=17,pady=15)
        self.left.grid(row=1,column=0,sticky="nsew",padx=(4,10))
        right=tk.Frame(body,bg=BG)
        right.grid(row=1,column=1,sticky="nsew")
        right.grid_rowconfigure(0,weight=1)
        for i in range(4): right.grid_columnconfigure(i,weight=1,uniform="column")
        self.panels=[AxisPanel(self,right,i) for i in range(1,5)]
        self.jaw=JawBar(self)
        self.speed=tk.IntVar(root,100)
        self.speed_until=0
        row=tk.Frame(self.left,bg=PANEL)
        row.pack(fill="x",pady=(12,0))
        label(row,"四轴速度",15,MINT,bold=True).pack(side="left")
        self.speed_text=label(row,"等待反馈",14,MUTED)
        self.speed_text.pack(side="right")
        self.speed_bar=tk.Scale(self.left,variable=self.speed,from_=25,to=250,resolution=5,
            orient="horizontal",bg=PANEL,troughcolor=EDGE,activebackground=MINT,
            highlightthickness=0,showvalue=False,bd=0,width=12,sliderlength=22,
            command=self.change_speed,state="disabled")
        self.speed_bar.pack(fill="x",pady=6)
        label(self.left,"25%      原速 100%      250%",12,MUTED).pack(fill="x")
        actions=tk.Frame(body,bg=BG)
        actions.grid(row=2,column=0,columnspan=2,sticky="ew",pady=(10,0),padx=4)
        self.mark=button(actions,"记录当前为零位",lambda:self.reference_action(False))
        self.home=button(actions,"全部回零",lambda:self.reference_action(True),"#403321",GOLD)
        self.mark.pack(side="left")
        self.home.pack(side="left",padx=8)
        self.keys_on=False
        self.active_key=None
        self.holding=False
        self.repeat_timer=None
        self.key_until=0
        self.keys_resume=False
        self.keys_homing=False
        self.ref_cmd_at=0
        self.key_btn=button(actions,"键盘控制 · 关",self.toggle_keys,EDGE,TEXT)
        self.key_btn.pack(side="left",padx=(6,10))
        label(actions,"W/S 俯仰   A/D 左右   Q/E 开合   1/2 正反转   ·   点按 5°   长按连续   Esc 停止",13,MUTED).pack(side="left")
        self.ime_contexts={}
        self.key_note=label(footer,"",13,MINT)
        self.key_note.pack(side="left",padx=16)
        root.bind("<KeyPress>",self.key_press)
        root.bind("<KeyRelease>",self.key_release)
        root.bind("<FocusOut>",self.focus_out)
        self.update_reference()
        root.protocol("WM_DELETE_WINDOW",self.close)
        root.bind("<Escape>",lambda e:self.stop_all())
        self.timer = root.after(40,self.poll)

    def change_speed(self,value):
        if not self.online() or str(self.speed_bar["state"])!="normal": return
        pct=int(float(value))
        self.link.set_speed(pct)
        self.speed_until=time.monotonic()+.35
        self.speed_text.config(text=f"{pct}%  调节中",fg=GOLD)

    def show_speed(self,field):
        if not field or not field.isdigit() or not 25<=int(field)<=250:
            self.speed_bar.config(state="disabled")
            self.speed_text.config(text="需升级固件",fg=MUTED)
            return
        self.speed_bar.config(state="normal")
        if time.monotonic()<self.speed_until: return
        pct=int(field)
        if self.speed.get()!=pct: self.speed.set(pct)
        self.speed_text.config(text=f"{pct}%  ·  上限 {pct*.9:g}°/s",fg=MINT)

    def keys_off(self):
        for hwnd,context in self.ime_contexts.items():
            associate_ime(hwnd,context)
        self.ime_contexts.clear()
        self.key_note.config(text="")
        self.keys_on=False
        self.end_key(cancel=True)
        self.key_btn.config(text="键盘控制 · 关",bg=EDGE,fg=TEXT)

    def enable_keys(self):
        if not self.online(): return
        self.root.focus_set()
        # Temporarily bypass composition only on this Tk window.
        if sys.platform=="win32":
            for hwnd in {self.root.winfo_id(),int(self.root.wm_frame(),0)}:
                if hwnd:
                    self.ime_contexts[hwnd]=associate_ime(hwnd,None)
        self.keys_on=True
        self.key_note.config(text="等待按键")
        self.key_btn.config(text="键盘控制 · 开",bg=MINT,fg=BG)

    def toggle_keys(self):
        if self.keys_on:
            self.keys_off()
        elif self.online():
            self.enable_keys()

    def focus_out(self,event):
        if self.keys_on:
            self.root.after_idle(self.check_focus)

    def check_focus(self):
        w=self.root.focus_displayof()
        if w is None or w.winfo_toplevel()!=self.root or isinstance(w,(tk.Entry,ttk.Entry,tk.Text,ttk.Combobox)):
            self.keys_off()

    def end_key(self,cancel=False):
        if self.repeat_timer is not None:
            self.root.after_cancel(self.repeat_timer)
            self.repeat_timer=None
        key=self.active_key
        self.active_key=None
        if key and self.online() and (self.holding or cancel):
            if self.keys_on: self.key_note.config(text=f"{key.upper()}  已请求停止")
            axis=KEYS[key][0]
            if axis==34: self.jaw.stop()
            else: self.link.stop_motor(axis)
        self.holding=False

    def repeat_key(self):
        self.repeat_timer=None
        key=self.active_key
        if not key: return
        axis=KEYS[key][0]
        group=self.panels[2:] if axis==34 else [self.panels[axis-1]]
        if not self.keys_on or not self.online() or not all(
                p.fresh() and p.sample.fields.get("jog")=="1" and
                p.sample.state in ("DONE","TRACK","WAIT_DIRECTION","SETTLING")
                and p.sample.fields.get("home")!="1" for p in group):
            self.end_key(cancel=True)
            return
        self.key_note.config(text=f"{key.upper()}  长按")
        self.holding=True
        self.link.target(f"HOLD {key}\r\n".encode(),axis)
        self.repeat_timer=self.root.after(30,self.repeat_key)

    def key_release(self,event):
        if self.active_key==motion_key(event): self.end_key()

    def key_press(self,event):
        key=motion_key(event)
        if not self.keys_on or key not in KEYS or event.state & SHORTCUT_MASK:
            return
        if isinstance(event.widget,(tk.Entry,ttk.Entry,tk.Text,ttk.Combobox)):
            return
        if self.active_key: return "break"
        self.key_note.config(text=f"{key.upper()}  等待就绪")
        if not self.online() or time.monotonic()<self.key_until: return "break"
        axis=KEYS[key][0]
        group=self.panels[2:] if axis==34 else [self.panels[axis-1]]
        if not all(p.fresh() and p.enabled and p.sample.state=="DONE" and
                   abs(p.sample.velocity)<=.25 for p in group): return "break"
        action=jog_target(key,[p.sample.position if p.sample else 0 for p in self.panels])
        if action is None:
            self.key_note.config(text=key.upper())
            return "break"
        _,target=action
        if axis==34:
            if not self.jaw.ready() or time.monotonic()<self.jaw.pending: return "break"
            self.link.target(encode_jaw(*target),34)
            self.jaw.clear()
            self.jaw.pending=time.monotonic()+.4
        else:
            panel=group[0]
            panel.value.set(f"{target:.2f}")
            panel.sync_entry()
            panel.send()
        self.key_until=time.monotonic()+.15
        self.key_note.config(text=f"{key.upper()}  点按")
        self.active_key=key
        self.repeat_timer=self.root.after(30,self.repeat_key)
        return "break"

    def update_reference(self):
        fresh=all(p.fresh() for p in self.panels)
        refs={p.sample.fields.get("ref") for p in self.panels} if fresh else set()
        ref=next(iter(refs)) if len(refs)==1 else None
        homing=fresh and any(p.sample.fields.get("home")=="1" for p in self.panels)
        ready=ref in ("unset","lost","saved") and not homing and all(
            p.enabled and p.sample.state=="DONE" and abs(p.sample.velocity)<=.25 for p in self.panels)
        self.mark.config(state="normal" if ready else "disabled")
        self.home.config(state="normal" if ready and ref=="saved" else "disabled")
        text="正在全部回零" if homing else REF.get(ref,"等待零位反馈")
        self.reference.config(text=text,fg=MINT if ref=="saved" else GOLD)
        if homing:
            self.keys_homing=True
        elif self.keys_resume and (self.keys_homing or time.monotonic()-self.ref_cmd_at>=1.5):
            # 回零结束后恢复回零前开启的键盘控制，避免用户以为键盘失效。
            self.keys_resume=False
            self.keys_homing=False
            if self.online() and not self.keys_on: self.enable_keys()

    def reference_action(self,home):
        self.update_reference()
        btn=self.home if home else self.mark
        if str(btn["state"])!="normal": return
        msg="将驱动四轴返回记录的零位。请确认机构行程无干涉。" if home else "将当前四轴位置记录为 0°，覆盖原零位。电机保持静止。"
        if not messagebox.askokcancel(btn["text"],msg,parent=self.root):return
        self.update_reference()
        if str(btn["state"])!="normal": return
        if home:
            was_on=self.keys_on
            self.keys_off()
            self.keys_resume=was_on
            self.keys_homing=False
            self.ref_cmd_at=time.monotonic()
        self.jaw.clear()
        for panel in self.panels: panel.live.set(False)
        self.link.target(b"HOME\r\n" if home else b"MARKZERO\r\n",0)

    def refresh(self):
        ports = sorted(list_ports.comports(),key=lambda p:(p.vid!=0x1a86,p.device))
        names = ["BLE"] + [p.device for p in ports]
        self.port.config(values=names)
        if self.port.get() not in names:
            self.port.set(names[0] if names else "")

    def online(self):
        return self.link and self.link.connected and not self.closing

    def toggle(self):
        self.keys_off()
        self.speed_bar.config(state="disabled")
        self.speed_text.config(text="等待反馈",fg=MUTED)
        if self.link:
            self.closing = True
            self.toggle_btn.config(state="disabled")
            self.link.close_link()
            return
        if not self.port.get():
            self.status.config(text="请接入串口并刷新",fg=GOLD)
            return
        if self.port.get() == "BLE":
            from ble_link import BleLink
            self.link = BleLink("BLE")
        else:
            self.link = SerialLink(self.port.get())
        self.started = time.monotonic()
        self.closing = False
        self.port.config(state="disabled")
        self.refresh_btn.config(state="disabled")
        self.toggle_btn.config(text="断开",bg=EDGE,fg=TEXT)
        self.status.config(text="正在搜索并验证 ClipDriver…" if self.port.get()=="BLE" else "等待四轴反馈",fg=GOLD)
        self.link.start()

    def stop_all(self):
        self.keys_off()
        self.jaw.clear()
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
        self.log_window.title("通信日志  /  RX + TX")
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
                if "ref" not in sample.fields:
                    panel.reset("需升级固件")
                    return
                if panel.axis==1: self.show_speed(sample.fields.get("speed"))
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
                self.keys_off()
                self.link = None
                self.jaw.clear()
                self.closing = False
                self.port.config(state="readonly")
                self.toggle_btn.config(text="连接",bg=MINT,fg=BG,state="normal")
                self.refresh_btn.config(state="normal")
                self.status.config(text="连接已关闭  ·  详情见通信日志",fg=MUTED)
                for panel in self.panels:
                    panel.reset("离线")
        if self.online():
            for panel in self.panels:
                if panel.sample and not panel.fresh():
                    self.keys_off()
                    panel.stop()
                    panel.reset("反馈超时")
            count = sum(bool(p.fresh()) for p in self.panels)
            if count:
                self.status.config(text=f"●  {self.link.port}    /    实时反馈  {count} / 4",
                                   fg=MINT if count==4 else GOLD)
            elif time.monotonic()-self.started > 2 and "固件" not in self.status["text"]:
                self.status.config(text="未收到反馈，请检查连接",fg=GOLD)
        self.update_reference()
        self.jaw.refresh()
        self.timer = self.root.after(40,self.poll)

    def close(self):
        self.keys_off()
        self.root.after_cancel(self.timer)
        if self.link:
            self.link.close_link()
            self.link.join(timeout=.8)
        self.root.destroy()
