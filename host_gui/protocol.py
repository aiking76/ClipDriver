"""四轴 ASCII 协议和旧版单轴兼容接口，单位为减速箱输出轴度数。"""
from dataclasses import dataclass
import math
import re

BAUD_RATE = 115200
MOTOR_ID = 2
STOP_COMMAND = b"STOP\r\n"
PWM_RUN_COMMAND = b"RUN\r\n"
HEADER = re.compile(r"^\[SERVO\]\s+(\d+)\s+([A-Z_]+)\b")
FIELDS = re.compile(r"(\w+)=([^\s]+)")


LIMITS = ((-360,360),(-60,60),(-80,80),(-80,80))


def encode_target(degrees: float, axis=None) -> bytes:
    # The legacy single-motor client uses the original unsigned range.
    legacy = axis is None
    if axis is None:
        axis = MOTOR_ID
    if axis not in range(1, 5):
        raise ValueError("电机编号应为 1–4")
    low, high = (0,360) if legacy else LIMITS[axis-1]
    value = float(degrees)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"目标角度必须在 {low}° 到 {high}° 之间。")
    # AA + 两位电机编号 + 十进制角度，不是直接发送 AA 十六进制字节。
    return f"AA{axis:02d}{value:.2f}\r\n".encode("ascii")


@dataclass(frozen=True)
class Feedback:
    ms: int
    state: str
    position: float
    target: float
    velocity: float
    output: float
    reason: str
    rx: str
    fields: dict


def parse_feedback(line: str, axis=MOTOR_ID):
    header = HEADER.match(line.strip())
    if not header:
        return None
    fields = dict(FIELDS.findall(line))
    try:
        if axis not in range(1, 5) or int(fields.get("axis", str(MOTOR_ID))) != axis:
            return None
        position = float(fields["pos"])
        target = float(fields["target"])
        velocity = float(fields.get("vel", "0"))
        output = float(fields.get("out", "0").rstrip("%"))
        if not all(map(math.isfinite, (position, target, velocity, output))):
            return None
    except (KeyError, ValueError):
        return None
    return Feedback(int(header[1]), header[2], position, target, velocity,
                    output, fields.get("reason", "none"), fields.get("rx", "none"), fields)


def parse_pwm_feedback(line: str):
    """纯 PWM 模式没有角度反馈，不能拿它生成假的 Feedback。"""
    if not line.strip().startswith("[PWM-TEST]"):
        return None
    fields = dict(FIELDS.findall(line))
    try:
        if fields["state"] not in ("IDLE", "RUNNING", "DONE", "FAULT") or fields["ready"] not in ("0", "1"):
            return None
        if not 0 < float(fields["testPct"]) <= 30 or not 0 <= float(fields["dutyLow"]) <= 30:
            return None
        for key in ("ms", "durationMs", "remainingMs", "pwmHz", "pwmRaw", "BRAKE"):
            if int(fields[key]) < 0:
                return None
    except (KeyError, ValueError):
        return None
    return fields


def encode_jaw(grip, yaw):
    """相对当前输出轴的单步指令。正开合为张开，正偏转暂定为器械左侧。"""
    g, y = round(float(grip), 2), round(float(yaw), 2)
    if not 0.5 <= abs(g) + abs(y) <= 5:
        raise ValueError("每次最大轴位移须在 0.5° 到 5° 之间")
    return f"JAW {g:.2f} {y:.2f}\r\n".encode("ascii")

# 每次按键基于实际位置生成一个新目标，不叠加尚未执行的位移。
KEYS = {"1":(1,1),"2":(1,-1),"w":(2,1),"s":(2,-1),
        "a":(34,1),"d":(34,-1),"q":(34,1),"e":(34,-1)}


def jog_target(key, positions):
    axis, sign = KEYS[key]
    if axis != 34:
        lo, hi = LIMITS[axis-1]
        pos = positions[axis-1]
        dest = round(max(lo,min(hi,pos+sign*2)),2)
        if (dest-pos)*sign <= .4:
            return None
        return axis, dest
    # 联动按两轴较小的剩余行程一起缩短，不允许单边越界。
    yaw = key in ("a","d")
    directions = (sign,-sign if yaw else sign)
    room = min(2.,*(80-d*p for d,p in zip(directions,positions[2:])))
    step = sign*math.floor(room*100)/100
    if room < .5:
        return None
    return axis, (0,step) if yaw else (step,0)
