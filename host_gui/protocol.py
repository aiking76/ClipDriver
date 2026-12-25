"""与单电机固件约定的 ASCII 协议；角度是输出轴相对本次上电零点。"""
from dataclasses import dataclass
import math
import re

BAUD_RATE = 115200
MOTOR_ID = 2
STOP_COMMAND = b"STOP\r\n"
PWM_RUN_COMMAND = b"RUN\r\n"
HEADER = re.compile(r"^\[SERVO\]\s+(\d+)\s+([A-Z_]+)\b")
FIELDS = re.compile(r"(\w+)=([^\s]+)")


def encode_target(degrees: float, axis=MOTOR_ID) -> bytes:
    if axis not in range(1, 5):
        raise ValueError("电机编号应为 1–4")
    value = float(degrees)
    if not math.isfinite(value) or not 0 <= value <= 360:
        raise ValueError("目标角度必须在 0–360° 之间。")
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
