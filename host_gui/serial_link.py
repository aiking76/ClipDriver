"""串口读写只在后台线程进行；拖动时只保留最新目标，最多每秒发送10次。"""
import queue
import threading
import time
import serial
from protocol import BAUD_RATE, STOP_COMMAND


class SerialLink(threading.Thread):
    def __init__(self, port, serial_factory=None):
        super().__init__(name="MotorSerial", daemon=True)
        self.port = port
        self.events = queue.Queue(maxsize=500)
        self._factory = serial_factory or serial.Serial
        self._closing = threading.Event()
        self._lock = threading.Lock()
        self._targets = {}
        self._speed = None
        self._stops = set()
        self._stop_pending = False
        self.connected = False

    def _event(self, kind, data=""):
        try:
            self.events.put_nowait((kind, data))
        except queue.Full:
            # 丢弃最旧的日志，避免长时间运行积累无限内存。
            try:
                self.events.get_nowait()
            except queue.Empty:
                pass
            self.events.put_nowait((kind, data))

    def set_speed(self, pct):
        if not 25 <= pct <= 250:
            raise ValueError("speed outside 25..250")
        with self._lock:
            self._speed = f"SPEED {int(pct)}\r\n".encode()

    def target(self, payload, axis=2):
        with self._lock:
            if axis == 0:  # exclusive MARKZERO / HOME
                if self._stop_pending or self._stops:
                    return
                self._targets.clear()
            else:
                self._targets.pop(0, None)
            # 键 34 表示一条同时作用于 M3/M4 的联动帧。
            if axis == 34:
                if self._stop_pending or self._stops.intersection({3,4}):
                    return
                for i in (3,4):
                    self._targets.pop(i, None)
            elif axis in (3,4):
                self._targets.pop(34, None)
            self._targets[axis] = payload

    def cancel_target(self, axis=None):
        with self._lock:
            if axis is None:
                self._targets.clear()
            else:
                self._targets.pop(0, None)
                self._targets.pop(axis, None)
                if axis in (3,4):
                    self._targets.pop(34, None)

    def stop_motor(self, axis=None):
        with self._lock:
            if axis is None:
                self._targets.clear()
                self._stops.clear()
                self._stop_pending = True
            else:
                self._targets.pop(0, None)
                self._targets.pop(axis, None)
                if axis in (3,4):
                    self._targets.pop(34, None)
                self._stops.add(axis)

    def close_link(self):
        self.stop_motor()
        self._closing.set()

    def outgoing(self, last_target):
        with self._lock:
            if self._stop_pending:
                self._stop_pending = False
                self._stops.clear()
                payloads = [STOP_COMMAND]
            elif self._stops:
                payloads = [f"STOP{axis:02d}\r\n".encode() for axis in sorted(self._stops)]
                self._stops.clear()
            elif self._targets and time.monotonic() - last_target >= 0.03:
                payloads = list(self._targets.values())
                self._targets.clear()
                last_target = time.monotonic()
            else:
                payloads = []
            if self._speed and not self._closing.is_set():
                payloads.append(self._speed)
                self._speed = None
        return payloads, last_target

    def run(self):
        stream = None
        try:
            # 先设置握手线再打开端口，尽量避免 USB-TTL 触发复位。
            stream = self._factory(port=None, baudrate=BAUD_RATE, timeout=0.03,
                                   write_timeout=0.25, rtscts=False, dsrdtr=False)
            stream.dtr = False
            stream.rts = False
            stream.port = self.port
            stream.open()
            self.connected = True
            self._event("connected", self.port)
            pending = bytearray()
            last_target = 0.0
            while not self._closing.is_set():
                payloads, last_target = self.outgoing(last_target)
                for payload in payloads:
                    stream.write(payload)
                    self._event("tx", payload.decode().strip())
                chunk = stream.read(min(stream.in_waiting, 4096) or 1)
                if chunk:
                    pending.extend(chunk)
                    while b"\n" in pending:
                        line, _, rest = pending.partition(b"\n")
                        pending = bytearray(rest)
                        self._event("line", line.decode("utf-8", errors="replace").strip())
                    if len(pending) > 8192:
                        pending.clear()
                        self._event("warning", "收到过长且无换行的数据，已重新同步。")
        except (serial.SerialException, OSError, ValueError) as exc:
            self._event("error", str(exc))
        finally:
            self.connected = False
            if stream is not None:
                if self._closing.is_set() and stream.is_open:
                    try:
                        stream.write(STOP_COMMAND)
                        self._event("tx", "STOP（断开前请求停机）")
                    except (serial.SerialException, OSError):
                        pass
                try:
                    stream.close()
                except (serial.SerialException, OSError) as exc:
                    self._event("error", str(exc))
            self._event("closed")
