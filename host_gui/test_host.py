"""无硬件测试：协议边界、日志解析、最新目标合并及停止优先。"""
import math
import threading
import time
import unittest
from protocol import STOP_COMMAND, encode_target, parse_feedback, parse_pwm_feedback
from serial_link import SerialLink


class FakeSerial:
    def __init__(self, **kwargs):
        self.is_open = False
        self.port = None
        self.writes = []
        self.rx = bytearray()
        self.lock = threading.Lock()

    def open(self):
        self.is_open = True

    @property
    def in_waiting(self):
        with self.lock:
            return len(self.rx)

    def feed(self, data):
        with self.lock:
            self.rx.extend(data)

    def read(self, count):
        time.sleep(0.005)
        with self.lock:
            result = bytes(self.rx[:count])
            del self.rx[:count]
        return result

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        self.is_open = False


def wait_for(predicate):
    deadline = time.monotonic() + 1.5
    while not predicate():
        if time.monotonic() > deadline:
            raise AssertionError("串口线程超时")
        time.sleep(0.005)


class ProtocolTests(unittest.TestCase):
    def test_endpoints_and_fraction(self):
        self.assertEqual(encode_target(0), b"AA020.00\r\n")
        self.assertEqual(encode_target(360), b"AA02360.00\r\n")
        self.assertEqual(encode_target(90.25), b"AA0290.25\r\n")

    def test_invalid_target(self):
        for value in (-0.1, 360.1, math.inf, math.nan):
            with self.subTest(value=value), self.assertRaises(ValueError):
                encode_target(value)

    def test_real_telemetry(self):
        line = "[SERVO] 151887 TRACK axis=02 pos=+41.92 target=+90.00 err=+48.08 vel=+55.14 out=+20.0% reason=none rx=accepted regs=F7/20/44"
        result = parse_feedback(line)
        self.assertEqual(result.state, "TRACK")
        self.assertEqual(result.ms, 151887)
        self.assertAlmostEqual(result.position, 41.92)
        self.assertEqual(result.output, 20)
        self.assertEqual(result.fields["regs"], "F7/20/44")

    def test_fault_and_legacy_telemetry(self):
        result = parse_feedback("[SERVO] 99 FAULT pos=0 target=90 reason=encoder_read_failed rx=blocked_by_fault")
        self.assertEqual(result.reason, "encoder_read_failed")

    def test_other_lines_do_not_fake_feedback(self):
        for line in ("[SERVO] 最大占空比30%", "E2 angle=90", "[SERVO] 9 TRACK axis=01 pos=0 target=90", "[SERVO] 9 DONE pos=nan target=0", "[SERVO] 9 TRACK target=90"):
            self.assertIsNone(parse_feedback(line))

    def test_pwm_feedback_is_not_angle_feedback(self):
        line = "[PWM-TEST] ms=500 state=IDLE testPct=25.0 dutyLow=0.0 durationMs=2000 remainingMs=0 pwmHz=20000 pwmRaw=1024 BRAKE=0 ready=1 rx=none"
        self.assertIsNone(parse_feedback(line))
        self.assertEqual(parse_pwm_feedback(line)["pwmHz"], "20000")
        self.assertIsNone(parse_pwm_feedback("[PWM-TEST] Commands: RUN or STOP"))


class SerialTests(unittest.TestCase):
    def setUp(self):
        self.fake = FakeSerial()
        self.link = SerialLink("FAKE", serial_factory=lambda **_: self.fake)

    def tearDown(self):
        self.link.close_link()
        if self.link.ident is not None:
            self.link.join(timeout=2)
            self.assertFalse(self.link.is_alive())

    def test_no_motion_on_connect(self):
        self.link.start()
        wait_for(lambda: self.link.connected)
        self.assertEqual(self.fake.writes, [])
        self.assertFalse(self.fake.dtr)
        self.assertFalse(self.fake.rts)

    def test_latest_target_replaces_queued_values(self):
        self.link.target(encode_target(10))
        self.link.target(encode_target(90))
        self.link.start()
        wait_for(lambda: bool(self.fake.writes))
        self.assertEqual(self.fake.writes, [encode_target(90)])

    def test_stop_clears_pending_targets_and_allows_explicit_resume(self):
        self.link.target(encode_target(90))
        self.link.stop_motor()
        self.link.start()
        wait_for(lambda: bool(self.fake.writes))
        self.assertEqual(self.fake.writes, [STOP_COMMAND])
        self.link.target(encode_target(180))
        wait_for(lambda: len(self.fake.writes) >= 2)
        self.assertEqual(self.fake.writes[1], encode_target(180))

    def test_fault_cancels_pending_target_without_sending_stop(self):
        self.link.target(encode_target(180))
        self.link.cancel_target()
        self.link.start()
        wait_for(lambda: self.link.connected)
        self.assertEqual(self.fake.writes, [])

    def test_partial_lines_are_reassembled(self):
        self.fake.feed(b"[SERVO] 99 DONE pos=0 ")
        self.link.start()
        wait_for(lambda: self.link.connected)
        self.fake.feed(b"target=0\r\n")
        lines = []
        def received():
            while not self.link.events.empty():
                kind, data = self.link.events.get_nowait()
                if kind == "line":
                    lines.append(data)
            return bool(lines)
        wait_for(received)
        self.assertEqual(lines, ["[SERVO] 99 DONE pos=0 target=0"])

    def test_close_requests_stop(self):
        self.link.start()
        wait_for(lambda: self.link.connected)
        self.link.close_link()
        self.link.join(timeout=2)
        self.assertFalse(self.fake.is_open)
        self.assertEqual(self.fake.writes[-1], STOP_COMMAND)


if __name__ == "__main__":
    unittest.main(verbosity=2)
