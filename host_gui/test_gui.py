"""只连接内存中的假串口，检查界面行为，不打开任何真实 COM 口。"""
import queue
import time
import tkinter as tk
import unittest
from unittest.mock import patch
from motor_gui import MotorApp


class FakeLink:
    connected = True

    def __init__(self):
        self.targets = []
        self.stops = 0
        self.cancels = 0
        self.events = queue.Queue()

    def target(self, data):
        self.targets.append(data)

    def stop_motor(self):
        self.stops += 1

    def cancel_target(self):
        self.cancels += 1


class GuiTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        with patch.object(MotorApp, "refresh_ports"):
            self.app = MotorApp(self.root)
        self.fake = FakeLink()

    def tearDown(self):
        self.root.destroy()

    def feedback(self, state="DONE", position=0, reason="none"):
        self.app.link = self.fake
        self.app._receive(f"[SERVO] 1000 {state} axis=02 pos={position} target=90 vel=0 out=0% reason={reason} rx=none")

    def test_open_and_feedback_do_not_send_target(self):
        self.assertEqual(str(self.app.send_button["state"]), "disabled")
        self.feedback()
        self.assertEqual(self.fake.targets, [])
        self.assertEqual(str(self.app.send_button["state"]), "normal")

    def test_slider_encodes_output_angle(self):
        self.feedback()
        self.app._slider_changed("45.5")
        self.app.send_target(quiet=True)
        self.assertEqual(self.fake.targets, [b"AA0245.50\r\n"])

    def test_360_preset_is_not_wrapped_to_zero(self):
        self.feedback()
        self.app.preset(360)
        self.assertEqual(self.fake.targets, [b"AA02360.00\r\n"])

    def test_stop_cancels_drag(self):
        self.feedback()
        self.app.pending_target = True
        self.app.stop()
        self.assertEqual(self.fake.stops, 1)
        self.assertFalse(self.app.pending_target)
        self.assertFalse(self.app.live_var.get())

    def test_fault_pauses_live_targets(self):
        self.app.pending_target = True
        self.feedback(state="FAULT", reason="encoder_read_failed")
        self.assertFalse(self.app.pending_target)
        self.assertFalse(self.app.live_var.get())
        self.assertEqual(str(self.app.slider["state"]), "disabled")
        self.assertEqual(self.fake.targets, [])
        self.assertEqual(self.fake.stops, 0)
        self.assertEqual(self.fake.cancels, 1)
        self.assertEqual(self.app.confirmed_var.get(), "90.00 °")

    def test_blocked_reference_shows_rejected_request(self):
        self.app.link = self.fake
        self.app._receive("[SERVO] 1200 FAULT axis=02 pos=0 target=180 requested=90 canRetry=0 reason=no_position_progress rx=blocked_reference_check")
        self.assertEqual(self.app.confirmed_var.get(), "180.00 °")
        self.assertIn("目标未接受", self.app.status_var.get())
        self.assertIn("请求=90", self.app.reason_var.get())
        self.assertIn("no_position_progress", self.app.reason_var.get())
        self.assertEqual(str(self.app.send_button["state"]), "disabled")
        self.app.send_target(quiet=True)
        self.assertEqual(self.fake.targets, [])
        self.assertEqual(self.fake.stops, 0)

    def test_old_reference_check_fault_is_also_explained(self):
        self.feedback(state="FAULT", reason="reference_check_required")
        self.assertTrue(self.app._reference_blocked())
        self.assertIn("重建零点", self.app.status_var.get())

    def test_retryable_encoder_fault_requires_explicit_send(self):
        self.app.link = self.fake
        self.app._receive("[SERVO] 1200 FAULT axis=02 pos=20 target=90 requested=90 canRetry=1 reason=encoder_read_failed rx=accepted")
        self.assertEqual(self.fake.targets, [])
        self.assertFalse(self.app.live_var.get())
        self.assertEqual(str(self.app.send_button["state"]), "normal")
        self.app.send_target()
        self.assertEqual(self.fake.targets, [b"AA0290.00\r\n"])

    def test_stale_feedback_cancels_pending_target(self):
        self.feedback()
        self.app.pending_target = True
        self.app.feedback_time = time.monotonic()-2
        self.app._poll()
        self.assertFalse(self.app.pending_target)
        self.assertEqual(self.fake.targets, [])
        self.assertEqual(self.fake.stops, 1)

    def test_spi_firmware_is_identified_and_stays_disabled(self):
        self.app.link = self.fake
        self.app._receive("[SPI4] ms=192260 SCK=15 MOSI=16 MISO=17 backend=SOFTWARE")
        self.assertTrue(self.app.firmware_mismatch)
        self.assertIn("SPI 测试固件", self.app.status_var.get())
        self.assertIsNone(self.app.feedback)
        self.assertEqual(str(self.app.send_button["state"]), "disabled")
        self.app.stop()
        self.assertIn("SPI 测试固件", self.app.status_var.get())

    def test_spi_firmware_invalidates_old_servo_feedback(self):
        self.feedback()
        self.app.pending_target = True
        self.app._receive("[SPI4] ms=99 readOnly=0")
        self.assertFalse(self.app.pending_target)
        self.assertIsNone(self.app.feedback)
        self.app.send_target(quiet=True)
        self.assertEqual(self.fake.targets, [])

    def test_servo_feedback_recovers_after_correct_firmware(self):
        self.app.link = self.fake
        self.app._receive("[SPI4] ms=99 readOnly=0")
        self.feedback()
        self.assertFalse(self.app.firmware_mismatch)
        self.assertEqual(str(self.app.send_button["state"]), "normal")
        self.assertEqual(self.fake.targets, [])

    def test_pwm_mode_has_its_own_button_without_fake_angles(self):
        self.app.link = self.fake
        self.app._receive("[PWM-TEST] ms=500 state=IDLE testPct=25.0 dutyLow=0.0 durationMs=2000 remainingMs=0 pwmHz=20000 pwmRaw=1024 BRAKE=0 ready=1 rx=none")
        self.assertTrue(self.app.pwm_mode)
        self.assertIsNone(self.app.feedback)
        self.assertEqual(self.app.position_var.get(), "未读取")
        self.assertEqual(str(self.app.send_button["state"]), "disabled")
        self.assertEqual(str(self.app.pwm_button["state"]), "normal")
        self.app.run_pwm_test()
        self.assertEqual(self.fake.targets, [b"RUN\r\n"])

    def test_running_pwm_does_not_allow_repeated_clicks(self):
        self.app.link = self.fake
        self.app._receive("[PWM-TEST] ms=500 state=RUNNING testPct=25.0 dutyLow=25.0 durationMs=2000 remainingMs=1500 pwmHz=20000 pwmRaw=767 BRAKE=1 ready=1 rx=run_accepted")
        self.app.run_pwm_test()
        self.assertEqual(self.fake.targets, [])
        self.assertEqual(str(self.app.pwm_button["state"]), "disabled")

    def test_pwm_initialization_failure_blocks_run(self):
        self.app.link = self.fake
        self.app._receive("[PWM-TEST] ms=500 state=FAULT testPct=25.0 dutyLow=0.0 durationMs=2000 remainingMs=0 pwmHz=0 pwmRaw=0 BRAKE=0 ready=0 rx=none")
        self.app.run_pwm_test()
        self.assertEqual(self.fake.targets, [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
